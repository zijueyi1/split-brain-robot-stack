/*
 * can_io.c -- CAN transport: one frame out, a ring of frames in, and the hardware
 * self test that runs before the bus is trusted.
 *
 * One of two units the protocol layer was split into; this one owns the bus side,
 * bxCAN peripheral or to the ring buffer, and nothing here knows what a "wheel
 * setpoint" is. The payload layer lives in can_codec.c.
 *
 *   TX:  caller -> can_tx() -> HAL_CAN_AddTxMessage(), never blocks, drops on a
 *        full mailbox set;
 *   RX:  CAN1_RX0_IRQ -> HAL_CAN_IRQHandler -> HAL_CAN_RxFifo0MsgPendingCallback
 *        -> rx_push() (ISR, a struct copy and two index updates)
 *        -> wake the RX task -> can_bus_dispatch() -> rx_pop().
 *
 * The ring exists because the ISR must not decode: decoding calls into the motor
 * and PID layers, which are not interrupt safe.
 */

#include "can_bus.h"

#include "can_codec.h"
#include "rtt_debug.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

// ---------------------------------------------------------------------------
// RX ring: ISR produces, the RX task consumes. One slot is always kept free so
// head == tail unambiguously means empty.
// ---------------------------------------------------------------------------
static CanRxRing rx_ring;

// Set by the RX task so the ISR can notify it; NULL until the scheduler runs.
TaskHandle_t g_rx_task = NULL;

int can_tx(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
	CAN_TxHeaderTypeDef tx = {0};
	uint32_t mb;

	tx.StdId = std_id;
	tx.IDE = CAN_ID_STD;
	tx.RTR = CAN_RTR_DATA;
	tx.DLC = dlc;

	// Clear any already-completed mailboxes to keep them available.
	// RQCP=1 means the transmission finished (TXOK, TERR, or aborted).
	// Writing 1 to RQCP frees the mailbox.
	uint32_t tsr = READ_REG(hcan1.Instance->TSR);
	for (int m = 0; m < 3; m++) {
		if (tsr & (CAN_TSR_RQCP0 << m))
			hcan1.Instance->TSR |= (CAN_TSR_RQCP0 << m);
	}

	HAL_StatusTypeDef rc = HAL_CAN_AddTxMessage(&hcan1, &tx, (uint8_t *)data, &mb);
	if (rc != HAL_OK) {
		// No free mailbox — frame dropped. Normal when bus is saturated
		// or RK3588 is offline (all mailboxes stuck waiting for ACK).
		static uint32_t drop_cnt;
		drop_cnt++;
		if (drop_cnt == 1 || drop_cnt % 5000 == 0) {
			RTT_INF("can event=tx_drop frames=%lu tsr=0x%08lX esr=0x%08lX\n",
				(unsigned long)drop_cnt,
				(unsigned long)READ_REG(hcan1.Instance->TSR),
				(unsigned long)READ_REG(hcan1.Instance->ESR));
		}
		return -1;
	}
	return 0;
}
void rx_push(const CanFrame *f)
{
	uint32_t next = (rx_ring.head + 1) % CAN_RX_RING_DEPTH;
	if (next == rx_ring.tail) return;	// full → drop (oldest safe, ISR never blocks)
	rx_ring.buf[rx_ring.head] = *f;
	rx_ring.head = next;
}

int rx_pop(CanFrame *f)
{
	if (rx_ring.tail == rx_ring.head) return 0;	// empty
	*f = rx_ring.buf[rx_ring.tail];
	rx_ring.tail = (rx_ring.tail + 1) % CAN_RX_RING_DEPTH;
	return 1;
}

int can_rx_ring_empty(void) { return rx_ring.tail == rx_ring.head; }
int can_rx_ring_full(void)
{
	return ((rx_ring.head + 1) % CAN_RX_RING_DEPTH) == rx_ring.tail;
}
void can_bus_start(void)
{
	RTT_INF("can event=init step=start\n");

	// Zero ring buffer
	memset(&rx_ring, 0, sizeof(rx_ring));

	// --- RCC reset CAN1 to clear stuck mailboxes ---
	__HAL_RCC_CAN1_CLK_ENABLE();
	SET_BIT(RCC->APB1RSTR, RCC_APB1RSTR_CAN1RST);
	__NOP(); __NOP();
	CLEAR_BIT(RCC->APB1RSTR, RCC_APB1RSTR_CAN1RST);

	// Re-init CAN after reset
	HAL_CAN_Init(&hcan1);

	// --- Loopback test (bypasses transceiver, tests bxCAN hardware) ---
	can_self_test();

	// Re-init CAN after loopback RCC reset
	HAL_CAN_Init(&hcan1);

	// --- CAN filter: accept 0x100–0x103 (motor cmd, estop, pid config) ---
	// Standard ID mask mode: FilterIdHigh bits [15:5] = STID[10:0].
	// Mask 0x1FC = 0b1_1111_1100 → match on ID bits 9:2, don't care on 1:0.
	// Accepts 0x100 (unused), 0x101 (motor cmd), 0x102 (estop), 0x103 (PID).
	CAN_FilterTypeDef f = {0};
	f.FilterBank = 0;
	f.FilterMode = CAN_FILTERMODE_IDMASK;
	f.FilterScale = CAN_FILTERSCALE_32BIT;
	f.FilterIdHigh = (0x100 << 5);
	f.FilterIdLow = 0;
	f.FilterMaskIdHigh = (0x1FC << 5);
	f.FilterMaskIdLow = 0;
	f.FilterFIFOAssignment = CAN_RX_FIFO0;
	f.FilterActivation = ENABLE;
	f.SlaveStartFilterBank = 14;
	if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK)
		RTT_ERR("err can event=init step=filter failed=1\n");

	// Start CAN peripheral in normal mode
	if (HAL_CAN_Start(&hcan1) != HAL_OK)
		RTT_ERR("err can event=init step=peripheral_start failed=1\n");

	// Enable RX FIFO 0 message pending interrupt
	if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
		RTT_ERR("err can event=init step=rx_notify failed=1\n");

	can_codec_reset();

	RTT_INF("can event=init step=done prescaler=%lu mode=normal\n",
		hcan1.Init.Prescaler);
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	static uint32_t rx_cnt;
	CanFrame f;
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	memset(&f, 0, sizeof(f));
	if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &f.header, f.data) != HAL_OK)
		return;
	rx_push(&f);
	rx_cnt++;
	if (rx_cnt <= 5 || rx_cnt % 200 == 0)
		RTT_DBG("can event=rx id=0x%03X dlc=%d n=%lu\n",
			f.header.StdId, f.header.DLC, rx_cnt);

	// Wake command dispatch task to drain the ring buffer
	if (g_rx_task) {
		vTaskNotifyGiveFromISR(g_rx_task, &xHigherPriorityTaskWoken);
		portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
	}
}

