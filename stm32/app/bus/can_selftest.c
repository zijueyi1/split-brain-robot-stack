/*
 * can_selftest.c -- loopback probe of the bxCAN peripheral before the bus is
 * trusted.
 *
 * Split out of can_io.c: it is register-level poking (MCR/BTR, force loopback,
 * silent mode off) followed by an RCC reset so the normal-mode init can start
 * from a clean peripheral. It is not transport and it runs once, so it does not
 * belong in the file that owns the RX ring.
 *
 * It writes to CAN1 directly instead of going through the HAL because the HAL
 * cannot switch LBKM/SILM after init, and it must leave the peripheral reset for
 * bsp_can_init() to configure.
 */

#include "can_bus.h"

#include "rtt_debug.h"

void can_self_test(void)
{
	uint32_t t;
	int pass = 0;

	RTT_INF("can event=selftest step=enter_init\n");

	// Enter init mode to change LBKM
	CAN1->MCR |= CAN_MCR_INRQ;
	t = 100000;
	while (!(CAN1->MSR & CAN_MSR_INAK) && --t) {}
	if (!t) { RTT_ERR("err can event=selftest step=enter_init failed=1\n"); return; }

	// Set loopback, clear silent
	CAN1->BTR |= CAN_BTR_LBKM;
	CAN1->BTR &= ~CAN_BTR_SILM;

	// Configure filter 0 to accept ALL standard IDs (mask=0 in 32-bit mask mode)
	CAN1->FMR |= CAN_FMR_FINIT; // init mode for filter config
	CAN1->FM1R &= ~CAN_FM1R_FBM0;  // bank 0 = mask mode
	CAN1->FS1R |= CAN_FS1R_FSC0;   // bank 0 = 32-bit
	CAN1->FFA1R &= ~CAN_FFA1R_FFA0; // assign to FIFO 0
	CAN1->FA1R |= CAN_FA1R_FACT0;   // activate bank 0
	CAN1->sFilterRegister[0].FR1 = 0; // STID=0, IDE=0, RTR=0
	CAN1->sFilterRegister[0].FR2 = 0; // MASK=0 → accept all
	CAN1->FMR &= ~CAN_FMR_FINIT; // leave filter init mode

	// Leave init mode → loopback mode active
	CAN1->MCR &= ~CAN_MCR_INRQ;
	t = 100000;
	while ((CAN1->MSR & CAN_MSR_INAK) && --t) {}
	if (!t) { RTT_ERR("err can event=selftest step=leave_init failed=1\n"); return; }

	// Check for free mailbox
	t = 100000;
	while (!(CAN1->TSR & CAN_TSR_TME0) && --t) {}
	if (!t) {
		RTT_ERR("err can event=selftest step=alloc mbox=none tsr=0x%08lX\n",
			(unsigned long)CAN1->TSR);
		for (int i = 0; i < 3; i++) CAN1->TSR |= CAN_TSR_ABRQ0 << i;
		for (volatile int d = 0; d < 10000; d++) {}
		t = 100000;
		while (!(CAN1->TSR & CAN_TSR_TME0) && --t) {}
		if (!t) {
			RTT_ERR("err can event=selftest step=abort mbox=stuck\n");
			return;
		}
	}

	// Send test frame via mailbox 0 (register-level, no HAL)
	// Data: {0xA5, 0x5A, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06}
	CAN1->sTxMailBox[0].TDTR = 8; // DLC=8
	CAN1->sTxMailBox[0].TDLR = 0x02015AA5; // bytes [3:0]
	CAN1->sTxMailBox[0].TDHR = 0x06050403; // bytes [7:4]
	CAN1->sTxMailBox[0].TIR = (0x555 << 21); // STD ID 0x555, data frame
	CAN1->sTxMailBox[0].TIR |= CAN_TI0R_TXRQ;

	// Wait for TX done
	t = 1000000;
	while (!(CAN1->TSR & CAN_TSR_RQCP0) && --t) {}
	uint32_t tsr = CAN1->TSR;

	if (!(tsr & CAN_TSR_TXOK0)) {
		RTT_ERR("err can event=selftest step=tx tsr=0x%08lX rqcp=%d txok=%d terr=%d alst=%d\n",
			(unsigned long)tsr,
			!!(tsr & CAN_TSR_RQCP0),
			!!(tsr & CAN_TSR_TXOK0),
			!!(tsr & CAN_TSR_TERR0),
			!!(tsr & CAN_TSR_ALST0));
		return; // will RCC-reset below
	}

	// Check RX FIFO 0
	uint32_t rf0r = CAN1->RF0R;
	if ((rf0r & 0x03) == 0) {
		RTT_ERR("err can event=selftest step=rx empty=1 rf0r=0x%08lX\n",
			(unsigned long)rf0r);
		return;
	}

	// Read and verify
	uint32_t rdlr = CAN1->sFIFOMailBox[0].RDLR;
	uint32_t rdhr = CAN1->sFIFOMailBox[0].RDHR;
	uint32_t rdtr = CAN1->sFIFOMailBox[0].RDTR;
	uint16_t rx_id = (CAN1->sFIFOMailBox[0].RIR >> 21) & 0x7FF;
	uint8_t  rx_dlc = rdtr & 0x0F;

	CAN1->RF0R |= CAN_RF0R_RFOM0; // release FIFO

	if (rx_id == 0x555 && rx_dlc == 8 &&
	    (rdlr & 0xFF) == 0xA5 && ((rdlr >> 8) & 0xFF) == 0x5A) {
		RTT_INF("can event=selftest verdict=pass id=0x555 payload=match\n");
		pass = 1;
	} else {
		RTT_ERR("err can event=selftest verdict=mismatch id=0x%03X dlc=%d"
			" data=%02lX%02lX%02lX%02lX%02lX%02lX%02lX%02lX\n",
			rx_id, rx_dlc,
			(unsigned long)(rdlr & 0xFF), (unsigned long)((rdlr >> 8) & 0xFF),
			(unsigned long)((rdlr >> 16) & 0xFF), (unsigned long)((rdlr >> 24) & 0xFF),
			(unsigned long)(rdhr & 0xFF), (unsigned long)((rdhr >> 8) & 0xFF),
			(unsigned long)((rdhr >> 16) & 0xFF), (unsigned long)((rdhr >> 24) & 0xFF));
	}

	// RCC reset to get clean state for normal-mode init
	SET_BIT(RCC->APB1RSTR, RCC_APB1RSTR_CAN1RST);
	__NOP(); __NOP();
	CLEAR_BIT(RCC->APB1RSTR, RCC_APB1RSTR_CAN1RST);

	RTT_INF("can event=selftest verdict=%s step=rcc_reset\n", pass ? "pass" : "fail");
}
