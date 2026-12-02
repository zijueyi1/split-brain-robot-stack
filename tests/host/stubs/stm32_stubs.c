#include "stm32_stubs.h"
#include "imu.h"
#include "task.h"

#include <stdarg.h>
#include <string.h>

GPIO_TypeDef stub_gpioa;
GPIO_TypeDef stub_gpiob;
GPIO_TypeDef stub_gpioc;
GPIO_TypeDef stub_gpiod;
RCC_TypeDef  stub_rcc;

static TIM_TypeDef stub_tim1_regs;
static TIM_TypeDef stub_tim2_regs;
static TIM_TypeDef stub_tim3_regs;
static TIM_TypeDef stub_tim4_regs;
static TIM_TypeDef stub_tim8_regs;
static CAN_TypeDef stub_can1_regs;

TIM_HandleTypeDef htim1 = { &stub_tim1_regs };
TIM_HandleTypeDef htim2 = { &stub_tim2_regs };
TIM_HandleTypeDef htim3 = { &stub_tim3_regs };
TIM_HandleTypeDef htim4 = { &stub_tim4_regs };
TIM_HandleTypeDef htim8 = { &stub_tim8_regs };
CAN_HandleTypeDef hcan1 = { &stub_can1_regs, { 6UL } };

ImuData  g_imu_data;
Attitude g_attitude;
uint8_t  g_imu_ready;
uint8_t  g_imu_fault;
uint8_t  g_mag_available;
int16_t  g_gyro_bias[3];

static uint32_t g_tick_ms;
static uint32_t g_notify_cnt;
static int      g_selftest_calls;
static int      g_tx_fail;

static HAL_StatusTypeDef g_rx_rc = HAL_ERROR;
static uint32_t g_rx_std_id;
static uint32_t g_rx_dlc;
static uint8_t  g_rx_data[8];
static size_t   g_rx_copy_len;

static StubTxRecord g_tx_log[STUB_MAX_TX_LOG];
static size_t       g_tx_cnt;

void stub_reset_all(void)
{
	memset(&stub_gpioa, 0, sizeof(stub_gpioa));
	memset(&stub_gpiob, 0, sizeof(stub_gpiob));
	memset(&stub_gpioc, 0, sizeof(stub_gpioc));
	memset(&stub_gpiod, 0, sizeof(stub_gpiod));
	memset(&stub_rcc, 0, sizeof(stub_rcc));
	memset(&stub_tim1_regs, 0, sizeof(stub_tim1_regs));
	memset(&stub_tim2_regs, 0, sizeof(stub_tim2_regs));
	memset(&stub_tim3_regs, 0, sizeof(stub_tim3_regs));
	memset(&stub_tim4_regs, 0, sizeof(stub_tim4_regs));
	memset(&stub_tim8_regs, 0, sizeof(stub_tim8_regs));
	memset(&stub_can1_regs, 0, sizeof(stub_can1_regs));
	hcan1.Instance = &stub_can1_regs;
	hcan1.Init.Prescaler = 6UL;

	memset(&g_imu_data, 0, sizeof(g_imu_data));
	memset(&g_attitude, 0, sizeof(g_attitude));
	g_imu_ready = 0;
	g_imu_fault = 0;
	g_mag_available = 0;
	memset(g_gyro_bias, 0, sizeof(g_gyro_bias));

	g_tick_ms = 0;
	g_notify_cnt = 0;
	g_selftest_calls = 0;
	g_tx_fail = 0;
	g_rx_rc = HAL_ERROR;
	g_rx_std_id = 0;
	g_rx_dlc = 0;
	g_rx_copy_len = 0;
	memset(g_rx_data, 0, sizeof(g_rx_data));
	stub_can_clear_tx_log();
}

void stub_set_tick(uint32_t tick_ms) { g_tick_ms = tick_ms; }
void stub_advance_tick(uint32_t delta_ms) { g_tick_ms += delta_ms; }

void stub_can_set_rx_message(HAL_StatusTypeDef rc, uint32_t std_id, uint32_t dlc,
                             const uint8_t *data, size_t copy_len)
{
	g_rx_rc = rc;
	g_rx_std_id = std_id;
	g_rx_dlc = dlc;
	g_rx_copy_len = copy_len > 8 ? 8 : copy_len;
	memset(g_rx_data, 0, sizeof(g_rx_data));
	if (data && g_rx_copy_len > 0) {
		memcpy(g_rx_data, data, g_rx_copy_len);
	}
}

void stub_can_set_tx_fail(int fail) { g_tx_fail = fail; }
size_t stub_can_tx_count(void) { return g_tx_cnt; }
const StubTxRecord *stub_can_tx_at(size_t idx)
{
	return (idx < g_tx_cnt) ? &g_tx_log[idx] : NULL;
}
void stub_can_clear_tx_log(void)
{
	g_tx_cnt = 0;
	memset(g_tx_log, 0, sizeof(g_tx_log));
}
uint32_t stub_notify_count(void) { return g_notify_cnt; }
int stub_can_selftest_calls(void) { return g_selftest_calls; }

uint8_t stub_gpio_read_pin(const GPIO_TypeDef *port, uint16_t pin)
{
	return (port && (port->ODR & pin)) ? 1u : 0u;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
	if (!GPIOx) return;
	if (PinState == GPIO_PIN_SET) {
		GPIOx->ODR |= GPIO_Pin;
	} else {
		GPIOx->ODR &= ~(uint32_t)GPIO_Pin;
	}
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel)
{
	(void)htim;
	(void)Channel;
	return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t Channel)
{
	(void)htim;
	(void)Channel;
	return HAL_OK;
}

uint32_t HAL_GetTick(void) { return g_tick_ms; }

HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *hcan)
{
	(void)hcan;
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, const CAN_FilterTypeDef *sFilterConfig)
{
	(void)hcan;
	(void)sFilterConfig;
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan)
{
	(void)hcan;
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t ActiveITs)
{
	(void)hcan;
	(void)ActiveITs;
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *pHeader,
                                       const uint8_t aData[], uint32_t *pTxMailbox)
{
	(void)hcan;
	if (pTxMailbox) *pTxMailbox = 0;
	if (g_tx_fail || !pHeader) return HAL_ERROR;
	if (g_tx_cnt < STUB_MAX_TX_LOG) {
		StubTxRecord *rec = &g_tx_log[g_tx_cnt++];
		rec->std_id = pHeader->StdId;
		rec->dlc = pHeader->DLC;
		uint32_t n = pHeader->DLC > 8U ? 8U : pHeader->DLC;
		if (aData && n > 0U) {
			memcpy(rec->data, aData, n);
		}
	}
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t RxFifo,
                                       CAN_RxHeaderTypeDef *pHeader, uint8_t aData[])
{
	(void)hcan;
	(void)RxFifo;
	if (g_rx_rc != HAL_OK) return g_rx_rc;
	pHeader->StdId = g_rx_std_id;
	pHeader->IDE = CAN_ID_STD;
	pHeader->RTR = CAN_RTR_DATA;
	pHeader->DLC = g_rx_dlc;
	/* Copy only copy_len bytes so callers must zero-initialize f.data beforehand. */
	for (size_t i = 0; i < g_rx_copy_len; i++) {
		aData[i] = g_rx_data[i];
	}
	return HAL_OK;
}

void vTaskNotifyGiveFromISR(TaskHandle_t xTaskToNotify, BaseType_t *pxHigherPriorityTaskWoken)
{
	(void)xTaskToNotify;
	if (pxHigherPriorityTaskWoken) *pxHigherPriorityTaskWoken = pdTRUE;
	g_notify_cnt++;
}

int SEGGER_RTT_printf(unsigned BufferIndex, const char *sFormat, ...)
{
	(void)BufferIndex;
	(void)sFormat;
	va_list ap;
	va_start(ap, sFormat);
	va_end(ap);
	return 0;
}

void can_self_test(void) { g_selftest_calls++; }

void Error_Handler(void) {}
