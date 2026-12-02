#pragma once

#include "stm32f4xx_hal.h"
#include "bsp_can.h"
#include "bsp_tim.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STUB_MAX_TX_LOG 64

typedef struct {
	uint32_t std_id;
	uint32_t dlc;
	uint8_t  data[8];
} StubTxRecord;

void stub_reset_all(void);
void stub_set_tick(uint32_t tick_ms);
void stub_advance_tick(uint32_t delta_ms);

void stub_can_set_rx_message(HAL_StatusTypeDef rc, uint32_t std_id, uint32_t dlc,
                             const uint8_t *data, size_t copy_len);
void stub_can_set_tx_fail(int fail);
size_t stub_can_tx_count(void);
const StubTxRecord *stub_can_tx_at(size_t idx);
void stub_can_clear_tx_log(void);
uint32_t stub_notify_count(void);
int stub_can_selftest_calls(void);

uint8_t stub_gpio_read_pin(const GPIO_TypeDef *port, uint16_t pin);

#ifdef __cplusplus
}
#endif
