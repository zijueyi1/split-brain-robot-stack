#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	HAL_OK = 0,
	HAL_ERROR = 1,
	HAL_BUSY = 2,
	HAL_TIMEOUT = 3
} HAL_StatusTypeDef;

typedef enum {
	DISABLE = 0,
	ENABLE = 1
} FunctionalState;

typedef enum {
	GPIO_PIN_RESET = 0,
	GPIO_PIN_SET = 1
} GPIO_PinState;

#define GPIO_PIN_0   ((uint16_t)0x0001U)
#define GPIO_PIN_1   ((uint16_t)0x0002U)
#define GPIO_PIN_2   ((uint16_t)0x0004U)
#define GPIO_PIN_3   ((uint16_t)0x0008U)
#define GPIO_PIN_4   ((uint16_t)0x0010U)
#define GPIO_PIN_5   ((uint16_t)0x0020U)
#define GPIO_PIN_6   ((uint16_t)0x0040U)
#define GPIO_PIN_7   ((uint16_t)0x0080U)
#define GPIO_PIN_8   ((uint16_t)0x0100U)
#define GPIO_PIN_9   ((uint16_t)0x0200U)
#define GPIO_PIN_10  ((uint16_t)0x0400U)
#define GPIO_PIN_11  ((uint16_t)0x0800U)
#define GPIO_PIN_12  ((uint16_t)0x1000U)
#define GPIO_PIN_13  ((uint16_t)0x2000U)
#define GPIO_PIN_14  ((uint16_t)0x4000U)
#define GPIO_PIN_15  ((uint16_t)0x8000U)

typedef struct {
	volatile uint32_t ODR;
} GPIO_TypeDef;

extern GPIO_TypeDef stub_gpioa;
extern GPIO_TypeDef stub_gpiob;
extern GPIO_TypeDef stub_gpioc;
extern GPIO_TypeDef stub_gpiod;

#define GPIOA (&stub_gpioa)
#define GPIOB (&stub_gpiob)
#define GPIOC (&stub_gpioc)
#define GPIOD (&stub_gpiod)

typedef struct {
	volatile uint32_t CNT;
	volatile uint32_t CCR[4];
} TIM_TypeDef;

typedef struct {
	TIM_TypeDef *Instance;
} TIM_HandleTypeDef;

#define TIM_CHANNEL_1    0x00000000U
#define TIM_CHANNEL_2    0x00000004U
#define TIM_CHANNEL_3    0x00000008U
#define TIM_CHANNEL_4    0x0000000CU
#define TIM_CHANNEL_ALL  0x0000003CU

#define __HAL_TIM_SET_COMPARE(htim, channel, compare) \
	((htim)->Instance->CCR[((channel) >> 2U) & 3U] = (uint32_t)(compare))
#define __HAL_TIM_GET_COUNTER(htim) ((htim)->Instance->CNT)

typedef struct {
	volatile uint32_t TSR;
	volatile uint32_t ESR;
} CAN_TypeDef;

typedef struct {
	unsigned long Prescaler;
} CAN_InitTypeDef;

typedef struct {
	CAN_TypeDef *Instance;
	CAN_InitTypeDef Init;
} CAN_HandleTypeDef;

typedef struct {
	uint32_t StdId;
	uint32_t ExtId;
	uint32_t IDE;
	uint32_t RTR;
	uint32_t DLC;
	FunctionalState TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

typedef struct {
	uint32_t StdId;
	uint32_t ExtId;
	uint32_t IDE;
	uint32_t RTR;
	uint32_t DLC;
	uint32_t Timestamp;
	uint32_t FilterMatchIndex;
} CAN_RxHeaderTypeDef;

typedef struct {
	uint32_t FilterIdHigh;
	uint32_t FilterIdLow;
	uint32_t FilterMaskIdHigh;
	uint32_t FilterMaskIdLow;
	uint32_t FilterFIFOAssignment;
	uint32_t FilterBank;
	uint32_t FilterMode;
	uint32_t FilterScale;
	uint32_t FilterActivation;
	uint32_t SlaveStartFilterBank;
} CAN_FilterTypeDef;

#define CAN_ID_STD                   0x00000000U
#define CAN_RTR_DATA                 0x00000000U
#define CAN_TSR_RQCP0                0x00000001U
#define CAN_RX_FIFO0                 0x00000000U
#define CAN_FILTERMODE_IDMASK        0x00000000U
#define CAN_FILTERSCALE_32BIT        0x00000001U
#define CAN_IT_RX_FIFO0_MSG_PENDING  0x00000002U

typedef struct {
	volatile uint32_t APB1RSTR;
} RCC_TypeDef;

extern RCC_TypeDef stub_rcc;
#define RCC (&stub_rcc)
#define RCC_APB1RSTR_CAN1RST (1U << 25)
#define __HAL_RCC_CAN1_CLK_ENABLE() ((void)0)
#define __NOP() ((void)0)
#define READ_REG(REG) (REG)
#define SET_BIT(REG, BIT) ((REG) |= (BIT))
#define CLEAR_BIT(REG, BIT) ((REG) &= ~(BIT))

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t Channel);
uint32_t HAL_GetTick(void);

HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, const CAN_FilterTypeDef *sFilterConfig);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t ActiveITs);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *pHeader,
                                       const uint8_t aData[], uint32_t *pTxMailbox);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t RxFifo,
                                       CAN_RxHeaderTypeDef *pHeader, uint8_t aData[]);

#ifdef __cplusplus
}
#endif
