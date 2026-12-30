/* HAL mock, only for a syntax check of app.c */
#include <stdint.h>
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
typedef struct { int x; } GPIO_TypeDef;
typedef struct { int x; } TIM_TypeDef; typedef struct { int x; } ADC_TypeDef; typedef struct { int x; } USART_TypeDef;
typedef struct { TIM_TypeDef *Instance; int Channel; uint32_t ARR, CCR; } TIM_HandleTypeDef;
typedef struct { ADC_TypeDef *Instance; } ADC_HandleTypeDef;
typedef struct { USART_TypeDef *Instance; } UART_HandleTypeDef;
extern TIM_TypeDef *TIM2, *TIM6; extern USART_TypeDef *LPUART1; extern GPIO_TypeDef *GPIOA, *GPIOC;
#define HAL_TIM_ACTIVE_CHANNEL_3 4
#define TIM_CHANNEL_1 0
#define TIM_CHANNEL_3 8
#define ADC_SINGLE_ENDED 0
#define FAN_ON_GPIO_Port GPIOA
#define FAN_ON_Pin 0x100
#define B1_GPIO_Port GPIOC
#define B1_Pin 0x2000
#define LD2_GPIO_Port GPIOA
#define LD2_Pin 0x20
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->ARR)
#define __HAL_TIM_SET_COMPARE(h,ch,v) ((h)->CCR=(v))
void HAL_GPIO_WritePin(GPIO_TypeDef*, uint16_t, GPIO_PinState);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef*, uint16_t);
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef*, uint32_t);
int HAL_UART_Transmit(UART_HandleTypeDef*, const uint8_t*, uint16_t, uint32_t);
int HAL_UART_Receive_IT(UART_HandleTypeDef*, uint8_t*, uint16_t);
int HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef*, uint32_t);
int HAL_ADC_Start_DMA(ADC_HandleTypeDef*, uint32_t*, uint32_t);
int HAL_TIM_PWM_Start(TIM_HandleTypeDef*, uint32_t);
int HAL_TIM_IC_Start_IT(TIM_HandleTypeDef*, uint32_t);
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef*);
