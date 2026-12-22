#ifndef TEST_F4_REGS_H
#define TEST_F4_REGS_H
#include <stdint.h>

typedef struct { uint32_t CR1, CCER, CCMR1, DIER, SR, ARR, CCR1, EGR, CNT; } TestTimer_t;
typedef struct { uint32_t BSRR, MODER, IDR, PUPDR; } TestPort_t;
typedef struct { uint32_t CYCCNT; uint32_t CTRL; } TestClock_t;
static TestTimer_t pulse, encoder_timer;
static TestPort_t port_a, port_b;
static TestClock_t cycles;
static struct { uint32_t PR, IMR; } exti;
static struct { uint32_t DEMCR; } debug;
static uint32_t clock_ms, primask, clears, feeds;
static TestClock_t *clock_read(void) { cycles.CYCCNT += 4U; return &cycles; }
#define TIM1 (&encoder_timer)
#define TIM5 (&pulse)
#define GPIOA (&port_a)
#define GPIOB (&port_b)
#define EXTI (&exti)
#define CoreDebug (&debug)
#define DWT clock_read()
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define GPIO_PIN_0 1U
#define GPIO_PIN_1 2U
#define GPIO_PIN_2 4U
#define GPIO_PIN_4 16U
#define GPIO_PIN_12 4096U
#define GPIO_PIN_13 8192U
#define EXTI_IMR_MR13 8192U
#define TIM_CR1_CEN 1U
#define TIM_CCER_CC1E 1U
#define TIM_SR_CC1IF 2U
#define TIM_CR1_ARPE 128U
#define TIM_CR1_URS 4U
#define TIM_CCMR1_OC1PE 8U
#define TIM_DIER_CC1IE 2U
#define TIM_EGR_UG 1U
#define SystemCoreClock 168000000U
#define __get_PRIMASK() primask
#define __set_PRIMASK(x) (primask = (x))
#define __disable_irq() (primask = 1U)
#define __DMB() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define NVIC_ClearPendingIRQ(x) (++clears)
#define HAL_OK 0
#define HAL_TIM_Encoder_Start(h, c) HAL_OK
#define HAL_GetTick() clock_ms
#define HAL_IWDG_Refresh(h) (++feeds)
#endif
