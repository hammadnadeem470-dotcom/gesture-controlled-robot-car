/*
 * TB6612FNG motor-driver module for STM32F407 Discovery (SPL).
 * GPIO direction, standby, and TIM1 two-channel hardware PWM.
 * Application movement states are deliberately kept in main.c.
 */
#include "motor_driver.h"
#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"

#define PWM_FREQUENCY_HZ 10000U
#define LEFT_REVERSED    0U
#define RIGHT_REVERSED   0U

/* GPIO wiring (exact prototype pin assignments) */
#define AIN1_PIN GPIO_Pin_13      /* PE13 */
#define AIN2_PIN GPIO_Pin_15      /* PE15 */
#define BIN1_PIN GPIO_Pin_11      /* PB11 */
#define BIN2_PIN GPIO_Pin_13      /* PB13 */
#define STBY_PIN GPIO_Pin_7       /* PE7  */
#define MOTOR_E_PINS (AIN1_PIN | AIN2_PIN | STBY_PIN)
#define MOTOR_B_PINS (BIN1_PIN | BIN2_PIN)


static uint32_t pwm_period_counts;

static uint32_t TimerClock_APB2(void)
{
    RCC_ClocksTypeDef clocks;
    RCC_GetClocksFreq(&clocks);

    if (clocks.PCLK2_Frequency == clocks.HCLK_Frequency)
        return clocks.PCLK2_Frequency;

    return clocks.PCLK2_Frequency * 2U;
}

static void Motor_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE |
                           RCC_AHB1Periph_GPIOB, ENABLE);

    /* Load a safe initial output state before switching to output mode. */
    GPIO_ResetBits(GPIOE, MOTOR_E_PINS);
    GPIO_ResetBits(GPIOB, MOTOR_B_PINS);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_DOWN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = MOTOR_E_PINS;
    GPIO_Init(GPIOE, &gpio);

    gpio.GPIO_Pin = MOTOR_B_PINS;
    GPIO_Init(GPIOB, &gpio);

    /* PE9 and PE11 are TIM1_CH1 and TIM1_CH2, respectively. */
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource9, GPIO_AF_TIM1);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_TIM1);

    gpio.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    GPIO_Init(GPIOE, &gpio);
}

static void Motor_PWM_Init(void)
{
    TIM_TimeBaseInitTypeDef base;
    TIM_OCInitTypeDef oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    pwm_period_counts = TimerClock_APB2() / PWM_FREQUENCY_HZ;

    TIM_TimeBaseStructInit(&base);
    base.TIM_Prescaler = 0;
    base.TIM_Period = pwm_period_counts - 1U;
    base.TIM_CounterMode = TIM_CounterMode_Up;
    base.TIM_ClockDivision = TIM_CKD_DIV1;
    base.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &base);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    oc.TIM_Pulse = 0;                  /* Initially 0% duty cycle */

    TIM_OC1Init(TIM1, &oc);
    TIM_OC2Init(TIM1, &oc);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_GenerateEvent(TIM1, TIM_EventSource_Update);

    TIM_Cmd(TIM1, ENABLE);
    /* TIM1 is an advanced timer: also enable its main output (MOE). */
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
}

static void Motor_SetSpeed(uint8_t duty_a, uint8_t duty_b)
{
    if (duty_a > 100U) duty_a = 100U;
    if (duty_b > 100U) duty_b = 100U;

    TIM_SetCompare1(TIM1, (pwm_period_counts * duty_a) / 100U);
    TIM_SetCompare2(TIM1, (pwm_period_counts * duty_b) / 100U);
}

void MotorDriver_Stop(void)
{
    /* Disable the H-bridge first, then remove PWM and direction signals. */
    GPIO_ResetBits(GPIOE, STBY_PIN);
    Motor_SetSpeed(0U, 0U);
    GPIO_ResetBits(GPIOE, AIN1_PIN | AIN2_PIN);
    GPIO_ResetBits(GPIOB, BIN1_PIN | BIN2_PIN);
}

/* direction: +1 forward, -1 backward, 0 stopped. */
static void Motor_SetDirection(GPIO_TypeDef *port,
                               uint16_t in1, uint16_t in2,
                               int8_t direction, uint8_t reverse)
{
    if (reverse)
        direction = -direction;

    GPIO_ResetBits(port, in1 | in2);

    if (direction > 0)
        GPIO_SetBits(port, in1);
    else if (direction < 0)
        GPIO_SetBits(port, in2);
}

void MotorDriver_Init(void)
{
    Motor_GPIO_Init();
    Motor_PWM_Init();
    MotorDriver_Stop();
}

/* Call with a stopped driver when changing direction.
 * The application state machine guarantees a 50 ms coast interval.
 */
void MotorDriver_Drive(MotorDirection left, MotorDirection right,
                       uint8_t duty_a, uint8_t duty_b)
{
    GPIO_ResetBits(GPIOE, STBY_PIN);

    Motor_SetDirection(GPIOE, AIN1_PIN, AIN2_PIN, (int8_t)left, LEFT_REVERSED);
    Motor_SetDirection(GPIOB, BIN1_PIN, BIN2_PIN, (int8_t)right, RIGHT_REVERSED);

    Motor_SetSpeed(duty_a, duty_b);
    TIM_GenerateEvent(TIM1, TIM_EventSource_Update);
    GPIO_SetBits(GPIOE, STBY_PIN);
}
