/*
 * Gesture-controlled robot car — application finite state machine.
 * STM32F407 Discovery | IAR + STM32 SPL
 *
 * Bluetooth module and motor driver each have their own .c/.h pair.
 * The high-level command handling, state transitions, turn decisions,
 * speed settings and timeouts are intentionally visible in this file.
 */
#include "stm32f4xx.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"
#include "bluetooth.h"
#include "motor_driver.h"

#define DRIVE_SPEED         70U
#define TURN_SPEED          60U
#define TIMEBASE_HZ         10000U
#define TICKS_PER_MS        (TIMEBASE_HZ / 1000U)
#define COMMAND_TIMEOUT_MS  500U
#define DIRECTION_PAUSE_MS  50U

/* The five operating states of the robot car. */
typedef enum
{
    CAR_STOP,
    CAR_FORWARD,
    CAR_BACKWARD,
    CAR_LEFT,
    CAR_RIGHT
} CarState;

static CarState current_state = CAR_STOP;
static CarState requested_state = CAR_STOP;
static uint32_t last_command_tick;
static uint32_t stopped_tick;

/* Timer clocks: STM32F407 doubles PCLKx for timers when APBx prescaler != 1. */
static uint32_t TimerClock_APB1(void)
{
    RCC_ClocksTypeDef clocks;
    RCC_GetClocksFreq(&clocks);

    if (clocks.PCLK1_Frequency == clocks.HCLK_Frequency)
        return clocks.PCLK1_Frequency;

    return clocks.PCLK1_Frequency * 2U;
}

static void Timebase_Init(void)
{
    TIM_TimeBaseInitTypeDef base;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseStructInit(&base);
    base.TIM_Prescaler = (uint16_t)(TimerClock_APB1() / TIMEBASE_HZ - 1U);
    base.TIM_Period = 0xFFFFFFFFU;       /* TIM2 is a 32-bit timer */
    base.TIM_CounterMode = TIM_CounterMode_Up;
    base.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &base);
    TIM_SetCounter(TIM2, 0U);
    TIM_Cmd(TIM2, ENABLE);
}


/* Decode a received character into the next requested state.
 * Valid command bytes renew the Bluetooth watchdog.
 */
static void Car_ProcessCommand(uint8_t command, uint32_t now)
{
    if (command >= 'a' && command <= 'z')
        command = (uint8_t)(command - 'a' + 'A');

    switch (command)
    {
        case 'F': requested_state = CAR_FORWARD;  break;
        case 'B': requested_state = CAR_BACKWARD; break;
        case 'L': requested_state = CAR_LEFT;     break;
        case 'R': requested_state = CAR_RIGHT;    break;
        case 'S': requested_state = CAR_STOP;     break;

        case '\r':
        case '\n':
            return; /* Ignore terminal line endings. */

        default:
            requested_state = CAR_STOP;
            return;
    }

    last_command_tick = now;
}

/* State actions: these are the high-level movement decisions.
 * The motor driver module knows only electrical direction and PWM.
 */
static void Car_EnterState(CarState next_state, uint32_t now)
{
    switch (next_state)
    {
        case CAR_FORWARD:
            MotorDriver_Drive(MOTOR_FORWARD, MOTOR_FORWARD,
                               DRIVE_SPEED, DRIVE_SPEED);
            break;

        case CAR_BACKWARD:
            MotorDriver_Drive(MOTOR_REVERSE, MOTOR_REVERSE,
                               DRIVE_SPEED, DRIVE_SPEED);
            break;

        case CAR_LEFT:
            MotorDriver_Drive(MOTOR_REVERSE, MOTOR_FORWARD,
                               TURN_SPEED, TURN_SPEED);
            break;

        case CAR_RIGHT:
            MotorDriver_Drive(MOTOR_FORWARD, MOTOR_REVERSE,
                               TURN_SPEED, TURN_SPEED);
            break;

        case CAR_STOP:
        default:
            MotorDriver_Stop();
            next_state = CAR_STOP;
            stopped_tick = now;
            break;
    }

    current_state = next_state;
}

/* Non-blocking state transitions:
 *   STOP -> movement, after at least 50 ms disabled.
 *   movement -> STOP immediately on S, timeout, or communication error.
 *   movement -> different movement: STOP first, then the new state.
 */
static void Car_Update(uint32_t now)
{
    if (requested_state != CAR_STOP &&
        (uint32_t)(now - last_command_tick) >=
            COMMAND_TIMEOUT_MS * TICKS_PER_MS)
    {
        requested_state = CAR_STOP;
    }

    if (requested_state == current_state)
        return;

    /* All movement-to-movement changes pass through STOP first. */
    if (current_state != CAR_STOP)
        Car_EnterState(CAR_STOP, now);

    if (requested_state == CAR_STOP)
        return;

    if ((uint32_t)(now - stopped_tick) >=
            DIRECTION_PAUSE_MS * TICKS_PER_MS)
    {
        Car_EnterState(requested_state, now);
    }
}

int main(void)
{
    uint8_t command;
    uint32_t now;
    BluetoothRxStatus rx_status;

    MotorDriver_Init();
    Timebase_Init();
    Bluetooth_Init();

    /* On startup the car remains stationary until a valid command arrives. */
    now = TIM_GetCounter(TIM2);
    requested_state = CAR_STOP;
    Car_EnterState(CAR_STOP, now);
    last_command_tick = now;

    while (1)
    {
        now = TIM_GetCounter(TIM2);

        /* Main receives Bluetooth data and updates the application FSM. */
        rx_status = Bluetooth_Read(&command);

        if (rx_status == BT_RX_BYTE)
            Car_ProcessCommand(command, now);
        else if (rx_status == BT_RX_ERROR)
            requested_state = CAR_STOP;

        Car_Update(now);
    }
}
