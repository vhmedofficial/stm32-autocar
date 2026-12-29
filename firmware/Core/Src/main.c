/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : STM32F103C8T6 Autocar Firmware
 * @hardware       : Blue Pill (STM32F103C8T6), L293D, LM324 (4x Sensors),
 *                   HC-06 Bluetooth, Servo, 3x Push Buttons (2 AH, 1 AL), 2x LEDs
 ******************************************************************************
 */

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* ============================================================================
 * 1. HARDWARE PIN MAPPING (Matches Schematic)
 * ==========================================================================*/

/* Motor 1 (Left Motor - L293D Bottom Half) */
#define M1_IN2_PORT         GPIOA
#define M1_IN2_PIN          GPIO_PIN_0    /* L293D Pin 7 */
#define M1_IN1_PORT         GPIOA
#define M1_IN1_PIN          GPIO_PIN_1    /* L293D Pin 2 */
/* M1_EN1 is PA2 -> TIM2_CH3 (L293D Pin 1) */

/* Motor 2 (Right Motor - L293D Top Half) */
#define M2_IN4_PORT         GPIOB
#define M2_IN4_PIN          GPIO_PIN_6    /* L293D Pin 15 */
#define M2_IN3_PORT         GPIOB
#define M2_IN3_PIN          GPIO_PIN_7    /* L293D Pin 10 */
/* M2_EN2 is PB8 -> TIM4_CH3 (L293D Pin 9) */

/* Servo Motor: PB9 -> TIM4_CH4 */

/* 4-Channel LM324 Comparator Sensor Inputs (Left -> Right) */
#define SENS_L2_PORT        GPIOA
#define SENS_L2_PIN         GPIO_PIN_12   /* Top-Left LM324 Pin 1 (Yellow LED) */
#define SENS_L1_PORT        GPIOA
#define SENS_L1_PIN         GPIO_PIN_15   /* Bottom-Left LM324 Pin 7 (Green LED) */
#define SENS_R1_PORT        GPIOA
#define SENS_R1_PIN         GPIO_PIN_11   /* Bottom-Right LM324 Pin 8 (Blue LED) */
#define SENS_R2_PORT        GPIOB
#define SENS_R2_PIN         GPIO_PIN_12   /* Top-Right LM324 Pin 14 (Red LED) */

/* Push Buttons */
#define BTN_AH1_PORT        GPIOA
#define BTN_AH1_PIN         GPIO_PIN_6    /* Left AH Button: Active-High (Auto Mode) */
#define BTN_AH2_PORT        GPIOA
#define BTN_AH2_PIN         GPIO_PIN_7    /* Right AH Button: Active-High (BT Mode) */
#define BTN_AL_PORT         GPIOB
#define BTN_AL_PIN          GPIO_PIN_1    /* Bottom-Right AL Button: Active-Low (Stop) */

/* Status LEDs */
#define LED_AUTO_PORT       GPIOB
#define LED_AUTO_PIN        GPIO_PIN_14   /* External Yellow LED 1 (Active-High) */
#define LED_BT_PORT         GPIOB
#define LED_BT_PIN          GPIO_PIN_13   /* External Yellow LED 2 (Active-High) */
#define LED_BUILTIN_PORT    GPIOC
#define LED_BUILTIN_PIN     GPIO_PIN_13   /* Blue Pill Onboard LED (Active-Low) */

/* ============================================================================
 * 2. TUNING & CONFIGURATION CONSTANTS
 * ==========================================================================*/

/* Set to 1 if LM324 outputs HIGH when sensor detects the line, 0 if LOW */
#define SENSOR_ACTIVE_HIGH  1

/* Flip to 1 if either motor spins backward when commanded forward */
#define INVERT_MOTOR_LEFT   0
#define INVERT_MOTOR_RIGHT  0

/* PWM Period Constants */
#define TIM2_PWM_PERIOD     999U          /* 1 kHz on PA2 (1 us tick) */
#define TIM4_PWM_PERIOD     19999U        /* 50 Hz on PB8 & PB9 (1 us tick) */

/* Servo Pulse Widths (microseconds) */
#define SERVO_MIN_US        500U          /* 0 degrees */
#define SERVO_MAX_US        2500U         /* 180 degrees */
#define SERVO_CENTER_DEG    90U

/* Autonomous Line-Following PD Controller Tuning */
#define AUTO_BASE_SPEED     60            /* Base speed: 0 to 100% */
#define AUTO_KP             18.0f         /* Proportional gain */
#define AUTO_KD             10.0f         /* Derivative gain */
#define AUTO_LOOP_MS        10U           /* Control loop interval (100 Hz) */

/* Button Debounce Time */
#define BTN_DEBOUNCE_MS     50U

/* ============================================================================
 * 3. TYPES & GLOBAL STATE
 * ==========================================================================*/

typedef enum {
    MODE_IDLE = 0,
    MODE_AUTO_LINE,
    MODE_BLUETOOTH_RC
} CarMode_t;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart1;

static volatile CarMode_t current_mode   = MODE_IDLE;
static volatile uint8_t   bt_rx_byte     = 0;
static volatile uint8_t   bt_pending_cmd = 0;
static volatile bool      bt_cmd_ready   = false;

static int8_t  manual_speed   = 70;       /* Default manual speed (0-100%) */
static uint8_t servo_angle    = SERVO_CENTER_DEG;
static float   last_error     = 0.0f;

/* ============================================================================
 * 4. FUNCTION PROTOTYPES
 * ==========================================================================*/

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);

static void Motor_SetLeft(int8_t speed_pct);
static void Motor_SetRight(int8_t speed_pct);
static void Motor_Drive(int8_t left_pct, int8_t right_pct);
static void Motor_Stop(void);
static void Servo_SetAngle(uint8_t angle_deg);

static uint8_t Sensors_ReadMask(void);
static void Auto_LineFollowStep(void);
static void Bluetooth_SendString(const char *str);
static void Bluetooth_ProcessCommand(uint8_t cmd);
static void Buttons_Update(void);
static void StatusLEDs_Update(uint32_t now_ms);
static void SetMode(CarMode_t new_mode);

/* ============================================================================
 * 5. MAIN ENTRY POINT
 * ==========================================================================*/

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_TIM2_Init();
    MX_TIM4_Init();
    MX_USART1_UART_Init();

    /* Start PWM channels for Motors and Servo */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);   /* PA2 -> Motor 1 EN1 */
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);   /* PB8 -> Motor 2 EN2 */
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);   /* PB9 -> Servo Signal */

    /* Safe initial state */
    Motor_Stop();
    Servo_SetAngle(SERVO_CENTER_DEG);
    SetMode(MODE_IDLE);

    /* Start interrupt-driven Bluetooth reception */
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&bt_rx_byte, 1);
    Bluetooth_SendString("STM32 Autocar Ready. Send ? for help.\r\n");

    uint32_t last_auto_tick = HAL_GetTick();

    while (1)
    {
        uint32_t now = HAL_GetTick();

        /* 1. Check physical push buttons (AH1, AH2, AL) */
        Buttons_Update();

        /* 2. Recover UART if an overrun error occurs under heavy BT traffic */
        if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE))
        {
            __HAL_UART_CLEAR_OREFLAG(&huart1);
            HAL_UART_Receive_IT(&huart1, (uint8_t *)&bt_rx_byte, 1);
        }

        /* 3. Process incoming Bluetooth commands */
        if (bt_cmd_ready)
        {
            uint8_t cmd = bt_pending_cmd;
            bt_cmd_ready = false;
            Bluetooth_ProcessCommand(cmd);
        }

        /* 4. Run Autonomous Line-Following Loop at 100 Hz */
        if (current_mode == MODE_AUTO_LINE)
        {
            if ((now - last_auto_tick) >= AUTO_LOOP_MS)
            {
                last_auto_tick = now;
                Auto_LineFollowStep();
            }
        }

        /* 5. Update Status LEDs & Heartbeat */
        StatusLEDs_Update(now);
    }
}

/* ============================================================================
 * 6. MOTOR & SERVO DRIVERS
 * ==========================================================================*/

static int8_t ClampSpeed(int16_t val)
{
    if (val > 100)  return 100;
    if (val < -100) return -100;
    return (int8_t)val;
}

static void Motor_SetLeft(int8_t speed_pct)
{
    speed_pct = ClampSpeed(speed_pct);
#if INVERT_MOTOR_LEFT
    speed_pct = (int8_t)(-speed_pct);
#endif

    if (speed_pct > 0)
    {
        HAL_GPIO_WritePin(M1_IN1_PORT, M1_IN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(M1_IN2_PORT, M1_IN2_PIN, GPIO_PIN_RESET);
    }
    else if (speed_pct < 0)
    {
        HAL_GPIO_WritePin(M1_IN1_PORT, M1_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(M1_IN2_PORT, M1_IN2_PIN, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(M1_IN1_PORT, M1_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(M1_IN2_PORT, M1_IN2_PIN, GPIO_PIN_RESET);
    }

    uint32_t duty = ((uint32_t)abs(speed_pct) * TIM2_PWM_PERIOD) / 100U;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, duty);
}

static void Motor_SetRight(int8_t speed_pct)
{
    speed_pct = ClampSpeed(speed_pct);
#if INVERT_MOTOR_RIGHT
    speed_pct = (int8_t)(-speed_pct);
#endif

    if (speed_pct > 0)
    {
        HAL_GPIO_WritePin(M2_IN3_PORT, M2_IN3_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(M2_IN4_PORT, M2_IN4_PIN, GPIO_PIN_RESET);
    }
    else if (speed_pct < 0)
    {
        HAL_GPIO_WritePin(M2_IN3_PORT, M2_IN3_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(M2_IN4_PORT, M2_IN4_PIN, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(M2_IN3_PORT, M2_IN3_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(M2_IN4_PORT, M2_IN4_PIN, GPIO_PIN_RESET);
    }

    uint32_t duty = ((uint32_t)abs(speed_pct) * TIM4_PWM_PERIOD) / 100U;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, duty);
}

static void Motor_Drive(int8_t left_pct, int8_t right_pct)
{
    Motor_SetLeft(left_pct);
    Motor_SetRight(right_pct);
}

static void Motor_Stop(void)
{
    Motor_SetLeft(0);
    Motor_SetRight(0);
}

static void Servo_SetAngle(uint8_t angle_deg)
{
    if (angle_deg > 180U)
    {
        angle_deg = 180U;
    }
    servo_angle = angle_deg;
    uint32_t pulse_us = SERVO_MIN_US +
                        (((uint32_t)angle_deg * (SERVO_MAX_US - SERVO_MIN_US)) / 180U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, pulse_us);
}

/* ============================================================================
 * 7. SENSOR READING & AUTONOMOUS LINE-FOLLOWING (PD CONTROLLER)
 * ==========================================================================*/

static bool ReadSingleSensor(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_PinState state = HAL_GPIO_ReadPin(port, pin);
#if SENSOR_ACTIVE_HIGH
    return (state == GPIO_PIN_SET);
#else
    return (state == GPIO_PIN_RESET);
#endif
}

/**
 * Returns 4-bit mask: [bit3=L2, bit2=L1, bit1=R1, bit0=R2]
 */
static uint8_t Sensors_ReadMask(void)
{
    uint8_t mask = 0;
    if (ReadSingleSensor(SENS_L2_PORT, SENS_L2_PIN)) mask |= (1U << 3);
    if (ReadSingleSensor(SENS_L1_PORT, SENS_L1_PIN)) mask |= (1U << 2);
    if (ReadSingleSensor(SENS_R1_PORT, SENS_R1_PIN)) mask |= (1U << 1);
    if (ReadSingleSensor(SENS_R2_PORT, SENS_R2_PIN)) mask |= (1U << 0);
    return mask;
}

static void Auto_LineFollowStep(void)
{
    static const int8_t weights[4] = { -3, -1, 1, 3 }; /* L2, L1, R1, R2 */
    uint8_t mask = Sensors_ReadMask();

    int16_t weighted_sum = 0;
    uint8_t active_count = 0;

    for (uint8_t i = 0; i < 4; i++)
    {
        if (mask & (1U << (3U - i)))
        {
            weighted_sum += weights[i];
            active_count++;
        }
    }

    float error = 0.0f;
    if (active_count > 0)
    {
        error = (float)weighted_sum / (float)active_count;
    }
    else
    {
        /* Line lost: turn sharply in the direction the line was last seen */
        if (last_error < -0.5f)
        {
            Motor_Drive(-AUTO_BASE_SPEED / 2, AUTO_BASE_SPEED);
            return;
        }
        else if (last_error > 0.5f)
        {
            Motor_Drive(AUTO_BASE_SPEED, -AUTO_BASE_SPEED / 2);
            return;
        }
        else
        {
            Motor_Drive(AUTO_BASE_SPEED / 2, AUTO_BASE_SPEED / 2);
            return;
        }
    }

    float derivative = error - last_error;
    float correction = (AUTO_KP * error) + (AUTO_KD * derivative);
    last_error = error;

    int16_t left_cmd  = (int16_t)AUTO_BASE_SPEED + (int16_t)correction;
    int16_t right_cmd = (int16_t)AUTO_BASE_SPEED - (int16_t)correction;

    Motor_Drive(ClampSpeed(left_cmd), ClampSpeed(right_cmd));
}

/* ============================================================================
 * 8. BLUETOOTH HC-06 COMMAND HANDLER
 * ==========================================================================*/

static void Bluetooth_SendString(const char *str)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)str, (uint16_t)strlen(str), 100);
}

static void Bluetooth_SendStatus(void)
{
    char buf[96];
    uint8_t s = Sensors_ReadMask();
    const char *mode_str = (current_mode == MODE_AUTO_LINE)    ? "AUTO" :
                           (current_mode == MODE_BLUETOOTH_RC) ? "BT_RC" : "IDLE";

    snprintf(buf, sizeof(buf),
             "MODE:%s | SPD:%d%% | SERVO:%u | SENS:%u%u%u%u\r\n",
             mode_str, manual_speed, servo_angle,
             (s >> 3) & 1U, (s >> 2) & 1U, (s >> 1) & 1U, s & 1U);
    Bluetooth_SendString(buf);
}

static void Bluetooth_ProcessCommand(uint8_t cmd)
{
    /* Global mode & status commands work in any mode */
    switch (cmd)
    {
        case 'A': case 'a':
            SetMode(MODE_AUTO_LINE);
            Bluetooth_SendString("Mode -> AUTO LINE FOLLOW\r\n");
            return;
        case 'M': case 'm':
            SetMode(MODE_BLUETOOTH_RC);
            Bluetooth_SendString("Mode -> BLUETOOTH MANUAL\r\n");
            return;
        case 'X': case 'x':
            SetMode(MODE_IDLE);
            Bluetooth_SendString("Mode -> IDLE (STOPPED)\r\n");
            return;
        case '?':
            Bluetooth_SendStatus();
            return;
        default:
            break;
    }

    /* Speed selection ('0'..'9' = 0%..90%, 'q' = 100%) */
    if (cmd >= '0' && cmd <= '9')
    {
        manual_speed = (int8_t)((cmd - '0') * 10);
        return;
    }
    if (cmd == 'q' || cmd == 'Q')
    {
        manual_speed = 100;
        return;
    }

    /* Servo control */
    if (cmd == '[') { Servo_SetAngle(45);  return; }
    if (cmd == ']') { Servo_SetAngle(135); return; }
    if (cmd == 'C' || cmd == 'c') { Servo_SetAngle(90); return; }

    /* Movement commands only execute in Bluetooth Manual Mode */
    if (current_mode != MODE_BLUETOOTH_RC)
    {
        return;
    }

    int8_t half = manual_speed / 2;
    switch (cmd)
    {
        case 'F': case 'f': Motor_Drive(manual_speed,  manual_speed);  break;
        case 'B': case 'b': Motor_Drive(-manual_speed, -manual_speed); break;
        case 'L': case 'l': Motor_Drive(-manual_speed, manual_speed);  break;
        case 'R': case 'r': Motor_Drive(manual_speed,  -manual_speed); break;
        case 'G': case 'g': Motor_Drive(half,          manual_speed);  break; /* Fwd-Left */
        case 'I': case 'i': Motor_Drive(manual_speed,  half);          break; /* Fwd-Right */
        case 'H': case 'h': Motor_Drive(-half,         -manual_speed); break; /* Back-Left */
        case 'J': case 'j': Motor_Drive(-manual_speed, -half);         break; /* Back-Right */
        case 'S': case 's': Motor_Stop();                              break;
        default: break;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        bt_pending_cmd = bt_rx_byte;
        bt_cmd_ready   = true;
        HAL_UART_Receive_IT(&huart1, (uint8_t *)&bt_rx_byte, 1);
    }
}

/* ============================================================================
 * 9. PUSH BUTTONS & STATUS LEDs
 * ==========================================================================*/

static void SetMode(CarMode_t new_mode)
{
    current_mode = new_mode;
    last_error   = 0.0f;
    Motor_Stop();

    if (new_mode == MODE_IDLE)
    {
        Servo_SetAngle(SERVO_CENTER_DEG);
    }
}

static void Buttons_Update(void)
{
    static uint32_t last_press_ms = 0;
    uint32_t now = HAL_GetTick();

    if ((now - last_press_ms) < BTN_DEBOUNCE_MS)
    {
        return;
    }

    /* AL Button (PB1, Active-Low): Highest priority Emergency Stop */
    if (HAL_GPIO_ReadPin(BTN_AL_PORT, BTN_AL_PIN) == GPIO_PIN_RESET)
    {
        if (current_mode != MODE_IDLE)
        {
            SetMode(MODE_IDLE);
            Bluetooth_SendString("BTN_AL -> IDLE\r\n");
        }
        last_press_ms = now;
        return;
    }

    /* AH1 Button (PA6, Active-High): Autonomous Line-Following Mode */
    if (HAL_GPIO_ReadPin(BTN_AH1_PORT, BTN_AH1_PIN) == GPIO_PIN_SET)
    {
        if (current_mode != MODE_AUTO_LINE)
        {
            SetMode(MODE_AUTO_LINE);
            Bluetooth_SendString("BTN_AH1 -> AUTO\r\n");
        }
        last_press_ms = now;
        return;
    }

    /* AH2 Button (PA7, Active-High): Bluetooth RC Mode */
    if (HAL_GPIO_ReadPin(BTN_AH2_PORT, BTN_AH2_PIN) == GPIO_PIN_SET)
    {
        if (current_mode != MODE_BLUETOOTH_RC)
        {
            SetMode(MODE_BLUETOOTH_RC);
            Bluetooth_SendString("BTN_AH2 -> BT_RC\r\n");
        }
        last_press_ms = now;
        return;
    }
}

static void StatusLEDs_Update(uint32_t now_ms)
{
    static uint32_t last_blink = 0;
    static bool blink_state = false;

    if ((now_ms - last_blink) >= 500U)
    {
        last_blink = now_ms;
        blink_state = !blink_state;
        HAL_GPIO_TogglePin(LED_BUILTIN_PORT, LED_BUILTIN_PIN);
    }

    switch (current_mode)
    {
        case MODE_AUTO_LINE:
            HAL_GPIO_WritePin(LED_AUTO_PORT, LED_AUTO_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(LED_BT_PORT,   LED_BT_PIN,   GPIO_PIN_RESET);
            break;

        case MODE_BLUETOOTH_RC:
            HAL_GPIO_WritePin(LED_AUTO_PORT, LED_AUTO_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(LED_BT_PORT,   LED_BT_PIN,   GPIO_PIN_SET);
            break;

        case MODE_IDLE:
        default:
            HAL_GPIO_WritePin(LED_AUTO_PORT, LED_AUTO_PIN,
                              blink_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
            HAL_GPIO_WritePin(LED_BT_PORT,   LED_BT_PIN,
                              blink_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
            break;
    }
}

/* ============================================================================
 * 10. PERIPHERAL INITIALIZATION (72 MHz Clock, GPIO, TIM2, TIM4, USART1)
 * ==========================================================================*/

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* 8 MHz External Crystal -> PLL x9 -> 72 MHz SYSCLK */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;   /* 72 MHz */
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;     /* 36 MHz (Timers = 72 MHz) */
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;     /* 72 MHz */

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* CRITICAL: Disable JTAG to free PA15 for Sensor Input (keeps SWD active) */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    /* Default output levels */
    HAL_GPIO_WritePin(GPIOA, M1_IN1_PIN | M1_IN2_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, M2_IN3_PIN | M2_IN4_PIN | LED_AUTO_PIN | LED_BT_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_BUILTIN_PORT, LED_BUILTIN_PIN, GPIO_PIN_SET); /* Active-Low OFF */

    /* Motor 1 Direction Outputs (PA0, PA1) */
    GPIO_InitStruct.Pin   = M1_IN1_PIN | M1_IN2_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Motor 2 Direction Outputs (PB6, PB7) & External LEDs (PB13, PB14) */
    GPIO_InitStruct.Pin   = M2_IN3_PIN | M2_IN4_PIN | LED_AUTO_PIN | LED_BT_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Onboard LED (PC13) */
    GPIO_InitStruct.Pin   = LED_BUILTIN_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_BUILTIN_PORT, &GPIO_InitStruct);

    /* Sensor Inputs on GPIOA (PA11, PA12, PA15) & AH Buttons (PA6, PA7) */
    GPIO_InitStruct.Pin   = SENS_R1_PIN | SENS_L2_PIN | SENS_L1_PIN |
                            BTN_AH1_PIN | BTN_AH2_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_NOPULL; /* External resistors already on PCB */
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Sensor Input on GPIOB (PB12) & AL Button (PB1) */
    GPIO_InitStruct.Pin   = SENS_R2_PIN | BTN_AL_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_NOPULL; /* External resistors already on PCB */
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

static void MX_TIM2_Init(void)
{
    TIM_OC_InitTypeDef sConfigOC = {0};
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA2 -> TIM2_CH3 (Motor 1 EN1) */
    GPIO_InitStruct.Pin   = GPIO_PIN_2;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 71;              /* 72 MHz / 72 = 1 MHz */
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = TIM2_PWM_PERIOD; /* 1 kHz PWM */
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }

    sConfigOC.OCMode     = TIM_OCMODE_PWM1;
    sConfigOC.Pulse      = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
    {
        Error_Handler();
    }
}

static void MX_TIM4_Init(void)
{
    TIM_OC_InitTypeDef sConfigOC = {0};
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB8 -> TIM4_CH3 (Motor 2 EN2), PB9 -> TIM4_CH4 (Servo) */
    GPIO_InitStruct.Pin   = GPIO_PIN_8 | GPIO_PIN_9;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    htim4.Instance               = TIM4;
    htim4.Init.Prescaler         = 71;              /* 72 MHz / 72 = 1 MHz (1 us) */
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = TIM4_PWM_PERIOD; /* 20 ms -> 50 Hz */
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
    {
        Error_Handler();
    }

    sConfigOC.OCMode     = TIM_OCMODE_PWM1;
    sConfigOC.Pulse      = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }
}

static void MX_USART1_UART_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA9 -> USART1_TX */
    GPIO_InitStruct.Pin   = GPIO_PIN_9;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA10 -> USART1_RX */
    GPIO_InitStruct.Pin  = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 9600;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(USART1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
