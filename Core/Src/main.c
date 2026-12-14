/* USER CODE BEGIN Header */
/*
 * EFIKA Knauf robot -- STM32 site firmware + OTA hooks (APP_VERSION in efika_app_ota.h)
 * Based on the site main.c (FAULT state, watchdog, 10-min move timeouts). Added:
 *   - runs behind the EFIKA bootloader: linker ORIGIN 0x08008000, VTOR set first in main()
 *   - CMD:FWUPDATE (IDLE / DONE / FAULT only): stops motors + brush, answers
 *     DBG:FWUPDATE_OK and restarts into the bootloader; otherwise DBG:FWUPDATE_REFUSED
 *   - telemetry ends with FC,SF,M3,SCH,RTC,RST (keys ESP32 3.4.0+ already reads) and FW
 *   - marks itself healthy after 60 s (bootloader 1.1 rolls back otherwise)
 * Linker: RAM LENGTH = 56K, FLASH ORIGIN = 0x8008000, LENGTH = 96K
 */
/* USER CODE END Header */
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "efika_app_ota.h"      /* bootloader hooks + APP_VERSION */
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */
typedef enum {
    STATE_IDLE = 0,
    STATE_STARTUP_HOMING,
    STATE_STOP_AFTER_HOMING,
    STATE_FORWARD,
    STATE_STOP_AFTER_END,
    STATE_BACKWARD,
    STATE_STOP_AFTER_HOME,
    STATE_WASH_PAUSE,
    STATE_DONE,
    STATE_FAULT
} RobotState_t;
typedef struct { uint8_t hour, minute, second; } RtcTime_t;
/* USER CODE END PTD */

/* USER CODE BEGIN PD */
#define DIR_M1_PORT       GPIOC
#define DIR_M1_PIN        GPIO_PIN_11
#define DIR_M2_PORT       GPIOC
#define DIR_M2_PIN        GPIO_PIN_10
#define RELAY_M3_A_PORT   GPIOC
#define RELAY_M3_A_PIN    GPIO_PIN_4
#define RELAY_M3_B_PORT   GPIOC
#define RELAY_M3_B_PIN    GPIO_PIN_5
#define RELAY_CHG_PORT    GPIOC
#define RELAY_CHG_PIN     GPIO_PIN_3
#define HOME1_PORT        GPIOA
#define HOME1_PIN         GPIO_PIN_12
#define HOME2_PORT        GPIOA
#define HOME2_PIN         GPIO_PIN_15
#define END1_PORT         GPIOB
#define END1_PIN          GPIO_PIN_2
#define END2_PORT         GPIOB
#define END2_PIN          GPIO_PIN_4
#define WASH_PORT         GPIOB
#define WASH_PIN          GPIO_PIN_5
#define PWM_CH_M1            TIM_CHANNEL_3
#define PWM_CH_M2            TIM_CHANNEL_4
#define TIM3_ARR             4199U
#define MOTORS_BASE_COMPARE  (TIM3_ARR - 2000U)
#define MOTORS_STOP_COMPARE  TIM3_ARR
#define ENC_MID              0x8000U
#define ENC_ARR              0xFFFFU
#define ENC_IC_FILTER        4U
#define SYNC_POSITION_KP          2.0f
#define SYNC_SPEED_KP             40.0f
#define SYNC_POSITION_KI          0.003f
#define SYNC_INTEGRAL_MAX         400.0f
#define SYNC_POSITION_DEADBAND    3
#define SYNC_SPEED_DEADBAND       1
#define SYNC_MAX_CORRECTION       1500
#define SYNC_SLEW                 300
#define SYNC_FAULT_LOOPS          300
#define ENC_WARMUP_LOOPS          25
#define ENC_POL_MIN_COUNTS        4
#define STALL_TIMEOUT_MS          1500
#define SOFT_START_MS             1500U
#define SYNC_ENABLE               1
#define BAT_DIVIDER_RATIO    342
#define ADC_VREF_MV          3300
#define ADC_MAX              4095
#define BAT_LOW_MV           22000
#define BAT_HIGH_MV          28500
#define BAT_START_MV         24000
#define DS3231_ADDR          (0x68 << 1)
#define EEPROM_ADDR          (0x57 << 1)
#define EEPROM_MAGIC         0xEF
#define EEPROM_SCH_ADDR      0x0000
#define STOP_AFTER_END_MS    10000U
#define STOP_AFTER_HOME_MS   10000U
#define WASH_PAUSE_MS        120000U
#define TELEMETRY_MS         1000U
#define MAX_WASH_COUNT       3
#define USE_RTC              1
#define USE_WDG              1
#define WDG_PRESCALER_REG    5U
#define WDG_RELOAD           1000U
#define HOMING_TIMEOUT_MS    600000U
#define FORWARD_TIMEOUT_MS   600000U
#define BACKWARD_TIMEOUT_MS  600000U
#define FAULT_NONE           0
#define FAULT_HOMING_TIMEOUT 1
#define FAULT_FORWARD_TIMEOUT 2
#define FAULT_BACKWARD_TIMEOUT 3
#define RTC_SET_ON_BOOT      0
#define RTC_BOOT_H           11
#define RTC_BOOT_M           0
#define RTC_BOOT_S           0
/* USER CODE END PD */

/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* USER CODE BEGIN PV */
static volatile RobotState_t state = STATE_IDLE;
static uint32_t move_timer = 0;
volatile uint8_t  dbg_fault_code   = FAULT_NONE;
volatile uint8_t  dbg_reset_cause  = 0;
volatile uint32_t dbg_move_ms      = 0;
volatile uint8_t  dbg_home1          = 0;
volatile uint8_t  dbg_home2          = 0;
volatile uint8_t  dbg_end1           = 0;
volatile uint8_t  dbg_end2           = 0;
volatile uint8_t  dbg_wash           = 0;
volatile uint8_t  dbg_rtc_hour       = 0;
volatile uint8_t  dbg_rtc_minute     = 0;
volatile uint8_t  dbg_rtc_second     = 0;
volatile uint8_t  dbg_rtc_ok         = 0;
volatile uint8_t  dbg_i2c_found_count    = 0;
volatile uint8_t  dbg_i2c_found_addr[8]  = {0};
volatile uint8_t  dbg_rtc_present        = 0;
volatile uint8_t  dbg_rtc_osf            = 0xFF;
volatile uint32_t dbg_rtc_fail_count     = 0;
volatile uint8_t  dbg_sched_hour         = 0;
volatile uint8_t  dbg_sched_minute       = 0;
volatile uint8_t  dbg_sched_done         = 0;
volatile uint32_t dbg_loop           = 0;
volatile int32_t  dbg_enc_m1         = 0;
volatile int32_t  dbg_enc_m2         = 0;
volatile int32_t  dbg_enc_d1         = 0;
volatile int32_t  dbg_enc_d2         = 0;
volatile int32_t  dbg_enc_error      = 0;
volatile int32_t  dbg_pid_correction = 0;
volatile int32_t  dbg_enc_raw1        = 0;
volatile int32_t  dbg_enc_raw2        = 0;
volatile int32_t  dbg_enc_pol1        = 1;
volatile int32_t  dbg_enc_pol2        = 1;
volatile uint8_t  dbg_sync_fault      = 0;
static uint8_t  sched_hour   = 11;
static uint8_t  sched_minute = 0;
static uint8_t  sched_done   = 0;
static uint16_t bat_mv        = 0;
static uint8_t  bat_soc       = 0;
static uint8_t  charging      = 0;
static uint8_t  current_dir   = 0;
static uint32_t state_timer   = 0;
static uint8_t  cleaner_active = 0;
static uint32_t motors_timer   = 0;
static uint8_t  motors_active  = 0;
static uint32_t ramp_timer     = 0;
static uint8_t  ramping_down   = 0;
static uint32_t current_compare = 0;
static uint8_t  wash_count    = 0;
static float    pid_integral   = 0.0f;
static float    pid_last_err   = 0.0f;
static uint8_t  enc_reset_flag = 0;
static uint8_t  enc_skip       = 0;
static int32_t  enc_position_m1 = 0;
static int32_t  enc_position_m2 = 0;
static int32_t  enc_pol1        = 1;
static int32_t  enc_pol2        = 1;
static int32_t  enc_warm1       = 0;
static int32_t  enc_warm2       = 0;
static int32_t  sync_prog1      = 0;
static int32_t  sync_prog2      = 0;
static int32_t  sync_corr_prev  = 0;
static uint16_t sync_sat_count  = 0;
static uint8_t  sync_fault      = 0;
static uint32_t stall_timer_m1 = 0;
static uint32_t stall_timer_m2 = 0;
static uint8_t          rx_byte    = 0;
static char             rx_buf[64] = {0};
static volatile uint8_t rx_idx    = 0;
static volatile uint8_t line_ready = 0;
static char             line_buf[64] = {0};
static uint32_t         telem_tick  = 0;
/* USER CODE END PV */

void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void     Sensor_GPIO_Init(void);
static uint8_t  Home_Triggered(void);
static uint8_t  End_Triggered(void);
static uint8_t  Wash_Triggered(void);
static void     Encoder_Reset(void);
static void     All_Backward(void);
static void     All_Stop(void);
static void     Motors_RampDown(void);
static uint8_t  Motors_RampTick(void);
static void     Charging_Set(uint8_t on);
static uint16_t Battery_ReadMv(void);
static uint8_t  Battery_SOC(uint16_t mv);
static uint8_t  Bcd2Dec(uint8_t b);
static uint8_t  Dec2Bcd(uint8_t d);
static void     RTC_SetTime(uint8_t h, uint8_t m, uint8_t s);
static void     RTC_GetTime(RtcTime_t *t);
static void     Schedule_Save(uint8_t hour, uint8_t minute);
static void     Schedule_Load(void);
static void     Telemetry_Send(RtcTime_t *t);
static void     Cmd_Process(const char *cmd);
static void     StateMachine_Run(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
static void Reset_CauseRead(void)
{
    uint32_t csr = RCC->CSR;
    if      (csr & RCC_CSR_IWDGRSTF) dbg_reset_cause = 1;
    else if (csr & RCC_CSR_BORRSTF)  dbg_reset_cause = 2;
    else if (csr & RCC_CSR_PORRSTF)  dbg_reset_cause = 2;
    else if (csr & RCC_CSR_SFTRSTF)  dbg_reset_cause = 4;
    else if (csr & RCC_CSR_PINRSTF)  dbg_reset_cause = 3;
    else                             dbg_reset_cause = 0;
    RCC->CSR |= RCC_CSR_RMVF;
}

static void Watchdog_Init(void)
{
#if USE_WDG
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR  = 0xCCCCU;
    IWDG->KR  = 0x5555U;
    IWDG->PR  = WDG_PRESCALER_REG;
    IWDG->RLR = WDG_RELOAD;
    uint32_t t0 = HAL_GetTick();
    while ((IWDG->SR != 0U) && ((HAL_GetTick() - t0) < 100U)) { }
    IWDG->KR  = 0xAAAAU;
#endif
}

static void Watchdog_Kick(void)
{
#if USE_WDG
    IWDG->KR = 0xAAAAU;
#endif
}

static void Sensor_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode  = GPIO_MODE_INPUT;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pull = GPIO_NOPULL;
    g.Pin = HOME1_PIN; HAL_GPIO_Init(HOME1_PORT, &g);
    g.Pin = HOME2_PIN; HAL_GPIO_Init(HOME2_PORT, &g);
    g.Pin = END1_PIN;  HAL_GPIO_Init(END1_PORT,  &g);
    g.Pin = END2_PIN;  HAL_GPIO_Init(END2_PORT,  &g);
    g.Pull = GPIO_PULLDOWN;
    g.Pin  = WASH_PIN; HAL_GPIO_Init(WASH_PORT, &g);
}

static uint8_t Home_Triggered(void)
{
    uint8_t h1 = (HAL_GPIO_ReadPin(HOME1_PORT, HOME1_PIN) == GPIO_PIN_RESET) ? 1 : 0;
    uint8_t h2 = (HAL_GPIO_ReadPin(HOME2_PORT, HOME2_PIN) == GPIO_PIN_RESET) ? 1 : 0;
    dbg_home1 = h1; dbg_home2 = h2;
    return (h1 && h2) ? 1 : 0;
}

static uint8_t End_Triggered(void)
{
    uint8_t e1 = (HAL_GPIO_ReadPin(END1_PORT, END1_PIN) == GPIO_PIN_RESET) ? 1 : 0;
    uint8_t e2 = (HAL_GPIO_ReadPin(END2_PORT, END2_PIN) == GPIO_PIN_RESET) ? 1 : 0;
    dbg_end1 = e1; dbg_end2 = e2;
    return (e1 && e2) ? 1 : 0;
}

static uint8_t Wash_Triggered(void)
{
    uint8_t w = (HAL_GPIO_ReadPin(WASH_PORT, WASH_PIN) == GPIO_PIN_SET) ? 1 : 0;
    dbg_wash = w;
    return w;
}

static uint32_t soft_t0 = 0;

static void Encoder_Reset(void)
{
    soft_t0 = HAL_GetTick();
    __HAL_TIM_SET_COUNTER(&htim1, ENC_MID);
    __HAL_TIM_SET_COUNTER(&htim2, ENC_MID);
    pid_integral = 0.0f;
    pid_last_err = 0.0f;
    dbg_enc_m1 = 0;
    dbg_enc_m2 = 0;
    dbg_enc_d1 = 0;
    dbg_enc_d2 = 0;
    dbg_enc_error = 0;
    dbg_pid_correction = 0;
    dbg_enc_raw1 = ENC_MID;
    dbg_enc_raw2 = ENC_MID;
    enc_position_m1 = 0;
    enc_position_m2 = 0;
    enc_reset_flag = 1;
    enc_skip = ENC_WARMUP_LOOPS;
    enc_warm1 = 0;
    enc_warm2 = 0;
    sync_prog1 = 0;
    sync_prog2 = 0;
    sync_corr_prev = 0;
    sync_sat_count = 0;
    sync_fault = 0;
    dbg_sync_fault = 0;
    stall_timer_m1 = 0;
    stall_timer_m2 = 0;
}

static void Motors_ApplyPID(uint8_t forward)
{
    {
        uint32_t el = HAL_GetTick() - soft_t0;
        if (el < SOFT_START_MS)
        {
            uint32_t ccr = TIM3_ARR - ((TIM3_ARR - MOTORS_BASE_COMPARE) * el) / SOFT_START_MS;
            __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, ccr);
            __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, ccr);
            enc_reset_flag = 1;
            return;
        }
    }
#if !SYNC_ENABLE
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_BASE_COMPARE);
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_BASE_COMPARE);
    return;
#endif
    static uint16_t prev1 = ENC_MID;
    static uint16_t prev2 = ENC_MID;
    const int32_t dir_sgn = forward ? 1 : -1;
    uint16_t cnt1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    uint16_t cnt2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    dbg_enc_raw1 = cnt1;
    dbg_enc_raw2 = cnt2;
    if (enc_reset_flag)
    {
        prev1 = cnt1;
        prev2 = cnt2;
        enc_reset_flag = 0;
        pid_integral = 0.0f;
        pid_last_err = 0.0f;
        enc_skip = ENC_WARMUP_LOOPS;
        enc_warm1 = 0;
        enc_warm2 = 0;
        dbg_enc_m1 = 0;
        dbg_enc_m2 = 0;
        dbg_enc_d1 = 0;
        dbg_enc_d2 = 0;
        dbg_enc_error = 0;
        dbg_pid_correction = 0;
        __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_BASE_COMPARE);
        __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_BASE_COMPARE);
        return;
    }
    if (enc_skip > 0)
    {
        enc_warm1 += (int32_t)(int16_t)(uint16_t)(cnt1 - prev1);
        enc_warm2 += (int32_t)(int16_t)(uint16_t)(cnt2 - prev2);
        prev1 = cnt1;
        prev2 = cnt2;
        enc_skip--;
        if (enc_skip == 0)
        {
            if (enc_warm1 >= ENC_POL_MIN_COUNTS || enc_warm1 <= -ENC_POL_MIN_COUNTS)
                enc_pol1 = ((enc_warm1 * dir_sgn) > 0) ? 1 : -1;
            if (enc_warm2 >= ENC_POL_MIN_COUNTS || enc_warm2 <= -ENC_POL_MIN_COUNTS)
                enc_pol2 = ((enc_warm2 * dir_sgn) > 0) ? 1 : -1;
            dbg_enc_pol1 = enc_pol1;
            dbg_enc_pol2 = enc_pol2;
        }
        __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_BASE_COMPARE);
        __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_BASE_COMPARE);
        return;
    }
    int16_t d1 = (int16_t)((uint16_t)(cnt1 - prev1));
    int16_t d2 = (int16_t)((uint16_t)(cnt2 - prev2));
    prev1 = cnt1;
    prev2 = cnt2;
    enc_position_m1 += (int32_t)d1;
    enc_position_m2 += (int32_t)d2;
    dbg_enc_m1 = enc_position_m1;
    dbg_enc_m2 = enc_position_m2;
    dbg_enc_d1 = d1;
    dbg_enc_d2 = d2;
    int32_t n1 = (int32_t)d1 * enc_pol1 * dir_sgn;
    int32_t n2 = (int32_t)d2 * enc_pol2 * dir_sgn;
    sync_prog1 += n1;
    sync_prog2 += n2;
    int32_t position_error = sync_prog1 - sync_prog2;
    int32_t speed_error    = n1 - n2;
    if (position_error > -SYNC_POSITION_DEADBAND &&
        position_error <  SYNC_POSITION_DEADBAND)
        position_error = 0;
    if (speed_error > -SYNC_SPEED_DEADBAND &&
        speed_error <  SYNC_SPEED_DEADBAND)
        speed_error = 0;
    dbg_enc_error = position_error;
    pid_integral += SYNC_POSITION_KI * (float)position_error;
    if (pid_integral >  SYNC_INTEGRAL_MAX) pid_integral =  SYNC_INTEGRAL_MAX;
    if (pid_integral < -SYNC_INTEGRAL_MAX) pid_integral = -SYNC_INTEGRAL_MAX;
    float correction_f =
            (SYNC_POSITION_KP * (float)position_error) +
            (SYNC_SPEED_KP    * (float)speed_error) +
            pid_integral;
    int32_t target = (int32_t)correction_f;
    if (target >  SYNC_MAX_CORRECTION) target =  SYNC_MAX_CORRECTION;
    if (target < -SYNC_MAX_CORRECTION) target = -SYNC_MAX_CORRECTION;
    if (target >= SYNC_MAX_CORRECTION || target <= -SYNC_MAX_CORRECTION)
    {
        if (sync_sat_count < 65535U) sync_sat_count++;
    }
    else
    {
        sync_sat_count = 0;
    }
    if (sync_sat_count >= SYNC_FAULT_LOOPS) sync_fault = 1;
    if (sync_fault) { target = 0; pid_integral = 0.0f; }
    dbg_sync_fault = sync_fault;
    int32_t step = target - sync_corr_prev;
    if (step >  SYNC_SLEW) step =  SYNC_SLEW;
    if (step < -SYNC_SLEW) step = -SYNC_SLEW;
    int32_t correction = sync_corr_prev + step;
    sync_corr_prev = correction;
    dbg_pid_correction = correction;
    int32_t c1 = (int32_t)MOTORS_BASE_COMPARE + correction;
    int32_t c2 = (int32_t)MOTORS_BASE_COMPARE - correction;
    if (c1 < 0) c1 = 0;
    if (c1 > (int32_t)TIM3_ARR) c1 = TIM3_ARR;
    if (c2 < 0) c2 = 0;
    if (c2 > (int32_t)TIM3_ARR) c2 = TIM3_ARR;
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, (uint32_t)c1);
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, (uint32_t)c2);
}

static void Motors_Forward(void)
{
    HAL_GPIO_WritePin(DIR_M1_PORT, DIR_M1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DIR_M2_PORT, DIR_M2_PIN, GPIO_PIN_RESET);
    Motors_ApplyPID(1);
    current_dir = 1;
}

static void Motors_Backward(void)
{
    HAL_GPIO_WritePin(DIR_M1_PORT, DIR_M1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DIR_M2_PORT, DIR_M2_PIN, GPIO_PIN_SET);
    Motors_ApplyPID(0);
    current_dir = 2;
}

static uint8_t m3_dir = 0xFF;

static void M3_Forward(void)
{
    if (m3_dir == 1) return;
    HAL_GPIO_WritePin(RELAY_M3_A_PORT, RELAY_M3_A_PIN, GPIO_PIN_RESET);
    HAL_Delay(50);
    HAL_GPIO_WritePin(RELAY_M3_B_PORT, RELAY_M3_B_PIN, GPIO_PIN_SET);
    m3_dir = 1;
}

static void M3_Backward(void)
{
    if (m3_dir == 2) return;
    HAL_GPIO_WritePin(RELAY_M3_B_PORT, RELAY_M3_B_PIN, GPIO_PIN_RESET);
    HAL_Delay(50);
    HAL_GPIO_WritePin(RELAY_M3_A_PORT, RELAY_M3_A_PIN, GPIO_PIN_SET);
    m3_dir = 2;
}

static void M3_Stop(void)
{
    if (m3_dir == 0) return;
    HAL_GPIO_WritePin(RELAY_M3_A_PORT, RELAY_M3_A_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RELAY_M3_B_PORT, RELAY_M3_B_PIN, GPIO_PIN_RESET);
    HAL_Delay(50);
    m3_dir = 0;
}

static void Motors_RampDown(void)
{
    if (!ramping_down && current_dir != 0) {
        ramp_timer      = HAL_GetTick();
        current_compare = MOTORS_BASE_COMPARE;
        ramping_down    = 1;
    }
}

static uint8_t Motors_RampTick(void)
{
    if (!ramping_down) return 1;
    uint32_t elapsed = HAL_GetTick() - ramp_timer;
    uint32_t steps   = elapsed / 20;
    uint32_t cmp     = MOTORS_BASE_COMPARE + steps * 50;
    if (cmp >= MOTORS_STOP_COMPARE) {
        __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_STOP_COMPARE);
        __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_STOP_COMPARE);
        HAL_GPIO_WritePin(DIR_M1_PORT, DIR_M1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(DIR_M2_PORT, DIR_M2_PIN, GPIO_PIN_RESET);
        pid_integral = 0.0f;
        pid_last_err = 0.0f;
        current_dir  = 0;
        ramping_down = 0;
        return 1;
    }
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, cmp);
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, cmp);
    return 0;
}

static void All_Backward(void)
{
    Motors_Backward();
    M3_Backward();
}

static void All_Stop(void)
{
    M3_Stop();
    cleaner_active = 0;
    Motors_RampDown();
}

static void Charging_Set(uint8_t on)
{
    HAL_GPIO_WritePin(RELAY_CHG_PORT, RELAY_CHG_PIN,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    charging = on;
}

static uint16_t Battery_ReadMv(void)
{
    uint32_t sum   = 0;
    uint8_t  count = 0;
    for (int i = 0; i < 8; i++)
    {
        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
        {
            sum += HAL_ADC_GetValue(&hadc1);
            count++;
        }
        HAL_ADC_Stop(&hadc1);
    }
    if (count == 0) return 0;
    uint32_t raw  = sum / count;
    uint32_t vadc = (raw * ADC_VREF_MV) / ADC_MAX;
    uint32_t vbat = (vadc * BAT_DIVIDER_RATIO) / 10;
    return (uint16_t)vbat;
}

static uint8_t Battery_SOC(uint16_t mv)
{
    if (mv <= BAT_LOW_MV)  return 0;
    if (mv >= BAT_HIGH_MV) return 100;
    return (uint8_t)(((uint32_t)(mv - BAT_LOW_MV) * 100) /
                      (BAT_HIGH_MV - BAT_LOW_MV));
}

static uint8_t Bcd2Dec(uint8_t b) { return ((b >> 4) * 10) + (b & 0x0F); }
static uint8_t Dec2Bcd(uint8_t d) { return (uint8_t)(((d/10)<<4)|(d%10)); }

static void I2C_Scan(void)
{
    dbg_i2c_found_count = 0;
    for (uint16_t a = 1; a < 128; a++)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, 5) == HAL_OK)
        {
            if (dbg_i2c_found_count < 8)
                dbg_i2c_found_addr[dbg_i2c_found_count++] = (uint8_t)a;
        }
    }
}

static void RTC_CheckOsf(void)
{
    uint8_t st = 0;
    if (HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDR, 0x0F, I2C_MEMADD_SIZE_8BIT, &st, 1, 50) == HAL_OK)
    {
        dbg_rtc_osf = (st & 0x80) ? 1 : 0;
        if (st & 0x80)
        {
            st &= (uint8_t)~0x80;
            HAL_I2C_Mem_Write(&hi2c1, DS3231_ADDR, 0x0F, I2C_MEMADD_SIZE_8BIT, &st, 1, 50);
        }
    }
}

static void RTC_SetTime(uint8_t h, uint8_t m, uint8_t s)
{
    uint8_t buf[3] = { Dec2Bcd(s), Dec2Bcd(m), Dec2Bcd(h) };
    HAL_I2C_Mem_Write(&hi2c1, DS3231_ADDR, 0x00, I2C_MEMADD_SIZE_8BIT, buf, 3, 100);
}

static void RTC_GetTime(RtcTime_t *t)
{
#if !USE_RTC
    t->hour = 0; t->minute = 0; t->second = 0;
    dbg_rtc_ok = 0;
    return;
#endif
    uint8_t buf[3] = {0};
    if (HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDR, 0x00,
                          I2C_MEMADD_SIZE_8BIT, buf, 3, 100) != HAL_OK)
    { dbg_rtc_ok = 0; dbg_rtc_fail_count++; t->hour = t->minute = t->second = 0; return; }
    t->second      = Bcd2Dec(buf[0] & 0x7F);
    t->minute      = Bcd2Dec(buf[1] & 0x7F);
    t->hour        = Bcd2Dec(buf[2] & 0x3F);
    dbg_rtc_ok     = 1;
    dbg_rtc_hour   = t->hour;
    dbg_rtc_minute = t->minute;
    dbg_rtc_second = t->second;
}

static void Schedule_Save(uint8_t hour, uint8_t minute)
{
    uint8_t buf[3] = { EEPROM_MAGIC, hour, minute };
    HAL_I2C_Mem_Write(&hi2c1, EEPROM_ADDR, EEPROM_SCH_ADDR,
                      I2C_MEMADD_SIZE_16BIT, buf, 3, 100);
    HAL_Delay(10);
}

static void Schedule_Load(void)
{
    uint8_t buf[3] = {0};
    if (HAL_I2C_Mem_Read(&hi2c1, EEPROM_ADDR, EEPROM_SCH_ADDR,
                          I2C_MEMADD_SIZE_16BIT, buf, 3, 100) != HAL_OK)
        return;
    if (buf[0] == EEPROM_MAGIC)
    {
        sched_hour   = buf[1];
        sched_minute = buf[2];
    }
}

static const char *StateName(RobotState_t st)
{
    switch (st) {
        case STATE_IDLE:              return "IDLE";
        case STATE_STARTUP_HOMING:    return "HOMING";
        case STATE_STOP_AFTER_HOMING: return "STOP_HOMING";
        case STATE_FORWARD:           return "FORWARD";
        case STATE_STOP_AFTER_END:    return "STOP_END";
        case STATE_BACKWARD:          return "BACKWARD";
        case STATE_STOP_AFTER_HOME:   return "STOP_HOME";
        case STATE_WASH_PAUSE:        return "WASH_PAUSE";
        case STATE_DONE:              return "DONE";
        case STATE_FAULT:             return "FAULT";
        default:                      return "UNKNOWN";
    }
}

static void Telemetry_Send(RtcTime_t *t)
{
    if (HAL_GetTick() - telem_tick < TELEMETRY_MS) return;
    telem_tick = HAL_GetTick();
    char line[256];
    int vi = bat_mv / 1000, vf = (bat_mv % 1000) / 10;
    int len = snprintf(line, sizeof(line),
        "ST:%s,V:%d.%02d,SOC:%d,H1:%d,H2:%d,E1:%d,E2:%d,SW3:%d,"
        "CH:%d,DIR:%d,WC:%d,TM:%02d:%02d:%02d,"
        "EM1:%ld,EM2:%ld,EER:%ld,COR:%ld,"
        "FC:%d,SF:%d,M3:%d,SCH:%02d:%02d,RTC:%d,RST:%d,FW:" APP_VERSION "\n",
        StateName(state), vi, vf, bat_soc,
        dbg_home1, dbg_home2, dbg_end1, dbg_end2, dbg_wash,
        charging, current_dir, wash_count,
        t->hour, t->minute, t->second,
        dbg_enc_m1, dbg_enc_m2, dbg_enc_error, dbg_pid_correction,
        (int)dbg_fault_code, (int)dbg_sync_fault, (int)m3_dir,
        (int)sched_hour, (int)sched_minute, (int)dbg_rtc_ok, (int)dbg_reset_cause);
    if (len > 0)
        HAL_UART_Transmit(&huart1, (uint8_t*)line, (uint16_t)len, 100);
}

static void Cmd_Process(const char *cmd)
{
    char dbg[96];
    snprintf(dbg, sizeof(dbg), "DBG:got='%s' len=%d state=%d\n",
             cmd, (int)strlen(cmd), (int)state);
    HAL_UART_Transmit(&huart1, (uint8_t*)dbg, strlen(dbg), 100);
    if (strncmp(cmd, "CMD:START", 9) == 0)
    {
        HAL_UART_Transmit(&huart1, (uint8_t*)"DBG:START_MATCH\n", 16, 100);
        if (state == STATE_IDLE || state == STATE_DONE || state == STATE_FAULT)
        {
            HAL_UART_Transmit(&huart1, (uint8_t*)"DBG:->HOMING\n", 13, 100);
            Charging_Set(0);
            wash_count  = 0;
            dbg_fault_code = FAULT_NONE;
            Encoder_Reset();
            state       = STATE_STARTUP_HOMING;
            state_timer = HAL_GetTick();
        }
        else
        {
            snprintf(dbg, sizeof(dbg), "DBG:WRONG_STATE=%d\n", (int)state);
            HAL_UART_Transmit(&huart1, (uint8_t*)dbg, strlen(dbg), 100);
        }
    }
    else if (strncmp(cmd, "CMD:STOP", 8) == 0)
    {
        HAL_UART_Transmit(&huart1, (uint8_t*)"DBG:STOP_MATCH\n", 15, 100);
        All_Stop();
        Charging_Set(1);
        state = STATE_IDLE;
    }
    else if (strncmp(cmd, "CMD:SETTIME:", 12) == 0)
    {
        int h=0, m=0, s=0;
        if (sscanf(cmd+12, "%d:%d:%d", &h, &m, &s) == 3)
        {
            RTC_SetTime((uint8_t)h, (uint8_t)m, (uint8_t)s);
            snprintf(dbg, sizeof(dbg), "DBG:TIME_SET=%02d:%02d:%02d\n", h, m, s);
            HAL_UART_Transmit(&huart1, (uint8_t*)dbg, strlen(dbg), 100);
        }
    }
    else if (strncmp(cmd, "CMD:SETSCHED:", 13) == 0)
    {
        int h=0, m=0;
        if (sscanf(cmd+13, "%d:%d", &h, &m) == 2)
        {
            sched_hour   = (uint8_t)h;
            sched_minute = (uint8_t)m;
            sched_done   = 0;
            Schedule_Save(sched_hour, sched_minute);
            snprintf(dbg, sizeof(dbg), "DBG:SCHED_SET=%02d:%02d SAVED\n", h, m);
            HAL_UART_Transmit(&huart1, (uint8_t*)dbg, strlen(dbg), 100);
        }
    }
    else if (strncmp(cmd, "CMD:FWUPDATE", 12) == 0)
    {
        if (state == STATE_IDLE || state == STATE_DONE || state == STATE_FAULT)
        {
            __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_STOP_COMPARE);
            __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_STOP_COMPARE);
            M3_Stop();
            HAL_UART_Transmit(&huart1, (uint8_t*)"DBG:FWUPDATE_OK\n", 16, 100);
            HAL_Delay(20);
            EfikaApp_EnterBootloader();          /* resets into the bootloader */
        }
        else
        {
            snprintf(dbg, sizeof(dbg), "DBG:FWUPDATE_REFUSED state=%d\n", (int)state);
            HAL_UART_Transmit(&huart1, (uint8_t*)dbg, strlen(dbg), 100);
        }
    }
    else
    {
        HAL_UART_Transmit(&huart1, (uint8_t*)"DBG:NO_MATCH\n", 13, 100);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        char c = (char)rx_byte;
        if (c == '\n' || c == '\r')
        {
            if (rx_idx > 0)
            {
                rx_buf[rx_idx] = '\0';
                if (!line_ready)
                {
                    memcpy(line_buf, rx_buf, rx_idx + 1);
                    line_ready = 1;
                }
                rx_idx = 0;
            }
        }
        else
        {
            if (rx_idx < (uint8_t)(sizeof(rx_buf) - 1))
                rx_buf[rx_idx++] = c;
            else
                rx_idx = 0;
        }
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        rx_idx = 0;
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

static void StateMachine_Run(void)
{
    static RobotState_t last_state = (RobotState_t)0xFF;
    if (state != last_state)
    {
        last_state = state;
        move_timer = HAL_GetTick();
    }
    dbg_move_ms = HAL_GetTick() - move_timer;
    {
        uint32_t lim  = 0;
        uint8_t  code = FAULT_NONE;
        if      (state == STATE_STARTUP_HOMING) { lim = HOMING_TIMEOUT_MS;   code = FAULT_HOMING_TIMEOUT; }
        else if (state == STATE_FORWARD)        { lim = FORWARD_TIMEOUT_MS;  code = FAULT_FORWARD_TIMEOUT; }
        else if (state == STATE_BACKWARD)       { lim = BACKWARD_TIMEOUT_MS; code = FAULT_BACKWARD_TIMEOUT; }
        if (lim != 0U && (HAL_GetTick() - move_timer) >= lim)
        {
            M3_Stop();
            cleaner_active = 0;
            motors_active  = 0;
            if (current_dir != 0) Motors_RampDown();
            else
            {
                __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_STOP_COMPARE);
                __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_STOP_COMPARE);
            }
            dbg_fault_code = code;
            state = STATE_FAULT;
            return;
        }
    }

    switch (state)
    {
        case STATE_IDLE:
        {
            Charging_Set(1);
#if USE_RTC
            RtcTime_t t; RTC_GetTime(&t);
            if (t.hour == 0 && t.minute == 0 && t.second < 15)
                sched_done = 0;
            if (t.hour == sched_hour && t.minute == sched_minute && !sched_done)
            {
                sched_done = 1;
                if (bat_mv < BAT_START_MV)
                {
                }
                else
                {
                    Charging_Set(0);
                    wash_count  = 0;
                    Encoder_Reset();
                    state       = STATE_STARTUP_HOMING;
                    state_timer = HAL_GetTick();
                }
            }
#endif
            break;
        }
        case STATE_STARTUP_HOMING:
        {
            if (Home_Triggered())
            {
                Motors_RampDown();
                state_timer = HAL_GetTick();
                state       = STATE_STOP_AFTER_HOMING;
            }
            else
            {
                Motors_Backward();
            }
            break;
        }
        case STATE_STOP_AFTER_HOMING:
        {
            if (HAL_GetTick() - state_timer >= 10000U)
            {
                Encoder_Reset();
                M3_Forward();
                cleaner_active = 1;
                motors_timer   = HAL_GetTick();
                motors_active  = 0;
                ramping_down   = 0;
                state = STATE_FORWARD;
            }
            break;
        }
        case STATE_FORWARD:
        {
            Wash_Triggered();
            if (!motors_active && (HAL_GetTick() - motors_timer >= 10000U))
            {
                Encoder_Reset();
                motors_active = 1;
                ramping_down  = 0;
            }
            if (End_Triggered())
            {
                M3_Stop();
                cleaner_active = 0;
                motors_active  = 0;
                Motors_RampDown();
                state_timer = HAL_GetTick();
                state       = STATE_STOP_AFTER_END;
            }
            else if (motors_active)
            {
                Motors_Forward();
            }
            break;
        }
        case STATE_STOP_AFTER_END:
        {
            Motors_RampTick();
            if (HAL_GetTick() - state_timer >= STOP_AFTER_END_MS)
            {
                __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_STOP_COMPARE);
                __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_STOP_COMPARE);
                ramping_down  = 0;
                wash_count    = 0;
                motors_active = 0;
                Encoder_Reset();
                All_Backward();
                state = STATE_BACKWARD;
            }
            break;
        }
        case STATE_BACKWARD:
        {
            if (ramping_down) { Motors_RampTick(); break; }
            if (Wash_Triggered() && wash_count < MAX_WASH_COUNT)
            {
                M3_Stop();
                Motors_RampDown();
                wash_count++;
                state_timer = HAL_GetTick();
                state       = STATE_WASH_PAUSE;
            }
            else if (Home_Triggered())
            {
                M3_Stop();
                Motors_RampDown();
                wash_count  = 0;
                state_timer = HAL_GetTick();
                state       = STATE_STOP_AFTER_HOME;
            }
            else
            {
                All_Backward();
            }
            break;
        }
        case STATE_STOP_AFTER_HOME:
        {
            Motors_RampTick();
            if (HAL_GetTick() - state_timer >= STOP_AFTER_HOME_MS)
            {
                __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_STOP_COMPARE);
                __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_STOP_COMPARE);
                ramping_down = 0;
                state = STATE_DONE;
            }
            break;
        }
        case STATE_WASH_PAUSE:
        {
            Motors_RampTick();
            if (HAL_GetTick() - state_timer >= WASH_PAUSE_MS)
            {
                ramping_down = 0;
                Encoder_Reset();
                All_Backward();
                state = STATE_BACKWARD;
            }
            break;
        }
        case STATE_DONE:
        {
            Charging_Set(1);
#if USE_RTC
            RtcTime_t t; RTC_GetTime(&t);
            if (t.hour == 0 && t.minute == 0 && t.second < 15) {
                sched_done = 0;
                state      = STATE_IDLE;
            }
#endif
            break;
        }
        case STATE_FAULT:
        {
            M3_Stop();
            break;
        }
        default:
            All_Stop();
            state = STATE_IDLE;
            break;
    }
}
/* USER CODE END 0 */

int main(void)
{
  /* USER CODE BEGIN 1 */
  EfikaApp_SetVectorTable();          /* FIRST: interrupts use this app's table at 0x08008000 */
  Reset_CauseRead();
  /* USER CODE END 1 */

  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();

  /* USER CODE BEGIN 2 */
    Sensor_GPIO_Init();
    HAL_I2C_DeInit(&hi2c1);
    {
        GPIO_InitTypeDef g = {0};
        g.Pin=GPIO_PIN_8; g.Mode=GPIO_MODE_OUTPUT_OD;
        g.Pull=GPIO_PULLUP; g.Speed=GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(GPIOB, &g);
        g.Pin=GPIO_PIN_9; g.Mode=GPIO_MODE_INPUT;
        HAL_GPIO_Init(GPIOB, &g);
        for (int i=0; i<9; i++) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET); HAL_Delay(1);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   HAL_Delay(1);
            if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9)==GPIO_PIN_SET) break;
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET); HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);   HAL_Delay(1);
    }
    MX_I2C1_Init();
    HAL_Delay(100);
    Sensor_GPIO_Init();
    I2C_Scan();
#if USE_RTC
    if (HAL_I2C_IsDeviceReady(&hi2c1, DS3231_ADDR, 3, 10) == HAL_OK)
    {
        dbg_rtc_ok = 1;
        dbg_rtc_present = 1;
    }
#if RTC_SET_ON_BOOT
    RTC_SetTime(RTC_BOOT_H, RTC_BOOT_M, RTC_BOOT_S);
#endif
    RTC_CheckOsf();
    Schedule_Load();
#endif
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_STOP_COMPARE);
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_STOP_COMPARE);
    HAL_TIM_PWM_Start(&htim3, PWM_CH_M1);
    HAL_TIM_PWM_Start(&htim3, PWM_CH_M2);
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M1, MOTORS_STOP_COMPARE);
    __HAL_TIM_SET_COMPARE(&htim3, PWM_CH_M2, MOTORS_STOP_COMPARE);
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_1 | TIM_CHANNEL_2);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_1 | TIM_CHANNEL_2);
    Encoder_Reset();
    All_Stop();
    Charging_Set(1);
    for (int i=0; i<100; i++) { Battery_ReadMv(); HAL_Delay(10); }
    bat_mv  = Battery_ReadMv();
    bat_soc = Battery_SOC(bat_mv);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    state = STATE_IDLE;
#if !USE_RTC
    if (bat_mv >= BAT_START_MV)
    {
        Charging_Set(0);
        wash_count  = 0;
        Encoder_Reset();
        state       = STATE_STARTUP_HOMING;
        state_timer = HAL_GetTick();
    }
#endif
    Watchdog_Init();
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
        Watchdog_Kick();
        if (EfikaApp_HealthTick())                 /* 60 s running fine -> bootloader keeps this firmware */
            HAL_UART_Transmit(&huart1, (uint8_t*)"DBG:HEALTHY\n", 12, 100);
        dbg_loop++;
        dbg_enc_raw1 = (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
        dbg_enc_raw2 = (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
        Home_Triggered();
        End_Triggered();
        Wash_Triggered();
        if (line_ready)
        {
            Cmd_Process(line_buf);
            line_ready = 0;
        }
        Motors_RampTick();
        StateMachine_Run();
        bat_mv  = Battery_ReadMv();
        bat_soc = Battery_SOC(bat_mv);
        RtcTime_t t = {0, 0, 0};
        RTC_GetTime(&t);
        Telemetry_Send(&t);
        dbg_sched_hour   = sched_hour;
        dbg_sched_minute = sched_minute;
        dbg_sched_done   = sched_done;
        HAL_Delay(10);
  }
  /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}

#endif
