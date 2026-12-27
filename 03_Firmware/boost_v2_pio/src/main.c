/*
 * Synchronous boost v2 - Nucleo-F303RE (PlatformIO, STM32Cube HAL)
 * Open-loop PWM + measurement + protection + serial port
 *
 *  PA8  = TIM1_CH1  -> IR2110 LIN : duty D   (low-side MOSFET)
 *  PB13 = TIM1_CH1N -> IR2110 HIN : 1 - D    (high-side MOSFET)
 *  PA0  = ADC1_IN1  <- Vout divider 56k/10k  (x6.6)
 *  PA7  = OPAMP2 +  <- shunt (Kelvin, R5/C4 filter)
 *  PA6  = OPAMP2 output (PGA x16) -> ADC2_IN3, scope test point TP1
 *  PA2/PA3 = USART2 -> Nucleo USB serial port, 115200
 *  PA5  = LED : blinks at 1 Hz, steady on a fault
 *  PC13 = USER button : duty 30 -> 50 -> 58 -> 30 %
 *                       pressed during a fault (OVP/OCP): clears it and restarts at 30 %
 */
#include "stm32f3xx_hal.h"
#include <stdio.h>
#include <string.h>

/* ---------- settings ---------- */
#define R_LOAD_OHM     1000      /* output load (for comparison only) */
#define VOUT_GAIN      6.6f      /* (56k+10k)/10k */
#define R_SHUNT        0.010f    /* ohm */
#define PGA_GAIN       16.0f
#define VREF           3.3f
#define OVP_V          14.0f     /* overvoltage: PWM is shut off */
#define OCP_A          7.0f      /* overcurrent:  PWM is shut off */
#define PWM_ARR        639u      /* 64 MHz / 640 = 100 kHz */
#define DEAD_TIME      10u       /* 10 / 64 MHz = 156 ns  */
#define DUTY_MAX       0.60f
#define N_AVG          256       /* number of samples averaged */

static TIM_HandleTypeDef  htim1;
static ADC_HandleTypeDef  hadc1, hadc2;
static UART_HandleTypeDef huart2;

static const float duty_steps[] = {0.30f, 0.50f, 0.5833f};
static unsigned duty_idx = 0;
static float    duty_now = 0.30f;
static int      fault = 0;            /* 0 none, 1 OVP, 2 OCP */
static float    i_offset_counts = 0;

void SysTick_Handler(void) { HAL_IncTick(); }

/* ---------- clock: HSI 8 MHz /2 x16 = 64 MHz ---------- */
static void clock_init(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState            = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
#if defined(RCC_CFGR_PLLSRC_HSI_PREDIV)
    osc.PLL.PREDIV          = RCC_PREDIV_DIV2;
#endif
    osc.PLL.PLLMUL          = RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) { while (1) { } }
    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) { while (1) { } }
}

/* ---------- GPIO ---------- */
static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    g.Pin = GPIO_PIN_5; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &g);                                   /* LED */

    g.Pin = GPIO_PIN_13; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);                                   /* button */

    g.Pin = GPIO_PIN_8; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLDOWN;
    g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOA, &g);                                   /* PA8 TIM1_CH1 */
    g.Pin = GPIO_PIN_13; g.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOB, &g);                                   /* PB13 TIM1_CH1N */

    g.Pin = GPIO_PIN_0 | GPIO_PIN_6 | GPIO_PIN_7; g.Mode = GPIO_MODE_ANALOG; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);                                   /* PA0, PA6, PA7 analog */

    g.Pin = GPIO_PIN_2 | GPIO_PIN_3; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);                                   /* USART2 */
}

/* ---------- serial port ---------- */
static void uart_init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    huart2.Instance        = USART2;
    huart2.Init.BaudRate   = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits   = UART_STOPBITS_1;
    huart2.Init.Parity     = UART_PARITY_NONE;
    huart2.Init.Mode       = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);
}
static void uprint(const char *s) { HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 100); }

/* ---------- OPAMP2: PGA x16, input PA7, output PA6 ---------- */
static void opamp_init(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    /* CSR: OPAMP2EN(bit0)=1, NONINVSEL(bit3:2)=11 -> PA7,
            VMSEL(bit6:5)=10 -> PGA mode, PGGAIN(bit17:14)=0011 -> x16 */
    OPAMP2->CSR = (1u << 0) | (3u << 2) | (2u << 5) | (3u << 14);
    HAL_Delay(2);
}

/* ---------- ADC1 (PA0) and ADC2 (PA6) ---------- */
static void adc_one_init(ADC_HandleTypeDef *h, ADC_TypeDef *inst, uint32_t ch)
{
    ADC_ChannelConfTypeDef c = {0};
    h->Instance                   = inst;
    h->Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV2;   /* 32 MHz */
    h->Init.Resolution            = ADC_RESOLUTION_12B;
    h->Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    h->Init.ScanConvMode          = ADC_SCAN_DISABLE;
    h->Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    h->Init.LowPowerAutoWait      = DISABLE;
    h->Init.ContinuousConvMode    = DISABLE;
    h->Init.NbrOfConversion       = 1;
    h->Init.DiscontinuousConvMode = DISABLE;
    h->Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    h->Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    h->Init.DMAContinuousRequests = DISABLE;
    h->Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    HAL_ADC_Init(h);
    HAL_ADCEx_Calibration_Start(h, ADC_SINGLE_ENDED);

    c.Channel      = ch;
    c.Rank         = ADC_REGULAR_RANK_1;
    c.SingleDiff   = ADC_SINGLE_ENDED;
    c.SamplingTime = ADC_SAMPLETIME_61CYCLES_5;
    c.OffsetNumber = ADC_OFFSET_NONE;
    c.Offset       = 0;
    HAL_ADC_ConfigChannel(h, &c);
}
static void adc_init(void)
{
    __HAL_RCC_ADC12_CLK_ENABLE();
    adc_one_init(&hadc1, ADC1, ADC_CHANNEL_1);   /* PA0 */
    adc_one_init(&hadc2, ADC2, ADC_CHANNEL_3);   /* PA6 = OPAMP2 output */
}
static uint32_t adc_read(ADC_HandleTypeDef *h)
{
    HAL_ADC_Start(h);
    HAL_ADC_PollForConversion(h, 2);
    return HAL_ADC_GetValue(h);
}

/* ---------- TIM1 PWM ---------- */
static void set_duty(float d)
{
    if (d > DUTY_MAX) d = DUTY_MAX;
    if (d < 0.0f)     d = 0.0f;
    duty_now = d;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(d * (PWM_ARR + 1u)));
}
static void pwm_on(void)  { HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1); }
static void pwm_off(void) { HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1); }

static void tim1_init(void)
{
    TIM_OC_InitTypeDef oc = {0};
    TIM_BreakDeadTimeConfigTypeDef bdt = {0};
    __HAL_RCC_TIM1_CLK_ENABLE();
    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = 0;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = PWM_ARR;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim1);

    oc.OCMode       = TIM_OCMODE_PWM1;
    oc.Pulse        = 0;
    oc.OCPolarity   = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode   = TIM_OCFAST_DISABLE;
    oc.OCIdleState  = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1);

    bdt.OffStateRunMode  = TIM_OSSR_DISABLE;
    bdt.OffStateIDLEMode = TIM_OSSI_DISABLE;
    bdt.LockLevel        = TIM_LOCKLEVEL_OFF;
    bdt.DeadTime         = DEAD_TIME;
    bdt.BreakState       = TIM_BREAK_DISABLE;
    bdt.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
    bdt.Break2State      = TIM_BREAK2_DISABLE;
    bdt.AutomaticOutput  = TIM_AUTOMATICOUTPUT_DISABLE;
    HAL_TIMEx_ConfigBreakDeadTime(&htim1, &bdt);
}

/* ---------- measurement ---------- */
static void measure(float *vout, float *il)
{
    uint32_t sv = 0, si = 0;
    for (int k = 0; k < N_AVG; k++) {
        sv += adc_read(&hadc1);
        si += adc_read(&hadc2);
    }
    float cv = (float)sv / N_AVG, ci = (float)si / N_AVG - i_offset_counts;
    if (ci < 0) ci = 0;
    *vout = cv / 4095.0f * VREF * VOUT_GAIN;
    *il   = ci / 4095.0f * VREF / PGA_GAIN / R_SHUNT;
}

int main(void)
{
    HAL_Init();
    clock_init();
    gpio_init();
    uart_init();
    opamp_init();
    adc_init();
    tim1_init();

    uprint("\r\n=== Synchronous boost v2 (open loop + measurement) ===\r\n");

    /* current offset: measured before PWM starts and before 5 V is applied */
    {
        uint32_t s = 0;
        for (int k = 0; k < 2048; k++) s += adc_read(&hadc2);
        i_offset_counts = (float)s / 2048.0f;
        char b[96];
        snprintf(b, sizeof b, "Current offset: %d counts (%d mV at PA6)\r\n",
                 (int)i_offset_counts, (int)(i_offset_counts * 3300.0f / 4095.0f));
        uprint(b);
    }

    set_duty(duty_steps[0]);
    pwm_on();

    uint32_t t_led = 0, t_btn = 0, t_print = 0;
    int last_btn = 1;
    char buf[160];

    while (1) {
        uint32_t now = HAL_GetTick();
        float vout, il;
        measure(&vout, &il);

        /* protection */
        if (!fault && (vout > OVP_V || il > OCP_A)) {
            pwm_off();
            fault = (vout > OVP_V) ? 1 : 2;
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
            snprintf(buf, sizeof buf, "!!! %s: Vout=%d mV, IL=%d mA -> PWM SHUT OFF. Press the button to restart.\r\n",
                     fault == 1 ? "OVERVOLTAGE" : "OVERCURRENT", (int)(vout * 1000), (int)(il * 1000));
            uprint(buf);
        }

        /* button */
        int btn = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);
        if (btn == 0 && last_btn == 1 && now - t_btn > 250) {
            t_btn = now;
            if (fault) {
                fault = 0; duty_idx = 0;
                set_duty(duty_steps[0]); pwm_on();
                uprint("Fault cleared, restarted at 30 %.\r\n");
            } else {
                duty_idx = (duty_idx + 1) % (sizeof duty_steps / sizeof duty_steps[0]);
                set_duty(duty_steps[duty_idx]);
            }
        }
        last_btn = btn;

        /* LED */
        if (!fault && now - t_led >= 500) { t_led = now; HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5); }

        /* serial port: 5 times per second */
        if (now - t_print >= 200) {
            t_print = now;
            float iout = vout / R_LOAD_OHM;
            float vin_est = vout * (1.0f - duty_now);      /* ideal V_in = Vout(1-D) */
            snprintf(buf, sizeof buf,
                     "D=%2d%%  Vout=%5d mV  IL(shunt)=%5d mA  Iout(calc)=%4d mA  Vin(est)=%4d mV%s\r\n",
                     (int)(duty_now * 100 + 0.5f), (int)(vout * 1000), (int)(il * 1000),
                     (int)(iout * 1000), (int)(vin_est * 1000), fault ? "  [FAULT]" : "");
            uprint(buf);
        }
    }
}
