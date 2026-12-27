/*
 * Synchronous boost v3 - CLOSED LOOP - Nucleo-F303RE (PlatformIO, STM32Cube HAL)
 *
 *  PA8  = TIM1_CH1  -> IR2110 LIN : duty D   (low-side MOSFET)
 *  PB13 = TIM1_CH1N -> IR2110 HIN : 1 - D    (high-side MOSFET)
 *  PA0  = ADC1_IN1  <- Vout divider 56k/10k
 *  PA7  = OPAMP2 +  <- shunt (Kelvin), PA6 = OPAMP2 output (x16) -> ADC2_IN3, TP1
 *  PA2/PA3 = USART2 -> USB serial port 115200
 *  PA5  = LED : fast blink = soft start, slow = at 12 V, steady = fault
 *  PC13 = USER button : stops if running / starts if stopped / clears a fault
 *
 *  Control: 1 kHz PI loop on Vout (integral-dominant, slow and stable),
 *           Vref ramps from the present Vout to 12 V over T_SOFT_MS (soft start),
 *           duty is cut back if IL > I_LIM (current limit, for cold lamp loads),
 *           PWM shuts down and latches if Vout > 14 V or IL > 8 A.
 *
 *  POWER-UP ORDER: 12 V (J3) -> Nucleo -> 5 V input. (Current offset is measured at start-up.)
 */
#include "stm32f3xx_hal.h"
#include <stdio.h>
#include <string.h>

/* ---------- measurement ---------- */
#define VOUT_GAIN    6.6f
#define R_SHUNT      0.010f
#define PGA_GAIN     16.0f
#define VREF_ADC     3.3f
#define N_AVG        32          /* samples averaged per control step */

/* ---------- control ---------- */
#define V_TARGET     12.0f       /* target output voltage */
#define T_SOFT_MS    800.0f      /* soft-start time (long, for cold lamp loads) */
#define KP           0.001f      /* duty / V */
#define KI           2.0f        /* duty / (V*s)  -> crossover ~10 Hz */
#define I_LIM        6.0f        /* current limit (A) */
#define K_ILIM       5.0f        /* duty / (A*s)  : pulls the integrator down at the current limit */
#define K_ICUT       0.03f       /* duty / A      : immediate duty cut at the current limit */
#define VIN_OK_V     3.5f        /* with PWM off, Vout above this means 5 V is present at the input */
#define VIN_LOST_V   2.5f        /* while running, Vout below this means the input was lost */
#define D_MIN        0.05f
#define D_MAX        0.70f       /* headroom for losses; OVP (14 V) catches overvoltage */

/* ---------- protection ---------- */
#define OVP_V        14.0f
#define OCP_A        8.0f

/* ---------- PWM ---------- */
#define PWM_ARR      639u        /* 100 kHz */
#define DEAD_TIME    10u         /* 156 ns  */

static TIM_HandleTypeDef  htim1;
static ADC_HandleTypeDef  hadc1, hadc2;
static UART_HandleTypeDef huart2;

enum { ST_STOP, ST_RUN, ST_FAULT, ST_WAIT };
static int   state = ST_STOP;
static const char *fault_txt = "";
static float duty = D_MIN, integ = D_MIN, vref = 0.0f;
static float i_offset = 0.0f;
static int   ilim_active = 0;

static char  txbuf[200];
static volatile int tx_busy = 0;

void SysTick_Handler(void) { HAL_IncTick(); }
void USART2_IRQHandler(void) { HAL_UART_IRQHandler(&huart2); }
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h) { (void)h; tx_busy = 0; }

/* ---------- clock 64 MHz ---------- */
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

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    g.Pin = GPIO_PIN_5; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_13; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);
    g.Pin = GPIO_PIN_8; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLDOWN;
    g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_13; g.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_0 | GPIO_PIN_6 | GPIO_PIN_7; g.Mode = GPIO_MODE_ANALOG; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_2 | GPIO_PIN_3; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);
}

static void uart_init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 115200;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);
    HAL_NVIC_SetPriority(USART2_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}
/* non-blocking (interrupt-driven) transmit; the line is skipped if busy */
static void uprint_nb(const char *s)
{
    if (tx_busy) return;
    size_t n = strlen(s); if (n >= sizeof txbuf) n = sizeof txbuf - 1;
    memcpy(txbuf, s, n);
    tx_busy = 1;
    if (HAL_UART_Transmit_IT(&huart2, (uint8_t *)txbuf, (uint16_t)n) != HAL_OK) tx_busy = 0;
}
static void uprint_blocking(const char *s)
{
    while (tx_busy) { }
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 200);
}

static void opamp_init(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    /* OPAMP2: EN, input PA7 (NONINVSEL=11), PGA mode (VMSEL=10), gain x16 (PGGAIN=0011) */
    OPAMP2->CSR = (1u << 0) | (3u << 2) | (2u << 5) | (3u << 14);
    HAL_Delay(2);
}

static void adc_one_init(ADC_HandleTypeDef *h, ADC_TypeDef *inst, uint32_t ch)
{
    ADC_ChannelConfTypeDef c = {0};
    h->Instance                   = inst;
    h->Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV2;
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
    adc_one_init(&hadc1, ADC1, ADC_CHANNEL_1);
    adc_one_init(&hadc2, ADC2, ADC_CHANNEL_3);
}
static uint32_t adc_read(ADC_HandleTypeDef *h)
{
    HAL_ADC_Start(h);
    HAL_ADC_PollForConversion(h, 2);
    return HAL_ADC_GetValue(h);
}
static void measure(float *v, float *i, int n)
{
    uint32_t sv = 0, si = 0;
    for (int k = 0; k < n; k++) { sv += adc_read(&hadc1); si += adc_read(&hadc2); }
    float ci = (float)si / n - i_offset; if (ci < 0) ci = 0;
    *v = (float)sv / n / 4095.0f * VREF_ADC * VOUT_GAIN;
    *i = ci / 4095.0f * VREF_ADC / PGA_GAIN / R_SHUNT;
}

/* ---------- PWM ---------- */
static void set_duty(float d)
{
    if (d > D_MAX) d = D_MAX;
    if (d < D_MIN) d = D_MIN;
    duty = d;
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

/* ---------- state transitions ---------- */
static void start_run(void)
{
    float v, i;
    measure(&v, &i, 256);
    vref  = v;                 /* soft start begins from the present voltage */
    integ = D_MIN;
    set_duty(D_MIN);
    pwm_on();
    state = ST_RUN;
}
static void stop_run(void) { pwm_off(); state = ST_STOP; }
static void trip(const char *why)
{
    pwm_off();
    state = ST_FAULT;
    fault_txt = why;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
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

    uprint_blocking("\r\n=== Synchronous boost v3 - closed loop 12 V ===\r\n");

    /* current offset (PWM off, no power at the input) */
    {
        uint32_t s = 0;
        for (int k = 0; k < 2048; k++) s += adc_read(&hadc2);
        i_offset = (float)s / 2048.0f;
        char b[120];
        snprintf(b, sizeof b, "Current offset: %d counts (%d mV)%s\r\n", (int)i_offset,
                 (int)(i_offset * 3300.0f / 4095.0f),
                 i_offset > 300 ? "  WARNING: input was powered, offset may be wrong!" : "");
        uprint_blocking(b);
    }

    state = ST_WAIT;
    uprint_blocking("Waiting for input voltage (apply 5 V)...\r\n");

    uint32_t t_ctrl = HAL_GetTick(), t_led = 0, t_btn = 0, t_print = 0;
    uint32_t vin_ok_ms = 0, vin_lost_ms = 0;
    int last_btn = 1;
    char buf[200];
    float vout = 0, il = 0;
    float acc_v = 0, acc_i = 0, acc_d = 0;   /* 1 s average for the serial port */
    uint32_t acc_n = 0;

    while (1) {
        uint32_t now = HAL_GetTick();

        /* ---- 1 kHz control step ---- */
        if (now != t_ctrl) {
            float dt = (now - t_ctrl) * 0.001f;
            if (dt > 0.01f) dt = 0.01f;
            t_ctrl = now;

            measure(&vout, &il, N_AVG);
            acc_v += vout; acc_i += il; acc_d += duty; acc_n++;

            if (state == ST_RUN) {
                if (vout > OVP_V)      trip("OVERVOLTAGE");
                else if (il > OCP_A)   trip("OVERCURRENT");
            }

            /* input present? (with PWM off, Vout = Vin - body diode drop) */
            if (state == ST_WAIT) {
                vin_ok_ms = (vout > VIN_OK_V) ? vin_ok_ms + 1 : 0;
                if (vin_ok_ms >= 200) { vin_ok_ms = 0; start_run(); uprint_nb("Input detected, soft start begun.\r\n"); }
            }
            if (state == ST_RUN) {
                vin_lost_ms = (vout < VIN_LOST_V) ? vin_lost_ms + 1 : 0;
                if (vin_lost_ms >= 30) { vin_lost_ms = 0; stop_run(); state = ST_WAIT; uprint_nb("Input lost, waiting.\r\n"); }
            }

            if (state == ST_RUN) {
                /* soft-start ramp */
                float step = (V_TARGET - 4.0f) / T_SOFT_MS * (dt * 1000.0f);
                if (vref < V_TARGET) { vref += step; if (vref > V_TARGET) vref = V_TARGET; }

                float e = vref - vout;
                float icut = 0.0f;
                ilim_active = (il > I_LIM);
                if (ilim_active) {
                    float over = il - I_LIM;
                    icut   = K_ICUT * over;                         /* cut duty immediately */
                    integ -= K_ILIM * over * dt;                    /* pull the integrator down too */
                    if (e < 0) integ += KI * e * dt;                /* integrate downward only */
                } else {
                    integ += KI * e * dt;
                }
                if (integ > D_MAX) integ = D_MAX;                   /* anti-windup */
                if (integ < D_MIN) integ = D_MIN;
                set_duty(integ + KP * e - icut);
            }
        }

        /* ---- button ---- */
        int btn = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);
        if (btn == 0 && last_btn == 1 && now - t_btn > 300) {
            t_btn = now;
            if (state == ST_RUN)      { stop_run();  uprint_nb("Stopped (press the button to restart).\r\n"); }
            else                      { state = ST_WAIT; vin_ok_ms = 0; uprint_nb("Waiting for input / starting...\r\n"); }
        }
        last_btn = btn;

        /* ---- LED ---- */
        if (state != ST_FAULT) {
            uint32_t per = (state == ST_RUN && vref < V_TARGET) ? 100 : (state == ST_RUN ? 500 : 1000);
            if (now - t_led >= per) { t_led = now; HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5); }
        }

        /* ---- serial port: one line per second, 1 s average ---- */
        if (now - t_print >= 1000 && acc_n > 0) {
            t_print = now;
            float v = acc_v / acc_n, i = acc_i / acc_n, d = acc_d / acc_n;
            acc_v = acc_i = acc_d = 0; acc_n = 0;
            float pin = v * (1.0f - d) * i;            /* Vin ~ Vout*(1-D), Iin = IL */
            int v100 = (int)(v * 100 + 0.5f), i100 = (int)(i * 100 + 0.5f);
            int d10 = (int)(d * 1000 + 0.5f), p10 = (int)(pin * 10 + 0.5f);
            const char *st = state == ST_RUN ? (ilim_active ? "CURRENT LIMIT" : (vref < V_TARGET ? "SOFT START" : "REGULATING"))
                           : state == ST_STOP ? "STOPPED" : state == ST_WAIT ? "WAITING FOR INPUT" : fault_txt;
            snprintf(buf, sizeof buf, "Vout = %2d.%02d V   IL = %d.%02d A   D = %2d.%d %%   Pin ~ %2d.%d W   [%s]\r\n",
                     v100 / 100, v100 % 100, i100 / 100, i100 % 100,
                     d10 / 10, d10 % 10, p10 / 10, p10 % 10, st);
            uprint_nb(buf);
        }
    }
}
