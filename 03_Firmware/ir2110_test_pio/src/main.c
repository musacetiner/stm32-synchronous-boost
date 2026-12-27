/*
 * IR2110 breadboard test - Nucleo-F303RE (PlatformIO, STM32Cube HAL)
 *
 *  PA8  = TIM1_CH1  -> IR2110 LIN (pin 12)  : duty D   (low-side / main switch)
 *  PB13 = TIM1_CH1N -> IR2110 HIN (pin 10)  : 1 - D    (high-side / synchronous)
 *  PA5  = green LED : blinks once per second while running
 *  PC13 = blue USER button : each press steps duty 30 % -> 50 % -> 58 % -> 30 % ...
 *
 *  Clock : HSI 8 MHz / 2 * 16 = 64 MHz (no external crystal needed)
 *  PWM   : 64 MHz / (ARR+1) = 64 MHz / 640 = 100 kHz, edge-aligned
 *  Dead time : DTG = 10 -> 10 / 64 MHz = 156 ns on every edge
 */
#include "stm32f3xx_hal.h"

#define PWM_ARR     639u              /* 100 kHz */
#define DEAD_TIME   10u               /* 156 ns  */
#define DUTY_MAX    0.75f             /* never above 75 % */

static TIM_HandleTypeDef htim1;
static const float duty_steps[] = {0.30f, 0.50f, 0.5833f};
static unsigned duty_idx = 0;

void SysTick_Handler(void) { HAL_IncTick(); }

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
    /* F303xE: HSI goes through PREDIV (not a fixed /2) -> must divide here,
       otherwise 8 MHz x16 = 128 MHz (overclocked, unstable) */
    osc.PLL.PREDIV          = RCC_PREDIV_DIV2;        /* 8/2 = 4 MHz */
#endif
    osc.PLL.PLLMUL          = RCC_PLL_MUL16;          /* 4 x 16 = 64 MHz */
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) { while (1) { } }

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;               /* 32 MHz (max 36) */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;               /* 64 MHz -> TIM1  */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) { while (1) { } }
}

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* LED PA5 */
    g.Pin = GPIO_PIN_5; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &g);

    /* USER button PC13 (active low, external pull-up on Nucleo) */
    g.Pin = GPIO_PIN_13; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);

    /* PA8 = TIM1_CH1 (AF6) */
    g.Pin = GPIO_PIN_8; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLDOWN;
    g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOA, &g);

    /* PB13 = TIM1_CH1N (AF6) */
    g.Pin = GPIO_PIN_13; g.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOB, &g);
}

static void set_duty(float d)
{
    if (d > DUTY_MAX) d = DUTY_MAX;
    if (d < 0.0f)     d = 0.0f;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(d * (PWM_ARR + 1u)));
}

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
    oc.OCPolarity   = TIM_OCPOLARITY_HIGH;    /* CH1  high = LIN high = low-side ON  */
    oc.OCNPolarity  = TIM_OCNPOLARITY_HIGH;   /* CH1N high = HIN high = high-side ON */
    oc.OCFastMode   = TIM_OCFAST_DISABLE;
    oc.OCIdleState  = TIM_OCIDLESTATE_RESET;  /* both outputs low when stopped */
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

    set_duty(duty_steps[0]);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);     /* PA8  */
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);  /* PB13 */
}

int main(void)
{
    HAL_Init();
    clock_init();
    gpio_init();
    tim1_init();

    uint32_t t_led = 0, t_btn = 0;
    int last_btn = 1;

    while (1) {
        uint32_t now = HAL_GetTick();

        if (now - t_led >= 500) {                 /* 1 Hz blink */
            t_led = now;
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
        }

        int btn = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);
        if (btn == 0 && last_btn == 1 && now - t_btn > 250) {   /* press, debounced */
            t_btn = now;
            duty_idx = (duty_idx + 1) % (sizeof duty_steps / sizeof duty_steps[0]);
            set_duty(duty_steps[duty_idx]);
        }
        last_btn = btn;
    }
}
