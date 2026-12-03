/**
 * @file    main.c
 * @brief   DRV8251A long-hold test - NUCLEO-L452RE-P.
 *
 *          Holds full forward drive, then brake, then full reverse drive, for
 *          20 s each, reporting the current every 2 s so an intermittent
 *          connection shows up as the number changing mid-hold. No ramp and no
 *          partial duty: this is for finding a bad joint with a meter while
 *          the bridge is actually conducting.
 *
 *  Wiring
 *    PB3  D3   TIM2_CH2 -> DRV8251A IN1 (pin 3)
 *    PA15 D5   TIM2_CH1 -> DRV8251A IN2 (pin 2)
 *    PA0  A0   ADC1_IN5 <- DRV8251A IPROPI (pin 1), R_IPROPI to GND
 *    PA2/PA3   LPUART1 -> ST-LINK virtual COM port, 115200 8N1
 *    PB13 LD4  heartbeat; fast blink = fatal error at start-up
 */
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
/* ========================================================================= */
#define VM_VOLTS            12.0f
#define COIL_OHMS           42.3f
#define R_IPROPI_OHMS       2000.0f
#define VDDA_VOLTS          3.3f

#define DRIVE_HOLD_MS       20000U   /* time in each drive direction */
#define BRAKE_HOLD_MS        5000U
#define OFF_HOLD_MS          5000U
#define REPORT_EVERY_MS      2000U

#define AIPROPI_A_PER_A     1575e-6f
#define PWM_TOP             3999U
#define PWM_FULL            (PWM_TOP + 1U)
#define ADC_BUF_LEN         64U

#define LED_PORT            GPIOB
#define LED_PIN             GPIO_PIN_13
#define IN1_CHANNEL         TIM_CHANNEL_2   /* PB3  / D3 -> pin 3 */
#define IN2_CHANNEL         TIM_CHANNEL_1   /* PA15 / D5 -> pin 2 */

/* ========================================================================= */
ADC_HandleTypeDef  hadc1;
DMA_HandleTypeDef  hdma_adc1;
TIM_HandleTypeDef  htim2;
UART_HandleTypeDef hlpuart1;

static volatile uint16_t adcBuf[ADC_BUF_LEN];
static float             adcZeroCounts = 0.0f;
static const char       *bootStage     = "HAL_Init";
static bool              uartReady     = false;

void SystemClock_Config(void);
static void GPIO_Init(void);
static void ADC1_Init(void);
static void TIM2_PWM_Init(void);
static void LPUART1_Init(void);

/* ========================================================================= */
static void UartPut(const char *s, int len)
{
    if (!uartReady) return;
    for (int i = 0; i < len; i++) {
        uint32_t guard = 0U;
        while (!__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_TXE)) {
            if (++guard > 2000000U) return;
        }
        hlpuart1.Instance->TDR = (uint8_t)s[i];
    }
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    UartPut(ptr, len);
    return len;
}

/* ========================================================================= */
static void SetRaw(uint32_t ccrIn1, uint32_t ccrIn2)
{
    __HAL_TIM_SET_COMPARE(&htim2, IN1_CHANNEL, ccrIn1);
    __HAL_TIM_SET_COMPARE(&htim2, IN2_CHANNEL, ccrIn2);
}

static float AdcAverageCounts(void)
{
    uint32_t sum = 0U;
    for (uint32_t i = 0U; i < ADC_BUF_LEN; i++) sum += adcBuf[i];
    return (float)sum / (float)ADC_BUF_LEN;
}

static float ReadMa(void)
{
    float c = AdcAverageCounts() - adcZeroCounts;
    if (c < 0.0f) c = 0.0f;
    return (c * VDDA_VOLTS / 4095.0f) / (R_IPROPI_OHMS * AIPROPI_A_PER_A) * 1000.0f;
}

/* Hold whatever the caller commanded, printing a reading every 2 s along with
 * the series resistance that reading implies. A joint that is changing shows
 * up as the implied resistance jumping between readings. */
static void Hold(const char *label, uint32_t ms)
{
    printf("\r\n  %s  (%lu s)\r\n", label, (unsigned long)(ms / 1000U));

    uint32_t t0 = HAL_GetTick(), nextReport = 0U;
    float lo = 1e9f, hi = -1e9f;

    while ((HAL_GetTick() - t0) < ms) {
        if ((HAL_GetTick() - t0) >= nextReport) {
            float ma = ReadMa();
            if (ma < lo) lo = ma;
            if (ma > hi) hi = ma;

            if (ma > 1.0f) {
                float rTotal = VM_VOLTS / (ma / 1000.0f);
                printf("    t=%2lus  %6.1f mA   implies %6.1f ohm total, "
                       "%6.1f ohm beyond the coil\r\n",
                       (unsigned long)((HAL_GetTick() - t0) / 1000U), ma,
                       rTotal, rTotal - COIL_OHMS);
            } else {
                printf("    t=%2lus  %6.1f mA\r\n",
                       (unsigned long)((HAL_GetTick() - t0) / 1000U), ma);
            }
            nextReport += REPORT_EVERY_MS;
        }
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        HAL_Delay(20U);
    }

    if ((hi - lo) > 30.0f) {
        printf("    varied by %.0f mA during this hold - the connection is moving\r\n",
               hi - lo);
    }
}

/* ========================================================================= */
int main(void)
{
    HAL_Init();
    bootStage = "SystemClock_Config";
    SystemClock_Config();
    bootStage = "GPIO";
    GPIO_Init();
    bootStage = "LPUART1";
    LPUART1_Init();
    uartReady = true;
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("\r\n\r\n=== DRV8251A long-hold test, NUCLEO-L452RE-P ===\r\n");
    printf("VM %.1f V | coil %.1f ohm | a clean path gives %.0f mA\r\n",
           VM_VOLTS, COIL_OHMS, VM_VOLTS / COIL_OHMS * 1000.0f);
    printf("\r\nWhile a DRIVE hold is running, measure DC volts at these points.\r\n");
    printf("At 265 mA almost all 12 V is across the coil. At 80 mA about 8.6 V\r\n");
    printf("is being lost somewhere else - find which gap it appears across:\r\n");
    printf("  supply + terminal  ->  VM pin 5          want < 0.1 V\r\n");
    printf("  VM pin 5           ->  GND pin 7         want 12 V\r\n");
    printf("  OUT1 pin 6         ->  coil lead A       want < 0.1 V\r\n");
    printf("  coil lead A        ->  coil lead B       want ~11 V\r\n");
    printf("  coil lead B        ->  OUT2 pin 8        want < 0.1 V\r\n");
    printf("  GND pin 7          ->  supply - terminal want < 0.1 V\r\n");

    bootStage = "TIM2 PWM";
    TIM2_PWM_Init();
    SetRaw(0U, 0U);
    bootStage = "ADC1";
    ADC1_Init();

    HAL_Delay(50U);
    adcZeroCounts = AdcAverageCounts();
    printf("\r\nIPROPI zero offset %.1f counts (%.3f V)\r\n",
           adcZeroCounts, adcZeroCounts * VDDA_VOLTS / 4095.0f);
    bootStage = "running";

    uint32_t cycle = 0U;

    while (1)
    {
        cycle++;
        printf("\r\n==================== cycle %lu ====================\r\n",
               (unsigned long)cycle);

        printf("\r\n  Probe OUT1 (pin 6) and OUT2 (pin 8) to GND during this hold.\r\n");
        printf("  Healthy forward: OUT1 about 11.9 V, OUT2 about 0.1 V.\r\n");
        SetRaw(PWM_FULL, 0U);
        Hold("FORWARD, full drive", DRIVE_HOLD_MS);

        SetRaw(0U, 0U);
        Hold("off", OFF_HOLD_MS);

        SetRaw(PWM_FULL, PWM_FULL);
        Hold("BRAKE", BRAKE_HOLD_MS);

        SetRaw(0U, 0U);
        Hold("off", OFF_HOLD_MS);

        printf("\r\n  Probe OUT1 and OUT2 again now. Healthy reverse is the mirror:\r\n");
        printf("    OUT2 about 11.9 V, OUT1 about 0.1 V.\r\n");
        printf("  If OUT2 reads ~3.4 V instead, high-side FET 2 is the problem.\r\n");
        printf("  If OUT1 reads ~8.6 V instead, low-side FET 1 is the problem.\r\n");
        printf("  If both look right, measure the coil leads - the loss is a joint.\r\n");
        SetRaw(0U, PWM_FULL);
        Hold("REVERSE, full drive", DRIVE_HOLD_MS);

        SetRaw(0U, 0U);
        Hold("off", OFF_HOLD_MS);
    }
}

/* ========================================================================= */
/*  Peripheral set-up - self-contained                                       */
/* ========================================================================= */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef       osc = {0};
    RCC_ClkInitTypeDef       clk = {0};
    RCC_PeriphCLKInitTypeDef per = {0};

    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK) Error_Handler();

    osc.OscillatorType      = RCC_OSCILLATORTYPE_MSI;
    osc.MSIState            = RCC_MSI_ON;
    osc.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
    osc.MSIClockRange       = RCC_MSIRANGE_6;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_MSI;
    osc.PLL.PLLM            = 1;
    osc.PLL.PLLN            = 40;
    osc.PLL.PLLP            = RCC_PLLP_DIV7;
    osc.PLL.PLLQ            = RCC_PLLQ_DIV2;
    osc.PLL.PLLR            = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) Error_Handler();

    per.PeriphClockSelection  = RCC_PERIPHCLK_LPUART1 | RCC_PERIPHCLK_ADC;
    per.Lpuart1ClockSelection = RCC_LPUART1CLKSOURCE_PCLK1;
    per.AdcClockSelection     = RCC_ADCCLKSOURCE_SYSCLK;
    if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK) Error_Handler();
}

static void GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
    g.Pin   = LED_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &g);

    g.Pin  = GPIO_PIN_0;                     /* PA0 analog, ADC1_IN5 */
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);

    g.Mode  = GPIO_MODE_AF_PP;
    g.Pull  = GPIO_PULLDOWN;
    g.Speed = GPIO_SPEED_FREQ_HIGH;

    g.Pin       = GPIO_PIN_3;                /* PB3  -> IN1, TIM2_CH2 */
    g.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOB, &g);

    g.Pin       = GPIO_PIN_15;               /* PA15 -> IN2, TIM2_CH1 */
    g.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &g);
}

static HAL_StatusTypeDef AdcPowerUp(void)
{
    uint32_t cr = ADC1->CR & ~(ADC_CR_ADEN | ADC_CR_ADDIS | ADC_CR_ADSTART |
                               ADC_CR_JADSTART | ADC_CR_ADSTP | ADC_CR_JADSTP);
    ADC1->CR = cr & ~ADC_CR_DEEPPWD;
    ADC1->CR = (cr & ~ADC_CR_DEEPPWD) | ADC_CR_ADVREGEN;

    uint32_t t0 = HAL_GetTick();
    while ((ADC1->CR & ADC_CR_ADVREGEN) == 0U) {
        if ((HAL_GetTick() - t0) > 10U) return HAL_ERROR;
    }
    HAL_Delay(2U);
    return HAL_OK;
}

static void ADC1_Init(void)
{
    ADC_ChannelConfTypeDef s = {0};

    __HAL_RCC_ADC_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    if (AdcPowerUp() != HAL_OK) {
        printf("ADC voltage regulator did not start - the ADC has no clock.\r\n");
        Error_Handler();
    }

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_ASYNC_DIV1;
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait      = DISABLE;
    hadc1.Init.ContinuousConvMode    = ENABLE;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.OversamplingMode      = DISABLE;

    hadc1.State     = HAL_ADC_STATE_READY;
    hadc1.ErrorCode = HAL_ADC_ERROR_NONE;
    hadc1.Lock      = HAL_UNLOCKED;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

    s.Channel      = ADC_CHANNEL_5;
    s.Rank         = ADC_REGULAR_RANK_1;
    s.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
    s.SingleDiff   = ADC_SINGLE_ENDED;
    s.OffsetNumber = ADC_OFFSET_NONE;
    s.Offset       = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &s) != HAL_OK) Error_Handler();

    hdma_adc1.Instance                 = DMA1_Channel1;
    hdma_adc1.Init.Request             = DMA_REQUEST_0;
    hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode                = DMA_CIRCULAR;
    hdma_adc1.Init.Priority            = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) Error_Handler();
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) Error_Handler();
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcBuf, ADC_BUF_LEN) != HAL_OK) Error_Handler();
    __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT | DMA_IT_TC);

    printf("ADC1 OK (PA0 = ADC1_IN5)\r\n");
}

static void TIM2_PWM_Init(void)
{
    TIM_ClockConfigTypeDef  clk = {0};
    TIM_MasterConfigTypeDef mst = {0};
    TIM_OC_InitTypeDef      oc  = {0};

    __HAL_RCC_TIM2_CLK_ENABLE();

    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 0;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = PWM_TOP;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();

    clk.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &clk) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) Error_Handler();

    mst.MasterOutputTrigger = TIM_TRGO_RESET;
    mst.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &mst) != HAL_OK) Error_Handler();

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim2, &oc, IN1_CHANNEL) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_ConfigChannel(&htim2, &oc, IN2_CHANNEL) != HAL_OK) Error_Handler();

    if (HAL_TIM_PWM_Start(&htim2, IN1_CHANNEL) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Start(&htim2, IN2_CHANNEL) != HAL_OK) Error_Handler();
}

static void LPUART1_Init(void)
{
    hlpuart1.Instance                    = LPUART1;
    hlpuart1.Init.BaudRate               = 115200;
    hlpuart1.Init.WordLength             = UART_WORDLENGTH_8B;
    hlpuart1.Init.StopBits               = UART_STOPBITS_1;
    hlpuart1.Init.Parity                 = UART_PARITY_NONE;
    hlpuart1.Init.Mode                   = UART_MODE_TX_RX;
    hlpuart1.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
    hlpuart1.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
    hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&hlpuart1) != HAL_OK) Error_Handler();
}

/* ========================================================================= */
static void BusyWait(volatile uint32_t n) { while (n--) { __NOP(); } }

void Error_Handler(void)
{
    if (htim2.Instance != NULL) {
        __HAL_TIM_SET_COMPARE(&htim2, IN1_CHANNEL, 0U);
        __HAL_TIM_SET_COMPARE(&htim2, IN2_CHANNEL, 0U);
    }
    __disable_irq();

    while (1) {
        if (uartReady) {
            const char *a = "\r\nFATAL: start-up failed at: ";
            UartPut(a, (int)strlen(a));
            UartPut(bootStage, (int)strlen(bootStage));
            UartPut("\r\n", 2);
        }
        for (int i = 0; i < 20; i++) {
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
            BusyWait(1600000U);
        }
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file; (void)line;
}
#endif
