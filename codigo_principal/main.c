/**
  ******************************************************************************
  * Conversor Buck - Sinal 6 em MALHA ABERTA (sem controle, sem ADC)
  * Placa : WeAct Black Pill STM32F411CEU6 (cristal HSE de 25 MHz)
  *
  * Entrada fixa em E = 24 V. A cada periodo de chaveamento (7500 Hz) a
  * referencia do Sinal 6 avanca uma amostra e a razao ciclica vira
  *     d = Vref / E
  * Sinal 6 (50 Hz, 150 amostras por periodo):
  *     n = 0..143   : sobe de 6 V a 18 V  (~19 ms)  -> d de 25 % a 75 %
  *     n = 144..149 : desce de 18 V a 6 V (~1 ms)   -> d de 75 % a 25 %
  *
  * Pinos:
  *   PA6  (A6) -> TIM3_CH1 : PWM 7500 Hz (para o 6N137 / driver)
  *   G         -> GND
  *   PC13      -> LED da placa (pisca a 1 Hz = firmware rodando)
  *
  * O 6N137 inverte o sinal: com PWM_INVERTIDO = 1 o pino PA6 mostra o
  * complemento (75 % -> 25 %) para que a CHAVE veja d = Vref/E.
  *
  * Clock: HSE 25 MHz -> PLL -> 96 MHz ; TIM3 = 96 MHz
  * TIM3 center-aligned: f = 96 MHz / (2 * 6400) = 7500 Hz
  ******************************************************************************
  */
#include "main.h"
#include <stdint.h>

/* ---------------- Ajustes ---------------- */
#define E_FONTE        24.0f   /* entrada fixa [V]                         */
#define PWM_INVERTIDO  1       /* 1 = complemento (driver inverte): CCR = ARR - d ; 0 = PA6 alto durante d */

/* ---------------- Sinal 6 ---------------- */
#define N_PERIODO   150u       /* 7500 Hz / 50 Hz                          */
#define N_SUBIDA    143u       /* 19 ms subindo                            */
#define N_DESCIDA   7u         /*  1 ms descendo                           */
#define VMIN        6.0f
#define VMAX        18.0f

/* ---------------- PWM ---------------- */
#define PWM_ARR     6400u      /* 96 MHz / (2 * 6400) = 7500 Hz            */

TIM_HandleTypeDef htim3;       /* usado tambem pelo stm32f4xx_it.c / msp   */

/* Para acompanhar em Live Expressions */
volatile uint32_t n_amostra = 0;
volatile float    vref      = VMIN;
volatile float    duty      = VMIN / E_FONTE;
volatile uint32_t ccr_pwm   = 0;

void SystemClock_Config(void);
static void GPIO_Init(void);
static void TIM3_PWM_Init(void);

/* Rampa do Sinal 6 pela amostra n (0..N_PERIODO-1) */
static float sinal6(uint32_t n)
{
  if (n <= N_SUBIDA)
  {
    return VMIN + (VMAX - VMIN) * (float)n / (float)N_SUBIDA;
  }
  return VMAX - (VMAX - VMIN) * (float)(n - N_SUBIDA) / (float)N_DESCIDA;
}

/* Razao ciclica da CHAVE (0..1) -> CCR do TIM3 */
static uint32_t duty_para_ccr(float d)
{
  if (d < 0.0f) d = 0.0f;
  if (d > 1.0f) d = 1.0f;
  uint32_t c = (uint32_t)(d * (float)PWM_ARR + 0.5f);
#if PWM_INVERTIDO
  c = PWM_ARR - c;
#endif
  return c;
}

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  GPIO_Init();
  TIM3_PWM_Init();

  /* Primeiro valor da rampa ja no CCR antes de ligar o PWM */
  vref    = sinal6(0);
  duty    = vref / E_FONTE;
  ccr_pwm = duty_para_ccr(duty);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr_pwm);

  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim3);          /* interrupcao de update */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

  while (1)
  {
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    HAL_Delay(500);
  }
}

/* Update do TIM3: em center-aligned ocorre no topo e no fundo.
 * So avanca a rampa no fundo (DIR = 0) -> exatamente 7500 vezes por segundo. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM3)
  {
    return;
  }
  if (htim->Instance->CR1 & TIM_CR1_DIR)  /* contando para baixo = topo */
  {
    return;
  }

  n_amostra++;
  if (n_amostra >= N_PERIODO)
  {
    n_amostra = 0;
  }

  vref    = sinal6(n_amostra);
  duty    = vref / E_FONTE;               /* malha aberta: Vo = d * E */
  ccr_pwm = duty_para_ccr(duty);
  __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, ccr_pwm);
}

/* HSE 25 MHz -> PLL -> 96 MHz */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState       = RCC_HSE_ON;
  osc.PLL.PLLState   = RCC_PLL_ON;
  osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM       = 25;
  osc.PLL.PLLN       = 192;
  osc.PLL.PLLP       = RCC_PLLP_DIV2;
  osc.PLL.PLLQ       = 4;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK)
  {
    /* Cristal HSE nao partiu: usa o HSI interno (16 MHz) -> PLL -> 96 MHz */
    RCC_OscInitTypeDef hsi = {0};
    hsi.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    hsi.HSIState            = RCC_HSI_ON;
    hsi.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    hsi.PLL.PLLState        = RCC_PLL_ON;
    hsi.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    hsi.PLL.PLLM            = 16;
    hsi.PLL.PLLN            = 192;
    hsi.PLL.PLLP            = RCC_PLLP_DIV2;
    hsi.PLL.PLLQ            = 4;
    if (HAL_RCC_OscConfig(&hsi) != HAL_OK)
    {
      Error_Handler();
    }
  }

  clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV2;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* PC13 = LED */
static void GPIO_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  g.Pin   = LED_Pin;
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &g);
}

/* TIM3 CH1 no PA6: PWM center-aligned, 7500 Hz, com interrupcao de update */
static void TIM3_PWM_Init(void)
{
  TIM_OC_InitTypeDef oc = {0};

  htim3.Instance               = TIM3;
  htim3.Init.Prescaler         = 0;
  htim3.Init.CounterMode       = TIM_COUNTERMODE_CENTERALIGNED1;
  htim3.Init.Period            = PWM_ARR;
  htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  oc.OCMode     = TIM_OCMODE_PWM1;
  oc.Pulse      = 0;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_TIM_MspPostInit(&htim3);   /* PA6 em AF2 (TIM3_CH1) */
}

/* Clock e interrupcao do TIM3 (HAL_TIM_PWM_Init chama esta funcao) */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3)
  {
    __HAL_RCC_TIM3_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
