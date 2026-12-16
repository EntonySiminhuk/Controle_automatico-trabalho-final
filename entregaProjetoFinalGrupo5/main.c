/* ============================================================================
 * Projeto: Controle Digital PID de Conversor Estatico Buck
 * Autores: Lucas Arruda, Entony Simimhuk, Carlos Ribas
 * Microcontrolador: STM32F411CCU6 (Black Pill)
 *
 * Pinagem:
 *   PA6 (TIM3_CH1) -> Saida PWM (driver isolado 6N137)
 *   PA1 (ADC1_IN1) -> Entrada analogica (saida do condicionamento: 0 a 3,3 V)
 *   PA0            -> Botao KEY (parada de emergencia)
 *   PC13           -> LED de status (1 Hz = normal; aceso fixo = falha)
 * ============================================================================ */
#include <stdint.h>

/* ================= Modo de operacao e constantes do projeto ================= */
#define MALHA_FECHADA       1
#define MALHA_AUTO          1
#define PWM_INVERTIDO       1
#define ADC_CANAL           1u

#define PWM_ARR             6666u               /* fs = 100 MHz / (2 * 6667) = 7,5 kHz */
#define N_AMOSTRAS          150u                /* fs / f1 = 7500 / 50 Hz */
#define N_SUBIDA            143u                /* 19 ms de subida */
#define N_DESCIDA           7u                  /*  1 ms de descida */
#define N_MEDIA             150u                /* Janela de media movel (20 ms) */
#define LED_DIV             3750u               /* Divisor para pisca do LED em 1 Hz */

#define VO_BASE             6.0f
#define VO_PICO             18.0f
#define EAD                 3.3f                /* Fundo de escala do ADC */
#define ADC_MAX             4095.0f
#define K                   (1.0f / 12.0f)      /* Ganho do divisor resistivo */
#define OFFSET_ADC          0.5f                /* Offset do condicionamento */

#define E                   24.0f
#define DUTY_CICLE_CONST    ((float)PWM_ARR / E)
#define VO_MIN              0.0f
#define VO_MAX              E

/* Parametros de protecao e partida suave */
#define VO_SEM_ENTRADA      3.0f
#define VO_ESPERA_ENTRADA   1.2f
#define VO_DESARME          24.0f
#define VO_FALHA_MAX        22.0f
#define VO_FALHA_MAX_ABERTA 28.0f
#define VO_FALHA_MIN        (-2.0f)
#define ERRO_FALHA          8.0f
#define N_ERRO_FALHA        30u
#define N_PARTIDA           3750u               /* Rampa de partida de 0,5 s */
#define ADC_TIMEOUT         5000u

/* ================= Registradores do STM32F411 ================= */
#define REG(a)       (*(volatile uint32_t *)(a))

#define RCC_CR       REG(0x40023800)
#define RCC_PLLCFGR  REG(0x40023804)
#define RCC_CFGR     REG(0x40023808)
#define RCC_AHB1ENR  REG(0x40023830)
#define RCC_APB1ENR  REG(0x40023840)
#define RCC_APB2ENR  REG(0x40023844)
#define FLASH_ACR    REG(0x40023C00)
#define PWR_CR       REG(0x40007000)

#define GPIOA_MODER  REG(0x40020000)
#define GPIOA_OSPEED REG(0x40020008)
#define GPIOA_PUPDR  REG(0x4002000C)
#define GPIOA_IDR    REG(0x40020010)
#define GPIOA_AFRL   REG(0x40020020)
#define GPIOB_MODER  REG(0x40020400)
#define GPIOB_PUPDR  REG(0x4002040C)
#define GPIOC_MODER  REG(0x40020800)
#define GPIOC_ODR    REG(0x40020814)
#define GPIOC_BSRR   REG(0x40020818)

#define TIM3_CR1     REG(0x40000400)
#define TIM3_DIER    REG(0x4000040C)
#define TIM3_SR      REG(0x40000410)
#define TIM3_EGR     REG(0x40000414)
#define TIM3_CCMR1   REG(0x40000418)
#define TIM3_CCER    REG(0x40000420)
#define TIM3_PSC     REG(0x40000428)
#define TIM3_ARR     REG(0x4000042C)
#define TIM3_CCR1    REG(0x40000434)

#define ADC1_SR      REG(0x40012000)
#define ADC1_CR1     REG(0x40012004)
#define ADC1_CR2     REG(0x40012008)
#define ADC1_SMPR1   REG(0x4001200C)
#define ADC1_SMPR2   REG(0x40012010)
#define ADC1_SQR1    REG(0x4001202C)
#define ADC1_SQR3    REG(0x40012034)
#define ADC1_DR      REG(0x4001204C)
#define ADC_CCR      REG(0x40012304)

#define NVIC_ISER0   REG(0xE000E100)
#define TIM3_IRQn    29u

/* ================= Variaveis de controle ================= */
volatile uint16_t adc_value   = 0;
volatile float    V_adc       = 0.0f;
volatile float    vo_medido   = 0.0f;
volatile float    vo_medio    = 0.0f;
volatile float    vref        = VO_BASE;
volatile float    erro        = 0.0f;
volatile float    uPIDk       = VO_BASE;
volatile uint16_t duty_normal = 0;
volatile uint16_t pwm_buck    = 0;
volatile uint16_t n           = 0;
volatile uint32_t n_amostras  = 0;
volatile uint8_t  clock_hsi   = 0;

/* ============================================================================
 * 1. PESOS (GANHOS) DO  PID
 * Valores obtidos por sintonia experimental em bancada para estabilidade da malha.
 * ============================================================================ */
volatile float    Kp          = 0.08f;  
volatile float    Ki          = 0.08f;  
volatile float    Kd          = 0.08f;  

/* Estados de operacao e protecao */
volatile uint32_t malha_ativa = 0;
volatile uint32_t desarmes    = 0;
volatile uint32_t falha       = 0;
volatile float    vo_na_falha = 0.0f;
volatile uint32_t partida     = 0;

/* Buffer de captura*/
#define N_CAP        (5u * N_AMOSTRAS)
#define N_DIAG       1500u
#define N_DIAG_PINO  500u
#define N_PINOS      5u

volatile uint32_t captura        = 0;
volatile uint32_t cap_idx        = 0;
volatile uint16_t cap_buf[N_CAP];
volatile float    vadc_med_fundo = 0.0f;
volatile uint16_t adc_min        = 4095;
volatile uint16_t adc_max        = 0;
volatile float    vadc_pino[5]   = {0};
volatile uint32_t adc_timeouts   = 0;

static const uint8_t canal_diag[N_PINOS] = { 1u, 2u, 3u, 8u, 17u };

#if MALHA_FECHADA
static float uIk1 = VO_BASE;    /* Memoria da parcela integral anterior: uI(k-1) */
static float ek1  = 0.0f;       /* Memoria do erro anterior: e(k-1) */
#endif

/* ================= Funcoes auxiliares ================= */
static uint16_t ler_adc(uint32_t canal)
{
  ADC1_SQR3 = canal;
  ADC1_SR   = 0;
  ADC1_CR2 |= (1u << 30);
  for (uint32_t t = 0; t < ADC_TIMEOUT; t++)
  {
    if (ADC1_SR & (1u << 1)) return (uint16_t)(ADC1_DR & 0xFFFu);
  }
  adc_timeouts++;
  return adc_value;
}

static float sinal6(uint16_t k)
{
  if (k <= N_SUBIDA)
    return VO_BASE + (VO_PICO - VO_BASE) * (float)k / (float)N_SUBIDA;
  return VO_PICO - (VO_PICO - VO_BASE) * (float)(k - N_SUBIDA) / (float)N_DESCIDA;
}

/* ============================================================================
 * 2. GERACAO DO SINAL PWM (CONVERSAO DA ACAO DE CONTROLE PARA DUTY CYCLE)
 * Converte a tensao de controle u (0..E) em contagens do registrador TIM3_CCR1,
 * aplicando a inversao logica exigida pelo driver optoacoplador 6N137.
 * ============================================================================ */
static uint16_t tensao_para_ccr(float u)
{
  if (!(u >= VO_MIN)) u = VO_MIN;
  if (u > VO_MAX)     u = VO_MAX;
  uint16_t d = (uint16_t)(u * DUTY_CICLE_CONST);
  if (d > PWM_ARR) d = PWM_ARR;
  duty_normal = d;
#if PWM_INVERTIDO
  pwm_buck = (uint16_t)(PWM_ARR - d);
#else
  pwm_buck = d;
#endif
  return pwm_buck;
}

/* ================= Inicializacao de perifericos ================= */
static void clock_100mhz(void)
{
  RCC_APB1ENR |= (1u << 28);
  (void)RCC_APB1ENR;
  PWR_CR = (PWR_CR & ~(3u << 14)) | (3u << 14);

  RCC_CR |= (1u << 16);
  uint32_t t = 0;
  while (!(RCC_CR & (1u << 17)) && (++t < 2000000u)) { }

  uint32_t pll;
  if (RCC_CR & (1u << 17))
  {
    pll = (25u << 0) | (1u << 22);
  }
  else
  {
    RCC_CR &= ~(1u << 16);
    pll = (16u << 0);
    clock_hsi = 1;
  }

  RCC_PLLCFGR = pll | (200u << 6) | (0u << 16) | (4u << 24);
  RCC_CR |= (1u << 24);
  while (!(RCC_CR & (1u << 25))) { }

  FLASH_ACR = (3u << 0) | (1u << 8) | (1u << 9) | (1u << 10);
  while ((FLASH_ACR & 0xFu) != 3u) { }

  RCC_CFGR = (0u << 4) | (4u << 10) | (0u << 13);
  RCC_CFGR |= 2u;
  while (((RCC_CFGR >> 2) & 3u) != 2u) { }
}

static void gpio_init(void)
{
  RCC_AHB1ENR |= (1u << 0) | (1u << 1) | (1u << 2);
  (void)RCC_AHB1ENR;

  GPIOC_BSRR  = (1u << 13);
  GPIOC_MODER = (GPIOC_MODER & ~(3u << 26)) | (1u << 26);

  GPIOA_MODER &= ~(3u << 0);
  GPIOA_PUPDR  = (GPIOA_PUPDR & ~(3u << 0)) | (1u << 0);
  GPIOA_PUPDR &= ~((3u << 2) | (3u << 4) | (3u << 6));
  GPIOA_MODER |=  (3u << 2) | (3u << 4) | (3u << 6);
  GPIOB_PUPDR &= ~(3u << 0);
  GPIOB_MODER |=  (3u << 0);
}

static void adc_init(void)
{
  RCC_APB2ENR |= (1u << 8);
  (void)RCC_APB2ENR;
  ADC_CCR    = (ADC_CCR & ~(3u << 16)) | (1u << 16) | (1u << 23);
  ADC1_CR1   = 0;
  ADC1_SMPR2 = (3u << 3) | (3u << 6) | (3u << 9) | (3u << 24);
  ADC1_SMPR1 = (7u << 21);
  ADC1_SQR1  = 0;
  ADC1_SQR3  = ADC_CANAL;
  ADC1_CR2   = (1u << 0);
  for (volatile int i = 0; i < 1000; i++) { }
}

/* Configuracao do hardware do PWM (TIM3 Canal 1 no pino PA6, modo center-aligned) */
static void tim3_init(uint16_t ccr_inicial)
{
  RCC_APB1ENR |= (1u << 1);
  (void)RCC_APB1ENR;

  TIM3_CR1   = 0;
  TIM3_PSC   = 0;
  TIM3_ARR   = PWM_ARR;
  TIM3_CCR1  = ccr_inicial;
  TIM3_CCMR1 = (6u << 4) | (1u << 3);   /* PWM Modo 1 com preload habilitado */
  TIM3_CCER  = (1u << 0);               /* Habilita saida do canal 1 (CC1E) */
  TIM3_CR1   = (1u << 7) | (1u << 5);   /* Contagem center-aligned (7,5 kHz) */
  TIM3_EGR   = 1u;
  TIM3_SR    = 0;
  TIM3_DIER  = 1u;                      /* Habilita interrupcao de atualizacao */

  GPIOA_AFRL   = (GPIOA_AFRL & ~(0xFu << 24)) | (2u << 24); /* PA6 como TIM3_CH1 */
  GPIOA_OSPEED |= (2u << 12);
  GPIOA_MODER  = (GPIOA_MODER & ~(3u << 12)) | (2u << 12);

  NVIC_ISER0 = (1u << TIM3_IRQn);
  TIM3_CR1  |= 1u;                      /* Inicia o timer e a geracao de PWM */
}

/* ================= Rotina de interrupcao (7,5 kHz) ================= */
void TIM3_IRQHandler(void)
{
  static uint32_t cont_led = 0, cont_media = 0;
  static float    soma_vo  = 0.0f;
  static uint32_t soma_fundo = 0, cont_fundo = 0;
  static uint32_t soma_pino[N_PINOS] = {0}, cont_pino[N_PINOS] = {0};
  static uint8_t  i_pino = 0;
  static uint16_t mn = 4095, mx = 0;

  TIM3_SR = ~1u;

  /* Topo da contagem: varredura auxiliar dos canais analogicos */
  if (TIM3_CR1 & (1u << 4))
  {
    soma_pino[i_pino] += ler_adc(canal_diag[i_pino]);
    if (++cont_pino[i_pino] >= N_DIAG_PINO)
    {
      vadc_pino[i_pino] = ((float)soma_pino[i_pino] / (float)N_DIAG_PINO / ADC_MAX) * EAD;
      soma_pino[i_pino] = 0;
      cont_pino[i_pino] = 0;
    }
    if (++i_pino >= N_PINOS) i_pino = 0;
    return;
  }
  n_amostras++;

  /* (i) Aquisicao ADC e reconstrucao da tensao de saida */
  adc_value = ler_adc(ADC_CANAL);

  if (captura == 1u && n == 0u) { cap_idx = 0; captura = 2u; }
  if (captura == 2u)
  {
    cap_buf[cap_idx] = adc_value;
    if (++cap_idx >= N_CAP) captura = 3u;
  }

  V_adc = ((float)adc_value / ADC_MAX) * EAD;

  soma_fundo += adc_value;
  if (adc_value < mn) mn = adc_value;
  if (adc_value > mx) mx = adc_value;
  if (++cont_fundo >= N_DIAG)
  {
    vadc_med_fundo = ((float)soma_fundo / (float)N_DIAG / ADC_MAX) * EAD;
    adc_min = mn;
    adc_max = mx;
    soma_fundo = 0;
    cont_fundo = 0;
    mn = 4095;
    mx = 0;
  }

  vo_medido = (V_adc - OFFSET_ADC) / K;

  soma_vo += vo_medido;
  if (++cont_media >= N_MEDIA)
  {
    vo_medio   = soma_vo / (float)N_MEDIA;
    soma_vo    = 0.0f;
    cont_media = 0;
  }

  /* (ii) Geracao da referencia (Sinal 6) e calculo do erro e(k) */
  vref = sinal6(n);
  float ek = vref - vo_medido;
  erro = ek;

  /* ==========================================================================
   * 3. ALGORITMO DE CONTROLE (MALHA FECHADA DO PID )
   * Calcula a acao de controle u(k) a partir do erro e(k), aplica saturacao
   * entre 0 e E (24 V) com anti-windup (clamping) e atualiza a memoria.
   * ========================================================================== */
#if MALHA_FECHADA
  static uint32_t cont_sem_entrada = 0;
  static uint32_t cont_com_entrada = 0;
  static uint32_t malha_ant = 0;

  if (malha_ativa && vo_medido > VO_DESARME) { malha_ativa = 0; desarmes++; }

  if (vo_medio < VO_SEM_ENTRADA)
  {
    cont_com_entrada = 0;
    if (cont_sem_entrada < 0xFFFFFFFFu) cont_sem_entrada++;
    if (cont_sem_entrada >= 750u) malha_ativa = 0;
    if (cont_sem_entrada == 750u && partida >= N_PARTIDA) partida = 0;
  }
  else
  {
    cont_sem_entrada = 0;
#if MALHA_AUTO
    if (cont_com_entrada < 750u) cont_com_entrada++;
    else if (!falha && partida >= N_PARTIDA) malha_ativa = 1;
#endif
  }

  if (!malha_ativa)
  {
    uPIDk     = vref;   /* Operacao em malha aberta (antes do fechamento) */
    malha_ant = 0;
  }
  else
  {
    /* Transicao suave (bumpless transfer) ao fechar a malha */
    if (!malha_ant) { uIk1 = uPIDk; ek1 = ek; malha_ant = 1; }

    /* Calculo das parcelas do PID paralelo discreto */
    float uPk = Kp * ek;                /* Parcela Proporcional */
    float uIk = uIk1 + Ki * ek;         /* Parcela Integral */
    float uDk = Kd * (ek - ek1);        /* Parcela Derivativa */
    float u   = uPk + uIk + uDk;        /* Acao de controle total */

    /* Saturacao do atuador (0..E) com anti-windup (congela integrador) */
    if (u > VO_MAX)      { u = VO_MAX; uIk = uIk1; }
    else if (u < VO_MIN) { u = VO_MIN; uIk = uIk1; }

    /* Atualizacao dos estados para a proxima amostra (k + 1) */
    uIk1  = uIk;
    ek1   = ek;
    uPIDk = u;
  }
#else
  uPIDk = vref;
#endif

  /* (iv) Protecoes e rampa de partida suave */
  {
    static uint32_t cont_erro = 0;
    uint32_t causa = 0;
    float e_abs = (erro < 0.0f) ? -erro : erro;
    if (malha_ativa && e_abs > ERRO_FALHA) cont_erro++; else cont_erro = 0;

    if (vo_medido > (malha_ativa ? VO_FALHA_MAX : VO_FALHA_MAX_ABERTA)) causa = 1u;
    else if (malha_ativa && vo_medido < VO_FALHA_MIN)   causa = 2u;
    else if (cont_erro >= N_ERRO_FALHA)                 causa = 3u;
    else if (!(GPIOA_IDR & (1u << 0)))                  causa = 4u;

    if (causa && !falha) { falha = causa; vo_na_falha = vo_medido; }

    if (falha)
    {
      malha_ativa = 0;
      partida     = 0;
      uPIDk       = 0.0f;
    }
    else if (partida < N_PARTIDA)
    {
      if (!(vo_medio < VO_ESPERA_ENTRADA && partida >= N_PARTIDA / 5u))
        partida++;
      malha_ativa = 0;
      uPIDk = uPIDk * (float)partida / (float)N_PARTIDA;
    }
  }

  /* (v) Aplicacao da acao de controle no registrador de comparacao do PWM */
  TIM3_CCR1 = tensao_para_ccr(uPIDk);

  n++;
  if (n >= N_AMOSTRAS) n = 0;

  /* Sinalizacao visual no LED PC13 */
  if (falha)
  {
    GPIOC_BSRR = (1u << (13 + 16));
  }
  else if (++cont_led >= LED_DIV)
  {
    cont_led = 0;
    GPIOC_ODR ^= (1u << 13);
  }
}

int main(void)
{
  clock_100mhz();
  gpio_init();
  adc_init();
  tim3_init(tensao_para_ccr(VO_BASE));

  while (1) { }
}