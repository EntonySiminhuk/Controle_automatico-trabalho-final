/* ==================================================================
   main.c - Buck, Sinal 6 - MALHA FECHADA (PID) com protecoes
   Black Pill STM32F411, escrito direto nos registradores (sem HAL).

   Base: bloco C do QSPICE (SIMULACAO_QSPICE/stm32.cpp). Mesmas constantes:
     F_TIM = 100 MHz, ARR = 6666 -> 100 MHz/(2*6667) ~ 7,5 kHz (center-aligned)
     ADC 12 bits, EAD = 3,3 V, K = 1/12, OFFSET_ADC = 0,5 V, E = 24 V
   Ganhos do QSPICE (Kp 0,18 ; Ki 0,14 ; Kd 0,4) OSCILARAM no buck real.
   Ganhos em uso (sintonizados na bancada): Kp = Ki = Kd = 0,08.
   Veja README.md desta pasta para o historico completo.

   Funcionamento:
     - Partida suave: a acao sobe de 0 a 100 % em 0,5 s; sem os 24 V ela
       para em 20 % e espera a fonte.
     - Com os 24 V presentes (vo_medio > 3 V por 0,1 s) o PID liga sozinho
       (MALHA_AUTO = 1), sem degrau.
     - Flag de falha travada (PWM 0 %, LED fixo): sobretensao, subtensao,
       erro grande ou botao KEY (PA0). Rearme: python malha.py rearma.

   Rotina (TIM3 update no fundo da contagem = 7,5 kHz):
   (i)   ADC 12 bits -> vo_medido
   (ii)  referencia: rampa do Sinal 6 (150 amostras)
   (iii) acao: vref (malha aberta) ou PID paralelo (malha fechada)
   (iv)  saturacao 0..E com anti-windup
   (v-a) protecoes e partida suave
   (v)   duty_normal = uPIDk*DUTY_CICLE_CONST ; pwm_buck = ARR - duty_normal

   Pinos:
     PA6 (A6)  -> TIM3_CH1 : PWM -> resistor -> LED do 6N137
     PA1 (A1)  -> ADC1_IN1 : saida do condicionamento (0 a 3,3 V, NUNCA acima)
     PA0       -> botao KEY da placa (emergencia)
     PC13      -> LED da placa (pisca a 1 Hz; aceso fixo = falha)
     G         -> GND comum com o condicionamento
   ================================================================== */
#include <stdint.h>

/* ================= Modo de operacao ================= */
#define MALHA_FECHADA    1      /* 0 = validacao: d = vref/E, ADC so monitora */
                                /* 1 = PID fechando a malha (ganhos abaixo)    */
#define PWM_INVERTIDO    1      /* 1 = 6N137 inverte: CCR = ARR - duty_normal  */
#define ADC_CANAL        1u     /* canal do Vo: 1 = A1 (PA1) ; 2 = A2 (PA2) ;   */
                                /* 3 = A3 (PA3) ; 8 = B0 (PB0)                  */

/* ================= Constantes do projeto (iguais ao QSPICE) ================= */
#define PWM_ARR          6666u                  /* 100 MHz/(2*6667) = 7,5 kHz */
#define N_AMOSTRAS       150u                   /* fs/f1 = 7500/50            */
#define N_SUBIDA         143u                   /* 19 ms de subida            */
#define N_DESCIDA        7u                     /*  1 ms de descida           */
#define VO_BASE          6.0f
#define VO_PICO          18.0f

#define EAD              3.3f                   /* fundo de escala do ADC     */
#define ADC_MAX          4095.0f
#define K                (1.0f / 12.0f)         /* ganho do condicionamento   */
#define OFFSET_ADC       0.5f                   /* offset do condicionamento  */

#define E                24.0f
#define DUTY_CICLE_CONST ((float)PWM_ARR / E)
#define VO_MIN           0.0f                   /* saturacao 0..E             */
#define VO_MAX           E

/* Ganhos do QSPICE: Kp 0,18 ; Ki 0,14 ; Kd 0,4 -> oscilou no buck real.
 * Agora sao variaveis, ajustaveis pelo ST-Link sem regravar.              */

#define N_MEDIA          150u   /* media de vo_medido em 1 periodo da rampa   */
#define LED_DIV          3750u  /* 0,5 s -> LED a 1 Hz                         */
#define ADC_TIMEOUT      5000u

/* ================= Registradores do STM32F411 ================= */
#define REG(a)  (*(volatile uint32_t *)(a))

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

/* ================= Variaveis (para ler no debug / ST-Link) ================= */
volatile uint16_t adc_value   = 0;      /* leitura bruta 0..4095             */
volatile float    V_adc       = 0.0f;   /* tensao no PA1 [V]                 */
volatile float    vo_medido   = 0.0f;   /* Vo reconstruido [V]               */
volatile float    vo_medio    = 0.0f;   /* media de vo_medido em 20 ms [V]   */
volatile float    vref        = VO_BASE;
volatile float    erro        = 0.0f;   /* vref - vo_medido [V]              */
volatile float    uPIDk       = VO_BASE;/* acao em volts (0..E)              */
volatile uint16_t duty_normal = 0;
volatile uint16_t pwm_buck    = 0;      /* valor escrito no CCR1             */
volatile uint16_t n           = 0;      /* posicao na rampa (0..149)         */
volatile uint32_t n_amostras  = 0;      /* conta as interrupcoes             */
volatile uint8_t  clock_hsi   = 0;      /* 1 = cristal nao partiu            */

/* Diagnostico do ADC:
 *  - vadc_med_fundo/adc_min/adc_max: canal do controle (ADC_CANAL), 1500
 *    leituras no FUNDO da contagem.
 *  - vadc_pino[]: media de cada pino analogico candidato, lido no TOPO da
 *    contagem em rodizio, para trocar o jumper sem regravar:
 *      vadc_pino[0] = A1 (PA1, IN1)   vadc_pino[1] = A2 (PA2, IN2)
 *      vadc_pino[2] = A3 (PA3, IN3)   vadc_pino[3] = B0 (PB0, IN8)
 *      vadc_pino[4] = VREFINT interno (IN17), deve dar ~1,21 V             */
volatile float    vadc_med_fundo = 0.0f;   /* [V] */
volatile uint16_t adc_min        = 4095;   /* menor leitura (fundo) no bloco */
volatile uint16_t adc_max        = 0;      /* maior leitura (fundo) no bloco */
volatile float    vadc_pino[5]   = {0};    /* [V]  A1, A2, A3, B0, VREFINT   */
volatile uint32_t adc_timeouts   = 0;      /* conversoes que nao terminaram  */

/* Captura de 5 periodos do Sinal 6 (750 amostras do ADC, comecando em n = 0).
 * Pelo ST-Link: escrever captura = 1; o laco espera n = 0, grava cap_buf[] e
 * termina com captura = 3.                                                   */
#define N_CAP  (5u * N_AMOSTRAS)
/* Chave da malha pelo ST-Link: parte SEMPRE em malha aberta (d = vref/E).
 * Com os 24 V ligados e estaveis, escrever malha_ativa = 1 liga o PID sem
 * degrau (integrador comeca na acao atual). Se o Vo medido ficar abaixo de
 * VO_SEM_ENTRADA por 0,1 s (24 V desligado), volta sozinho para malha aberta,
 * para o PID nao saturar em 100 % esperando a entrada.                      */
#define VO_SEM_ENTRADA  3.0f
volatile uint32_t malha_ativa = 0;      /* 0 aberta, 1 fechada (PID)         */
volatile float    Kp = 0.08f;           /* melhor PID estavel no buck real    */
volatile float    Ki = 0.08f;
volatile float    Kd = 0.08f;
#define VO_DESARME  24.0f                /* Vo medido acima disso: abre malha */
volatile uint32_t desarmes = 0;

/* FLAG DE SEGURANCA (travada). Qualquer causa abaixo poe o PWM em 0 % (chave
 * aberta, Vo cai a zero), abre a malha e acende o LED fixo. So volta escrevendo
 * falha = 0 pelo ST-Link (python malha.py rearma).
 *   1 = sobretensao   : Vo medido > VO_FALHA_MAX com a malha fechada, ou
 *                       > VO_FALHA_MAX_ABERTA com a malha aberta (na partida
 *                       em malha aberta o LC sobe ate ~24 V; foi medido 23,8 V)
 *   2 = subtensao     : Vo medido < VO_FALHA_MIN com a malha fechada
 *                       (o ADC so ve valor negativo quando a saida oscila)
 *   3 = erro grande   : |erro| > ERRO_FALHA por N_ERRO_FALHA amostras seguidas
 *                       com a malha fechada (4 ms, mais que a descida de 1 ms)
 *   4 = botao KEY     : botao da Black Pill (PA0) apertado                    */
#define VO_FALHA_MAX   22.0f
#define VO_FALHA_MAX_ABERTA  28.0f
#define VO_FALHA_MIN   (-2.0f)
#define ERRO_FALHA     8.0f
#define N_ERRO_FALHA   30u
volatile uint32_t falha = 0;
volatile float    vo_na_falha = 0.0f;   /* Vo medido no instante da falha     */

/* PARTIDA SUAVE: depois do reset e depois de cada falha, a acao em malha
 * aberta e multiplicada por um fator que sobe de 0 a 1 em N_PARTIDA amostras
 * (0,5 s). Assim o capacitor carrega devagar e a fonte de 24 V nao entra em
 * protecao pelo pico de corrente. A malha so pode fechar depois disso.      */
#define N_PARTIDA  3750u
#define VO_ESPERA_ENTRADA  1.2f       /* Vo medio abaixo disso = sem 24 V  */
volatile uint32_t partida = 0;          /* 0..N_PARTIDA                      */

/* MALHA_AUTO = 1: terminada a partida suave e com entrada presente (Vo medido
 * acima de VO_SEM_ENTRADA por 0,1 s), o PID liga sozinho. Se faltar a entrada
 * a malha abre (e fecha de novo quando a entrada voltar).                   */
#define MALHA_AUTO  1
volatile uint32_t captura = 0;            /* 0 parado, 1 armado, 2 gravando, 3 pronto */
volatile uint32_t cap_idx = 0;
volatile uint16_t cap_buf[N_CAP];

#define N_DIAG       1500u
#define N_DIAG_PINO  500u
#define N_PINOS      5u
static const uint8_t canal_diag[N_PINOS] = { 1u, 2u, 3u, 8u, 17u };

static uint16_t ler_adc(uint32_t canal)
{
  ADC1_SQR3 = canal;                             /* SQ1 = canal escolhido    */
  ADC1_SR   = 0;
  ADC1_CR2 |= (1u << 30);                        /* SWSTART                  */
  for (uint32_t t = 0; t < ADC_TIMEOUT; t++)
  {
    if (ADC1_SR & (1u << 1)) return (uint16_t)(ADC1_DR & 0xFFFu);
  }
  adc_timeouts++;
  return adc_value;                              /* timeout: repete a ultima */
}

#if MALHA_FECHADA
static float uIk1 = VO_BASE;            /* integrador parte de 6 V (QSPICE)  */
static float ek1  = 0.0f;
#endif

static float sinal6(uint16_t k)
{
  if (k <= N_SUBIDA)
    return VO_BASE + (VO_PICO - VO_BASE) * (float)k / (float)N_SUBIDA;
  return VO_PICO - (VO_PICO - VO_BASE) * (float)(k - N_SUBIDA) / (float)N_DESCIDA;
}

/* (v) tensao (0..E) -> contagens do CCR, com a inversao do 6N137 */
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

/* ---------------- Clock: 100 MHz (HSE 25 MHz, ou HSI 16 MHz se falhar) ---------------- */
static void clock_100mhz(void)
{
  RCC_APB1ENR |= (1u << 28);                     /* PWREN                    */
  (void)RCC_APB1ENR;
  PWR_CR = (PWR_CR & ~(3u << 14)) | (3u << 14);  /* VOS = scale 1            */

  RCC_CR |= (1u << 16);                          /* HSEON                    */
  uint32_t t = 0;
  while (!(RCC_CR & (1u << 17)) && (++t < 2000000u)) { }

  uint32_t pll;
  if (RCC_CR & (1u << 17))
  {
    pll = (25u << 0) | (1u << 22);               /* M = 25, fonte HSE        */
  }
  else
  {
    RCC_CR &= ~(1u << 16);
    pll = (16u << 0);                            /* M = 16, fonte HSI        */
    clock_hsi = 1;
  }
  /* VCO = 1 MHz * 200 = 200 MHz ; P = 2 -> 100 MHz ; Q = 4 */
  RCC_PLLCFGR = pll | (200u << 6) | (0u << 16) | (4u << 24);
  RCC_CR |= (1u << 24);                          /* PLLON                    */
  while (!(RCC_CR & (1u << 25))) { }

  FLASH_ACR = (3u << 0) | (1u << 8) | (1u << 9) | (1u << 10); /* 3 WS + caches */
  while ((FLASH_ACR & 0xFu) != 3u) { }

  /* AHB = 100 MHz, APB1 = 50 MHz (TIM3 = 100 MHz), APB2 = 100 MHz */
  RCC_CFGR = (0u << 4) | (4u << 10) | (0u << 13);
  RCC_CFGR |= 2u;                                /* SW = PLL                 */
  while (((RCC_CFGR >> 2) & 3u) != 2u) { }
}

static void gpio_init(void)
{
  RCC_AHB1ENR |= (1u << 0) | (1u << 1) | (1u << 2);  /* GPIOA, GPIOB, GPIOC */
  (void)RCC_AHB1ENR;

  GPIOC_BSRR  = (1u << 13);                      /* LED apagado              */
  GPIOC_MODER = (GPIOC_MODER & ~(3u << 26)) | (1u << 26);

  /* PA1, PA2, PA3 e PB0 analogicos, sem pull */
  GPIOA_MODER &= ~(3u << 0);                     /* PA0 (botao KEY) entrada  */
  GPIOA_PUPDR  = (GPIOA_PUPDR & ~(3u << 0)) | (1u << 0);   /* pull-up      */
  GPIOA_PUPDR &= ~((3u << 2) | (3u << 4) | (3u << 6));
  GPIOA_MODER |=  (3u << 2) | (3u << 4) | (3u << 6);
  GPIOB_PUPDR &= ~(3u << 0);
  GPIOB_MODER |=  (3u << 0);
}

static void adc_init(void)
{
  RCC_APB2ENR |= (1u << 8);                      /* ADC1EN                   */
  (void)RCC_APB2ENR;
  ADC_CCR    = (ADC_CCR & ~(3u << 16)) | (1u << 16) | (1u << 23); /* PCLK2/4 = 25 MHz, TSVREFE */
  ADC1_CR1   = 0;                                /* 12 bits, sem scan        */
  /* 56 ciclos nos canais 1, 2, 3 e 8 */
  ADC1_SMPR2 = (3u << 3) | (3u << 6) | (3u << 9) | (3u << 24);
  ADC1_SMPR1 = (7u << 21);                       /* canal 17 (VREFINT): 480 ciclos */
  ADC1_SQR1  = 0;                                /* 1 conversao              */
  ADC1_SQR3  = ADC_CANAL;                        /* SQ1 = canal do controle  */
  ADC1_CR2   = (1u << 0);                        /* ADON                     */
  for (volatile int i = 0; i < 1000; i++) { }
}

static void tim3_init(uint16_t ccr_inicial)
{
  RCC_APB1ENR |= (1u << 1);                      /* TIM3EN                   */
  (void)RCC_APB1ENR;

  TIM3_CR1   = 0;
  TIM3_PSC   = 0;
  TIM3_ARR   = PWM_ARR;
  TIM3_CCR1  = ccr_inicial;
  TIM3_CCMR1 = (6u << 4) | (1u << 3);            /* PWM modo 1, preload      */
  TIM3_CCER  = (1u << 0);                        /* CC1E, polaridade alta    */
  TIM3_CR1   = (1u << 7) | (1u << 5);            /* ARPE, center-aligned 1   */
  TIM3_EGR   = 1u;                               /* UG: carrega os preloads  */
  TIM3_SR    = 0;
  TIM3_DIER  = 1u;                               /* UIE                      */

  GPIOA_AFRL   = (GPIOA_AFRL & ~(0xFu << 24)) | (2u << 24);   /* PA6 = AF2   */
  GPIOA_OSPEED |= (2u << 12);
  GPIOA_MODER  = (GPIOA_MODER & ~(3u << 12)) | (2u << 12);

  NVIC_ISER0 = (1u << TIM3_IRQn);
  TIM3_CR1  |= 1u;                               /* CEN                      */
}

/* ---------------- Laco: 7,5 kHz (fundo da contagem do TIM3) ---------------- */
void TIM3_IRQHandler(void)
{
  static uint32_t cont_led = 0, cont_media = 0;
  static float    soma_vo  = 0.0f;
  static uint32_t soma_fundo = 0, cont_fundo = 0;
  static uint32_t soma_pino[N_PINOS] = {0}, cont_pino[N_PINOS] = {0};
  static uint8_t  i_pino = 0;
  static uint16_t mn = 4095, mx = 0;

  TIM3_SR = ~1u;                                 /* limpa UIF                */
  if (TIM3_CR1 & (1u << 4))                      /* DIR = 1: foi o topo      */
  {
    /* so diagnostico: um pino candidato por vez, em rodizio */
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

  /* (i) ADC 12 bits -> vo_medido */
  adc_value = ler_adc(ADC_CANAL);

  if (captura == 1u && n == 0u) { cap_idx = 0; captura = 2u; }
  if (captura == 2u)
  {
    cap_buf[cap_idx] = adc_value;
    if (++cap_idx >= N_CAP) captura = 3u;
  }
  V_adc     = ((float)adc_value / ADC_MAX) * EAD;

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

  /* (ii) referencia: rampa do Sinal 6 */
  vref = sinal6(n);
  float ek = vref - vo_medido;
  erro = ek;

#if MALHA_FECHADA
  static uint32_t cont_sem_entrada = 0;
  static uint32_t malha_ant = 0;
  if (malha_ativa && vo_medido > VO_DESARME) { malha_ativa = 0; desarmes++; }
  static uint32_t cont_com_entrada = 0;
  if (vo_medio < VO_SEM_ENTRADA)                 /* media: o Vo instantaneo passa abaixo de 3 V no vale da rampa */
  {
    cont_com_entrada = 0;
    if (cont_sem_entrada < 0xFFFFFFFFu) cont_sem_entrada++;
    if (cont_sem_entrada >= 750u) malha_ativa = 0;
    /* fonte caiu com a partida ja concluida: refaz a partida suave (uma vez) */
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
    uPIDk     = vref;                            /* malha aberta: d = vref/E */
    malha_ant = 0;
  }
  else
  {
  if (!malha_ant) { uIk1 = uPIDk; ek1 = ek; malha_ant = 1; }  /* sem degrau */

  /* (iii) PID paralelo (igual ao QSPICE) */
  float uPk = Kp * ek;
  float uIk = uIk1 + Ki * ek;
  float uDk = Kd * (ek - ek1);
  float u   = uPk + uIk + uDk;

  /* (iv) saturacao com anti-windup */
  if (u > VO_MAX)      { u = VO_MAX; uIk = uIk1; }
  else if (u < VO_MIN) { u = VO_MIN; uIk = uIk1; }
  uIk1  = uIk;
  ek1   = ek;
  uPIDk = u;
  }
#else
  /* (iii) VALIDACAO: sem controle, a acao e a propria referencia */
  uPIDk = vref;                                  /* d = vref/E               */
#endif

  /* (v-a) flag de seguranca */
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
      partida     = 0;                           /* rearme volta suave       */
      uPIDk       = 0.0f;                        /* PWM 0 %: chave aberta    */
    }
    else if (partida < N_PARTIDA)
    {
      /* sem os 24 V (Vo medio < 1,2 V) a partida para em 20 %: quando a fonte
       * entrar, o degrau no LC e pequeno; dai sobe ate 100 % em 0,5 s.     */
      if (!(vo_medio < VO_ESPERA_ENTRADA && partida >= N_PARTIDA / 5u))
        partida++;
      malha_ativa = 0;                           /* so fecha apos a partida  */
      uPIDk = uPIDk * (float)partida / (float)N_PARTIDA;
    }
  }

  /* (v) tensao -> CCR, com a inversao do 6N137 */
  TIM3_CCR1 = tensao_para_ccr(uPIDk);

  n++;
  if (n >= N_AMOSTRAS) n = 0;

  if (falha)
    GPIOC_BSRR = (1u << (13 + 16));              /* falha: LED aceso fixo    */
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
