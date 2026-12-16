/* ==================================================================
   stm32.cpp - Bloco C do QSPICE que emula o firmware do STM32 (Black Pill)
   MALHA FECHADA - Sinal 6 (rampa 6 -> 18 V em 19 ms, 18 -> 6 V em 1 ms)

   Rotina de controle (equivale a HAL_TIM_PeriodElapsedCallback, 7,5 kHz):
   (i)   ADC 12 bits -> vo_medido = (V_adc - OFFSET_ADC)/K
   (ii)  referencia: rampa do Sinal 6 (150 amostras por periodo)
   (iii) PID paralelo: uPk + uIk + uDk
   (iv)  saturacao 0..E com anti-windup
   (v)   duty_normal = uPIDk*DUTY_CICLE_CONST ; pwm_buck = PWM_ARR - duty_normal

   Portas do bloco (o QSPICE poe entradas antes das saidas):
     data[0] = adc  (ENTRADA, double) -> OUT2 do X2
     data[1] = pwm  (SAIDA,   double) -> R1 (LED do 6N137)
     data[2] = erro (SAIDA,   double) -> rotulo "erro" (so para plotar: vref - vo_medido)
   ================================================================== */

#include <stdlib.h>
#include <string.h>

/* ---------- Constantes do projeto ---------- */
#define F_TIM            100.0e6f
#define PWM_ARR          6666                          /* 100 MHz/(2*6667) = 7,5 kHz */
#define FS               (F_TIM/(2.0f*(PWM_ARR+1)))
#define N_AMOSTRAS       150                           /* fs/f1 = 7500/50            */
#define N_SUBIDA         143                           /* 19 ms de subida            */
#define N_DESCIDA        7                             /*  1 ms de descida           */
#define VO_BASE          6.0f
#define VO_PICO          18.0f

#define EAD              3.3f                          /* fundo de escala do ADC     */
#define K                (1.0f/12.0f)                  /* ganho do condicionamento   */
#define OFFSET_ADC       0.5f

#define E                24.0f
#define DUTY_CICLE_CONST (PWM_ARR/E)
#define VO_MIN           0.0f                          /* saturacao 0..E             */
#define VO_MAX           E
#define VDD              3.3

/* ---------- Ganhos do PID ---------- */
#define Kp               0.10f
#define Ki               0.12f
#define Kd               0.15f

/* ---------- Tipo de dado da interface do QSPICE ---------- */
union uData
{
   bool b; char c; unsigned char uc; short s; unsigned short us;
   int i; unsigned int ui; float f; double d;
   long long int i64; unsigned long long int ui64;
   char *str; unsigned char *bytes;
};

int __stdcall DllMain(void *module, unsigned int reason, void *reserved) { return 1; }

/* ---------- Variaveis globais do firmware ---------- */
struct sSTM32
{
   long long      periodo_ant;
   unsigned short n;            /* posicao na rampa (0..149) */
   float          uIk1, ek1;
   float          erro;         /* ek da ultima amostra, para plotar */
   unsigned short pwm_buck;     /* registrador CCR1          */
};

extern "C" __declspec(dllexport) void stm32(struct sSTM32 **opaque, double t, union uData *data)
{
   double  adc_in = data[0].d;
   double &pwm    = data[1].d;
   double &erro   = data[2].d;

   struct sSTM32 *inst;
   double p, cnt;
   long long periodo;

   if (!*opaque)                                    /* main() antes do while(1) */
   {
      *opaque = (struct sSTM32 *) malloc(sizeof(struct sSTM32));
      memset(*opaque, 0, sizeof(struct sSTM32));
      (*opaque)->periodo_ant = -1;
      (*opaque)->uIk1        = VO_BASE;             /* integrador parte de 6 V  */
      (*opaque)->pwm_buck    = PWM_ARR - (unsigned short)(VO_BASE*DUTY_CICLE_CONST);
   }
   inst = *opaque;

   /* ===== Update do TIM3: HAL_TIM_PeriodElapsedCallback() ===== */
   periodo = (long long)(t*FS);
   if (periodo != inst->periodo_ant)
   {
      inst->periodo_ant = periodo;

      /* (i) ADC 12 bits */
      double v = adc_in;
      if (v < 0.0) v = 0.0;
      if (v > EAD) v = EAD;
      unsigned short adc_value = (unsigned short)(v/EAD*4095.0f);
      float V_adc     = ((float)adc_value/4095.0f)*EAD;
      float vo_medido = (V_adc - OFFSET_ADC)/K;

      /* (ii) referencia: rampa do Sinal 6 */
      unsigned short n = inst->n;
      float vref;
      if (n <= N_SUBIDA) vref = VO_BASE + (VO_PICO - VO_BASE)*n/N_SUBIDA;
      else               vref = VO_PICO - (VO_PICO - VO_BASE)*(n - N_SUBIDA)/N_DESCIDA;

      /* (iii) PID paralelo */
      float ek    = vref - vo_medido;
      float uPk   = Kp*ek;
      float uIk   = inst->uIk1 + Ki*ek;
      float uDk   = Kd*(ek - inst->ek1);
      float uPIDk = uPk + uIk + uDk;

      /* (iv) saturacao com anti-windup */
      if (uPIDk > VO_MAX)
      {
         uPIDk = VO_MAX;
         uIk   = inst->uIk1;
      }
      else if (uPIDk < VO_MIN)
      {
         uPIDk = VO_MIN;
         uIk   = inst->uIk1;
      }
      inst->uIk1 = uIk;
      inst->ek1  = ek;
      inst->erro = ek;

      /* (v) tensao -> contagens do CCR, com inversao do 6N137 */
      unsigned short duty_normal = (unsigned short)(uPIDk*DUTY_CICLE_CONST);
      if (duty_normal > PWM_ARR) duty_normal = PWM_ARR;
      inst->pwm_buck = PWM_ARR - duty_normal;

      inst->n++;
      if (inst->n >= N_AMOSTRAS) inst->n = 0;
   }

   /* ===== TIM3 center-aligned: contador 0 -> ARR -> 0 ===== */
   p = t*FS - (long long)(t*FS);
   if (p < 0.5) cnt = 2.0*p*PWM_ARR;
   else         cnt = 2.0*(1.0 - p)*PWM_ARR;

   /* PWM modo 1: pino em 1 enquanto contador < CCR */
   if (cnt < inst->pwm_buck) pwm = VDD;
   else                      pwm = 0.0;

   /* saida de diagnostico: erro em volts (vref - vo_medido) */
   erro = inst->erro;
}

extern "C" __declspec(dllexport) void Destroy(struct sSTM32 *inst)
{
   free(inst);
}
