/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Inversor Trifasico — Motor 220VAC
  *                   v6.0 — Controle V/f: frequência variável (10–60 Hz)
  *                         active_sine_points calculado pela frequência alvo
  *                         MI ajustado proporcionalmente (V/f linear)
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"

/* USER CODE BEGIN Includes */
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define PWM_PERIOD        5399U
#define PWM_HALF          2699U

/* Tabela senoidal — tamanho máximo para a menor frequência suportada.
 * SINE_POINTS_MAX = fchav / FREQ_MIN = 20000 / 10 = 2000 amostras. */
#define SINE_POINTS_MAX   2000U

#define LED_BLINK_MS      500U
#define TIM1_DEADTIME     0xDEU
#define UART_RX_BUF_SIZE  48U
#define MI_MIN            0.10f
#define MI_MAX            1.00f
#define MI_DEFAULT        0.85f

#define RAMP_MIN          1
#define RAMP_MAX          30
#define RAMP_UP_DEFAULT   5
#define RAMP_DOWN_DEFAULT 5

/* Corrente — shunt 0.2Ω, ganho MCP6002 = 5.6x */
#define SHUNT_OHM         0.2f
#define AMP_GAIN          5.6f
#define ADC_VREF          3.3f
#define ADC_RESOLUTION    4095.0f
#define ADC_DMA_CH        2U      /* U=PA0, V=PA1 */

#define CAL_SAMPLES       256U
#define CAL_BOOT_DELAY_MS 500U

/* Controle V/f — frequência de saída variável
 * fsaída = fchav / active_sine_points = 20000 / active_sine_points */
#define FREQ_MIN          10.0f   /* Hz — mínimo suportado pelo array */
#define FREQ_MAX          60.0f   /* Hz — frequência nominal da rede */
#define FREQ_NOMINAL      60.0f   /* Hz — referência para o cálculo V/f */
#define FREQ_DEFAULT      60.0f   /* Hz — valor de inicialização */

/* IIR sobre o RMS — suaviza display de IV e IW sem afetar proteção OC.
 * alpha=0.70: reduz desvio padrão para ~42% do original. */
#define RMS_DISP_ALPHA    0.70f

/* Proteção OC */
#define OC_LIMIT_MIN         0.10f
#define OC_LIMIT_MAX         3.00f
#define OC_LIMIT_DEFAULT     1.50f

/* Pico (falta instantânea / curto) — limiar ABSOLUTO, independente do oc_limit.
 * oc_limit é proteção térmica (RMS); o pico é proteção de curto. Ajustado logo
 * abaixo da saturação do sensor (~±1,4 A: shunt 0,2Ω × ganho 5,6 a partir de
 * Vref 1,52) e acima de qualquer sinal legítimo. Não escala com o setpoint. */
#define OC_PEAK_ABS          1.30f
#define OC_PEAK_DEBOUNCE     8U

/* OC RMS: debounce em janelas. 1 janela = active_sine_points amostras.
 * A 60 Hz: 1 janela ≈ 16,65 ms → 60 janelas ≈ 1 s.
 * A frequências menores a janela é maior, o debounce em tempo real cresce
 * proporcionalmente (comportamento mais conservador — aceitável). */
#define OC_RMS_DEBOUNCE      60U

/* Filtros IIR — coeficiente do estado anterior (maior = mais filtro) */
#define IIR_ALPHA_U          0.92f
#define IIR_ALPHA_V          0.96f
#define IIR_ALPHA_W          0.94f

/* Auto-zero contínuo (apenas com motor parado) */
#define AUTOZERO_ALPHA       0.0002f   /* tau ~250ms @ 20kHz */

/* Correção de ganho por fase — calibrado em bancada */
#define GAIN_U        1.81f   /* centrado entre sessoes: mult 244@s1 e 238@s2 (±2%) */
#define GAIN_V        2.432f  /* calibrado p/ multimetro 241 mA (media serial 231,9) */

/* IW — correção por subtração de potência de ruído (em vez de escalar fixo).
 * IW = -(IU+IV) por Kirchhoff acumula a variância de ruído das DUAS fases,
 * inflando o RMS. Subtrair P_RUIDO_W (em A²) é robusto ao ponto de operação,
 * ao contrário do antigo multiplicador empírico que só valia num ponto.
 * Caracterizado: IW_bruto≈254mA, IW_real≈240mA -> P≈0,254²−0,240²≈0,0070 A². */
#define P_RUIDO_W     0.0070f  /* A² — potencia de ruido estimada no IW */

/* Opção D — limite de partida em dois patamares.
 * Durante a partida (rampa de subida + janela de acomodação) o limite de OC é
 * elevado para tolerar a corrente de inrush do motor; após a acomodação cai
 * para o limite de regime. A proteção fica ARMADA o tempo todo: um curto real
 * na partida ultrapassa até o limite elevado e dispara mesmo assim. */
#define OC_START_MULTIPLIER  3.0f     /* limite de partida = limite de regime * este fator */
#define OC_START_SETTLE_MS   1500U    /* janela com limite elevado após atingir RAMP_STEADY */

typedef enum {
    RAMP_IDLE = 0,
    RAMP_UP,
    RAMP_STEADY,
    RAMP_DOWN
} ramp_state_t;
/* USER CODE END PD */

ADC_HandleTypeDef  hadc1;
DMA_HandleTypeDef  hdma_adc1;
TIM_HandleTypeDef  htim1;
TIM_HandleTypeDef  htim3;
TIM_HandleTypeDef  htim10;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
static uint32_t sine_table[SINE_POINTS_MAX];

/* V/f — parâmetros ativos de frequência (só alterados com motor parado) */
static uint32_t active_sine_points = 333U;   /* 20000 / 60 Hz ≈ 333 */
static uint32_t active_phase_shift = 111U;   /* active_sine_points / 3 */
static float    target_freq        = FREQ_DEFAULT;

static volatile uint32_t phase_u = 0U;
static volatile uint32_t phase_v = 0U;
static volatile uint32_t phase_w = 0U;

static volatile uint8_t pwm_running = 0U;
static volatile uint8_t ipm_fault   = 0U;
static volatile uint8_t btn_pressed = 0U;
static volatile uint8_t tim10_tick  = 0U;

static float    target_mod    = MI_DEFAULT;
static float    cur_mod       = MI_DEFAULT;
static float    ramp_step     = 0.0f;
static int      ramp_up_s     = RAMP_UP_DEFAULT;
static int      ramp_down_s   = RAMP_DOWN_DEFAULT;
static volatile ramp_state_t ramp_state = RAMP_IDLE;
static volatile uint32_t steady_entry_tick = 0U;   /* tick em que entrou em RAMP_STEADY (opção D) */
static uint32_t led_last_tick = 0U;

static uint8_t          uart_rx_byte   = 0U;
static uint8_t          uart_rx_buf[UART_RX_BUF_SIZE];
static uint8_t          uart_rx_idx    = 0U;
static volatile uint8_t uart_cmd_ready = 0U;

/* --- Corrente --- */
static volatile uint32_t adc_dma_buf[ADC_DMA_CH] __attribute__((aligned(32)));
static volatile uint32_t adc_callback_count = 0;
static volatile float vref_cal[2];

static volatile float corrente_u = 0.0f;
static volatile float corrente_v = 0.0f;
static volatile float corrente_w = 0.0f;

/* RMS bruto — usado pela proteção OC */
static volatile float corrente_u_rms = 0.0f;
static volatile float corrente_v_rms = 0.0f;
static volatile float corrente_w_rms = 0.0f;
static float    rms_acc_u = 0.0f;
static float    rms_acc_v = 0.0f;
static float    rms_acc_w = 0.0f;
static uint32_t rms_count = 0U;

/* RMS suavizado — apenas para exibição (CMD:CURRENT / web) */
static volatile float rms_u_disp = 0.0f;
static volatile float rms_v_disp = 0.0f;
static volatile float rms_w_disp = 0.0f;

/* Proteção OC */
static volatile float   oc_limit         = OC_LIMIT_DEFAULT;
static volatile float   oc_limit_peak    = OC_PEAK_ABS;
static volatile uint8_t oc_peak_cnt_u    = 0U;
static volatile uint8_t oc_peak_cnt_v    = 0U;
static volatile uint8_t oc_peak_cnt_w    = 0U;
static volatile uint8_t oc_rms_cnt       = 0U;
static volatile uint8_t fault_request    = 0U;
static volatile uint8_t fault_reason     = 0U;
/* USER CODE END PV */

void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM10_Init(void);
static void MX_USART3_UART_Init(void);

/* USER CODE BEGIN PFP */
static void SPWM_TableCalc(float mi);
static void SPWM_SetFrequency(float freq_hz);
static void SPWM_Start(void);
static void SPWM_StopImmediate(void);
static void SPWM_RequestStop(void);
static void SPWM_RampTick(void);
static void LED_Update(void);
static void UART_SendString(const char *str);
static void UART_ProcessCommand(void);
static void UART_SendStatus(void);
static void Current_Calibrate(void);
static void Fault_Trigger(uint8_t reason);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/**
 * @brief Recalcula a tabela senoidal com o MI informado.
 *        Usa active_sine_points como número de amostras por ciclo.
 */
static void SPWM_TableCalc(float mi)
{
    if (mi < MI_MIN) mi = MI_MIN;
    if (mi > MI_MAX) mi = MI_MAX;
    for (uint32_t i = 0U; i < active_sine_points; i++)
    {
        float angle = (2.0f * (float)M_PI * (float)i) / (float)active_sine_points;
        float duty  = (float)PWM_HALF + (mi * (float)PWM_HALF * sinf(angle));
        if (duty < 0.0f)              duty = 0.0f;
        if (duty > (float)PWM_PERIOD) duty = (float)PWM_PERIOD;
        sine_table[i] = (uint32_t)duty;
    }
}

/**
 * @brief Configura a frequência de saída e ajusta o MI pelo controle V/f linear.
 *        DEVE ser chamada somente com motor parado (pwm_running == 0).
 *
 * Relação V/f: MI = MI_DEFAULT * (freq_hz / FREQ_NOMINAL)
 * Exemplo: 30 Hz → MI = 0.85 * (30/60) = 0.425
 *
 * @param freq_hz  Frequência desejada em Hz (FREQ_MIN a FREQ_MAX).
 */
static void SPWM_SetFrequency(float freq_hz)
{
    if (freq_hz < FREQ_MIN) freq_hz = FREQ_MIN;
    if (freq_hz > FREQ_MAX) freq_hz = FREQ_MAX;

    target_freq = freq_hz;

    /* Número de amostras = fchav / fsaída (arredondado ao inteiro mais próximo) */
    active_sine_points = (uint32_t)(20000.0f / freq_hz + 0.5f);
    if (active_sine_points > SINE_POINTS_MAX) active_sine_points = SINE_POINTS_MAX;
    if (active_sine_points < 3U)              active_sine_points = 3U;

    /* Defasagem de 120° = 1/3 do ciclo */
    active_phase_shift = active_sine_points / 3U;

    /* V/f linear: MI proporcional à frequência relativa à nominal */
    target_mod = MI_DEFAULT * (freq_hz / FREQ_NOMINAL);
    if (target_mod < MI_MIN) target_mod = MI_MIN;
    if (target_mod > MI_MAX) target_mod = MI_MAX;

    /* Pré-calcula a tabela com o novo MI para uso no próximo start */
    SPWM_TableCalc(target_mod);
}

static void SPWM_Start(void)
{
    phase_u = 0U;
    phase_v = active_phase_shift;          /* defasagem 120° = N/3 amostras */
    phase_w = 2U * active_phase_shift;     /* defasagem 240° = 2N/3 amostras */

    cur_mod   = MI_MIN;
    ramp_step = (target_mod - MI_MIN) / ((float)ramp_up_s * 100.0f);
    ramp_state = RAMP_UP;

    oc_peak_cnt_u = 0U;
    oc_peak_cnt_v = 0U;
    oc_peak_cnt_w = 0U;
    oc_rms_cnt    = 0U;
    rms_acc_u = 0.0f; rms_acc_v = 0.0f; rms_acc_w = 0.0f;
    rms_count = 0U;

    rms_u_disp = 0.0f;
    rms_v_disp = 0.0f;
    rms_w_disp = 0.0f;

    SPWM_TableCalc(cur_mod);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, sine_table[phase_u]);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, sine_table[phase_v]);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, sine_table[phase_w]);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
    __HAL_TIM_MOE_ENABLE(&htim1);
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);
    pwm_running   = 1U;
    led_last_tick = HAL_GetTick();
}

static void SPWM_StopImmediate(void)
{
    pwm_running = 0U;
    ramp_step   = 0.0f;
    ramp_state  = RAMP_IDLE;

    __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_UPDATE);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3);
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
    HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_RESET);
}

static void SPWM_RequestStop(void)
{
    if (!pwm_running) return;
    ramp_step  = (cur_mod - MI_MIN) / ((float)ramp_down_s * 100.0f);
    if (ramp_step <= 0.0f) ramp_step = 0.001f;
    ramp_state = RAMP_DOWN;
}

static void SPWM_RampTick(void)
{
    if (ramp_state == RAMP_UP)
    {
        cur_mod += ramp_step;
        if (cur_mod >= target_mod) {
            cur_mod = target_mod;
            ramp_state = RAMP_STEADY;
            steady_entry_tick = HAL_GetTick();   /* opção D: inicia janela de acomodação */
            ramp_step = 0.0f;
        }
        SPWM_TableCalc(cur_mod);
    }
    else if (ramp_state == RAMP_DOWN)
    {
        cur_mod -= ramp_step;
        if (cur_mod <= MI_MIN) {
            cur_mod = MI_MIN;
            ramp_state = RAMP_IDLE;
            ramp_step = 0.0f;
            SPWM_StopImmediate();
            UART_SendString("STATUS:0\n");
            return;
        }
        SPWM_TableCalc(cur_mod);
    }
}

static void Fault_Trigger(uint8_t reason)
{
    if (ipm_fault) return;
    ipm_fault     = 1U;
    fault_request = 1U;
    fault_reason  = reason;
}

static void LED_Update(void)
{
    if (!pwm_running) return;
    uint32_t now = HAL_GetTick();
    if ((now - led_last_tick) >= LED_BLINK_MS)
    {
        led_last_tick = now;
        HAL_GPIO_TogglePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
    }
}

static void UART_SendString(const char *str)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)str, strlen(str), 100U);
}

static void UART_SendStatus(void)
{
    if      (ipm_fault)   UART_SendString("FAULT:1\n");
    else if (pwm_running) UART_SendString("STATUS:1\n");
    else                  UART_SendString("STATUS:0\n");
}

static void UART_ProcessCommand(void)
{
    char cmd[UART_RX_BUF_SIZE];
    memcpy(cmd, (char *)uart_rx_buf, UART_RX_BUF_SIZE);
    memset(uart_rx_buf, 0, UART_RX_BUF_SIZE);
    uart_rx_idx    = 0U;
    uart_cmd_ready = 0U;

    char *buf = cmd;

    if (strncmp(buf, "CMD:START", 9) == 0)
    {
        if (!ipm_fault && !pwm_running) { SPWM_Start(); UART_SendString("STATUS:1\n"); }
        else if (ipm_fault)               UART_SendString("FAULT:1\n");
        else                              UART_SendString("STATUS:1\n");
    }
    else if (strncmp(buf, "CMD:STOP", 8) == 0)
    {
        if (pwm_running) {
            SPWM_RequestStop();
            UART_SendString("STATUS:STOPPING\n");
        } else {
            UART_SendString("STATUS:0\n");
        }
    }
    else if (strncmp(buf, "CMD:STATUS", 10) == 0)
    {
        UART_SendStatus();
    }
    else if (strncmp(buf, "CMD:RESETFAULT", 14) == 0)
    {
        ipm_fault     = 0U;
        fault_request = 0U;
        fault_reason  = 0U;
        oc_rms_cnt    = 0U;
        UART_SendString("FAULT:0\n");
    }
    else if (strncmp(buf, "CMD:SET:MOD:", 12) == 0)
    {
        float new_mi = atof(buf + 12);
        if (new_mi < MI_MIN) new_mi = MI_MIN;
        if (new_mi > MI_MAX) new_mi = MI_MAX;
        target_mod = new_mi;
        if (pwm_running && ramp_state == RAMP_STEADY) {
            cur_mod = new_mi;
            SPWM_TableCalc(cur_mod);
        }
        char resp[24];
        snprintf(resp, sizeof(resp), "MOD:%.2f\n", target_mod);
        UART_SendString(resp);
    }
    else if (strncmp(buf, "CMD:SET:FREQ:", 13) == 0)
    {
        /* Frequência só pode ser alterada com motor parado — evita índice
         * de fase fora dos limites do novo active_sine_points. */
        if (!pwm_running)
        {
            float freq = atof(buf + 13);
            SPWM_SetFrequency(freq);
            /* Frequência real = fchav / active_sine_points (pode diferir levemente) */
            float actual_freq = 20000.0f / (float)active_sine_points;
            char resp[48];
            snprintf(resp, sizeof(resp), "FREQ:%.1f MI:%.2f\n", actual_freq, target_mod);
            UART_SendString(resp);
        }
        else
        {
            UART_SendString("ERR:MOTOR_ON\n");
        }
    }
    else if (strncmp(buf, "CMD:SET:RAMPUP:", 15) == 0)
    {
        int v = atoi(buf + 15);
        if (v < RAMP_MIN) v = RAMP_MIN;
        if (v > RAMP_MAX) v = RAMP_MAX;
        ramp_up_s = v;
        char resp[24];
        snprintf(resp, sizeof(resp), "RAMPUP:%d\n", ramp_up_s);
        UART_SendString(resp);
    }
    else if (strncmp(buf, "CMD:SET:RAMPDOWN:", 17) == 0)
    {
        int v = atoi(buf + 17);
        if (v < RAMP_MIN) v = RAMP_MIN;
        if (v > RAMP_MAX) v = RAMP_MAX;
        ramp_down_s = v;
        char resp[24];
        snprintf(resp, sizeof(resp), "RAMPDOWN:%d\n", ramp_down_s);
        UART_SendString(resp);
    }
    else if (strncmp(buf, "CMD:SET:OCLIM:", 14) == 0)
    {
        float v = atof(buf + 14);
        if (v < OC_LIMIT_MIN) v = OC_LIMIT_MIN;
        if (v > OC_LIMIT_MAX) v = OC_LIMIT_MAX;
        oc_limit      = v;
        /* pico é absoluto (OC_PEAK_ABS) e não escala com o setpoint térmico */
        oc_rms_cnt    = 0U;
        char resp[40];
        snprintf(resp, sizeof(resp), "OCLIM:%.2f PEAK:%.2f\n", oc_limit, oc_limit_peak);
        UART_SendString(resp);
    }
    else if (strncmp(buf, "CMD:CURRENT", 11) == 0)
    {
        int iu_ma = (int)(rms_u_disp * 1000.0f);
        int iv_ma = (int)(rms_v_disp * 1000.0f);
        int iw_ma = (int)(rms_w_disp * 1000.0f);
        char resp[64];
        snprintf(resp, sizeof(resp), "IU:%d IV:%d IW:%d\n", iu_ma, iv_ma, iw_ma);
        UART_SendString(resp);
    }
    else if (strncmp(buf, "CMD:DBG", 7) == 0)
    {
        float actual_freq = 20000.0f / (float)active_sine_points;
        char resp[160];
        snprintf(resp, sizeof(resp),
                 "VREF_U:%.3f VREF_V:%.3f OCLIM:%.2f PEAK:%.2f STATE:%d OC_CNT:%d "
                 "RMS_U:%.0f RMS_V:%.0f RMS_W:%.0f FREQ:%.1f PTS:%u\n",
                 vref_cal[0], vref_cal[1], oc_limit, oc_limit_peak,
                 (int)ramp_state, (int)oc_rms_cnt,
                 rms_u_disp * 1000.0f, rms_v_disp * 1000.0f, rms_w_disp * 1000.0f,
                 actual_freq, (unsigned)active_sine_points);
        UART_SendString(resp);
    }
    else if (strncmp(buf, "CMD:CALOFFSET", 13) == 0)
    {
        if (!pwm_running)
        {
            HAL_ADC_Stop_DMA(&hadc1);
            HAL_Delay(CAL_BOOT_DELAY_MS);
            Current_Calibrate();
            HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buf, ADC_DMA_CH);
            UART_SendString("CAL:OK\n");
        }
        else
        {
            UART_SendString("CAL:ERR:MOTOR_ON\n");
        }
    }
}

static void Current_Calibrate(void)
{
    float acc[2] = {0.0f, 0.0f};
    ADC_ChannelConfTypeDef sConfig = {0};
    uint32_t channels[2] = {ADC_CHANNEL_0, ADC_CHANNEL_1};

    HAL_ADC_Stop_DMA(&hadc1);
    HAL_ADC_Stop(&hadc1);

    hadc1.Init.ScanConvMode         = DISABLE;
    hadc1.Init.ContinuousConvMode   = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv     = ADC_SOFTWARE_START;
    hadc1.Init.NbrOfConversion      = 1;
    hadc1.Init.EOCSelection         = ADC_EOC_SINGLE_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

    for (uint32_t s = 0U; s < CAL_SAMPLES; s++)
    {
        for (uint32_t ch = 0U; ch < 2U; ch++)
        {
            sConfig.Channel      = channels[ch];
            sConfig.Rank         = ADC_REGULAR_RANK_1;
            sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
            HAL_ADC_ConfigChannel(&hadc1, &sConfig);
            HAL_ADC_Start(&hadc1);
            if (HAL_ADC_PollForConversion(&hadc1, 10U) == HAL_OK)
                acc[ch] += (float)HAL_ADC_GetValue(&hadc1);
            HAL_ADC_Stop(&hadc1);
        }
    }

    for (uint32_t ch = 0U; ch < 2U; ch++)
        vref_cal[ch] = (acc[ch] / (float)CAL_SAMPLES) * ADC_VREF / ADC_RESOLUTION;

    MX_ADC1_Init();
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) return;

    SCB_InvalidateDCache_by_Addr((uint32_t *)adc_dma_buf, sizeof(adc_dma_buf));
    adc_callback_count++;

    float v_u_raw = (float)adc_dma_buf[0] * ADC_VREF / ADC_RESOLUTION;
    float v_v_raw = (float)adc_dma_buf[1] * ADC_VREF / ADC_RESOLUTION;

    if (!pwm_running)
    {
        vref_cal[0] = vref_cal[0] * (1.0f - AUTOZERO_ALPHA) + v_u_raw * AUTOZERO_ALPHA;
        vref_cal[1] = vref_cal[1] * (1.0f - AUTOZERO_ALPHA) + v_v_raw * AUTOZERO_ALPHA;
    }

    float i_u_raw = (v_u_raw - vref_cal[0]) / (AMP_GAIN * SHUNT_OHM);
    float i_v_raw = (v_v_raw - vref_cal[1]) / (AMP_GAIN * SHUNT_OHM);

    static float iu_filt = 0.0f, iv_filt = 0.0f;
    iu_filt = iu_filt * IIR_ALPHA_U + i_u_raw * (1.0f - IIR_ALPHA_U);
    iv_filt = iv_filt * IIR_ALPHA_V + i_v_raw * (1.0f - IIR_ALPHA_V);

    float i_u = iu_filt * GAIN_U;
    float i_v = iv_filt * GAIN_V;

    if (fabsf(i_u) < 0.03f) i_u = 0.0f;
    if (fabsf(i_v) < 0.03f) i_v = 0.0f;

    static float iw_filt = 0.0f;
    float i_w_raw = -(i_u + i_v);
    iw_filt = iw_filt * IIR_ALPHA_W + i_w_raw * (1.0f - IIR_ALPHA_W);
    float i_w = iw_filt;

    corrente_u = i_u;
    corrente_v = i_v;
    corrente_w = i_w;

    rms_acc_u += i_u * i_u;
    rms_acc_v += i_v * i_v;
    rms_acc_w += i_w * i_w;
    rms_count++;

    /* Janela RMS = 1 ciclo completo da frequência de saída atual.
     * active_sine_points amostras @ 20 kHz = 1 período da fsaída. */
    if (rms_count >= active_sine_points)
    {
        corrente_u_rms = sqrtf(rms_acc_u / (float)rms_count);
        corrente_v_rms = sqrtf(rms_acc_v / (float)rms_count);
        corrente_w_rms = sqrtf(rms_acc_w / (float)rms_count);
        rms_acc_u = 0.0f;
        rms_acc_v = 0.0f;
        rms_acc_w = 0.0f;
        rms_count = 0U;

        rms_u_disp = rms_u_disp * RMS_DISP_ALPHA + corrente_u_rms * (1.0f - RMS_DISP_ALPHA);
        rms_v_disp = rms_v_disp * RMS_DISP_ALPHA + corrente_v_rms * (1.0f - RMS_DISP_ALPHA);
        /* IW: subtração de potência de ruído (robusta ao ponto de operação).
         * IW_corr = sqrt(max(0, IW_rms² − P_RUIDO_W)). */
        float iw_corr_sq = corrente_w_rms * corrente_w_rms - P_RUIDO_W;
        float iw_corr    = (iw_corr_sq > 0.0f) ? sqrtf(iw_corr_sq) : 0.0f;
        rms_w_disp = rms_w_disp * RMS_DISP_ALPHA + iw_corr * (1.0f - RMS_DISP_ALPHA);

        /* OC RMS — opção D: armada durante toda a operação. Limite elevado na
         * janela de partida (rampa de subida + acomodação após STEADY).
         * IW excluído: calculado por Kirchhoff, herda ruído de IV. */
        if (pwm_running && !ipm_fault)
        {
            uint8_t in_start = (ramp_state == RAMP_UP) ||
                               ((HAL_GetTick() - steady_entry_tick) < OC_START_SETTLE_MS);
            float lim_rms = in_start ? (oc_limit * OC_START_MULTIPLIER) : oc_limit;

            if (corrente_u_rms > lim_rms || corrente_v_rms > lim_rms)
            {
                if (++oc_rms_cnt >= OC_RMS_DEBOUNCE) Fault_Trigger(2U);
            }
            else
            {
                oc_rms_cnt = 0U;
            }
        }
        else
        {
            oc_rms_cnt = 0U;
        }
    }

    /* OC PEAK — opção D: armada durante toda a operação, limite elevado na
     * janela de partida. Um curto franco ultrapassa até o limite elevado. */
    if (pwm_running && !ipm_fault)
    {
        uint8_t in_start = (ramp_state == RAMP_UP) ||
                           ((HAL_GetTick() - steady_entry_tick) < OC_START_SETTLE_MS);
        float lim_peak = in_start ? (oc_limit_peak * OC_START_MULTIPLIER) : oc_limit_peak;

        float au = fabsf(i_u);
        float av = fabsf(i_v);

        /* IW excluído do pico: é calculado por Kirchhoff e herda o ruído somado
         * de U e V — fonte de disparos falsos. Falta real em W aparece em U/V. */
        if (au > lim_peak) { if (++oc_peak_cnt_u >= OC_PEAK_DEBOUNCE) Fault_Trigger(1U); }
        else               { oc_peak_cnt_u = 0U; }
        if (av > lim_peak) { if (++oc_peak_cnt_v >= OC_PEAK_DEBOUNCE) Fault_Trigger(1U); }
        else               { oc_peak_cnt_v = 0U; }
    }
    else
    {
        oc_peak_cnt_u = 0U;
        oc_peak_cnt_v = 0U;
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1 && pwm_running)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, sine_table[phase_u]);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, sine_table[phase_v]);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, sine_table[phase_w]);
        /* Avança os índices usando active_sine_points — garante wraparound
         * correto independente da frequência configurada. */
        if (++phase_u >= active_sine_points) phase_u = 0U;
        if (++phase_v >= active_sine_points) phase_v = 0U;
        if (++phase_w >= active_sine_points) phase_w = 0U;
    }
    else if (htim->Instance == TIM10)
    {
        tim10_tick = 1U;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        if (uart_rx_byte == '\n' || uart_rx_byte == '\r')
        {
            if (uart_rx_idx > 0U) { uart_rx_buf[uart_rx_idx] = '\0'; uart_cmd_ready = 1U; }
        }
        else if (uart_rx_idx < (UART_RX_BUF_SIZE - 1U))
            uart_rx_buf[uart_rx_idx++] = uart_rx_byte;
        else { memset(uart_rx_buf, 0, UART_RX_BUF_SIZE); uart_rx_idx = 0U; }
        HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == USER_BUTTON_Pin) btn_pressed = 1U;
}
/* USER CODE END 0 */

int main(void)
{
  MPU_Config();
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM10_Init();
  MX_USART3_UART_Init();

  /* USER CODE BEGIN 2 */
  /* Inicializa com frequência padrão (60 Hz) — define active_sine_points e MI */
  SPWM_SetFrequency(FREQ_DEFAULT);
  HAL_UART_Receive_IT(&huart3, &uart_rx_byte, 1U);

  HAL_Delay(CAL_BOOT_DELAY_MS);
  Current_Calibrate();

  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buf, ADC_DMA_CH);

  UART_SendString("STATUS:0\n");
  UART_SendString("CAL:OK\n");
  /* USER CODE END 2 */

  while (1)
  {
    if (uart_cmd_ready)
        UART_ProcessCommand();

    if (fault_request)
    {
        fault_request = 0U;
        SPWM_StopImmediate();
        if (fault_reason == 1U)      UART_SendString("FAULT:OC_PEAK\n");
        else if (fault_reason == 2U) UART_SendString("FAULT:OC_RMS\n");
        else                         UART_SendString("FAULT:1\n");
    }

    if (btn_pressed)
    {
        btn_pressed = 0U;
        HAL_Delay(50U);
        if (HAL_GPIO_ReadPin(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin) == GPIO_PIN_SET)
        {
            if (pwm_running)     { SPWM_RequestStop(); UART_SendString("STATUS:STOPPING\n"); }
            else if (!ipm_fault) { SPWM_Start();      UART_SendString("STATUS:1\n"); }
        }
    }

    if (tim10_tick)
    {
        tim10_tick = 0U;
        if (ipm_fault)
            HAL_GPIO_TogglePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
        else
        {
            SPWM_RampTick();
            LED_Update();
        }
    }
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM            = 8;
  RCC_OscInitStruct.PLL.PLLN            = 216;
  RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ            = 2;
  RCC_OscInitStruct.PLL.PLLR            = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();
  if (HAL_PWREx_EnableOverDrive() != HAL_OK) Error_Handler();
  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                    |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK) Error_Handler();
}

static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  hadc1.Instance                   = ADC1;
  hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode          = ENABLE;
  hadc1.Init.ContinuousConvMode    = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T1_TRGO;
  hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion       = 2;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection          = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  sConfig.Channel = ADC_CHANNEL_0; sConfig.Rank = ADC_REGULAR_RANK_1;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
  sConfig.Channel = ADC_CHANNEL_1; sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
}

static void MX_TIM1_Init(void)
{
  TIM_ClockConfigTypeDef         sClockSourceConfig   = {0};
  TIM_MasterConfigTypeDef        sMasterConfig        = {0};
  TIM_OC_InitTypeDef             sConfigOC            = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};
  htim1.Instance               = TIM1;
  htim1.Init.Prescaler         = 0;
  htim1.Init.CounterMode       = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period            = PWM_PERIOD;
  htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK) Error_Handler();
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger  = TIM_TRGO_UPDATE;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode      = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) Error_Handler();
  sConfigOC.OCMode       = TIM_OCMODE_PWM1;
  sConfigOC.Pulse        = PWM_HALF;
  sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
  sBreakDeadTimeConfig.OffStateRunMode  = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel        = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime         = TIM1_DEADTIME;
  sBreakDeadTimeConfig.BreakState       = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter      = 0;
  sBreakDeadTimeConfig.Break2State      = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity   = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter     = 0;
  sBreakDeadTimeConfig.AutomaticOutput  = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) Error_Handler();
  HAL_TIM_MspPostInit(&htim1);
}

static void MX_TIM3_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig       = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  htim3.Instance               = TIM3;
  htim3.Init.Prescaler         = 0;
  htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim3.Init.Period            = 65535;
  htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity  = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1; sConfig.IC1Filter = 4;
  sConfig.IC2Polarity  = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1; sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();
}

static void MX_TIM10_Init(void)
{
  htim10.Instance               = TIM10;
  htim10.Init.Prescaler         = 10799U;
  htim10.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim10.Init.Period            = 99U;
  htim10.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK) Error_Handler();
  HAL_TIM_Base_Start_IT(&htim10);
}

static void MX_USART3_UART_Init(void)
{
  huart3.Instance                    = USART3;
  huart3.Init.BaudRate               = 115200;
  huart3.Init.WordLength             = UART_WORDLENGTH_8B;
  huart3.Init.StopBits               = UART_STOPBITS_1;
  huart3.Init.Parity                 = UART_PARITY_NONE;
  huart3.Init.Mode                   = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling           = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK) Error_Handler();
}

static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA2_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOE_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin  = IPM_FAULT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(IPM_FAULT_GPIO_Port, &GPIO_InitStruct);
  GPIO_InitStruct.Pin  = USER_BUTTON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_BUTTON_GPIO_Port, &GPIO_InitStruct);
  GPIO_InitStruct.Pin   = LED_BLUE_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_BLUE_GPIO_Port, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  HAL_MPU_Disable();
  MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
  MPU_InitStruct.Number           = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress      = 0x0;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

void Error_Handler(void) { __disable_irq(); while (1) {} }

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif
