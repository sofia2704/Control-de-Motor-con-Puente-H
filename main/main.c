/* LIBRERIAS */
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"  
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"

/* DEFINES */
static const char *TAG = "RETO_UI";

/* --- Botones + LEDs --- */
#define BTN_DER            GPIO_NUM_18
#define BTN_IZQ            GPIO_NUM_19
#define LED_VERDE          GPIO_NUM_4
#define LED_ROJO           GPIO_NUM_5
#define BTN_DEBOUNCE_US    50000

typedef enum { DERECHA = 0, IZQUIERDA } dir_t;

/* --- ADC Potenciómetro --- */
#define POT_ADC_UNIT       ADC_UNIT_1
#define POT_ADC_CHANNEL    ADC_CHANNEL_6   // GPIO34 típico
#define POT_ADC_ATTEN      ADC_ATTEN_DB_12
#define POT_ADC_BITWIDTH   ADC_BITWIDTH_DEFAULT
#define POT_RAW_MIN        200
#define POT_RAW_MAX        3900
#define ADC_TASK_MS        20
#define ADC_IIR_SHIFT      3

/* --- Displays 7seg --- */
static const gpio_num_t SEG_PINS[7] = {13, 12, 14, 27, 26, 25, 33};

static const int DIGITS[11][7] = {
    {0, 0, 0, 0, 0, 0, 1}, // 0 - dash
    {0, 1, 1, 0, 0, 0, 0}, // 1
    {1, 1, 0, 1, 1, 0, 1}, // 2
    {1, 1, 1, 1, 0, 0, 1}, // 3
    {0, 1, 1, 0, 0, 1, 1}, // 4
    {1, 0, 1, 1, 0, 1, 1}, // 5
    {1, 0, 1, 1, 1, 1, 1}, // 6
    {1, 1, 1, 0, 0, 0, 0}, // 7
    {1, 1, 1, 1, 1, 1, 1}, // 8
    {1, 1, 1, 1, 0, 1, 1}, // 9
    {1, 1, 1, 1, 1, 1, 0}  // 10 - 0
};

#define DIG0               GPIO_NUM_22
#define DIG1               GPIO_NUM_23
#define DIG2               GPIO_NUM_32
static const gpio_num_t DIG_PINS[3] = { DIG0, DIG1, DIG2 };

#define DIG_ON             1
#define DIG_OFF            0
#define MUX_PERIOD_US      500

/* --- PINS PUENTE --- */
#define PIN_HS_L_PWM       GPIO_NUM_21
#define PIN_HS_R_PWM       GPIO_NUM_17
#define PIN_LS_L           GPIO_NUM_16
#define PIN_LS_R           GPIO_NUM_15

/* --- LÓGICAS --- */
#define HS_PWM_ACTIVE_HIGH   1
#define LS_ACTIVE_HIGH       1

#define HS_LS_DEADTIME_US    2

/* --- LEDC PWM --- */
#define PWM_FREQ_HZ        1000
#define PWM_RES            LEDC_TIMER_10_BIT
#define PWM_TIMER          LEDC_TIMER_0
#define PWM_MODE           LEDC_LOW_SPEED_MODE
#define PWM_CH_HS_L        LEDC_CHANNEL_0
#define PWM_CH_HS_R        LEDC_CHANNEL_1

/* --- Rampas / deadtime de dirección --- */
#define RAMP_STEP_PCT      1
#define RAMP_PERIOD_MS     10
#define DEADTIME_MS        80   /* deadtime al cambiar de dirección */

/*  dead time */
static volatile dir_t dir_actual = DERECHA;
static volatile int64_t last_btn_der_us = 0;
static volatile int64_t last_btn_izq_us = 0;
static adc_oneshot_unit_handle_t adc_handle;
static volatile uint8_t display_value = 0;
static volatile uint8_t disp_idx[3] = {10, 10, 10};
static volatile uint8_t current_digit = 0;
static gptimer_handle_t mux_timer = NULL;
static uint8_t pwm_current_pct = 0;

static inline int ls_on_level(void)  { 
    return LS_ACTIVE_HIGH ? 1 : 0; 
}
static inline int ls_off_level(void) { 
    return LS_ACTIVE_HIGH ? 0 : 1; 
}
static inline uint32_t pwm_max_duty(void) { 
    return (1U << PWM_RES) - 1; 
}

static inline uint32_t pct_to_duty_hs(uint8_t pct) {
    if (pct > 100) pct = 100;
    uint32_t duty = (pct * pwm_max_duty()) / 100;
    if (!HS_PWM_ACTIVE_HIGH) duty = pwm_max_duty() - duty;
    return duty;
}

static inline void set_dir_leds(dir_t d) {
    dir_actual = d;
    if (d == DERECHA) {
        gpio_set_level(LED_VERDE, 1);
        gpio_set_level(LED_ROJO,  0);
    } else {
        gpio_set_level(LED_VERDE, 0);
        gpio_set_level(LED_ROJO,  1);
    }
}

/* ISR - BOTONES */
void IRAM_ATTR isr_btn_der(void *arg) {
    (void)arg;
    int64_t now = esp_timer_get_time();
    if (now - last_btn_der_us < BTN_DEBOUNCE_US) return;
    last_btn_der_us = now;
    set_dir_leds(DERECHA);
}

void IRAM_ATTR isr_btn_izq(void *arg {
    (void)arg;
    int64_t now = esp_timer_get_time();
    if (now - last_btn_izq_us < BTN_DEBOUNCE_US) return;
    last_btn_izq_us = now;
    set_dir_leds(IZQUIERDA);
}

/* DISPLAY */
static inline void escribir_segmentos(int digito_idx) {
    for (int i = 0; i < 7; i++) {
        gpio_set_level(SEG_PINS[i], DIGITS[digito_idx][i]);
    }
}

static inline void apagar_digitos(void) {
    gpio_set_level(DIG0, DIG_OFF);
    gpio_set_level(DIG1, DIG_OFF);
    gpio_set_level(DIG2, DIG_OFF);
}

static inline uint8_t num_to_table_index(uint8_t n) {
    static const uint8_t map[10] = {10,1,2,3,4,5,6,7,8,9};
    return (n < 10) ? map[n] : 0;
}

static inline void actualizar_indices_display(uint8_t v) {
    if (v > 100) v = 100;
    uint8_t c = v / 100;
    uint8_t d = (v / 10) % 10;
    uint8_t u = v % 10;

    disp_idx[0] = num_to_table_index(c);
    disp_idx[1] = num_to_table_index(d);
    disp_idx[2] = num_to_table_index(u);
}

/* GPTimer ISR multiplex */
static bool IRAM_ATTR mux_callback(gptimer_handle_t timer,
                                   const gptimer_alarm_event_data_t *edata,
                                   void *user_data) {
    (void)timer; (void)edata; (void)user_data;

    apagar_digitos();
    escribir_segmentos(disp_idx[current_digit]);
    gpio_set_level(DIG_PINS[current_digit], DIG_ON);

    current_digit = (current_digit + 1) % 3;
    return true;
}

static void setup_mux_timer(void) {
    gptimer_config_t tconf = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
        .intr_priority = 1
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tconf, &mux_timer));

    gptimer_event_callbacks_t cbs = { .on_alarm = mux_callback };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(mux_timer, &cbs, NULL));

    gptimer_alarm_config_t alarm_conf = {
        .reload_count = 0,
        .alarm_count = MUX_PERIOD_US,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(mux_timer, &alarm_conf));

    ESP_ERROR_CHECK(gptimer_enable(mux_timer));
    ESP_ERROR_CHECK(gptimer_start(mux_timer));
}

/* ADC */
static inline uint8_t map_raw_to_percent(int raw)
{
    if (raw < POT_RAW_MIN) raw = POT_RAW_MIN;
    if (raw > POT_RAW_MAX) raw = POT_RAW_MAX;

    int span = POT_RAW_MAX - POT_RAW_MIN;
    if (span <= 0) return 0;

    int pct = ((raw - POT_RAW_MIN) * 100 + span/2) / span;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    return (uint8_t)pct;
}

static void setup_adc(void) {
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = POT_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_cfg, &adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = POT_ADC_ATTEN,
        .bitwidth = POT_ADC_BITWIDTH
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, POT_ADC_CHANNEL, &chan_cfg));
}

static void adc_task(void *arg) {
    (void)arg;
    bool first = true;
    int filt = 0;

    while (1) {
        int raw = 0;
        ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, POT_ADC_CHANNEL, &raw));

        if (first) { filt = raw; first = false; }
        else { filt += (raw - filt) >> ADC_IIR_SHIFT; }

        uint8_t pct = map_raw_to_percent(filt);
        display_value = pct;
        actualizar_indices_display(pct);

        vTaskDelay(pdMS_TO_TICKS(ADC_TASK_MS));
    }
}

/* PWM */
static void pwm_init_hs(void) {
    ledc_timer_config_t tcfg = {
        .speed_mode       = PWM_MODE,
        .duty_resolution  = PWM_RES,
        .timer_num        = PWM_TIMER,
        .freq_hz          = PWM_FREQ_HZ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tcfg));

    ledc_channel_config_t chL = {
        .gpio_num   = PIN_HS_L_PWM,
        .speed_mode = PWM_MODE,
        .channel    = PWM_CH_HS_L,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = PWM_TIMER,
        .duty       = pct_to_duty_hs(0),
        .hpoint     = 0
    };

    ledc_channel_config_t chR = {
        .gpio_num   = PIN_HS_R_PWM,
        .speed_mode = PWM_MODE,
        .channel    = PWM_CH_HS_R,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = PWM_TIMER,
        .duty       = pct_to_duty_hs(0),
        .hpoint     = 0
    };

    ESP_ERROR_CHECK(ledc_channel_config(&chL));
    ESP_ERROR_CHECK(ledc_channel_config(&chR));
}

static inline void pwm_set_hs(ledc_channel_t ch, uint32_t duty) {
    ESP_ERROR_CHECK(ledc_set_duty(PWM_MODE, ch, duty));
    ESP_ERROR_CHECK(ledc_update_duty(PWM_MODE, ch));
}

/* LOGICA DE PUENTE H */
static void bridge_all_off(void) {
    gpio_set_level(PIN_LS_L, ls_off_level());
    gpio_set_level(PIN_LS_R, ls_off_level());

    esp_rom_delay_us(HS_LS_DEADTIME_US);

    pwm_set_hs(PWM_CH_HS_L, pct_to_duty_hs(0));
    pwm_set_hs(PWM_CH_HS_R, pct_to_duty_hs(0));
}

static void bridge_apply(dir_t dir, uint8_t pct) {
    uint32_t duty = pct_to_duty_hs(pct);

    if (dir == IZQUIERDA) {
       
        gpio_set_level(PIN_LS_L, ls_off_level());
        pwm_set_hs(PWM_CH_HS_R, pct_to_duty_hs(0));

        esp_rom_delay_us(HS_LS_DEADTIME_US);

        pwm_set_hs(PWM_CH_HS_L, duty);

        gpio_set_level(PIN_LS_R, ls_on_level());

    } else { 

        gpio_set_level(PIN_LS_R, ls_off_level());
        pwm_set_hs(PWM_CH_HS_L, pct_to_duty_hs(0));

        esp_rom_delay_us(HS_LS_DEADTIME_US);

        pwm_set_hs(PWM_CH_HS_R, duty);

        gpio_set_level(PIN_LS_L, ls_on_level());
    }
}

/* TAREA MOTOR (rampa + deadtime de direccion) */
static void motor_task(void *arg)
{
    (void)arg;

    dir_t last_dir = dir_actual;
    pwm_current_pct = 0;

    bridge_all_off();
    vTaskDelay(pdMS_TO_TICKS(50));

    while (1) {
        uint8_t target = display_value;
        dir_t d = dir_actual;

        if (d != last_dir) {
            /* Rampa de bajada con la dirección anterior */
            while (pwm_current_pct > 0) {
                pwm_current_pct = (pwm_current_pct > RAMP_STEP_PCT) ?
                                  (pwm_current_pct - RAMP_STEP_PCT) : 0;
                bridge_apply(last_dir, pwm_current_pct);
                vTaskDelay(pdMS_TO_TICKS(RAMP_PERIOD_MS));
            }

            bridge_all_off();
            vTaskDelay(pdMS_TO_TICKS(DEADTIME_MS));
            last_dir = d;
        }

        if (pwm_current_pct < target) pwm_current_pct++;
        else if (pwm_current_pct > target) pwm_current_pct--;

        if (pwm_current_pct == 0) bridge_all_off();
        else bridge_apply(last_dir, pwm_current_pct);

        vTaskDelay(pdMS_TO_TICKS(RAMP_PERIOD_MS));
    }
}

/* SETUP GPIO */
static void setup_gpio_all(void)
{
    uint64_t out_mask = 0;

    out_mask |= (1ULL << LED_VERDE) | (1ULL << LED_ROJO);
    out_mask |= (1ULL << DIG0) | (1ULL << DIG1) | (1ULL << DIG2);
    for (int i = 0; i < 7; i++) out_mask |= (1ULL << SEG_PINS[i]);
    out_mask |= (1ULL << PIN_LS_L) | (1ULL << PIN_LS_R);

    gpio_config_t out_conf = {
        .pin_bit_mask = out_mask,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&out_conf));

    /* Estado inicial seguro: LS OFF antes de cualquier otra cosa */
    gpio_set_level(PIN_LS_L, ls_off_level());
    gpio_set_level(PIN_LS_R, ls_off_level());

    apagar_digitos();
    escribir_segmentos(0);
    set_dir_leds(DERECHA);

    gpio_config_t in_conf = {
        .pin_bit_mask = (1ULL << BTN_DER) | (1ULL << BTN_IZQ),
        .mode         = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .intr_type    = GPIO_INTR_NEGEDGE
    };
    ESP_ERROR_CHECK(gpio_config(&in_conf));

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(BTN_DER, isr_btn_der, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(BTN_IZQ, isr_btn_izq, NULL));
}

/* MAIN */
void app_main(void)
{
    ESP_LOGI(TAG, "Init: UI + ADC + 7seg + PuenteH PWM en HS");

    setup_gpio_all();
    setup_adc();

    display_value = 0;
    actualizar_indices_display(display_value);

    setup_mux_timer();

    pwm_init_hs();
    bridge_all_off();

    xTaskCreate(adc_task,   "adc_task",   2048, NULL, 5, NULL);
    xTaskCreate(motor_task, "motor_task", 4096, NULL, 6, NULL);
}