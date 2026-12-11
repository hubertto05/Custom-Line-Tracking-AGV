/**
 * @file bsp_sim.c
 * @brief Host BSP. Not linked into the firmware image (build_src_filter).
 */
#include "bsp/sim/bsp_sim.h"

#include <string.h>

#include "app/app_config.h"
#include "bsp/bsp_enc.h"
#include "bsp/bsp_flash.h"
#include "bsp/bsp_i2c.h"
#include "bsp/bsp_iwdg.h"
#include "bsp/bsp_system.h"
#include "bsp/bsp_tick.h"
#include "bsp/bsp_uart.h"

#define SIM_UART_CAPTURE 65536u
#define TCS_REG_MASK     0x1Fu
#define TCS_REG_ID       0x12u
#define TCS_REG_STATUS   0x13u
#define TCS_ID_VALUE     0x44u

typedef struct {
    uint32_t t_ms;
    uint16_t enc[WHEEL_COUNT];
    uint16_t adc[BSP_ADC_LINE_CHANNELS];
    uint16_t pwm[BSP_PWM_CHANNELS];
    bool pwm_started;
    bool tcs_present;
    tcs_rgbc_t tcs;
    char uart_out[SIM_UART_CAPTURE];
    size_t uart_len;
    char uart_in[UART_RX_BUF_SIZE];
    size_t in_head;
    size_t in_tail;
    uint32_t rx_overflows;
    uint32_t tx_dropped;
    uint8_t flash[PARAM_FLASH_PAGE_SIZE];
    bool kicked;
    bsp_tick_cb_t tick_cb;
    bsp_reset_cause_t reset_cause;
} sim_t;

static sim_t s_sim;
static uint16_t vbat_pos,vbat_neg;
static bool buttons[BSP_BTN_COUNT];

void bsp_sim_reset(void)
{
    memset(&s_sim, 0, sizeof(s_sim));
    memset(s_sim.flash, 0xFF, sizeof(s_sim.flash));
    memset(buttons,0,sizeof(buttons));bsp_sim_set_vbat(12.0f);
}

void bsp_sim_set_time_ms(uint32_t t_ms) { s_sim.t_ms = t_ms; }
void bsp_sim_advance_ms(uint32_t dt_ms) { s_sim.t_ms += dt_ms; }
void bsp_sim_set_enc(wheel_id_t wheel, uint16_t raw) { s_sim.enc[wheel] = raw; }

void bsp_sim_set_adc(const uint16_t raw[BSP_ADC_LINE_CHANNELS])
{
    memcpy(s_sim.adc, raw, sizeof(s_sim.adc));
}

uint16_t bsp_sim_pwm(bsp_pwm_ch_t ch) { return s_sim.pwm[ch]; }
bool bsp_sim_pwm_started(void) { return s_sim.pwm_started; }

void bsp_sim_set_tcs(bool present, const tcs_rgbc_t *sample)
{
    s_sim.tcs_present = present;
    if (sample != NULL) {
        s_sim.tcs = *sample;
    }
}

const char *bsp_sim_uart_output(void)
{
    s_sim.uart_out[(s_sim.uart_len < SIM_UART_CAPTURE) ? s_sim.uart_len : SIM_UART_CAPTURE - 1u] =
        '\0';
    return s_sim.uart_out;
}

void bsp_sim_uart_clear(void) { s_sim.uart_len = 0u; }

void bsp_sim_uart_inject(const char *text)
{
    while (*text != '\0') {
        const size_t next = (s_sim.in_head + 1u) % sizeof(s_sim.uart_in);
        if (next == s_sim.in_tail) {
            s_sim.rx_overflows++;
            text++;
        } else {
            s_sim.uart_in[s_sim.in_head] = *text++;
            s_sim.in_head = next;
        }
    }
}

bool bsp_sim_watchdog_kicked(void) { return s_sim.kicked; }

/* ---- bsp_system ---- */
bool bsp_system_init(void) { return true; }
bool bsp_clock_init(void) { return true; }
uint32_t bsp_sysclk_hz(void) { return 72000000u; }
void bsp_gpio_init(void) {}
void bsp_sim_set_button(bsp_button_t b,bool p){buttons[b]=p;}
bool bsp_button_pressed(bsp_button_t b){return buttons[b];}
void bsp_led_set(bsp_led_t led,bool on){(void)led;(void)on;}
uint32_t bsp_time_ms(void) { return s_sim.t_ms; }
void bsp_delay_ms(uint32_t ms) { s_sim.t_ms += ms; }
uint32_t bsp_cycles(void) { return s_sim.t_ms * 72000u; }
uint32_t bsp_cycles_per_us(void) { return 72u; }
bsp_reset_cause_t bsp_reset_cause(void) { return s_sim.reset_cause; }
void bsp_sim_set_reset_cause(bsp_reset_cause_t cause) { s_sim.reset_cause = cause; }
uint32_t bsp_irq_save(void) { return 0u; }
void bsp_irq_restore(uint32_t state) { (void)state; }
void bsp_fatal(void) {}

/* ---- bsp_pwm ---- */
bool bsp_pwm_init(uint32_t freq_hz, const bool initial_high[BSP_PWM_CHANNELS])
{
    (void)freq_hz;
    for (uint32_t i = 0u; i < BSP_PWM_CHANNELS; ++i) {
        s_sim.pwm[i] = initial_high[i] ? (uint16_t)BSP_SIM_PWM_PERIOD : 0u;
    }
    s_sim.pwm_started = true;
    return true;
}
uint16_t bsp_pwm_period(void) { return (uint16_t)BSP_SIM_PWM_PERIOD; }
uint32_t bsp_pwm_ticks_per_us(void) { return 72u; }
void bsp_pwm_set(bsp_pwm_ch_t ch, uint16_t high_ticks)
{
    s_sim.pwm[ch] = (high_ticks > BSP_SIM_PWM_PERIOD) ? (uint16_t)BSP_SIM_PWM_PERIOD : high_ticks;
}

/* ---- bsp_enc / adc / tick ---- */
bool bsp_enc_init(void) { return true; }
void bsp_enc_diag_sample(void) {}
void bsp_enc_diag_reset(void) {}
void bsp_enc_diag_get(uint8_t connector,bsp_enc_diag_t *out){memset(out,0,sizeof(*out));out->count=s_sim.enc[connector%2u];}
uint16_t bsp_enc_read(wheel_id_t wheel) { return s_sim.enc[wheel]; }
bool bsp_adc_init(void) { return true; }
void bsp_sim_set_vbat(float volts){vbat_neg=1500u;vbat_pos=(uint16_t)(1500.0f+volts/VBAT_DIVIDER*VBAT_ISO_GAIN/ADC_VREF_V*ADC_COUNTS_FULL_SCALE+.5f);}
void bsp_sim_set_vbat_raw(uint16_t pos,uint16_t neg){vbat_pos=pos;vbat_neg=neg;}
void bsp_adc_read_vbat_raw(uint16_t *pos,uint16_t *neg){*pos=vbat_pos;*neg=vbat_neg;}
void bsp_adc_read_line(uint16_t out[BSP_ADC_LINE_CHANNELS])
{
    memcpy(out, s_sim.adc, sizeof(s_sim.adc));
}
bool bsp_tick_init(uint32_t period_us, bsp_tick_cb_t cb)
{
    (void)period_us;
    s_sim.tick_cb = cb;
    return true;
}
void bsp_tick_start(void) {}

/* ---- bsp_i2c: minimal TCS34725 register model ---- */
bool bsp_i2c_init(void) { return true; }
bool bsp_i2c_probe(uint8_t addr){return addr==0x29u&&s_sim.tcs_present;}
bool bsp_i2c_write_raw(uint8_t addr,const uint8_t *data,size_t len){(void)data;(void)len;return bsp_i2c_probe(addr);}
void bsp_i2c_recover(void) {}
bool bsp_i2c_write(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    (void)addr7;
    (void)reg;
    (void)data;
    (void)len;
    return s_sim.tcs_present;
}
bool bsp_i2c_read(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    (void)addr7;
    if (!s_sim.tcs_present) {
        return false;
    }
    const uint8_t r = (uint8_t)(reg & TCS_REG_MASK);
    if ((r == TCS_REG_ID) && (len >= 1u)) {
        data[0] = TCS_ID_VALUE;
        return true;
    }
    if ((r == TCS_REG_STATUS) && (len == 1u)) {
        data[0] = 0x01u; /* AVALID */
        return true;
    }
    if ((r >= 0x14u) && (r <= 0x1Bu) && (len == 1u)) {
        const uint16_t v[4] = {s_sim.tcs.c, s_sim.tcs.r, s_sim.tcs.g, s_sim.tcs.b};
        const uint32_t idx = (uint32_t)(r - 0x14u);
        const uint16_t word = v[idx / 2u];
        data[0] = ((idx % 2u) == 0u) ? (uint8_t)(word & 0xFFu) : (uint8_t)(word >> 8);
        return true;
    }
    if ((r == TCS_REG_STATUS) && (len >= 9u)) {
        const uint16_t v[4] = {s_sim.tcs.c, s_sim.tcs.r, s_sim.tcs.g, s_sim.tcs.b};
        data[0] = 0x01u; /* AVALID */
        for (uint32_t i = 0u; i < 4u; ++i) {
            data[1u + (2u * i)] = (uint8_t)(v[i] & 0xFFu);
            data[2u + (2u * i)] = (uint8_t)(v[i] >> 8);
        }
        return true;
    }
    return false;
}

/* ---- bsp_uart ---- */
bool bsp_uart_init(uint32_t baud)
{
    (void)baud;
    return true;
}
size_t bsp_uart_tx_free(void) { return SIM_UART_CAPTURE - 1u - s_sim.uart_len; }
size_t bsp_uart_write(const char *data, size_t len)
{
    if (len > bsp_uart_tx_free()) {
        s_sim.tx_dropped++;
        return 0u;
    }
    memcpy(&s_sim.uart_out[s_sim.uart_len], data, len);
    s_sim.uart_len += len;
    return len;
}
int bsp_uart_getc(void)
{
    if (s_sim.in_tail == s_sim.in_head) {
        return -1;
    }
    const char c = s_sim.uart_in[s_sim.in_tail];
    s_sim.in_tail = (s_sim.in_tail + 1u) % sizeof(s_sim.uart_in);
    return (int)(unsigned char)c;
}
uint32_t bsp_uart_tx_dropped(void) { return s_sim.tx_dropped; }
uint32_t bsp_uart_rx_overflows(void) { return s_sim.rx_overflows; }

/* ---- bsp_iwdg ---- */
bool bsp_iwdg_init(uint32_t timeout_ms)
{
    (void)timeout_ms;
    return true;
}
void bsp_iwdg_kick(void) { s_sim.kicked = true; }

/* ---- bsp_flash ---- */
const void *bsp_flash_param_ptr(void) { return s_sim.flash; }
bool bsp_flash_param_page_free(void) { return true; }
bool bsp_flash_param_write(const void *data, size_t len)
{
    if (len > sizeof(s_sim.flash)) {
        return false;
    }
    memset(s_sim.flash, 0xFF, sizeof(s_sim.flash));
    memcpy(s_sim.flash, data, len);
    return true;
}
