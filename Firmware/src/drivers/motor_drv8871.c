/**
 * @file motor_drv8871.c
 */
#include "drivers/motor_drv8871.h"

#include "app/app_config.h"
#include "bsp/bsp_pwm.h"
#include "common/agv_math.h"

typedef struct {
    int8_t sign[WHEEL_COUNT];
    float limit_pct;
    float applied_pct[WHEEL_COUNT];
} motor_state_t;

static motor_state_t s_motor = {
    .sign = {1, 1},
    .limit_pct = MOTOR_PWM_LIMIT_DEFAULT_PCT,
    .applied_pct = {0.0f, 0.0f},
};

static const bsp_pwm_ch_t k_in1[WHEEL_COUNT] = {BSP_PWM_LEFT_IN1, BSP_PWM_RIGHT_IN1};
static const bsp_pwm_ch_t k_in2[WHEEL_COUNT] = {BSP_PWM_LEFT_IN2, BSP_PWM_RIGHT_IN2};

static motor_gpio_duty_t to_gpio(float in1_high, float in2_high, bool opto_inverted)
{
    motor_gpio_duty_t d;
    d.in1_gpio_high = opto_inverted ? (1.0f - in1_high) : in1_high;
    d.in2_gpio_high = opto_inverted ? (1.0f - in2_high) : in2_high;
    return d;
}

motor_gpio_duty_t motor_map_drive(float bridge_pct, bool opto_inverted)
{
    const float drive = agv_clampf(agv_absf(bridge_pct) / 100.0f, 0.0f, 1.0f);
    if (bridge_pct >= 0.0f) {
        return to_gpio(1.0f, 1.0f - drive, opto_inverted);
    }
    return to_gpio(1.0f - drive, 1.0f, opto_inverted);
}

motor_gpio_duty_t motor_map_brake(bool opto_inverted)
{
    return to_gpio(1.0f, 1.0f, opto_inverted);
}

motor_gpio_duty_t motor_map_coast(bool opto_inverted)
{
    return to_gpio(0.0f, 0.0f, opto_inverted);
}

static uint16_t frac_to_ticks(float frac)
{
    const float period = (float)bsp_pwm_period();
    const float ticks = (agv_clampf(frac, 0.0f, 1.0f) * period) + 0.5f;
    return (uint16_t)ticks;
}

static float quantized_drive(float cmd)
{
    /* ADuM1200ARZ: at 20 kHz both HIGH and LOW pulses need >= 1 us.
     * Preserve direct %PWM units and report the actual rounded drive. */
    const uint16_t period=bsp_pwm_period();
    const uint16_t minimum=(uint16_t)((PWM_MIN_PULSE_NS*bsp_pwm_ticks_per_us()+999u)/1000u);
    uint16_t low=frac_to_ticks(agv_absf(cmd)/100.0f);
    if(low>0u&&low<minimum)low=(2u*low>=minimum)?minimum:0u;
    uint16_t high=(uint16_t)(period-low);
    if(high>0u&&high<minimum)high=(2u*high>=minimum)?minimum:0u;
    low=(uint16_t)(period-high);
    return agv_signf(cmd)*100.0f*(float)low/(float)period;
}

static void apply(wheel_id_t wheel, motor_gpio_duty_t d)
{
    bsp_pwm_set(k_in1[wheel], frac_to_ticks(d.in1_gpio_high));
    bsp_pwm_set(k_in2[wheel], frac_to_ticks(d.in2_gpio_high));
}

bool motor_init(void)
{
    const motor_gpio_duty_t brake = motor_map_brake(MOTOR_OPTO_INVERTED != 0);
    const bool brake_high = brake.in1_gpio_high > 0.5f;
    const bool initial[BSP_PWM_CHANNELS] = {brake_high, brake_high, brake_high, brake_high};
    s_motor.applied_pct[WHEEL_LEFT] = 0.0f;
    s_motor.applied_pct[WHEEL_RIGHT] = 0.0f;
    return bsp_pwm_init(PWM_FREQ_HZ, initial);
}

void motor_set_direction_sign(wheel_id_t wheel, int8_t sign)
{
    if ((uint32_t)wheel < (uint32_t)WHEEL_COUNT) {
        s_motor.sign[wheel] = (sign < 0) ? (int8_t)-1 : (int8_t)1;
    }
}

void motor_set_limit_pct(float limit_pct)
{
    s_motor.limit_pct = agv_clampf(limit_pct, 0.0f, MOTOR_PWM_LIMIT_MAX_PCT);
}

float motor_limit_pct(void)
{
    return s_motor.limit_pct;
}

float motor_set_pwm_pct(wheel_id_t wheel, float pwm_pct)
{
    if ((uint32_t)wheel >= (uint32_t)WHEEL_COUNT) {
        return 0.0f;
    }
    const float cmd = quantized_drive(agv_clampf(pwm_pct, -s_motor.limit_pct, s_motor.limit_pct));
    s_motor.applied_pct[wheel] = cmd;
    apply(wheel, motor_map_drive(cmd * (float)s_motor.sign[wheel], MOTOR_OPTO_INVERTED != 0));
    return cmd;
}

float motor_applied_pct(wheel_id_t wheel)
{
    return ((uint32_t)wheel < (uint32_t)WHEEL_COUNT) ? s_motor.applied_pct[wheel] : 0.0f;
}

void motor_brake(wheel_id_t wheel)
{
    if ((uint32_t)wheel < (uint32_t)WHEEL_COUNT) {
        s_motor.applied_pct[wheel] = 0.0f;
        apply(wheel, motor_map_brake(MOTOR_OPTO_INVERTED != 0));
    }
}

void motor_brake_all(void)
{
    motor_brake(WHEEL_LEFT);
    motor_brake(WHEEL_RIGHT);
}

void motor_coast_all(void)
{
    s_motor.applied_pct[WHEEL_LEFT] = 0.0f;
    s_motor.applied_pct[WHEEL_RIGHT] = 0.0f;
    apply(WHEEL_LEFT, motor_map_coast(MOTOR_OPTO_INVERTED != 0));
    apply(WHEEL_RIGHT, motor_map_coast(MOTOR_OPTO_INVERTED != 0));
}
