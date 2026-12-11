/**
 * @file pi_speed.h
 * @brief Discrete PI wheel-speed controller, C(s) = Kp + Ki/s (Bao_cao_PI.pdf).
 *
 * Discretisation: backward Euler, I_k = I_{k-1} + Ki*Ts*e_k, u_k = Kp*e_k + I_k.
 * (Tustin was simulated as well: identical overshoot/settling for these gains,
 *  see test/test_pi and README, so the simpler form is kept.)
 * Output is clamped to +/-limit %PWM, with anti-windup selected by
 * PI_ANTIWINDUP_BACKCALC in app_config.h.
 */
#ifndef PI_SPEED_H
#define PI_SPEED_H

#include <stdbool.h>

typedef enum {
    PI_AW_CONDITIONAL = 0, /**< integrate only when not pushing further into saturation */
    PI_AW_BACKCALC = 1     /**< back-calculation, Kt = Ki/Kp (Tt = Ti) */
} pi_aw_mode_t;

typedef struct {
    float kp;          /**< %PWM / rpm */
    float ki;          /**< %PWM / (rpm s) */
    float ts_s;
    float limit_pct;   /**< |u| <= limit */
    pi_aw_mode_t aw_mode;
} pi_speed_cfg_t;

typedef struct {
    pi_speed_cfg_t cfg;
    float integ_pct;
    float u_pct;
    float err_rpm;
    bool saturated;
} pi_speed_t;

void pi_speed_init(pi_speed_t *pi, const pi_speed_cfg_t *cfg);
void pi_speed_reset(pi_speed_t *pi);
void pi_speed_set_limit(pi_speed_t *pi, float limit_pct);

/** One Ts step. Returns the (clamped) command in %PWM. */
float pi_speed_step(pi_speed_t *pi, float setpoint_rpm, float measured_rpm);

#endif /* PI_SPEED_H */
