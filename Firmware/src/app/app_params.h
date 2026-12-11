/** Kiệt17 board-specific Flash v9. No migration from a different board. */
#ifndef APP_PARAMS_H
#define APP_PARAMS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app/color_classifier.h"
#include "app/mission_fsm.h"
#include "common/agv_types.h"
#include "drivers/line_sensor.h"
typedef struct {
    uint32_t magic; uint16_t version; uint16_t size;
    line_cal_t line_cal; line_cfg_t line_cfg;
    color_cal_t color_cal; color_cfg_t color_cfg;
    float cpr[WHEEL_COUNT];
    int8_t enc_sign[WHEEL_COUNT]; int8_t motor_sign[WHEEL_COUNT];
    float pwm_limit_pct;
    float pd_kp; /**< (rad/s)/mm */
    float pd_kd; /**< (rad/s)/(mm/s) */
    float pd_omega_limit_rps; float pd_d_tau_s; bool pd_d_filter;
    float pi_kp[WHEEL_COUNT]; /**< %PWM/rpm */
    float pi_ki[WHEEL_COUNT]; /**< %PWM/(rpm s) */
    mission_cfg_t mission;
    uint8_t telemetry_hz; bool autostart;
    uint8_t tcs_gain_x; uint8_t tcs_integ_steps;
    float v_ref_mps; /**< Manual line-following reference, m/s. */
    float pd_omega_slew_rps2; /**< rad/s^2; zero disables command slew limiting. */
    float vbat_gain;
    bool vbat_calibrated;
    uint32_t crc32;
} app_params_t;
typedef enum { PARAM_F32=0, PARAM_I8, PARAM_U8, PARAM_U32, PARAM_BOOL } param_type_t;
typedef struct { const char *name; param_type_t type; uint16_t offset; float min; float max; } param_desc_t;
void params_defaults(app_params_t *p);
uint32_t params_crc(const app_params_t *p);
uint32_t params_crc_bytes(const void *block,size_t len);
bool params_load(app_params_t *p);
bool params_save(app_params_t *p);
size_t params_count(void);
const param_desc_t *params_desc(size_t index);
const param_desc_t *params_find(const char *name);
bool params_set(app_params_t *p,const param_desc_t *d,float value);
float params_get(const app_params_t *p,const param_desc_t *d);
#endif
