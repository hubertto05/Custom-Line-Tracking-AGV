/** 100 Hz direct encoders -> PI; ADC centroid -> filtered derivative PD. */
#ifndef CONTROL_LOOP_H
#define CONTROL_LOOP_H
#include <stdbool.h>
#include <stdint.h>
#include "app/app_params.h"
#include "app/color_classifier.h"
#include "app/mission_fsm.h"
#include "common/agv_types.h"
#include "drivers/line_sensor.h"
#include "drivers/tcs34725.h"
#include "drivers/battery.h"
typedef enum {CAL_NONE=0,CAL_LINE_WHITE,CAL_LINE_BLACK,CAL_LINE_SWEEP,CAL_COLOR_DARK,CAL_COLOR_EMPTY,CAL_COLOR_RED,CAL_COLOR_BLUE,CAL_LINE_BAR} cal_kind_t;
typedef enum {SVC_NONE=0,SVC_MOTOR,SVC_SPEED,SVC_ENC} service_kind_t;
#define WHEEL_MASK_LEFT 0x01u
#define WHEEL_MASK_RIGHT 0x02u
typedef struct {
 uint32_t t_ms;mission_state_t state;mission_error_t error;uint8_t line_src;
 uint16_t raw[LINE_SENSOR_COUNT];float norm[LINE_SENSOR_COUNT];bool line_found;
 float e_raw_mm,e_meas_mm,e_pd_mm,d_raw_mmps,d_filt_mmps,omega_ref_rps,v_ref_mps;
 float omega_pd_rps,line_width_mm;uint8_t guide_phase,guide_method;bool guide_valid;
 float run_e_max_mm;uint32_t run_e_ge3_ticks,run_guide_unknown_ticks,run_control_ticks;
 float sp_rpm[WHEEL_COUNT],meas_rpm[WHEEL_COUNT],err_rpm[WHEEL_COUNT],pwm_pct[WHEEL_COUNT];
 int32_t counts[WHEEL_COUNT];float s_m;cargo_color_t color;bool present;
 uint32_t loop_us,dt_us,overruns;bool station_event,fork_event,end_event;
 float vbat_v; battery_state_t battery_state;
} control_snapshot_t;
typedef struct {cal_kind_t kind;bool ok;} control_notice_t;
typedef struct {float pi_kp[WHEEL_COUNT],pi_ki[WHEEL_COUNT],pd_kp,pd_kd;} control_gains_t;
bool control_init(app_params_t *params,bool color_sensor_ok,uint32_t now_ms);
bool control_arm_autostart(uint32_t now_ms,uint32_t delay_ms);
bool control_autostart_pending(void);
uint32_t control_autostart_seconds_left(uint32_t now_ms);
void control_resolve_gains(const app_params_t *p,control_gains_t *g);
const control_gains_t *control_gains(void);
void control_apply_params(void);
void control_tick_isr(void);
bool control_step_pending(void);
void control_step(void);
void control_background(void);
const control_snapshot_t *control_snapshot(void);
mission_t *control_mission(void);
const color_result_t *control_color_result(void);
const tcs_rgbc_t *control_color_raw(void);
void control_color_diag(uint32_t *i2c_errors_total,uint32_t *fresh_total);
bool control_cal_ok(void);
bool control_motors_allowed(void);
float control_vbat(void);
battery_state_t control_battery_state(void);
bool control_vbat_calibrate(float measured_v);
bool control_color_sensor_ok(void);
bool control_pop_notice(control_notice_t *n);
bool control_pop_autostart_no_line(void);
bool control_cmd_start(void);
void control_cmd_stop(void);
bool control_cmd_reset(void);
bool control_cmd_calibrate(cal_kind_t kind);
bool control_cmd_service(service_kind_t kind,uint8_t wheel_mask,float value,uint32_t time_ms);
#endif
