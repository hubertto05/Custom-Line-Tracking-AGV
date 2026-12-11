#include "app/control_loop.h"
#include <string.h>
#include <math.h>
#include "app/app_config.h"
#include "app/line_guide.h"
#include "bsp/bsp_adc.h"
#include "bsp/bsp_enc.h"
#include "bsp/bsp_i2c.h"
#include "bsp/bsp_system.h"
#include "common/agv_math.h"
#include "control/pd_line.h"
#include "control/pi_speed.h"
#include "drivers/encoder.h"
#include "drivers/motor_drv8871.h"
#define NOTICE_QUEUE 4u
#define I2C_ERRORS_FAULT 5u
typedef struct {service_kind_t kind;uint8_t mask;float value;uint32_t t_end_ms;} service_t;
typedef struct {cal_kind_t kind;uint32_t sum[LINE_SENSOR_COUNT];uint16_t min[LINE_SENSOR_COUNT],max[LINE_SENSOR_COUNT];uint32_t n;} cal_capture_t;
typedef struct {
 app_params_t *params;
 battery_t battery;
 volatile uint16_t enc_latched[WHEEL_COUNT];volatile uint32_t tick_count;
 uint32_t tick_done,overruns,dt_us;
 encoder_t enc[WHEEL_COUNT];pi_speed_t pi[WHEEL_COUNT];pd_line_t pd;control_gains_t gains;
 float meas_rpm[WHEEL_COUNT],sp_rpm[WHEEL_COUNT],pwm_applied[WHEEL_COUNT];
 uint32_t stall_ms[WHEEL_COUNT];float s_m,v_ref_mps;
 line_meas_t line;uint8_t line_src;
 line_guide_t guide;line_guide_out_t guided;float target_error_mm;
 bool guide_armed,guide_reseed;
 float run_e_max_mm;uint32_t run_e_ge3_ticks,run_guide_unknown_ticks,run_control_ticks;
 mission_t mission;mission_out_t out;
 bool color_sensor_initialized,color_sensor_ok;
 uint32_t color_next_ms,color_last_ms,i2c_errors,i2c_errors_total,color_fresh_total;
 tcs_rgbc_t color_raw;color_result_t color_res;color_vote_t vote;
 cal_capture_t cal;service_t svc;
 control_notice_t notices[NOTICE_QUEUE];uint8_t notice_head,notice_tail;
 bool autostart_armed,autostart_no_line;uint32_t autostart_at_ms;
 bool power_off_timing,power_off_seen;uint32_t power_off_since_ms;
 control_snapshot_t snap;uint32_t loop_us;
} control_t;
static control_t s_ctl;
static void push_notice(cal_kind_t k,bool ok)
{
 uint8_t n=(uint8_t)((s_ctl.notice_head+1u)%NOTICE_QUEUE);
 if(n!=s_ctl.notice_tail){s_ctl.notices[s_ctl.notice_head]=(control_notice_t){k,ok};s_ctl.notice_head=n;}
}
bool control_pop_notice(control_notice_t *n)
{
 if(s_ctl.notice_head==s_ctl.notice_tail)return false;
 *n=s_ctl.notices[s_ctl.notice_tail];s_ctl.notice_tail=(uint8_t)((s_ctl.notice_tail+1u)%NOTICE_QUEUE);return true;
}
bool control_motors_allowed(void)
{return s_ctl.battery.state==BATT_OK||s_ctl.battery.state==BATT_WARN;}
float control_vbat(void){return battery_voltage(&s_ctl.battery);}
battery_state_t control_battery_state(void){return battery_state(&s_ctl.battery);}
bool control_vbat_calibrate(float measured_v)
{
 if(!mission_is_configurable(&s_ctl.mission)||!isfinite(measured_v)||measured_v<6.0f||measured_v>13.0f)return false;
 uint16_t pos=0u,neg=0u;bsp_adc_read_vbat_raw(&pos,&neg);
 float nominal=battery_counts_to_v(pos,neg,1.0f);
 if(!isfinite(nominal)||nominal<3.0f)return false;
 float gain=measured_v/nominal;if(gain<VBAT_GAIN_MIN||gain>VBAT_GAIN_MAX)return false;
 s_ctl.params->vbat_gain=gain;s_ctl.params->vbat_calibrated=true;
 battery_cfg_t cfg={gain,VBAT_WARN_DEFAULT_V,VBAT_CUT_DEFAULT_V};
 battery_init(&s_ctl.battery,&cfg);(void)battery_update(&s_ctl.battery,pos,neg,false,10u);
 return true;
}
bool control_cal_ok(void)
{return line_cal_valid(&s_ctl.params->line_cal)&&color_cal_valid(&s_ctl.params->color_cal)&&s_ctl.color_sensor_ok;}
bool control_color_sensor_ok(void){return s_ctl.color_sensor_ok;}
static void reset_drive(void)
{
 for(uint32_t w=0u;w<WHEEL_COUNT;++w){pi_speed_reset(&s_ctl.pi[w]);s_ctl.sp_rpm[w]=0.0f;s_ctl.pwm_applied[w]=0.0f;s_ctl.stall_ms[w]=0u;}
 pd_line_reset(&s_ctl.pd);s_ctl.v_ref_mps=0.0f;
}
static void brake_all(void){motor_brake_all();reset_drive();}
static void reset_guide(void)
{
 line_guide_reset(&s_ctl.guide);memset(&s_ctl.guided,0,sizeof(s_ctl.guided));
 s_ctl.guide_armed=false;s_ctl.guide_reseed=false;s_ctl.line_src=(uint8_t)LINE_MODE_FULL;
 s_ctl.target_error_mm=s_ctl.line.err_full_mm;
}
static void reset_pd_run(void)
{
 s_ctl.run_e_max_mm=0.0f;s_ctl.run_e_ge3_ticks=0u;s_ctl.run_guide_unknown_ticks=0u;s_ctl.run_control_ticks=0u;
 s_ctl.snap.run_e_max_mm=0.0f;s_ctl.snap.run_e_ge3_ticks=0u;
 s_ctl.snap.run_guide_unknown_ticks=0u;s_ctl.snap.run_control_ticks=0u;
}
static void unknown_tracking_update(void)
{s_ctl.run_control_ticks++;s_ctl.run_guide_unknown_ticks++;}
void control_resolve_gains(const app_params_t *p,control_gains_t *g)
{
 for(uint32_t w=0u;w<WHEEL_COUNT;++w){g->pi_kp[w]=p->pi_kp[w];g->pi_ki[w]=p->pi_ki[w];}
 g->pd_kp=p->pd_kp;g->pd_kd=p->pd_kd;
}
const control_gains_t *control_gains(void){return &s_ctl.gains;}
void control_apply_params(void)
{
 app_params_t *p=s_ctl.params;s_ctl.autostart_armed=false;control_resolve_gains(p,&s_ctl.gains);
 motor_set_limit_pct(p->pwm_limit_pct);
 battery_cfg_t bc={p->vbat_gain,VBAT_WARN_DEFAULT_V,VBAT_CUT_DEFAULT_V};battery_set_cfg(&s_ctl.battery,&bc);
 for(uint32_t w=0u;w<WHEEL_COUNT;++w){
  motor_set_direction_sign((wheel_id_t)w,p->motor_sign[w]);s_ctl.enc[w].sign=p->enc_sign[w];
  pi_speed_cfg_t c={p->pi_kp[w],p->pi_ki[w],CTRL_PERIOD_S,p->pwm_limit_pct,PI_AW_CONDITIONAL};pi_speed_init(&s_ctl.pi[w],&c);
 }
 /* Keep mission wheel references forward even at a reduced task speed. */
 float omega_limit=fminf(p->pd_omega_limit_rps,2.0f*p->v_ref_mps/TRACK_WIDTH_M);
 pd_line_cfg_t d={p->pd_kp,p->pd_kd,p->pd_d_tau_s,CTRL_PERIOD_S,omega_limit,p->pd_d_filter,p->pd_omega_slew_rps2};
 pd_line_init(&s_ctl.pd,&d);s_ctl.mission.cfg=p->mission;
 if(s_ctl.color_sensor_initialized&&!tcs_configure(p->tcs_gain_x,p->tcs_integ_steps))s_ctl.color_sensor_ok=false;
 reset_drive();reset_guide();
}
bool control_init(app_params_t *p,bool sensor_ok,uint32_t now)
{
 memset(&s_ctl,0,sizeof(s_ctl));s_ctl.params=p;s_ctl.color_sensor_initialized=sensor_ok;s_ctl.color_sensor_ok=sensor_ok;s_ctl.color_last_ms=now;
 for(uint32_t w=0u;w<WHEEL_COUNT;++w){encoder_reset(&s_ctl.enc[w],bsp_enc_read((wheel_id_t)w),p->enc_sign[w]);s_ctl.enc_latched[w]=s_ctl.enc[w].last_raw;}
 battery_cfg_t bc={p->vbat_gain,VBAT_WARN_DEFAULT_V,VBAT_CUT_DEFAULT_V};battery_init(&s_ctl.battery,&bc);
 uint16_t bp=0u,bn=0u;bsp_adc_read_vbat_raw(&bp,&bn);(void)battery_update(&s_ctl.battery,bp,bn,false,10u);
 color_vote_reset(&s_ctl.vote);mission_init(&s_ctl.mission,&p->mission,control_cal_ok(),now);
 control_apply_params();brake_all();return true;
}
bool control_arm_autostart(uint32_t now,uint32_t delay)
{
 /* Arming never drives. Recheck motor supply at expiry, after ADC settling. */
 if(!s_ctl.params->autostart||!control_cal_ok()||s_ctl.mission.state!=MS_READY)return false;
 s_ctl.autostart_armed=true;s_ctl.autostart_at_ms=now+delay;return true;
}
bool control_pop_autostart_no_line(void){bool b=s_ctl.autostart_no_line;s_ctl.autostart_no_line=false;return b;}
bool control_autostart_pending(void){return s_ctl.autostart_armed;}
uint32_t control_autostart_seconds_left(uint32_t now)
{
 if(!s_ctl.autostart_armed)return 0u;
 int32_t ms=(int32_t)(s_ctl.autostart_at_ms-now);return(ms<=0)?0u:((uint32_t)ms+999u)/1000u;
}
static void run_autostart(uint32_t now)
{
 if(!s_ctl.autostart_armed||(int32_t)(now-s_ctl.autostart_at_ms)<0)return;
 s_ctl.autostart_armed=false;
 if(!s_ctl.line.found){s_ctl.autostart_no_line=true;return;}
 if(s_ctl.color_fresh_total==0u||!s_ctl.color_sensor_ok)return;
 (void)control_cmd_start();
}
static void motor_switch_autostart(uint32_t now)
{
 /* USB can keep the MCU alive while the physical motor supply is switched.
  * Require a sustained OFF; a brief voltage dip must not restart a mission. */
 if(s_ctl.battery.state==BATT_ABSENT){
  s_ctl.autostart_armed=false;
  if(!s_ctl.power_off_timing){s_ctl.power_off_timing=true;s_ctl.power_off_since_ms=now;}
  if((uint32_t)(now-s_ctl.power_off_since_ms)>=AUTOSTART_OFF_CONFIRM_MS)s_ctl.power_off_seen=true;
  return;
 }
 s_ctl.power_off_timing=false;
 if(!s_ctl.power_off_seen)return;
 s_ctl.power_off_seen=false; /* Consume the edge even when autostart is disabled. */
 if(!s_ctl.params->autostart||!control_cal_ok())return;
 mission_state_t state=s_ctl.mission.state;
 if(state==MS_STOP||state==MS_DONE||(state==MS_ERROR&&s_ctl.mission.error==MERR_BATTERY)){
  if(!control_cmd_reset())return;
 }else if(state!=MS_READY)return;
 (void)control_arm_autostart(now,AUTOSTART_DELAY_MS);
}
void control_tick_isr(void)
{
 bsp_enc_diag_sample();
 s_ctl.enc_latched[WHEEL_LEFT]=bsp_enc_read(WHEEL_LEFT);s_ctl.enc_latched[WHEEL_RIGHT]=bsp_enc_read(WHEEL_RIGHT);s_ctl.tick_count++;
}
bool control_step_pending(void){return s_ctl.tick_count!=s_ctl.tick_done;}
static void sample_wheels(const uint16_t raw[WHEEL_COUNT],float dt)
{
 float ds=0.0f;
 for(uint32_t w=0u;w<WHEEL_COUNT;++w){
  int16_t d=encoder_update(&s_ctl.enc[w],raw[w]);
  s_ctl.meas_rpm[w]=encoder_counts_to_rpm(d,s_ctl.params->cpr[w],dt);
  ds+=0.5f*encoder_counts_to_m(d,s_ctl.params->cpr[w],WHEEL_DIAMETER_M);
 }
 s_ctl.s_m+=ds;
}
static void estimate_line(uint32_t now)
{
 uint16_t raw[LINE_SENSOR_COUNT];bsp_adc_read_line(raw);
 /* Keep the complete observation for station/fork detection and telemetry. */
 line_process(raw,&s_ctl.params->line_cal,&s_ctl.params->line_cfg,LINE_MODE_FULL,NULL,&s_ctl.line);
 bool known=s_ctl.mission.color==CARGO_COLOR_RED||s_ctl.mission.color==CARGO_COLOR_BLUE;
 s_ctl.guide_armed=known&&((s_ctl.mission.state==MS_TO_FORK&&s_ctl.mission.station_cleared)||
                         s_ctl.mission.state==MS_BRANCH||s_ctl.mission.state==MS_TO_END);
 bool left=s_ctl.mission.color==CARGO_COLOR_RED?s_ctl.params->mission.red_left:!s_ctl.params->mission.red_left;
 line_mode_t choice=left?LINE_MODE_LEFT:LINE_MODE_RIGHT;
 line_guide_out_t previous=s_ctl.guided;
 line_guide_step(&s_ctl.guide,&s_ctl.params->line_cfg,&s_ctl.line,s_ctl.guide_armed,
                 known?choice:LINE_MODE_FULL,now,&s_ctl.guided);
 s_ctl.target_error_mm=(s_ctl.guided.valid||s_ctl.guided.hold)?s_ctl.guided.error_mm:s_ctl.line.err_full_mm;
 s_ctl.line_src=(uint8_t)(s_ctl.guided.active?s_ctl.guided.choice:LINE_MODE_FULL);
 /* A changed branch reference or reacquired observation has no sampled D history.
  * Preserve angular command continuity; never reset the slew state mid-turn. */
 s_ctl.guide_reseed=(!previous.active&&s_ctl.guided.active)||
                    (previous.hold&&s_ctl.guided.valid);
}
static bool transverse_marker(void)
{
 /* A station is a single contiguous broad patch with center and >=3 dark
  * sensors. Ordinary supported line is 26 mm. Identical wide patches cannot
  * be distinguished from stations and are excluded from the track contract. */
 uint8_t n=0u;
 for(uint32_t k=0u;k<LINE_SENSOR_COUNT;++k)if(s_ctl.line.norm[k]>=s_ctl.params->line_cfg.cluster_thr)n++;
 return s_ctl.line.wide&&s_ctl.line.clusters==1u&&n>=3u&&s_ctl.line.norm[2]>=s_ctl.params->line_cfg.cluster_thr;
}
static void run_mission(uint32_t now)
{
 mission_in_t i;memset(&i,0,sizeof(i));i.now_ms=now;i.s_m=s_ctl.s_m;i.v_ref_mps=s_ctl.params->v_ref_mps;
 i.standstill=s_ctl.enc[0].delta_counts==0&&s_ctl.enc[1].delta_counts==0;
 i.cal_ok=control_cal_ok();i.line_found=s_ctl.line.found;i.line_wide=s_ctl.line.wide;
 i.line_transverse=transverse_marker();i.line_peak=s_ctl.line.peak;i.line_clusters=s_ctl.line.clusters;
 i.cargo_present=s_ctl.color_res.present;i.cargo_color=s_ctl.vote.locked;
 i.guide_enabled=true;i.guide_valid=s_ctl.guided.valid;i.guide_aligned=s_ctl.guided.aligned;
 i.early_split_hint=s_ctl.guided.early_split_hint;i.guide_error_mm=s_ctl.target_error_mm;
 mission_step(&s_ctl.mission,&i,&s_ctl.out);
 if(s_ctl.out.reset_color_vote)color_vote_reset(&s_ctl.vote);
}
static void drive_wheels(float vl,float vr)
{
 float sp[WHEEL_COUNT]={agv_mps_to_rpm(vl,WHEEL_DIAMETER_M),agv_mps_to_rpm(vr,WHEEL_DIAMETER_M)};
 for(uint32_t w=0u;w<WHEEL_COUNT;++w){s_ctl.sp_rpm[w]=sp[w];float u=pi_speed_step(&s_ctl.pi[w],sp[w],s_ctl.meas_rpm[w]);s_ctl.pwm_applied[w]=motor_set_pwm_pct((wheel_id_t)w,u);}
}
static void execute_drive(void)
{
 if(s_ctl.out.drive==DRIVE_BRAKE){brake_all();return;}
 if(!s_ctl.line.found||s_ctl.line.clusters==0u||!isfinite(s_ctl.target_error_mm)||
    (s_ctl.guide_armed&&(s_ctl.guided.brake||(!s_ctl.guided.valid&&!s_ctl.guided.hold)))){
  unknown_tracking_update();
  mission_fault(&s_ctl.mission,MERR_LINE_LOST,bsp_time_ms());brake_all();return;
 }
 s_ctl.v_ref_mps=s_ctl.out.v_target_mps;
 if(s_ctl.guide_reseed)pd_line_reseed(&s_ctl.pd,s_ctl.target_error_mm);
 float omega=pd_line_step(&s_ctl.pd,s_ctl.target_error_mm);
 /* Count actual/intended tracking updates independently of UART rate. Guarded
  * tracking aborts are counted above; a held target is unknown observation. */
 s_ctl.run_control_ticks++;
 if(s_ctl.guided.valid&&s_ctl.line.found){
  float ae=agv_absf(s_ctl.target_error_mm);
  if(ae>s_ctl.run_e_max_mm)s_ctl.run_e_max_mm=ae;
  if(ae>=3.0f)s_ctl.run_e_ge3_ticks++;
 }else s_ctl.run_guide_unknown_ticks++;
 /* Standard differential-drive kinematics: positive omega turns left. */
 float vl=s_ctl.v_ref_mps-0.5f*TRACK_WIDTH_M*omega,vr=s_ctl.v_ref_mps+0.5f*TRACK_WIDTH_M*omega;
 /* Remove roundoff below zero at the forward-only omega bound. */
 drive_wheels(agv_clampf(vl,0.0f,2.0f*s_ctl.v_ref_mps),agv_clampf(vr,0.0f,2.0f*s_ctl.v_ref_mps));
}
static void finish_service(uint32_t now){brake_all();s_ctl.svc.kind=SVC_NONE;mission_leave(&s_ctl.mission,control_cal_ok(),now);}
static void execute_service(uint32_t now)
{
 service_t *s=&s_ctl.svc;
 if(s->kind!=SVC_ENC&&(int32_t)(now-s->t_end_ms)>=0){finish_service(now);return;}
 if(s->kind==SVC_ENC){motor_coast_all();return;}
 if(s->kind!=SVC_SPEED&&s->kind!=SVC_MOTOR){finish_service(now);return;}
 for(uint32_t w=0u;w<WHEEL_COUNT;++w){
  if((s->mask&(1u<<w))==0u){motor_brake((wheel_id_t)w);s_ctl.pwm_applied[w]=0.0f;continue;}
  float u=s->value;
  if(s->kind==SVC_SPEED){s_ctl.sp_rpm[w]=s->value;u=pi_speed_step(&s_ctl.pi[w],s->value,s_ctl.meas_rpm[w]);}
  s_ctl.pwm_applied[w]=motor_set_pwm_pct((wheel_id_t)w,u);
 }
}
static void guard_stall(uint32_t now)
{
 bool driving=mission_is_moving_state(s_ctl.mission.state)||s_ctl.svc.kind==SVC_MOTOR||s_ctl.svc.kind==SVC_SPEED;
 for(uint32_t w=0u;w<WHEEL_COUNT;++w){
  bool suspect=driving&&agv_absf(s_ctl.pwm_applied[w])>=STALL_PWM_PCT&&agv_absf(s_ctl.meas_rpm[w])<STALL_RPM;
  s_ctl.stall_ms[w]=suspect?s_ctl.stall_ms[w]+s_ctl.dt_us/1000u:0u;
  if(s_ctl.stall_ms[w]>=STALL_TIME_MS){s_ctl.svc.kind=SVC_NONE;mission_fault(&s_ctl.mission,MERR_STALL,now);brake_all();}
 }
}
static void capture_line_cal(uint32_t now)
{
 if(s_ctl.cal.kind==CAL_LINE_BAR){
  cal_capture_t *c=&s_ctl.cal;uint16_t dark=0u;
  for(unsigned i=0u;i<LINE_SENSOR_COUNT;i++)if(s_ctl.line.norm[i]>=s_ctl.params->line_cfg.cluster_thr)dark++;
  if(c->n==0u||dark<c->min[0])c->min[0]=dark;
  c->sum[0]+=(uint32_t)(s_ctl.line.sum*1000.0f+.5f);c->n++;
  if(c->n>=LINE_CAL_SAMPLES){
   bool good=c->min[0]>=3u;
   if(good)s_ctl.params->line_cfg.wide_sum=agv_clampf((float)c->sum[0]/(1000.0f*(float)c->n)-.15f,2.0f,4.5f);
   push_notice(CAL_LINE_BAR,good);c->kind=CAL_NONE;mission_leave(&s_ctl.mission,control_cal_ok(),now);
  }return;
 }
 cal_capture_t *c=&s_ctl.cal;if(c->kind<CAL_LINE_WHITE||c->kind>CAL_LINE_SWEEP)return;
 for(uint32_t k=0u;k<LINE_SENSOR_COUNT;++k){uint16_t r=s_ctl.line.raw[k];c->sum[k]+=r;
  if(c->n==0u||r<c->min[k])c->min[k]=r;
  if(c->n==0u||r>c->max[k])c->max[k]=r;
 }
 c->n++;uint32_t required=c->kind==CAL_LINE_SWEEP?LINE_SWEEP_TICKS:LINE_CAL_SAMPLES;if(c->n<required)return;
 line_cal_t cal=s_ctl.params->line_cal;
 for(uint32_t k=0u;k<LINE_SENSOR_COUNT;++k){
  if(c->kind==CAL_LINE_SWEEP){
   /* Kiệt sensor schematic: collector pulled to 3.3 V, emitter to GND.
    * White reflection pulls ADC down. No time-majority polarity guess. */
   cal.white[k]=c->min[k];cal.black[k]=c->max[k];
  }else{uint16_t *dst=c->kind==CAL_LINE_WHITE?cal.white:cal.black;dst[k]=(uint16_t)((c->sum[k]+c->n/2u)/c->n);}
 }
 bool ok=c->kind!=CAL_LINE_SWEEP||line_cal_valid(&cal);if(ok)s_ctl.params->line_cal=cal;
 push_notice(c->kind,ok);c->kind=CAL_NONE;mission_leave(&s_ctl.mission,control_cal_ok(),now);
}
static void fill_snapshot(uint32_t now)
{
 control_snapshot_t *s=&s_ctl.snap;s->t_ms=now;s->state=s_ctl.mission.state;s->error=s_ctl.mission.error;s->line_src=s_ctl.line_src;
 for(uint32_t k=0u;k<LINE_SENSOR_COUNT;++k){s->raw[k]=s_ctl.line.raw[k];s->norm[k]=s_ctl.line.norm[k];}
 s->line_found=s_ctl.line.found;s->e_raw_mm=s_ctl.line.err_raw_mm;s->e_meas_mm=s_ctl.target_error_mm;s->e_pd_mm=s_ctl.target_error_mm;
 s->omega_pd_rps=s_ctl.pd.omega_pd_rps;s->guide_phase=(uint8_t)s_ctl.guided.phase;
 s->guide_method=(uint8_t)s_ctl.guided.method;s->guide_valid=s_ctl.guided.valid;
 s->line_width_mm=s_ctl.guided.observed_width_mm;
 s->run_e_max_mm=s_ctl.run_e_max_mm;s->run_e_ge3_ticks=s_ctl.run_e_ge3_ticks;
 s->run_guide_unknown_ticks=s_ctl.run_guide_unknown_ticks;s->run_control_ticks=s_ctl.run_control_ticks;
 s->d_raw_mmps=s_ctl.pd.d_raw_mmps;s->d_filt_mmps=s_ctl.pd.d_filt_mmps;s->omega_ref_rps=s_ctl.pd.omega_rps;s->v_ref_mps=s_ctl.v_ref_mps;
 for(uint32_t w=0u;w<WHEEL_COUNT;++w){s->sp_rpm[w]=s_ctl.sp_rpm[w];s->meas_rpm[w]=s_ctl.meas_rpm[w];s->err_rpm[w]=s_ctl.pi[w].err_rpm;s->pwm_pct[w]=s_ctl.pwm_applied[w];s->counts[w]=s_ctl.enc[w].total_counts;}
 s->s_m=s_ctl.s_m;s->color=s_ctl.mission.color!=CARGO_COLOR_NONE?s_ctl.mission.color:s_ctl.color_res.color;
 s->present=s_ctl.color_res.present;s->loop_us=s_ctl.loop_us;s->dt_us=s_ctl.dt_us;s->overruns=s_ctl.overruns;
 s->vbat_v=control_vbat();s->battery_state=s_ctl.battery.state;
 s->station_event=s_ctl.mission.station_event;s->fork_event=s_ctl.mission.fork_event;s->end_event=s_ctl.mission.end_event;
}
void control_step(void)
{
 uint32_t c0=bsp_cycles(),now=bsp_time_ms();uint16_t raw[WHEEL_COUNT];
 uint32_t irq=bsp_irq_save(),ticks=s_ctl.tick_count;raw[0]=s_ctl.enc_latched[0];raw[1]=s_ctl.enc_latched[1];bsp_irq_restore(irq);
 uint32_t pending=ticks-s_ctl.tick_done;if(pending==0u)return;s_ctl.tick_done=ticks;
 s_ctl.dt_us=pending*CTRL_PERIOD_US;if(pending>1u)s_ctl.overruns+=pending-1u;
 sample_wheels(raw,(float)pending*CTRL_PERIOD_S);estimate_line(now);
 uint16_t bp=0u,bn=0u;bsp_adc_read_vbat_raw(&bp,&bn);
 bool was_driving=mission_is_moving_state(s_ctl.mission.state)||s_ctl.svc.kind==SVC_MOTOR||s_ctl.svc.kind==SVC_SPEED;
 bool in_run=was_driving||s_ctl.mission.state==MS_WAIT_LOAD||s_ctl.mission.state==MS_CLASSIFY;
 (void)battery_update(&s_ctl.battery,bp,bn,was_driving,pending*10u);
 if(in_run&&!control_motors_allowed()){
  s_ctl.autostart_armed=false;s_ctl.svc.kind=SVC_NONE;mission_fault(&s_ctl.mission,MERR_BATTERY,now);brake_all();
 }
 motor_switch_autostart(now);run_autostart(now);
 mission_state_t before=s_ctl.mission.state;run_mission(now);
 /* A lost observation that makes the mission brake is still an intended
  * tracking update. Exclude intentional white-end braking, not failed tracking.
  * execute_drive sees DRIVE_BRAKE here and cannot count this a second time. */
 bool terminal_white=before==MS_TO_END&&s_ctl.params->mission.end_on_white&&
                     s_ctl.line.peak<0.35f&&s_ctl.mission.error==MERR_NONE;
 if(mission_is_moving_state(before)&&s_ctl.out.drive==DRIVE_BRAKE&&!s_ctl.line.found&&!terminal_white)
  unknown_tracking_update();
 if(pending>1u&&(mission_is_moving_state(s_ctl.mission.state)||s_ctl.mission.state==MS_SERVICE)){
  mission_fault(&s_ctl.mission,MERR_OVERRUN,now);s_ctl.out.drive=DRIVE_BRAKE;s_ctl.svc.kind=SVC_NONE;
 }
 if(s_ctl.mission.state==MS_SERVICE)execute_service(now);
 else{
  s_ctl.svc.kind=SVC_NONE;if(s_ctl.mission.state==MS_CALIB)capture_line_cal(now);
  /* A mission label change is not a new physical target. Brake paths reset
   * immediately; the guide explicitly reseeds D only on source acquisition. */
  execute_drive();
 }
 guard_stall(now);uint32_t cpu=bsp_cycles_per_us();s_ctl.loop_us=cpu?(bsp_cycles()-c0)/cpu:0u;fill_snapshot(now);
}
static void capture_color_cal(const tcs_rgbc_t *s,uint32_t now)
{
 cal_capture_t *c=&s_ctl.cal;if(c->kind<CAL_COLOR_DARK||c->kind>CAL_COLOR_BLUE)return;
 c->sum[0]+=s->c;c->sum[1]+=s->r;c->sum[2]+=s->g;c->sum[3]+=s->b;c->n++;if(c->n<COLOR_CAL_SAMPLES)return;
 uint32_t idx=(uint32_t)(c->kind-CAL_COLOR_DARK);tcs_rgbc_t *r=&s_ctl.params->color_cal.ref[idx];
 r->c=(uint16_t)(c->sum[0]/c->n);r->r=(uint16_t)(c->sum[1]/c->n);r->g=(uint16_t)(c->sum[2]/c->n);r->b=(uint16_t)(c->sum[3]/c->n);
 s_ctl.params->color_cal.valid_mask|=(uint8_t)(1u<<idx);push_notice(c->kind,true);c->kind=CAL_NONE;mission_leave(&s_ctl.mission,control_cal_ok(),now);
}
static void color_sensor_fault(uint32_t now)
{
 s_ctl.color_sensor_ok=false;s_ctl.autostart_armed=false;
 bool color_cal=s_ctl.mission.state==MS_CALIB&&s_ctl.cal.kind>=CAL_COLOR_DARK&&s_ctl.cal.kind<=CAL_COLOR_BLUE;
 if(color_cal){push_notice(s_ctl.cal.kind,false);s_ctl.cal.kind=CAL_NONE;}
 if(color_cal||mission_is_moving_state(s_ctl.mission.state)||s_ctl.mission.state==MS_WAIT_LOAD||s_ctl.mission.state==MS_CLASSIFY){
  mission_fault(&s_ctl.mission,MERR_SENSOR,now);brake_all();
 }
}
void control_background(void)
{
 uint32_t now=bsp_time_ms();if(!s_ctl.color_sensor_initialized)return;
 uint32_t integ=((uint32_t)s_ctl.params->tcs_integ_steps*24u+9u)/10u;
 uint32_t period=integ>COLOR_POLL_PERIOD_MS?integ:COLOR_POLL_PERIOD_MS;
 uint32_t stale=4u*period+100u;if(stale<1000u)stale=1000u;
 if(now-s_ctl.color_last_ms>stale)color_sensor_fault(now);
 if((int32_t)(now-s_ctl.color_next_ms)<0)return;
 s_ctl.color_next_ms=now+period;
 bool fresh=false;
 if(!tcs_poll(&s_ctl.color_raw,&fresh)){
  s_ctl.i2c_errors++;s_ctl.i2c_errors_total++;bsp_i2c_recover();
  if(s_ctl.i2c_errors>=I2C_ERRORS_FAULT)color_sensor_fault(now);
  return;
 }
 s_ctl.i2c_errors=0u;if(!fresh)return;s_ctl.color_last_ms=now;s_ctl.color_sensor_ok=true;s_ctl.color_fresh_total++;
 capture_color_cal(&s_ctl.color_raw,now);
 if(color_cal_valid(&s_ctl.params->color_cal)){
  s_ctl.color_res=color_classify(&s_ctl.params->color_cal,&s_ctl.params->color_cfg,&s_ctl.color_raw);
  if(s_ctl.mission.state==MS_CLASSIFY){
   if(!s_ctl.color_res.present)color_vote_reset(&s_ctl.vote);
   else(void)color_vote_feed(&s_ctl.vote,&s_ctl.params->color_cfg,&s_ctl.color_res);
  }
 }
}
const control_snapshot_t *control_snapshot(void){return &s_ctl.snap;}
mission_t *control_mission(void){return &s_ctl.mission;}
const color_result_t *control_color_result(void){return &s_ctl.color_res;}
const tcs_rgbc_t *control_color_raw(void){return &s_ctl.color_raw;}
void control_color_diag(uint32_t *errors,uint32_t *fresh){*errors=s_ctl.i2c_errors_total;*fresh=s_ctl.color_fresh_total;}
bool control_cmd_start(void)
{
 s_ctl.autostart_armed=false;if(!control_motors_allowed()||s_ctl.battery.state!=BATT_OK||!control_cal_ok()||!s_ctl.line.found||s_ctl.color_fresh_total==0u)return false;
 if(!mission_cmd_start_with_speed(&s_ctl.mission,bsp_time_ms(),s_ctl.params->v_ref_mps))return false;
 s_ctl.s_m=0.0f;for(uint32_t w=0u;w<WHEEL_COUNT;++w)s_ctl.enc[w].total_counts=0;
 color_vote_reset(&s_ctl.vote);reset_drive();reset_guide();reset_pd_run();return true;
}
void control_cmd_stop(void)
{s_ctl.autostart_armed=false;s_ctl.svc.kind=SVC_NONE;s_ctl.cal.kind=CAL_NONE;mission_cmd_stop(&s_ctl.mission,bsp_time_ms());brake_all();reset_guide();}
bool control_cmd_reset(void)
{s_ctl.autostart_armed=false;if(!mission_cmd_reset(&s_ctl.mission,control_cal_ok(),bsp_time_ms()))return false;brake_all();reset_guide();return true;}
bool control_cmd_calibrate(cal_kind_t kind)
{
 s_ctl.autostart_armed=false;
 if(kind==CAL_NONE||kind>CAL_LINE_BAR)return false;
 if(kind>=CAL_COLOR_DARK&&kind<=CAL_COLOR_BLUE&&!s_ctl.color_sensor_ok)return false;
 if(kind==CAL_LINE_BAR&&!line_cal_valid(&s_ctl.params->line_cal))return false;
 if(!mission_enter(&s_ctl.mission,MS_CALIB,bsp_time_ms()))return false;
 memset(&s_ctl.cal,0,sizeof(s_ctl.cal));s_ctl.cal.kind=kind;brake_all();return true;
}
bool control_cmd_service(service_kind_t kind,uint8_t mask,float value,uint32_t ms)
{
 s_ctl.autostart_armed=false;bool timed=kind==SVC_MOTOR||kind==SVC_SPEED;
 if(!isfinite(value)||(!timed&&kind!=SVC_ENC))return false;
 if(timed&&!control_motors_allowed())return false;
 if(timed&&(ms==0u||ms>MOTOR_TEST_MAX_MS||(mask&(WHEEL_MASK_LEFT|WHEEL_MASK_RIGHT))==0u))return false;
 if(kind==SVC_MOTOR&&agv_absf(value)>motor_limit_pct())return false;
 if(kind==SVC_SPEED&&agv_absf(value)>MOTOR_RATED_RPM)return false;
 uint32_t now=bsp_time_ms();if(!mission_enter(&s_ctl.mission,MS_SERVICE,now))return false;
 reset_drive();s_ctl.svc=(service_t){kind,mask,value,now+ms};return true;
}
