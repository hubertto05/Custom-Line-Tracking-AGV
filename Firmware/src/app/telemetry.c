#include "app/telemetry.h"
#include "app/app_config.h"
#include "app/control_loop.h"
#include "bsp/bsp_uart.h"
#include "common/fmt.h"
#define TELEM_LINE_MAX 640u
static struct {uint8_t rate,phase;telem_profile_t profile;uint32_t autostart_s;} tm;
static const char hdr_full[]="#H,F,t_ms,state,err,line_src,raw1,raw2,raw3,raw4,raw5,n1_e3,n2_e3,n3_e3,n4_e3,n5_e3,e_raw_cmm,e_meas_cmm,e_pd_cmm,d_raw_cmmps,d_filt_cmmps,vref_mmps,omega_mradps,sp_l_drpm,sp_r_drpm,meas_l_drpm,meas_r_drpm,err_l_drpm,err_r_drpm,pwm_l_dpct,pwm_r_dpct,cnt_l,cnt_r,s_mm,color,present,found,station,fork,end,dt_us,loop_us,overruns,tx_drop,rx_overflow,omega_pd_mradps,guide_phase,guide_method,guide_valid,line_width_cmm,run_e_max_cmm,run_e_ge3_ticks,run_guide_unknown_ticks,run_control_ticks,vbat_mv,batt";
_Static_assert(sizeof(hdr_full)+2u<=TELEM_LINE_MAX,"FULL header exceeds transmit buffer");
static const char *const hdr_speed="#H,S,t_ms,state,sp_l_drpm,sp_r_drpm,meas_l_drpm,meas_r_drpm,err_l_drpm,err_r_drpm,pwm_l_dpct,pwm_r_dpct,cnt_l,cnt_r,dt_us";
static const char *const hdr_line="#H,L,t_ms,state,raw1,raw2,raw3,raw4,raw5,n1_e3,n2_e3,n3_e3,n4_e3,n5_e3,e_raw_cmm,e_meas_cmm,e_pd_cmm,d_raw_cmmps,d_filt_cmmps,found,omega_mradps,station,fork,end";
void telemetry_send_line(const char *line){char b[TELEM_LINE_MAX];fmt_t f;fmt_init(&f,b,sizeof(b));fmt_str(&f,line);fmt_str(&f,"\r\n");(void)bsp_uart_write(b,fmt_end(&f));}
void telemetry_configure(uint8_t hz,telem_profile_t p){tm.rate=hz>TELEMETRY_MAX_HZ?TELEMETRY_MAX_HZ:hz;tm.phase=0;tm.profile=p;}
void telemetry_init(uint8_t hz){telemetry_configure(hz,TELEM_FULL);}
uint8_t telemetry_rate_hz(void){return tm.rate;}
telem_profile_t telemetry_profile(void){return tm.profile;}
void telemetry_print_header(void){telemetry_send_line(tm.profile==TELEM_SPEED?hdr_speed:tm.profile==TELEM_LINE?hdr_line:hdr_full);}
static void sep(fmt_t *f){fmt_char(f,',');}
static void num(fmt_t *f,uint32_t v){sep(f);fmt_u32(f,v);}
static void val(fmt_t *f,float v,float scale){sep(f);fmt_scaled(f,v,scale);}
static void pair(fmt_t *f,const float v[WHEEL_COUNT],float scale){val(f,v[WHEEL_LEFT],scale);val(f,v[WHEEL_RIGHT],scale);}
static void lineblock(fmt_t *f,const control_snapshot_t *s){
 for(unsigned i=0;i<LINE_SENSOR_COUNT;i++)num(f,s->raw[i]);
 for(unsigned i=0;i<LINE_SENSOR_COUNT;i++)val(f,s->norm[i],1000);
 val(f,s->e_raw_mm,100);val(f,s->e_meas_mm,100);val(f,s->e_pd_mm,100);val(f,s->d_raw_mmps,100);val(f,s->d_filt_mmps,100);
}
static void events(fmt_t *f,const control_snapshot_t *s){num(f,s->station_event);num(f,s->fork_event);num(f,s->end_event);}
void telemetry_after_step(void){
 if(!tm.rate){
  return;
 }
 tm.phase=(uint8_t)(tm.phase+tm.rate);
 if(tm.phase<CTRL_RATE_HZ){
  return;
 }
 tm.phase=(uint8_t)(tm.phase-CTRL_RATE_HZ);
 const control_snapshot_t *s=control_snapshot();char b[TELEM_LINE_MAX];fmt_t f;fmt_init(&f,b,sizeof(b));
 fmt_str(&f,tm.profile==TELEM_SPEED?"S,":tm.profile==TELEM_LINE?"L,":"F,");fmt_u32(&f,s->t_ms);num(&f,s->state);
 if(tm.profile==TELEM_SPEED){pair(&f,s->sp_rpm,10);pair(&f,s->meas_rpm,10);pair(&f,s->err_rpm,10);pair(&f,s->pwm_pct,10);sep(&f);fmt_i32(&f,s->counts[WHEEL_LEFT]);sep(&f);fmt_i32(&f,s->counts[WHEEL_RIGHT]);num(&f,s->dt_us);}
 else if(tm.profile==TELEM_LINE){lineblock(&f,s);num(&f,s->line_found);val(&f,s->omega_ref_rps,1000);events(&f,s);}
 else {num(&f,s->error);num(&f,s->line_src);lineblock(&f,s);val(&f,s->v_ref_mps,1000);val(&f,s->omega_ref_rps,1000);pair(&f,s->sp_rpm,10);pair(&f,s->meas_rpm,10);pair(&f,s->err_rpm,10);pair(&f,s->pwm_pct,10);sep(&f);fmt_i32(&f,s->counts[WHEEL_LEFT]);sep(&f);fmt_i32(&f,s->counts[WHEEL_RIGHT]);val(&f,s->s_m,1000);num(&f,s->color);num(&f,s->present);num(&f,s->line_found);events(&f,s);num(&f,s->dt_us);num(&f,s->loop_us);num(&f,s->overruns);num(&f,bsp_uart_tx_dropped());num(&f,bsp_uart_rx_overflows());val(&f,s->omega_pd_rps,1000);num(&f,s->guide_phase);num(&f,s->guide_method);num(&f,s->guide_valid);val(&f,s->line_width_mm,100);val(&f,s->run_e_max_mm,100);num(&f,s->run_e_ge3_ticks);num(&f,s->run_guide_unknown_ticks);num(&f,s->run_control_ticks);val(&f,s->vbat_v,1000);num(&f,s->battery_state);}
 fmt_str(&f,"\r\n");(void)bsp_uart_write(b,fmt_end(&f));
}
static const char *event_name(mission_event_type_t e){switch(e){case MEVT_STATE:return "STATE";case MEVT_LOAD_BAR:return "LOAD_BAR";case MEVT_SPLIT:return "FORK";case MEVT_MERGE:return "BRANCH_ENTERED";case MEVT_LINE_END:return "END";case MEVT_COLOR:return "COLOR";case MEVT_START:return "START";default:return "?";}}
static const char *cal_name(cal_kind_t k){static const char *const n[]={"NONE","LINE_WHITE","LINE_BLACK","LINE_SWEEP","COLOR_DARK","COLOR_EMPTY","COLOR_RED","COLOR_BLUE","LINE_BAR"};return (unsigned)k<sizeof(n)/sizeof(n[0])?n[k]:"?";}
void telemetry_service(void){
 char b[TELEM_LINE_MAX];fmt_t f;mission_event_t e;mission_t *m=control_mission();
 /* Queue capacity bounds this loop even with an unread UART. Writes drop whole lines. */
 for(unsigned budget=0;budget<MISSION_EVENT_QUEUE&&mission_pop_event(m,&e);budget++){
 fmt_init(&f,b,sizeof(b));fmt_str(&f,"#EVT,");fmt_u32(&f,control_snapshot()->t_ms);sep(&f);fmt_str(&f,event_name(e.type));sep(&f);
 if(e.type==MEVT_STATE){fmt_str(&f,mission_state_name((mission_state_t)e.value));if(e.value==MS_ERROR){sep(&f);fmt_str(&f,mission_error_name(m->error));}}
 else {fmt_i32(&f,e.value);sep(&f);fmt_i32(&f,e.value_mm);}fmt_end(&f);telemetry_send_line(b);}
 uint32_t left=control_autostart_seconds_left(control_snapshot()->t_ms);if(left!=tm.autostart_s){tm.autostart_s=left;if(left){fmt_init(&f,b,sizeof(b));fmt_str(&f,"#AUTOSTART seconds=");fmt_u32(&f,left);fmt_end(&f);telemetry_send_line(b);}}
 if(control_pop_autostart_no_line())telemetry_send_line("#AUTOSTART cancelled: line not detected");
 control_notice_t n;for(unsigned budget=0;budget<8&&control_pop_notice(&n);budget++){fmt_init(&f,b,sizeof(b));fmt_str(&f,"#CAL,");fmt_str(&f,cal_name(n.kind));fmt_str(&f,n.ok?",DONE; SAVE to keep":",FAILED; check calibration/sensor");fmt_end(&f);telemetry_send_line(b);}
}
