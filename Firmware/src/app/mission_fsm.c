#include "app/mission_fsm.h"
#include "app/app_config.h"
#include <string.h>
#include <math.h>
#define BRANCH_CAPTURE_TIMEOUT_MS 2000u
void mission_cfg_default(mission_cfg_t *c)
{
 memset(c,0,sizeof(*c)); c->load_debounce_ticks=3u;c->clear_debounce_ticks=5u;
 c->fork_debounce_ticks=3u;c->end_debounce_ticks=3u;c->load_settle_ms=1500u;
 c->line_loss_ms=100u;c->run_timeout_ms=120000u;c->red_left=true;c->end_on_white=true;
}
/* Default used by standalone mission callers; runtime supplies v_ref_mps. */
float mission_run_speed(const mission_cfg_t *c) { (void)c;return V_REF_DEFAULT_MPS; }
static float mission_speed(float v)
{return isfinite(v)&&v>=V_REF_MIN_MPS&&v<=V_REF_MAX_MPS?v:V_REF_DEFAULT_MPS;}
static void event(mission_t *m,mission_event_type_t t,int32_t value,float s)
{
 uint8_t n=(uint8_t)((m->ev_head+1u)%MISSION_EVENT_QUEUE);
 if(n==m->ev_tail)m->ev_tail=(uint8_t)((m->ev_tail+1u)%MISSION_EVENT_QUEUE);
 m->events[m->ev_head]=(mission_event_t){t,value,(int32_t)(s*1000.0f)};m->ev_head=n;
}
bool mission_pop_event(mission_t *m,mission_event_t *ev)
{
 if(m->ev_head==m->ev_tail)return false;
 *ev=m->events[m->ev_tail];m->ev_tail=(uint8_t)((m->ev_tail+1u)%MISSION_EVENT_QUEUE);return true;
}
static void enter(mission_t *m,mission_state_t s,uint32_t now)
{ if(m->state!=s){m->state=s;m->t_enter_ms=now;event(m,MEVT_STATE,(int32_t)s,0.0f);} }
void mission_init(mission_t *m,const mission_cfg_t *c,bool calibrated,uint32_t now)
{ memset(m,0,sizeof(*m));m->cfg=*c;m->state=MS_INIT;enter(m,calibrated?MS_READY:MS_IDLE,now); }
bool mission_is_configurable(const mission_t *m)
{return m->state==MS_IDLE||m->state==MS_READY||m->state==MS_STOP||m->state==MS_DONE;}
bool mission_is_moving_state(mission_state_t s)
{return s==MS_TO_LOAD||s==MS_TO_FORK||s==MS_BRANCH||s==MS_TO_END;}
bool mission_cmd_start(mission_t *m,uint32_t now)
{return mission_cmd_start_with_speed(m,now,V_REF_DEFAULT_MPS);}
bool mission_cmd_start_with_speed(mission_t *m,uint32_t now,float v_ref_mps)
{
 if(m->state!=MS_READY&&m->state!=MS_DONE)return false;
 /* Only valid START clears run data. Calibration is never cleared here. */
 m->error=MERR_NONE;m->color=CARGO_COLOR_NONE;m->bar_ticks=0u;m->clear_ticks=0u;
 m->fork_ticks=0u;m->end_low_ticks=0u;m->merge_ticks=0u;m->station_cleared=false;
 m->present_timing=false;m->lost_timing=false;m->station_event=false;m->fork_event=false;m->end_event=false;
 m->t_run_ms=now;event(m,MEVT_START,1,mission_speed(v_ref_mps));enter(m,MS_TO_LOAD,now);return true;
}
void mission_cmd_stop(mission_t *m,uint32_t now){if(m->state!=MS_ERROR)enter(m,MS_STOP,now);}
bool mission_cmd_reset(mission_t *m,bool calibrated,uint32_t now)
{
 if(!mission_is_configurable(m)&&m->state!=MS_ERROR)return false;
 /* RESET acknowledges a fault; retains preceding run diagnostics until START. */
 m->error=MERR_NONE;enter(m,calibrated?MS_READY:MS_IDLE,now);return true;
}
bool mission_enter(mission_t *m,mission_state_t s,uint32_t now)
{
 if(!mission_is_configurable(m)||(s!=MS_SERVICE&&s!=MS_CALIB))return false;
 enter(m,s,now);return true;
}
void mission_leave(mission_t *m,bool calibrated,uint32_t now)
{if(m->state==MS_SERVICE||m->state==MS_CALIB)enter(m,calibrated?MS_READY:MS_IDLE,now);}
void mission_fault(mission_t *m,mission_error_t e,uint32_t now)
{if(m->state!=MS_ERROR){m->error=e;enter(m,MS_ERROR,now);}}
static line_mode_t branch(const mission_t *m)
{
 bool left=(m->color==CARGO_COLOR_RED)?m->cfg.red_left:!m->cfg.red_left;
 return left?LINE_MODE_LEFT:LINE_MODE_RIGHT;
}
static bool consecutive(bool condition,uint8_t *count,uint8_t required)
{
 if(!condition)*count=0u;else if(*count<255u)(*count)++;
 return *count>=((required==0u)?1u:required);
}
static void track(const mission_in_t *i,mission_out_t *o)
{o->drive=DRIVE_TRACK;o->v_target_mps=mission_speed(i->v_ref_mps);}
static bool centered_guide(const mission_in_t *i)
{return i->guide_valid&&i->guide_aligned&&i->line_clusters==1u&&!i->line_wide&&fabsf(i->guide_error_mm)<=3.0f;}
void mission_step(mission_t *m,const mission_in_t *i,mission_out_t *o)
{
 uint32_t now=i->now_ms;*o=(mission_out_t){DRIVE_BRAKE,0.0f,LINE_MODE_FULL,false};
 if(mission_is_moving_state(m->state)){
  if(!i->cal_ok){mission_fault(m,MERR_SENSOR,now);return;}
  if(now-m->t_enter_ms>=m->cfg.run_timeout_ms){mission_fault(m,MERR_RUN_TIMEOUT,now);return;}
  /* Brake on first lost sample. The grace time only decides the fault. */
  if(!i->line_found&&!(m->state==MS_TO_END&&m->cfg.end_on_white&&i->line_peak<0.35f)){
   m->bar_ticks=0u;m->fork_ticks=0u;m->merge_ticks=0u;m->clear_ticks=0u;m->end_low_ticks=0u;
   if(!m->lost_timing){m->lost_timing=true;m->t_lost_ms=now;}
   if(now-m->t_lost_ms>=m->cfg.line_loss_ms)mission_fault(m,MERR_LINE_LOST,now);
   return;
  }
  m->lost_timing=false;
 }
 switch(m->state){
 case MS_INIT:enter(m,i->cal_ok?MS_READY:MS_IDLE,now);break;
 case MS_IDLE:if(i->cal_ok)enter(m,MS_READY,now);break;
 case MS_READY:if(!i->cal_ok)enter(m,MS_IDLE,now);break;
 case MS_TO_LOAD:
  if(consecutive(i->line_transverse,&m->bar_ticks,m->cfg.load_debounce_ticks)){
   m->station_event=true;event(m,MEVT_LOAD_BAR,1,i->s_m);m->present_timing=false;
   o->reset_color_vote=true;enter(m,MS_WAIT_LOAD,now);
  }else track(i,o);
  break;
 case MS_WAIT_LOAD:
  if(!i->cargo_present)m->present_timing=false;
  else if(!m->present_timing){m->present_timing=true;m->t_present_ms=now;}
   else if(now-m->t_present_ms>=m->cfg.load_settle_ms){o->reset_color_vote=true;enter(m,MS_CLASSIFY,now);}
   break;
 case MS_CLASSIFY:
  if(!i->cargo_present){o->reset_color_vote=true;m->present_timing=false;enter(m,MS_WAIT_LOAD,now);}
  else if(i->cargo_color==CARGO_COLOR_RED||i->cargo_color==CARGO_COLOR_BLUE){
   m->color=i->cargo_color;event(m,MEVT_COLOR,(int32_t)m->color,i->s_m);enter(m,MS_TO_FORK,now);
  }break;
 case MS_TO_FORK:
  track(i,o);
  if(m->station_cleared&&((i->line_clusters>=2u&&!i->line_transverse)||
     (i->guide_enabled&&i->guide_valid&&i->early_split_hint)))o->line_mode=branch(m);
  if(!m->station_cleared){
   if(consecutive(!i->line_wide&&i->line_clusters==1u,&m->clear_ticks,m->cfg.clear_debounce_ticks))m->station_cleared=true;
   m->fork_ticks=0u;
  }else if((i->guide_enabled&&i->guide_valid&&i->early_split_hint)||
     consecutive(i->line_clusters>=2u&&!i->line_transverse&&(!i->guide_enabled||i->guide_valid),&m->fork_ticks,m->cfg.fork_debounce_ticks)){
   m->fork_event=true;event(m,MEVT_SPLIT,i->line_clusters,i->s_m);m->merge_ticks=0u;
   enter(m,MS_BRANCH,now);o->line_mode=branch(m);
  }break;
 case MS_BRANCH:
  if(i->guide_enabled&&now-m->t_enter_ms>=BRANCH_CAPTURE_TIMEOUT_MS&&!centered_guide(i)){
   mission_fault(m,MERR_LINE_LOST,now);break;
  }
  track(i,o);o->line_mode=branch(m);
  if(i->guide_enabled?centered_guide(i):
     consecutive(i->line_clusters==1u&&!i->line_wide,&m->merge_ticks,m->cfg.clear_debounce_ticks)){
   event(m,MEVT_MERGE,1,i->s_m);enter(m,MS_TO_END,now);o->line_mode=LINE_MODE_FULL;
  }break;
 case MS_TO_END:
  if(m->cfg.end_on_white){
   if(consecutive(!i->line_found&&i->line_peak<0.35f,&m->end_low_ticks,m->cfg.end_debounce_ticks)){
    m->end_event=true;event(m,MEVT_LINE_END,1,i->s_m);enter(m,MS_DONE,now);
   }else if(i->line_found)track(i,o);
  }else if(consecutive(i->line_transverse,&m->end_low_ticks,m->cfg.end_debounce_ticks)){
   m->end_event=true;event(m,MEVT_LINE_END,2,i->s_m);enter(m,MS_DONE,now);
   }else track(i,o);
   break;
 case MS_CALIB:case MS_SERVICE:case MS_DONE:case MS_STOP:case MS_ERROR:break;
 default:mission_fault(m,MERR_SENSOR,now);break;
 }
}
const char *mission_state_name(mission_state_t s)
{
 static const char *const n[]={"INIT","IDLE","CALIB","READY","TO_LOAD","WAIT_LOAD","CLASSIFY","TO_FORK","BRANCH","TO_END","DONE","STOP","ERROR","SERVICE"};
  return((unsigned)s<MS_COUNT)?n[s]:"INVALID";
}
const char *mission_error_name(mission_error_t e)
{
 static const char *const n[]={"NONE","LINE_LOST","RUN_TIMEOUT","STALL","OVERRUN","SENSOR","BATTERY"};
  return((unsigned)e<MERR_COUNT)?n[e]:"INVALID";
}
