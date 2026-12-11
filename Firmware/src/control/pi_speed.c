#include "control/pi_speed.h"
#include "common/agv_math.h"
#include <math.h>
void pi_speed_init(pi_speed_t *p,const pi_speed_cfg_t *c){p->cfg=*c;pi_speed_reset(p);}
void pi_speed_reset(pi_speed_t *p){p->integ_pct=0.0f;p->u_pct=0.0f;p->err_rpm=0.0f;p->saturated=false;}
void pi_speed_set_limit(pi_speed_t *p,float lim){p->cfg.limit_pct=isfinite(lim)?agv_absf(lim):0.0f;}
float pi_speed_step(pi_speed_t *p,float sp,float measured)
{
 if(!isfinite(sp)||!isfinite(measured)||!isfinite(p->cfg.kp)||!isfinite(p->cfg.ki)||!isfinite(p->cfg.ts_s)||!isfinite(p->cfg.limit_pct)||p->cfg.ts_s<=0.0f||p->cfg.limit_pct<=0.0f||p->cfg.kp<0.0f||p->cfg.ki<0.0f){pi_speed_reset(p);return 0.0f;}
 float lim=p->cfg.limit_pct,e=sp-measured;
 float inew=p->integ_pct+p->cfg.ki*p->cfg.ts_s*e;
 float v=p->cfg.kp*e+inew,u=agv_clampf(v,-lim,lim);p->saturated=u!=v;
 if(p->cfg.aw_mode==PI_AW_BACKCALC){float kt=p->cfg.kp>0.0f?p->cfg.ki/p->cfg.kp:0.0f;p->integ_pct=inew+kt*p->cfg.ts_s*(u-v);}
 else if(!(p->saturated&&v*e>0.0f))p->integ_pct=inew;
 p->integ_pct=agv_clampf(p->integ_pct,-lim,lim);p->u_pct=u;p->err_rpm=e;return u;
}
