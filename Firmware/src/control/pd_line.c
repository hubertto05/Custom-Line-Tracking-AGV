#include "control/pd_line.h"
#include "common/agv_math.h"
#include <math.h>
void pd_line_init(pd_line_t *p,const pd_line_cfg_t *c){p->cfg=*c;pd_line_reset(p);}
void pd_line_reset(pd_line_t *p){p->e_prev_mm=0.0f;p->d_raw_mmps=0.0f;p->d_filt_mmps=0.0f;p->omega_pd_rps=0.0f;p->omega_rps=0.0f;p->primed=false;}
void pd_line_reseed(pd_line_t *p,float e)
{
 if(!isfinite(e)){pd_line_reset(p);return;}
 p->e_prev_mm=e;p->d_raw_mmps=0.0f;p->d_filt_mmps=0.0f;p->primed=true;
}
static float slew_omega(float previous,float target,float rate,float ts)
{
 if(rate<=0.0f)return target;
 float braking=4.0f*rate;
 if(previous*target<0.0f){
  float to_zero=agv_absf(previous)/braking;
  if(to_zero>=ts)return previous+(previous>0.0f?-1.0f:1.0f)*braking*ts;
  /* Complete braking before building angular speed in the new direction. */
  float growth=rate*(ts-to_zero);
  return agv_clampf(target,-growth,growth);
 }
 float delta=(agv_absf(target)<agv_absf(previous)?braking:rate)*ts;
 return agv_clampf(target,previous-delta,previous+delta);
}
float pd_line_step(pd_line_t *p,float e)
{
 if(!isfinite(e)||!isfinite(p->cfg.ts_s)||p->cfg.ts_s<=0.0f||
    !isfinite(p->cfg.omega_slew_rps2)||p->cfg.omega_slew_rps2<0.0f){pd_line_reset(p);return 0.0f;}
 if(!p->primed){p->e_prev_mm=e;p->primed=true;}
 p->d_raw_mmps=(e-p->e_prev_mm)/p->cfg.ts_s;
 float alpha=p->cfg.d_filter?p->cfg.ts_s/(p->cfg.d_tau_s+p->cfg.ts_s):1.0f;
 p->d_filt_mmps+=alpha*(p->d_raw_mmps-p->d_filt_mmps);p->e_prev_mm=e;
 /* Explicit coordinate conversion, rather than a negative tuning gain. */
 p->omega_pd_rps=-(p->cfg.kp_rps_per_mm*e+p->cfg.kd_rps_per_mmps*p->d_filt_mmps);
 float target=agv_clampf(p->omega_pd_rps,-p->cfg.omega_limit_rps,p->cfg.omega_limit_rps);
 p->omega_rps=agv_clampf(slew_omega(p->omega_rps,target,p->cfg.omega_slew_rps2,p->cfg.ts_s),-p->cfg.omega_limit_rps,p->cfg.omega_limit_rps);return p->omega_rps;
}
