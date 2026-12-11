#include "drivers/line_sensor.h"
#include <string.h>
#include <math.h>
#include "common/agv_math.h"
void line_cfg_default(line_cfg_t *c)
{
 c->order=LINE_ORDER_DEFAULT;c->sum_min=LINE_SUM_MIN_DEFAULT;
 c->cluster_thr=LINE_CLUSTER_THR_DEFAULT;c->wide_sum=LINE_WIDE_SUM_DEFAULT;
 for(uint32_t k=0u;k<LINE_LUT_POINTS;++k)c->lut_true_mm[k]=-LINE_LUT_HALF_RANGE_MM+(float)k*LINE_LUT_STEP_MM;
}
void line_cal_default(line_cal_t *c){memset(c,0,sizeof(*c));}
bool line_cal_valid(const line_cal_t *c)
{
 for(uint32_t k=0u;k<LINE_SENSOR_COUNT;++k){int32_t span=(int32_t)c->white[k]-(int32_t)c->black[k];
  if(span<0)span=-span;
  if(span<(int32_t)LINE_CAL_MIN_SPAN_COUNTS||c->white[k]>4095u||c->black[k]>4095u)return false;
 }return true;
}
float line_sensor_x_mm(uint32_t k,int8_t order)
{return((float)k-2.0f)*LINE_SENSOR_PITCH_MM*(order<0?-1.0f:1.0f);}
float line_lut_apply(const float lut[LINE_LUT_POINTS],float e)
{
 if(!isfinite(e))return 0.0f;
 float pos=(e+LINE_LUT_HALF_RANGE_MM)/LINE_LUT_STEP_MM;
 if(pos<=0.0f)return lut[0]+e+LINE_LUT_HALF_RANGE_MM;
 if(pos>=(float)(LINE_LUT_POINTS-1u))return lut[LINE_LUT_POINTS-1u]+e-LINE_LUT_HALF_RANGE_MM;
 uint32_t k=(uint32_t)pos;return lut[k]+(pos-(float)k)*(lut[k+1u]-lut[k]);
}
static float centroid(const float n[LINE_SENSOR_COUNT],uint32_t first,uint32_t last)
{
 float sw=0.0f,swx=0.0f;for(uint32_t k=first;k<=last;++k){sw+=n[k];swx+=((float)k-2.0f)*LINE_SENSOR_PITCH_MM*n[k];}
 return sw>0.000001f?swx/sw:0.0f;
}
void line_process(const uint16_t raw[LINE_SENSOR_COUNT],const line_cal_t *cal,
 const line_cfg_t *cfg,line_mode_t mode,const line_edge_bias_t *unused,line_meas_t *out)
{
 (void)unused;float n[LINE_SENSOR_COUNT];memset(out,0,sizeof(*out));out->mode_used=mode;
 for(uint32_t k=0u;k<LINE_SENSOR_COUNT;++k){
  out->raw[k]=raw[k];float span=(float)cal->white[k]-(float)cal->black[k];
  out->norm[k]=agv_absf(span)>=(float)LINE_CAL_MIN_SPAN_COUNTS?agv_clampf(((float)cal->white[k]-(float)raw[k])/span,0.0f,1.0f):0.0f;
  out->sum+=out->norm[k];if(out->norm[k]>out->peak)out->peak=out->norm[k];
  n[cfg->order<0?LINE_SENSOR_COUNT-1u-k:k]=out->norm[k];
 }
 out->found=line_cal_valid(cal)&&out->sum>=cfg->sum_min;out->wide=out->sum>=cfg->wide_sum;
 uint32_t first[LINE_SENSOR_COUNT],last[LINE_SENSOR_COUNT],nc=0u;bool inside=false;
 for(uint32_t k=0u;k<LINE_SENSOR_COUNT;++k){bool dark=n[k]>=cfg->cluster_thr;
  if(dark&&!inside){first[nc]=k;inside=true;}
  if(inside&&(!dark||k==LINE_SENSOR_COUNT-1u)){last[nc]=dark?k:k-1u;nc++;inside=false;}
 }
 out->clusters=(uint8_t)nc;out->err_raw_mm=centroid(n,0u,LINE_SENSOR_COUNT-1u);
 out->err_full_mm=line_lut_apply(cfg->lut_true_mm,out->err_raw_mm);out->err_mm=out->err_full_mm;
 if(mode!=LINE_MODE_FULL){
  if(nc==0u){out->found=false;return;}
  uint32_t c=mode==LINE_MODE_LEFT?0u:nc-1u;
  out->err_mm=line_lut_apply(cfg->lut_true_mm,centroid(n,first[c],last[c]));
  out->ambiguous=nc==1u&&out->wide;
 }
}
