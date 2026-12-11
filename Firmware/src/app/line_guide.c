#include "app/line_guide.h"
#include <math.h>
#include <string.h>
#define GUIDE_CUE_MS 30u
#define GUIDE_HOLD_MS 80u
#define GUIDE_ALIGN_MS 100u
#define GUIDE_CAPTURE_MIN_MS 100u
#define GUIDE_NORMAL_MIN_SAMPLES 5u
typedef struct {uint8_t first,last;float left,right;bool left_ok,right_ok;} guide_cluster_t;
typedef struct {float n[LINE_SENSOR_COUNT];guide_cluster_t c[LINE_SENSOR_COUNT];uint8_t count;float width;bool outer_ok;} guide_geometry_t;
static float sensor_x(unsigned i){return ((float)i-2.0f)*LINE_SENSOR_PITCH_MM;}
static float crossing(float x,float a,float b,float threshold)
{return x+LINE_SENSOR_PITCH_MM*(threshold-a)/(b-a);}
static bool geometry(const line_cfg_t *cfg,const line_meas_t *m,guide_geometry_t *geo)
{
 memset(geo,0,sizeof(*geo));
 if(!isfinite(cfg->cluster_thr)||cfg->cluster_thr<=0.0f||cfg->cluster_thr>=1.0f)return false;
 for(unsigned i=0u;i<LINE_SENSOR_COUNT;i++){
  float n=m->norm[cfg->order<0?LINE_SENSOR_COUNT-1u-i:i];
  if(!isfinite(n)||n<0.0f||n>1.0f)return false;
  geo->n[i]=n;
 }
 unsigned i=0u;
 while(i<LINE_SENSOR_COUNT){
  if(geo->n[i]<cfg->cluster_thr){i++;continue;}
  unsigned last=i;while(last+1u<LINE_SENSOR_COUNT&&geo->n[last+1u]>=cfg->cluster_thr)last++;
  guide_cluster_t *c=&geo->c[geo->count++];c->first=(uint8_t)i;c->last=(uint8_t)last;
  c->left_ok=i>0u;c->right_ok=last+1u<LINE_SENSOR_COUNT;
  if(c->left_ok)c->left=crossing(sensor_x(i-1u),geo->n[i-1u],geo->n[i],cfg->cluster_thr);
  if(c->right_ok)c->right=crossing(sensor_x(last),geo->n[last],geo->n[last+1u],cfg->cluster_thr);
  i=last+1u;
 }
 if(geo->count>0u){
  const guide_cluster_t *first=&geo->c[0],*last=&geo->c[geo->count-1u];
  geo->outer_ok=first->left_ok&&last->right_ok;
  if(geo->outer_ok)geo->width=last->right-first->left;
 }
 return true;
}
static void measured(line_guide_t *g,line_guide_out_t *o,float e,line_guide_method_t method,uint32_t now)
{o->error_mm=e;o->method=method;o->valid=true;g->last_target_mm=e;g->last_valid_ms=now;g->have_target=true;}
static void unavailable(line_guide_t *g,line_guide_out_t *o,uint32_t now)
{
 g->aligned_timing=false;o->valid=false;
 if(g->have_target&&now-g->last_valid_ms<=GUIDE_HOLD_MS){o->error_mm=g->last_target_mm;o->method=LINE_GUIDE_METHOD_HOLD;o->hold=true;}
 else{o->method=LINE_GUIDE_METHOD_NONE;o->brake=true;}
}
void line_guide_reset(line_guide_t *g){memset(g,0,sizeof(*g));}
void line_guide_step(line_guide_t *g,const line_cfg_t *cfg,const line_meas_t *m,
 bool armed,line_mode_t choice,uint32_t now,line_guide_out_t *o)
{
 memset(o,0,sizeof(*o));o->method=LINE_GUIDE_METHOD_NONE;
 bool active=g->phase==LINE_GUIDE_EARLY||g->phase==LINE_GUIDE_SPLIT;
 if(!active&&g->phase!=LINE_GUIDE_ALIGNED){
  if(!armed||(choice!=LINE_MODE_LEFT&&choice!=LINE_MODE_RIGHT)){
   line_guide_reset(g);o->phase=LINE_GUIDE_OFF;
   if(m->found&&isfinite(m->err_full_mm))measured(g,o,m->err_full_mm,LINE_GUIDE_METHOD_FULL,now);
   return;
  }
  if(g->phase==LINE_GUIDE_OFF){g->phase=LINE_GUIDE_LEARN;g->choice=choice;}
 }
 o->choice=g->choice;o->phase=g->phase;o->active=active;o->aligned=g->phase==LINE_GUIDE_ALIGNED;
 guide_geometry_t geo;
 if(!m->found||!geometry(cfg,m,&geo)||geo.count==0u){unavailable(g,o,now);return;}
 o->observed_width_mm=geo.outer_ok?geo.width:0.0f;
 if(g->phase==LINE_GUIDE_ALIGNED){
  measured(g,o,m->err_full_mm,LINE_GUIDE_METHOD_FULL,now);return;
 }
 if(g->phase==LINE_GUIDE_LEARN){
  bool learned=g->normal_samples>=GUIDE_NORMAL_MIN_SAMPLES;
  bool widening=learned&&geo.count==1u&&geo.outer_ok&&m->sum>=1.8f&&geo.width>=g->normal_span_mm+6.0f;
  g->learn_frozen=widening;
  if(!widening&&geo.count==1u&&geo.outer_ok&&!m->wide&&geo.width>=18.0f&&geo.width<=40.0f){
   float left=m->err_raw_mm-geo.c[0].left,right=geo.c[0].right-m->err_raw_mm;
   /* Below-threshold tails still contribute to the FULL centroid. A weak
    * component can therefore put that centroid outside its observed edges.
    * Preserve the FULL observation, but never learn impossible offsets. */
   bool reliable=m->peak>=.6f&&isfinite(left)&&isfinite(right)&&left>0.0f&&right>0.0f&&left<=geo.width&&right<=geo.width;
   if(reliable){
    if(g->normal_samples==0u){g->normal_span_mm=geo.width;g->left_offset_mm=left;g->right_offset_mm=right;}
    else{g->normal_span_mm+=.0625f*(geo.width-g->normal_span_mm);g->left_offset_mm+=.0625f*(left-g->left_offset_mm);g->right_offset_mm+=.0625f*(right-g->right_offset_mm);}
    if(g->normal_samples<65535u)g->normal_samples++;
   }
  }
  bool cue=learned&&geo.count==1u&&geo.outer_ok&&m->sum>=2.15f&&geo.n[1]>=.5f&&geo.n[3]>=.5f&&geo.n[2]>=.7f&&geo.width>=g->normal_span_mm+8.0f;
  if(cue){if(!g->cue_timing){g->cue_timing=true;g->cue_since_ms=now;}else if(now-g->cue_since_ms>=GUIDE_CUE_MS){g->phase=LINE_GUIDE_EARLY;g->learn_frozen=true;g->entered_ms=now;active=true;}}
  else g->cue_timing=false;
  /* A missed widening cue must not silently disable chosen-branch guidance. */
  if(learned&&geo.count>=2u){g->phase=LINE_GUIDE_SPLIT;g->learn_frozen=true;g->entered_ms=now;active=true;}
  if(!active){
   /* Before a branch is latched, a single observed line remains a valid FULL
    * target on curves even when one edge leaves the array. Both edges are
    * required only to learn width/offsets above. An all-dark unbounded patch
    * still cannot provide a reliable single-line target. */
   if(geo.count==1u&&(geo.c[0].left_ok||geo.c[0].right_ok))measured(g,o,m->err_full_mm,LINE_GUIDE_METHOD_FULL,now);
   else unavailable(g,o,now);
   o->phase=g->phase;return;
  }
 }
 if(geo.count>=2u)g->phase=LINE_GUIDE_SPLIT;
 o->active=true;o->phase=g->phase;o->early_split_hint=true;
 float target=0.0f;line_guide_method_t method=LINE_GUIDE_METHOD_NONE;
 /* A low-contrast merged Y may fall below the summed "wide" threshold.
  * Its enlarged observable span still requires chosen-edge guidance. */
 bool ordinary=geo.count==1u&&!m->wide&&geo.outer_ok&&geo.width<=g->normal_span_mm+6.0f;
 if(ordinary){target=m->err_raw_mm;method=LINE_GUIDE_METHOD_FULL;}
 else{
  const guide_cluster_t *c=&geo.c[g->choice==LINE_MODE_LEFT?0u:geo.count-1u];
  if(g->choice==LINE_MODE_LEFT&&c->left_ok){target=c->left+g->left_offset_mm;method=LINE_GUIDE_METHOD_OUTER_EDGE;}
  else if(g->choice==LINE_MODE_RIGHT&&c->right_ok){target=c->right-g->right_offset_mm;method=LINE_GUIDE_METHOD_OUTER_EDGE;}
  else if(g->phase==LINE_GUIDE_SPLIT&&g->choice==LINE_MODE_LEFT&&c->right_ok){target=c->right-g->right_offset_mm;method=LINE_GUIDE_METHOD_INNER_EDGE;}
  else if(g->phase==LINE_GUIDE_SPLIT&&g->choice==LINE_MODE_RIGHT&&c->left_ok){target=c->left+g->left_offset_mm;method=LINE_GUIDE_METHOD_INNER_EDGE;}
 }
 if(method==LINE_GUIDE_METHOD_NONE){unavailable(g,o,now);return;}
 float e=line_lut_apply(cfg->lut_true_mm,target);
 if(!isfinite(e)){unavailable(g,o,now);return;}
 /* A far component cannot exchange sides by more than one sensor pitch in
  * a single observation without losing target identity. Do not silently
  * accept the other branch when the chosen component leaves the array. */
 if(g->have_target&&e*g->last_target_mm<0.0f&&
    fabsf(e)>.5f*LINE_SENSOR_PITCH_MM&&fabsf(g->last_target_mm)>.5f*LINE_SENSOR_PITCH_MM&&
    fabsf(e-g->last_target_mm)>LINE_SENSOR_PITCH_MM){unavailable(g,o,now);return;}
 measured(g,o,e,method,now);
 /* Early steering can carry the unused branch outside the sensor field
  * before two separate clusters are ever sampled. Require elapsed capture
  * time and sustained centered geometry, not an obligatory split sample. */
 bool centered=now-g->entered_ms>=GUIDE_CAPTURE_MIN_MS&&ordinary&&fabsf(e)<=3.0f;
 if(centered){
  if(!g->aligned_timing){g->aligned_timing=true;g->aligned_since_ms=now;}
  else if(now-g->aligned_since_ms>=GUIDE_ALIGN_MS){g->phase=LINE_GUIDE_ALIGNED;o->phase=g->phase;o->active=false;o->early_split_hint=false;o->aligned=true;}
 }else g->aligned_timing=false;
}
