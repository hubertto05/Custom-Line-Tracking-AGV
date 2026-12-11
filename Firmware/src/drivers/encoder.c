#include "drivers/encoder.h"
#include "common/agv_math.h"
#include <limits.h>
#include <math.h>
void encoder_reset(encoder_t *e,uint16_t raw,int8_t sign)
{e->last_raw=raw;e->total_counts=0;e->delta_counts=0;e->sign=sign<0?-1:1;}
int16_t encoder_update(encoder_t *e,uint16_t raw)
{
 /* |delta| must be below32768 per sample; impossible at rated speed/10ms. */
 uint16_t modular=(uint16_t)(raw-e->last_raw);
 int32_t d=modular<32768u?(int32_t)modular:(int32_t)modular-65536;
 e->last_raw=raw;d*=e->sign;
 if(d>INT16_MAX)d=INT16_MAX;
 if(d<INT16_MIN)d=INT16_MIN;
 e->delta_counts=(int16_t)d;
 /* Saturated diagnostic total avoids signed overflow after a long bench test. */
 if(d>0&&e->total_counts>INT32_MAX-d)e->total_counts=INT32_MAX;
 else if(d<0&&e->total_counts<INT32_MIN-d)e->total_counts=INT32_MIN;
 else e->total_counts+=d;
 return e->delta_counts;
}
float encoder_counts_to_rpm(int32_t n,float cpr,float dt)
{return isfinite(cpr)&&isfinite(dt)&&cpr>0.0f&&dt>0.0f?(float)n*60.0f/(cpr*dt):0.0f;}
float encoder_counts_to_m(int32_t n,float cpr,float diameter)
{return isfinite(cpr)&&isfinite(diameter)&&cpr>0.0f&&diameter>0.0f?(float)n*AGV_PI_F*diameter/cpr:0.0f;}
