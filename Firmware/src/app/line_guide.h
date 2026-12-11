#ifndef LINE_GUIDE_H
#define LINE_GUIDE_H
#include <stdbool.h>
#include <stdint.h>
#include "drivers/line_sensor.h"

typedef enum {
 LINE_GUIDE_OFF=0,LINE_GUIDE_LEARN,LINE_GUIDE_EARLY,LINE_GUIDE_SPLIT,LINE_GUIDE_ALIGNED
} line_guide_phase_t;
typedef enum {
 LINE_GUIDE_METHOD_FULL=0,LINE_GUIDE_METHOD_OUTER_EDGE,LINE_GUIDE_METHOD_INNER_EDGE,
 LINE_GUIDE_METHOD_CLUSTER,LINE_GUIDE_METHOD_HOLD,LINE_GUIDE_METHOD_NONE
} line_guide_method_t;
typedef struct {
 float error_mm;
 float observed_width_mm; /* 0 means an outer boundary is outside the array. */
 line_mode_t choice;
 line_guide_phase_t phase;
 line_guide_method_t method;
 bool active,valid,hold,brake,early_split_hint,aligned;
} line_guide_out_t;
typedef struct {
 line_guide_phase_t phase;line_mode_t choice;
 /* Apparent edge distances learned against the FULL raw centroid preserve
  * optical asymmetry; no nominal tape half-width is substituted. */
 float normal_span_mm,left_offset_mm,right_offset_mm;
 uint16_t normal_samples;
 bool learn_frozen,cue_timing,aligned_timing,have_target;
 uint32_t cue_since_ms,aligned_since_ms,last_valid_ms,entered_ms;
 float last_target_mm;
} line_guide_t;
void line_guide_reset(line_guide_t *g);
/* Call once per control tick using a FULL line_process result. armed permits
 * learning/entry only after the load marker has cleared and color is known.
 * Once entered, choice remains latched until aligned or explicit reset.
 * valid=false/HOLD is prediction, never a measured error; brake must be
 * honored even in LEARN if all usable boundaries disappear. A single line
 * with one visible boundary may use FULL in LEARN, but cannot teach offsets. */
void line_guide_step(line_guide_t *g,const line_cfg_t *cfg,const line_meas_t *full,
 bool armed,line_mode_t choice,uint32_t now_ms,line_guide_out_t *out);
#endif
