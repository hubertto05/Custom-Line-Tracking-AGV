/** Sensor error right-positive; angular velocity left-positive (CCW). */
#ifndef PD_LINE_H
#define PD_LINE_H
#include <stdbool.h>
typedef struct {
 float kp_rps_per_mm,kd_rps_per_mmps,d_tau_s,ts_s,omega_limit_rps;bool d_filter;
 float omega_slew_rps2; /**< Growth rate; zero disables. Braking uses four times this rate. */
} pd_line_cfg_t;
typedef struct {pd_line_cfg_t cfg;float e_prev_mm,d_raw_mmps,d_filt_mmps,omega_pd_rps,omega_rps;bool primed;} pd_line_t;
void pd_line_init(pd_line_t *pd,const pd_line_cfg_t *cfg);
void pd_line_reset(pd_line_t *pd);
/** Reseed a changed measurement source without jumping the applied omega. */
void pd_line_reseed(pd_line_t *pd,float e_mm);
float pd_line_step(pd_line_t *pd,float e_mm);
#endif
