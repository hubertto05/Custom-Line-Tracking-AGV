#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H
#include <stdbool.h>
#include <stdint.h>
#include "app/app_config.h"
#include "common/agv_types.h"
/* These two storage layouts are retained for migration of old calibration. */
typedef struct {uint16_t white[LINE_SENSOR_COUNT],black[LINE_SENSOR_COUNT];} line_cal_t;
typedef struct {
 int8_t order;float sum_min,cluster_thr,wide_sum;float lut_true_mm[LINE_LUT_POINTS];
} line_cfg_t;
typedef struct {
 uint16_t raw[LINE_SENSOR_COUNT];float norm[LINE_SENSOR_COUNT];
 float err_raw_mm,err_full_mm,err_mm,sum,peak;
 uint8_t clusters;bool found,wide,ambiguous;line_mode_t mode_used;
} line_meas_t;
/* Kept solely as an opaque argument type for source compatibility. */
typedef struct {float left_mm,right_mm;uint16_t left_samples,right_samples;} line_edge_bias_t;
void line_cfg_default(line_cfg_t *cfg);
void line_cal_default(line_cal_t *cal);
bool line_cal_valid(const line_cal_t *cal);
float line_sensor_x_mm(uint32_t index,int8_t order);
float line_lut_apply(const float lut_true_mm[LINE_LUT_POINTS],float meas_mm);
/** FULL centroid; LEFT/RIGHT centroid of selected extreme contiguous cluster.
 * x and err positive to robot's right, measured in mm. No edge learning. */
void line_process(const uint16_t raw[LINE_SENSOR_COUNT],const line_cal_t *cal,
 const line_cfg_t *cfg,line_mode_t mode,const line_edge_bias_t *unused,line_meas_t *out);
#endif
