/** Pure nonblocking event-driven mission; odometry is diagnostic only. */
#ifndef MISSION_FSM_H
#define MISSION_FSM_H
#include <stdbool.h>
#include <stdint.h>
#include "common/agv_types.h"
typedef enum { MS_INIT=0,MS_IDLE,MS_CALIB,MS_READY,MS_TO_LOAD,MS_WAIT_LOAD,MS_CLASSIFY,MS_TO_FORK,MS_BRANCH,MS_TO_END,MS_DONE,MS_STOP,MS_ERROR,MS_SERVICE,MS_COUNT } mission_state_t;
typedef enum { MERR_NONE=0,MERR_LINE_LOST,MERR_RUN_TIMEOUT,MERR_STALL,MERR_OVERRUN,MERR_SENSOR,MERR_BATTERY,MERR_COUNT } mission_error_t;
typedef enum { DRIVE_BRAKE=0,DRIVE_TRACK } drive_mode_t;
typedef enum { MEVT_STATE=0,MEVT_LOAD_BAR,MEVT_SPLIT,MEVT_MERGE,MEVT_LINE_END,MEVT_COLOR,MEVT_START } mission_event_type_t;
typedef struct { mission_event_type_t type; int32_t value,value_mm; } mission_event_t;
#define MISSION_EVENT_QUEUE 16u
typedef struct {
 uint8_t load_debounce_ticks,clear_debounce_ticks,fork_debounce_ticks,end_debounce_ticks;
 uint32_t load_settle_ms,line_loss_ms,run_timeout_ms;
 bool red_left,end_on_white;
} mission_cfg_t;
typedef struct {
 uint32_t now_ms; float s_m;
 float v_ref_mps; /**< Runtime speed input; zero keeps the default for standalone callers. */
 bool standstill,cal_ok,line_found,line_wide,line_transverse;
 float line_peak; uint8_t line_clusters;
 bool cargo_present; cargo_color_t cargo_color;
 bool guide_enabled,guide_valid,early_split_hint,guide_aligned;float guide_error_mm;
} mission_in_t;
typedef struct { drive_mode_t drive; float v_target_mps; line_mode_t line_mode; bool reset_color_vote; } mission_out_t;
typedef struct {
 mission_cfg_t cfg; mission_state_t state; mission_error_t error;
 uint32_t t_enter_ms,t_present_ms,t_run_ms,t_lost_ms;
 bool present_timing,lost_timing,station_cleared;
 cargo_color_t color;
 uint8_t bar_ticks,clear_ticks,fork_ticks,end_low_ticks,merge_ticks;
 bool station_event,fork_event,end_event;
 mission_event_t events[MISSION_EVENT_QUEUE]; uint8_t ev_head,ev_tail;
} mission_t;
void mission_cfg_default(mission_cfg_t *cfg);
float mission_run_speed(const mission_cfg_t *cfg);
void mission_init(mission_t *m,const mission_cfg_t *cfg,bool cal_ok,uint32_t now_ms);
void mission_step(mission_t *m,const mission_in_t *in,mission_out_t *out);
bool mission_cmd_start(mission_t *m,uint32_t now_ms);
bool mission_cmd_start_with_speed(mission_t *m,uint32_t now_ms,float v_ref_mps);
void mission_cmd_stop(mission_t *m,uint32_t now_ms);
bool mission_cmd_reset(mission_t *m,bool cal_ok,uint32_t now_ms);
bool mission_enter(mission_t *m,mission_state_t state,uint32_t now_ms);
void mission_leave(mission_t *m,bool cal_ok,uint32_t now_ms);
void mission_fault(mission_t *m,mission_error_t err,uint32_t now_ms);
bool mission_is_configurable(const mission_t *m);
bool mission_is_moving_state(mission_state_t s);
bool mission_pop_event(mission_t *m,mission_event_t *ev);
const char *mission_state_name(mission_state_t s);
const char *mission_error_name(mission_error_t e);
#endif
