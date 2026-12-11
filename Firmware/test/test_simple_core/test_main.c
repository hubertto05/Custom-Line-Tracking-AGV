#include <math.h>
#include <string.h>
#include <unity.h>
#include "app/mission_fsm.h"
#include "app/startup_policy.h"
#include "control/pd_line.h"
#define TS 0.01f
#define TRACK 0.180f

static mission_t m;
static mission_in_t in;
static mission_out_t out;
void setUp(void)
{
    mission_cfg_t cfg;
    mission_cfg_default(&cfg);
    cfg.load_settle_ms = 20u;
    mission_init(&m, &cfg, true, 0u);
    memset(&in, 0, sizeof(in));
    in.cal_ok = true;
    in.line_found = true;
    in.line_clusters = 1u;
    in.line_peak = 1.0f;
    in.standstill = true;
}
void tearDown(void) {}
static void step(unsigned n)
{
    while (n--) {
        in.now_ms += 10u;
        mission_step(&m, &in, &out);
    }
}
static void at_load(void)
{
    TEST_ASSERT_TRUE(mission_cmd_start(&m, in.now_ms));
    step(5);
    TEST_ASSERT_EQUAL(MS_TO_LOAD, m.state);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, out.v_target_mps);
    in.line_wide = true;
    in.line_transverse = true;
    step(3);
    TEST_ASSERT_EQUAL(MS_WAIT_LOAD, m.state);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.v_target_mps);
}
static void with_color(cargo_color_t color)
{
    at_load();
    in.cargo_present = true;
    step(3);
    TEST_ASSERT_EQUAL(MS_CLASSIFY, m.state);
    in.cargo_color = color;
    step(1);
    TEST_ASSERT_EQUAL(MS_TO_FORK, m.state);
}
static void past_fork(cargo_color_t color)
{
    with_color(color);
    /* The old station must be cleared before any fork event can arm. */
    in.line_transverse = false;
    in.line_wide = false;
    step(5);
    TEST_ASSERT_TRUE(m.station_cleared);
    in.line_clusters = 2u;
    step(3);
    TEST_ASSERT_EQUAL(MS_BRANCH, m.state);
    TEST_ASSERT_EQUAL(color == CARGO_COLOR_RED ? LINE_MODE_LEFT : LINE_MODE_RIGHT,
                      out.line_mode);
    in.line_clusters = 1u;
    step(5);
    TEST_ASSERT_EQUAL(MS_TO_END, m.state);
}
static void complete(cargo_color_t color)
{
    past_fork(color);
    in.line_found = false;
    in.line_peak = 0.0f;
    step(1);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
    step(2);
    TEST_ASSERT_EQUAL(MS_DONE, m.state);
    TEST_ASSERT_TRUE(m.end_event);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
    step(1000);
    TEST_ASSERT_EQUAL(MS_DONE, m.state);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
}
static void test_red_complete_waits_for_new_start(void) { complete(CARGO_COLOR_RED); }
static void test_blue_complete_waits_for_new_start(void) { complete(CARGO_COLOR_BLUE); }
static void test_no_fixed_track_distance_windows(void)
{
    /* Irregular diagnostic odometry must not become the event condition. */
    in.s_m = 33.0f;
    with_color(CARGO_COLOR_BLUE);
    in.s_m = -123.0f;
    in.line_wide = false;
    in.line_transverse = false;
    step(5);
    in.s_m = 0.001f;
    in.line_clusters = 2u;
    step(3);
    TEST_ASSERT_EQUAL(MS_BRANCH, m.state);
    in.s_m = 900.0f;
    in.line_clusters = 1u;
    step(5);
    in.line_found = false;
    in.line_peak = 0.0f;
    step(3);
    TEST_ASSERT_EQUAL(MS_DONE, m.state);
}
static void test_station_debounce_and_no_retrigger(void)
{
    TEST_ASSERT_TRUE(mission_cmd_start(&m, 0u));
    for (unsigned n = 0; n < 20u; ++n) {
        in.line_transverse = true; step(2);
        in.line_transverse = false; step(1);
    }
    TEST_ASSERT_EQUAL(MS_TO_LOAD, m.state);
    in.line_transverse = true;
    in.line_wide = true;
    step(3);
    TEST_ASSERT_EQUAL(MS_WAIT_LOAD, m.state);
    step(200);
    TEST_ASSERT_EQUAL(MS_WAIT_LOAD, m.state);
    in.cargo_present = true;
    step(3);
    in.cargo_color = CARGO_COLOR_RED;
    step(1);
    step(100);
    TEST_ASSERT_EQUAL(MS_TO_FORK, m.state);
    TEST_ASSERT_FALSE(m.station_cleared);
    TEST_ASSERT_FALSE(m.fork_event);
}
static void test_wait_unknown_color_and_removed_cargo(void)
{
    at_load();
    step(1000);
    TEST_ASSERT_EQUAL(MS_WAIT_LOAD, m.state);
    in.cargo_present = true;
    step(3);
    in.cargo_color = CARGO_COLOR_UNKNOWN;
    step(1000);
    TEST_ASSERT_EQUAL(MS_CLASSIFY, m.state);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
    in.cargo_present = false;
    step(1);
    TEST_ASSERT_EQUAL(MS_WAIT_LOAD, m.state);
    TEST_ASSERT_TRUE(out.reset_color_vote);
}
static void test_wide_line_is_not_station_without_transverse_pattern(void)
{
    TEST_ASSERT_TRUE(mission_cmd_start(&m, 0u));
    in.line_wide = true;
    in.line_transverse = false;
    step(100);
    TEST_ASSERT_EQUAL(MS_TO_LOAD, m.state);
}
static void test_missing_line_outside_end_brakes_then_faults(void)
{
    TEST_ASSERT_TRUE(mission_cmd_start(&m, 0u));
    in.line_found = false;
    step(1);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
    TEST_ASSERT_EQUAL(MS_TO_LOAD, m.state);
    step(10);
    TEST_ASSERT_EQUAL(MS_ERROR, m.state);
    TEST_ASSERT_EQUAL(MERR_LINE_LOST, m.error);
}
static void test_stop_in_every_state(void)
{
    for (mission_state_t s = MS_INIT; s < MS_COUNT; s++) {
        m.state = s;
        mission_cmd_stop(&m, 100u);
        step(1);
        TEST_ASSERT_EQUAL(s == MS_ERROR ? MS_ERROR : MS_STOP, m.state);
        TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.v_target_mps);
    }
}
static void test_start_and_reset_do_not_start_without_calibration(void)
{
    mission_cfg_t cfg;
    mission_cfg_default(&cfg);
    mission_init(&m, &cfg, false, 0u);
    in.cal_ok = false;
    TEST_ASSERT_EQUAL(MS_IDLE, m.state);
    TEST_ASSERT_FALSE(mission_cmd_start(&m, 1u));
    TEST_ASSERT_TRUE(mission_cmd_reset(&m, false, 2u));
    step(100);
    TEST_ASSERT_EQUAL(MS_IDLE, m.state);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
}
static void test_done_retains_diagnostics_until_new_start(void)
{
    complete(CARGO_COLOR_RED);
    TEST_ASSERT_EQUAL(CARGO_COLOR_RED, m.color);
    TEST_ASSERT_TRUE(m.station_event && m.fork_event && m.end_event);
    TEST_ASSERT_TRUE(mission_cmd_reset(&m, true, in.now_ms));
    TEST_ASSERT_EQUAL(CARGO_COLOR_RED, m.color);
    TEST_ASSERT_EQUAL(MS_READY, m.state);
    TEST_ASSERT_TRUE(mission_cmd_start(&m, in.now_ms));
    TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, m.color);
    TEST_ASSERT_FALSE(m.station_event || m.fork_event || m.end_event);
}
static void test_fork_debounce_and_color_mapping_reversal(void)
{
    m.cfg.red_left = false;
    with_color(CARGO_COLOR_RED);
    in.line_wide = false;
    in.line_transverse = false;
    step(5);
    in.line_clusters = 2u;
    step(2);
    TEST_ASSERT_EQUAL(MS_TO_FORK, m.state);
    in.line_clusters = 1u;
    step(1);
    in.line_clusters = 2u;
    step(3);
    TEST_ASSERT_EQUAL(MS_BRANCH, m.state);
    TEST_ASSERT_EQUAL(LINE_MODE_RIGHT, out.line_mode);
}
static void test_white_endpoint_assumption_is_limited_to_to_end(void)
{
    with_color(CARGO_COLOR_BLUE);
    in.line_found = false;
    in.line_peak = 0.0f;
    step(11);
    TEST_ASSERT_EQUAL(MS_ERROR, m.state);
    TEST_ASSERT_FALSE(m.end_event);
}
static void test_transverse_endpoint_mode(void)
{
    m.cfg.end_on_white = false;
    past_fork(CARGO_COLOR_RED);
    in.line_transverse = true;
    in.line_wide = true;
    step(3);
    TEST_ASSERT_EQUAL(MS_DONE, m.state);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
}
static void test_run_timeout_does_not_include_waiting_for_cargo(void)
{
    at_load();
    in.now_ms += 500000u;
    step(1);
    TEST_ASSERT_EQUAL(MS_WAIT_LOAD, m.state);
    in.cargo_present = true;
    step(3);
    in.cargo_color = CARGO_COLOR_RED;
    step(1);
    TEST_ASSERT_EQUAL(MS_TO_FORK, m.state);
    step(1);
    TEST_ASSERT_EQUAL(MS_TO_FORK, m.state);
    in.now_ms += m.cfg.run_timeout_ms;
    step(1);
    TEST_ASSERT_EQUAL(MERR_RUN_TIMEOUT, m.error);
}
static void assert_start_speed_event(int32_t expected_mmps)
{
    mission_event_t e;
    unsigned starts = 0u;
    while (mission_pop_event(&m, &e)) {
        if (e.type == MEVT_START) {
            TEST_ASSERT_EQUAL_INT32(expected_mmps, e.value_mm);
            starts++;
        }
    }
    TEST_ASSERT_EQUAL_UINT(1u, starts);
}
static void test_manual_speed_carries_through_track_states_and_stop(void)
{
    in.v_ref_mps = 0.22f;
    TEST_ASSERT_TRUE(mission_cmd_start_with_speed(&m, in.now_ms, in.v_ref_mps));
    assert_start_speed_event(220);
    step(3);
    TEST_ASSERT_EQUAL(MS_TO_LOAD, m.state);
    TEST_ASSERT_EQUAL_FLOAT(0.22f, out.v_target_mps);

    in.line_wide = true;
    in.line_transverse = true;
    step(3);
    TEST_ASSERT_EQUAL(MS_WAIT_LOAD, m.state);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.v_target_mps);
    in.cargo_present = true;
    step(3);
    TEST_ASSERT_EQUAL(MS_CLASSIFY, m.state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.v_target_mps);
    in.cargo_color = CARGO_COLOR_BLUE;
    step(2);
    TEST_ASSERT_EQUAL(MS_TO_FORK, m.state);
    TEST_ASSERT_EQUAL(DRIVE_TRACK, out.drive);
    TEST_ASSERT_EQUAL_FLOAT(0.22f, out.v_target_mps);

    in.line_wide = false;
    in.line_transverse = false;
    step(5);
    in.line_clusters = 2u;
    step(3);
    TEST_ASSERT_EQUAL(MS_BRANCH, m.state);
    TEST_ASSERT_EQUAL(LINE_MODE_RIGHT, out.line_mode);
    TEST_ASSERT_EQUAL_FLOAT(0.22f, out.v_target_mps);
    in.line_clusters = 1u;
    step(5);
    TEST_ASSERT_EQUAL(MS_TO_END, m.state);
    TEST_ASSERT_EQUAL_FLOAT(0.22f, out.v_target_mps);

    mission_cmd_stop(&m, in.now_ms);
    step(10);
    TEST_ASSERT_EQUAL(MS_STOP, m.state);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.v_target_mps);
}
static void test_legacy_start_wrapper_uses_default_speed(void)
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, in.v_ref_mps);
    TEST_ASSERT_TRUE(mission_cmd_start(&m, in.now_ms));
    assert_start_speed_event(300);
    step(2);
    TEST_ASSERT_EQUAL(DRIVE_TRACK, out.drive);
    TEST_ASSERT_EQUAL_FLOAT(0.30f, out.v_target_mps);
}
static void enter_early_guided_branch(void)
{
    with_color(CARGO_COLOR_RED);
    in.guide_enabled = true;
    in.guide_valid = true;
    in.line_wide = false;
    in.line_transverse = false;
    step(5);
    TEST_ASSERT_TRUE(m.station_cleared);
    /* The guide has debounced widening before two components are visible. */
    in.line_wide = true;
    in.line_transverse = true;
    in.early_split_hint = true;
    step(1);
    TEST_ASSERT_EQUAL(MS_BRANCH, m.state);
    TEST_ASSERT_EQUAL(LINE_MODE_LEFT, out.line_mode);
    TEST_ASSERT_TRUE(m.fork_event);
}
static void test_early_branch_waits_for_valid_centered_capture(void)
{
    enter_early_guided_branch();
    in.line_wide = false;
    in.line_transverse = false;
    in.guide_error_mm = 15.0f;
    step(20);
    TEST_ASSERT_EQUAL(MS_BRANCH, m.state);
    in.guide_aligned = true;
    step(1);
    TEST_ASSERT_EQUAL(MS_BRANCH, m.state);
    in.guide_error_mm = 2.0f;
    in.guide_valid = false;
    step(1);
    TEST_ASSERT_EQUAL(MS_BRANCH, m.state);
    /* Aligned is the guide's 100 ms observation, never a five-tick merge. */
    in.guide_valid = true;
    step(1);
    TEST_ASSERT_EQUAL(MS_TO_END, m.state);
    TEST_ASSERT_EQUAL(DRIVE_TRACK, out.drive);
}
static void test_guided_branch_capture_timeout_brakes(void)
{
    enter_early_guided_branch();
    in.line_wide = false;
    in.line_transverse = false;
    in.guide_error_mm = 10.0f;
    in.now_ms = m.t_enter_ms + 1990u;
    step(1);
    TEST_ASSERT_EQUAL(MS_ERROR, m.state);
    TEST_ASSERT_EQUAL(MERR_LINE_LOST, m.error);
    TEST_ASSERT_EQUAL(DRIVE_BRAKE, out.drive);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.v_target_mps);
}
static pd_line_t pd(bool filter)
{
    pd_line_cfg_t cfg = {.kp_rps_per_mm=0.326708f,.kd_rps_per_mmps=0.058263f,
                         .d_tau_s=0.03f,.ts_s=TS,.omega_limit_rps=1000.0f,
                         .d_filter=filter};
    pd_line_t p;
    pd_line_init(&p, &cfg);
    return p;
}
static void test_pd_units_sign_and_first_sample_no_derivative_kick(void)
{
    pd_line_t p = pd(true);
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, -0.326708f * 10.0f, pd_line_step(&p, 10.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.d_raw_mmps);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.d_filt_mmps);
    pd_line_reset(&p);
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.326708f * 10.0f, pd_line_step(&p, -10.0f));
    /* Positive line-right error -> negative (clockwise) omega -> vL > vR. */
    const float vl = 0.3f - TRACK * (-0.326708f * 10.0f) / 2.0f;
    const float vr = 0.3f + TRACK * (-0.326708f * 10.0f) / 2.0f;
    TEST_ASSERT_TRUE(vl > vr);
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.3f, (vl + vr) / 2.0f);
}
static void test_pd_derivative_filter_and_bypass(void)
{
    pd_line_t f = pd(true), ideal = pd(false);
    pd_line_step(&f, 0.0f); pd_line_step(&ideal, 0.0f);
    const float uf = pd_line_step(&f, 1.0f);
    const float ui = pd_line_step(&ideal, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 100.0f, f.d_raw_mmps);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 25.0f, f.d_filt_mmps);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 100.0f, ideal.d_filt_mmps);
    TEST_ASSERT_TRUE(fabsf(uf) < fabsf(ui));
}
static void test_pd_invalid_sample_safe_and_limit(void)
{
    pd_line_t p = pd(true);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pd_line_step(&p, NAN));
    p.cfg.omega_limit_rps = 2.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, -2.0f, pd_line_step(&p, 100.0f));
}
static void test_pd_slew_growth_fast_braking_and_reversal(void)
{
    pd_line_t p = pd(true);
    p.cfg.kp_rps_per_mm = 0.25f;
    p.cfg.kd_rps_per_mmps = 0.0f;
    p.cfg.omega_limit_rps = 2.222222f;
    p.cfg.omega_slew_rps2 = 20.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.2f, pd_line_step(&p, -100.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, 25.0f, p.omega_pd_rps);
    for (unsigned n = 0u; n < 20u; ++n) pd_line_step(&p, -100.0f);
    TEST_ASSERT_EQUAL_FLOAT(2.222222f, p.omega_rps);
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, 1.422222f, pd_line_step(&p, 100.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.622222f, pd_line_step(&p, 100.0f));
    /* Only the time left after braking can accelerate the opposite turn. */
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, -0.0444445f, pd_line_step(&p, 100.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, -0.2444445f, pd_line_step(&p, 100.0f));
    float applied = p.omega_rps;
    pd_line_reseed(&p, 20.0f);
    TEST_ASSERT_EQUAL_FLOAT(applied, p.omega_rps);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.d_filt_mmps);
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, applied - 0.2f, pd_line_step(&p, 20.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.d_raw_mmps);
    pd_line_reset(&p);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.omega_rps);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.omega_pd_rps);
}
static void test_pd_slew_zero_disables_and_invalid_sample_brakes(void)
{
    pd_line_t p = pd(true);
    p.cfg.omega_limit_rps = 2.0f;
    p.cfg.omega_slew_rps2 = 0.0f;
    TEST_ASSERT_EQUAL_FLOAT(2.0f, pd_line_step(&p, -100.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pd_line_step(&p, NAN));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.omega_rps);
}
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_red_complete_waits_for_new_start);
    RUN_TEST(test_blue_complete_waits_for_new_start);
    RUN_TEST(test_no_fixed_track_distance_windows);
    RUN_TEST(test_station_debounce_and_no_retrigger);
    RUN_TEST(test_wait_unknown_color_and_removed_cargo);
    RUN_TEST(test_wide_line_is_not_station_without_transverse_pattern);
    RUN_TEST(test_missing_line_outside_end_brakes_then_faults);
    RUN_TEST(test_stop_in_every_state);
    RUN_TEST(test_start_and_reset_do_not_start_without_calibration);
    RUN_TEST(test_done_retains_diagnostics_until_new_start);
    RUN_TEST(test_fork_debounce_and_color_mapping_reversal);
    RUN_TEST(test_white_endpoint_assumption_is_limited_to_to_end);
    RUN_TEST(test_transverse_endpoint_mode);
    RUN_TEST(test_run_timeout_does_not_include_waiting_for_cargo);
    RUN_TEST(test_manual_speed_carries_through_track_states_and_stop);
    RUN_TEST(test_legacy_start_wrapper_uses_default_speed);
    RUN_TEST(test_early_branch_waits_for_valid_centered_capture);
    RUN_TEST(test_guided_branch_capture_timeout_brakes);
    RUN_TEST(test_pd_units_sign_and_first_sample_no_derivative_kick);
    RUN_TEST(test_pd_derivative_filter_and_bypass);
    RUN_TEST(test_pd_invalid_sample_safe_and_limit);
    RUN_TEST(test_pd_slew_growth_fast_braking_and_reversal);
    RUN_TEST(test_pd_slew_zero_disables_and_invalid_sample_brakes);
    return UNITY_END();
}
