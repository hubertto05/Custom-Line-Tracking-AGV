/* Independent command-shaping contract checks. No vehicle model or hardware. */
#include <math.h>
#include <unity.h>
#include "control/pd_line.h"

void setUp(void) {}
void tearDown(void) {}

static pd_line_t controller(float rate)
{
    const pd_line_cfg_t cfg={.kp_rps_per_mm=1.0f,.kd_rps_per_mmps=0.0f,
        .d_tau_s=.05f,.ts_s=.01f,.omega_limit_rps=10.0f,.d_filter=true,
        .omega_slew_rps2=rate};
    pd_line_t pd;pd_line_init(&pd,&cfg);return pd;
}
static void at_positive_two(pd_line_t *pd)
{
    for(unsigned n=0;n<20;n++)pd_line_step(pd,-2.0f);
    TEST_ASSERT_FLOAT_WITHIN(.00001f,2.0f,pd->omega_rps);
}
static void test_growth_is_bounded_and_raw_request_is_not_hidden(void)
{
    pd_line_t pd=controller(20.0f);
    float previous=0.0f;
    for(unsigned n=0;n<60;n++) {
        const float applied=pd_line_step(&pd,-20.0f);
        TEST_ASSERT_FLOAT_WITHIN(.00001f,20.0f,pd.omega_pd_rps);
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(.20001f,applied-previous);
        TEST_ASSERT_TRUE(applied>=previous);
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(10.00001f,applied);
        previous=applied;
    }
    TEST_ASSERT_FLOAT_WITHIN(.00001f,10.0f,pd.omega_rps);
}
static void test_reducing_magnitude_brakes_faster_than_growing(void)
{
    pd_line_t pd=controller(20.0f);at_positive_two(&pd);
    TEST_ASSERT_FLOAT_WITHIN(.00001f,1.2f,pd_line_step(&pd,0.0f));
    TEST_ASSERT_FLOAT_WITHIN(.00001f,.4f,pd_line_step(&pd,0.0f));
    TEST_ASSERT_FLOAT_WITHIN(.00001f,0.0f,pd_line_step(&pd,0.0f));
}
static void test_reversal_brakes_to_zero_before_growing_other_way(void)
{
    pd_line_t pd=controller(20.0f);at_positive_two(&pd);
    TEST_ASSERT_FLOAT_WITHIN(.00001f,1.2f,pd_line_step(&pd,2.0f));
    TEST_ASSERT_FLOAT_WITHIN(.00001f,.4f,pd_line_step(&pd,2.0f));
    /* Five ms brakes .4 to zero; only the remaining five ms can grow negative. */
    TEST_ASSERT_FLOAT_WITHIN(.00002f,-.1f,pd_line_step(&pd,2.0f));
    TEST_ASSERT_FLOAT_WITHIN(.00002f,-.3f,pd_line_step(&pd,2.0f));
}
static void test_reseed_keeps_applied_command_and_removes_derivative_jump(void)
{
    pd_line_t pd=controller(20.0f);at_positive_two(&pd);
    pd.cfg.kd_rps_per_mmps=.008f;
    pd_line_reseed(&pd,-21.0f);
    TEST_ASSERT_FLOAT_WITHIN(.00001f,2.0f,pd.omega_rps);
    TEST_ASSERT_EQUAL_FLOAT(0.0f,pd.d_raw_mmps);
    TEST_ASSERT_EQUAL_FLOAT(0.0f,pd.d_filt_mmps);
    TEST_ASSERT_FLOAT_WITHIN(.00001f,2.2f,pd_line_step(&pd,-21.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f,pd.d_raw_mmps);
    TEST_ASSERT_EQUAL_FLOAT(0.0f,pd.d_filt_mmps);
    TEST_ASSERT_FLOAT_WITHIN(.00001f,21.0f,pd.omega_pd_rps);
}
static void test_reset_and_invalid_input_bypass_slew_to_zero(void)
{
    pd_line_t pd=controller(20.0f);at_positive_two(&pd);
    pd_line_reset(&pd);
    TEST_ASSERT_EQUAL_FLOAT(0.0f,pd.omega_rps);
    TEST_ASSERT_EQUAL_FLOAT(0.0f,pd.omega_pd_rps);
    TEST_ASSERT_FALSE(pd.primed);
    at_positive_two(&pd);
    TEST_ASSERT_EQUAL_FLOAT(0.0f,pd_line_step(&pd,NAN));
    TEST_ASSERT_EQUAL_FLOAT(0.0f,pd.omega_rps);
    pd.cfg.omega_slew_rps2=-1.0f;
    TEST_ASSERT_EQUAL_FLOAT(0.0f,pd_line_step(&pd,-2.0f));
}
static void test_disabled_slew_retains_direct_bounded_pd(void)
{
    pd_line_t pd=controller(0.0f);
    TEST_ASSERT_FLOAT_WITHIN(.00001f,10.0f,pd_line_step(&pd,-20.0f));
    TEST_ASSERT_FLOAT_WITHIN(.00001f,-10.0f,pd_line_step(&pd,20.0f));
    TEST_ASSERT_FLOAT_WITHIN(.00001f,-20.0f,pd.omega_pd_rps);
}
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_growth_is_bounded_and_raw_request_is_not_hidden);
    RUN_TEST(test_reducing_magnitude_brakes_faster_than_growing);
    RUN_TEST(test_reversal_brakes_to_zero_before_growing_other_way);
    RUN_TEST(test_reseed_keeps_applied_command_and_removes_derivative_jump);
    RUN_TEST(test_reset_and_invalid_input_bypass_slew_to_zero);
    RUN_TEST(test_disabled_slew_retains_direct_bounded_pd);
    return UNITY_END();
}
