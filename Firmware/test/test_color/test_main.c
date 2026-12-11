/**
 * Colour classifier: presence vs empty tray, red / blue, ambiguity, voting.
 * Reference values are synthetic, not measured.
 */
#include <unity.h>

#include "app/app_config.h"
#include "app/color_classifier.h"

static color_cal_t s_cal;
static color_cfg_t s_cfg;

static tcs_rgbc_t rgbc(uint16_t c, uint16_t r, uint16_t g, uint16_t b)
{
    tcs_rgbc_t s = {c, r, g, b};
    return s;
}

void setUp(void)
{
    color_cfg_default(&s_cfg);
    color_cal_default(&s_cal);
    s_cal.ref[COLOR_REF_DARK] = rgbc(20, 8, 8, 8);
    s_cal.ref[COLOR_REF_EMPTY] = rgbc(900, 300, 330, 300);
    s_cal.ref[COLOR_REF_RED] = rgbc(1500, 900, 300, 260);
    s_cal.ref[COLOR_REF_BLUE] = rgbc(1300, 250, 420, 700);
    s_cal.valid_mask = 0x0Fu;
}
void tearDown(void) {}

static void test_valid_mask(void)
{
    TEST_ASSERT_TRUE(color_cal_valid(&s_cal));
    s_cal.valid_mask = 0x07u;
    TEST_ASSERT_FALSE(color_cal_valid(&s_cal));
}

static void test_classify(void)
{
    tcs_rgbc_t s = rgbc(910, 305, 333, 298);
    color_result_t r = color_classify(&s_cal, &s_cfg, &s);
    TEST_ASSERT_FALSE(r.present);
    TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, r.color);

    s = rgbc(1450, 870, 310, 270);
    r = color_classify(&s_cal, &s_cfg, &s);
    TEST_ASSERT_TRUE(r.present);
    TEST_ASSERT_EQUAL(CARGO_COLOR_RED, r.color);

    s = rgbc(1250, 260, 400, 690);
    r = color_classify(&s_cal, &s_cfg, &s);
    TEST_ASSERT_TRUE(r.present);
    TEST_ASSERT_EQUAL(CARGO_COLOR_BLUE, r.color);

    /* Something present but neither red nor blue (purple object). */
    s = rgbc(1400, 600, 250, 600);
    r = color_classify(&s_cal, &s_cfg, &s);
    TEST_ASSERT_TRUE(r.present);
    TEST_ASSERT_EQUAL(CARGO_COLOR_UNKNOWN, r.color);

    /* A neutral grey object (e.g. a hand) stays close to the empty tray in
     * chromaticity: presence then relies on brightness only (documented). */
    s = rgbc(2500, 900, 900, 600);
    r = color_classify(&s_cal, &s_cfg, &s);
    TEST_ASSERT_NOT_EQUAL(CARGO_COLOR_RED, r.color);
    TEST_ASSERT_NOT_EQUAL(CARGO_COLOR_BLUE, r.color);
}

static void test_vote_needs_consecutive_agreement(void)
{
    color_vote_t v;
    color_vote_reset(&v);
    color_result_t red = {true, CARGO_COLOR_RED, 1.0f, 0.0f, 1.0f};
    color_result_t blue = {true, CARGO_COLOR_BLUE, 1.0f, 1.0f, 0.0f};
    color_result_t unk = {true, CARGO_COLOR_UNKNOWN, 1.0f, 0.5f, 0.5f};
    for (uint32_t i = 0; i + 1u < COLOR_VOTES_REQUIRED; ++i) {
        TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, color_vote_feed(&v, &s_cfg, &red));
    }
    TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, color_vote_feed(&v, &s_cfg, &blue)); /* breaks run */
    TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, color_vote_feed(&v, &s_cfg, &unk));
    for (uint32_t i = 0; i + 1u < COLOR_VOTES_REQUIRED; ++i) {
        TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, color_vote_feed(&v, &s_cfg, &blue));
    }
    TEST_ASSERT_EQUAL(CARGO_COLOR_BLUE, color_vote_feed(&v, &s_cfg, &blue));
    /* Locked: later samples do not change the decision. */
    TEST_ASSERT_EQUAL(CARGO_COLOR_BLUE, color_vote_feed(&v, &s_cfg, &red));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_valid_mask);
    RUN_TEST(test_classify);
    RUN_TEST(test_vote_needs_consecutive_agreement);
    return UNITY_END();
}
