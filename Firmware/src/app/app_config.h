#ifndef APP_CONFIG_H
#define APP_CONFIG_H
/* KietPCB hardware; event mission and omega-PD/direct encoder PI from user firmware. */
#define CTRL_PERIOD_US 10000u
#define CTRL_PERIOD_S .01f
#define CTRL_RATE_HZ 100u
#define SYSCLK_HZ 72000000u
#define PWM_FREQ_HZ 20000u
#define WATCHDOG_TIMEOUT_MS 100u
#define COLOR_POLL_PERIOD_MS 30u
#define TELEMETRY_DEFAULT_HZ 25u
#define TELEMETRY_MAX_HZ 100u
#define WHEEL_DIAMETER_M .065f
#define TRACK_WIDTH_M .180f
#define LINE_ARRAY_OFFSET_M .245f /* user-measured rear axle to sensor row */
#define COLOR_SENSOR_TO_COG_M .030f
#define LINE_SENSOR_COUNT 5u
#define LINE_SENSOR_PITCH_MM 17.0f
#define LINE_WIDTH_MM 26.0f
#define CROSSBAR_LENGTH_MM 50.0f
#define MOTOR_OPTO_INVERTED 0
#define MOTOR_PWM_LIMIT_DEFAULT_PCT 90.0f
#define MOTOR_PWM_LIMIT_MAX_PCT 90.0f
#define MOTOR_TEST_MAX_MS 3000u
#define MOTOR_RATED_RPM 170.0f
#define ENCODER_CPR_DEFAULT 1496.0f
#define ENCODER_CPR_MIN 100.0f
#define ENCODER_CPR_MAX 20000.0f
#define ENCODER_INPUT_FILTER 0x0fu
/* kit.pdf pp.72-74: error rpm -> actual duty %, parallel PI (not Ki*Ts). */
#define PI_RIGHT_KP .71569f
#define PI_RIGHT_KI 18.8607f
#define PI_LEFT_KP .75978f
#define PI_LEFT_KI 20.6811f
#define PI_ANTIWINDUP_BACKCALC 0
#define PI_KP_MAX 5.0f
#define PI_KI_MAX 50.0f
/* Identified plant rpm / %PWM, for offline analysis only. */
#define PLANT_RIGHT_K 42.405f
#define PLANT_RIGHT_A 26.353f
#define PLANT_LEFT_K 44.13f
#define PLANT_LEFT_A 27.22f
/* kit.pdf p.78: 186.570 per metre, 36.842 per metre/second.
 * Runtime line error is in mm, positive RIGHT (PDF e2 is positive LEFT).
 * pd_line_step applies the coordinate minus sign. Saved manual gains survive. */
#define PD_KP_DEFAULT .186570f
#define PD_KD_DEFAULT .036842f
#define PD_KP_MAX 2.0f
#define PD_KD_MAX 1.0f
#define PD_D_FILTER_TAU_S .04f
#define PD_OMEGA_LIMIT_RPS 2.222222f
#define PD_OMEGA_SLEW_DEFAULT_RPS2 20.0f
#define LINE_ORDER_DEFAULT 1
#define LINE_ADC_OVERSAMPLE 32u
#define LINE_SUM_MIN_DEFAULT .35f
#define LINE_CLUSTER_THR_DEFAULT .25f
#define LINE_WIDE_SUM_DEFAULT 2.0f
#define LINE_CAL_MIN_SPAN_COUNTS 300u
#define LINE_CAL_SAMPLES 50u
#define LINE_SWEEP_TICKS 500u
#define LINE_LUT_POINTS 9u
#define LINE_LUT_STEP_MM (LINE_SENSOR_PITCH_MM / 2.0f)
#define LINE_LUT_HALF_RANGE_MM (2.0f * LINE_SENSOR_PITCH_MM)
#define SPEED_CRUISE_DEFAULT_MPS .300f
#define SPEED_MAX_MPS .50f
#define V_REF_MIN_MPS .10f
#define V_REF_MAX_MPS .50f
#define V_REF_DEFAULT_MPS .300f
#define MIS_LOAD_DEBOUNCE_TICKS 3u
#define MIS_LOAD_SETTLE_MS 1500u
#define MIS_END_DEBOUNCE_TICKS 3u
#define MIS_STANDSTILL_RPM 1.0f
#define STALL_PWM_PCT 25.0f
#define STALL_RPM 3.0f
#define STALL_TIME_MS 500u
#define AUTOSTART_DEFAULT 0
#define AUTOSTART_DELAY_MS 1000u
#define AUTOSTART_OFF_CONFIRM_MS 500u
#define AUTOSTART_NOTICE_MS 1000u
#define TCS_I2C_ADDR 0x29u
#define TCS_ATIME 0xf6u
#define TCS_GAIN 0x01u
#define TCS_GAIN_X_DEFAULT 4u
#define TCS_INTEG_STEPS_DEFAULT 10u
#define COLOR_RADIUS_DEFAULT .12f
#define COLOR_MARGIN_DEFAULT .04f
#define COLOR_BRIGHT_WEIGHT .30f
#define COLOR_VOTES_REQUIRED 5u
#define COLOR_CAL_SAMPLES 10u
#define UART_BAUD 115200u
#define UART_TX_BUF_SIZE 2048u
#define UART_RX_BUF_SIZE 128u
#define CMD_LINE_MAX 64u
#define PARAM_FLASH_ADDR 0x0800fc00u
#define PARAM_FLASH_PAGE_SIZE 1024u
#define PARAM_MAGIC 0x4B313731u /* K171: do not import R22 or Kiet-EKF Flash */
#define PARAM_VERSION_V3 3u
#define PARAM_VERSION_V4 4u
#define PARAM_VERSION_V5 5u
#define PARAM_VERSION_V6 6u
#define PARAM_VERSION_V7 7u
#define PARAM_VERSION 9u
/* KietPCB ADC and motor isolator timing. */
#define PWM_MIN_PULSE_NS 1000u
#define I2C_SOFT_HALF_PERIOD_US 3u
#define I2C_SOFT_STRETCH_US 300u
#define OLED_TYPE_SH1106 1u
#define OLED_TYPE_SSD1306 2u
#define OLED_ADDR_PRIMARY 0x3cu
#define OLED_ADDR_SECONDARY 0x3du
#define ADC_VREF_V 3.3f
#define ADC_COUNTS_FULL_SCALE 4095.0f
#define VBAT_DIVIDER ((68000.0f + 560.0f) / 560.0f)
#define VBAT_ISO_GAIN 8.0f
#define VBAT_FILTER_TAU_S .10f
#define VBAT_ABSENT_V 6.0f
#define VBAT_WARN_DEFAULT_V 10.5f
#define VBAT_CUT_DEFAULT_V 9.9f
#define VBAT_CUT_RUN_V 9.0f
#define VBAT_CUT_REST_MS 2000u
#define VBAT_CUT_RUN_MS 1000u
#define VBAT_ABSENT_MS 100u
#define VBAT_HYST_V .2f
#define VBAT_CELLS 3u
#define VBAT_GAIN_MIN .4f
#define VBAT_GAIN_MAX 2.5f
#endif
