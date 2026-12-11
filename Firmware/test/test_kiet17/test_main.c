#include <unity.h>
#include <math.h>
#include <string.h>
#include "app/app_config.h"
#include "app/app_params.h"
#include "app/control_loop.h"
#include "app/command.h"
#include "app/telemetry.h"
#include "app/board_ui.h"
#include "bsp/sim/bsp_sim.h"
#include "bsp/bsp_flash.h"
#include "drivers/line_sensor.h"
#include "drivers/motor_drv8871.h"
#include "drivers/tcs34725.h"
static app_params_t p;
static uint16_t position;
static const uint16_t centered[5]={600,600,3500,600,600};
static void tick(void){
 bsp_sim_advance_ms(10u);position+=20u;
 bsp_sim_set_enc(WHEEL_LEFT,position);bsp_sim_set_enc(WHEEL_RIGHT,position);
 control_background();control_tick_isr();control_step();
}
static void brakes(void){for(unsigned i=0;i<4;i++)TEST_ASSERT_EQUAL_UINT16(3600u,bsp_sim_pwm((bsp_pwm_ch_t)i));}
void setUp(void){
 bsp_sim_reset();position=0u;params_defaults(&p);
 for(unsigned i=0;i<5;i++){p.line_cal.white[i]=600u;p.line_cal.black[i]=3500u;}
 p.color_cal.valid_mask=15u;
 p.color_cal.ref[COLOR_REF_DARK]=(tcs_rgbc_t){10,10,10,10};
 p.color_cal.ref[COLOR_REF_EMPTY]=(tcs_rgbc_t){110,43,43,43};
 p.color_cal.ref[COLOR_REF_RED]=(tcs_rgbc_t){510,410,60,40};
 p.color_cal.ref[COLOR_REF_BLUE]=(tcs_rgbc_t){510,40,60,410};
 bsp_sim_set_adc(centered);bsp_sim_set_tcs(true,&p.color_cal.ref[COLOR_REF_EMPTY]);
 TEST_ASSERT_TRUE(tcs_init());TEST_ASSERT_TRUE(motor_init());
 TEST_ASSERT_TRUE(control_init(&p,true,0u));command_init(&p,false);telemetry_init(0u);
 control_background();tick();
}
void tearDown(void){}
static void geometry_is_user_measured(void){
 TEST_ASSERT_EQUAL_FLOAT(.065f,WHEEL_DIAMETER_M);TEST_ASSERT_EQUAL_FLOAT(.180f,TRACK_WIDTH_M);
 TEST_ASSERT_EQUAL_FLOAT(.245f,LINE_ARRAY_OFFSET_M);TEST_ASSERT_EQUAL_FLOAT(17.0f,LINE_SENSOR_PITCH_MM);
 TEST_ASSERT_EQUAL_FLOAT(-34.0f,line_sensor_x_mm(0,1));TEST_ASSERT_EQUAL_FLOAT(34.0f,line_sensor_x_mm(4,1));
}
static void normalization_positive_black_and_reversal(void){
 line_cfg_t cfg;line_cfg_default(&cfg);line_meas_t out;
 uint16_t right[5]={600,600,600,3500,600};
 line_process(right,&p.line_cal,&cfg,LINE_MODE_FULL,NULL,&out);
 TEST_ASSERT_TRUE(out.found);TEST_ASSERT_EQUAL_FLOAT(1.0f,out.norm[3]);TEST_ASSERT_EQUAL_FLOAT(17.0f,out.err_mm);
 cfg.order=-1;line_process(right,&p.line_cal,&cfg,LINE_MODE_FULL,NULL,&out);
 TEST_ASSERT_EQUAL_FLOAT(-17.0f,out.err_mm);
}
static void lut_identity_covers_whole_17mm_array(void){
 line_cfg_t cfg;line_cfg_default(&cfg);
 for(int i=-40;i<=40;i++)TEST_ASSERT_FLOAT_WITHIN(.0001f,(float)i,line_lut_apply(cfg.lut_true_mm,(float)i));
 TEST_ASSERT_EQUAL_FLOAT(-34.0f,cfg.lut_true_mm[0]);TEST_ASSERT_EQUAL_FLOAT(34.0f,cfg.lut_true_mm[8]);
 TEST_ASSERT_EQUAL_FLOAT(8.5f,cfg.lut_true_mm[1]-cfg.lut_true_mm[0]);
}
static void motor_test_allowed_without_voltage_calibration(void){
 TEST_ASSERT_FALSE(p.vbat_calibrated);TEST_ASSERT_TRUE(control_motors_allowed());
 TEST_ASSERT_TRUE(control_cmd_service(SVC_MOTOR,WHEEL_MASK_LEFT,15,500));tick();
 TEST_ASSERT_EQUAL(MS_SERVICE,control_mission()->state);control_cmd_stop();brakes();
 TEST_ASSERT_TRUE(control_cmd_reset());tick();TEST_ASSERT_TRUE(control_cmd_start());
 control_cmd_stop();brakes();
}
static void no_drive_when_motor_supply_missing(void){
 bsp_sim_set_vbat(0.0f);TEST_ASSERT_TRUE(control_init(&p,true,bsp_time_ms()));
 control_background();tick();
 TEST_ASSERT_TRUE(control_cal_ok());TEST_ASSERT_FALSE(p.vbat_calibrated);
 TEST_ASSERT_FALSE(control_cmd_start());TEST_ASSERT_FALSE(control_arm_autostart(0u,1000u));
 TEST_ASSERT_FALSE(control_cmd_service(SVC_MOTOR,WHEEL_MASK_LEFT,15,500));brakes();
 TEST_ASSERT_TRUE(control_cmd_service(SVC_ENC,0,0,0));tick();
 for(unsigned i=0;i<4;i++)TEST_ASSERT_EQUAL_UINT16(0u,bsp_sim_pwm((bsp_pwm_ch_t)i));
 control_cmd_stop();brakes();
}
static void voltage_calibrates_both_resistor_variants(void){
 const float dividers[2]={VBAT_DIVIDER,(100000.0f+1500.0f)/1500.0f};
 for(unsigned i=0;i<2;i++){
  bsp_sim_set_vbat(12.0f*VBAT_DIVIDER/dividers[i]);
  TEST_ASSERT_TRUE(control_vbat_calibrate(12.0f));TEST_ASSERT_TRUE(control_motors_allowed());
  TEST_ASSERT_FLOAT_WITHIN(.01f,12.0f,control_vbat());
 }
 TEST_ASSERT_FALSE(control_vbat_calibrate(NAN));TEST_ASSERT_FALSE(control_vbat_calibrate(0.0f));
}
static void battery_loss_stops_active_run(void){
 TEST_ASSERT_TRUE(control_vbat_calibrate(12.0f));TEST_ASSERT_TRUE(control_cmd_start());
 tick();TEST_ASSERT_EQUAL(MS_TO_LOAD,control_mission()->state);
 bsp_sim_set_vbat(0.0f);for(unsigned i=0;i<100;i++)tick();
 TEST_ASSERT_EQUAL(MS_ERROR,control_mission()->state);TEST_ASSERT_EQUAL(MERR_BATTERY,control_mission()->error);brakes();
}
static void ticks(unsigned n){for(unsigned i=0;i<n;i++)tick();}
static void switch_off(void){bsp_sim_set_vbat(0.0f);ticks(110u);}
static void switch_on(void){bsp_sim_set_vbat(12.0f);ticks(10u);}
static void autostart_switch_edge_runs_once_with_usb_alive(void){
 p.autostart=true;control_cmd_stop();switch_off();brakes();
 switch_on();TEST_ASSERT_TRUE(control_autostart_pending());brakes();
 ticks(110u);TEST_ASSERT_EQUAL(MS_TO_LOAD,control_mission()->state);
 control_cmd_stop();ticks(200u);TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brakes();
 switch_off();switch_on();ticks(110u);TEST_ASSERT_EQUAL(MS_TO_LOAD,control_mission()->state);
}
static void autostart_stop_cancels_countdown_until_next_cycle(void){
 p.autostart=true;switch_off();switch_on();TEST_ASSERT_TRUE(control_autostart_pending());
 bsp_sim_uart_inject("STOP\n");command_poll();ticks(200u);
 TEST_ASSERT_FALSE(control_autostart_pending());TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brakes();
}
static void autostart_zero_disables_and_enable_while_on_does_not_start(void){
 control_cmd_stop();switch_off();switch_on();ticks(150u);
 TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brakes();
 bsp_sim_uart_inject("SET autostart 1\nSAVE\n");command_poll();ticks(150u);
 TEST_ASSERT_TRUE(p.autostart);TEST_ASSERT_FALSE(control_autostart_pending());
 TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brakes();
 switch_off();switch_on();TEST_ASSERT_TRUE(control_autostart_pending());
 bsp_sim_uart_inject("SET autostart 0\nSAVE\n");command_poll();ticks(150u);
 TEST_ASSERT_FALSE(p.autostart);TEST_ASSERT_FALSE(control_autostart_pending());brakes();
 app_params_t saved;TEST_ASSERT_TRUE(params_load(&saved));TEST_ASSERT_FALSE(saved.autostart);
}
static void autostart_refuses_missing_line(void){
 const uint16_t white[5]={600,600,600,600,600};p.autostart=true;switch_off();
 bsp_sim_set_adc(white);switch_on();ticks(150u);
 TEST_ASSERT_EQUAL(MS_READY,control_mission()->state);TEST_ASSERT_FALSE(control_autostart_pending());brakes();
 bsp_sim_set_adc(centered);ticks(150u);TEST_ASSERT_EQUAL(MS_READY,control_mission()->state);brakes();
}
static void autostart_power_cycle_recovers_only_battery_fault(void){
 p.autostart=true;TEST_ASSERT_TRUE(control_cmd_start());ticks(5u);switch_off();
 TEST_ASSERT_EQUAL(MERR_BATTERY,control_mission()->error);
 switch_on();ticks(110u);TEST_ASSERT_EQUAL(MS_TO_LOAD,control_mission()->state);
 control_cmd_stop();
 /* Fault injection checks that unrelated errors require an explicit RESET. */
 mission_fault((mission_t *)control_mission(),MERR_STALL,bsp_time_ms());
 switch_off();switch_on();ticks(150u);
 TEST_ASSERT_EQUAL(MS_ERROR,control_mission()->state);TEST_ASSERT_EQUAL(MERR_STALL,control_mission()->error);brakes();
}
static void autostart_done_waits_for_fresh_switch_cycle(void){
 p.autostart=true;mission_t *m=(mission_t *)control_mission();m->state=MS_DONE;
 ticks(200u);TEST_ASSERT_EQUAL(MS_DONE,control_mission()->state);brakes();
 switch_off();switch_on();ticks(110u);TEST_ASSERT_EQUAL(MS_TO_LOAD,control_mission()->state);
}
static void autostart_short_power_dip_does_not_restart(void){
 p.autostart=true;control_cmd_stop();bsp_sim_set_vbat(0.0f);ticks(30u);
 switch_on();ticks(150u);TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brakes();
}
static void autostart_boot_uses_existing_calibration_without_voltage_cal(void){
 p.autostart=true;TEST_ASSERT_FALSE(p.vbat_calibrated);
 TEST_ASSERT_TRUE(control_arm_autostart(bsp_time_ms(),1000u));ticks(99u);brakes();
 tick();TEST_ASSERT_EQUAL(MS_TO_LOAD,control_mission()->state);
}
static void uart_stop_has_priority_and_brakes_high(void){
 TEST_ASSERT_TRUE(control_vbat_calibrate(12.0f));TEST_ASSERT_TRUE(control_cmd_start());tick();
 bsp_sim_uart_inject("STOP\n");command_poll();
 TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brakes();
 for(unsigned i=0;i<100;i++){tick();}
 TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brakes();
}
static void driver_rounds_short_isolator_pulses_and_reports_actual(void){
 TEST_ASSERT_EQUAL_FLOAT(0.0f,motor_set_pwm_pct(WHEEL_LEFT,.3f));
 TEST_ASSERT_FLOAT_WITHIN(.001f,2.0f,motor_set_pwm_pct(WHEEL_LEFT,1.5f));
 TEST_ASSERT_EQUAL_UINT16(3600u,bsp_sim_pwm(BSP_PWM_LEFT_IN1));
 TEST_ASSERT_EQUAL_UINT16(3528u,bsp_sim_pwm(BSP_PWM_LEFT_IN2));
 TEST_ASSERT_FLOAT_WITHIN(.001f,-2.0f,motor_set_pwm_pct(WHEEL_LEFT,-1.5f));
 TEST_ASSERT_EQUAL_UINT16(3528u,bsp_sim_pwm(BSP_PWM_LEFT_IN1));
 TEST_ASSERT_EQUAL_UINT16(3600u,bsp_sim_pwm(BSP_PWM_LEFT_IN2));
 motor_brake_all();brakes();
}
static void persistent_params_are_board_specific_and_crc_checked(void){
 TEST_ASSERT_TRUE(control_vbat_calibrate(12));TEST_ASSERT_TRUE(params_save(&p));
 app_params_t loaded;params_defaults(&loaded);TEST_ASSERT_TRUE(params_load(&loaded));
 TEST_ASSERT_TRUE(loaded.vbat_calibrated);TEST_ASSERT_EQUAL_FLOAT(p.vbat_gain,loaded.vbat_gain);
 app_params_t old=p;old.magic=0x41475631u;old.crc32=params_crc(&old);
 TEST_ASSERT_TRUE(bsp_flash_param_write(&old,sizeof(old)));TEST_ASSERT_FALSE(params_load(&loaded));
 old=p;old.magic=0x41475632u;old.crc32=params_crc(&old);
 TEST_ASSERT_TRUE(bsp_flash_param_write(&old,sizeof(old)));TEST_ASSERT_FALSE(params_load(&loaded));
 old=p;old.crc32^=1u;TEST_ASSERT_TRUE(bsp_flash_param_write(&old,sizeof(old)));TEST_ASSERT_FALSE(params_load(&loaded));
}
static void cal_bar_requires_three_dark_sensors(void){
 uint16_t bar[5]={600,3500,3500,3500,600};bsp_sim_set_adc(bar);
 TEST_ASSERT_TRUE(control_cmd_calibrate(CAL_LINE_BAR));for(unsigned i=0;i<50;i++)tick();
 TEST_ASSERT_FLOAT_WITHIN(.002f,2.85f,p.line_cfg.wide_sum);
 bsp_sim_set_adc(centered);TEST_ASSERT_TRUE(control_cmd_calibrate(CAL_LINE_BAR));for(unsigned i=0;i<50;i++)tick();
 TEST_ASSERT_FLOAT_WITHIN(.002f,2.85f,p.line_cfg.wide_sum); /* failed capture cannot replace prior threshold */
}
static void physical_mode_button_stops_without_restart_on_release(void){
 TEST_ASSERT_TRUE(control_vbat_calibrate(12));board_ui_init();
 TEST_ASSERT_TRUE(control_cmd_start());tick();bsp_sim_set_button(BSP_BTN_MODE,true);
 for(unsigned i=0;i<3;i++){tick();board_ui_poll_inputs();}
 TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brakes();
 bsp_sim_set_button(BSP_BTN_MODE,false);for(unsigned i=0;i<10;i++){tick();board_ui_poll_inputs();}
 TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brakes();
}
static void full_header_and_frame_have_matching_wire_schema(void){
 bsp_sim_uart_clear();telemetry_init(100u);telemetry_print_header();tick();telemetry_after_step();
 const char *text=bsp_sim_uart_output();unsigned header_commas=0u,frame_commas=0u;
 const char *head=strstr(text,"#H,F,");TEST_ASSERT_NOT_NULL(head);
 for(const char *s=head;*s&&*s!='\r'&&*s!='\n';s++)if(*s==',')header_commas++;
 const char *frame=strstr(head,"\nF,");TEST_ASSERT_NOT_NULL(frame);frame++;
 for(const char *s=frame;*s&&*s!='\r'&&*s!='\n';s++)if(*s==',')frame_commas++;
 TEST_ASSERT_EQUAL_UINT(55u,header_commas);TEST_ASSERT_EQUAL_UINT(54u,frame_commas);
}
static void sweep_uses_schematic_polarity_not_majority_time(void){
 memset(&p.line_cal,0,sizeof(p.line_cal));control_apply_params();
 TEST_ASSERT_TRUE(control_cmd_calibrate(CAL_LINE_SWEEP));
 const uint16_t white[5]={600,600,600,600,600};
 const uint16_t black[5]={3500,3500,3500,3500,3500};
 bsp_sim_set_adc(white);for(unsigned i=0;i<10;i++){tick();}
 bsp_sim_set_adc(black);for(unsigned i=0;i<490;i++){tick();}
 TEST_ASSERT_TRUE(line_cal_valid(&p.line_cal));
 for(unsigned i=0;i<5;i++){TEST_ASSERT_EQUAL_UINT16(600,p.line_cal.white[i]);TEST_ASSERT_EQUAL_UINT16(3500,p.line_cal.black[i]);}
}
static void kit_preset_changes_only_six_gains_and_keeps_calibration(void){
 p.cpr[0]=1574;p.cpr[1]=1532;p.v_ref_mps=.24f;p.autostart=true;
 p.pi_kp[0]=.4f;p.pi_ki[0]=4;p.pi_kp[1]=.5f;p.pi_ki[1]=5;p.pd_kp=.2f;p.pd_kd=.01f;
 app_params_t expected=p;
 expected.pi_kp[0]=.75978f;expected.pi_ki[0]=20.6811f;
 expected.pi_kp[1]=.71569f;expected.pi_ki[1]=18.8607f;
 expected.pd_kp=.186570f;expected.pd_kd=.036842f;
 bsp_sim_uart_inject("KIT_GAINS\n");command_poll();
 TEST_ASSERT_EQUAL_MEMORY(&expected,&p,sizeof(p));
 TEST_ASSERT_FALSE(control_autostart_pending());brakes();
}
static void kit_preset_refused_while_driving(void){
 TEST_ASSERT_TRUE(control_cmd_start());tick();app_params_t before=p;
 bsp_sim_uart_inject("KIT_GAINS\n");command_poll();
 TEST_ASSERT_EQUAL_MEMORY(&before,&p,sizeof(p));TEST_ASSERT_EQUAL(MS_TO_LOAD,control_mission()->state);
}
static void manual_speed_and_six_gains_survive_save_load_and_restart(void){
 control_cmd_stop();
 const char *lines[]={"SET v_ref 0.25\n","SET pi_kp_l 0.5\n","SET pi_ki_l 8\n",
 "SET pi_kp_r 0.6\n","SET pi_ki_r 9\n","SET pd_kp 0.17\n","SET pd_kd 0.02\n","SAVE\n"};
 for(unsigned i=0;i<sizeof(lines)/sizeof(lines[0]);i++){bsp_sim_uart_inject(lines[i]);command_poll();}
 app_params_t loaded;TEST_ASSERT_TRUE(params_load(&loaded));
 TEST_ASSERT_EQUAL_FLOAT(.25f,loaded.v_ref_mps);TEST_ASSERT_EQUAL_FLOAT(.5f,loaded.pi_kp[0]);
 TEST_ASSERT_EQUAL_FLOAT(8,loaded.pi_ki[0]);TEST_ASSERT_EQUAL_FLOAT(.6f,loaded.pi_kp[1]);
 TEST_ASSERT_EQUAL_FLOAT(9,loaded.pi_ki[1]);TEST_ASSERT_EQUAL_FLOAT(.17f,loaded.pd_kp);TEST_ASSERT_EQUAL_FLOAT(.02f,loaded.pd_kd);
 TEST_ASSERT_TRUE(control_init(&loaded,true,bsp_time_ms()));
 TEST_ASSERT_EQUAL_FLOAT(.17f,control_gains()->pd_kp);TEST_ASSERT_EQUAL_FLOAT(9,control_gains()->pi_ki[1]);
}
static void armed_guide_on_curve_does_not_fault_while_single_line_found(void){
 mission_t *m=control_mission();m->state=MS_TO_FORK;m->color=CARGO_COLOR_RED;m->station_cleared=true;
 for(unsigned i=0;i<8;i++)tick();
 const uint16_t edge[5]={600,600,800,3300,2600};bsp_sim_set_adc(edge);
 for(unsigned i=0;i<30;i++)tick();
 TEST_ASSERT_TRUE(control_snapshot()->line_found);TEST_ASSERT_EQUAL(MS_TO_FORK,m->state);
 TEST_ASSERT_EQUAL(MERR_NONE,m->error);TEST_ASSERT_TRUE(control_snapshot()->guide_valid);
}
int main(void){UNITY_BEGIN();
 RUN_TEST(geometry_is_user_measured);RUN_TEST(normalization_positive_black_and_reversal);
 RUN_TEST(lut_identity_covers_whole_17mm_array);RUN_TEST(motor_test_allowed_without_voltage_calibration);
 RUN_TEST(no_drive_when_motor_supply_missing);
 RUN_TEST(voltage_calibrates_both_resistor_variants);RUN_TEST(battery_loss_stops_active_run);
 RUN_TEST(autostart_switch_edge_runs_once_with_usb_alive);RUN_TEST(autostart_stop_cancels_countdown_until_next_cycle);
 RUN_TEST(autostart_zero_disables_and_enable_while_on_does_not_start);RUN_TEST(autostart_refuses_missing_line);
 RUN_TEST(autostart_power_cycle_recovers_only_battery_fault);RUN_TEST(autostart_done_waits_for_fresh_switch_cycle);
 RUN_TEST(autostart_short_power_dip_does_not_restart);RUN_TEST(autostart_boot_uses_existing_calibration_without_voltage_cal);
 RUN_TEST(uart_stop_has_priority_and_brakes_high);RUN_TEST(driver_rounds_short_isolator_pulses_and_reports_actual);
 RUN_TEST(persistent_params_are_board_specific_and_crc_checked);RUN_TEST(cal_bar_requires_three_dark_sensors);
 RUN_TEST(physical_mode_button_stops_without_restart_on_release);
 RUN_TEST(full_header_and_frame_have_matching_wire_schema);
 RUN_TEST(sweep_uses_schematic_polarity_not_majority_time);
 RUN_TEST(kit_preset_changes_only_six_gains_and_keeps_calibration);RUN_TEST(kit_preset_refused_while_driving);
 RUN_TEST(manual_speed_and_six_gains_survive_save_load_and_restart);
 RUN_TEST(armed_guide_on_curve_does_not_fault_while_single_line_found);return UNITY_END();}
