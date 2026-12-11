/** Motor brake is established before any peripheral initialization. */
#include "app/app_config.h"
#include "app/app_params.h"
#include "app/command.h"
#include "app/control_loop.h"
#include "app/startup_policy.h"
#include "app/telemetry.h"
#include "app/board_ui.h"
#include "common/fmt.h"
#include "bsp/bsp_adc.h"
#include "bsp/bsp_enc.h"
#include "bsp/bsp_i2c.h"
#include "bsp/bsp_iwdg.h"
#include "bsp/bsp_system.h"
#include "bsp/bsp_tick.h"
#include "bsp/bsp_uart.h"
#include "drivers/motor_drv8871.h"
#include "drivers/tcs34725.h"
static app_params_t s_params;
int main(void)
{
 if(!bsp_system_init())bsp_fatal();
 bsp_gpio_init();
 if(!bsp_clock_init())bsp_fatal();
 if(!motor_init())bsp_fatal();
 bool uart_ok=bsp_uart_init(UART_BAUD),enc_ok=bsp_enc_init(),adc_ok=bsp_adc_init(),i2c_ok=bsp_i2c_init();
 bool tcs_ok=i2c_ok&&tcs_init();if(!uart_ok||!enc_ok||!adc_ok)bsp_fatal();
 params_defaults(&s_params);bool flash=params_load(&s_params);
 (void)control_init(&s_params,tcs_ok,bsp_time_ms());telemetry_init(s_params.telemetry_hz);command_init(&s_params,flash);
 board_ui_init();
 char banner[128];fmt_t f;fmt_init(&f,banner,sizeof(banner));fmt_str(&f,"#AGV KIET17 CURVE_FIX_20261208 / manual v_ref PI PD, v_ref=");fmt_fixed(&f,s_params.v_ref_mps,3);fmt_str(&f," m/s. HELP");fmt_end(&f);telemetry_send_line(banner);
 if(!tcs_ok)telemetry_send_line("#WARN TCS not found: autonomous mission disabled");
 if(!flash)telemetry_send_line("#WARN no saved calibration: calibrate and SAVE");
 telemetry_print_header();
 if(startup_may_autostart(bsp_reset_cause())&&control_arm_autostart(bsp_time_ms(),AUTOSTART_DELAY_MS))
  telemetry_send_line("#AUTOSTART armed for power-on in 1s; STOP cancels");
 if(!bsp_iwdg_init(WATCHDOG_TIMEOUT_MS)||!bsp_tick_init(CTRL_PERIOD_US,control_tick_isr))bsp_fatal();
 bsp_tick_start();
 for(;;){
  /* UART parser is bounded; STOP is handled before the pending control step. */
  command_poll();board_ui_poll_inputs();
  if(control_step_pending()){control_step();bsp_iwdg_kick();telemetry_after_step();}
  control_background();telemetry_service();board_ui_service();
 }
}
