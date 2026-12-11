/* KiệtPCB physical START/STOP and optional OLED; does not change PD/PI. */
#include "app/board_ui.h"
#include "app/control_loop.h"
#include "bsp/bsp_gpio.h"
#include "bsp/bsp_system.h"
#include "drivers/oled_text.h"
#include "common/fmt.h"
#include <string.h>
static struct {bool stable[2],sample[2];uint8_t count[2];uint32_t input_ms,display_ms;} ui;
void board_ui_init(void)
{
 memset(&ui,0,sizeof(ui));
 /* A button held at power-up is not a new START request. */
 for(unsigned i=0;i<2;i++)ui.stable[i]=ui.sample[i]=bsp_button_pressed((bsp_button_t)i);
 (void)oled_init(OLED_TYPE_SH1106);
}
void board_ui_poll_inputs(void)
{
 uint32_t now=bsp_time_ms();if(now-ui.input_ms<10u)return;ui.input_ms=now;
 for(unsigned i=0;i<2;i++){
  bool value=bsp_button_pressed((bsp_button_t)i);
  if(value!=ui.sample[i]){ui.sample[i]=value;ui.count[i]=1u;}else if(ui.count[i]<3u)ui.count[i]++;
  if(ui.count[i]<3u||value==ui.stable[i])continue;
  ui.stable[i]=value;if(!value)continue;
  mission_state_t st=control_mission()->state;
  bool busy=mission_is_moving_state(st)||st==MS_WAIT_LOAD||st==MS_CLASSIFY||st==MS_SERVICE||st==MS_CALIB||control_autostart_pending();
  if(i==BSP_BTN_MODE||busy){control_cmd_stop();continue;}
  if(st==MS_STOP||st==MS_DONE||st==MS_ERROR)(void)control_cmd_reset();
  else if(st==MS_READY)(void)control_cmd_start();
 }
}
static void row(unsigned n,const char *s){oled_clear_eol((uint8_t)n,0,false);oled_print((uint8_t)n,0,s,false);}
void board_ui_service(void)
{
 uint32_t now=bsp_time_ms();const control_snapshot_t *s=control_snapshot();
 bsp_led_set(BSP_LED_FAULT,s->state==MS_ERROR);
 bsp_led_set(BSP_LED_HEARTBEAT,(now/500u)%2u!=0u);
 if(now-ui.display_ms>=200u){
  ui.display_ms=now;char b[24];fmt_t f;
  row(0,"KIET17 PD / PI");row(1,mission_state_name(control_mission()->state));
  row(2,mission_error_name(control_mission()->error));
  fmt_init(&f,b,sizeof(b));fmt_str(&f,"BAT ");fmt_fixed(&f,control_vbat(),2);fmt_str(&f,"V");fmt_end(&f);row(3,b);
  fmt_init(&f,b,sizeof(b));fmt_str(&f,"e ");fmt_fixed(&f,s->e_meas_mm,1);fmt_str(&f," mm");fmt_end(&f);row(4,b);
  row(5,battery_state_name(control_battery_state()));
  row(6,"START=reset/go");row(7,"MODE=STOP");
 }
 if(!control_step_pending())(void)oled_service();
}
