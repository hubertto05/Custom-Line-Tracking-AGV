#include "app/command.h"
#include <math.h>
#include <string.h>
#include "app/app_config.h"
#include "app/control_loop.h"
#include "app/telemetry.h"
#include "bsp/bsp_system.h"
#include "bsp/bsp_uart.h"
#include "bsp/bsp_adc.h"
#include "bsp/bsp_enc.h"
#include "bsp/bsp_i2c.h"
#include "bsp/bsp_gpio.h"
#include "common/fmt.h"
#include "drivers/tcs34725.h"
#define REPLY_MAX 256u
#define CMD_MAX_TOKENS 5u
static struct {
 app_params_t *params;
 bool from_flash;
 char line[CMD_LINE_MAX];
 uint32_t len;
 bool overflow;
 bool listing_params;
 size_t list_cursor;
 uint32_t rx_overflows;
 bool discard_rx;
} s_cmd;
static void reply(const char *a,const char *b){char out[REPLY_MAX];fmt_t f;fmt_init(&f,out,sizeof(out));fmt_str(&f,a);fmt_str(&f,b);fmt_end(&f);telemetry_send_line(out);}
static void ok(const char *s){reply("#OK ",s);}static void err(const char *s){reply("#ERR ",s);}
static void upper(char *s){for(;*s;s++)if(*s>='a'&&*s<='z')*s=(char)(*s-'a'+'A');}
static void lower(char *s){for(;*s;s++)if(*s>='A'&&*s<='Z')*s=(char)(*s-'A'+'a');}
static bool configurable(void){if(!mission_is_configurable(control_mission())){err("only while braked in IDLE/READY/DONE/STOP");return false;}return true;}
static uint32_t tokenize(char *line,char *tok[CMD_MAX_TOKENS]){uint32_t n=0;char *p=line;while(*p&&n<CMD_MAX_TOKENS){while(*p==' '||*p=='\t'||*p==',')*p++=0;if(!*p)break;tok[n++]=p;while(*p&&*p!=' '&&*p!='\t'&&*p!=',')p++;}return n;}
static void param_line(const param_desc_t *d){char b[REPLY_MAX];fmt_t f;fmt_init(&f,b,sizeof(b));fmt_str(&f,"#P,");fmt_str(&f,d->name);fmt_char(&f,',');fmt_fixed(&f,params_get(s_cmd.params,d),6);fmt_end(&f);telemetry_send_line(b);}
static void gains(void){
 const control_gains_t *g=control_gains();char b[REPLY_MAX];fmt_t f;
 fmt_init(&f,b,sizeof(b));fmt_str(&f,"#GAINS PI kp_l=");fmt_fixed(&f,g->pi_kp[WHEEL_LEFT],6);fmt_str(&f," ki_l=");fmt_fixed(&f,g->pi_ki[WHEEL_LEFT],6);fmt_str(&f," kp_r=");fmt_fixed(&f,g->pi_kp[WHEEL_RIGHT],6);fmt_str(&f," ki_r=");fmt_fixed(&f,g->pi_ki[WHEEL_RIGHT],6);fmt_str(&f," units=%PWM/rpm,%PWM/(rpm*s)");fmt_end(&f);telemetry_send_line(b);
 fmt_init(&f,b,sizeof(b));fmt_str(&f,"#GAINS PD omega_radps kp=");fmt_fixed(&f,g->pd_kp,6);fmt_str(&f," kd=");fmt_fixed(&f,g->pd_kd,6);fmt_str(&f," units=(rad/s)/mm,(rad/s)/(mm/s) d_filter=");fmt_u32(&f,s_cmd.params->pd_d_filter);fmt_str(&f," tau_s=");fmt_fixed(&f,s_cmd.params->pd_d_tau_s,3);fmt_str(&f," omega_slew_rps2=");fmt_fixed(&f,s_cmd.params->pd_omega_slew_rps2,3);fmt_end(&f);telemetry_send_line(b);
}
static void status(void){
 const control_snapshot_t *s=control_snapshot();const mission_t *m=control_mission();const app_params_t *p=s_cmd.params;char b[REPLY_MAX];fmt_t f;
 fmt_init(&f,b,sizeof(b));fmt_str(&f,"#STATUS state=");fmt_str(&f,mission_state_name(m->state));fmt_str(&f," error=");fmt_str(&f,mission_error_name(m->error));fmt_str(&f," cal_line=");fmt_u32(&f,line_cal_valid(&p->line_cal));fmt_str(&f," cal_color=");fmt_u32(&f,color_cal_valid(&p->color_cal));fmt_str(&f," tcs=");fmt_u32(&f,control_color_sensor_ok());fmt_str(&f," params_v=");fmt_u32(&f,p->version);fmt_str(&f," source=");fmt_str(&f,s_cmd.from_flash?"flash":"defaults");fmt_end(&f);telemetry_send_line(b);
 fmt_init(&f,b,sizeof(b));fmt_str(&f,"#STATUS v_task_mps=");fmt_fixed(&f,p->v_ref_mps,3);fmt_str(&f," v_ref_mps=");fmt_fixed(&f,s->v_ref_mps,3);fmt_str(&f," omega_limit_eff_radps=");fmt_fixed(&f,fminf(p->pd_omega_limit_rps,2.0f*p->v_ref_mps/TRACK_WIDTH_M),6);fmt_str(&f," red_branch=");fmt_str(&f,p->mission.red_left?"LEFT":"RIGHT");fmt_str(&f," blue_branch=");fmt_str(&f,p->mission.red_left?"RIGHT":"LEFT");fmt_str(&f," end_on_white=");fmt_u32(&f,p->mission.end_on_white);fmt_str(&f," autostart_pending=");fmt_u32(&f,control_autostart_pending());fmt_end(&f);telemetry_send_line(b);
 fmt_init(&f,b,sizeof(b));fmt_str(&f,"#STATUS dt_us=");fmt_u32(&f,s->dt_us);fmt_str(&f," loop_us=");fmt_u32(&f,s->loop_us);fmt_str(&f," overruns=");fmt_u32(&f,s->overruns);fmt_str(&f," tx_drop=");fmt_u32(&f,bsp_uart_tx_dropped());fmt_str(&f," reset=");fmt_u32(&f,bsp_reset_cause());fmt_str(&f," opto_inv=");fmt_u32(&f,MOTOR_OPTO_INVERTED);fmt_str(&f," aw=conditional");fmt_end(&f);telemetry_send_line(b);
 fmt_init(&f,b,sizeof(b));fmt_str(&f,"#PD_RUN ticks=");fmt_u32(&f,s->run_control_ticks);fmt_str(&f," e_max_mm=");fmt_fixed(&f,s->run_e_max_mm,6);fmt_str(&f," ge3_ticks=");fmt_u32(&f,s->run_e_ge3_ticks);fmt_str(&f," unknown_ticks=");fmt_u32(&f,s->run_guide_unknown_ticks);fmt_end(&f);telemetry_send_line(b);gains();
}
static void vbat_read(void){
 const app_params_t *p=s_cmd.params;uint16_t pos=0u,neg=0u;bsp_adc_read_vbat_raw(&pos,&neg);
 char b[REPLY_MAX];fmt_t f;fmt_init(&f,b,sizeof(b));fmt_str(&f,"#VBAT raw_pos=");fmt_u32(&f,pos);
 fmt_str(&f," raw_neg=");fmt_u32(&f,neg);fmt_str(&f," vbat=");fmt_fixed(&f,control_vbat(),3);
 fmt_str(&f," state=");fmt_str(&f,battery_state_name(control_battery_state()));fmt_str(&f," gain=");fmt_fixed(&f,p->vbat_gain,6);
 fmt_str(&f," calibrated=");fmt_u32(&f,p->vbat_calibrated);fmt_str(&f," pwm_unit=actual_duty_percent");fmt_end(&f);telemetry_send_line(b);
}
static void diag(void){
 telemetry_send_line("#BOARD KIET17 rear differential drive; no steering servo; ADuM1200 noninverting");
 telemetry_send_line("#RELEASE CURVE_FIX_20261208; manual v_ref / PI / PD; saved gains kept");
 telemetry_send_line("#MODEL kit.pdf: RIGHT G=42.405/(s+26.353), LEFT G=44.13/(s+27.22), rpm/duty_percent");
 telemetry_send_line("#MODEL PDF d=220mm; measured hardware d=245mm retained; PD per-mm conversion applied");
 telemetry_send_line("#GEOMETRY wheel_D_mm=65 track_mm=180 sensor_from_rear_axle_mm=245 pitch_mm=17 row_span_mm=68");
 telemetry_send_line("#SENSOR x_mm=-34,-17,0,17,34 before line_order; 3.3V analog TCRT5000");
 vbat_read();status();
}
static void enc_diag(void){
 for(uint8_t c=0u;c<BSP_ENC_CONNECTORS;c++){
  bsp_enc_diag_t d;bsp_enc_diag_get(c,&d);char b[REPLY_MAX];fmt_t f;fmt_init(&f,b,sizeof(b));
  fmt_str(&f,"#ENC_DIAG connector=");fmt_u32(&f,c+3u);fmt_str(&f," captures_A=");fmt_u32(&f,d.captures[0]);
  fmt_str(&f," captures_B=");fmt_u32(&f,d.captures[1]);fmt_str(&f," toggles_A=");fmt_u32(&f,d.toggles[0]);
  fmt_str(&f," toggles_B=");fmt_u32(&f,d.toggles[1]);fmt_end(&f);telemetry_send_line(b);
 }
}
static void line_read(void){const control_snapshot_t *s=control_snapshot();char b[REPLY_MAX];fmt_t f;fmt_init(&f,b,sizeof(b));fmt_str(&f,"#LINE raw=");for(unsigned i=0;i<LINE_SENSOR_COUNT;i++){fmt_u32(&f,s->raw[i]);fmt_char(&f,' ');}fmt_str(&f,"norm=");for(unsigned i=0;i<LINE_SENSOR_COUNT;i++){fmt_fixed(&f,s->norm[i],3);fmt_char(&f,' ');}fmt_str(&f," e_raw_mm=");fmt_fixed(&f,s->e_raw_mm,3);fmt_str(&f," e_pd_mm=");fmt_fixed(&f,s->e_pd_mm,3);fmt_str(&f," found=");fmt_u32(&f,s->line_found);fmt_str(&f," guide_phase=");fmt_u32(&f,s->guide_phase);fmt_str(&f," guide_method=");fmt_u32(&f,s->guide_method);fmt_str(&f," guide_valid=");fmt_u32(&f,s->guide_valid);fmt_end(&f);telemetry_send_line(b);}
static void color_read(void){const tcs_rgbc_t *s=control_color_raw();const color_result_t *r=control_color_result();char b[REPLY_MAX];fmt_t f;fmt_init(&f,b,sizeof(b));fmt_str(&f,"#COLOR C,R,G,B=");fmt_u32(&f,s->c);fmt_char(&f,',');fmt_u32(&f,s->r);fmt_char(&f,',');fmt_u32(&f,s->g);fmt_char(&f,',');fmt_u32(&f,s->b);fmt_str(&f," present=");fmt_u32(&f,r->present);fmt_str(&f," color=");fmt_u32(&f,r->color);fmt_str(&f," d_empty=");fmt_fixed(&f,r->d_empty,4);fmt_str(&f," d_red=");fmt_fixed(&f,r->d_red,4);fmt_str(&f," d_blue=");fmt_fixed(&f,r->d_blue,4);fmt_end(&f);telemetry_send_line(b);}
static void cal(cal_kind_t k){if(configurable()){if(control_cmd_calibrate(k))ok("calibration started; SAVE after DONE");else err("calibration refused; check TCS");}}
static void service(service_kind_t k,char *w,const char *value,const char *ms){
 uint8_t mask=0;float v=0,t=0;
 if(k!=SVC_ENC){if(!w||!value||!ms){err("usage TEST L|R|B value ms");return;}upper(w);if(!strcmp(w,"L"))mask=WHEEL_MASK_LEFT;else if(!strcmp(w,"R"))mask=WHEEL_MASK_RIGHT;else if(!strcmp(w,"B"))mask=WHEEL_MASK_LEFT|WHEEL_MASK_RIGHT;else {err("wheel must L/R/B");return;}
 if(!fmt_parse_float(value,&v)||!fmt_parse_float(ms,&t)||!isfinite(v)||!isfinite(t)||t<1||t>MOTOR_TEST_MAX_MS||truncf(t)!=t){err("invalid value/time; max 3000ms");return;}}
 if(configurable()){if(k==SVC_ENC)bsp_enc_diag_reset();if(control_cmd_service(k,mask,v,(uint32_t)t))ok("test started; STOP aborts");else err("test refused; check limits and motor power; VBAT");}
}
void command_execute(char *line){
 char *tok[CMD_MAX_TOKENS]={0};uint32_t n=tokenize(line,tok);if(!n)return;upper(tok[0]);char *c=tok[0],*a=n>1?tok[1]:NULL,*b=n>2?tok[2]:NULL,*d=n>3?tok[3]:NULL;
 if(!strcmp(c,"STOP")){s_cmd.listing_params=false;control_cmd_stop();ok("STOP brake");}
 else if(!strcmp(c,"START")){if(control_cmd_start())ok("START");else {err("START needs READY, calibration, TCS, line and motor power OK; STATUS / VBAT");status();line_read();vbat_read();}}
 else if(!strcmp(c,"RESET")){if(control_cmd_reset())ok("RESET to wait; START required");else err("RESET refused");}
 else if(!strcmp(c,"HELP")){
 telemetry_send_line("#HELP START STOP RESET STATUS GAINS GET [name] SET name value SAVE LOAD DEFAULTS");
 telemetry_send_line("#HELP LINE COLOR CAL_SWEEP CAL_WHITE CAL_BLACK COLOR_DARK COLOR_EMPTY COLOR_RED COLOR_BLUE");
 telemetry_send_line("#HELP TELEM hz [FULL|SPEED|LINE] MOTOR_TEST L|R|B pct ms SPEED_TEST L|R|B rpm ms ENC_TEST");
 telemetry_send_line("#HELP DIAG VBAT VBAT_CAL volts CAL_BAR ENC_DIAG I2C_SCAN");
 telemetry_send_line("#HELP KIT_GAINS: load six kit.pdf PI/PD gains into RAM while braked; SAVE explicit; no calibration reset");
 telemetry_send_line("#HELP SET v_ref 0.10..0.50 m/s while braked; SET gains manually; SAVE to keep");
 telemetry_send_line("#HELP SET pd_omega_slew 0..200 rad/s^2; 0 disables; turn braking uses 4x rate");
 telemetry_send_line("#HELP KF/EKF/AUTO/SURVEY/approach/position correction removed; no automatic gain tuning");}
 else if(!strcmp(c,"STATUS")){status();vbat_read();}
 else if(!strcmp(c,"DIAG"))diag();
 else if(!strcmp(c,"VBAT"))vbat_read();
 else if(!strcmp(c,"ENC_DIAG"))enc_diag();
 else if(!strcmp(c,"I2C_SCAN")){
  if(configurable()){
   telemetry_send_line(bsp_i2c_probe(0x29u)?"#I2C 0x29 TCS found":"#I2C 0x29 TCS missing");
   telemetry_send_line(bsp_i2c_probe(0x3cu)?"#I2C 0x3C found":"#I2C 0x3C missing");
  }
 }
 else if(!strcmp(c,"VBAT_CAL")){
  float volts=0.0f;if(!a||!fmt_parse_float(a,&volts)){err("VBAT_CAL measured_volts, 6..13");return;}
  if(configurable()){
   if(control_vbat_calibrate(volts)){vbat_read();ok("VBAT_CAL RAM; SAVE to keep");}
   else err("VBAT_CAL refused; check battery, ADC wiring and measured voltage");
  }
 }
 else if(!strcmp(c,"CAL_BAR"))cal(CAL_LINE_BAR);
 else if(!strcmp(c,"GAINS")){if(a)err("AUTO/MAN selection removed; use SET gains while braked");else gains();}
 else if(!strcmp(c,"KIT_GAINS")){
  if(configurable()){
   s_cmd.params->pi_kp[WHEEL_LEFT]=PI_LEFT_KP;s_cmd.params->pi_ki[WHEEL_LEFT]=PI_LEFT_KI;
   s_cmd.params->pi_kp[WHEEL_RIGHT]=PI_RIGHT_KP;s_cmd.params->pi_ki[WHEEL_RIGHT]=PI_RIGHT_KI;
   s_cmd.params->pd_kp=PD_KP_DEFAULT;s_cmd.params->pd_kd=PD_KD_DEFAULT;
   control_apply_params();gains();ok("KIT_GAINS RAM; manual SET allowed; SAVE to keep");
  }
 }
 else if(!strcmp(c,"GET")){
  s_cmd.listing_params=false;
  if(!a){
   /* Stream one parameter per poll, only when a whole reply fits the TX ring. */
   s_cmd.list_cursor=0;
   s_cmd.listing_params=true;
  }else {
   lower(a);
   const param_desc_t *q=params_find(a);
   if(q)param_line(q);
   else err("unknown or removed parameter; GET lists active names");
  }
 }
 else if(!strcmp(c,"SET")){
 float v=0;if(!a||!b||!fmt_parse_float(b,&v)||!isfinite(v)){err("usage SET name finite_value");return;}if(!configurable())return;lower(a);const param_desc_t *q=params_find(a);
 if(!q){err("unknown or removed parameter; GET lists active names");return;}float old=params_get(s_cmd.params,q);if(!params_set(s_cmd.params,q,v)){err("invalid value/range");return;}
 if((!strcmp(a,"tcs_gain")||!strcmp(a,"tcs_integ"))&&old!=v){s_cmd.params->color_cal.valid_mask=0;telemetry_send_line("#NOTICE TCS exposure changed: repeat COLOR_DARK/EMPTY/RED/BLUE then SAVE");}
 control_apply_params();telemetry_configure(s_cmd.params->telemetry_hz,telemetry_profile());param_line(q);ok("SET RAM; autostart cancelled; SAVE to keep");}
 else if(!strcmp(c,"SAVE")){if(configurable()){if(params_save(s_cmd.params)){s_cmd.from_flash=true;ok("SAVE");}else err("Flash write or parameter validation failed");}}
 else if(!strcmp(c,"LOAD")){if(configurable()){if(params_load(s_cmd.params)){s_cmd.from_flash=true;control_apply_params();telemetry_configure(s_cmd.params->telemetry_hz,telemetry_profile());ok("LOAD");}else err("Flash invalid; RAM unchanged");}}
 else if(!strcmp(c,"DEFAULTS")){if(configurable()){params_defaults(s_cmd.params);s_cmd.from_flash=false;control_apply_params();ok("DEFAULTS RAM; calibrations cleared; SAVE explicit");}}
 else if(!strcmp(c,"CAL_WHITE"))cal(CAL_LINE_WHITE);else if(!strcmp(c,"CAL_BLACK"))cal(CAL_LINE_BLACK);else if(!strcmp(c,"CAL_SWEEP"))cal(CAL_LINE_SWEEP);
 else if(!strcmp(c,"COLOR_DARK"))cal(CAL_COLOR_DARK);else if(!strcmp(c,"COLOR_EMPTY"))cal(CAL_COLOR_EMPTY);else if(!strcmp(c,"COLOR_RED"))cal(CAL_COLOR_RED);else if(!strcmp(c,"COLOR_BLUE"))cal(CAL_COLOR_BLUE);
 else if(!strcmp(c,"LINE"))line_read();else if(!strcmp(c,"COLOR"))color_read();
 else if(!strcmp(c,"TCS_DUMP")){if(configurable()){uint32_t e,f;control_color_diag(&e,&f);char out[100];fmt_t x;fmt_init(&x,out,sizeof(out));fmt_str(&x,"#TCS i2c_errors=");fmt_u32(&x,e);fmt_str(&x," fresh_samples=");fmt_u32(&x,f);fmt_end(&x);telemetry_send_line(out);color_read();}}
 else if(!strcmp(c,"TELEM")){float hz=0;if(!a||!fmt_parse_float(a,&hz)||!isfinite(hz)||hz<0||hz>TELEMETRY_MAX_HZ||hz!=truncf(hz)){err("TELEM hz(0..100) [FULL|SPEED|LINE]");return;}telem_profile_t p=telemetry_profile();if(b){upper(b);if(!strcmp(b,"FULL"))p=TELEM_FULL;else if(!strcmp(b,"SPEED"))p=TELEM_SPEED;else if(!strcmp(b,"LINE"))p=TELEM_LINE;else {err("invalid profile");return;}}telemetry_configure((uint8_t)hz,p);telemetry_print_header();ok("TELEM");}
 else if(!strcmp(c,"MOTOR_TEST"))service(SVC_MOTOR,a,b,d);else if(!strcmp(c,"SPEED_TEST"))service(SVC_SPEED,a,b,d);else if(!strcmp(c,"ENC_TEST"))service(SVC_ENC,NULL,NULL,NULL);
 else if(!strcmp(c,"SURVEY"))err("SURVEY removed: station/fork/end use sensor events, no fixed coordinates");
 else err("unknown command; HELP");
}
void command_init(app_params_t *p,bool flash){
 memset(&s_cmd,0,sizeof(s_cmd));
 s_cmd.params=p;
 s_cmd.from_flash=flash;
 s_cmd.rx_overflows=bsp_uart_rx_overflows();
}
void command_poll(void){
 uint32_t rx_overflows=bsp_uart_rx_overflows();
 if(rx_overflows!=s_cmd.rx_overflows){
  s_cmd.rx_overflows=rx_overflows;
  s_cmd.discard_rx=true;
  s_cmd.listing_params=false;
  s_cmd.len=0;
  s_cmd.overflow=false;
  control_cmd_stop();
  err("RX overflow: braked; resend commands after RX is quiet");
 }
 /* Bound work under continuous RX; one full maximum command fits each pass. */
 for(unsigned budget=0;budget<CMD_LINE_MAX;budget++){
 int ch=bsp_uart_getc();
 if(ch<0){s_cmd.discard_rx=false;break;}
 /* An overflow can lose bytes from STOP or corrupt another command. Discard
  * the whole queued burst before accepting a new command, while braked. */
 if(s_cmd.discard_rx)continue;
 if(ch=='\n'||ch=='\r'){if(s_cmd.len&&!s_cmd.overflow){s_cmd.line[s_cmd.len]=0;command_execute(s_cmd.line);}else if(s_cmd.overflow)err("line too long");s_cmd.len=0;s_cmd.overflow=false;}
 else if(ch=='\b'||ch==0x7f){if(s_cmd.len)s_cmd.len--;}
 else if(ch<0x20||ch>0x7e){}else if(s_cmd.len<CMD_LINE_MAX-1)s_cmd.line[s_cmd.len++]=(char)ch;else s_cmd.overflow=true;}
 /* RX, including STOP, always runs before deferred GET output. Other tasks
  * regain control after at most one parameter is formatted and queued. */
 if(s_cmd.listing_params&&bsp_uart_tx_free()>=REPLY_MAX+2u){
  if(s_cmd.list_cursor<params_count()){
   param_line(params_desc(s_cmd.list_cursor));
   s_cmd.list_cursor++;
  }else {
   s_cmd.listing_params=false;
   ok("GET");
  }
 }
}
