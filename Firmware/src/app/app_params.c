#include "app/app_params.h"
#include <math.h>
#include <string.h>
#include "app/app_config.h"
#include "bsp/bsp_flash.h"
_Static_assert(sizeof(app_params_t)<=PARAM_FLASH_PAGE_SIZE,"params exceed Flash page");
_Static_assert(sizeof(app_params_t)==228u,"Kiệt17 parameter ABI changed; update host validator");
#define P(f) ((uint16_t)offsetof(app_params_t,f))
#define F(n,f,lo,hi) {n,PARAM_F32,P(f),lo,hi}
#define U(n,f,lo,hi) {n,PARAM_U8,P(f),lo,hi}
#define B(n,f) {n,PARAM_BOOL,P(f),0,1}
static const param_desc_t k_params[]={
 F("cpr_l",cpr[WHEEL_LEFT],ENCODER_CPR_MIN,ENCODER_CPR_MAX),
 F("cpr_r",cpr[WHEEL_RIGHT],ENCODER_CPR_MIN,ENCODER_CPR_MAX),
 {"enc_sign_l",PARAM_I8,P(enc_sign[WHEEL_LEFT]),-1,1},
 {"enc_sign_r",PARAM_I8,P(enc_sign[WHEEL_RIGHT]),-1,1},
 {"motor_sign_l",PARAM_I8,P(motor_sign[WHEEL_LEFT]),-1,1},
 {"motor_sign_r",PARAM_I8,P(motor_sign[WHEEL_RIGHT]),-1,1},
 {"line_order",PARAM_I8,P(line_cfg.order),-1,1},
 F("pwm_limit",pwm_limit_pct,5,MOTOR_PWM_LIMIT_MAX_PCT),
 F("line_sum_min",line_cfg.sum_min,.05f,3),
 F("line_cluster_thr",line_cfg.cluster_thr,.05f,.95f),
 F("line_wide_sum",line_cfg.wide_sum,.5f,4.5f),
 F("lut0",line_cfg.lut_true_mm[0],-60,60),F("lut1",line_cfg.lut_true_mm[1],-60,60),
 F("lut2",line_cfg.lut_true_mm[2],-60,60),F("lut3",line_cfg.lut_true_mm[3],-60,60),
 F("lut4",line_cfg.lut_true_mm[4],-60,60),F("lut5",line_cfg.lut_true_mm[5],-60,60),
 F("lut6",line_cfg.lut_true_mm[6],-60,60),F("lut7",line_cfg.lut_true_mm[7],-60,60),
 F("lut8",line_cfg.lut_true_mm[8],-60,60),
 F("pd_kp",pd_kp,0,PD_KP_MAX), F("pd_kd",pd_kd,0,PD_KD_MAX),
 F("v_ref",v_ref_mps,V_REF_MIN_MPS,V_REF_MAX_MPS),
 F("pd_omega_slew",pd_omega_slew_rps2,0,200),
 F("pd_omega_limit",pd_omega_limit_rps,.1f,5), F("pd_d_tau",pd_d_tau_s,0,.5f),B("pd_d_filter",pd_d_filter),
 F("pi_kp_l",pi_kp[WHEEL_LEFT],0,PI_KP_MAX),F("pi_ki_l",pi_ki[WHEEL_LEFT],0,PI_KI_MAX),
 F("pi_kp_r",pi_kp[WHEEL_RIGHT],0,PI_KP_MAX),F("pi_ki_r",pi_ki[WHEEL_RIGHT],0,PI_KI_MAX),
 F("color_radius",color_cfg.radius,.005f,1),F("color_margin",color_cfg.margin,0,1),
 U("color_votes",color_cfg.votes_required,1,50),U("tcs_gain",tcs_gain_x,1,60),U("tcs_integ",tcs_integ_steps,1,255),
 U("load_debounce",mission.load_debounce_ticks,1,50),U("clear_debounce",mission.clear_debounce_ticks,1,50),
 U("fork_debounce",mission.fork_debounce_ticks,1,50),U("end_debounce",mission.end_debounce_ticks,1,50),
 {"load_settle_ms",PARAM_U32,P(mission.load_settle_ms),0,10000},
 {"line_loss_ms",PARAM_U32,P(mission.line_loss_ms),10,1000},
 {"run_timeout_ms",PARAM_U32,P(mission.run_timeout_ms),1000,600000},
 B("red_left",mission.red_left),B("end_on_white",mission.end_on_white),
 F("vbat_gain",vbat_gain,VBAT_GAIN_MIN,VBAT_GAIN_MAX),
 U("telem_hz",telemetry_hz,0,TELEMETRY_MAX_HZ),B("autostart",autostart)
};
void params_defaults(app_params_t *p){
 memset(p,0,sizeof(*p));p->magic=PARAM_MAGIC;p->version=PARAM_VERSION;p->size=sizeof(*p);
 line_cal_default(&p->line_cal);line_cfg_default(&p->line_cfg);color_cal_default(&p->color_cal);color_cfg_default(&p->color_cfg);
 for(unsigned w=0;w<WHEEL_COUNT;w++){p->cpr[w]=ENCODER_CPR_DEFAULT;p->enc_sign[w]=1;p->motor_sign[w]=1;}
 p->pwm_limit_pct=MOTOR_PWM_LIMIT_DEFAULT_PCT;p->pd_kp=PD_KP_DEFAULT;p->pd_kd=PD_KD_DEFAULT;
 p->pd_omega_limit_rps=PD_OMEGA_LIMIT_RPS;p->pd_d_tau_s=PD_D_FILTER_TAU_S;p->pd_d_filter=true;
 p->pd_omega_slew_rps2=PD_OMEGA_SLEW_DEFAULT_RPS2;
 p->pi_kp[WHEEL_LEFT]=PI_LEFT_KP;p->pi_ki[WHEEL_LEFT]=PI_LEFT_KI;
 p->pi_kp[WHEEL_RIGHT]=PI_RIGHT_KP;p->pi_ki[WHEEL_RIGHT]=PI_RIGHT_KI;
 p->v_ref_mps=V_REF_DEFAULT_MPS;
 mission_cfg_default(&p->mission);p->telemetry_hz=TELEMETRY_DEFAULT_HZ;p->autostart=AUTOSTART_DEFAULT!=0;
 p->vbat_gain=1.0f;p->vbat_calibrated=false;
 p->tcs_gain_x=TCS_GAIN_X_DEFAULT;p->tcs_integ_steps=TCS_INTEG_STEPS_DEFAULT;p->crc32=params_crc(p);
}
uint32_t params_crc_bytes(const void *block,size_t len){
 const uint8_t *d=block;uint32_t crc=0xffffffffu;
 for(size_t i=0;i<len;i++){crc^=d[i];for(unsigned b=0;b<8;b++)crc=(crc>>1)^(0xedb88320u&(0u-(crc&1u)));}return ~crc;
}
uint32_t params_crc(const app_params_t *p){return params_crc_bytes(p,offsetof(app_params_t,crc32));}
size_t params_count(void){return sizeof(k_params)/sizeof(k_params[0]);}
const param_desc_t *params_desc(size_t i){return i<params_count()?&k_params[i]:NULL;}
const param_desc_t *params_find(const char *n){for(size_t i=0;i<params_count();i++)if(strcmp(n,k_params[i].name)==0)return &k_params[i];return NULL;}
float params_get(const app_params_t *p,const param_desc_t *d){
 const uint8_t *b=(const uint8_t*)p+d->offset;
 switch(d->type){case PARAM_F32:{float v;memcpy(&v,b,4);return v;}case PARAM_I8:{int8_t v;memcpy(&v,b,1);return v;}
 case PARAM_U8:return *b;case PARAM_U32:{uint32_t v;memcpy(&v,b,4);return (float)v;}case PARAM_BOOL:{bool v;memcpy(&v,b,sizeof(v));return v?1:0;}default:return 0;}
}
bool params_set(app_params_t *p,const param_desc_t *d,float v){
 if(!d||!isfinite(v)||v<d->min||v>d->max)return false;
 if(d->type!=PARAM_F32&&v!=truncf(v))return false;
 if(d->type==PARAM_I8&&v!=-1&&v!=1)return false;
 if(d->offset==P(tcs_gain_x)&&v!=1&&v!=4&&v!=16&&v!=60)return false;
 if(d->offset>=P(line_cfg.lut_true_mm[0])&&d->offset<=P(line_cfg.lut_true_mm[LINE_LUT_POINTS-1])){
 unsigned i=(d->offset-P(line_cfg.lut_true_mm[0]))/sizeof(float);
 if((i>0&&v<=p->line_cfg.lut_true_mm[i-1])||(i+1<LINE_LUT_POINTS&&v>=p->line_cfg.lut_true_mm[i+1]))return false;
 }
 if(d->offset==P(vbat_gain)&&v!=p->vbat_gain)p->vbat_calibrated=false;
 uint8_t *b=(uint8_t*)p+d->offset;
 switch(d->type){case PARAM_F32:memcpy(b,&v,4);break;case PARAM_I8:{int8_t x=(int8_t)v;memcpy(b,&x,1);break;}
 case PARAM_U8:{uint8_t x=(uint8_t)v;memcpy(b,&x,1);break;}case PARAM_U32:{uint32_t x=(uint32_t)v;memcpy(b,&x,4);break;}
 case PARAM_BOOL:{bool x=v!=0;memcpy(b,&x,sizeof(x));break;}default:return false;}return true;
}
static bool valid(const app_params_t *p){
 for(size_t i=0;i<params_count();i++){float v=params_get(p,&k_params[i]);if(!isfinite(v)||v<k_params[i].min||v>k_params[i].max)return false;
 if(k_params[i].type==PARAM_I8&&v!=-1&&v!=1)return false;}
 if(!isfinite(p->color_cfg.bright_weight)||p->color_cfg.bright_weight<=0||p->color_cfg.bright_weight>2)return false;
 for(unsigned i=1;i<LINE_LUT_POINTS;i++)if(p->line_cfg.lut_true_mm[i]<=p->line_cfg.lut_true_mm[i-1])return false;
 return p->tcs_gain_x==1||p->tcs_gain_x==4||p->tcs_gain_x==16||p->tcs_gain_x==60;
}
bool params_load(app_params_t *p){
 const app_params_t *raw=bsp_flash_param_ptr();
 if(raw->magic!=PARAM_MAGIC||raw->version!=PARAM_VERSION||raw->size!=sizeof(*p))return false;
 app_params_t candidate;memcpy(&candidate,raw,sizeof(candidate));
 if(candidate.crc32!=params_crc(&candidate)||!valid(&candidate))return false;
 *p=candidate;return true;
}
bool params_save(app_params_t *p){if(!valid(p))return false;p->magic=PARAM_MAGIC;p->version=PARAM_VERSION;p->size=sizeof(*p);p->crc32=params_crc(p);return bsp_flash_param_write(p,sizeof(*p));}
