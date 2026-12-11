/* Offline identified plants from kit.pdf. Actual production PI and PD functions. */
#include <math.h>
#include <stdio.h>
#include <unity.h>
#include "app/app_config.h"
#include "control/pi_speed.h"
#include "control/pd_line.h"
void setUp(void){}
void tearDown(void){}
static void steps(float k,float a,float kp,float ki,const char *side){
 const float targets[]={45,88,135};
 for(unsigned j=0;j<3;j++){
  pi_speed_cfg_t cfg={kp,ki,CTRL_PERIOD_S,90,PI_AW_CONDITIONAL};pi_speed_t pi;pi_speed_init(&pi,&cfg);
  float y=0,peak=0,last_outside=0;float decay=expf(-a*CTRL_PERIOD_S);
  for(unsigned n=0;n<200;n++){
   float u=pi_speed_step(&pi,targets[j],y);y=decay*y+(k/a)*(1-decay)*u;
   if(y>peak)peak=y;
   if(fabsf(y-targets[j])>.02f*targets[j])last_outside=(float)(n+1u)*CTRL_PERIOD_S;
   TEST_ASSERT_TRUE(isfinite(y));TEST_ASSERT_LESS_OR_EQUAL_FLOAT(90.001f,fabsf(u));
  }
  float settling=last_outside+CTRL_PERIOD_S;
  printf("MODEL %s %.0f rpm: settling_2pct=%.3fs overshoot=%.3f%% final=%.3f rpm\n",
   side,(double)targets[j],(double)settling,(double)(100*(peak/targets[j]-1)),(double)y);
  /* The report's 88 rpm test is unsaturated. A 135 rpm step clips at the
   * production 90% cap and is checked against a separate 250 ms bound. */
  TEST_ASSERT_LESS_THAN_FLOAT(targets[j]<100?.2f:.25f,settling);
  TEST_ASSERT_LESS_THAN_FLOAT(1.05f*targets[j],peak);
  TEST_ASSERT_FLOAT_WITHIN(.02f*targets[j],targets[j],y);
 }
}
static void right_pi_on_identified_plant(void){steps(PLANT_RIGHT_K,PLANT_RIGHT_A,PI_RIGHT_KP,PI_RIGHT_KI,"RIGHT");}
static void left_pi_on_identified_plant(void){steps(PLANT_LEFT_K,PLANT_LEFT_A,PI_LEFT_KP,PI_LEFT_KI,"LEFT");}
static void both_pi_with_direct_quantized_encoder(void){
 const float ks[]={PLANT_LEFT_K,PLANT_RIGHT_K},as[]={PLANT_LEFT_A,PLANT_RIGHT_A};
 const float kps[]={PI_LEFT_KP,PI_RIGHT_KP},kis[]={PI_LEFT_KI,PI_RIGHT_KI};
 for(unsigned j=0;j<2;j++){
  pi_speed_cfg_t cfg={kps[j],kis[j],CTRL_PERIOD_S,90,PI_AW_CONDITIONAL};pi_speed_t pi;pi_speed_init(&pi,&cfg);
  float y=0,counts=0,last_count=0,measured=0,sum=0,decay=expf(-as[j]*CTRL_PERIOD_S);
  for(unsigned n=0;n<300;n++){
   float u=pi_speed_step(&pi,88,measured);y=decay*y+(ks[j]/as[j])*(1-decay)*u;
   counts+=y*CTRL_PERIOD_S*1496.0f/60.0f;float rounded=roundf(counts);
   measured=(rounded-last_count)*60/(1496.0f*CTRL_PERIOD_S);last_count=rounded;
   if(n>=200)sum+=measured;
   TEST_ASSERT_TRUE(isfinite(u));TEST_ASSERT_LESS_OR_EQUAL_FLOAT(90.001f,fabsf(u));
  }
  TEST_ASSERT_FLOAT_WITHIN(1.76f,88,sum/100);
 }
}
static void saturated_pi_recovers_after_speed_reduction(void){
 pi_speed_cfg_t cfg={PI_RIGHT_KP,PI_RIGHT_KI,CTRL_PERIOD_S,90,PI_AW_CONDITIONAL};pi_speed_t pi;pi_speed_init(&pi,&cfg);
 float y=0,decay=expf(-PLANT_RIGHT_A*CTRL_PERIOD_S);
 for(unsigned n=0;n<200;n++){
  float target=n<100?250:88;
  float u=pi_speed_step(&pi,target,y);y=decay*y+(PLANT_RIGHT_K/PLANT_RIGHT_A)*(1-decay)*u;
  TEST_ASSERT_LESS_OR_EQUAL_FLOAT(90.001f,fabsf(pi.integ_pct));
 }
 TEST_ASSERT_FLOAT_WITHIN(1.76f,88,y);
}
static void pd_mm_conversion_matches_metre_law_and_coordinate(void){
 pd_line_cfg_t cfg={PD_KP_DEFAULT,PD_KD_DEFAULT,.04f,.01f,20,false,0};pd_line_t pd;pd_line_init(&pd,&cfg);
 pd_line_reseed(&pd,1);float omega=pd_line_step(&pd,1.1f);
 /* PDF e2=-e_mm/1000; de2/dt=-10/1000 m/s for this sample. */
 float expected=186.570f*(-.0011f)+36.842f*(-.01f);
 TEST_ASSERT_FLOAT_WITHIN(.00001f,expected,omega);
}
static void sampled_pd_pi_cascade_at_measured_sensor_offset(void){
 const float ks[]={PLANT_LEFT_K,PLANT_RIGHT_K},as[]={PLANT_LEFT_A,PLANT_RIGHT_A};
 const float kps[]={PI_LEFT_KP,PI_RIGHT_KP},kis[]={PI_LEFT_KI,PI_RIGHT_KI};
 pi_speed_t pi[2];float rpm[2]={0,0},u[2]={0,0};
 for(unsigned w=0;w<2;w++){pi_speed_cfg_t cfg={kps[w],kis[w],.01f,90,PI_AW_CONDITIONAL};pi_speed_init(&pi[w],&cfg);}
 pd_line_cfg_t cfg={PD_KP_DEFAULT,PD_KD_DEFAULT,.04f,.01f,PD_OMEGA_LIMIT_RPS,true,20};pd_line_t pd;pd_line_init(&pd,&cfg);
 float y=.005f,theta=0,peak=0,final_error=0;
 /* Straight-line, no slip, ideal line observation; integrate motor and chassis
  * at 1 ms while calling the production controllers only every 10 ms. */
 for(unsigned n=0;n<5000;n++){
  float e=1000*(y+LINE_ARRAY_OFFSET_M*theta);
  if(fabsf(e)>peak)peak=fabsf(e);
  if(n%10u==0u){
   float omega=pd_line_step(&pd,e);
   for(unsigned w=0;w<2;w++){
    float speed=.30f+(w==0?-.5f:.5f)*TRACK_WIDTH_M*omega;
    float sp=speed*60/(3.14159265358979323846f*WHEEL_DIAMETER_M);
    u[w]=pi_speed_step(&pi[w],sp,rpm[w]);
   }
  }
  for(unsigned w=0;w<2;w++){float decay=expf(-as[w]*.001f);rpm[w]=decay*rpm[w]+ks[w]/as[w]*(1-decay)*u[w];}
  float vl=rpm[0]*3.14159265358979323846f*WHEEL_DIAMETER_M/60;
  float vr=rpm[1]*3.14159265358979323846f*WHEEL_DIAMETER_M/60;
  theta+=(vr-vl)/TRACK_WIDTH_M*.001f;y+=(vl+vr)*.5f*theta*.001f;
  final_error=e;
 }
 printf("MODEL CASCADE d=245mm v_ref=.30m/s: initial_sensor_error=5mm peak=%.4fmm final_5s=%.4fmm\n",(double)peak,(double)final_error);
 TEST_ASSERT_TRUE(isfinite(final_error));TEST_ASSERT_LESS_THAN_FLOAT(10,peak);TEST_ASSERT_LESS_THAN_FLOAT(1,fabsf(final_error));
}
int main(void){UNITY_BEGIN();RUN_TEST(right_pi_on_identified_plant);RUN_TEST(left_pi_on_identified_plant);
 RUN_TEST(both_pi_with_direct_quantized_encoder);RUN_TEST(saturated_pi_recovers_after_speed_reduction);
 RUN_TEST(pd_mm_conversion_matches_metre_law_and_coordinate);RUN_TEST(sampled_pd_pi_cascade_at_measured_sensor_offset);return UNITY_END();}
