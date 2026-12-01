#include "robot_motion_config_v1.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void put16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static void put32(uint8_t *p,uint32_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);p[2]=(uint8_t)(v>>16);p[3]=(uint8_t)(v>>24);}
static void putf(uint8_t *p,float f){uint32_t b;memcpy(&b,&f,4);put32(p,b);}
static void make_header(uint8_t *p,uint8_t cmd){memset(p,0,ROBOT_MOTION_CONFIG_WIRE_SIZE);p[0]=1;p[1]=ROBOT_MOTION_TYPE_CONFIG_COMMAND;put16(p+4,ROBOT_MOTION_CONFIG_BODY_SIZE);put32(p+8,0x1234);p[12]=cmd;}
static void test_defaults_and_validation(void){
 RobotMotionConfig c; RobotMotionConfig_Defaults(&c);
 assert(c.config_id==1U); assert(c.axis_threshold_mps2[0]==3.0f);
 assert(c.axis_threshold_mps2[2]==4.0f); assert(c.baseline_window_samples==10U);
 assert(RobotMotionConfig_Validate(&c)==1U);
 c.axis_rearm_mps2[0]=c.axis_threshold_mps2[0];
 assert(RobotMotionConfig_Validate(&c)==0U);
}
static void test_get_command(void){
 uint8_t p[ROBOT_MOTION_CONFIG_WIRE_SIZE]; RobotMotionConfigMessage m;
 make_header(p,ROBOT_MOTION_CONFIG_CMD_GET);
 assert(RobotMotionConfig_DecodeCommand(p,sizeof(p),&m)==ROBOT_MOTION_STATUS_OK);
 assert(m.command==ROBOT_MOTION_CONFIG_CMD_GET);
}
static void test_set_command_roundtrip(void){
 uint8_t p[ROBOT_MOTION_CONFIG_WIRE_SIZE],out[ROBOT_MOTION_CONFIG_WIRE_SIZE];
 RobotMotionConfigMessage m; RobotMotionConfig c; size_t n=0; uint8_t i;
 make_header(p,ROBOT_MOTION_CONFIG_CMD_SET); put32(p+14,99U);
 {size_t o=18U;float a[3]={2.5f,3.5f,4.5f},r[3]={1.0f,1.0f,1.5f};
  for(i=0;i<3;i++,o+=4)putf(p+o,a[i]); for(i=0;i<3;i++,o+=4)putf(p+o,r[i]);
  putf(p+o,11.0f);o+=4;putf(p+o,5.0f);o+=4;putf(p+o,30.0f);o+=4;
  put16(p+o,12);o+=2;put16(p+o,3);o+=2;put16(p+o,8);o+=2;put16(p+o,400);
 }
 assert(RobotMotionConfig_DecodeCommand(p,sizeof(p),&m)==ROBOT_MOTION_STATUS_OK);
 assert(m.status==ROBOT_MOTION_CONFIG_STATUS_OK);
 assert(m.config.axis_threshold_mps2[1]==3.5f);
 assert(m.config.cooldown_ms==400U);
 assert(RobotMotionConfig_EncodeResponse(7U,m.command,0U,&m.config,out,sizeof(out),&n)==ROBOT_MOTION_STATUS_OK);
 assert(n==ROBOT_MOTION_CONFIG_WIRE_SIZE);
 assert(out[1]==ROBOT_MOTION_TYPE_CONFIG_RESPONSE);
 assert(out[12]==ROBOT_MOTION_CONFIG_CMD_SET && out[13]==0U);
 assert(out[14]==99U);
}
static void test_reject_bad_threshold(void){
 uint8_t p[ROBOT_MOTION_CONFIG_WIRE_SIZE]; RobotMotionConfigMessage m; uint8_t i;
 make_header(p,ROBOT_MOTION_CONFIG_CMD_SET);
 {size_t o=18U;float a[3]={2.0f,3.0f,4.0f},r[3]={2.0f,1.0f,1.0f};
  for(i=0;i<3;i++,o+=4)putf(p+o,a[i]); for(i=0;i<3;i++,o+=4)putf(p+o,r[i]);
  putf(p+o,10.0f);o+=4;putf(p+o,5.0f);o+=4;putf(p+o,25.0f);o+=4;
  put16(p+o,10);o+=2;put16(p+o,2);o+=2;put16(p+o,10);o+=2;put16(p+o,250);
 }
 assert(RobotMotionConfig_DecodeCommand(p,sizeof(p),&m)==ROBOT_MOTION_STATUS_OK);
 assert(m.status==ROBOT_MOTION_CONFIG_STATUS_BAD_VALUE);
}
int main(void){
 test_defaults_and_validation();test_get_command();test_set_command_roundtrip();test_reject_bad_threshold();
 puts("ROBOT MOTION CONFIG V1 tests: PASS");return 0;
}
