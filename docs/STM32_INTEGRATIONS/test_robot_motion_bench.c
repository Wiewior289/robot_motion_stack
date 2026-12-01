#include "robot_motion_bench.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static const uint8_t imu_golden[88] = {
    0x01,0x01,0x00,0x00,0x4C,0x00,0x00,0x00,0x04,0x03,0x02,0x01,
    0x88,0x77,0x66,0x55,0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01,
    0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01,0x01,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x2C,0x00,0x01,0x00,
    0x44,0x33,0x22,0x11,0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01,
    0x03,0x01,0x06,0x01,0x00,0x00,0x80,0x3F,0x00,0x00,0x00,0xC0,
    0x00,0x00,0x00,0x3F,0xCD,0xCC,0xCC,0x3D,0xCD,0xCC,0x4C,0xBE,
    0x9A,0x99,0x99,0x3E
};

typedef struct { uint32_t values[2]; uint8_t index; uint8_t led_action; uint8_t led_accept; } TestContext;

static uint32_t test_clock(void *context)
{
    TestContext *c = (TestContext *)context;
    return c->values[c->index++];
}
static uint8_t test_led(void *context, uint8_t action)
{
    TestContext *c = (TestContext *)context;
    c->led_action = action;
    return c->led_accept;
}
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
}
static void put_u64(uint8_t *p, uint64_t v)
{
    put_u32(p,(uint32_t)v); put_u32(p+4U,(uint32_t)(v>>32));
}
static void make_request(CzarRequest *r, uint8_t *payload, uint16_t len)
{
    memset(r,0,sizeof(*r));
    r->version=CZAR_VERSION; r->type=CZAR_TYPE_REQUEST;
    r->session_id=0x12345678UL; r->sequence=77U;
    r->payload=payload; r->payload_len=len; r->status=CZAR_STATUS_OK;
}
static void test_impact_response_and_payload_copy(void)
{
    RobotMotionBench b;
    CzarRequest request;
    const CzarRequest *response_request;
    const uint8_t *response_payload;
    uint16_t response_len;
    uint8_t payload[sizeof(imu_golden)];
    RobotMotionResult result;
    uint32_t response_message_id;
    uint8_t czar_response[CZAR_RESPONSE_MAX_FRAME_SIZE];
    size_t czar_response_len;
    TestContext context={{1000U,1007U},0U,0U,1U};

    memcpy(payload,imu_golden,sizeof(payload));
    put_u32(payload+64U,0x41F00000UL); /* X = 30 m/s^2. */
    make_request(&request,payload,sizeof(payload));
    RobotMotionBench_Init(&b);
    assert(RobotMotionBench_Accept(&b,&request,900U)==1U);
    memset(payload,0xA5,sizeof(payload)); /* parser memory is no longer needed */
    assert(RobotMotionBench_Accept(&b,&request,901U)==0U);
    assert(RobotMotionBench_Process(&b,test_clock,test_led,&context)==1U);
    assert(context.index==2U && context.led_action==ROBOT_MOTION_LED_SINGLE_PULSE);
    assert(RobotMotionBench_GetResponse(&b,&response_request,&response_payload,&response_len)==1U);
    assert(response_request->status==CZAR_STATUS_OK);
    assert(response_request->session_id==0x12345678UL && response_request->sequence==77U);
    assert(response_payload!=NULL && response_len==52U);
    assert(response_len != sizeof(imu_golden));
    czar_response_len = Czar_BuildResponse(czar_response, sizeof(czar_response),
                                           response_request, 900U, 1200U,
                                           response_payload, response_len);
    assert(czar_response_len == CZAR_RESPONSE_HEADER_SIZE + 52U + CZAR_CRC_SIZE);
    assert(czar_response[5U] == CZAR_TYPE_RESPONSE);
    assert(czar_response[24U] == CZAR_STATUS_OK);
    assert(czar_response[14U] == 52U && czar_response[15U] == 0U);
    assert(memcmp(czar_response + CZAR_RESPONSE_HEADER_SIZE,
                  response_payload, response_len) == 0);
    assert(RobotMotion_DecodeMotionResult(response_payload,response_len,
                                          &response_message_id,&result)==ROBOT_MOTION_STATUS_OK);
    assert(response_message_id==1U);
    assert(result.in_reply_to_message_id==0x01020304UL);
    assert(result.event_type==ROBOT_MOTION_EVENT_IMPACT);
    assert(result.event_id==1U && result.trigger_sample_sequence==0x11223344UL);
    assert(result.analysis_duration_us==7U);
    assert(result.led_action==ROBOT_MOTION_LED_SINGLE_PULSE);
    assert((result.result_flags & ROBOT_MOTION_RESULT_FLAG_LED_SCHEDULED)!=0U);
    assert(result.records_received==1U && result.records_used==1U && result.records_rejected==0U);
    RobotMotionBench_Complete(&b);
}
static void test_none_when_led_busy_and_lift_persistence(void)
{
    RobotMotionBench b;
    CzarRequest request;
    uint8_t payload[sizeof(imu_golden)];
    const CzarRequest *rr;
    const uint8_t *rp;
    uint16_t rl;
    RobotMotionResult result;
    uint32_t mid;
    TestContext c={{10U,12U},0U,0U,0U};
    uint32_t n;

    RobotMotionBench_Init(&b);
    for(n=0U;n<4U;n++)
    {
        memcpy(payload,imu_golden,sizeof(payload));
        put_u64(payload+16U,1000000000ULL+(n*20000000ULL));
        put_u64(payload+24U,1000000000ULL+(n*20000000ULL));
        put_u64(payload+52U,1000000000ULL+(n*20000000ULL));
        put_u32(payload+64U,0U);
        put_u32(payload+68U,0U);
        put_u32(payload+72U,0x41800000UL); /* Z = 16 m/s^2. */
        make_request(&request,payload,sizeof(payload));
        assert(RobotMotionBench_Accept(&b,&request,100U+n)==1U);
        c.index=0U; c.values[0]=10U; c.values[1]=12U;
        assert(RobotMotionBench_Process(&b,test_clock,test_led,&c)==1U);
        assert(RobotMotionBench_GetResponse(&b,&rr,&rp,&rl)==1U);
        assert(RobotMotion_DecodeMotionResult(rp,rl,&mid,&result)==ROBOT_MOTION_STATUS_OK);
        if(n<3U) assert(result.event_type==ROBOT_MOTION_EVENT_NONE);
        else
        {
            assert(result.event_type==ROBOT_MOTION_EVENT_LIFT_Z);
            assert(result.trigger_event_timestamp_ns==1060000000ULL);
            assert(result.trigger_sample_sequence==0x11223344UL);
            assert(result.led_action==ROBOT_MOTION_LED_NONE);
            assert((result.result_flags & ROBOT_MOTION_RESULT_FLAG_LED_SCHEDULED)==0U);
        }
        RobotMotionBench_Complete(&b);
    }
}
static void test_application_error_mapping(void)
{
    RobotMotionBench b;
    CzarRequest request;
    uint8_t payload[sizeof(imu_golden)];
    const CzarRequest *rr;
    const uint8_t *rp;
    uint16_t rl;
    TestContext c={{1U,2U},0U,0U,1U};

    RobotMotionBench_Init(&b);
    memcpy(payload,imu_golden,sizeof(payload));
    payload[1]=0x10U; /* Reserved/unsupported application type. */
    make_request(&request,payload,sizeof(payload));
    assert(RobotMotionBench_Accept(&b,&request,0U)==1U);
    assert(RobotMotionBench_Process(&b,test_clock,test_led,&c)==1U);
    assert(RobotMotionBench_GetResponse(&b,&rr,&rp,&rl)==1U);
    assert(rr->status==CZAR_STATUS_UNSUPPORTED_TYPE && rp==NULL && rl==0U);
    RobotMotionBench_Complete(&b);

    memcpy(payload,imu_golden,sizeof(payload));
    payload[0]=2U; /* Unsupported schema version is a payload error in CZAR V1 adapter. */
    make_request(&request,payload,sizeof(payload));
    assert(RobotMotionBench_Accept(&b,&request,0U)==1U);
    assert(RobotMotionBench_Process(&b,test_clock,test_led,&c)==1U);
    assert(RobotMotionBench_GetResponse(&b,&rr,&rp,&rl)==1U);
    assert(rr->status==CZAR_STATUS_PAYLOAD_ERROR && rp==NULL && rl==0U);
}
int main(void)
{
    test_impact_response_and_payload_copy();
    test_none_when_led_busy_and_lift_persistence();
    test_application_error_mapping();
    puts("ROBOT MOTION bench dispatcher tests: PASS");
    return 0;
}
