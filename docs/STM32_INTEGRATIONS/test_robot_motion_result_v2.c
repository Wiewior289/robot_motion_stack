#include "robot_motion_result_v2.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_axis_event_encode(void)
{
    RobotMotionResultV2 result;
    uint8_t payload[ROBOT_MOTION_RESULT_V2_WIRE_SIZE];
    size_t length = 0U;

    (void)memset(&result, 0, sizeof(result));
    result.in_reply_to_message_id = 0x10203040U;
    result.event_id = 7U;
    result.detector_id = ROBOT_MOTION_DETECTOR_ADAPTIVE_V2;
    result.config_id = 12U;
    result.event_type = ROBOT_MOTION_V2_EVENT_AXIS_DEVIATION;
    result.trigger_sensor_id = ROBOT_MOTION_SENSOR_ACCELEROMETER_UNCALIBRATED;
    result.result_flags = ROBOT_MOTION_RESULT_FLAG_DECISION_VALID |
                          ROBOT_MOTION_RESULT_FLAG_LED_SCHEDULED;
    result.trigger_sample_sequence = 123U;
    result.trigger_event_timestamp_ns = 9876543210ULL;
    result.analysis_duration_us = 8U;
    result.records_received = 8U;
    result.records_used = 2U;
    result.records_rejected = 6U;
    result.led_action = ROBOT_MOTION_V2_LED_SINGLE;
    result.axis_id = ROBOT_MOTION_V2_AXIS_X;

    assert(RobotMotionV2_EncodeResult(55U, &result, payload,
                                      sizeof(payload), &length) ==
           ROBOT_MOTION_STATUS_OK);
    assert(length == ROBOT_MOTION_RESULT_V2_WIRE_SIZE);
    assert(payload[0] == ROBOT_MOTION_SCHEMA_VERSION);
    assert(payload[1] == ROBOT_MOTION_TYPE_MOTION_RESULT_V2);
    assert(payload[12U + 39U] == ROBOT_MOTION_V2_AXIS_X);
    assert(payload[12U + 40U] == 12U);
}

static void test_reject_axis_without_axis_id(void)
{
    RobotMotionResultV2 result;
    uint8_t payload[ROBOT_MOTION_RESULT_V2_WIRE_SIZE];
    size_t length = 0U;

    (void)memset(&result, 0, sizeof(result));
    result.event_id = 1U;
    result.detector_id = ROBOT_MOTION_DETECTOR_ADAPTIVE_V2;
    result.config_id = 12U;
    result.event_type = ROBOT_MOTION_V2_EVENT_TILT;
    result.trigger_sensor_id = ROBOT_MOTION_SENSOR_GAME_ROTATION_VECTOR;
    result.result_flags = ROBOT_MOTION_RESULT_FLAG_DECISION_VALID;
    result.trigger_event_timestamp_ns = 1U;
    result.records_received = 1U;
    result.records_used = 1U;
    result.axis_id = ROBOT_MOTION_V2_AXIS_NONE;

    assert(RobotMotionV2_EncodeResult(1U, &result, payload,
                                      sizeof(payload), &length) ==
           ROBOT_MOTION_STATUS_BAD_RESULT);
}

static void test_impact_uses_no_axis(void)
{
    RobotMotionResultV2 result;
    uint8_t payload[ROBOT_MOTION_RESULT_V2_WIRE_SIZE];
    size_t length = 0U;

    (void)memset(&result, 0, sizeof(result));
    result.event_id = 2U;
    result.detector_id = ROBOT_MOTION_DETECTOR_ADAPTIVE_V2;
    result.config_id = 12U;
    result.event_type = ROBOT_MOTION_V2_EVENT_IMPACT;
    result.trigger_sensor_id = ROBOT_MOTION_SENSOR_ACCELEROMETER_UNCALIBRATED;
    result.result_flags = ROBOT_MOTION_RESULT_FLAG_DECISION_VALID;
    result.trigger_event_timestamp_ns = 2U;
    result.records_received = 1U;
    result.records_used = 1U;
    result.axis_id = ROBOT_MOTION_V2_AXIS_NONE;

    assert(RobotMotionV2_EncodeResult(2U, &result, payload,
                                      sizeof(payload), &length) ==
           ROBOT_MOTION_STATUS_OK);
}

int main(void)
{
    test_axis_event_encode();
    test_reject_axis_without_axis_id();
    test_impact_uses_no_axis();
    puts("ROBOT MOTION RESULT V2 tests: PASS");
    return 0;
}
