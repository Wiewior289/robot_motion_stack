#ifndef ROBOT_MOTION_RESULT_V2_H
#define ROBOT_MOTION_RESULT_V2_H

#include <stddef.h>
#include <stdint.h>
#include "robot_motion_payload_v1.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ROBOT_MOTION_TYPE_MOTION_RESULT_V2 0x32U
#define ROBOT_MOTION_RESULT_V2_BODY_SIZE 44U
#define ROBOT_MOTION_RESULT_V2_WIRE_SIZE (ROBOT_MOTION_HEADER_SIZE + ROBOT_MOTION_RESULT_V2_BODY_SIZE)
#define ROBOT_MOTION_DETECTOR_ADAPTIVE_V2 0x0002U

#define ROBOT_MOTION_V2_EVENT_NONE 0x0000U
#define ROBOT_MOTION_V2_EVENT_IMPACT 0x0001U
#define ROBOT_MOTION_V2_EVENT_AXIS_DEVIATION 0x0002U
#define ROBOT_MOTION_V2_EVENT_TILT 0x0003U

#define ROBOT_MOTION_V2_AXIS_NONE 0U
#define ROBOT_MOTION_V2_AXIS_X 1U
#define ROBOT_MOTION_V2_AXIS_Y 2U
#define ROBOT_MOTION_V2_AXIS_Z 3U

#define ROBOT_MOTION_V2_LED_NONE 0U
#define ROBOT_MOTION_V2_LED_SINGLE 1U
#define ROBOT_MOTION_V2_LED_DOUBLE 2U
#define ROBOT_MOTION_V2_LED_TRIPLE 3U

typedef struct
{
    uint32_t in_reply_to_message_id;
    uint32_t event_id;
    uint16_t detector_id;
    uint16_t event_type;
    uint16_t trigger_sensor_id;
    uint16_t result_flags;
    uint32_t trigger_sample_sequence;
    uint64_t trigger_event_timestamp_ns;
    uint32_t analysis_duration_us;
    uint16_t records_received;
    uint16_t records_used;
    uint16_t records_rejected;
    uint8_t led_action;
    uint8_t axis_id;
    uint32_t config_id;
} RobotMotionResultV2;

RobotMotionStatus RobotMotionV2_EncodeResult(uint32_t message_id,
                                             const RobotMotionResultV2 *result,
                                             uint8_t *out_data,
                                             size_t out_capacity,
                                             size_t *out_length);

#ifdef __cplusplus
}
#endif
#endif
