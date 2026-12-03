#ifndef ROBOT_MOTION_DETECTOR_V2_H
#define ROBOT_MOTION_DETECTOR_V2_H

#include <stdint.h>
#include "robot_motion_config_v1.h"
#include "robot_motion_result_v2.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ROBOT_MOTION_DETECTOR_HISTORY_MAX 64U

typedef struct
{
    float accel_history[ROBOT_MOTION_DETECTOR_HISTORY_MAX][3];
    uint8_t history_count;
    uint8_t history_next;

    uint8_t detector_latched;
    uint16_t rearm_count;
    uint64_t cooldown_until_ns;

    uint8_t axis_trigger_count[3];
    uint8_t impact_trigger_count;
    uint8_t tilt_trigger_count[3];

    float reference_quaternion[4];
    uint8_t reference_quaternion_valid;
    uint8_t tilt_active;

    /* Read-only instrumentation; these fields never drive detector decisions. */
    RobotMotionDetectorV2Diagnostic diagnostic;
    uint8_t baseline_ready;
    uint8_t last_accel_valid;
    uint8_t last_rotation_valid;
} RobotMotionDetectorV2;

typedef struct
{
    uint16_t event_type;
    uint8_t axis_id;
    uint16_t trigger_sensor_id;
    uint32_t trigger_sample_sequence;
    uint64_t trigger_event_timestamp_ns;
    uint16_t records_used;
    uint16_t records_rejected;
} RobotMotionDetectorV2Result;

void RobotMotionDetectorV2_Init(RobotMotionDetectorV2 *detector);
void RobotMotionDetectorV2_Reset(RobotMotionDetectorV2 *detector);
void RobotMotionDetectorV2_GetDiagnostic(
                                        const RobotMotionDetectorV2 *detector,
                                        uint64_t now_timestamp_ns,
                                        RobotMotionDetectorV2Diagnostic *out);
void RobotMotionDetectorV2_ProcessBatch(RobotMotionDetectorV2 *detector,
                                        const RobotMotionConfig *config,
                                        const RobotMotionImuBatch *batch,
                                        RobotMotionDetectorV2Result *result);

#ifdef __cplusplus
}
#endif
#endif
