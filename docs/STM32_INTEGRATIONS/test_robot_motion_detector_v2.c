#include "robot_motion_detector_v2.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void make_accel(RobotMotionImuRecord *r,
                       uint32_t sequence,
                       uint64_t timestamp_ns,
                       float x, float y, float z)
{
    (void)memset(r, 0, sizeof(*r));
    r->sensor_id = ROBOT_MOTION_SENSOR_ACCELEROMETER_UNCALIBRATED;
    r->sample_sequence = sequence;
    r->event_timestamp_ns = timestamp_ns;
    r->value_format = ROBOT_MOTION_VALUE_FORMAT_F32_LE;
    r->value_count = 6U;
    r->sample_flags = ROBOT_MOTION_SAMPLE_FLAG_BIAS_PRESENT;
    r->values[0] = x; r->values[1] = y; r->values[2] = z;
    r->values[3] = 0.0f; r->values[4] = 0.0f; r->values[5] = 0.0f;
}

static void make_rotation(RobotMotionImuRecord *r,
                          uint32_t sequence,
                          uint64_t timestamp_ns,
                          float qx, float qy, float qz, float qw)
{
    (void)memset(r, 0, sizeof(*r));
    r->sensor_id = ROBOT_MOTION_SENSOR_GAME_ROTATION_VECTOR;
    r->sample_sequence = sequence;
    r->event_timestamp_ns = timestamp_ns;
    r->value_format = ROBOT_MOTION_VALUE_FORMAT_F32_LE;
    r->value_count = 4U;
    r->values[0] = qx; r->values[1] = qy;
    r->values[2] = qz; r->values[3] = qw;
}

static void process_one(RobotMotionDetectorV2 *d,
                        const RobotMotionConfig *c,
                        const RobotMotionImuRecord *r,
                        RobotMotionDetectorV2Result *out)
{
    RobotMotionImuBatch batch;
    (void)memset(&batch, 0, sizeof(batch));
    batch.record_count = 1U;
    batch.records[0] = *r;
    RobotMotionDetectorV2_ProcessBatch(d, c, &batch, out);
}

static void test_axis_x_detection_and_rearm(void)
{
    RobotMotionDetectorV2 detector;
    RobotMotionConfig config;
    RobotMotionDetectorV2Result result;
    RobotMotionImuRecord sample;
    uint32_t i;

    RobotMotionDetectorV2_Init(&detector);
    RobotMotionConfig_Defaults(&config);
    config.trigger_samples = 2U;
    config.rearm_samples = 2U;
    config.cooldown_ms = 0U;

    for (i = 0U; i < 10U; i++)
    {
        make_accel(&sample, i, 1000000000ULL + ((uint64_t)i * 10000000ULL),
                   0.0f, 0.0f, 9.8f);
        process_one(&detector, &config, &sample, &result);
        assert(result.event_type == ROBOT_MOTION_V2_EVENT_NONE);
    }

    make_accel(&sample, 10U, 1100000000ULL, 4.0f, 0.0f, 9.8f);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_EVENT_NONE);

    make_accel(&sample, 11U, 1110000000ULL, 4.0f, 0.0f, 9.8f);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_V2_EVENT_AXIS_DEVIATION);
    assert(result.axis_id == ROBOT_MOTION_V2_AXIS_X);
    assert(result.trigger_sample_sequence == 11U);
    assert(detector.detector_latched == 1U);

    make_accel(&sample, 12U, 1120000000ULL, 0.0f, 0.0f, 9.8f);
    process_one(&detector, &config, &sample, &result);
    assert(detector.detector_latched == 1U);

    make_accel(&sample, 13U, 1130000000ULL, 0.0f, 0.0f, 9.8f);
    process_one(&detector, &config, &sample, &result);
    assert(detector.detector_latched == 0U);
}

static void test_tilt_x_from_rotation_vector(void)
{
    RobotMotionDetectorV2 detector;
    RobotMotionConfig config;
    RobotMotionDetectorV2Result result;
    RobotMotionImuRecord sample;
    const float sin_30 = 0.5f;
    const float cos_30 = 0.8660254f;

    RobotMotionDetectorV2_Init(&detector);
    RobotMotionConfig_Defaults(&config);
    config.trigger_samples = 2U;

    make_rotation(&sample, 1U, 2000000000ULL, 0.0f, 0.0f, 0.0f, 1.0f);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_EVENT_NONE);
    assert(detector.reference_quaternion_valid == 1U);

    make_rotation(&sample, 2U, 2020000000ULL, sin_30, 0.0f, 0.0f, cos_30);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_EVENT_NONE);

    make_rotation(&sample, 3U, 2040000000ULL, sin_30, 0.0f, 0.0f, cos_30);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_V2_EVENT_TILT);
    assert(result.axis_id == ROBOT_MOTION_V2_AXIS_X);
    assert(result.trigger_sample_sequence == 3U);
    assert(detector.detector_latched == 1U);
}

int main(void)
{
    test_axis_x_detection_and_rearm();
    test_tilt_x_from_rotation_vector();
    puts("ROBOT MOTION DETECTOR V2 tests: PASS");
    return 0;
}
