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

static void test_tilt_rearm_block_is_visible(void)
{
    RobotMotionDetectorV2 detector;
    RobotMotionConfig config;
    RobotMotionDetectorV2Result result;
    RobotMotionDetectorV2Diagnostic diagnostic;
    RobotMotionImuRecord sample;
    uint32_t i;
    const float sin_30 = 0.5f;
    const float cos_30 = 0.8660254f;
    RobotMotionDetectorV2_Init(&detector);
    RobotMotionConfig_Defaults(&config);
    config.trigger_samples = 2U;
    config.cooldown_ms = 0U;
    config.rearm_samples = 2U;
    make_rotation(&sample, 10U, 3000000000ULL, 0.0f, 0.0f, 0.0f, 1.0f);
    process_one(&detector, &config, &sample, &result);
    make_rotation(&sample, 11U, 3010000000ULL, sin_30, 0.0f, 0.0f, cos_30);
    process_one(&detector, &config, &sample, &result);
    make_rotation(&sample, 12U, 3020000000ULL, sin_30, 0.0f, 0.0f, cos_30);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_V2_EVENT_TILT);
    assert(detector.detector_latched == 1U);
    for (i = 0U; i < config.baseline_window_samples; i++)
    {
        make_accel(&sample, 100U + i, 3100000000ULL + ((uint64_t)i * 10000000ULL),
                   0.0f, 0.0f, 9.8f);
        process_one(&detector, &config, &sample, &result);
    }
    make_accel(&sample, 200U, 3300000000ULL, 0.0f, 0.0f, 9.8f);
    process_one(&detector, &config, &sample, &result);
    RobotMotionDetectorV2_GetDiagnostic(&detector, 3300000000ULL, &diagnostic);
    assert((diagnostic.state_flags & ROBOT_MOTION_DIAG_STATE_LATCHED) != 0U);
    assert((diagnostic.state_flags & ROBOT_MOTION_DIAG_STATE_TILT_ACTIVE) != 0U);
    assert((diagnostic.state_flags & ROBOT_MOTION_DIAG_STATE_REFERENCE_VALID) != 0U);
    assert((diagnostic.state_flags & ROBOT_MOTION_DIAG_STATE_BASELINE_READY) != 0U);
    assert(diagnostic.last_rotation_sample_sequence == 12U);
    assert(diagnostic.last_accel_sample_sequence == 200U);
    assert((diagnostic.rearm_block_mask & ROBOT_MOTION_DIAG_BLOCK_TILT) != 0U);
    assert((diagnostic.rearm_block_mask & (uint8_t)~ROBOT_MOTION_DIAG_BLOCK_TILT) == 0U);
    assert(diagnostic.rearm_count == 0U);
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

static void test_tilt_threshold_and_hysteresis_use_full_angle(void)
{
    RobotMotionDetectorV2 detector;
    RobotMotionConfig config;
    RobotMotionDetectorV2Result result;
    RobotMotionImuRecord sample;

    RobotMotionDetectorV2_Init(&detector);
    RobotMotionConfig_Defaults(&config);
    config.trigger_samples = 2U;
    config.cooldown_ms = 0U;

    /* Establish the reference orientation. */
    make_rotation(&sample, 1U, 4000000000ULL, 0.0f, 0.0f, 0.0f, 1.0f);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_V2_EVENT_NONE);

    /* 24 degrees is below the configured 25-degree threshold. */
    make_rotation(&sample, 2U, 4010000000ULL,
                  0.20791169f, 0.0f, 0.0f, 0.97814760f);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_V2_EVENT_NONE);
    assert(detector.tilt_active == 0U);

    /* 35 degrees must assert TILT; the second sample confirms the event. */
    make_rotation(&sample, 3U, 4020000000ULL,
                  0.30070580f, 0.0f, 0.0f, 0.95371693f);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_V2_EVENT_NONE);
    assert(detector.tilt_active == 1U);

    make_rotation(&sample, 4U, 4030000000ULL,
                  0.30070580f, 0.0f, 0.0f, 0.95371693f);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_V2_EVENT_TILT);
    assert(result.axis_id == ROBOT_MOTION_V2_AXIS_X);
    assert(detector.detector_latched == 1U);

    /* 20 degrees is above the 15-degree clear threshold: stay active. */
    make_rotation(&sample, 5U, 4040000000ULL,
                  0.17364818f, 0.0f, 0.0f, 0.98480775f);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_V2_EVENT_NONE);
    assert(detector.tilt_active == 1U);

    /* 10 degrees is below the 15-degree clear threshold: clear TILT. */
    make_rotation(&sample, 6U, 4050000000ULL,
                  0.08715574f, 0.0f, 0.0f, 0.99619470f);
    process_one(&detector, &config, &sample, &result);
    assert(result.event_type == ROBOT_MOTION_V2_EVENT_NONE);
    assert(detector.tilt_active == 0U);
}

int main(void)
{
    test_axis_x_detection_and_rearm();
    test_tilt_x_from_rotation_vector();
    test_tilt_threshold_and_hysteresis_use_full_angle();
    test_tilt_rearm_block_is_visible();
    puts("ROBOT MOTION DETECTOR V2 tests: PASS");
    return 0;
}
