#include "robot_motion_detector_v2.h"

#include <string.h>

#define DEG_TO_RAD_F 0.01745329252f

static float abs_f(float value)
{
    return (value < 0.0f) ? -value : value;
}

static void clear_candidates(RobotMotionDetectorV2 *d)
{
    uint8_t i;
    for (i = 0U; i < 3U; i++)
    {
        d->axis_trigger_count[i] = 0U;
        d->tilt_trigger_count[i] = 0U;
    }
    d->impact_trigger_count = 0U;
}

void RobotMotionDetectorV2_Init(RobotMotionDetectorV2 *d)
{
    if (d == NULL) return;
    (void)memset(d, 0, sizeof(*d));
    d->diagnostic.tilt_reference_dot_abs = 1.0f;
}

void RobotMotionDetectorV2_GetDiagnostic(
                                        const RobotMotionDetectorV2 *d,
                                        uint64_t now_timestamp_ns,
                                        RobotMotionDetectorV2Diagnostic *out)
{
    uint64_t remaining_ns;
    uint64_t remaining_ms;
    if ((d == NULL) || (out == NULL)) return;
    *out = d->diagnostic;
    out->rearm_count = d->rearm_count;
    out->history_count = d->history_count;
    out->state_flags = 0U;
    if (d->detector_latched != 0U) out->state_flags |= ROBOT_MOTION_DIAG_STATE_LATCHED;
    if (d->tilt_active != 0U) out->state_flags |= ROBOT_MOTION_DIAG_STATE_TILT_ACTIVE;
    if (d->reference_quaternion_valid != 0U) out->state_flags |= ROBOT_MOTION_DIAG_STATE_REFERENCE_VALID;
    if (d->baseline_ready != 0U) out->state_flags |= ROBOT_MOTION_DIAG_STATE_BASELINE_READY;
    if (d->last_rotation_valid != 0U) out->state_flags |= ROBOT_MOTION_DIAG_STATE_ROTATION_VALID;
    if (d->last_accel_valid != 0U) out->state_flags |= ROBOT_MOTION_DIAG_STATE_ACCEL_VALID;

    out->rearm_block_mask &= (uint8_t)~(ROBOT_MOTION_DIAG_BLOCK_TILT |
                                        ROBOT_MOTION_DIAG_BLOCK_COOLDOWN);
    out->cooldown_remaining_ms = 0U;
    if ((d->detector_latched != 0U) && (d->tilt_active != 0U))
        out->rearm_block_mask |= ROBOT_MOTION_DIAG_BLOCK_TILT;
    if ((d->detector_latched != 0U) && (now_timestamp_ns < d->cooldown_until_ns))
    {
        remaining_ns = d->cooldown_until_ns - now_timestamp_ns;
        remaining_ms = (remaining_ns + 999999ULL) / 1000000ULL;
        if (remaining_ms > 65535ULL) remaining_ms = 65535ULL;
        out->cooldown_remaining_ms = (uint16_t)remaining_ms;
        out->state_flags |= ROBOT_MOTION_DIAG_STATE_COOLDOWN_ACTIVE;
        out->rearm_block_mask |= ROBOT_MOTION_DIAG_BLOCK_COOLDOWN;
    }
}

void RobotMotionDetectorV2_Reset(RobotMotionDetectorV2 *d)
{
    RobotMotionDetectorV2_Init(d);
}

static void push_history(RobotMotionDetectorV2 *d,
                         const float sample[3],
                         uint16_t window)
{
    uint8_t i;
    if (window > ROBOT_MOTION_DETECTOR_HISTORY_MAX)
        window = ROBOT_MOTION_DETECTOR_HISTORY_MAX;
    for (i = 0U; i < 3U; i++)
        d->accel_history[d->history_next][i] = sample[i];
    d->history_next++;
    if (d->history_next >= window)
        d->history_next = 0U;
    if (d->history_count < window)
        d->history_count++;
}

static void calculate_baseline(const RobotMotionDetectorV2 *d,
                               float baseline[3])
{
    uint8_t i;
    uint8_t j;
    for (i = 0U; i < 3U; i++)
    {
        float sum = 0.0f;
        for (j = 0U; j < d->history_count; j++)
            sum += d->accel_history[j][i];
        baseline[i] = (d->history_count > 0U) ?
                      (sum / (float)d->history_count) : 0.0f;
    }
}

static void latch_event(RobotMotionDetectorV2 *d,
                        const RobotMotionConfig *config,
                        uint64_t timestamp_ns)
{
    d->detector_latched = 1U;
    d->rearm_count = 0U;
    d->cooldown_until_ns = timestamp_ns +
                           ((uint64_t)config->cooldown_ms * 1000000ULL);
    clear_candidates(d);
}

static uint16_t process_rotation_vector(RobotMotionDetectorV2 *d,
                                        const RobotMotionConfig *config,
                                        const RobotMotionImuRecord *r,
                                        uint8_t *axis_id)
{
    float q[4];
    float q_norm2;
    float dot;
    float qd[4];
    float quarter_angle;
    float sin_quarter;
    float cos_threshold;
    float rearm_sin_quarter;
    float rearm_cos_threshold;
    float threshold_rad;
    float axis_metric[3];
    uint8_t i;
    uint8_t dominant = 0U;

    d->diagnostic.last_rotation_sample_sequence = r->sample_sequence;
    d->last_rotation_valid = 0U;
    d->diagnostic.tilt_reference_dot_abs = 0.0f;
    if ((r->value_count < 4U) || (r->has_nonfinite_value != 0U))
    {
        d->tilt_active = 0U;
        clear_candidates(d);
        return ROBOT_MOTION_V2_EVENT_NONE;
    }

    for (i = 0U; i < 4U; i++)
        q[i] = r->values[i];

    q_norm2 = (q[0] * q[0]) + (q[1] * q[1]) +
              (q[2] * q[2]) + (q[3] * q[3]);
    if ((q_norm2 < 0.5f) || (q_norm2 > 1.5f))
    {
        d->tilt_active = 0U;
        clear_candidates(d);
        return ROBOT_MOTION_V2_EVENT_NONE;
    }

    if (d->reference_quaternion_valid == 0U)
    {
        for (i = 0U; i < 4U; i++)
            d->reference_quaternion[i] = q[i];
        d->reference_quaternion_valid = 1U;
        d->last_rotation_valid = 1U;
        d->diagnostic.tilt_reference_dot_abs = 1.0f;
        d->tilt_active = 0U;
        return ROBOT_MOTION_V2_EVENT_NONE;
    }

    dot = (q[0] * d->reference_quaternion[0]) +
          (q[1] * d->reference_quaternion[1]) +
          (q[2] * d->reference_quaternion[2]) +
          (q[3] * d->reference_quaternion[3]);
    if (dot < 0.0f) dot = -dot;
    d->last_rotation_valid = 1U;
    d->diagnostic.tilt_reference_dot_abs = dot;

    /* q_delta = q_current * conjugate(q_reference). */
    qd[0] = (-q[3] * d->reference_quaternion[0]) +
            ( q[0] * d->reference_quaternion[3]) -
            ( q[1] * d->reference_quaternion[2]) +
            ( q[2] * d->reference_quaternion[1]);
    qd[1] = (-q[3] * d->reference_quaternion[1]) +
            ( q[0] * d->reference_quaternion[2]) +
            ( q[1] * d->reference_quaternion[3]) -
            ( q[2] * d->reference_quaternion[0]);
    qd[2] = (-q[3] * d->reference_quaternion[2]) -
            ( q[0] * d->reference_quaternion[1]) +
            ( q[1] * d->reference_quaternion[0]) +
            ( q[2] * d->reference_quaternion[3]);
    qd[3] = dot;

    threshold_rad = config->tilt_threshold_deg * DEG_TO_RAD_F;
    /*
     * For unit quaternions, abs(dot(q, reference)) = cos(angle / 2).
     * The dot thresholds must therefore use half of the configured angle.
     * Bhaskara's sine approximation avoids a libm dependency on the MCU.
     */
    quarter_angle = 0.25f * threshold_rad;
    {
        const float pi = 3.14159265359f;
        float product = quarter_angle * (pi - quarter_angle);
        sin_quarter = (16.0f * product) /
                      ((5.0f * pi * pi) - (4.0f * product));
        cos_threshold = 1.0f - (2.0f * sin_quarter * sin_quarter);

        /* Rearm below 60% of the configured full orientation angle. */
        quarter_angle *= 0.6f;
        product = quarter_angle * (pi - quarter_angle);
        rearm_sin_quarter = (16.0f * product) /
                            ((5.0f * pi * pi) - (4.0f * product));
        rearm_cos_threshold = 1.0f -
                              (2.0f * rearm_sin_quarter * rearm_sin_quarter);
    }

    /* Hysteresis: assert at configured angle, clear below 60% of it. */
    if (d->tilt_active == 0U)
    {
        if (dot <= cos_threshold)
            d->tilt_active = 1U;
    }
    else if (dot > rearm_cos_threshold)
    {
        d->tilt_active = 0U;
    }

    if (d->detector_latched != 0U)
    {
        return ROBOT_MOTION_V2_EVENT_NONE;
    }

    if (d->tilt_active == 0U)
    {
        d->tilt_trigger_count[0] = 0U;
        d->tilt_trigger_count[1] = 0U;
        d->tilt_trigger_count[2] = 0U;
        return ROBOT_MOTION_V2_EVENT_NONE;
    }

    axis_metric[0] = abs_f(qd[0]);
    axis_metric[1] = abs_f(qd[1]);
    axis_metric[2] = abs_f(qd[2]);
    if (axis_metric[1] > axis_metric[dominant]) dominant = 1U;
    if (axis_metric[2] > axis_metric[dominant]) dominant = 2U;

    for (i = 0U; i < 3U; i++)
        if (i != dominant) d->tilt_trigger_count[i] = 0U;

    if (d->tilt_trigger_count[dominant] < 255U)
        d->tilt_trigger_count[dominant]++;

    if (d->tilt_trigger_count[dominant] >= config->trigger_samples)
    {
        *axis_id = (uint8_t)(ROBOT_MOTION_V2_AXIS_X + dominant);
        return ROBOT_MOTION_V2_EVENT_TILT;
    }
    return ROBOT_MOTION_V2_EVENT_NONE;
}

static uint16_t process_accelerometer(RobotMotionDetectorV2 *d,
                                      const RobotMotionConfig *config,
                                      const RobotMotionImuRecord *r,
                                      uint8_t *axis_id)
{
    float sample[3];
    float baseline[3];
    float residual[3];
    float magnitude_squared;
    float impact_threshold_squared;
    float impact_rearm_squared;
    uint8_t i;
    uint8_t candidate = 0U;
    uint8_t all_rearmed = 1U;
    uint8_t triggered_axis = 0xFFU;
    uint64_t timestamp_ns = r->event_timestamp_ns;

    if ((r->value_count < 3U) || (r->has_nonfinite_value != 0U))
        return ROBOT_MOTION_V2_EVENT_NONE;

    d->diagnostic.last_accel_sample_sequence = r->sample_sequence;
    d->last_accel_valid = 1U;

    for (i = 0U; i < 3U; i++)
    {
        sample[i] = r->values[i];
        if ((r->sensor_id == ROBOT_MOTION_SENSOR_ACCELEROMETER_UNCALIBRATED) &&
            ((r->sample_flags & ROBOT_MOTION_SAMPLE_FLAG_BIAS_PRESENT) != 0U) &&
            (r->value_count >= 6U))
            sample[i] -= r->values[i + 3U];
    }

    if (d->history_count < config->baseline_window_samples)
    {
        push_history(d, sample, config->baseline_window_samples);
        calculate_baseline(d, baseline);
        for (i = 0U; i < 3U; i++)
        {
            d->diagnostic.baseline[i] = baseline[i];
            d->diagnostic.residual[i] = sample[i] - baseline[i];
            d->diagnostic.axis_trigger_count[i] = d->axis_trigger_count[i];
        }
        d->diagnostic.candidate_mask = 0U;
        d->diagnostic.rearm_block_mask = 0U;
        d->diagnostic.impact_trigger_count = d->impact_trigger_count;
        d->baseline_ready = (d->history_count >= config->baseline_window_samples) ? 1U : 0U;
        return ROBOT_MOTION_V2_EVENT_NONE;
    }

    calculate_baseline(d, baseline);
    magnitude_squared = 0.0f;
    for (i = 0U; i < 3U; i++)
    {
        residual[i] = sample[i] - baseline[i];
        magnitude_squared += residual[i] * residual[i];
        d->diagnostic.baseline[i] = baseline[i];
        d->diagnostic.residual[i] = residual[i];
    }
    d->baseline_ready = 1U;

    impact_threshold_squared = config->impact_threshold_mps2 *
                               config->impact_threshold_mps2;
    impact_rearm_squared = config->impact_rearm_mps2 *
                           config->impact_rearm_mps2;
    d->diagnostic.candidate_mask = 0U;
    for (i = 0U; i < 3U; i++)
    {
        if (abs_f(residual[i]) > config->axis_rearm_mps2[i])
            d->diagnostic.candidate_mask |= (uint8_t)(1U << i);
    }
    if (magnitude_squared > impact_rearm_squared)
        d->diagnostic.candidate_mask |= ROBOT_MOTION_DIAG_CANDIDATE_IMPACT;

    if (d->detector_latched != 0U)
    {
        uint8_t block_mask = 0U;
        for (i = 0U; i < 3U; i++)
        {
            if (abs_f(residual[i]) > config->axis_rearm_mps2[i])
            {
                all_rearmed = 0U;
                block_mask |= (uint8_t)(1U << i);
            }
            d->diagnostic.axis_trigger_count[i] = d->axis_trigger_count[i];
        }
        d->diagnostic.impact_trigger_count = d->impact_trigger_count;
        if (magnitude_squared > impact_rearm_squared)
        {
            all_rearmed = 0U;
            block_mask |= ROBOT_MOTION_DIAG_BLOCK_IMPACT;
        }
        if (d->tilt_active != 0U)
        {
            all_rearmed = 0U;
            block_mask |= ROBOT_MOTION_DIAG_BLOCK_TILT;
        }
        if (timestamp_ns < d->cooldown_until_ns)
            block_mask |= ROBOT_MOTION_DIAG_BLOCK_COOLDOWN;
        d->diagnostic.rearm_block_mask = block_mask;

        if (all_rearmed != 0U)
        {
            if (d->rearm_count < 65535U) d->rearm_count++;
        }
        else
        {
            d->rearm_count = 0U;
        }

        if ((d->rearm_count >= config->rearm_samples) &&
            (timestamp_ns >= d->cooldown_until_ns))
        {
            d->detector_latched = 0U;
            d->rearm_count = 0U;
            d->history_count = 0U;
            d->history_next = 0U;
            clear_candidates(d);
            push_history(d, sample, config->baseline_window_samples);
            d->baseline_ready = 0U;
            d->diagnostic.candidate_mask = 0U;
            d->diagnostic.rearm_block_mask = 0U;
            for (i = 0U; i < 3U; i++)
            {
                d->diagnostic.baseline[i] = sample[i];
                d->diagnostic.residual[i] = 0.0f;
                d->diagnostic.axis_trigger_count[i] = 0U;
            }
            d->diagnostic.impact_trigger_count = 0U;
        }
        return ROBOT_MOTION_V2_EVENT_NONE;
    }

    for (i = 0U; i < 3U; i++)
    {
        float abs_residual = abs_f(residual[i]);
        if (abs_residual >= config->axis_threshold_mps2[i])
        {
            if (d->axis_trigger_count[i] < 255U)
                d->axis_trigger_count[i]++;
        }
        else
        {
            d->axis_trigger_count[i] = 0U;
        }

        if (abs_residual > config->axis_rearm_mps2[i])
            candidate = 1U;
        if (d->axis_trigger_count[i] >= config->trigger_samples &&
            triggered_axis == 0xFFU)
            triggered_axis = i;
    }

    if (magnitude_squared >= impact_threshold_squared)
    {
        if (d->impact_trigger_count < 255U)
            d->impact_trigger_count++;
    }
    else
    {
        d->impact_trigger_count = 0U;
    }

    if (magnitude_squared > impact_rearm_squared)
        candidate = 1U;
    for (i = 0U; i < 3U; i++)
        d->diagnostic.axis_trigger_count[i] = d->axis_trigger_count[i];
    d->diagnostic.impact_trigger_count = d->impact_trigger_count;
    d->diagnostic.rearm_block_mask = 0U;

    if (d->impact_trigger_count >= config->trigger_samples)
    {
        latch_event(d, config, timestamp_ns);
        *axis_id = ROBOT_MOTION_V2_AXIS_NONE;
        return ROBOT_MOTION_V2_EVENT_IMPACT;
    }
    if (triggered_axis != 0xFFU)
    {
        latch_event(d, config, timestamp_ns);
        *axis_id = (uint8_t)(ROBOT_MOTION_V2_AXIS_X + triggered_axis);
        return ROBOT_MOTION_V2_EVENT_AXIS_DEVIATION;
    }

    if (candidate == 0U)
        push_history(d, sample, config->baseline_window_samples);

    return ROBOT_MOTION_V2_EVENT_NONE;
}

void RobotMotionDetectorV2_ProcessBatch(RobotMotionDetectorV2 *d,
                                        const RobotMotionConfig *config,
                                        const RobotMotionImuBatch *batch,
                                        RobotMotionDetectorV2Result *result)
{
    uint16_t i;
    if ((d == NULL) || (config == NULL) || (batch == NULL) || (result == NULL))
        return;
    (void)memset(result, 0, sizeof(*result));

    for (i = 0U; i < batch->record_count; i++)
    {
        const RobotMotionImuRecord *r = &batch->records[i];
        uint16_t event_type = ROBOT_MOTION_V2_EVENT_NONE;
        uint8_t axis_id = ROBOT_MOTION_V2_AXIS_NONE;

        if (r->has_nonfinite_value != 0U)
        {
            if ((r->sensor_id == ROBOT_MOTION_SENSOR_ACCELEROMETER_UNCALIBRATED) ||
                (r->sensor_id == ROBOT_MOTION_SENSOR_ACCELEROMETER))
            {
                d->diagnostic.last_accel_sample_sequence = r->sample_sequence;
                d->last_accel_valid = 0U;
            }
            else if (r->sensor_id == ROBOT_MOTION_SENSOR_GAME_ROTATION_VECTOR)
            {
                d->diagnostic.last_rotation_sample_sequence = r->sample_sequence;
                d->last_rotation_valid = 0U;
                d->diagnostic.tilt_reference_dot_abs = 0.0f;
            }
            result->records_rejected++;
            continue;
        }

        if ((r->sensor_id == ROBOT_MOTION_SENSOR_ACCELEROMETER_UNCALIBRATED) ||
            (r->sensor_id == ROBOT_MOTION_SENSOR_ACCELEROMETER))
        {
            if (r->value_count < 3U)
            {
                d->diagnostic.last_accel_sample_sequence = r->sample_sequence;
                d->last_accel_valid = 0U;
                result->records_rejected++;
                continue;
            }
            result->records_used++;
            event_type = process_accelerometer(d, config, r, &axis_id);
        }
        else if (r->sensor_id == ROBOT_MOTION_SENSOR_GAME_ROTATION_VECTOR)
        {
            if (r->value_count < 4U)
            {
                d->diagnostic.last_rotation_sample_sequence = r->sample_sequence;
                d->last_rotation_valid = 0U;
                d->diagnostic.tilt_reference_dot_abs = 0.0f;
                result->records_rejected++;
                continue;
            }
            result->records_used++;
            event_type = process_rotation_vector(d, config, r, &axis_id);
            if ((event_type != ROBOT_MOTION_V2_EVENT_NONE) &&
                (d->detector_latched == 0U))
                latch_event(d, config, r->event_timestamp_ns);
        }
        else
        {
            result->records_rejected++;
            continue;
        }

        if ((event_type != ROBOT_MOTION_V2_EVENT_NONE) &&
            (r->event_timestamp_ns != 0U) &&
            (result->event_type == ROBOT_MOTION_V2_EVENT_NONE))
        {
            result->event_type = event_type;
            result->axis_id = axis_id;
            result->trigger_sensor_id = r->sensor_id;
            result->trigger_sample_sequence = r->sample_sequence;
            result->trigger_event_timestamp_ns = r->event_timestamp_ns;
        }
    }

    result->records_rejected = (uint16_t)(batch->record_count -
                                          result->records_used);
}
