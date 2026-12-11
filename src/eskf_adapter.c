/**
 * @file eskf_adapter.c
 * @brief Hardware-neutral timestamp, unit, and measurement adapter for ESKF.
 */

#include <aerakia/eskf_adapter.h>

#include "eskf_math.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float clampf(float value, float minimum, float maximum)
{
    return fminf(maximum, fmaxf(minimum, value));
}

static bool vector_is_finite(AerakiaVec3f vector)
{
    return isfinite(vector.x) && isfinite(vector.y) && isfinite(vector.z);
}

static bool state_is_finite_and_normalized(const ESKF_NominalState *state)
{
    int axis;
    eskf_float_t quaternion_norm_squared = ESKF_SCALAR(0.0);
    if (state == NULL) return false;
    for (axis = 0; axis < 3; ++axis) {
        if (!isfinite(state->p[axis]) || !isfinite(state->v[axis])
            || !isfinite(state->ab[axis]) || !isfinite(state->gb[axis])) {
            return false;
        }
    }
    for (axis = 0; axis < 4; ++axis) {
        if (!isfinite(state->q[axis])) return false;
        quaternion_norm_squared += state->q[axis] * state->q[axis];
    }
    return isfinite(quaternion_norm_squared)
        && ESKF_ABS(quaternion_norm_squared - ESKF_SCALAR(1.0))
            <= ESKF_SCALAR(1.0e-3);
}

static float vector_norm(AerakiaVec3f vector)
{
    return sqrtf(vector.x * vector.x + vector.y * vector.y + vector.z * vector.z);
}

static float vector_distance(AerakiaVec3f first, AerakiaVec3f second)
{
    const AerakiaVec3f difference = {
        first.x - second.x, first.y - second.y, first.z - second.z
    };
    return vector_norm(difference);
}

static AerakiaStatus validate_aiding_timestamp(
    const AerakiaEskf *filter,
    uint64_t timestamp_us,
    uint64_t last_source_timestamp_us,
    bool has_source_timestamp
)
{
    double age_s;
    if (filter == NULL || !filter->has_timestamp) return AERAKIA_STATUS_TIMESTAMP_ERROR;
    if (timestamp_us > filter->last_timestamp_us) return AERAKIA_STATUS_TIMESTAMP_ERROR;
    if (has_source_timestamp && timestamp_us <= last_source_timestamp_us) {
        return AERAKIA_STATUS_TIMESTAMP_ERROR;
    }
    age_s = (double)(filter->last_timestamp_us - timestamp_us) * 1.0e-6;
    if (filter->config.maximum_aiding_age_s >= 0.0f
        && age_s > filter->config.maximum_aiding_age_s) {
        return AERAKIA_STATUS_STALE_MEASUREMENT;
    }
    return AERAKIA_STATUS_OK;
}

static void mark_horizontal_position_aiding(AerakiaEskf *filter, uint64_t timestamp_us)
{
    if (filter == NULL || !filter->has_timestamp || timestamp_us > filter->last_timestamp_us) {
        return;
    }
    filter->last_horizontal_position_aiding_timestamp_us = timestamp_us;
    filter->has_horizontal_position_aiding_timestamp = true;
    filter->horizontal_position_initialized = true;
}

static void mark_horizontal_velocity_aiding(AerakiaEskf *filter, uint64_t timestamp_us)
{
    if (filter == NULL || !filter->has_timestamp || timestamp_us > filter->last_timestamp_us) {
        return;
    }
    filter->last_horizontal_velocity_aiding_timestamp_us = timestamp_us;
    filter->has_horizontal_velocity_aiding_timestamp = true;
}

static void mark_heading_aiding(AerakiaEskf *filter, uint64_t timestamp_us)
{
    if (filter == NULL || !filter->has_timestamp || timestamp_us > filter->last_timestamp_us) return;
    filter->last_heading_aiding_timestamp_us = timestamp_us;
    filter->has_heading_aiding_timestamp = true;
}

static void mark_vertical_position_aiding(AerakiaEskf *filter, uint64_t timestamp_us)
{
    if (filter == NULL || !filter->has_timestamp || timestamp_us > filter->last_timestamp_us) return;
    filter->last_vertical_position_aiding_timestamp_us = timestamp_us;
    filter->has_vertical_position_aiding_timestamp = true;
}

static void mark_vertical_velocity_aiding(AerakiaEskf *filter, uint64_t timestamp_us)
{
    if (filter == NULL || !filter->has_timestamp || timestamp_us > filter->last_timestamp_us) return;
    filter->last_vertical_velocity_aiding_timestamp_us = timestamp_us;
    filter->has_vertical_velocity_aiding_timestamp = true;
}

static void clear_recovery_candidate(AerakiaEskf *filter)
{
    if (filter == NULL) return;
    memset(&filter->recovery_candidate, 0, sizeof(filter->recovery_candidate));
    filter->recovery_candidate_start_timestamp_us = 0U;
    filter->recovery_candidate_consistent_observations = 0U;
    filter->has_recovery_candidate = false;
}

void aerakia_eskf_break_gps_source_continuity(AerakiaEskf *filter)
{
    if (filter == NULL) return;
    clear_recovery_candidate(filter);
    filter->position_accepted = false;
    filter->velocity_accepted = false;
    filter->navigation_recovered = false;
    filter->has_horizontal_position_aiding_timestamp = false;
    filter->has_horizontal_velocity_aiding_timestamp = false;
    /* A paired GPS observation updates all three position and velocity axes.
     * Until aiding provenance is represented per axis/source, retaining its
     * vertical validity across a receiver lifecycle boundary would claim
     * evidence that the private supervisor has explicitly revoked.  A later
     * independent barometer or velocity observation can qualify its own axis
     * again without resetting the nominal state. */
    filter->has_vertical_position_aiding_timestamp = false;
    filter->has_vertical_velocity_aiding_timestamp = false;
    filter->horizontal_position_initialized = false;
    filter->navigation_recovery_probationary = false;
    filter->navigation_recovery_probation_acceptances = 0U;
    filter->navigation_recovery_probation_start_timestamp_us = 0U;
    filter->navigation_recovery_probation_last_timestamp_us = 0U;
    filter->navigation_recovery_source_id = 0U;
    filter->navigation_recovery_source_generation = 0U;
    filter->navigation_recovery_quality_sequence = 0U;
}

void aerakia_eskf_break_heading_source_continuity(AerakiaEskf *filter)
{
    if (filter == NULL) return;
    filter->heading_accepted = false;
    filter->has_heading_aiding_timestamp = false;
}

static bool recovery_candidate_is_quality_bounded(
    const AerakiaEskf *filter,
    const AerakiaGpsObservation *observation
)
{
    return observation->source_id != 0U && observation->quality_sequence != 0U
        && observation->position_variance_m2 <= filter->config.recovery_max_position_variance_m2
        && observation->velocity_variance_m2_s2
            <= filter->config.recovery_max_velocity_variance_m2_s2;
}

static void record_recovery_candidate(
    AerakiaEskf *filter,
    const AerakiaGpsObservation *observation
)
{
    if (!recovery_candidate_is_quality_bounded(filter, observation)) {
        clear_recovery_candidate(filter);
        return;
    }
    if (filter->has_recovery_candidate
        && observation->timestamp_us > filter->recovery_candidate.timestamp_us
        && observation->source_id == filter->recovery_candidate.source_id
        && observation->source_generation == filter->recovery_candidate.source_generation
        && observation->quality_sequence == filter->recovery_candidate.quality_sequence) {
        const float dt_s = (float)(
            (double)(observation->timestamp_us - filter->recovery_candidate.timestamp_us) * 1.0e-6
        );
        const AerakiaVec3f expected_position = {
            filter->recovery_candidate.position_ned_m.x
                + 0.5f * (filter->recovery_candidate.velocity_ned_m_s.x
                          + observation->velocity_ned_m_s.x) * dt_s,
            filter->recovery_candidate.position_ned_m.y
                + 0.5f * (filter->recovery_candidate.velocity_ned_m_s.y
                          + observation->velocity_ned_m_s.y) * dt_s,
            filter->recovery_candidate.position_ned_m.z
                + 0.5f * (filter->recovery_candidate.velocity_ned_m_s.z
                          + observation->velocity_ned_m_s.z) * dt_s,
        };
        const bool consistent = dt_s <= filter->config.navigation_recovery_max_candidate_gap_s
            && vector_distance(expected_position, observation->position_ned_m)
                <= filter->config.recovery_position_consistency_m
            && vector_distance(
                   filter->recovery_candidate.velocity_ned_m_s,
                   observation->velocity_ned_m_s
               ) <= filter->config.recovery_velocity_consistency_m_s;
        if (consistent) {
            filter->recovery_candidate_consistent_observations++;
        } else {
            filter->recovery_candidate_consistent_observations = 1U;
            filter->recovery_candidate_start_timestamp_us = observation->timestamp_us;
        }
    } else {
        filter->recovery_candidate_consistent_observations = 1U;
        filter->recovery_candidate_start_timestamp_us = observation->timestamp_us;
    }
    filter->recovery_candidate = *observation;
    filter->has_recovery_candidate = true;
}

static bool recovery_probation_source_matches(
    const AerakiaEskf *filter,
    const AerakiaGpsObservation *observation
)
{
    return filter != NULL && observation != NULL
        && observation->source_id == filter->navigation_recovery_source_id
        && observation->source_generation == filter->navigation_recovery_source_generation
        && observation->quality_sequence == filter->navigation_recovery_quality_sequence;
}

static bool recovery_probation_accepts(
    AerakiaEskf *filter,
    const AerakiaGpsObservation *observation,
    bool paired_update_accepted
)
{
    if (!filter->navigation_recovery_probationary) return true;
    if (!paired_update_accepted || !recovery_probation_source_matches(filter, observation)) {
        filter->navigation_recovery_probation_acceptances = 0U;
        filter->navigation_recovery_probation_start_timestamp_us = 0U;
        return false;
    }
    if (filter->navigation_recovery_probation_last_timestamp_us != 0U) {
        const bool ordered = observation->timestamp_us
            > filter->navigation_recovery_probation_last_timestamp_us;
        const double gap_s = ordered
            ? (double)(observation->timestamp_us
                - filter->navigation_recovery_probation_last_timestamp_us) * 1.0e-6
            : INFINITY;
        if (!ordered || gap_s > filter->config.navigation_recovery_probation_max_update_gap_s) {
            filter->navigation_recovery_probation_acceptances = 0U;
            filter->navigation_recovery_probation_start_timestamp_us = 0U;
        }
    }
    if (filter->navigation_recovery_probation_start_timestamp_us == 0U) {
        filter->navigation_recovery_probation_start_timestamp_us = observation->timestamp_us;
    }
    filter->navigation_recovery_probation_last_timestamp_us = observation->timestamp_us;
    filter->navigation_recovery_probation_acceptances++;
    if (filter->navigation_recovery_probation_acceptances
        < filter->config.navigation_recovery_probationary_acceptances) return false;
    if ((double)(observation->timestamp_us
            - filter->navigation_recovery_probation_start_timestamp_us) * 1.0e-6 + 1.0e-6
        < filter->config.navigation_recovery_probation_min_duration_s) return false;
    filter->navigation_recovery_probationary = false;
    return true;
}

static AerakiaVec3f quaternion_to_euler(const eskf_float_t q[4])
{
    AerakiaVec3f result;
    const float w = (float)q[0];
    const float x = (float)q[1];
    const float y = (float)q[2];
    const float z = (float)q[3];
    const float sin_pitch = clampf(2.0f * (w * y - z * x), -1.0f, 1.0f);

    result.x = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    result.y = asinf(sin_pitch);
    result.z = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
    return result;
}

static AerakiaVec3f gravity_body_from_quaternion(const eskf_float_t q[4])
{
    const float w = (float)q[0];
    const float x = (float)q[1];
    const float y = (float)q[2];
    const float z = (float)q[3];
    AerakiaVec3f gravity = {
        -2.0f * (x * z - w * y),
        -2.0f * (y * z + w * x),
        -(1.0f - 2.0f * (x * x + y * y)),
    };
    return gravity;
}

static void reset_static_collection(AerakiaEskf *filter)
{
    memset(filter->static_acceleration_sum, 0, sizeof(filter->static_acceleration_sum));
    memset(filter->static_angular_rate_sum, 0, sizeof(filter->static_angular_rate_sum));
    memset(filter->static_magnetic_sum, 0, sizeof(filter->static_magnetic_sum));
    memset(filter->static_acceleration_m2, 0, sizeof(filter->static_acceleration_m2));
    memset(filter->static_angular_rate_m2, 0, sizeof(filter->static_angular_rate_m2));
    filter->static_settling_start_timestamp_us = 0U;
    filter->static_settling_active = false;
    filter->static_alignment_start_timestamp_us = 0U;
    filter->static_alignment_samples = 0U;
    filter->static_magnetic_samples = 0U;
}

static bool sample_is_stationary(const AerakiaEskf *filter, const AerakiaImuSample *sample)
{
    AerakiaVec3f corrected_acceleration;
    if ((sample->flags & AERAKIA_SAMPLE_STATIONARY) == 0U) {
        return false;
    }
    corrected_acceleration = sample->acceleration_m_s2;
    if (filter->multi_pose_static_calibration_applied) {
        corrected_acceleration.x -= (float)filter->core.state.ab[0];
        corrected_acceleration.y -= (float)filter->core.state.ab[1];
        corrected_acceleration.z -= (float)filter->core.state.ab[2];
    }
    return vector_norm(sample->angular_rate_rad_s)
            <= filter->config.stationary_gyro_threshold_rad_s
        && fabsf(vector_norm(corrected_acceleration) - AERAKIA_GRAVITY_M_S2)
            <= filter->config.stationary_acceleration_tolerance_m_s2;
}

static bool static_alignment_ready(const AerakiaEskf *filter, uint64_t timestamp_us)
{
    const double duration_s = (double)(timestamp_us - filter->static_alignment_start_timestamp_us)
        * 1.0e-6;
    return filter->static_alignment_samples >= filter->config.static_alignment_min_samples
        && duration_s >= filter->config.static_alignment_duration_s;
}

static void collect_static_sample(AerakiaEskf *filter, const AerakiaImuSample *sample)
{
    int axis;
    bool magnetic_accepted = false;
    const double acceleration[3] = {sample->acceleration_m_s2.x,
        sample->acceleration_m_s2.y, sample->acceleration_m_s2.z};
    const double angular_rate[3] = {sample->angular_rate_rad_s.x,
        sample->angular_rate_rad_s.y, sample->angular_rate_rad_s.z};
    if (!filter->static_settling_active) {
        filter->static_settling_start_timestamp_us = sample->timestamp_us;
        filter->static_settling_active = true;
    }
    if ((double)(sample->timestamp_us - filter->static_settling_start_timestamp_us)
        * 1.0e-6 < filter->config.static_alignment_settling_duration_s) {
        return;
    }
    if (filter->static_alignment_samples == 0U) {
        filter->static_alignment_start_timestamp_us = sample->timestamp_us;
    }
    for (axis = 0; axis < 3; ++axis) {
        const double count = (double)filter->static_alignment_samples;
        const double old_acc_mean = count > 0.0 ? filter->static_acceleration_sum[axis] / count : 0.0;
        const double old_gyr_mean = count > 0.0 ? filter->static_angular_rate_sum[axis] / count : 0.0;
        filter->static_acceleration_sum[axis] += acceleration[axis];
        filter->static_angular_rate_sum[axis] += angular_rate[axis];
        filter->static_acceleration_m2[axis] += (acceleration[axis] - old_acc_mean)
            * (acceleration[axis] - filter->static_acceleration_sum[axis] / (count + 1.0));
        filter->static_angular_rate_m2[axis] += (angular_rate[axis] - old_gyr_mean)
            * (angular_rate[axis] - filter->static_angular_rate_sum[axis] / (count + 1.0));
    }
    filter->static_alignment_samples++;

    if (filter->config.fuse_magnetometer
        && (sample->flags & AERAKIA_SAMPLE_MAG_VALID) != 0U
        && vector_is_finite(sample->magnetic_field_ut)) {
        magnetic_accepted = !filter->config.gate_magnetometer
            || aerakia_mag_gate_accept(
                &filter->magnetic_gate,
                sample->magnetic_field_ut.x,
                sample->magnetic_field_ut.y,
                sample->magnetic_field_ut.z
            );
        if (magnetic_accepted) {
            filter->static_magnetic_sum[0] += sample->magnetic_field_ut.x;
            filter->static_magnetic_sum[1] += sample->magnetic_field_ut.y;
            filter->static_magnetic_sum[2] += sample->magnetic_field_ut.z;
            filter->static_magnetic_samples++;
        }
    }

    if (static_alignment_ready(filter, sample->timestamp_us)) {
        eskf_float_t acceleration_mean[3];
        eskf_float_t tilt_acceleration_mean[3];
        eskf_float_t angular_rate_mean[3];
        const double inverse_count = 1.0 / (double)filter->static_alignment_samples;
        const double gyro_limit = filter->config.static_alignment_max_gyro_std_rad_s;
        const double accel_limit = filter->config.static_alignment_max_accel_std_m_s2;
        const double dof = (double)filter->static_alignment_samples - 1.0;
        for (axis = 0; axis < 3; ++axis) {
            if ((gyro_limit > 0.0 && (dof <= 0.0
                    || filter->static_angular_rate_m2[axis] > dof * gyro_limit * gyro_limit))
                || (accel_limit > 0.0 && (dof <= 0.0
                    || filter->static_acceleration_m2[axis] > dof * accel_limit * accel_limit))) {
                /* A failed window contributes nothing to the bias or attitude seed. */
                reset_static_collection(filter);
                return;
            }
        }
        for (axis = 0; axis < 3; ++axis) {
            acceleration_mean[axis] = filter->static_acceleration_sum[axis] * inverse_count;
            tilt_acceleration_mean[axis] = acceleration_mean[axis];
            angular_rate_mean[axis] = filter->static_angular_rate_sum[axis] * inverse_count;
        }
        /*
         * A multi-pose seed estimates the constant body-frame accelerometer
         * offset before this one-pose gravity alignment.  Aligning raw means
         * would reintroduce the exact bias-as-tilt ambiguity the calibration
         * is intended to remove.
         */
        if (filter->multi_pose_static_calibration_applied) {
            for (axis = 0; axis < 3; ++axis) {
                tilt_acceleration_mean[axis] -= filter->core.state.ab[axis];
            }
        }
        if (filter->config.static_align_attitude && !filter->attitude_seeded) {
            eskf_float_t attitude_variance[3] = {
                filter->core.P[0][0], filter->core.P[1][1], filter->core.P[2][2]
            };
            filter->static_tilt_alignment_complete =
                eskf_align_static_tilt(&filter->core, tilt_acceleration_mean);
            if (filter->static_tilt_alignment_complete) {
                const eskf_float_t tilt_variance =
                    filter->config.static_tilt_uncertainty_rad
                    * filter->config.static_tilt_uncertainty_rad;
                attitude_variance[0] = tilt_variance;
                attitude_variance[1] = tilt_variance;
            }
            if (filter->static_tilt_alignment_complete
                && filter->static_magnetic_samples > 0U) {
                eskf_float_t magnetic_mean[3];
                const double inverse_magnetic_count =
                    1.0 / (double)filter->static_magnetic_samples;
                for (axis = 0; axis < 3; ++axis) {
                    magnetic_mean[axis] =
                        filter->static_magnetic_sum[axis] * inverse_magnetic_count;
                }
                filter->static_heading_alignment_complete =
                    eskf_align_static_heading(&filter->core, magnetic_mean);
                if (filter->static_heading_alignment_complete) {
                    mark_heading_aiding(filter, sample->timestamp_us);
                    attitude_variance[2] = filter->config.static_heading_uncertainty_rad
                        * filter->config.static_heading_uncertainty_rad;
                }
            }
            if (filter->static_tilt_alignment_complete) {
                (void)eskf_reset_attitude_covariance(&filter->core, attitude_variance);
            }
        }
        if (!filter->multi_pose_static_calibration_applied) {
            eskf_align_static_bias_means(&filter->core, acceleration_mean, angular_rate_mean);
        }
        filter->static_alignment_complete = true;
        filter->last_zero_velocity_timestamp_us = sample->timestamp_us;
    }
}

void aerakia_eskf_default_config(AerakiaEskfConfig *config)
{
    if (config == NULL) {
        return;
    }
    config->minimum_dt_s = 0.0001f;
    config->maximum_dt_s = 0.1f;
    /* Keep these defaults identical to the portable core's eskf_init profile. */
    config->process_noise.sigma_acc = 0.1;
    config->process_noise.sigma_gyr = 0.01;
    config->process_noise.sigma_acc_bias = 0.001;
    config->process_noise.sigma_gyr_bias = 0.0001;
    config->maximum_aiding_age_s = 0.5f;
    config->maximum_horizontal_position_dead_reckoning_s = 5.0f;
    config->maximum_horizontal_velocity_dead_reckoning_s = 5.0f;
    config->maximum_heading_dead_reckoning_s = 2.0f;
    config->maximum_vertical_position_dead_reckoning_s = 5.0f;
    config->maximum_vertical_velocity_dead_reckoning_s = 5.0f;
    config->fuse_magnetometer = false;
    config->gate_magnetometer = true;
    config->magnetometer_variance = 0.05f;
    config->magnetic_reference_ned[0] = 1.0f;
    config->magnetic_reference_ned[1] = 0.0f;
    config->magnetic_reference_ned[2] = 0.0f;
    config->navigation_recovery_rejection_limit = 10U;
    config->navigation_recovery_min_consistent_observations = 3U;
    config->navigation_recovery_probationary_acceptances = 3U;
    config->navigation_recovery_max_candidate_gap_s = 0.3f;
    config->navigation_recovery_min_candidate_duration_s = 0.2f;
    config->navigation_recovery_authorization_max_age_s = 0.25f;
    config->navigation_recovery_probation_min_duration_s = 0.2f;
    config->navigation_recovery_probation_max_update_gap_s = 0.3f;
    config->recovery_max_position_variance_m2 = 100.0f;
    config->recovery_max_velocity_variance_m2_s2 = 25.0f;
    config->recovery_position_consistency_m = 10.0f;
    config->recovery_velocity_consistency_m_s = 5.0f;
    config->recovery_max_position_correction_m = 100.0f;
    config->recovery_max_velocity_correction_m_s = 20.0f;
    config->recovery_position_variance_floor_m2 = 25.0f;
    config->recovery_velocity_variance_floor_m2_s2 = 4.0f;
    config->enable_static_alignment = true;
    config->static_align_attitude = true;
    config->static_alignment_duration_s = 1.0f;
    config->static_alignment_min_samples = 100U;
    config->static_alignment_settling_duration_s = 0.0f;
    config->static_alignment_max_gyro_std_rad_s = 0.0f;
    config->static_alignment_max_accel_std_m_s2 = 0.0f;
    /* Conservative floors include residual calibration and mounting error. */
    config->static_tilt_uncertainty_rad = 2.0f * AERAKIA_PI_F / 180.0f;
    config->static_heading_uncertainty_rad = 10.0f * AERAKIA_PI_F / 180.0f;
    /* Do not claim calibration precision until FCOne characterization exists. */
    config->multi_pose_accelerometer_bias_variance_m2_s4 = 4.0e-2f;
    config->multi_pose_gyroscope_bias_variance_rad2_s2 = 1.0e-4f;
    config->stationary_gyro_threshold_rad_s = 0.05f;
    config->stationary_acceleration_tolerance_m_s2 = 0.20f * AERAKIA_GRAVITY_M_S2;
    config->zero_velocity_interval_s = 0.10f;
    config->zero_velocity_variance_m2_s2 = 0.01f;
    aerakia_mag_gate_default_config(&config->magnetic_gate);
}

static bool process_noise_config_is_valid(const ESKF_Config *config)
{
    return config != NULL
        && isfinite(config->sigma_acc) && config->sigma_acc >= 0.0
        && isfinite(config->sigma_gyr) && config->sigma_gyr >= 0.0
        && isfinite(config->sigma_acc_bias) && config->sigma_acc_bias >= 0.0
        && isfinite(config->sigma_gyr_bias) && config->sigma_gyr_bias >= 0.0;
}

void aerakia_eskf_init(
    AerakiaEskf *filter,
    const AerakiaEskfConfig *config,
    const double initial_position_ned_m[3],
    const double initial_quaternion_wxyz[4]
)
{
    AerakiaEskfConfig defaults;
    eskf_float_t reference[3];
    eskf_float_t initial_position[3];
    eskf_float_t initial_quaternion[4];
    const eskf_float_t *core_position = NULL;
    const eskf_float_t *core_quaternion = NULL;
    int axis;

    if (filter == NULL) {
        return;
    }
    aerakia_eskf_default_config(&defaults);
    memset(filter, 0, sizeof(*filter));
    filter->config = config != NULL ? *config : defaults;
    if (!process_noise_config_is_valid(&filter->config.process_noise)) {
        /* Treat the four values as one reviewed profile; never retain a partial invalid profile. */
        filter->config.process_noise = defaults.process_noise;
    }
    if (filter->config.navigation_recovery_min_consistent_observations < 2U) {
        filter->config.navigation_recovery_min_consistent_observations = 2U;
    }
    if (filter->config.navigation_recovery_probationary_acceptances < 1U) {
        filter->config.navigation_recovery_probationary_acceptances = 1U;
    }
    if (!isfinite(filter->config.navigation_recovery_max_candidate_gap_s)
        || filter->config.navigation_recovery_max_candidate_gap_s <= 0.0f) {
        filter->config.navigation_recovery_max_candidate_gap_s = 0.3f;
    }
    if (!isfinite(filter->config.navigation_recovery_min_candidate_duration_s)
        || filter->config.navigation_recovery_min_candidate_duration_s < 0.0f) {
        filter->config.navigation_recovery_min_candidate_duration_s = 0.2f;
    }
    if (!isfinite(filter->config.navigation_recovery_authorization_max_age_s)
        || filter->config.navigation_recovery_authorization_max_age_s < 0.0f) {
        filter->config.navigation_recovery_authorization_max_age_s = 0.25f;
    }
    if (!isfinite(filter->config.navigation_recovery_probation_min_duration_s)
        || filter->config.navigation_recovery_probation_min_duration_s < 0.0f) {
        filter->config.navigation_recovery_probation_min_duration_s = 0.2f;
    }
    if (!isfinite(filter->config.navigation_recovery_probation_max_update_gap_s)
        || filter->config.navigation_recovery_probation_max_update_gap_s <= 0.0f) {
        filter->config.navigation_recovery_probation_max_update_gap_s = 0.3f;
    }
    if (!isfinite(filter->config.static_alignment_settling_duration_s)
        || filter->config.static_alignment_settling_duration_s < 0.0f) {
        filter->config.static_alignment_settling_duration_s = defaults.static_alignment_settling_duration_s;
    }
    if (!isfinite(filter->config.static_alignment_max_gyro_std_rad_s)
        || filter->config.static_alignment_max_gyro_std_rad_s < 0.0f) {
        filter->config.static_alignment_max_gyro_std_rad_s = defaults.static_alignment_max_gyro_std_rad_s;
    }
    if (!isfinite(filter->config.static_alignment_max_accel_std_m_s2)
        || filter->config.static_alignment_max_accel_std_m_s2 < 0.0f) {
        filter->config.static_alignment_max_accel_std_m_s2 = defaults.static_alignment_max_accel_std_m_s2;
    }
    filter->horizontal_position_initialized = initial_position_ned_m != NULL;
    filter->attitude_seeded = initial_quaternion_wxyz != NULL;
    if (initial_position_ned_m != NULL) {
        for (axis = 0; axis < 3; ++axis) {
            initial_position[axis] = (eskf_float_t)initial_position_ned_m[axis];
        }
        core_position = initial_position;
    }
    if (initial_quaternion_wxyz != NULL) {
        for (axis = 0; axis < 4; ++axis) {
            initial_quaternion[axis] = (eskf_float_t)initial_quaternion_wxyz[axis];
        }
        core_quaternion = initial_quaternion;
    }
    eskf_init(&filter->core, core_position, core_quaternion);
    eskf_set_config(&filter->core, &filter->config.process_noise);
    aerakia_mag_gate_init(&filter->magnetic_gate, &filter->config.magnetic_gate);
    reference[0] = filter->config.magnetic_reference_ned[0];
    reference[1] = filter->config.magnetic_reference_ned[1];
    reference[2] = filter->config.magnetic_reference_ned[2];
    if (!eskf_set_mag_reference(&filter->core, reference)) {
        /* A malformed yaw datum must not silently enable magnetic fusion. */
        filter->config.fuse_magnetometer = false;
        filter->config.gate_magnetometer = false;
        filter->config.magnetic_reference_ned[0] = defaults.magnetic_reference_ned[0];
        filter->config.magnetic_reference_ned[1] = defaults.magnetic_reference_ned[1];
        filter->config.magnetic_reference_ned[2] = defaults.magnetic_reference_ned[2];
    }
}

AerakiaStatus aerakia_eskf_apply_static_imu_calibration(
    AerakiaEskf *filter,
    const AerakiaStaticImuCalibrationResult *calibration
)
{
    eskf_float_t accelerometer_bias[3];
    eskf_float_t gyroscope_bias[3];
    if (filter == NULL || calibration == NULL || !calibration->accepted
        || calibration->status != AERAKIA_STATIC_IMU_CALIBRATION_OK
        || filter->has_timestamp || filter->static_alignment_complete
        || filter->multi_pose_static_calibration_applied
        || !isfinite(filter->config.multi_pose_accelerometer_bias_variance_m2_s4)
        || !isfinite(filter->config.multi_pose_gyroscope_bias_variance_rad2_s2)
        || filter->config.multi_pose_accelerometer_bias_variance_m2_s4 <= 0.0f
        || filter->config.multi_pose_gyroscope_bias_variance_rad2_s2 <= 0.0f) {
        return AERAKIA_STATUS_INVALID_ARGUMENT;
    }
    accelerometer_bias[0] = calibration->accelerometer_bias_m_s2.x;
    accelerometer_bias[1] = calibration->accelerometer_bias_m_s2.y;
    accelerometer_bias[2] = calibration->accelerometer_bias_m_s2.z;
    gyroscope_bias[0] = calibration->gyroscope_bias_rad_s.x;
    gyroscope_bias[1] = calibration->gyroscope_bias_rad_s.y;
    gyroscope_bias[2] = calibration->gyroscope_bias_rad_s.z;
    if (!eskf_seed_imu_biases(
            &filter->core,
            accelerometer_bias,
            gyroscope_bias,
            (eskf_float_t)filter->config.multi_pose_accelerometer_bias_variance_m2_s4,
            (eskf_float_t)filter->config.multi_pose_gyroscope_bias_variance_rad2_s2
        )) {
        return AERAKIA_STATUS_INVALID_ARGUMENT;
    }
    filter->multi_pose_static_calibration_applied = true;
    return AERAKIA_STATUS_OK;
}

AerakiaStatus aerakia_eskf_process_imu(
    AerakiaEskf *filter,
    const AerakiaImuSample *sample,
    AerakiaNavigationEstimate *estimate
)
{
    eskf_float_t acceleration[3];
    eskf_float_t angular_rate[3];
    float dt = 0.0f;

    if (filter == NULL || sample == NULL) {
        return AERAKIA_STATUS_INVALID_ARGUMENT;
    }
    if ((sample->flags & (AERAKIA_SAMPLE_ACCEL_VALID | AERAKIA_SAMPLE_GYRO_VALID))
        != (AERAKIA_SAMPLE_ACCEL_VALID | AERAKIA_SAMPLE_GYRO_VALID)
        || !vector_is_finite(sample->acceleration_m_s2)
        || !vector_is_finite(sample->angular_rate_rad_s)) {
        if (!filter->static_alignment_complete) reset_static_collection(filter);
        filter->rejected_samples++;
        return AERAKIA_STATUS_MISSING_MEASUREMENT;
    }
    if (filter->has_timestamp && sample->timestamp_us <= filter->last_timestamp_us) {
        if (!filter->static_alignment_complete) reset_static_collection(filter);
        filter->rejected_samples++;
        return AERAKIA_STATUS_TIMESTAMP_ERROR;
    }

    if (filter->has_timestamp) {
        dt = (float)(sample->timestamp_us - filter->last_timestamp_us) * 1.0e-6f;
        if (dt < filter->config.minimum_dt_s || dt > filter->config.maximum_dt_s) {
            if (!filter->static_alignment_complete) reset_static_collection(filter);
            if (dt > filter->config.maximum_dt_s) {
                /* Re-anchor after a forward gap, without integrating/collecting it. */
                filter->last_timestamp_us = sample->timestamp_us;
            }
            filter->rejected_samples++;
            return AERAKIA_STATUS_TIMESTAMP_ERROR;
        }
    }

    filter->stationary_detected = sample_is_stationary(filter, sample);
    filter->zero_velocity_update_applied = false;
    if (filter->config.enable_static_alignment && !filter->static_alignment_complete
        && (sample->flags & AERAKIA_SAMPLE_STATIONARY) != 0U) {
        if (filter->stationary_detected) {
            collect_static_sample(filter, sample);
            filter->last_timestamp_us = sample->timestamp_us;
            filter->has_timestamp = true;
            aerakia_eskf_get_estimate(filter, estimate);
            return filter->static_alignment_complete
                ? AERAKIA_STATUS_INITIALIZED
                : AERAKIA_STATUS_ALIGNING;
        }
        reset_static_collection(filter);
    } else if (!filter->static_alignment_complete && !filter->stationary_detected) {
        reset_static_collection(filter);
    }

    if (!filter->has_timestamp) {
        filter->last_timestamp_us = sample->timestamp_us;
        filter->has_timestamp = true;
        aerakia_eskf_get_estimate(filter, estimate);
        return AERAKIA_STATUS_INITIALIZED;
    }
    filter->last_timestamp_us = sample->timestamp_us;

    acceleration[0] = sample->acceleration_m_s2.x;
    acceleration[1] = sample->acceleration_m_s2.y;
    acceleration[2] = sample->acceleration_m_s2.z;
    angular_rate[0] = sample->angular_rate_rad_s.x;
    angular_rate[1] = sample->angular_rate_rad_s.y;
    angular_rate[2] = sample->angular_rate_rad_s.z;
    eskf_predict(&filter->core, acceleration, angular_rate, (eskf_float_t)dt);

    if (filter->static_alignment_complete && filter->stationary_detected
        && filter->config.zero_velocity_interval_s > 0.0f
        && sample->timestamp_us - filter->last_zero_velocity_timestamp_us
            >= (uint64_t)(filter->config.zero_velocity_interval_s * 1.0e6f)) {
        eskf_update_static_constraint(&filter->core, filter->config.zero_velocity_variance_m2_s2);
        filter->last_zero_velocity_timestamp_us = sample->timestamp_us;
        filter->zero_velocity_update_applied = true;
        filter->zero_velocity_update_count++;
        mark_horizontal_velocity_aiding(filter, sample->timestamp_us);
        mark_vertical_velocity_aiding(filter, sample->timestamp_us);
    }

    filter->magnetometer_accepted = false;
    memset(&filter->last_magnetometer_innovation, 0, sizeof(filter->last_magnetometer_innovation));
    if (filter->config.fuse_magnetometer
        && (sample->flags & AERAKIA_SAMPLE_MAG_VALID) != 0U
        && vector_is_finite(sample->magnetic_field_ut)) {
        bool use_magnetometer = true;
        eskf_float_t magnetic[3];
        if (filter->config.gate_magnetometer) {
            use_magnetometer = aerakia_mag_gate_accept(
                &filter->magnetic_gate,
                sample->magnetic_field_ut.x,
                sample->magnetic_field_ut.y,
                sample->magnetic_field_ut.z
            );
        }
        if (use_magnetometer) {
            magnetic[0] = sample->magnetic_field_ut.x;
            magnetic[1] = sample->magnetic_field_ut.y;
            magnetic[2] = sample->magnetic_field_ut.z;
            eskf_update_mag(
                &filter->core,
                magnetic,
                filter->config.magnetometer_variance,
                &filter->last_magnetometer_innovation
            );
            filter->magnetometer_accepted = filter->last_magnetometer_innovation.accepted;
            if (filter->magnetometer_accepted) {
                mark_heading_aiding(filter, sample->timestamp_us);
            }
        }
    }

    aerakia_eskf_get_estimate(filter, estimate);
    return estimate == NULL || estimate->healthy
        ? AERAKIA_STATUS_OK
        : AERAKIA_STATUS_NUMERICAL_ERROR;
}

void aerakia_eskf_update_position(
    AerakiaEskf *filter,
    AerakiaVec3f position_ned_m,
    float variance_m2
)
{
    eskf_float_t position[3];
    if (filter == NULL || variance_m2 <= 0.0f || !vector_is_finite(position_ned_m)) {
        return;
    }
    position[0] = position_ned_m.x;
    position[1] = position_ned_m.y;
    position[2] = position_ned_m.z;
    memset(&filter->last_position_innovation, 0, sizeof(filter->last_position_innovation));
    eskf_update_position(&filter->core, position, variance_m2, &filter->last_position_innovation);
    filter->position_accepted = filter->last_position_innovation.accepted;
    if (filter->position_accepted && !filter->navigation_recovery_probationary) {
        mark_horizontal_position_aiding(filter, filter->last_timestamp_us);
        mark_vertical_position_aiding(filter, filter->last_timestamp_us);
    }
}

void aerakia_eskf_update_velocity(
    AerakiaEskf *filter,
    AerakiaVec3f velocity_ned_m_s,
    float variance_m2_s2
)
{
    eskf_float_t velocity[3];
    if (filter == NULL || variance_m2_s2 <= 0.0f || !vector_is_finite(velocity_ned_m_s)) {
        return;
    }
    velocity[0] = velocity_ned_m_s.x;
    velocity[1] = velocity_ned_m_s.y;
    velocity[2] = velocity_ned_m_s.z;
    memset(&filter->last_velocity_innovation, 0, sizeof(filter->last_velocity_innovation));
    eskf_update_velocity(&filter->core, velocity, variance_m2_s2, &filter->last_velocity_innovation);
    filter->velocity_accepted = filter->last_velocity_innovation.accepted;
    if (filter->velocity_accepted && !filter->navigation_recovery_probationary) {
        mark_horizontal_velocity_aiding(filter, filter->last_timestamp_us);
        mark_vertical_velocity_aiding(filter, filter->last_timestamp_us);
    }
}

void aerakia_eskf_update_gps(
    AerakiaEskf *filter,
    AerakiaVec3f position_ned_m,
    AerakiaVec3f velocity_ned_m_s,
    float position_variance_m2,
    float velocity_variance_m2_s2
)
{
    eskf_float_t position[3];
    eskf_float_t velocity[3];
    if (filter == NULL || !vector_is_finite(position_ned_m)
        || !vector_is_finite(velocity_ned_m_s) || position_variance_m2 <= 0.0f
        || velocity_variance_m2_s2 <= 0.0f) return;

    position[0] = position_ned_m.x;
    position[1] = position_ned_m.y;
    position[2] = position_ned_m.z;
    velocity[0] = velocity_ned_m_s.x;
    velocity[1] = velocity_ned_m_s.y;
    velocity[2] = velocity_ned_m_s.z;
    filter->navigation_recovered = false;
    memset(&filter->last_position_innovation, 0, sizeof(filter->last_position_innovation));
    memset(&filter->last_velocity_innovation, 0, sizeof(filter->last_velocity_innovation));
    eskf_update_position(
        &filter->core, position, position_variance_m2, &filter->last_position_innovation
    );
    eskf_update_velocity(
        &filter->core, velocity, velocity_variance_m2_s2, &filter->last_velocity_innovation
    );
    filter->position_accepted = filter->last_position_innovation.accepted;
    filter->velocity_accepted = filter->last_velocity_innovation.accepted;

    filter->consecutive_position_rejections = filter->position_accepted
        ? 0U : filter->consecutive_position_rejections + 1U;
    filter->consecutive_velocity_rejections = filter->velocity_accepted
        ? 0U : filter->consecutive_velocity_rejections + 1U;
    filter->consecutive_navigation_rejections =
        filter->consecutive_position_rejections > filter->consecutive_velocity_rejections
            ? filter->consecutive_position_rejections
            : filter->consecutive_velocity_rejections;
    if (!filter->navigation_recovery_probationary) {
        if (filter->position_accepted) {
            mark_horizontal_position_aiding(filter, filter->last_timestamp_us);
            mark_vertical_position_aiding(filter, filter->last_timestamp_us);
        }
        if (filter->velocity_accepted) {
            mark_horizontal_velocity_aiding(filter, filter->last_timestamp_us);
            mark_vertical_velocity_aiding(filter, filter->last_timestamp_us);
        }
    }
}

AerakiaStatus aerakia_eskf_update_gps_observation(
    AerakiaEskf *filter,
    const AerakiaGpsObservation *observation
)
{
    AerakiaStatus position_status;
    AerakiaStatus velocity_status;
    if (filter == NULL || observation == NULL) return AERAKIA_STATUS_INVALID_ARGUMENT;
    if (!vector_is_finite(observation->position_ned_m)
        || !vector_is_finite(observation->velocity_ned_m_s)
        || !isfinite(observation->position_variance_m2)
        || !isfinite(observation->velocity_variance_m2_s2)
        || observation->position_variance_m2 <= 0.0f
        || observation->velocity_variance_m2_s2 <= 0.0f) {
        return AERAKIA_STATUS_MISSING_MEASUREMENT;
    }
    position_status = validate_aiding_timestamp(
        filter, observation->timestamp_us, filter->last_position_timestamp_us,
        filter->has_position_timestamp
    );
    if (position_status != AERAKIA_STATUS_OK) return position_status;
    velocity_status = validate_aiding_timestamp(
        filter, observation->timestamp_us, filter->last_velocity_timestamp_us,
        filter->has_velocity_timestamp
    );
    if (velocity_status != AERAKIA_STATUS_OK) return velocity_status;
    if (filter->navigation_recovery_probationary
        && !recovery_probation_source_matches(filter, observation)) {
        return AERAKIA_STATUS_RECOVERY_REJECTED;
    }
    aerakia_eskf_update_gps(
        filter, observation->position_ned_m, observation->velocity_ned_m_s,
        observation->position_variance_m2, observation->velocity_variance_m2_s2
    );
    filter->last_gps_timestamp_us = observation->timestamp_us;
    filter->last_position_timestamp_us = observation->timestamp_us;
    filter->last_velocity_timestamp_us = observation->timestamp_us;
    filter->has_gps_timestamp = true;
    filter->has_position_timestamp = true;
    filter->has_velocity_timestamp = true;
    if (recovery_probation_accepts(
            filter, observation, filter->position_accepted && filter->velocity_accepted)) {
        if (filter->position_accepted) {
            mark_horizontal_position_aiding(filter, observation->timestamp_us);
            mark_vertical_position_aiding(filter, observation->timestamp_us);
        }
        if (filter->velocity_accepted) {
            mark_horizontal_velocity_aiding(filter, observation->timestamp_us);
            mark_vertical_velocity_aiding(filter, observation->timestamp_us);
        }
    }
    if (!filter->position_accepted && !filter->velocity_accepted) {
        record_recovery_candidate(filter, observation);
    } else {
        clear_recovery_candidate(filter);
    }
    return AERAKIA_STATUS_OK;
}

AerakiaStatus aerakia_eskf_authorize_navigation_recovery(
    AerakiaEskf *filter,
    const AerakiaNavigationRecoveryAuthorization *authorization
)
{
    AerakiaVec3f current_position;
    AerakiaVec3f current_velocity;
    eskf_float_t position[3];
    eskf_float_t velocity[3];
    float position_bound;
    float velocity_bound;

    if (filter == NULL || authorization == NULL) return AERAKIA_STATUS_INVALID_ARGUMENT;
    if (!authorization->source_quality_verified) return AERAKIA_STATUS_RECOVERY_REJECTED;
    if (!isfinite(authorization->maximum_position_correction_m)
        || !isfinite(authorization->maximum_velocity_correction_m_s)
        || authorization->maximum_position_correction_m <= 0.0f
        || authorization->maximum_velocity_correction_m_s <= 0.0f) {
        return AERAKIA_STATUS_INVALID_ARGUMENT;
    }
    if (!filter->has_recovery_candidate
        || authorization->observation_timestamp_us != filter->recovery_candidate.timestamp_us
        || !filter->has_timestamp
        || filter->last_timestamp_us < filter->recovery_candidate.timestamp_us
        || (double)(filter->last_timestamp_us - filter->recovery_candidate.timestamp_us) * 1.0e-6
            > filter->config.navigation_recovery_authorization_max_age_s
        || filter->config.navigation_recovery_rejection_limit == 0U
        || filter->consecutive_navigation_rejections
            < filter->config.navigation_recovery_rejection_limit
        || filter->recovery_candidate_consistent_observations
            < filter->config.navigation_recovery_min_consistent_observations
        || filter->recovery_candidate.timestamp_us < filter->recovery_candidate_start_timestamp_us
        || (double)(filter->recovery_candidate.timestamp_us
                - filter->recovery_candidate_start_timestamp_us) * 1.0e-6 + 1.0e-6
            < filter->config.navigation_recovery_min_candidate_duration_s) {
        return AERAKIA_STATUS_NOT_READY;
    }
    if (authorization->source_id != filter->recovery_candidate.source_id
        || authorization->source_generation != filter->recovery_candidate.source_generation
        || authorization->quality_sequence != filter->recovery_candidate.quality_sequence) {
        return AERAKIA_STATUS_RECOVERY_REJECTED;
    }

    current_position = (AerakiaVec3f){
        (float)filter->core.state.p[0],
        (float)filter->core.state.p[1],
        (float)filter->core.state.p[2],
    };
    current_velocity = (AerakiaVec3f){
        (float)filter->core.state.v[0],
        (float)filter->core.state.v[1],
        (float)filter->core.state.v[2],
    };
    position_bound = fminf(
        authorization->maximum_position_correction_m,
        filter->config.recovery_max_position_correction_m
    );
    velocity_bound = fminf(
        authorization->maximum_velocity_correction_m_s,
        filter->config.recovery_max_velocity_correction_m_s
    );
    if (vector_distance(current_position, filter->recovery_candidate.position_ned_m)
            > position_bound
        || vector_distance(current_velocity, filter->recovery_candidate.velocity_ned_m_s)
            > velocity_bound) {
        return AERAKIA_STATUS_RECOVERY_REJECTED;
    }

    position[0] = filter->recovery_candidate.position_ned_m.x;
    position[1] = filter->recovery_candidate.position_ned_m.y;
    position[2] = filter->recovery_candidate.position_ned_m.z;
    velocity[0] = filter->recovery_candidate.velocity_ned_m_s.x;
    velocity[1] = filter->recovery_candidate.velocity_ned_m_s.y;
    velocity[2] = filter->recovery_candidate.velocity_ned_m_s.z;
    eskf_reset_navigation(
        &filter->core,
        position,
        velocity,
        fmaxf(
            filter->recovery_candidate.position_variance_m2,
            filter->config.recovery_position_variance_floor_m2
        ),
        fmaxf(
            filter->recovery_candidate.velocity_variance_m2_s2,
            filter->config.recovery_velocity_variance_floor_m2_s2
        )
    );
    filter->navigation_recovered = true;
    filter->navigation_recovery_count++;
    filter->navigation_recovery_probationary = true;
    filter->navigation_recovery_probation_acceptances = 0U;
    filter->navigation_recovery_probation_start_timestamp_us = 0U;
    filter->navigation_recovery_probation_last_timestamp_us =
        filter->recovery_candidate.timestamp_us;
    filter->navigation_recovery_source_id = filter->recovery_candidate.source_id;
    filter->navigation_recovery_source_generation =
        filter->recovery_candidate.source_generation;
    filter->navigation_recovery_quality_sequence =
        filter->recovery_candidate.quality_sequence;
    filter->has_horizontal_position_aiding_timestamp = false;
    filter->has_horizontal_velocity_aiding_timestamp = false;
    filter->has_vertical_position_aiding_timestamp = false;
    filter->has_vertical_velocity_aiding_timestamp = false;
    filter->consecutive_navigation_rejections = 0U;
    filter->consecutive_position_rejections = 0U;
    filter->consecutive_velocity_rejections = 0U;
    clear_recovery_candidate(filter);
    return AERAKIA_STATUS_OK;
}

AerakiaStatus aerakia_eskf_update_position_observation(
    AerakiaEskf *filter,
    const AerakiaPositionObservation *observation
)
{
    AerakiaStatus status;
    if (filter == NULL || observation == NULL) return AERAKIA_STATUS_INVALID_ARGUMENT;
    if (!vector_is_finite(observation->position_ned_m)
        || !isfinite(observation->variance_m2) || observation->variance_m2 <= 0.0f) {
        return AERAKIA_STATUS_MISSING_MEASUREMENT;
    }
    status = validate_aiding_timestamp(
        filter, observation->timestamp_us, filter->last_position_timestamp_us,
        filter->has_position_timestamp
    );
    if (status != AERAKIA_STATUS_OK) return status;

    filter->navigation_recovered = false;
    aerakia_eskf_update_position(
        filter, observation->position_ned_m, observation->variance_m2
    );
    if (filter->position_accepted) {
        filter->consecutive_position_rejections = 0U;
    } else {
        filter->consecutive_position_rejections++;
    }
    filter->consecutive_navigation_rejections =
        filter->consecutive_position_rejections > filter->consecutive_velocity_rejections
            ? filter->consecutive_position_rejections
            : filter->consecutive_velocity_rejections;
    filter->last_position_timestamp_us = observation->timestamp_us;
    filter->has_position_timestamp = true;
    return AERAKIA_STATUS_OK;
}

AerakiaStatus aerakia_eskf_update_velocity_observation(
    AerakiaEskf *filter,
    const AerakiaVelocityObservation *observation
)
{
    AerakiaStatus status;
    if (filter == NULL || observation == NULL) return AERAKIA_STATUS_INVALID_ARGUMENT;
    if (!vector_is_finite(observation->velocity_ned_m_s)
        || !isfinite(observation->variance_m2_s2)
        || observation->variance_m2_s2 <= 0.0f) {
        return AERAKIA_STATUS_MISSING_MEASUREMENT;
    }
    status = validate_aiding_timestamp(
        filter, observation->timestamp_us, filter->last_velocity_timestamp_us,
        filter->has_velocity_timestamp
    );
    if (status != AERAKIA_STATUS_OK) return status;

    filter->navigation_recovered = false;
    aerakia_eskf_update_velocity(
        filter, observation->velocity_ned_m_s, observation->variance_m2_s2
    );
    if (filter->velocity_accepted) {
        filter->consecutive_velocity_rejections = 0U;
    } else {
        filter->consecutive_velocity_rejections++;
    }
    filter->consecutive_navigation_rejections =
        filter->consecutive_position_rejections > filter->consecutive_velocity_rejections
            ? filter->consecutive_position_rejections
            : filter->consecutive_velocity_rejections;
    filter->last_velocity_timestamp_us = observation->timestamp_us;
    filter->has_velocity_timestamp = true;
    return AERAKIA_STATUS_OK;
}

void aerakia_eskf_update_heading(
    AerakiaEskf *filter,
    float heading_ned_rad,
    float variance_rad2
)
{
    if (filter == NULL || !isfinite(heading_ned_rad) || variance_rad2 <= 0.0f) return;
    memset(&filter->last_heading_innovation, 0, sizeof(filter->last_heading_innovation));
    eskf_update_heading(
        &filter->core,
        heading_ned_rad,
        variance_rad2,
        &filter->last_heading_innovation
    );
    filter->heading_accepted = filter->last_heading_innovation.accepted;
    if (filter->heading_accepted && filter->has_timestamp) {
        mark_heading_aiding(filter, filter->last_timestamp_us);
    }
    if (filter->heading_accepted && filter->static_alignment_complete
        && filter->static_tilt_alignment_complete) {
        filter->static_heading_alignment_complete = true;
    }
}

AerakiaStatus aerakia_eskf_update_heading_observation(
    AerakiaEskf *filter,
    const AerakiaHeadingObservation *observation
)
{
    AerakiaStatus status;
    if (filter == NULL || observation == NULL) return AERAKIA_STATUS_INVALID_ARGUMENT;
    if (!isfinite(observation->heading_ned_rad) || !isfinite(observation->variance_rad2)
        || observation->variance_rad2 <= 0.0f) {
        return AERAKIA_STATUS_MISSING_MEASUREMENT;
    }
    status = validate_aiding_timestamp(
        filter, observation->timestamp_us, filter->last_heading_timestamp_us,
        filter->has_heading_timestamp
    );
    if (status != AERAKIA_STATUS_OK) return status;
    aerakia_eskf_update_heading(
        filter, observation->heading_ned_rad, observation->variance_rad2
    );
    filter->last_heading_timestamp_us = observation->timestamp_us;
    filter->has_heading_timestamp = true;
    if (filter->heading_accepted) mark_heading_aiding(filter, observation->timestamp_us);
    return AERAKIA_STATUS_OK;
}

void aerakia_eskf_update_barometer(
    AerakiaEskf *filter,
    float height_up_m,
    float variance_m2
)
{
    if (filter != NULL) filter->barometer_accepted = false;
    if (filter != NULL && isfinite(height_up_m) && variance_m2 > 0.0f) {
        memset(&filter->last_barometer_innovation, 0, sizeof(filter->last_barometer_innovation));
        eskf_update_baro(
            &filter->core, height_up_m, variance_m2, &filter->last_barometer_innovation
        );
        filter->barometer_accepted = filter->last_barometer_innovation.accepted;
        if (filter->barometer_accepted && filter->has_timestamp) {
            mark_vertical_position_aiding(filter, filter->last_timestamp_us);
        }
    }
}

AerakiaStatus aerakia_eskf_update_barometer_observation(
    AerakiaEskf *filter,
    const AerakiaBarometerObservation *observation
)
{
    AerakiaStatus status;
    if (filter == NULL || observation == NULL) return AERAKIA_STATUS_INVALID_ARGUMENT;
    filter->barometer_accepted = false;
    if (!isfinite(observation->height_up_m) || !isfinite(observation->variance_m2)
        || observation->variance_m2 <= 0.0f) {
        return AERAKIA_STATUS_MISSING_MEASUREMENT;
    }
    status = validate_aiding_timestamp(
        filter, observation->timestamp_us, filter->last_barometer_timestamp_us,
        filter->has_barometer_timestamp
    );
    if (status != AERAKIA_STATUS_OK) return status;
    aerakia_eskf_update_barometer(filter, observation->height_up_m, observation->variance_m2);
    filter->last_barometer_timestamp_us = observation->timestamp_us;
    filter->has_barometer_timestamp = true;
    if (filter->barometer_accepted) {
        mark_vertical_position_aiding(filter, observation->timestamp_us);
    }
    return AERAKIA_STATUS_OK;
}

static AerakiaStatus barometer_supervisor_status(
    uint32_t fault_flags
)
{
    if ((fault_flags & AERAKIA_BARO_FAULT_INVALID) != 0U) {
        return AERAKIA_STATUS_MISSING_MEASUREMENT;
    }
    if ((fault_flags & AERAKIA_BARO_FAULT_TIMESTAMP) != 0U) {
        return AERAKIA_STATUS_TIMESTAMP_ERROR;
    }
    if ((fault_flags & AERAKIA_BARO_FAULT_STALE) != 0U) {
        return AERAKIA_STATUS_STALE_MEASUREMENT;
    }
    return AERAKIA_STATUS_RECOVERY_REJECTED;
}

AerakiaStatus aerakia_eskf_update_supervised_barometer_observation(
    AerakiaEskf *filter,
    AerakiaBarometerSupervisor *supervisor,
    const AerakiaSupervisedBarometerObservation *observation,
    AerakiaBarometerSupervisorDecision *decision
)
{
    AerakiaBarometerSupervisorObservation supervised_observation;
    AerakiaBarometerSupervisorDecision local_decision;
    AerakiaStatus status;
    AerakiaNavigationEstimate estimate;

    if (filter == NULL || supervisor == NULL || observation == NULL) {
        return AERAKIA_STATUS_INVALID_ARGUMENT;
    }
    if (!filter->has_timestamp) {
        filter->barometer_accepted = false;
        if (decision != NULL) memset(decision, 0, sizeof(*decision));
        return AERAKIA_STATUS_NOT_READY;
    }

    /* Capture the prediction before the core can mutate p/v or its covariance. */
    aerakia_eskf_get_estimate(filter, &estimate);
    memset(&supervised_observation, 0, sizeof(supervised_observation));
    supervised_observation.sample_timestamp_us = observation->measurement.timestamp_us;
    supervised_observation.evaluation_timestamp_us = filter->last_timestamp_us;
    supervised_observation.height_up_m = observation->measurement.height_up_m;
    supervised_observation.variance_m2 = observation->measurement.variance_m2;
    supervised_observation.predicted_height_up_m = -estimate.position_ned_m.z;
    supervised_observation.predicted_vertical_velocity_up_m_s = -estimate.velocity_ned_m_s.z;
    supervised_observation.source_id = observation->source_id;
    supervised_observation.source_generation = observation->source_generation;
    supervised_observation.quality_sequence = observation->quality_sequence;

    local_decision = aerakia_barometer_supervisor_evaluate(
        supervisor, &supervised_observation
    );
    if (!local_decision.accepted) {
        aerakia_eskf_note_barometer_rejection(filter);
        if (decision != NULL) *decision = local_decision;
        return barometer_supervisor_status(local_decision.fault_flags);
    }

    status = aerakia_eskf_update_barometer_observation(
        filter, &observation->measurement
    );
    aerakia_barometer_supervisor_commit(
        supervisor,
        status == AERAKIA_STATUS_OK && filter->barometer_accepted,
        &local_decision
    );
    if (decision != NULL) *decision = local_decision;
    return status;
}

void aerakia_eskf_note_barometer_rejection(AerakiaEskf *filter)
{
    if (filter == NULL) return;
    filter->barometer_accepted = false;
    memset(&filter->last_barometer_innovation, 0, sizeof(filter->last_barometer_innovation));
}

void aerakia_eskf_apply_zero_velocity(AerakiaEskf *filter, float variance_m2_s2)
{
    if (filter != NULL && variance_m2_s2 > 0.0f) {
        eskf_update_static_constraint(&filter->core, variance_m2_s2);
        if (filter->has_timestamp) {
            mark_horizontal_velocity_aiding(filter, filter->last_timestamp_us);
            mark_vertical_velocity_aiding(filter, filter->last_timestamp_us);
        }
    }
}

AerakiaStatus aerakia_eskf_update_zero_angular_rate_observation(
    AerakiaEskf *filter,
    const AerakiaZeroAngularRateObservation *observation,
    ESKF_InnovResult *result
)
{
    ESKF_InnovResult local_result;
    eskf_float_t angular_rate_mean[3];
    eskf_float_t measurement_variance[3];
    bool applied;

    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
    if (filter == NULL || observation == NULL) {
        return AERAKIA_STATUS_INVALID_ARGUMENT;
    }
    if (!observation->known_stationary) {
        return AERAKIA_STATUS_NOT_READY;
    }
    if (!vector_is_finite(observation->angular_rate_mean_rad_s)
        || !vector_is_finite(observation->measurement_variance_rad2_s2)
        || observation->measurement_variance_rad2_s2.x <= 0.0f
        || observation->measurement_variance_rad2_s2.y <= 0.0f
        || observation->measurement_variance_rad2_s2.z <= 0.0f) {
        return AERAKIA_STATUS_MISSING_MEASUREMENT;
    }
    if (!filter->has_timestamp
        || observation->timestamp_us != filter->last_timestamp_us
        || (filter->has_zero_angular_rate_timestamp
            && observation->timestamp_us
                <= filter->last_zero_angular_rate_timestamp_us)) {
        return AERAKIA_STATUS_TIMESTAMP_ERROR;
    }

    angular_rate_mean[0] = observation->angular_rate_mean_rad_s.x;
    angular_rate_mean[1] = observation->angular_rate_mean_rad_s.y;
    angular_rate_mean[2] = observation->angular_rate_mean_rad_s.z;
    measurement_variance[0] = observation->measurement_variance_rad2_s2.x;
    measurement_variance[1] = observation->measurement_variance_rad2_s2.y;
    measurement_variance[2] = observation->measurement_variance_rad2_s2.z;
    memset(&local_result, 0, sizeof(local_result));
    applied = eskf_update_zero_angular_rate(
        &filter->core,
        angular_rate_mean,
        measurement_variance,
        &local_result
    );
    filter->last_zero_angular_rate_timestamp_us = observation->timestamp_us;
    filter->has_zero_angular_rate_timestamp = true;
    if (result != NULL) {
        *result = local_result;
    }
    if (applied || (!local_result.accepted && local_result.test_ratio > 1.0f)) {
        return AERAKIA_STATUS_OK;
    }
    return AERAKIA_STATUS_NUMERICAL_ERROR;
}

void aerakia_eskf_get_estimate(
    const AerakiaEskf *filter,
    AerakiaNavigationEstimate *estimate
)
{
    int index;
    bool healthy;
    if (filter == NULL || estimate == NULL) {
        return;
    }
    healthy = state_is_finite_and_normalized(&filter->core.state);
    memset(estimate, 0, sizeof(*estimate));
    for (index = 0; index < 4; ++index) {
        estimate->attitude.quaternion_wxyz[index] = (float)filter->core.state.q[index];
    }
    estimate->attitude.euler_rad = quaternion_to_euler(filter->core.state.q);
    estimate->attitude.gravity_body_unit = gravity_body_from_quaternion(filter->core.state.q);
    estimate->attitude.gyro_bias_rad_s.x = (float)filter->core.state.gb[0];
    estimate->attitude.gyro_bias_rad_s.y = (float)filter->core.state.gb[1];
    estimate->attitude.gyro_bias_rad_s.z = (float)filter->core.state.gb[2];
    estimate->attitude.magnetometer_weight = filter->magnetometer_accepted ? 1.0f : 0.0f;
    estimate->attitude.accelerometer_weight = 1.0f;

    estimate->position_ned_m.x = (float)filter->core.state.p[0];
    estimate->position_ned_m.y = (float)filter->core.state.p[1];
    estimate->position_ned_m.z = (float)filter->core.state.p[2];
    estimate->velocity_ned_m_s.x = (float)filter->core.state.v[0];
    estimate->velocity_ned_m_s.y = (float)filter->core.state.v[1];
    estimate->velocity_ned_m_s.z = (float)filter->core.state.v[2];
    estimate->accelerometer_bias_m_s2.x = (float)filter->core.state.ab[0];
    estimate->accelerometer_bias_m_s2.y = (float)filter->core.state.ab[1];
    estimate->accelerometer_bias_m_s2.z = (float)filter->core.state.ab[2];
    estimate->gyroscope_bias_rad_s.x = (float)filter->core.state.gb[0];
    estimate->gyroscope_bias_rad_s.y = (float)filter->core.state.gb[1];
    estimate->gyroscope_bias_rad_s.z = (float)filter->core.state.gb[2];
    for (index = 0; index < 15; ++index) {
        estimate->covariance_diagonal[index] = filter->core.P[index][index];
        healthy = healthy && isfinite(estimate->covariance_diagonal[index])
            && estimate->covariance_diagonal[index] >= 0.0;
    }
    estimate->last_magnetometer_innovation = filter->last_magnetometer_innovation;
    estimate->last_heading_innovation = filter->last_heading_innovation;
    estimate->last_position_innovation = filter->last_position_innovation;
    estimate->last_velocity_innovation = filter->last_velocity_innovation;
    estimate->last_barometer_innovation = filter->last_barometer_innovation;
    estimate->magnetometer_accepted = filter->magnetometer_accepted;
    estimate->heading_accepted = filter->heading_accepted;
    estimate->position_accepted = filter->position_accepted;
    estimate->velocity_accepted = filter->velocity_accepted;
    estimate->barometer_accepted = filter->barometer_accepted;
    estimate->navigation_recovered = filter->navigation_recovered;
    estimate->navigation_recovery_count = filter->navigation_recovery_count;
    estimate->consecutive_navigation_rejections = filter->consecutive_navigation_rejections;
    estimate->consecutive_position_rejections = filter->consecutive_position_rejections;
    estimate->consecutive_velocity_rejections = filter->consecutive_velocity_rejections;
    estimate->recovery_candidate_consistent_observations =
        filter->recovery_candidate_consistent_observations;
    estimate->recovery_candidate_duration_s = 0.0f;
    if (filter->has_recovery_candidate
        && filter->recovery_candidate.timestamp_us
            >= filter->recovery_candidate_start_timestamp_us) {
        estimate->recovery_candidate_duration_s = (float)(
            (double)(filter->recovery_candidate.timestamp_us
                - filter->recovery_candidate_start_timestamp_us) * 1.0e-6
        );
    }
    estimate->navigation_recovery_candidate_ready =
        filter->has_recovery_candidate
        && filter->has_timestamp
        && filter->last_timestamp_us >= filter->recovery_candidate.timestamp_us
        && (double)(filter->last_timestamp_us - filter->recovery_candidate.timestamp_us) * 1.0e-6
            <= filter->config.navigation_recovery_authorization_max_age_s
        && filter->config.navigation_recovery_rejection_limit > 0U
        && filter->consecutive_navigation_rejections
            >= filter->config.navigation_recovery_rejection_limit
        && filter->recovery_candidate_consistent_observations
            >= filter->config.navigation_recovery_min_consistent_observations
        && estimate->recovery_candidate_duration_s
            >= filter->config.navigation_recovery_min_candidate_duration_s;
    estimate->navigation_recovery_probationary = filter->navigation_recovery_probationary;
    estimate->navigation_recovery_probation_acceptances =
        filter->navigation_recovery_probation_acceptances;
    estimate->static_alignment_complete = filter->static_alignment_complete;
    estimate->static_tilt_alignment_complete = filter->static_tilt_alignment_complete;
    estimate->static_heading_alignment_complete = filter->static_heading_alignment_complete;
    estimate->multi_pose_static_calibration_applied =
        filter->multi_pose_static_calibration_applied;
    estimate->stationary_detected = filter->stationary_detected;
    estimate->zero_velocity_update_applied = filter->zero_velocity_update_applied;
    estimate->static_alignment_samples = filter->static_alignment_samples;
    estimate->zero_velocity_update_count = filter->zero_velocity_update_count;
    estimate->horizontal_aiding_age_s = INFINITY;
    estimate->horizontal_position_aiding_age_s = INFINITY;
    estimate->horizontal_velocity_aiding_age_s = INFINITY;
    estimate->heading_aiding_age_s = INFINITY;
    estimate->vertical_position_aiding_age_s = INFINITY;
    estimate->vertical_velocity_aiding_age_s = INFINITY;
    if (filter->has_timestamp && filter->has_horizontal_position_aiding_timestamp
        && filter->last_timestamp_us >= filter->last_horizontal_position_aiding_timestamp_us) {
        estimate->horizontal_position_aiding_age_s = (float)(
            (double)(filter->last_timestamp_us
                - filter->last_horizontal_position_aiding_timestamp_us) * 1.0e-6
        );
        estimate->horizontal_position_valid = !filter->navigation_recovery_probationary
            && filter->horizontal_position_initialized
            && (filter->config.maximum_horizontal_position_dead_reckoning_s < 0.0f
                || estimate->horizontal_position_aiding_age_s
                    <= filter->config.maximum_horizontal_position_dead_reckoning_s);
    }
    if (filter->has_timestamp && filter->has_horizontal_velocity_aiding_timestamp
        && filter->last_timestamp_us >= filter->last_horizontal_velocity_aiding_timestamp_us) {
        estimate->horizontal_velocity_aiding_age_s = (float)(
            (double)(filter->last_timestamp_us
                - filter->last_horizontal_velocity_aiding_timestamp_us) * 1.0e-6
        );
        estimate->horizontal_velocity_valid = !filter->navigation_recovery_probationary
            && (filter->config.maximum_horizontal_velocity_dead_reckoning_s < 0.0f
                || estimate->horizontal_velocity_aiding_age_s
                    <= filter->config.maximum_horizontal_velocity_dead_reckoning_s);
    }
    if (isfinite(estimate->horizontal_position_aiding_age_s)
        && isfinite(estimate->horizontal_velocity_aiding_age_s)) {
        estimate->horizontal_aiding_age_s = fmaxf(
            estimate->horizontal_position_aiding_age_s,
            estimate->horizontal_velocity_aiding_age_s
        );
    }
    estimate->horizontal_navigation_valid = estimate->horizontal_position_valid
        && estimate->horizontal_velocity_valid;
    if (filter->has_timestamp && filter->has_heading_aiding_timestamp
        && filter->last_timestamp_us >= filter->last_heading_aiding_timestamp_us) {
        estimate->heading_aiding_age_s = (float)(
            (double)(filter->last_timestamp_us - filter->last_heading_aiding_timestamp_us)
            * 1.0e-6
        );
        estimate->heading_valid = filter->config.maximum_heading_dead_reckoning_s < 0.0f
            || estimate->heading_aiding_age_s <= filter->config.maximum_heading_dead_reckoning_s;
    }
    if (filter->has_timestamp && filter->has_vertical_position_aiding_timestamp
        && filter->last_timestamp_us >= filter->last_vertical_position_aiding_timestamp_us) {
        estimate->vertical_position_aiding_age_s = (float)(
            (double)(
                filter->last_timestamp_us - filter->last_vertical_position_aiding_timestamp_us
            ) * 1.0e-6
        );
        estimate->vertical_position_valid =
            filter->config.maximum_vertical_position_dead_reckoning_s < 0.0f
            || estimate->vertical_position_aiding_age_s
                <= filter->config.maximum_vertical_position_dead_reckoning_s;
    }
    if (filter->has_timestamp && filter->has_vertical_velocity_aiding_timestamp
        && filter->last_timestamp_us >= filter->last_vertical_velocity_aiding_timestamp_us) {
        estimate->vertical_velocity_aiding_age_s = (float)(
            (double)(
                filter->last_timestamp_us - filter->last_vertical_velocity_aiding_timestamp_us
            ) * 1.0e-6
        );
        estimate->vertical_velocity_valid =
            filter->config.maximum_vertical_velocity_dead_reckoning_s < 0.0f
            || estimate->vertical_velocity_aiding_age_s
                <= filter->config.maximum_vertical_velocity_dead_reckoning_s;
    }
    estimate->vertical_navigation_valid = estimate->vertical_position_valid
        && estimate->vertical_velocity_valid;
    estimate->healthy = healthy;
    estimate->attitude.healthy = healthy;
}
