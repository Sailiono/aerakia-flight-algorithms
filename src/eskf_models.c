/**
 * @file eskf_models.c
 * @brief Internal transition, noise, and heading models for the right-error ESKF.
 */

#include "eskf_models.h"

#include "eskf_math.h"

#include <stddef.h>

static eskf_float_t wrap_pi(eskf_float_t angle)
{
    return ESKF_ATAN2(ESKF_SIN(angle), ESKF_COS(angle));
}

/* Keep nominal threshold-boundary cases fail-closed despite round-off in q -> R. */
static bool exceeds_observability_threshold(eskf_float_t value, eskf_float_t threshold)
{
    return isfinite(value)
        && value > threshold * (ESKF_SCALAR(1.0) + ESKF_SCALAR(1.0e-12));
}

void eskf_model_transition_blocks(const eskf_float_t q[4],
                                  const eskf_float_t acceleration_body[3],
                                  const eskf_float_t angular_rate_body[3],
                                  eskf_float_t dt,
                                  ESKF_TransitionBlocks *blocks)
{
    eskf_float_t R_nb[3][3], a_skew[3][3], Ra[3][3], dq[4], R_d[3][3];
    eskf_float_t phi[3], p_skew[3][3], p_sq[3][3], Jr[3][3];
    const eskf_float_t half_dt2 = ESKF_SCALAR(0.5) * dt * dt;
    eskf_float_t theta, ca, cb;
    int r, c;

    if (blocks == NULL) return;
    eskf_quat_to_rot_mat3(q, R_nb);
    eskf_mat3_skew(acceleration_body, a_skew);
    eskf_mat3_mul_mat3(R_nb, a_skew, Ra);

    for (r = 0; r < 3; ++r) phi[r] = angular_rate_body[r] * dt;
    eskf_quat_from_rotation_vector(phi, dq);
    eskf_quat_to_rot_mat3(dq, R_d);
    eskf_mat3_skew(phi, p_skew);
    eskf_mat3_mul_mat3(p_skew, p_skew, p_sq);
    theta = eskf_vec3_norm(phi);
    if (theta < ESKF_SCALAR(1.0e-6)) {
        ca = ESKF_SCALAR(0.5) - theta * theta / ESKF_SCALAR(24.0);
        cb = ESKF_SCALAR(1.0) / ESKF_SCALAR(6.0) - theta * theta / ESKF_SCALAR(120.0);
    } else {
        ca = (ESKF_SCALAR(1.0) - ESKF_COS(theta)) / (theta * theta);
        cb = (theta - ESKF_SIN(theta)) / (theta * theta * theta);
    }
    eskf_mat3_identity(Jr);
    for (r = 0; r < 3; ++r) {
        for (c = 0; c < 3; ++c) {
            Jr[r][c] += cb * p_sq[r][c] - ca * p_skew[r][c];
            blocks->f00[r][c] = R_d[c][r];
            blocks->f04[r][c] = -Jr[r][c] * dt;
            blocks->f10[r][c] = -Ra[r][c] * dt;
            blocks->f13[r][c] = -R_nb[r][c] * dt;
            blocks->f20[r][c] = -Ra[r][c] * half_dt2;
            blocks->f23[r][c] = -R_nb[r][c] * half_dt2;
        }
    }
    blocks->dt = dt;
}

void eskf_model_transition(const eskf_float_t q[4],
                           const eskf_float_t acceleration_body[3],
                           const eskf_float_t angular_rate_body[3],
                           eskf_float_t dt,
                           eskf_float_t F[15][15])
{
    ESKF_TransitionBlocks b;
    int r, c;

    eskf_model_transition_blocks(q, acceleration_body, angular_rate_body, dt, &b);
    eskf_mat15_identity(F);
    for (r = 0; r < 3; ++r) {
        for (c = 0; c < 3; ++c) {
            F[ESKF_IDX_DTHETA + r][ESKF_IDX_DTHETA + c] = b.f00[r][c];
            F[ESKF_IDX_DTHETA + r][ESKF_IDX_DGB + c] = b.f04[r][c];
            F[ESKF_IDX_DV + r][ESKF_IDX_DTHETA + c] = b.f10[r][c];
            F[ESKF_IDX_DV + r][ESKF_IDX_DAB + c] = b.f13[r][c];
            F[ESKF_IDX_DP + r][ESKF_IDX_DTHETA + c] = b.f20[r][c];
            F[ESKF_IDX_DP + r][ESKF_IDX_DAB + c] = b.f23[r][c];
        }
        F[ESKF_IDX_DP + r][ESKF_IDX_DV + r] = b.dt;
    }
}

void eskf_model_process_noise_scalars(const ESKF_Config *config,
                                      eskf_float_t dt,
                                      ESKF_ProcessNoiseScalars *s)
{
    const eskf_float_t sa2 = config->sigma_acc * config->sigma_acc;

    if (s == NULL) return;
    s->q_theta = config->sigma_gyr * config->sigma_gyr * dt;
    s->q_v = sa2 * dt;
    s->q_vp = sa2 * dt * dt * ESKF_SCALAR(0.5);
    s->q_p = sa2 * dt * dt * dt / ESKF_SCALAR(3.0);
    s->q_ab = config->sigma_acc_bias * config->sigma_acc_bias * dt;
    s->q_gb = config->sigma_gyr_bias * config->sigma_gyr_bias * dt;
}

void eskf_model_process_noise(const ESKF_Config *config,
                              eskf_float_t dt,
                              eskf_float_t Q[15][15])
{
    ESKF_ProcessNoiseScalars s;
    int a;

    eskf_model_process_noise_scalars(config, dt, &s);
    eskf_mat15_zero(Q);
    for (a = 0; a < 3; ++a) {
        Q[ESKF_IDX_DTHETA + a][ESKF_IDX_DTHETA + a] = s.q_theta;
        Q[ESKF_IDX_DV + a][ESKF_IDX_DV + a] = s.q_v;
        Q[ESKF_IDX_DP + a][ESKF_IDX_DP + a] = s.q_p;
        Q[ESKF_IDX_DV + a][ESKF_IDX_DP + a] = s.q_vp;
        Q[ESKF_IDX_DP + a][ESKF_IDX_DV + a] = s.q_vp;
        Q[ESKF_IDX_DAB + a][ESKF_IDX_DAB + a] = s.q_ab;
        Q[ESKF_IDX_DGB + a][ESKF_IDX_DGB + a] = s.q_gb;
    }
}

static void body_x_heading_jacobian(eskf_float_t R_nb[3][3],
                                    eskf_float_t horizontal_squared,
                                    eskf_float_t H_theta[3])
{
    H_theta[0] = ESKF_SCALAR(0.0);
    H_theta[1] = (-R_nb[0][0] * R_nb[1][2] + R_nb[1][0] * R_nb[0][2]) / horizontal_squared;
    H_theta[2] = (R_nb[0][0] * R_nb[1][1] - R_nb[1][0] * R_nb[0][1]) / horizontal_squared;
}

static void ned_yaw_error_axis(eskf_float_t R_nb[3][3], eskf_float_t H_theta[3])
{
    int axis;
    for (axis = 0; axis < 3; ++axis) H_theta[axis] = R_nb[2][axis];
}

bool eskf_model_heading(const eskf_float_t q[4],
                        eskf_float_t *heading_rad,
                        eskf_float_t H_theta[3])
{
    eskf_float_t R_nb[3][3], horizontal_squared;
    if (q == NULL || heading_rad == NULL || H_theta == NULL) return false;
    eskf_quat_to_rot_mat3(q, R_nb);
    horizontal_squared = R_nb[0][0] * R_nb[0][0] + R_nb[1][0] * R_nb[1][0];
    if (!exceeds_observability_threshold(horizontal_squared, ESKF_SCALAR(1.0e-4))) return false;
    *heading_rad = ESKF_ATAN2(R_nb[1][0], R_nb[0][0]);
    body_x_heading_jacobian(R_nb, horizontal_squared, H_theta);
    return true;
}

bool eskf_model_magnetic_yaw_correction(const eskf_float_t q[4],
                                        const eskf_float_t mag_body[3],
                                        const eskf_float_t mag_reference_ned[3],
                                        eskf_float_t *residual_rad,
                                        eskf_float_t H_theta[3])
{
    eskf_float_t R_nb[3][3], measured_ned[3];
    eskf_float_t measured_horizontal_squared, reference_horizontal_squared;

    if (q == NULL || mag_body == NULL || mag_reference_ned == NULL
        || residual_rad == NULL || H_theta == NULL) return false;
    reference_horizontal_squared = mag_reference_ned[0] * mag_reference_ned[0]
        + mag_reference_ned[1] * mag_reference_ned[1];
    if (!exceeds_observability_threshold(reference_horizontal_squared,
                                         ESKF_SCALAR(ESKF_EPSILON))) return false;
    eskf_quat_to_rot_mat3(q, R_nb);
    eskf_mat3_mul_vec3(R_nb, mag_body, measured_ned);
    measured_horizontal_squared = measured_ned[0] * measured_ned[0]
        + measured_ned[1] * measured_ned[1];
    if (!exceeds_observability_threshold(measured_horizontal_squared,
                                         ESKF_SCALAR(ESKF_EPSILON))) return false;

    *residual_rad = wrap_pi(ESKF_ATAN2(mag_reference_ned[1], mag_reference_ned[0])
                            - ESKF_ATAN2(measured_ned[1], measured_ned[0]));
    ned_yaw_error_axis(R_nb, H_theta);
    return true;
}
