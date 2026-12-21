/**
 * @file eskf_models.h
 * @brief Internal ESKF models shared by the implementation and numerical tests.
 */

#ifndef AERAKIA_ESKF_MODELS_H
#define AERAKIA_ESKF_MODELS_H

#include <stdbool.h>

#include <aerakia/eskf_types.h>

/** Non-zero 3x3 blocks of the 15x15 discrete right-error transition matrix F. */
typedef struct {
    eskf_float_t f00[3][3]; /* dtheta <- dtheta: R_delta^T */
    eskf_float_t f04[3][3]; /* dtheta <- dgb:    -J_r * dt */
    eskf_float_t f10[3][3]; /* dv     <- dtheta: -R_nb * [a]_x * dt */
    eskf_float_t f13[3][3]; /* dv     <- dab:    -R_nb * dt */
    eskf_float_t f20[3][3]; /* dp     <- dtheta: -0.5 * R_nb * [a]_x * dt^2 */
    eskf_float_t f23[3][3]; /* dp     <- dab:    -0.5 * R_nb * dt^2 */
    eskf_float_t dt;        /* dp     <- dv:     dt * I_3 */
} ESKF_TransitionBlocks;

/** Distinct non-zero scalar entries of the discrete process-noise matrix Q. */
typedef struct {
    eskf_float_t q_theta;
    eskf_float_t q_v;
    eskf_float_t q_vp;
    eskf_float_t q_p;
    eskf_float_t q_ab;
    eskf_float_t q_gb;
} ESKF_ProcessNoiseScalars;

/** Compute the sparse non-zero blocks of the discrete transition matrix F. */
void eskf_model_transition_blocks(const eskf_float_t q[4],
                                  const eskf_float_t acceleration_body[3],
                                  const eskf_float_t angular_rate_body[3],
                                  eskf_float_t dt,
                                  ESKF_TransitionBlocks *blocks);

/** Compute the sparse scalar entries of the discrete process-noise matrix Q. */
void eskf_model_process_noise_scalars(const ESKF_Config *config,
                                      eskf_float_t dt,
                                      ESKF_ProcessNoiseScalars *scalars);

/** Discrete right-error transition with exact SO(3) attitude and position dt-squared coupling. */
void eskf_model_transition(const eskf_float_t q[4],
                           const eskf_float_t acceleration_body[3],
                           const eskf_float_t angular_rate_body[3],
                           eskf_float_t dt,
                           eskf_float_t F[15][15]);

/**
 * High-rate reduced-model process-noise mapping for continuous densities.
 * Includes direct IMU/bias noise and acceleration velocity-position
 * integration; higher-order within-step F/bias couplings are omitted.
 */
void eskf_model_process_noise(const ESKF_Config *config,
                              eskf_float_t dt,
                              eskf_float_t Q[15][15]);

/** Body-X NED heading and its complete right-error atan2 Jacobian. */
bool eskf_model_heading(const eskf_float_t q[4],
                        eskf_float_t *heading_rad,
                        eskf_float_t H_theta[3]);

/**
 * Robust magnetic yaw-only correction in the local NED-yaw error coordinate.
 *
 * This deliberately conditions on an already converged tilt estimate. It is a
 * local error-space pseudo observation, not the complete derivative of raw
 * magnetic heading with respect to arbitrary attitude errors. The variance is
 * therefore a reviewed yaw-correction tuning variance, and the resulting NIS
 * must not be interpreted as a general physical-heading consistency statistic.
 */
bool eskf_model_magnetic_yaw_correction(const eskf_float_t q[4],
                                        const eskf_float_t mag_body[3],
                                        const eskf_float_t mag_reference_ned[3],
                                        eskf_float_t *residual_rad,
                                        eskf_float_t H_theta[3]);

#endif
