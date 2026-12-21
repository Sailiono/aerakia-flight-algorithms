/**
 * @file eskf.c
 * @brief Error-State Kalman Filter - Core Implementation
 *
 * Based on Joan Solà "Quaternion kinematics for the error-state Kalman filter"
 *
 * This file implements the ESKF algorithm with strict adherence to:
 *   - C99 standard
 *   - No dynamic memory allocation
 *   - Reviewed double default with a separately evaluated float candidate
 *   - Explicit mathematical documentation
 *
 * Maintained by Aerakia contributors.
 */

#include <aerakia/eskf.h>
#include "eskf_internal.h"
#include "eskf_math.h"
#include "eskf_models.h"
#include <string.h>

/* ============================================================================
 * Innovation Gating Thresholds (Integrity Monitoring)
 * ============================================================================ */

/** 99.7300204% chi-square limit for a scalar observation (equivalent to 3 sigma). */
#define ESKF_NIS_LIMIT_1D_3SIGMA ESKF_SCALAR(9.0)

/** 99.7300204% chi-square limit for a three-dimensional observation. */
#define ESKF_NIS_LIMIT_3D_3SIGMA ESKF_SCALAR(14.1564136091267)

/** Active Jacobian column cap handled by the exact block-sparse Joseph path. */
#define ESKF_SPARSE_MAX_ACTIVE_COLS 3

/* ============================================================================
 * Private Helper Functions
 * ============================================================================ */

/** Inject error state dx into nominal state (p, v, ab, gb, q = q * dq). */
static void _inject_error(ESKF_Handle *h, const eskf_float_t dx[15]) {
    eskf_float_t dtheta[3], dq[4], q_new[4];
    int i;
    if (!h) return;
    for (i = 0; i < 3; ++i) {
        h->state.p[i] += dx[ESKF_IDX_DP + i];
        h->state.v[i] += dx[ESKF_IDX_DV + i];
        h->state.ab[i] += dx[ESKF_IDX_DAB + i];
        h->state.gb[i] += dx[ESKF_IDX_DGB + i];
        dtheta[i] = dx[ESKF_IDX_DTHETA + i];
    }
    eskf_quat_from_rotation_vector(dtheta, dq);
    eskf_quat_mult(h->state.q, dq, q_new);
    eskf_quat_normalize(q_new);
    eskf_quat_copy(q_new, h->state.q);
}

/**
 * Apply covariance reset Jacobian G = diag(I_3 - 0.5*[dtheta]_x, I_12):
 * P[3..14][3..14] invariant, P[0..2][3..14] = G0*P[0..2][3..14], P_00 = G0*P_00*G0^T.
 */
static void _reset_error_covariance(ESKF_Handle *h, const eskf_float_t dx[15]) {
    eskf_float_t G0[3][3], T[3][3], h0, h1, h2;
    int i, j;
    if (!h || !dx) return;

    h0 = ESKF_SCALAR(0.5) * dx[ESKF_IDX_DTHETA + 0];
    h1 = ESKF_SCALAR(0.5) * dx[ESKF_IDX_DTHETA + 1];
    h2 = ESKF_SCALAR(0.5) * dx[ESKF_IDX_DTHETA + 2];
    G0[0][0] = ESKF_SCALAR(1.0);  G0[0][1] =  h2;                 G0[0][2] = -h1;
    G0[1][0] = -h2;               G0[1][1] = ESKF_SCALAR(1.0);    G0[1][2] =  h0;
    G0[2][0] =  h1;               G0[2][1] = -h0;                 G0[2][2] = ESKF_SCALAR(1.0);

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            T[i][j] = G0[i][0] * h->P[0][j] + G0[i][1] * h->P[1][j] + G0[i][2] * h->P[2][j];
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = i; j < 3; ++j) {
            const eskf_float_t v = T[i][0] * G0[j][0] + T[i][1] * G0[j][1] + T[i][2] * G0[j][2];
            h->P[i][j] = v; h->P[j][i] = v;
        }
    }
    for (j = 3; j < ESKF_ERROR_STATE_DIM; ++j) {
        const eskf_float_t p0 = h->P[0][j], p1 = h->P[1][j], p2 = h->P[2][j];
        for (i = 0; i < 3; ++i) {
            const eskf_float_t v = G0[i][0] * p0 + G0[i][1] * p1 + G0[i][2] * p2;
            h->P[i][j] = v; h->P[j][i] = v;
        }
    }
}

void eskf_internal_apply_error_state(
    ESKF_Handle *h,
    const eskf_float_t dx[ESKF_ERROR_STATE_DIM]
) {
    if (h == NULL || dx == NULL) return;
    _inject_error(h, dx);
    _reset_error_covariance(h, dx);
}

static eskf_float_t _wrap_pi(eskf_float_t angle) {
    return ESKF_ATAN2(ESKF_SIN(angle), ESKF_COS(angle));
}

static void _quaternion_from_euler(eskf_float_t roll,
                                   eskf_float_t pitch,
                                   eskf_float_t yaw,
                                   eskf_float_t q[4]) {
    const eskf_float_t cr = ESKF_COS(ESKF_SCALAR(0.5) * roll);
    const eskf_float_t sr = ESKF_SIN(ESKF_SCALAR(0.5) * roll);
    const eskf_float_t cp = ESKF_COS(ESKF_SCALAR(0.5) * pitch);
    const eskf_float_t sp = ESKF_SIN(ESKF_SCALAR(0.5) * pitch);
    const eskf_float_t cy = ESKF_COS(ESKF_SCALAR(0.5) * yaw);
    const eskf_float_t sy = ESKF_SIN(ESKF_SCALAR(0.5) * yaw);
    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
    eskf_quat_normalize(q);
}

/** Step 1 of block-sparse P = F*P*F^T + Q: compute rows 0..8 of M = F*P. */
static void _propagate_fp_rows(
    eskf_float_t P[ESKF_ERROR_STATE_DIM][ESKF_ERROR_STATE_DIM],
    const ESKF_TransitionBlocks *b,
    eskf_float_t M[9][ESKF_ERROR_STATE_DIM]
) {
    int row, col;
    for (col = 0; col < ESKF_ERROR_STATE_DIM; ++col) {
        const eskf_float_t p0 = P[0][col], p1 = P[1][col], p2 = P[2][col];
        const eskf_float_t p9 = P[9][col], p10 = P[10][col], p11 = P[11][col];
        const eskf_float_t p12 = P[12][col], p13 = P[13][col], p14 = P[14][col];
        for (row = 0; row < 3; ++row) {
            const eskf_float_t pv = P[3 + row][col];
            M[row][col] = b->f00[row][0] * p0 + b->f00[row][1] * p1 + b->f00[row][2] * p2
                + b->f04[row][0] * p12 + b->f04[row][1] * p13 + b->f04[row][2] * p14;
            M[3 + row][col] = pv
                + b->f10[row][0] * p0 + b->f10[row][1] * p1 + b->f10[row][2] * p2
                + b->f13[row][0] * p9 + b->f13[row][1] * p10 + b->f13[row][2] * p11;
            M[6 + row][col] = P[6 + row][col] + b->dt * pv
                + b->f20[row][0] * p0 + b->f20[row][1] * p1 + b->f20[row][2] * p2
                + b->f23[row][0] * p9 + b->f23[row][1] * p10 + b->f23[row][2] * p11;
        }
    }
}

/** Step 2 of block-sparse P = F*P*F^T + Q: upper triangle of M*F^T + Q, mirrored. */
static void _propagate_mft_and_q(
    eskf_float_t P[ESKF_ERROR_STATE_DIM][ESKF_ERROR_STATE_DIM],
    eskf_float_t M[9][ESKF_ERROR_STATE_DIM],
    const ESKF_TransitionBlocks *b,
    const ESKF_ProcessNoiseScalars *q
) {
    int i, j, col, axis;
    for (i = 0; i < 9; ++i) {
        const eskf_float_t m0 = M[i][0], m1 = M[i][1], m2 = M[i][2];
        const eskf_float_t m9 = M[i][9], m10 = M[i][10], m11 = M[i][11];
        const eskf_float_t m12 = M[i][12], m13 = M[i][13], m14 = M[i][14];
        if (i < 3) {
            for (col = i; col < 3; ++col) {
                const eskf_float_t v =
                    m0 * b->f00[col][0] + m1 * b->f00[col][1] + m2 * b->f00[col][2]
                    + m12 * b->f04[col][0] + m13 * b->f04[col][1] + m14 * b->f04[col][2];
                P[i][col] = v; P[col][i] = v;
            }
        }
        if (i < 6) {
            for (col = (i > 3) ? (i - 3) : 0; col < 3; ++col) {
                const int jx = 3 + col;
                const eskf_float_t v = M[i][jx]
                    + m0 * b->f10[col][0] + m1 * b->f10[col][1] + m2 * b->f10[col][2]
                    + m9 * b->f13[col][0] + m10 * b->f13[col][1] + m11 * b->f13[col][2];
                P[i][jx] = v; P[jx][i] = v;
            }
        }
        for (col = (i > 6) ? (i - 6) : 0; col < 3; ++col) {
            const int jx = 6 + col;
            const eskf_float_t v = M[i][jx] + b->dt * M[i][3 + col]
                + m0 * b->f20[col][0] + m1 * b->f20[col][1] + m2 * b->f20[col][2]
                + m9 * b->f23[col][0] + m10 * b->f23[col][1] + m11 * b->f23[col][2];
            P[i][jx] = v; P[jx][i] = v;
        }
        for (j = 9; j < ESKF_ERROR_STATE_DIM; ++j) {
            P[i][j] = M[i][j]; P[j][i] = M[i][j];
        }
    }
    for (axis = 0; axis < 3; ++axis) {
        const eskf_float_t vp = P[ESKF_IDX_DV + axis][ESKF_IDX_DP + axis] + q->q_vp;
        P[ESKF_IDX_DTHETA + axis][ESKF_IDX_DTHETA + axis] += q->q_theta;
        P[ESKF_IDX_DV + axis][ESKF_IDX_DV + axis] += q->q_v;
        P[ESKF_IDX_DP + axis][ESKF_IDX_DP + axis] += q->q_p;
        P[ESKF_IDX_DV + axis][ESKF_IDX_DP + axis] = vp;
        P[ESKF_IDX_DP + axis][ESKF_IDX_DV + axis] = vp;
        P[ESKF_IDX_DAB + axis][ESKF_IDX_DAB + axis] += q->q_ab;
        P[ESKF_IDX_DGB + axis][ESKF_IDX_DGB + axis] += q->q_gb;
    }
}

/** Detect up to ESKF_SPARSE_MAX_ACTIVE_COLS non-zero columns of H (dim x 15). */
static bool _find_active_cols(const eskf_float_t *H, int dim,
                              int act[ESKF_SPARSE_MAX_ACTIVE_COLS], int *n_act) {
    int col, r, count = 0;
    for (col = 0; col < ESKF_ERROR_STATE_DIM; ++col) {
        bool nz = false;
        for (r = 0; r < dim; ++r) {
            if (H[r * ESKF_ERROR_STATE_DIM + col] != ESKF_SCALAR(0.0)) { nz = true; break; }
        }
        if (nz) {
            if (count >= ESKF_SPARSE_MAX_ACTIVE_COLS) return true;
            act[count++] = col;
        }
    }
    *n_act = count;
    return false;
}

/** Compute PHt = P*H^T and S = H*PHt + R using only the active columns of H. */
static void _compute_pht_s_sparse(
    eskf_float_t P[ESKF_ERROR_STATE_DIM][ESKF_ERROR_STATE_DIM],
    const eskf_float_t *H, const eskf_float_t *R, int dim,
    const int act[ESKF_SPARSE_MAX_ACTIVE_COLS], int n_act,
    eskf_float_t *H_act,
    eskf_float_t P_act[ESKF_SPARSE_MAX_ACTIVE_COLS][ESKF_ERROR_STATE_DIM],
    eskf_float_t *PHt, eskf_float_t *S
) {
    int a, i, r, c;
    for (a = 0; a < n_act; ++a) {
        const int col = act[a];
        for (r = 0; r < dim; ++r) H_act[r * ESKF_SPARSE_MAX_ACTIVE_COLS + a] = H[r * 15 + col];
        memcpy(P_act[a], P[col], sizeof(P_act[a]));
    }
    for (i = 0; i < ESKF_ERROR_STATE_DIM; ++i) {
        for (r = 0; r < dim; ++r) {
            eskf_float_t sum = ESKF_SCALAR(0.0);
            for (a = 0; a < n_act; ++a) {
                sum += P_act[a][i] * H_act[r * ESKF_SPARSE_MAX_ACTIVE_COLS + a];
            }
            PHt[i * dim + r] = sum;
        }
    }
    for (r = 0; r < dim; ++r) {
        for (c = 0; c < dim; ++c) {
            eskf_float_t sum = R[r * dim + c];
            for (a = 0; a < n_act; ++a) {
                sum += H_act[r * ESKF_SPARSE_MAX_ACTIVE_COLS + a] * PHt[act[a] * dim + c];
            }
            S[r * dim + c] = sum;
        }
    }
}

/** Dense fallback for PHt = P*H^T and S = H*PHt + R when H has > 3 active cols. */
static void _compute_pht_s_dense(
    eskf_float_t P[ESKF_ERROR_STATE_DIM][ESKF_ERROR_STATE_DIM],
    const eskf_float_t *H, const eskf_float_t *R, int dim,
    eskf_float_t *PHt, eskf_float_t *S
) {
    int i, r, c, k;
    for (i = 0; i < ESKF_ERROR_STATE_DIM; ++i) {
        for (r = 0; r < dim; ++r) {
            eskf_float_t sum = ESKF_SCALAR(0.0);
            for (k = 0; k < ESKF_ERROR_STATE_DIM; ++k) sum += P[i][k] * H[r * 15 + k];
            PHt[i * dim + r] = sum;
        }
    }
    for (r = 0; r < dim; ++r) {
        for (c = 0; c < dim; ++c) {
            eskf_float_t sum = R[r * dim + c];
            for (k = 0; k < ESKF_ERROR_STATE_DIM; ++k) sum += H[r * 15 + k] * PHt[k * dim + c];
            S[r * dim + c] = sum;
        }
    }
}

/** Build active-subspace Joseph factors M_act and U = ((I - K*H)*P)[:, act]. */
static void _joseph_build_u(
    eskf_float_t A_strip[ESKF_ERROR_STATE_DIM][ESKF_SPARSE_MAX_ACTIVE_COLS],
    eskf_float_t P_act[ESKF_SPARSE_MAX_ACTIVE_COLS][ESKF_ERROR_STATE_DIM],
    const int act[ESKF_SPARSE_MAX_ACTIVE_COLS], int n_act,
    int8_t act_slot[ESKF_ERROR_STATE_DIM],
    eskf_float_t M_act[ESKF_SPARSE_MAX_ACTIVE_COLS][ESKF_SPARSE_MAX_ACTIVE_COLS],
    eskf_float_t U[ESKF_ERROR_STATE_DIM][ESKF_SPARSE_MAX_ACTIVE_COLS]
) {
    int i, a, b, c;
    for (i = 0; i < ESKF_ERROR_STATE_DIM; ++i) act_slot[i] = -1;
    for (a = 0; a < n_act; ++a) act_slot[act[a]] = (int8_t)a;
    for (b = 0; b < n_act; ++b) {
        for (a = 0; a < n_act; ++a) {
            M_act[b][a] = ((b == a) ? ESKF_SCALAR(1.0) : ESKF_SCALAR(0.0)) - A_strip[act[b]][a];
        }
    }
    for (i = 0; i < ESKF_ERROR_STATE_DIM; ++i) {
        const int si = act_slot[i];
        for (c = 0; c < n_act; ++c) {
            eskf_float_t sum = (si >= 0) ? ESKF_SCALAR(0.0) : P_act[c][i];
            for (a = 0; a < n_act; ++a) {
                sum += (si >= 0 ? M_act[si][a] : -A_strip[i][a]) * P_act[a][act[c]];
            }
            U[i][c] = sum;
        }
    }
}

/** Evaluate ((I - K*H) * P * (I - K*H)^T)[i][j] using prebuilt sparse factors. */
static eskf_float_t _joseph_eval_entry(
    eskf_float_t P[ESKF_ERROR_STATE_DIM][ESKF_ERROR_STATE_DIM],
    eskf_float_t A_strip[ESKF_ERROR_STATE_DIM][ESKF_SPARSE_MAX_ACTIVE_COLS],
    eskf_float_t P_act[ESKF_SPARSE_MAX_ACTIVE_COLS][ESKF_ERROR_STATE_DIM],
    eskf_float_t M_act[ESKF_SPARSE_MAX_ACTIVE_COLS][ESKF_SPARSE_MAX_ACTIVE_COLS],
    eskf_float_t U[ESKF_ERROR_STATE_DIM][ESKF_SPARSE_MAX_ACTIVE_COLS],
    const int8_t act_slot[ESKF_ERROR_STATE_DIM], int n_act, int i, int j
) {
    const int si = act_slot[i], sj = act_slot[j];
    int a;
    if (sj >= 0) {
        eskf_float_t val = ESKF_SCALAR(0.0);
        for (a = 0; a < n_act; ++a) val += U[i][a] * M_act[sj][a];
        return val;
    }
    {
        eskf_float_t val = (si >= 0) ? ESKF_SCALAR(0.0) : P[i][j];
        for (a = 0; a < n_act; ++a) {
            val += (si >= 0 ? M_act[si][a] : -A_strip[i][a]) * P_act[a][j];
        }
        for (a = 0; a < n_act; ++a) val -= U[i][a] * A_strip[j][a];
        return val;
    }
}

/** Exact in-place sparse Joseph update for dim in {1, 3} with <= 3 active H cols. */
static void _joseph_apply_sparse(
    eskf_float_t P[ESKF_ERROR_STATE_DIM][ESKF_ERROR_STATE_DIM],
    const eskf_float_t *K, const eskf_float_t *R, const eskf_float_t *H_act,
    eskf_float_t P_act[ESKF_SPARSE_MAX_ACTIVE_COLS][ESKF_ERROR_STATE_DIM],
    const int act[ESKF_SPARSE_MAX_ACTIVE_COLS], int n_act, int dim
) {
    eskf_float_t A_strip[ESKF_ERROR_STATE_DIM][ESKF_SPARSE_MAX_ACTIVE_COLS];
    eskf_float_t U[ESKF_ERROR_STATE_DIM][ESKF_SPARSE_MAX_ACTIVE_COLS];
    eskf_float_t M_act[ESKF_SPARSE_MAX_ACTIVE_COLS][ESKF_SPARSE_MAX_ACTIVE_COLS];
    int8_t act_slot[ESKF_ERROR_STATE_DIM];
    int i, j, a, b, r;

    for (i = 0; i < ESKF_ERROR_STATE_DIM; ++i) {
        for (a = 0; a < n_act; ++a) {
            eskf_float_t s = ESKF_SCALAR(0.0);
            for (r = 0; r < dim; ++r) {
                s += K[i * dim + r] * H_act[r * ESKF_SPARSE_MAX_ACTIVE_COLS + a];
            }
            A_strip[i][a] = s;
        }
    }
    _joseph_build_u(A_strip, P_act, act, n_act, act_slot, M_act, U);

    for (i = 0; i < ESKF_ERROR_STATE_DIM; ++i) {
        eskf_float_t kr[3];
        for (b = 0; b < dim; ++b) {
            eskf_float_t s = ESKF_SCALAR(0.0);
            for (a = 0; a < dim; ++a) s += K[i * dim + a] * R[a * dim + b];
            kr[b] = s;
        }
        for (j = i; j < ESKF_ERROR_STATE_DIM; ++j) {
            eskf_float_t val = _joseph_eval_entry(P, A_strip, P_act, M_act, U,
                                                  act_slot, n_act, i, j);
            for (b = 0; b < dim; ++b) val += kr[b] * K[j * dim + b];
            P[i][j] = val; P[j][i] = val;
        }
    }
}

/** Compact in-place Joseph fallback for > 3 active H cols: P - K*HP - PHt*K^T + K*S*K^T. */
static void _joseph_apply_fallback(
    eskf_float_t P[ESKF_ERROR_STATE_DIM][ESKF_ERROR_STATE_DIM],
    const eskf_float_t *K, const eskf_float_t *PHt, const eskf_float_t *S, int dim
) {
    int i, j, a, b;
    for (i = 0; i < ESKF_ERROR_STATE_DIM; ++i) {
        eskf_float_t ks[3];
        for (b = 0; b < dim; ++b) {
            eskf_float_t s = ESKF_SCALAR(0.0);
            for (a = 0; a < dim; ++a) s += K[i * dim + a] * S[a * dim + b];
            ks[b] = s;
        }
        for (j = i; j < ESKF_ERROR_STATE_DIM; ++j) {
            eskf_float_t val = P[i][j];
            for (b = 0; b < dim; ++b) {
                val += ks[b] * K[j * dim + b]
                    - K[i * dim + b] * PHt[j * dim + b]
                    - PHt[i * dim + b] * K[j * dim + b];
            }
            P[i][j] = val; P[j][i] = val;
        }
    }
}

/** Populate innovation diagnostics for 1D or 3D measurement updates. */
static void _fill_innov_result(ESKF_InnovResult *result, const eskf_float_t *z,
                               const eskf_float_t *S, int dim,
                               eskf_float_t nis, eskf_float_t nis_limit) {
    int i;
    if (result == NULL) return;
    for (i = 0; i < 3; ++i) {
        result->innovation[i] = (i < dim) ? (float)z[i] : 0.0f;
        result->innov_var[i] = (i < dim) ? (float)S[i * dim + i] : 0.0f;
    }
    result->nis = (float)nis;
    result->test_ratio = (nis_limit > ESKF_SCALAR(0.0)) ? (float)(nis / nis_limit) : 0.0f;
    result->accepted = (nis_limit <= ESKF_SCALAR(0.0)) || (nis <= nis_limit);
}

/** Generic Kalman measurement update for 3D observations with NIS gating. */
static bool _measurement_update_3d(ESKF_Handle *h, const eskf_float_t z[3],
                                   eskf_float_t H[3][15], eskf_float_t R[3][3],
                                   eskf_float_t nis_limit, ESKF_InnovResult *result) {
    int act[ESKF_SPARSE_MAX_ACTIVE_COLS], n_act = 0;
    eskf_float_t H_act[3][ESKF_SPARSE_MAX_ACTIVE_COLS];
    eskf_float_t P_act[ESKF_SPARSE_MAX_ACTIVE_COLS][ESKF_ERROR_STATE_DIM];
    eskf_float_t PHt[ESKF_ERROR_STATE_DIM][3], S[3][3], S_inv[3][3];
    eskf_float_t K[ESKF_ERROR_STATE_DIM][3], dx[ESKF_ERROR_STATE_DIM];
    bool dense_h;
    int i, j;

    if (!h) return false;
    dense_h = _find_active_cols(&H[0][0], 3, act, &n_act);
    if (!dense_h) {
        _compute_pht_s_sparse(h->P, &H[0][0], &R[0][0], 3, act, n_act,
                              &H_act[0][0], P_act, &PHt[0][0], &S[0][0]);
    } else {
        _compute_pht_s_dense(h->P, &H[0][0], &R[0][0], 3, &PHt[0][0], &S[0][0]);
    }
    if (!eskf_mat3_inv(S, S_inv)) return false;

    if (nis_limit > ESKF_SCALAR(0.0) || result != NULL) {
        eskf_float_t nis = ESKF_SCALAR(0.0);
        for (i = 0; i < 3; ++i) {
            nis += z[i] * (S_inv[i][0] * z[0] + S_inv[i][1] * z[1] + S_inv[i][2] * z[2]);
        }
        _fill_innov_result(result, z, &S[0][0], 3, nis, nis_limit);
        if (nis_limit > ESKF_SCALAR(0.0) && nis > nis_limit) return false;
    }

    for (i = 0; i < ESKF_ERROR_STATE_DIM; ++i) {
        for (j = 0; j < 3; ++j) {
            K[i][j] = PHt[i][0] * S_inv[0][j] + PHt[i][1] * S_inv[1][j] + PHt[i][2] * S_inv[2][j];
        }
        dx[i] = K[i][0] * z[0] + K[i][1] * z[1] + K[i][2] * z[2];
    }
    if (!dense_h) {
        _joseph_apply_sparse(h->P, &K[0][0], &R[0][0], &H_act[0][0], P_act, act, n_act, 3);
    } else {
        _joseph_apply_fallback(h->P, &K[0][0], &PHt[0][0], &S[0][0], 3);
    }
    eskf_internal_apply_error_state(h, dx);
    return true;
}

/** Efficient Kalman measurement update for 1D (scalar) observations with NIS gating. */
static bool _measurement_update_1d(ESKF_Handle *h, eskf_float_t z,
                                   const eskf_float_t H[15], eskf_float_t R,
                                   eskf_float_t nis_limit, ESKF_InnovResult *result) {
    int act[ESKF_SPARSE_MAX_ACTIVE_COLS], n_act = 0;
    eskf_float_t H_act[ESKF_SPARSE_MAX_ACTIVE_COLS];
    eskf_float_t P_act[ESKF_SPARSE_MAX_ACTIVE_COLS][ESKF_ERROR_STATE_DIM];
    eskf_float_t PHt[ESKF_ERROR_STATE_DIM], S, S_inv;
    eskf_float_t K[ESKF_ERROR_STATE_DIM], dx[ESKF_ERROR_STATE_DIM];
    bool dense_h;
    int i;

    if (!h) return false;
    dense_h = _find_active_cols(H, 1, act, &n_act);
    if (!dense_h) {
        _compute_pht_s_sparse(h->P, H, &R, 1, act, n_act, H_act, P_act, PHt, &S);
    } else {
        _compute_pht_s_dense(h->P, H, &R, 1, PHt, &S);
    }
    if (ESKF_ABS(S) < ESKF_SCALAR(ESKF_EPSILON)) return false;

    if (nis_limit > ESKF_SCALAR(0.0) || result != NULL) {
        const eskf_float_t nis = (z * z) / S;
        _fill_innov_result(result, &z, &S, 1, nis, nis_limit);
        if (nis_limit > ESKF_SCALAR(0.0) && nis > nis_limit) return false;
    }

    S_inv = ESKF_SCALAR(1.0) / S;
    for (i = 0; i < ESKF_ERROR_STATE_DIM; ++i) {
        K[i] = PHt[i] * S_inv;
        dx[i] = K[i] * z;
    }
    if (!dense_h) {
        _joseph_apply_sparse(h->P, K, &R, H_act, P_act, act, n_act, 1);
    } else {
        _joseph_apply_fallback(h->P, K, PHt, &S, 1);
    }
    eskf_internal_apply_error_state(h, dx);
    return true;
}

/* ============================================================================
 * Initialization
 * ============================================================================ */

void eskf_init(ESKF_Handle *h,
               const eskf_float_t init_pos[3],
               const eskf_float_t init_q[4]) {
    int i;
    if (!h) return;

    memset(h, 0, sizeof(ESKF_Handle));
    if (init_pos) eskf_vec3_copy(init_pos, h->state.p);
    if (init_q) {
        eskf_quat_copy(init_q, h->state.q);
        eskf_quat_normalize(h->state.q);
    } else {
        eskf_quat_identity(h->state.q);
    }
    for (i = 0; i < 3; ++i) {
        h->P[ESKF_IDX_DTHETA + i][ESKF_IDX_DTHETA + i] = ESKF_SCALAR(0.03);
        h->P[ESKF_IDX_DV + i][ESKF_IDX_DV + i] = ESKF_SCALAR(1.0);
        h->P[ESKF_IDX_DP + i][ESKF_IDX_DP + i] = ESKF_SCALAR(100.0);
        h->P[ESKF_IDX_DAB + i][ESKF_IDX_DAB + i] = ESKF_SCALAR(0.01);
        h->P[ESKF_IDX_DGB + i][ESKF_IDX_DGB + i] = ESKF_SCALAR(0.0001);
    }
    h->cfg.sigma_acc = ESKF_SCALAR(0.1);
    h->cfg.sigma_gyr = ESKF_SCALAR(0.01);
    h->cfg.sigma_acc_bias = ESKF_SCALAR(0.001);
    h->cfg.sigma_gyr_bias = ESKF_SCALAR(0.0001);
    h->gravity[2] = ESKF_SCALAR(ESKF_GRAVITY);
    h->mag_ref[0] = ESKF_SCALAR(1.0);
    h->initialized = true;
}

void eskf_set_config(ESKF_Handle *h, const ESKF_Config *cfg) {
    if (!h || !cfg) return;
    h->cfg = *cfg;
}

bool eskf_set_mag_reference(ESKF_Handle *h, const eskf_float_t mag_ref[3]) {
    const eskf_float_t horizontal_norm_squared = mag_ref != NULL
        ? mag_ref[0] * mag_ref[0] + mag_ref[1] * mag_ref[1]
        : ESKF_SCALAR(0.0);
    const eskf_float_t norm_squared = mag_ref != NULL
        ? horizontal_norm_squared + mag_ref[2] * mag_ref[2]
        : ESKF_SCALAR(0.0);

    /* A yaw observation has no defined datum for a vertical or malformed field. */
    if (h == NULL || mag_ref == NULL
        || !isfinite(mag_ref[0]) || !isfinite(mag_ref[1]) || !isfinite(mag_ref[2])
        || !isfinite(horizontal_norm_squared) || !isfinite(norm_squared)
        || horizontal_norm_squared <= ESKF_SCALAR(ESKF_EPSILON) * ESKF_SCALAR(ESKF_EPSILON)
        || norm_squared <= ESKF_SCALAR(ESKF_EPSILON) * ESKF_SCALAR(ESKF_EPSILON)) {
        return false;
    }
    eskf_vec3_copy(mag_ref, h->mag_ref);
    eskf_vec3_normalize(h->mag_ref);
    return true;
}

/* ============================================================================
 * Prediction Step
 * ============================================================================ */

void eskf_predict(ESKF_Handle *h,
                  const eskf_float_t acc_m[3],
                  const eskf_float_t gyr_m[3],
                  eskf_float_t dt) {
    eskf_float_t acc_correct[3], gyr_correct[3], R[3][3], acc_earth[3], acc_total[3];
    eskf_float_t d_theta[3], dq[4], q_new[4], dt2_half;
    ESKF_TransitionBlocks blocks;
    ESKF_ProcessNoiseScalars q_scalars;
    eskf_float_t M[9][ESKF_ERROR_STATE_DIM];

    if (!h || !h->initialized || !acc_m || !gyr_m || dt <= ESKF_SCALAR(0.0)) return;

    eskf_vec3_sub(acc_m, h->state.ab, acc_correct);
    eskf_vec3_sub(gyr_m, h->state.gb, gyr_correct);
    eskf_quat_to_rot_mat3(h->state.q, R);
    eskf_mat3_mul_vec3(R, acc_correct, acc_earth);
    eskf_vec3_add(acc_earth, h->gravity, acc_total);

    /* Linearize at pre-integration state, then integrate nominal kinematics. */
    eskf_model_transition_blocks(h->state.q, acc_correct, gyr_correct, dt, &blocks);
    dt2_half = ESKF_SCALAR(0.5) * dt * dt;
    h->state.p[0] += h->state.v[0] * dt + acc_total[0] * dt2_half;
    h->state.p[1] += h->state.v[1] * dt + acc_total[1] * dt2_half;
    h->state.p[2] += h->state.v[2] * dt + acc_total[2] * dt2_half;
    h->state.v[0] += acc_total[0] * dt;
    h->state.v[1] += acc_total[1] * dt;
    h->state.v[2] += acc_total[2] * dt;

    eskf_vec3_scale(gyr_correct, dt, d_theta);
    eskf_quat_from_rotation_vector(d_theta, dq);
    eskf_quat_mult(h->state.q, dq, q_new);
    eskf_quat_normalize(q_new);
    eskf_quat_copy(q_new, h->state.q);

    /* Propagate covariance P = F * P * F^T + Q using exact block sparsity. */
    eskf_model_process_noise_scalars(&h->cfg, dt, &q_scalars);
    _propagate_fp_rows(h->P, &blocks, M);
    _propagate_mft_and_q(h->P, M, &blocks, &q_scalars);
}

/* ============================================================================
 * Measurement Updates
 * ============================================================================ */

void eskf_update_position(ESKF_Handle *h, const eskf_float_t pos_m[3],
                          eskf_float_t R_pos, ESKF_InnovResult *result) {
    eskf_float_t z[3], H[3][15], R[3][3];
    if (!h || !h->initialized || !pos_m || R_pos <= ESKF_SCALAR(0.0)) return;
    eskf_vec3_sub(pos_m, h->state.p, z);
    memset(H, 0, sizeof(H));
    H[0][6] = H[1][7] = H[2][8] = ESKF_SCALAR(1.0);
    eskf_mat3_zero(R);
    R[0][0] = R[1][1] = R[2][2] = R_pos;
    _measurement_update_3d(h, z, H, R, ESKF_NIS_LIMIT_3D_3SIGMA, result);
}

void eskf_update_velocity(ESKF_Handle *h, const eskf_float_t velocity_m_s[3],
                          eskf_float_t R_velocity, ESKF_InnovResult *result) {
    eskf_float_t z[3], H[3][15], R[3][3];
    if (!h || !h->initialized || !velocity_m_s || R_velocity <= ESKF_SCALAR(0.0)) return;
    eskf_vec3_sub(velocity_m_s, h->state.v, z);
    memset(H, 0, sizeof(H));
    H[0][ESKF_IDX_DV + 0] = H[1][ESKF_IDX_DV + 1] = H[2][ESKF_IDX_DV + 2] = ESKF_SCALAR(1.0);
    eskf_mat3_zero(R);
    R[0][0] = R[1][1] = R[2][2] = R_velocity;
    _measurement_update_3d(h, z, H, R, ESKF_NIS_LIMIT_3D_3SIGMA, result);
}

void eskf_update_mag(ESKF_Handle *h,
                     const eskf_float_t mag_m[3],
                     eskf_float_t R_mag,
                     ESKF_InnovResult *result) {
    if (!h || !h->initialized || !mag_m || R_mag <= ESKF_SCALAR(0.0)) return;

    /* Normalize measured magnetic field */
    eskf_float_t mag_norm[3];
    eskf_vec3_copy(mag_m, mag_norm);
    if (eskf_vec3_normalize(mag_norm) < ESKF_SCALAR(ESKF_EPSILON)) return;

    {
        eskf_float_t residual;
        eskf_float_t H[15];
        memset(H, 0, sizeof(H));
        if (!eskf_model_magnetic_yaw_correction(
                h->state.q, mag_norm, h->mag_ref,
                &residual, &H[ESKF_IDX_DTHETA])) return;
        _measurement_update_1d(
            h, residual, H, R_mag, ESKF_NIS_LIMIT_1D_3SIGMA, result
        );
    }
}

void eskf_update_heading(ESKF_Handle *h,
                         eskf_float_t heading_ned_rad,
                         eskf_float_t R_heading,
                         ESKF_InnovResult *result) {
    eskf_float_t current_heading;
    eskf_float_t H[15];
    if (result != NULL) memset(result, 0, sizeof(*result));
    if (!h || !h->initialized || !isfinite(heading_ned_rad)
        || R_heading <= ESKF_SCALAR(0.0)) return;

    memset(H, 0, sizeof(H));
    if (!eskf_model_heading(
            h->state.q, &current_heading, &H[ESKF_IDX_DTHETA])) return;
    _measurement_update_1d(
        h,
        _wrap_pi(heading_ned_rad - current_heading),
        H,
        R_heading,
        ESKF_NIS_LIMIT_1D_3SIGMA,
        result
    );
}

void eskf_update_baro(ESKF_Handle *h,
                      eskf_float_t baro_height_m,
                      eskf_float_t R_baro,
                      ESKF_InnovResult *result) {
    if (!h || !h->initialized || R_baro <= ESKF_SCALAR(0.0)) return;

    /* Convert baro (up-positive) to NED (down-positive) */
    eskf_float_t meas_down = -baro_height_m;

    /* Residual: z = measurement - prediction */
    eskf_float_t z = meas_down - h->state.p[2];

    /* Jacobian H (1x15): H[8] = 1.0 for p_D */
    eskf_float_t H[15];
    memset(H, 0, sizeof(H));
    H[ESKF_IDX_DP + 2] = ESKF_SCALAR(1.0);  /* Index 8 */

    _measurement_update_1d(h, z, H, R_baro, ESKF_NIS_LIMIT_1D_3SIGMA, result);
}

void eskf_update_static_constraint(ESKF_Handle *h, eskf_float_t R_zupt) {
    if (!h || !h->initialized || R_zupt <= ESKF_SCALAR(0.0)) return;

    /* ZUPT: velocity = [0, 0, 0] */
    eskf_float_t z[3];
    z[0] = ESKF_SCALAR(0.0) - h->state.v[0];
    z[1] = ESKF_SCALAR(0.0) - h->state.v[1];
    z[2] = ESKF_SCALAR(0.0) - h->state.v[2];

    /* Jacobian H (3x15): H selects velocity error at indices 3-5 */
    eskf_float_t H[3][15];
    memset(H, 0, sizeof(H));
    H[0][3] = ESKF_SCALAR(1.0);
    H[1][4] = ESKF_SCALAR(1.0);
    H[2][5] = ESKF_SCALAR(1.0);

    /* Measurement noise R (3x3 diagonal) */
    eskf_float_t R[3][3];
    eskf_mat3_zero(R);
    R[0][0] = R_zupt;
    R[1][1] = R_zupt;
    R[2][2] = R_zupt;

    /* No gating for ZUPT (gate=0, result=NULL) */
    _measurement_update_3d(h, z, H, R, ESKF_SCALAR(0.0), NULL);
}

bool eskf_update_zero_angular_rate(
    ESKF_Handle *h,
    const eskf_float_t angular_rate_mean_rad_s[3],
    const eskf_float_t measurement_variance_rad2_s2[3],
    ESKF_InnovResult *result
) {
    eskf_float_t residual[3];
    eskf_float_t H[3][15] = {{ESKF_SCALAR(0.0)}};
    eskf_float_t R[3][3] = {{ESKF_SCALAR(0.0)}};
    int axis;

    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
    if (h == NULL || !h->initialized || angular_rate_mean_rad_s == NULL
        || measurement_variance_rad2_s2 == NULL) {
        return false;
    }
    for (axis = 0; axis < 3; ++axis) {
        if (!isfinite(angular_rate_mean_rad_s[axis])
            || !isfinite(measurement_variance_rad2_s2[axis])
            || measurement_variance_rad2_s2[axis] <= ESKF_SCALAR(0.0)
            || !isfinite(h->state.gb[axis])) {
            return false;
        }
        residual[axis] = angular_rate_mean_rad_s[axis] - h->state.gb[axis];
        H[axis][ESKF_IDX_DGB + axis] = ESKF_SCALAR(1.0);
        R[axis][axis] = measurement_variance_rad2_s2[axis];
    }
    return _measurement_update_3d(
        h, residual, H, R, ESKF_NIS_LIMIT_3D_3SIGMA, result);
}

void eskf_reset_navigation(ESKF_Handle *h,
                           const eskf_float_t position_ned_m[3],
                           const eskf_float_t velocity_ned_m_s[3],
                           eskf_float_t position_variance_m2,
                           eskf_float_t velocity_variance_m2_s2) {
    int i;
    int j;
    if (!h || !h->initialized || !position_ned_m || !velocity_ned_m_s
        || position_variance_m2 <= ESKF_SCALAR(0.0)
        || velocity_variance_m2_s2 <= ESKF_SCALAR(0.0)) return;

    eskf_vec3_copy(position_ned_m, h->state.p);
    eskf_vec3_copy(velocity_ned_m_s, h->state.v);
    for (i = ESKF_IDX_DV; i < ESKF_IDX_DP + 3; ++i) {
        for (j = 0; j < ESKF_ERROR_STATE_DIM; ++j) {
            h->P[i][j] = ESKF_SCALAR(0.0);
            h->P[j][i] = ESKF_SCALAR(0.0);
        }
    }
    for (i = 0; i < 3; ++i) {
        h->P[ESKF_IDX_DV + i][ESKF_IDX_DV + i] = velocity_variance_m2_s2;
        h->P[ESKF_IDX_DP + i][ESKF_IDX_DP + i] = position_variance_m2;
    }
}

void eskf_reset_position(ESKF_Handle *h,
                         const eskf_float_t position_ned_m[3],
                         eskf_float_t position_variance_m2) {
    int i;
    int j;
    if (!h || !h->initialized || !position_ned_m
        || position_variance_m2 <= ESKF_SCALAR(0.0)) return;

    eskf_vec3_copy(position_ned_m, h->state.p);
    for (i = ESKF_IDX_DP; i < ESKF_IDX_DP + 3; ++i) {
        for (j = 0; j < ESKF_ERROR_STATE_DIM; ++j) {
            h->P[i][j] = ESKF_SCALAR(0.0);
            h->P[j][i] = ESKF_SCALAR(0.0);
        }
    }
    for (i = 0; i < 3; ++i) {
        h->P[ESKF_IDX_DP + i][ESKF_IDX_DP + i] = position_variance_m2;
    }
}

void eskf_reset_velocity(ESKF_Handle *h,
                         const eskf_float_t velocity_ned_m_s[3],
                         eskf_float_t velocity_variance_m2_s2) {
    int i;
    int j;
    if (!h || !h->initialized || !velocity_ned_m_s
        || velocity_variance_m2_s2 <= ESKF_SCALAR(0.0)) return;

    eskf_vec3_copy(velocity_ned_m_s, h->state.v);
    for (i = ESKF_IDX_DV; i < ESKF_IDX_DV + 3; ++i) {
        for (j = 0; j < ESKF_ERROR_STATE_DIM; ++j) {
            h->P[i][j] = ESKF_SCALAR(0.0);
            h->P[j][i] = ESKF_SCALAR(0.0);
        }
    }
    for (i = 0; i < 3; ++i) {
        h->P[ESKF_IDX_DV + i][ESKF_IDX_DV + i] = velocity_variance_m2_s2;
    }
}

/* ============================================================================
 * Calibration / Alignment
 * ============================================================================ */

bool eskf_align_static_tilt(ESKF_Handle *h,
                            const eskf_float_t acceleration_mean_m_s2[3]) {
    eskf_float_t R_nb[3][3];
    eskf_float_t q[4];
    eskf_float_t horizontal;
    eskf_float_t roll;
    eskf_float_t pitch;
    eskf_float_t yaw;
    if (!h || !h->initialized || !acceleration_mean_m_s2) return false;
    if (!isfinite(acceleration_mean_m_s2[0])
        || !isfinite(acceleration_mean_m_s2[1])
        || !isfinite(acceleration_mean_m_s2[2])) return false;

    horizontal = ESKF_HYPOT(acceleration_mean_m_s2[1], acceleration_mean_m_s2[2]);
    if (ESKF_HYPOT(acceleration_mean_m_s2[0], horizontal)
        < ESKF_SCALAR(ESKF_EPSILON)) return false;
    roll = ESKF_ATAN2(-acceleration_mean_m_s2[1], -acceleration_mean_m_s2[2]);
    pitch = ESKF_ATAN2(acceleration_mean_m_s2[0], horizontal);
    eskf_quat_to_rot_mat3(h->state.q, R_nb);
    yaw = ESKF_ATAN2(R_nb[1][0], R_nb[0][0]);
    _quaternion_from_euler(roll, pitch, yaw, q);
    eskf_quat_copy(q, h->state.q);
    return true;
}

bool eskf_align_static_heading(ESKF_Handle *h,
                               const eskf_float_t magnetic_mean[3]) {
    eskf_float_t magnetic_body[3];
    eskf_float_t magnetic_ned[3];
    eskf_float_t R_nb[3][3];
    eskf_float_t q[4];
    eskf_float_t roll;
    eskf_float_t pitch;
    eskf_float_t yaw;
    eskf_float_t residual;
    if (!h || !h->initialized || !magnetic_mean) return false;
    if (!isfinite(magnetic_mean[0]) || !isfinite(magnetic_mean[1])
        || !isfinite(magnetic_mean[2])) return false;
    eskf_vec3_copy(magnetic_mean, magnetic_body);
    if (eskf_vec3_normalize(magnetic_body) < ESKF_SCALAR(ESKF_EPSILON)) return false;
    eskf_quat_to_rot_mat3(h->state.q, R_nb);
    eskf_mat3_mul_vec3(R_nb, magnetic_body, magnetic_ned);
    if (ESKF_HYPOT(magnetic_ned[0], magnetic_ned[1]) < ESKF_SCALAR(ESKF_EPSILON)
        || ESKF_HYPOT(h->mag_ref[0], h->mag_ref[1]) < ESKF_SCALAR(ESKF_EPSILON)) return false;

    roll = ESKF_ATAN2(R_nb[2][1], R_nb[2][2]);
    pitch = ESKF_ASIN(ESKF_MAX(
        ESKF_SCALAR(-1.0), ESKF_MIN(ESKF_SCALAR(1.0), -R_nb[2][0])
    ));
    yaw = ESKF_ATAN2(R_nb[1][0], R_nb[0][0]);
    residual = _wrap_pi(
        ESKF_ATAN2(h->mag_ref[1], h->mag_ref[0])
        - ESKF_ATAN2(magnetic_ned[1], magnetic_ned[0])
    );
    _quaternion_from_euler(roll, pitch, _wrap_pi(yaw + residual), q);
    eskf_quat_copy(q, h->state.q);
    return true;
}

bool eskf_reset_attitude_covariance(
    ESKF_Handle *h,
    const eskf_float_t attitude_variance_rad2[3]
) {
    int axis;
    int index;
    if (!h || !h->initialized || !attitude_variance_rad2) return false;
    for (axis = 0; axis < 3; ++axis) {
        if (!isfinite(attitude_variance_rad2[axis])
            || attitude_variance_rad2[axis] <= ESKF_SCALAR(0.0)) return false;
    }
    for (axis = 0; axis < 3; ++axis) {
        for (index = 0; index < ESKF_ERROR_STATE_DIM; ++index) {
            h->P[axis][index] = ESKF_SCALAR(0.0);
            h->P[index][axis] = ESKF_SCALAR(0.0);
        }
        h->P[axis][axis] = attitude_variance_rad2[axis];
    }
    return true;
}

void eskf_align_static_biases(ESKF_Handle *h,
                               const eskf_float_t (*acc_buf)[3],
                               const eskf_float_t (*gyr_buf)[3],
                               int n_samples) {
    if (!h || !acc_buf || !gyr_buf || n_samples <= 0) return;

    /* Compute mean of IMU readings */
    eskf_float_t acc_mean[3] = {0.0, 0.0, 0.0};
    eskf_float_t gyr_mean[3] = {0.0, 0.0, 0.0};

    for (int i = 0; i < n_samples; i++) {
        acc_mean[0] += acc_buf[i][0];
        acc_mean[1] += acc_buf[i][1];
        acc_mean[2] += acc_buf[i][2];
        gyr_mean[0] += gyr_buf[i][0];
        gyr_mean[1] += gyr_buf[i][1];
        gyr_mean[2] += gyr_buf[i][2];
    }

    eskf_float_t inv_n = ESKF_SCALAR(1.0) / (eskf_float_t)n_samples;
    eskf_vec3_scale(acc_mean, inv_n, acc_mean);
    eskf_vec3_scale(gyr_mean, inv_n, gyr_mean);

    eskf_align_static_bias_means(h, acc_mean, gyr_mean);
}

void eskf_align_static_bias_means(ESKF_Handle *h,
                                  const eskf_float_t acceleration_mean_m_s2[3],
                                  const eskf_float_t angular_rate_mean_rad_s[3]) {
    eskf_float_t R_nb[3][3];
    eskf_float_t expected_specific_force_body[3];
    int i;
    int j;
    if (!h || !h->initialized || !acceleration_mean_m_s2 || !angular_rate_mean_rad_s) return;

    eskf_vec3_copy(angular_rate_mean_rad_s, h->state.gb);
    eskf_quat_to_rot_mat3(h->state.q, R_nb);
    for (i = 0; i < 3; ++i) {
        expected_specific_force_body[i] = -R_nb[2][i] * ESKF_SCALAR(ESKF_GRAVITY);
        h->state.ab[i] = acceleration_mean_m_s2[i] - expected_specific_force_body[i];
    }

    /*
     * A stationary mean directly observes gyro bias, but a single gravity
     * direction cannot separate horizontal accelerometer bias from a small
     * tilt error.  Keep the accelerometer-bias covariance broad enough for
     * later GNSS-aided motion to correct it; marking all six biases equally
     * certain makes the filter inconsistent after a one-pose alignment.
     */
    const eskf_float_t P_accel_bias = ESKF_SCALAR(4e-2); /* conservative 0.2 m/s^2 startup prior */
    const eskf_float_t P_gyro_bias = ESKF_SCALAR(1e-4);  /* (0.01 rad/s)^2 */
    h->P[9][9]   = P_accel_bias;
    h->P[10][10] = P_accel_bias;
    h->P[11][11] = P_accel_bias;
    h->P[12][12] = P_gyro_bias;
    h->P[13][13] = P_gyro_bias;
    h->P[14][14] = P_gyro_bias;

    /* Zero cross-correlations with biases */
    for (i = 0; i < 9; i++) {
        for (j = 9; j < 15; j++) {
            h->P[i][j] = ESKF_SCALAR(0.0);
            h->P[j][i] = ESKF_SCALAR(0.0);
        }
    }
}

bool eskf_seed_imu_biases(
    ESKF_Handle *h,
    const eskf_float_t accelerometer_bias_m_s2[3],
    const eskf_float_t gyroscope_bias_rad_s[3],
    eskf_float_t accelerometer_bias_variance_m2_s4,
    eskf_float_t gyroscope_bias_variance_rad2_s2
) {
    int state_axis;
    int covariance_axis;
    if (h == NULL || !h->initialized || accelerometer_bias_m_s2 == NULL
        || gyroscope_bias_rad_s == NULL
        || !isfinite(accelerometer_bias_variance_m2_s4)
        || !isfinite(gyroscope_bias_variance_rad2_s2)
        || accelerometer_bias_variance_m2_s4 <= ESKF_SCALAR(0.0)
        || gyroscope_bias_variance_rad2_s2 <= ESKF_SCALAR(0.0)) {
        return false;
    }
    for (state_axis = 0; state_axis < 3; ++state_axis) {
        if (!isfinite(accelerometer_bias_m_s2[state_axis])
            || !isfinite(gyroscope_bias_rad_s[state_axis])) {
            return false;
        }
    }
    for (state_axis = 0; state_axis < 3; ++state_axis) {
        const int accel_index = ESKF_IDX_DAB + state_axis;
        const int gyro_index = ESKF_IDX_DGB + state_axis;
        h->state.ab[state_axis] = accelerometer_bias_m_s2[state_axis];
        h->state.gb[state_axis] = gyroscope_bias_rad_s[state_axis];
        for (covariance_axis = 0; covariance_axis < ESKF_ERROR_STATE_DIM;
             ++covariance_axis) {
            h->P[accel_index][covariance_axis] = ESKF_SCALAR(0.0);
            h->P[covariance_axis][accel_index] = ESKF_SCALAR(0.0);
            h->P[gyro_index][covariance_axis] = ESKF_SCALAR(0.0);
            h->P[covariance_axis][gyro_index] = ESKF_SCALAR(0.0);
        }
        h->P[accel_index][accel_index] = accelerometer_bias_variance_m2_s4;
        h->P[gyro_index][gyro_index] = gyroscope_bias_variance_rad2_s2;
    }
    return true;
}

/* ============================================================================
 * State Access
 * ============================================================================ */

void eskf_get_state(const ESKF_Handle *h,
                    eskf_float_t *p,
                    eskf_float_t *v,
                    eskf_float_t *q,
                    eskf_float_t *ab,
                    eskf_float_t *gb) {
    if (!h) return;

    if (p)  { p[0] = h->state.p[0]; p[1] = h->state.p[1]; p[2] = h->state.p[2]; }
    if (v)  { v[0] = h->state.v[0]; v[1] = h->state.v[1]; v[2] = h->state.v[2]; }
    if (q)  { q[0] = h->state.q[0]; q[1] = h->state.q[1]; q[2] = h->state.q[2]; q[3] = h->state.q[3]; }
    if (ab) { ab[0] = h->state.ab[0]; ab[1] = h->state.ab[1]; ab[2] = h->state.ab[2]; }
    if (gb) { gb[0] = h->state.gb[0]; gb[1] = h->state.gb[1]; gb[2] = h->state.gb[2]; }
}

void eskf_get_covariance_diag(const ESKF_Handle *h, eskf_float_t P_diag[15]) {
    if (!h || !P_diag) return;

    for (int i = 0; i < 15; i++) {
        P_diag[i] = h->P[i][i];
    }
}
