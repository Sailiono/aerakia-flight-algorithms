#include <aerakia/eskf.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;

static void check_true(int condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        failures++;
    }
}

static int near(double actual, double expected, double tolerance)
{
#if defined(AERAKIA_ESKF_CORE_USE_FLOAT)
    /* The float evaluation target exercises the same behavioral assertions,
     * while double remains the numerical-oracle build. */
    if (tolerance < 2.0e-5) tolerance = 2.0e-5;
#endif
    return fabs(actual - expected) <= tolerance;
}

static double yaw_from_quaternion(const eskf_float_t q[4])
{
    return atan2(
        2.0 * (q[0] * q[3] + q[1] * q[2]),
        1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3])
    );
}

static void yaw_quaternion(double yaw, eskf_float_t q[4])
{
    q[0] = cos(0.5 * yaw);
    q[1] = 0.0;
    q[2] = 0.0;
    q[3] = sin(0.5 * yaw);
}

static void euler_quaternion(double roll, double pitch, double yaw, eskf_float_t q[4])
{
    const double cr = cos(roll * 0.5), sr = sin(roll * 0.5);
    const double cp = cos(pitch * 0.5), sp = sin(pitch * 0.5);
    const double cy = cos(yaw * 0.5), sy = sin(yaw * 0.5);
    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
}

static double roll_from_quaternion(const eskf_float_t q[4])
{
    return atan2(
        2.0 * (q[0] * q[1] + q[2] * q[3]),
        1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2])
    );
}

static double pitch_from_quaternion(const eskf_float_t q[4])
{
    double value = 2.0 * (q[0] * q[2] - q[3] * q[1]);
    if (value > 1.0) value = 1.0;
    if (value < -1.0) value = -1.0;
    return asin(value);
}

static void ned_to_body(const eskf_float_t q[4], const eskf_float_t ned[3],
                        eskf_float_t body[3])
{
    const eskf_float_t w = q[0], x = q[1], y = q[2], z = q[3];
    body[0] = (1.0 - 2.0 * (y * y + z * z)) * ned[0]
        + 2.0 * (x * y + w * z) * ned[1]
        + 2.0 * (x * z - w * y) * ned[2];
    body[1] = 2.0 * (x * y - w * z) * ned[0]
        + (1.0 - 2.0 * (x * x + z * z)) * ned[1]
        + 2.0 * (y * z + w * x) * ned[2];
    body[2] = 2.0 * (x * z + w * y) * ned[0]
        + 2.0 * (y * z - w * x) * ned[1]
        + (1.0 - 2.0 * (x * x + y * y)) * ned[2];
}

static int covariance_is_symmetric_psd(eskf_float_t covariance[15][15])
{
    double lower[15][15] = {{0.0}};
    int i, j, k;
    for (i = 0; i < 15; ++i) {
        for (j = 0; j <= i; ++j) {
            double sum = covariance[i][j];
            if (!isfinite(sum) || fabs(covariance[i][j] - covariance[j][i]) > 1.0e-9) return 0;
            for (k = 0; k < j; ++k) sum -= lower[i][k] * lower[j][k];
            if (i == j) {
                if (sum < -1.0e-9) return 0;
                lower[i][j] = sqrt(sum > 0.0 ? sum : 0.0);
            } else if (lower[j][j] > 1.0e-12) {
                lower[i][j] = sum / lower[j][j];
            } else if (fabs(sum) > 1.0e-8) {
                return 0;
            }
        }
    }
    return 1;
}

static void test_initialization(void)
{
    ESKF_Handle filter;

    eskf_init(&filter, NULL, NULL);

    check_true(filter.initialized, "filter initializes");
    check_true(near(filter.state.q[0], 1.0, 1e-12), "identity quaternion scalar");
    check_true(near(filter.state.q[1], 0.0, 1e-12), "identity quaternion x");
    check_true(near(filter.gravity[2], ESKF_GRAVITY, 1e-12), "NED gravity");
}

static void test_stationary_prediction(void)
{
    ESKF_Handle filter;
    const eskf_float_t acc[3] = {0.0, 0.0, -ESKF_GRAVITY};
    const eskf_float_t gyro[3] = {0.0, 0.0, 0.0};
    eskf_float_t covariance[15];
    double quaternion_norm;
    int i;

    eskf_init(&filter, NULL, NULL);
    for (i = 0; i < 400; ++i) {
        eskf_predict(&filter, acc, gyro, 0.0025);
    }

    check_true(near(filter.state.p[2], 0.0, 1e-9), "stationary position remains fixed");
    check_true(near(filter.state.v[2], 0.0, 1e-9), "stationary velocity remains zero");

    quaternion_norm = sqrt(
        filter.state.q[0] * filter.state.q[0]
        + filter.state.q[1] * filter.state.q[1]
        + filter.state.q[2] * filter.state.q[2]
        + filter.state.q[3] * filter.state.q[3]
    );
    check_true(near(quaternion_norm, 1.0, 1e-12), "quaternion remains normalized");

    eskf_get_covariance_diag(&filter, covariance);
    for (i = 0; i < 15; ++i) {
        check_true(isfinite(covariance[i]), "covariance is finite");
        check_true(covariance[i] >= 0.0, "covariance diagonal is non-negative");
    }
}

static void test_continuous_process_noise_discretization(void)
{
    ESKF_Handle filter;
    ESKF_Config config;
    const eskf_float_t acc[3] = {0.0, 0.0, -ESKF_GRAVITY};
    const eskf_float_t gyro[3] = {0.0, 0.0, 0.0};
    const double dt = 0.01;
    int row;
    int column;

    eskf_init(&filter, NULL, NULL);
    config.sigma_acc = 0.2;
    config.sigma_gyr = 0.02;
    config.sigma_acc_bias = 0.0;
    config.sigma_gyr_bias = 0.0;
    eskf_set_config(&filter, &config);
    for (row = 0; row < 15; ++row) {
        for (column = 0; column < 15; ++column) {
            filter.P[row][column] = 0.0;
        }
    }

    eskf_predict(&filter, acc, gyro, dt);
    check_true(near(filter.P[0][0], 0.02 * 0.02 * dt, 1.0e-14),
               "gyro noise density discretizes with dt");
    check_true(near(filter.P[3][3], 0.2 * 0.2 * dt, 1.0e-14),
               "accelerometer noise density discretizes with dt");
    check_true(near(filter.P[3][6], 0.2 * 0.2 * dt * dt / 2.0, 1.0e-14),
               "integrated acceleration creates velocity-position covariance");
    check_true(near(filter.P[6][6], 0.2 * 0.2 * dt * dt * dt / 3.0, 1.0e-14),
               "integrated acceleration creates position covariance");
}

static void test_yaw_integration(void)
{
    ESKF_Handle filter;
    const eskf_float_t acc[3] = {0.0, 0.0, -ESKF_GRAVITY};
    const eskf_float_t gyro[3] = {0.0, 0.0, ESKF_PI / 2.0};
    int i;

    eskf_init(&filter, NULL, NULL);
    for (i = 0; i < 100; ++i) {
        eskf_predict(&filter, acc, gyro, 0.01);
    }

    check_true(near(filter.state.q[0], sqrt(0.5), 1e-6), "90-degree yaw scalar");
    check_true(near(filter.state.q[3], sqrt(0.5), 1e-6), "90-degree yaw z component");
}

static void test_position_update_and_gate(void)
{
    ESKF_Handle filter;
    ESKF_InnovResult result;
    const eskf_float_t nearby[3] = {1.0, -2.0, 0.5};
    const eskf_float_t outlier[3] = {1000.0, 1000.0, 1000.0};
    eskf_float_t before[3];

    eskf_init(&filter, NULL, NULL);
    eskf_update_position(&filter, nearby, 1.0, &result);
    check_true(result.accepted, "nearby position update passes innovation gate");
    check_true(result.nis >= 0.0f && isfinite(result.nis), "position update reports finite NIS");
    check_true(filter.state.p[0] > 0.9, "position update corrects north state");
    check_true(filter.state.p[1] < -1.8, "position update corrects east state");

    before[0] = filter.state.p[0];
    before[1] = filter.state.p[1];
    before[2] = filter.state.p[2];
    eskf_update_position(&filter, outlier, 1.0, &result);
    check_true(!result.accepted, "position outlier is rejected");
    check_true(near(filter.state.p[0], before[0], 1e-12), "rejected update leaves north unchanged");
    check_true(near(filter.state.p[1], before[1], 1e-12), "rejected update leaves east unchanged");
    check_true(near(filter.state.p[2], before[2], 1e-12), "rejected update leaves down unchanged");
}

static void test_velocity_update_and_gate(void)
{
    ESKF_Handle filter;
    ESKF_InnovResult result;
    const eskf_float_t nearby[3] = {0.5, -0.25, 0.1};
    const eskf_float_t outlier[3] = {100.0, 100.0, 100.0};
    eskf_float_t before[3];

    eskf_init(&filter, NULL, NULL);
    eskf_update_velocity(&filter, nearby, 1.0, &result);
    check_true(result.accepted, "nearby velocity update passes innovation gate");
    check_true(result.nis >= 0.0f && isfinite(result.nis), "velocity update reports finite NIS");
    before[0] = filter.state.v[0];
    before[1] = filter.state.v[1];
    before[2] = filter.state.v[2];
    eskf_update_velocity(&filter, outlier, 1.0, &result);
    check_true(!result.accepted, "velocity outlier is rejected");
    check_true(near(filter.state.v[0], before[0], 1e-12), "rejected velocity leaves state unchanged");
}

static void test_heading_measurement_models(void)
{
    ESKF_Handle filter;
    ESKF_InnovResult result;
    eskf_float_t q[4];
    const eskf_float_t north_body[3] = {1.0, 0.0, 0.0};
    double before;
    double after;

    yaw_quaternion(20.0 * ESKF_PI / 180.0, q);
    eskf_init(&filter, NULL, q);
    before = yaw_from_quaternion(filter.state.q);
    eskf_update_mag(&filter, north_body, 0.01, &result);
    after = yaw_from_quaternion(filter.state.q);
    check_true(result.accepted, "heading-only magnetometer update is accepted");
    check_true(fabs(after) < fabs(before), "magnetometer update reduces yaw error");
    check_true(near(filter.state.q[1], 0.0, 1e-12), "magnetometer does not inject roll");
    check_true(near(filter.state.q[2], 0.0, 1e-12), "magnetometer does not inject pitch");

    yaw_quaternion(-15.0 * ESKF_PI / 180.0, q);
    eskf_init(&filter, NULL, q);
    before = yaw_from_quaternion(filter.state.q);
    eskf_update_heading(&filter, 0.0, 0.01, &result);
    after = yaw_from_quaternion(filter.state.q);
    check_true(result.accepted, "trusted heading update is accepted");
    check_true(fabs(after) < fabs(before), "trusted heading update reduces yaw error");

    euler_quaternion(25.0 * ESKF_PI / 180.0, -18.0 * ESKF_PI / 180.0,
                     30.0 * ESKF_PI / 180.0, q);
    eskf_init(&filter, NULL, q);
    {
        const double observed_heading = 20.0 * ESKF_PI / 180.0;
        const double error_before = fabs(atan2(
            sin(observed_heading - yaw_from_quaternion(filter.state.q)),
            cos(observed_heading - yaw_from_quaternion(filter.state.q))
        ));
        eskf_update_heading(&filter, 20.0 * ESKF_PI / 180.0, 0.01, &result);
        check_true(result.accepted, "tilted trusted heading update is accepted");
        check_true(
            fabs(atan2(
                sin(observed_heading - yaw_from_quaternion(filter.state.q)),
                cos(observed_heading - yaw_from_quaternion(filter.state.q))
            )) < error_before,
            "full tilted-heading Jacobian reduces the physical heading residual"
        );
        check_true(isfinite(result.nis), "tilted trusted heading reports finite NIS");
    }

    euler_quaternion(0.0, 90.0 * ESKF_PI / 180.0, 0.0, q);
    eskf_init(&filter, NULL, q);
    result.accepted = true;
    eskf_update_heading(&filter, 0.5, 0.01, &result);
    check_true(!result.accepted, "vertical body-forward heading is rejected as unobservable");
    check_true(near(filter.state.q[0], q[0], 1.0e-12), "rejected vertical heading leaves q_w");
    check_true(near(filter.state.q[1], q[1], 1.0e-12), "rejected vertical heading leaves q_x");
    check_true(near(filter.state.q[2], q[2], 1.0e-12), "rejected vertical heading leaves q_y");
    check_true(near(filter.state.q[3], q[3], 1.0e-12), "rejected vertical heading leaves q_z");
}

static void test_joseph_covariance_stays_psd(void)
{
    ESKF_Handle filter;
    ESKF_InnovResult result;
    const eskf_float_t acc[3] = {0.0, 0.0, -ESKF_GRAVITY};
    const eskf_float_t gyro[3] = {0.001, -0.002, 0.003};
    int index;

    eskf_init(&filter, NULL, NULL);
    for (index = 0; index < 1000; ++index) {
        eskf_float_t position[3];
        eskf_float_t velocity[3];
        eskf_predict(&filter, acc, gyro, 0.005);
        position[0] = filter.state.p[0] + 0.01;
        position[1] = filter.state.p[1] - 0.01;
        position[2] = filter.state.p[2] + 0.005;
        velocity[0] = filter.state.v[0] + 0.005;
        velocity[1] = filter.state.v[1] - 0.005;
        velocity[2] = filter.state.v[2] + 0.002;
        if ((index % 5) == 0) eskf_update_velocity(&filter, velocity, 0.04, &result);
        if ((index % 20) == 0) eskf_update_position(&filter, position, 0.25, &result);
        if ((index % 10) == 0) {
            eskf_update_heading(&filter, yaw_from_quaternion(filter.state.q) + 0.001, 0.01, &result);
        }
        if ((index % 25) == 0) eskf_update_baro(&filter, -filter.state.p[2], 0.25, &result);
    }
    check_true(
        covariance_is_symmetric_psd(filter.P),
        "Joseph updates keep covariance finite, symmetric, and positive semidefinite"
    );
}

static void test_navigation_reset_preserves_attitude_and_biases(void)
{
    ESKF_Handle filter;
    eskf_float_t q[4];
    eskf_float_t q_before[4];
    const eskf_float_t position[3] = {100.0, -20.0, 5.0};
    const eskf_float_t velocity[3] = {12.0, 3.0, -1.0};
    int index;

    yaw_quaternion(0.4, q);
    eskf_init(&filter, NULL, q);
    filter.state.ab[0] = 0.12;
    filter.state.gb[2] = -0.03;
    for (index = 0; index < 4; ++index) q_before[index] = filter.state.q[index];
    eskf_reset_navigation(&filter, position, velocity, 25.0, 4.0);
    check_true(near(filter.state.p[0], 100.0, 1e-12), "navigation reset sets position");
    check_true(near(filter.state.v[0], 12.0, 1e-12), "navigation reset sets velocity");
    check_true(near(filter.state.ab[0], 0.12, 1e-12), "navigation reset preserves accel bias");
    check_true(near(filter.state.gb[2], -0.03, 1e-12), "navigation reset preserves gyro bias");
    for (index = 0; index < 4; ++index) {
        check_true(near(filter.state.q[index], q_before[index], 1e-12), "navigation reset preserves attitude");
    }
    check_true(near(filter.P[ESKF_IDX_DP][ESKF_IDX_DP], 25.0, 1e-12), "position variance resets");
    check_true(near(filter.P[ESKF_IDX_DV][ESKF_IDX_DV], 4.0, 1e-12), "velocity variance resets");
}

static void test_static_bias_alignment(void)
{
    ESKF_Handle filter;
    const eskf_float_t acc[3][3] = {
        {0.10, -0.20, -ESKF_GRAVITY + 0.30},
        {0.10, -0.20, -ESKF_GRAVITY + 0.30},
        {0.10, -0.20, -ESKF_GRAVITY + 0.30}
    };
    const eskf_float_t gyro[3][3] = {
        {0.01, 0.02, -0.03},
        {0.01, 0.02, -0.03},
        {0.01, 0.02, -0.03}
    };

    eskf_init(&filter, NULL, NULL);
    eskf_align_static_biases(&filter, acc, gyro, 3);

    check_true(near(filter.state.ab[0], 0.10, 1e-12), "accelerometer x bias aligns");
    check_true(near(filter.state.ab[2], 0.30, 1e-12), "accelerometer z bias aligns");
    check_true(near(filter.state.gb[2], -0.03, 1e-12), "gyroscope bias aligns");
    check_true(near(filter.P[ESKF_IDX_DAB][ESKF_IDX_DAB], 4e-2, 1e-12),
               "single-pose accel bias uncertainty remains observable later");
    check_true(near(filter.P[ESKF_IDX_DGB][ESKF_IDX_DGB], 1e-4, 1e-12),
               "stationary gyro bias alignment is confident");
}

static void test_explicit_imu_bias_seed(void)
{
    ESKF_Handle filter;
    const eskf_float_t accelerometer_bias[3] = {0.12, -0.08, 0.05};
    const eskf_float_t gyroscope_bias[3] = {0.006, -0.004, 0.002};
    const eskf_float_t invalid_bias[3] = {NAN, 0.0, 0.0};
    ESKF_Handle before;

    eskf_init(&filter, NULL, NULL);
    check_true(eskf_seed_imu_biases(
                   &filter, accelerometer_bias, gyroscope_bias, 0.0025, 0.000025
               ),
               "explicit preflight IMU-bias seed is accepted");
    check_true(near(filter.state.ab[0], accelerometer_bias[0], 1e-12),
               "explicit seed sets accelerometer bias");
    check_true(near(filter.state.gb[1], gyroscope_bias[1], 1e-12),
               "explicit seed sets gyroscope bias");
    check_true(near(filter.P[ESKF_IDX_DAB][ESKF_IDX_DAB], 0.0025, 1e-12),
               "explicit seed applies accelerometer covariance");
    check_true(near(filter.P[ESKF_IDX_DGB][ESKF_IDX_DGB], 0.000025, 1e-12),
               "explicit seed applies gyroscope covariance");

    before = filter;
    check_true(!eskf_seed_imu_biases(
                    &filter, invalid_bias, gyroscope_bias, 0.0025, 0.000025
                ),
               "non-finite explicit seed is rejected");
    check_true(memcmp(&filter, &before, sizeof(filter)) == 0,
               "rejected explicit seed leaves ESKF image unchanged");
}

static void test_zero_angular_rate_update(void)
{
    ESKF_Handle filter;
    ESKF_Handle before;
    ESKF_InnovResult result;
    const eskf_float_t stationary_mean[3] = {0.006, -0.004, 0.002};
    const eskf_float_t variance[3] = {1.0e-6, 2.0e-6, 3.0e-6};
    const eskf_float_t invalid_mean[3] = {NAN, 0.0, 0.0};
    const eskf_float_t invalid_variance[3] = {1.0e-6, 0.0, 1.0e-6};
    const eskf_float_t impossible_mean[3] = {10.0, 0.0, 0.0};
    eskf_float_t prior_bias_variance;

    eskf_init(&filter, NULL, NULL);
    prior_bias_variance = filter.P[ESKF_IDX_DGB][ESKF_IDX_DGB];
    check_true(
        eskf_update_zero_angular_rate(
            &filter, stationary_mean, variance, &result),
        "known-stationary angular-rate mean updates gyro bias");
    check_true(result.accepted, "zero-angular-rate innovation is accepted");
    check_true(filter.state.gb[0] > 0.0,
               "positive stationary mean corrects gyro bias with positive sign");
    check_true(filter.state.gb[1] < 0.0,
               "negative stationary mean corrects gyro bias with negative sign");
    check_true(near(filter.state.gb[2], stationary_mean[2], 7.0e-5),
               "zero-angular-rate update converges z gyro bias toward the mean");
    check_true(filter.P[ESKF_IDX_DGB][ESKF_IDX_DGB] < prior_bias_variance,
               "zero-angular-rate update reduces gyro-bias covariance");
    check_true(covariance_is_symmetric_psd(filter.P),
               "zero-angular-rate Joseph update keeps covariance PSD");

    before = filter;
    check_true(!eskf_update_zero_angular_rate(
                   &filter, invalid_mean, variance, &result),
               "zero-angular-rate update rejects non-finite means");
    check_true(memcmp(&filter, &before, sizeof(filter)) == 0,
               "invalid zero-angular-rate mean leaves ESKF unchanged");
    check_true(!eskf_update_zero_angular_rate(
                   &filter, stationary_mean, invalid_variance, &result),
               "zero-angular-rate update rejects non-positive variance");
    check_true(memcmp(&filter, &before, sizeof(filter)) == 0,
               "invalid zero-angular-rate variance leaves ESKF unchanged");

    check_true(!eskf_update_zero_angular_rate(
                   &filter, impossible_mean, variance, &result),
               "zero-angular-rate NIS gate rejects impossible mean");
    check_true(!result.accepted && result.test_ratio > 1.0f,
               "rejected zero-angular-rate update exposes NIS evidence");
    check_true(memcmp(&filter, &before, sizeof(filter)) == 0,
               "NIS-rejected zero-angular-rate update leaves ESKF unchanged");

    check_true(eskf_update_zero_angular_rate(
                   &filter, stationary_mean, variance, &result),
               "repeated high-confidence zero-angular-rate update remains numerically usable");
    check_true(result.accepted && covariance_is_symmetric_psd(filter.P),
               "repeated zero-angular-rate update remains accepted and PSD");
}

static void test_static_attitude_alignment(void)
{
    ESKF_Handle filter;
    eskf_float_t truth_q[4];
    eskf_float_t initial_q[4];
    eskf_float_t acceleration_body[3];
    eskf_float_t magnetic_body[3];
    const eskf_float_t acceleration_ned[3] = {0.0, 0.0, -ESKF_GRAVITY};
    const eskf_float_t magnetic_ned[3] = {22.0, 0.0, 44.0};
    const double truth_roll = 25.0 * ESKF_PI / 180.0;
    const double truth_pitch = -18.0 * ESKF_PI / 180.0;
    const double truth_yaw = 35.0 * ESKF_PI / 180.0;

    euler_quaternion(truth_roll, truth_pitch, truth_yaw, truth_q);
    ned_to_body(truth_q, acceleration_ned, acceleration_body);
    ned_to_body(truth_q, magnetic_ned, magnetic_body);
    eskf_init(&filter, NULL, NULL);
    eskf_set_mag_reference(&filter, magnetic_ned);
    check_true(eskf_align_static_tilt(&filter, acceleration_body),
               "static acceleration aligns tilt");
    check_true(near(roll_from_quaternion(filter.state.q), truth_roll, 1.0e-10),
               "static tilt recovers roll");
    check_true(near(pitch_from_quaternion(filter.state.q), truth_pitch, 1.0e-10),
               "static tilt recovers pitch");
    check_true(near(yaw_from_quaternion(filter.state.q), 0.0, 1.0e-10),
               "static tilt preserves initial yaw");
    check_true(eskf_align_static_heading(&filter, magnetic_body),
               "static magnetic field aligns heading");
    check_true(near(roll_from_quaternion(filter.state.q), truth_roll, 1.0e-10),
               "static heading preserves roll");
    check_true(near(pitch_from_quaternion(filter.state.q), truth_pitch, 1.0e-10),
               "static heading preserves pitch");
    check_true(near(yaw_from_quaternion(filter.state.q), truth_yaw, 1.0e-10),
               "static heading recovers yaw");

    yaw_quaternion(-0.7, initial_q);
    eskf_init(&filter, NULL, initial_q);
    check_true(eskf_align_static_tilt(&filter, acceleration_body),
               "tilt alignment works with an existing yaw");
    check_true(near(yaw_from_quaternion(filter.state.q), -0.7, 1.0e-10),
               "tilt alignment leaves an existing yaw unchanged");
    {
        const eskf_float_t zero[3] = {0.0, 0.0, 0.0};
        check_true(!eskf_align_static_tilt(&filter, zero),
                   "zero acceleration cannot align tilt");
        check_true(!eskf_align_static_heading(&filter, zero),
                   "zero magnetic field cannot align heading");
    }
}

static void test_attitude_covariance_reset(void)
{
    ESKF_Handle filter;
    const eskf_float_t variance[3] = {0.001, 0.002, 0.03};
    int axis;
    int index;

    eskf_init(&filter, NULL, NULL);
    filter.P[0][6] = filter.P[6][0] = 0.2;
    filter.P[1][9] = filter.P[9][1] = -0.1;
    check_true(eskf_reset_attitude_covariance(&filter, variance),
               "attitude covariance reset accepts positive variances");
    for (axis = 0; axis < 3; ++axis) {
        check_true(near(filter.P[axis][axis], variance[axis], 1.0e-14),
                   "attitude covariance reset applies requested diagonal");
        for (index = 3; index < 15; ++index) {
            check_true(near(filter.P[axis][index], 0.0, 1.0e-14)
                       && near(filter.P[index][axis], 0.0, 1.0e-14),
                       "attitude covariance reset clears stale cross covariance");
        }
    }
}

/* ============================================================================
 * Dense-Reference Equivalence Oracle (predict, reset, 1D/3D Joseph updates)
 * ============================================================================ */

static void ref_quat_to_rot(const eskf_float_t q[4], eskf_float_t R[3][3])
{
    const eskf_float_t w = q[0], x = q[1], y = q[2], z = q[3];
    const eskf_float_t xx = x * x, yy = y * y, zz = z * z;
    const eskf_float_t xy = x * y, xz = x * z, yz = y * z;
    const eskf_float_t wx = w * x, wy = w * y, wz = w * z;
    R[0][0] = (eskf_float_t)1.0 - (eskf_float_t)2.0 * (yy + zz);
    R[0][1] = (eskf_float_t)2.0 * (xy - wz);
    R[0][2] = (eskf_float_t)2.0 * (xz + wy);
    R[1][0] = (eskf_float_t)2.0 * (xy + wz);
    R[1][1] = (eskf_float_t)1.0 - (eskf_float_t)2.0 * (xx + zz);
    R[1][2] = (eskf_float_t)2.0 * (yz - wx);
    R[2][0] = (eskf_float_t)2.0 * (xz - wy);
    R[2][1] = (eskf_float_t)2.0 * (yz + wx);
    R[2][2] = (eskf_float_t)1.0 - (eskf_float_t)2.0 * (xx + yy);
}

static void ref_quat_from_rotvec(const eskf_float_t theta[3], eskf_float_t out[4])
{
    const eskf_float_t mag = (eskf_float_t)sqrt(
        (double)(theta[0] * theta[0] + theta[1] * theta[1] + theta[2] * theta[2])
    );
    if (mag < (eskf_float_t)ESKF_EPSILON) {
        eskf_float_t n;
        out[0] = (eskf_float_t)1.0;
        out[1] = (eskf_float_t)0.5 * theta[0];
        out[2] = (eskf_float_t)0.5 * theta[1];
        out[3] = (eskf_float_t)0.5 * theta[2];
        n = (eskf_float_t)sqrt(
            (double)(out[0] * out[0] + out[1] * out[1] + out[2] * out[2] + out[3] * out[3])
        );
        if (n > (eskf_float_t)ESKF_EPSILON) {
            out[0] /= n; out[1] /= n; out[2] /= n; out[3] /= n;
        }
    } else {
        const eskf_float_t half = (eskf_float_t)0.5 * mag;
        const eskf_float_t s = (eskf_float_t)(sin((double)half) / (double)mag);
        out[0] = (eskf_float_t)cos((double)half);
        out[1] = s * theta[0];
        out[2] = s * theta[1];
        out[3] = s * theta[2];
    }
}

static void ref_quat_mult_norm(const eskf_float_t p[4], const eskf_float_t q[4],
                               eskf_float_t out[4])
{
    eskf_float_t r[4];
    eskf_float_t n;
    r[0] = p[0] * q[0] - p[1] * q[1] - p[2] * q[2] - p[3] * q[3];
    r[1] = p[0] * q[1] + p[1] * q[0] + p[2] * q[3] - p[3] * q[2];
    r[2] = p[0] * q[2] - p[1] * q[3] + p[2] * q[0] + p[3] * q[1];
    r[3] = p[0] * q[3] + p[1] * q[2] - p[2] * q[1] + p[3] * q[0];
    n = (eskf_float_t)sqrt((double)(r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]));
    out[0] = r[0] / n; out[1] = r[1] / n; out[2] = r[2] / n; out[3] = r[3] / n;
}

static void ref_mat15_propagate_dense(eskf_float_t P[15][15],
                                      eskf_float_t F[15][15],
                                      eskf_float_t Q[15][15])
{
    eskf_float_t tmp[15][15];
    eskf_float_t P_new[15][15];
    int i, j, k;
    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 15; ++j) {
            eskf_float_t s = (eskf_float_t)0.0;
            for (k = 0; k < 15; ++k) s += F[i][k] * P[k][j];
            tmp[i][j] = s;
        }
    }
    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 15; ++j) {
            eskf_float_t s = Q[i][j];
            for (k = 0; k < 15; ++k) s += tmp[i][k] * F[j][k];
            P_new[i][j] = s;
        }
    }
    for (i = 0; i < 15; ++i) {
        P[i][i] = P_new[i][i];
        for (j = i + 1; j < 15; ++j) {
            const eskf_float_t avg = (eskf_float_t)0.5 * (P_new[i][j] + P_new[j][i]);
            P[i][j] = avg;
            P[j][i] = avg;
        }
    }
}

static void ref_apply_error_dense(ESKF_Handle *h, const eskf_float_t dx[15])
{
    eskf_float_t G[15][15];
    eskf_float_t Q_zero[15][15];
    eskf_float_t dtheta[3];
    eskf_float_t dq[4];
    int i;

    for (i = 0; i < 3; ++i) {
        h->state.p[i] += dx[ESKF_IDX_DP + i];
        h->state.v[i] += dx[ESKF_IDX_DV + i];
        h->state.ab[i] += dx[ESKF_IDX_DAB + i];
        h->state.gb[i] += dx[ESKF_IDX_DGB + i];
        dtheta[i] = dx[ESKF_IDX_DTHETA + i];
    }
    ref_quat_from_rotvec(dtheta, dq);
    ref_quat_mult_norm(h->state.q, dq, h->state.q);

    memset(G, 0, sizeof(G));
    memset(Q_zero, 0, sizeof(Q_zero));
    for (i = 0; i < 15; ++i) G[i][i] = (eskf_float_t)1.0;
    G[0][1] =  (eskf_float_t)0.5 * dtheta[2];
    G[0][2] = -(eskf_float_t)0.5 * dtheta[1];
    G[1][0] = -(eskf_float_t)0.5 * dtheta[2];
    G[1][2] =  (eskf_float_t)0.5 * dtheta[0];
    G[2][0] =  (eskf_float_t)0.5 * dtheta[1];
    G[2][1] = -(eskf_float_t)0.5 * dtheta[0];
    ref_mat15_propagate_dense(h->P, G, Q_zero);
}

static void ref_predict_dense(ESKF_Handle *h,
                              const eskf_float_t acc_m[3],
                              const eskf_float_t gyr_m[3],
                              eskf_float_t dt)
{
    eskf_float_t acc[3], gyr[3], R[3][3], a_e[3], a_tot[3], phi[3], dq[4], R_d[3][3];
    eskf_float_t a_skew[3][3], Ra[3][3], p_skew[3][3], p_sq[3][3], Jr[3][3];
    eskf_float_t F[15][15], Q[15][15];
    const eskf_float_t half_dt2 = (eskf_float_t)0.5 * dt * dt;
    eskf_float_t theta, ca, cb;
    int i, j, k;

    for (i = 0; i < 3; ++i) {
        acc[i] = acc_m[i] - h->state.ab[i];
        gyr[i] = gyr_m[i] - h->state.gb[i];
        phi[i] = gyr[i] * dt;
    }
    ref_quat_to_rot(h->state.q, R);
    for (i = 0; i < 3; ++i) {
        a_e[i] = R[i][0] * acc[0] + R[i][1] * acc[1] + R[i][2] * acc[2];
        a_tot[i] = a_e[i] + h->gravity[i];
    }

    a_skew[0][0] = 0; a_skew[0][1] = -acc[2]; a_skew[0][2] = acc[1];
    a_skew[1][0] = acc[2]; a_skew[1][1] = 0; a_skew[1][2] = -acc[0];
    a_skew[2][0] = -acc[1]; a_skew[2][1] = acc[0]; a_skew[2][2] = 0;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            Ra[i][j] = R[i][0] * a_skew[0][j] + R[i][1] * a_skew[1][j] + R[i][2] * a_skew[2][j];
        }
    }

    ref_quat_from_rotvec(phi, dq);
    ref_quat_to_rot(dq, R_d);
    p_skew[0][0] = 0; p_skew[0][1] = -phi[2]; p_skew[0][2] = phi[1];
    p_skew[1][0] = phi[2]; p_skew[1][1] = 0; p_skew[1][2] = -phi[0];
    p_skew[2][0] = -phi[1]; p_skew[2][1] = phi[0]; p_skew[2][2] = 0;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            p_sq[i][j] = p_skew[i][0] * p_skew[0][j]
                + p_skew[i][1] * p_skew[1][j]
                + p_skew[i][2] * p_skew[2][j];
        }
    }
    theta = (eskf_float_t)sqrt((double)(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2]));
    if (theta < (eskf_float_t)1.0e-6) {
        ca = (eskf_float_t)0.5 - theta * theta / (eskf_float_t)24.0;
        cb = (eskf_float_t)1.0 / (eskf_float_t)6.0 - theta * theta / (eskf_float_t)120.0;
    } else {
        ca = ((eskf_float_t)1.0 - (eskf_float_t)cos((double)theta)) / (theta * theta);
        cb = (theta - (eskf_float_t)sin((double)theta)) / (theta * theta * theta);
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            Jr[i][j] = ((i == j) ? (eskf_float_t)1.0 : (eskf_float_t)0.0)
                - ca * p_skew[i][j] + cb * p_sq[i][j];
        }
    }

    memset(F, 0, sizeof(F));
    for (i = 0; i < 15; ++i) F[i][i] = (eskf_float_t)1.0;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            F[i][j] = R_d[j][i];
            F[i][12 + j] = -Jr[i][j] * dt;
            F[3 + i][j] = -Ra[i][j] * dt;
            F[3 + i][9 + j] = -R[i][j] * dt;
            F[6 + i][j] = -Ra[i][j] * half_dt2;
            F[6 + i][9 + j] = -R[i][j] * half_dt2;
        }
        F[6 + i][3 + i] = dt;
    }

    for (i = 0; i < 3; ++i) {
        h->state.p[i] += h->state.v[i] * dt + a_tot[i] * half_dt2;
        h->state.v[i] += a_tot[i] * dt;
    }
    ref_quat_mult_norm(h->state.q, dq, h->state.q);

    memset(Q, 0, sizeof(Q));
    {
        const eskf_float_t sa2 = h->cfg.sigma_acc * h->cfg.sigma_acc;
        for (k = 0; k < 3; ++k) {
            Q[k][k] = h->cfg.sigma_gyr * h->cfg.sigma_gyr * dt;
            Q[3 + k][3 + k] = sa2 * dt;
            Q[6 + k][6 + k] = sa2 * dt * dt * dt / (eskf_float_t)3.0;
            Q[3 + k][6 + k] = sa2 * dt * dt * (eskf_float_t)0.5;
            Q[6 + k][3 + k] = Q[3 + k][6 + k];
            Q[9 + k][9 + k] = h->cfg.sigma_acc_bias * h->cfg.sigma_acc_bias * dt;
            Q[12 + k][12 + k] = h->cfg.sigma_gyr_bias * h->cfg.sigma_gyr_bias * dt;
        }
    }
    ref_mat15_propagate_dense(h->P, F, Q);
}

static int ref_mat3_inv(eskf_float_t A[3][3], eskf_float_t out[3][3])
{
    const eskf_float_t c00 = A[1][1] * A[2][2] - A[1][2] * A[2][1];
    const eskf_float_t c01 = A[1][2] * A[2][0] - A[1][0] * A[2][2];
    const eskf_float_t c02 = A[1][0] * A[2][1] - A[1][1] * A[2][0];
    const eskf_float_t c10 = A[0][2] * A[2][1] - A[0][1] * A[2][2];
    const eskf_float_t c11 = A[0][0] * A[2][2] - A[0][2] * A[2][0];
    const eskf_float_t c12 = A[0][1] * A[2][0] - A[0][0] * A[2][1];
    const eskf_float_t c20 = A[0][1] * A[1][2] - A[0][2] * A[1][1];
    const eskf_float_t c21 = A[0][2] * A[1][0] - A[0][0] * A[1][2];
    const eskf_float_t c22 = A[0][0] * A[1][1] - A[0][1] * A[1][0];
    const eskf_float_t det = A[0][0] * c00 + A[0][1] * c01 + A[0][2] * c02;
    if (fabs((double)det) < 1.0e-30) return 0;
    out[0][0] = c00 / det; out[0][1] = c10 / det; out[0][2] = c20 / det;
    out[1][0] = c01 / det; out[1][1] = c11 / det; out[1][2] = c21 / det;
    out[2][0] = c02 / det; out[2][1] = c12 / det; out[2][2] = c22 / det;
    return 1;
}

static void ref_update_3d_dense(ESKF_Handle *h, const eskf_float_t z[3],
                                eskf_float_t H[3][15], eskf_float_t R[3][3])
{
    eskf_float_t PHt[15][3], S[3][3], S_inv[3][3], K[15][3], dx[15];
    eskf_float_t I_KH[15][15], AP[15][15], P_new[15][15];
    int i, j, k, a, b;

    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 3; ++j) {
            eskf_float_t s = (eskf_float_t)0.0;
            for (k = 0; k < 15; ++k) s += h->P[i][k] * H[j][k];
            PHt[i][j] = s;
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            eskf_float_t s = R[i][j];
            for (k = 0; k < 15; ++k) s += H[i][k] * PHt[k][j];
            S[i][j] = s;
        }
    }
    if (!ref_mat3_inv(S, S_inv)) return;
    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 3; ++j) {
            K[i][j] = PHt[i][0] * S_inv[0][j] + PHt[i][1] * S_inv[1][j] + PHt[i][2] * S_inv[2][j];
        }
        dx[i] = K[i][0] * z[0] + K[i][1] * z[1] + K[i][2] * z[2];
    }
    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 15; ++j) {
            I_KH[i][j] = ((i == j) ? (eskf_float_t)1.0 : (eskf_float_t)0.0)
                - (K[i][0] * H[0][j] + K[i][1] * H[1][j] + K[i][2] * H[2][j]);
        }
    }
    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 15; ++j) {
            eskf_float_t s = (eskf_float_t)0.0;
            for (k = 0; k < 15; ++k) s += I_KH[i][k] * h->P[k][j];
            AP[i][j] = s;
        }
    }
    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 15; ++j) {
            eskf_float_t s = (eskf_float_t)0.0;
            for (k = 0; k < 15; ++k) s += AP[i][k] * I_KH[j][k];
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) s += K[i][a] * R[a][b] * K[j][b];
            }
            P_new[i][j] = s;
        }
    }
    for (i = 0; i < 15; ++i) {
        h->P[i][i] = P_new[i][i];
        for (j = i + 1; j < 15; ++j) {
            const eskf_float_t avg = (eskf_float_t)0.5 * (P_new[i][j] + P_new[j][i]);
            h->P[i][j] = avg;
            h->P[j][i] = avg;
        }
    }
    ref_apply_error_dense(h, dx);
}

static void ref_update_1d_dense(ESKF_Handle *h, eskf_float_t z,
                                const eskf_float_t H[15], eskf_float_t R)
{
    eskf_float_t PHt[15], K[15], dx[15], I_KH[15][15], AP[15][15], P_new[15][15];
    eskf_float_t S = R;
    int i, j, k;

    for (i = 0; i < 15; ++i) {
        eskf_float_t s = (eskf_float_t)0.0;
        for (k = 0; k < 15; ++k) s += h->P[i][k] * H[k];
        PHt[i] = s;
        S += H[i] * s;
    }
    for (i = 0; i < 15; ++i) {
        K[i] = PHt[i] / S;
        dx[i] = K[i] * z;
    }
    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 15; ++j) {
            I_KH[i][j] = ((i == j) ? (eskf_float_t)1.0 : (eskf_float_t)0.0) - K[i] * H[j];
        }
    }
    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 15; ++j) {
            eskf_float_t s = (eskf_float_t)0.0;
            for (k = 0; k < 15; ++k) s += I_KH[i][k] * h->P[k][j];
            AP[i][j] = s;
        }
    }
    for (i = 0; i < 15; ++i) {
        for (j = 0; j < 15; ++j) {
            eskf_float_t s = K[i] * R * K[j];
            for (k = 0; k < 15; ++k) s += AP[i][k] * I_KH[j][k];
            P_new[i][j] = s;
        }
    }
    for (i = 0; i < 15; ++i) {
        h->P[i][i] = P_new[i][i];
        for (j = i + 1; j < 15; ++j) {
            const eskf_float_t avg = (eskf_float_t)0.5 * (P_new[i][j] + P_new[j][i]);
            h->P[i][j] = avg;
            h->P[j][i] = avg;
        }
    }
    ref_apply_error_dense(h, dx);
}

static double g_sparse_max_state_err = 0.0;
static double g_sparse_max_cov_err = 0.0;

static void compare_handles_equivalence(const ESKF_Handle *sparse_h,
                                        const ESKF_Handle *dense_h,
                                        double state_tol,
                                        double cov_tol,
                                        const char *label)
{
    double max_state_err = 0.0;
    double max_cov_err = 0.0;
    int exact_sym = 1;
    int pos_diag = 1;
    int i, j;

    for (i = 0; i < 3; ++i) {
        double e;
        e = fabs((double)sparse_h->state.p[i] - (double)dense_h->state.p[i]);
        if (e > max_state_err) max_state_err = e;
        e = fabs((double)sparse_h->state.v[i] - (double)dense_h->state.v[i]);
        if (e > max_state_err) max_state_err = e;
        e = fabs((double)sparse_h->state.ab[i] - (double)dense_h->state.ab[i]);
        if (e > max_state_err) max_state_err = e;
        e = fabs((double)sparse_h->state.gb[i] - (double)dense_h->state.gb[i]);
        if (e > max_state_err) max_state_err = e;
    }
    for (i = 0; i < 4; ++i) {
        double e = fabs((double)sparse_h->state.q[i] - (double)dense_h->state.q[i]);
        if (e > max_state_err) max_state_err = e;
    }
    for (i = 0; i < 15; ++i) {
        if (!(sparse_h->P[i][i] > (eskf_float_t)0.0)) pos_diag = 0;
        for (j = 0; j < 15; ++j) {
            double e = fabs((double)sparse_h->P[i][j] - (double)dense_h->P[i][j]);
            if (e > max_cov_err) max_cov_err = e;
            if (sparse_h->P[i][j] != sparse_h->P[j][i]) exact_sym = 0;
        }
    }

    if (max_state_err > g_sparse_max_state_err) g_sparse_max_state_err = max_state_err;
    if (max_cov_err > g_sparse_max_cov_err) g_sparse_max_cov_err = max_cov_err;

    if (max_state_err > state_tol) {
        fprintf(stderr, "FAIL [%s]: max_state_err=%.3e > %.3e\n", label, max_state_err, state_tol);
        failures++;
    }
    if (max_cov_err > cov_tol) {
        fprintf(stderr, "FAIL [%s]: max_cov_err=%.3e > %.3e\n", label, max_cov_err, cov_tol);
        failures++;
    }
    check_true(exact_sym, "sparse ESKF covariance is bit-exact symmetric");
    check_true(pos_diag, "sparse ESKF covariance diagonal remains strictly positive");
}

static void test_sparse_matches_dense_reference(void)
{
    ESKF_Handle sparse_h;
    ESKF_Handle dense_h;
    ESKF_InnovResult res;
    eskf_float_t init_pos[3] = {12.5, -7.25, -30.0};
    eskf_float_t init_q[4];
    eskf_float_t mag_ref[3] = {0.5, 0.1, 0.86};
#if defined(AERAKIA_ESKF_CORE_USE_FLOAT)
    const double state_tol = 1.0e-5;
    const double cov_tol = 1.0e-5;
#else
    const double state_tol = 1.0e-13;
    const double cov_tol = 1.0e-13;
#endif
    int step;

    g_sparse_max_state_err = 0.0;
    g_sparse_max_cov_err = 0.0;

    euler_quaternion(0.32, -0.21, 0.78, init_q);
    eskf_init(&sparse_h, init_pos, init_q);
    eskf_set_mag_reference(&sparse_h, mag_ref);
    sparse_h.state.v[0] = (eskf_float_t)3.4;
    sparse_h.state.v[1] = (eskf_float_t)-1.8;
    sparse_h.state.v[2] = (eskf_float_t)0.6;
    sparse_h.state.ab[0] = (eskf_float_t)0.08;
    sparse_h.state.ab[1] = (eskf_float_t)-0.05;
    sparse_h.state.ab[2] = (eskf_float_t)0.11;
    sparse_h.state.gb[0] = (eskf_float_t)-0.004;
    sparse_h.state.gb[1] = (eskf_float_t)0.003;
    sparse_h.state.gb[2] = (eskf_float_t)-0.002;
    /* Seed non-trivial dense cross-correlations so every sparse block is exercised. */
    {
        int i, j;
        for (i = 0; i < 15; ++i) {
            for (j = i + 1; j < 15; ++j) {
                const eskf_float_t c = (eskf_float_t)(
                    1.0e-4 * (double)(((i * 7 + j * 3) % 11) - 5)
                );
                sparse_h.P[i][j] = c;
                sparse_h.P[j][i] = c;
            }
        }
    }
    dense_h = sparse_h;

    for (step = 0; step < 25; ++step) {
        const eskf_float_t dt = (eskf_float_t)0.01;
        const eskf_float_t acc[3] = {
            (eskf_float_t)(1.4 * sin(0.25 * (double)step)),
            (eskf_float_t)(-1.1 * cos(0.30 * (double)step)),
            (eskf_float_t)(-ESKF_GRAVITY + 0.6 * sin(0.15 * (double)step))
        };
        const eskf_float_t gyr[3] = {
            (eskf_float_t)(0.18 * cos(0.20 * (double)step)),
            (eskf_float_t)(-0.14 * sin(0.27 * (double)step)),
            (eskf_float_t)(0.22 * sin(0.19 * (double)step))
        };

        /* 1. Predict */
        eskf_predict(&sparse_h, acc, gyr, dt);
        ref_predict_dense(&dense_h, acc, gyr, dt);
        compare_handles_equivalence(&sparse_h, &dense_h, state_tol, cov_tol, "predict");

        /* 2. 3D Position update */
        if ((step % 2) == 0) {
            eskf_float_t pos[3];
            eskf_float_t z[3];
            eskf_float_t H[3][15];
            eskf_float_t R[3][3];
            pos[0] = dense_h.state.p[0] + (eskf_float_t)0.08;
            pos[1] = dense_h.state.p[1] - (eskf_float_t)0.05;
            pos[2] = dense_h.state.p[2] + (eskf_float_t)0.03;
            z[0] = pos[0] - dense_h.state.p[0];
            z[1] = pos[1] - dense_h.state.p[1];
            z[2] = pos[2] - dense_h.state.p[2];
            memset(H, 0, sizeof(H));
            memset(R, 0, sizeof(R));
            H[0][6] = H[1][7] = H[2][8] = (eskf_float_t)1.0;
            R[0][0] = R[1][1] = R[2][2] = (eskf_float_t)0.25;
            eskf_update_position(&sparse_h, pos, (eskf_float_t)0.25, &res);
            check_true(res.accepted, "sparse equivalence position update accepted");
            ref_update_3d_dense(&dense_h, z, H, R);
            compare_handles_equivalence(&sparse_h, &dense_h, state_tol, cov_tol, "pos3d");
        }

        /* 3. 3D Velocity update */
        if ((step % 3) == 0) {
            eskf_float_t vel[3];
            eskf_float_t z[3];
            eskf_float_t H[3][15];
            eskf_float_t R[3][3];
            vel[0] = dense_h.state.v[0] - (eskf_float_t)0.04;
            vel[1] = dense_h.state.v[1] + (eskf_float_t)0.03;
            vel[2] = dense_h.state.v[2] - (eskf_float_t)0.02;
            z[0] = vel[0] - dense_h.state.v[0];
            z[1] = vel[1] - dense_h.state.v[1];
            z[2] = vel[2] - dense_h.state.v[2];
            memset(H, 0, sizeof(H));
            memset(R, 0, sizeof(R));
            H[0][3] = H[1][4] = H[2][5] = (eskf_float_t)1.0;
            R[0][0] = R[1][1] = R[2][2] = (eskf_float_t)0.09;
            eskf_update_velocity(&sparse_h, vel, (eskf_float_t)0.09, &res);
            check_true(res.accepted, "sparse equivalence velocity update accepted");
            ref_update_3d_dense(&dense_h, z, H, R);
            compare_handles_equivalence(&sparse_h, &dense_h, state_tol, cov_tol, "vel3d");
        }

        /* 4. 1D Barometer update (k=1) */
        if ((step % 2) == 1) {
            const eskf_float_t baro_h = -dense_h.state.p[2] + (eskf_float_t)0.06;
            const eskf_float_t z = (-baro_h) - dense_h.state.p[2];
            eskf_float_t H[15];
            memset(H, 0, sizeof(H));
            H[8] = (eskf_float_t)1.0;
            eskf_update_baro(&sparse_h, baro_h, (eskf_float_t)0.16, &res);
            check_true(res.accepted, "sparse equivalence baro update accepted");
            ref_update_1d_dense(&dense_h, z, H, (eskf_float_t)0.16);
            compare_handles_equivalence(&sparse_h, &dense_h, state_tol, cov_tol, "baro1d");
        }

        /* 5. 1D Tilted Heading update (k=2..3 on attitude error) */
        if ((step % 4) == 1) {
            eskf_float_t R_nb[3][3];
            eskf_float_t H[15];
            eskf_float_t horiz_sq;
            eskf_float_t cur_hdg;
            eskf_float_t meas_hdg;
            eskf_float_t z;
            ref_quat_to_rot(dense_h.state.q, R_nb);
            horiz_sq = R_nb[0][0] * R_nb[0][0] + R_nb[1][0] * R_nb[1][0];
            cur_hdg = (eskf_float_t)atan2((double)R_nb[1][0], (double)R_nb[0][0]);
            meas_hdg = cur_hdg + (eskf_float_t)0.025;
            z = (eskf_float_t)atan2(sin((double)(meas_hdg - cur_hdg)),
                                    cos((double)(meas_hdg - cur_hdg)));
            memset(H, 0, sizeof(H));
            H[0] = (eskf_float_t)0.0;
            H[1] = (-R_nb[0][0] * R_nb[1][2] + R_nb[1][0] * R_nb[0][2]) / horiz_sq;
            H[2] = (R_nb[0][0] * R_nb[1][1] - R_nb[1][0] * R_nb[0][1]) / horiz_sq;
            eskf_update_heading(&sparse_h, meas_hdg, (eskf_float_t)0.04, &res);
            check_true(res.accepted, "sparse equivalence heading update accepted");
            ref_update_1d_dense(&dense_h, z, H, (eskf_float_t)0.04);
            compare_handles_equivalence(&sparse_h, &dense_h, state_tol, cov_tol, "hdg1d");
        }

        /* 6. 1D Magnetometer yaw update (k=3 on attitude error) */
        if ((step % 5) == 2) {
            eskf_float_t mag_body[3];
            eskf_float_t R_nb[3][3];
            eskf_float_t meas_ned[3];
            eskf_float_t H[15];
            eskf_float_t z;
            eskf_float_t norm;
            ned_to_body(dense_h.state.q, dense_h.mag_ref, mag_body);
            mag_body[1] += (eskf_float_t)0.015;
            norm = (eskf_float_t)sqrt((double)(
                mag_body[0] * mag_body[0] + mag_body[1] * mag_body[1] + mag_body[2] * mag_body[2]
            ));
            mag_body[0] /= norm; mag_body[1] /= norm; mag_body[2] /= norm;
            ref_quat_to_rot(dense_h.state.q, R_nb);
            meas_ned[0] = R_nb[0][0] * mag_body[0] + R_nb[0][1] * mag_body[1] + R_nb[0][2] * mag_body[2];
            meas_ned[1] = R_nb[1][0] * mag_body[0] + R_nb[1][1] * mag_body[1] + R_nb[1][2] * mag_body[2];
            z = (eskf_float_t)atan2(
                sin(atan2((double)dense_h.mag_ref[1], (double)dense_h.mag_ref[0])
                    - atan2((double)meas_ned[1], (double)meas_ned[0])),
                cos(atan2((double)dense_h.mag_ref[1], (double)dense_h.mag_ref[0])
                    - atan2((double)meas_ned[1], (double)meas_ned[0]))
            );
            memset(H, 0, sizeof(H));
            H[0] = R_nb[2][0]; H[1] = R_nb[2][1]; H[2] = R_nb[2][2];
            eskf_update_mag(&sparse_h, mag_body, (eskf_float_t)0.05, &res);
            check_true(res.accepted, "sparse equivalence mag update accepted");
            ref_update_1d_dense(&dense_h, z, H, (eskf_float_t)0.05);
            compare_handles_equivalence(&sparse_h, &dense_h, state_tol, cov_tol, "mag1d");
        }

        /* 7. ZUPT (3D static constraint on dv, ungated) */
        if (step == 12) {
            eskf_float_t z[3];
            eskf_float_t H[3][15];
            eskf_float_t R[3][3];
            z[0] = -dense_h.state.v[0];
            z[1] = -dense_h.state.v[1];
            z[2] = -dense_h.state.v[2];
            memset(H, 0, sizeof(H));
            memset(R, 0, sizeof(R));
            H[0][3] = H[1][4] = H[2][5] = (eskf_float_t)1.0;
            R[0][0] = R[1][1] = R[2][2] = (eskf_float_t)0.02;
            eskf_update_static_constraint(&sparse_h, (eskf_float_t)0.02);
            ref_update_3d_dense(&dense_h, z, H, R);
            compare_handles_equivalence(&sparse_h, &dense_h, state_tol, cov_tol, "zupt3d");
        }

        /* 8. ZARU (3D gyro bias update on dgb) */
        if (step == 18) {
            eskf_float_t gmean[3];
            eskf_float_t gvar[3] = {
                (eskf_float_t)1.0e-5, (eskf_float_t)2.0e-5, (eskf_float_t)1.5e-5
            };
            eskf_float_t z[3];
            eskf_float_t H[3][15];
            eskf_float_t R[3][3];
            gmean[0] = dense_h.state.gb[0] + (eskf_float_t)0.0005;
            gmean[1] = dense_h.state.gb[1] - (eskf_float_t)0.0004;
            gmean[2] = dense_h.state.gb[2] + (eskf_float_t)0.0003;
            z[0] = gmean[0] - dense_h.state.gb[0];
            z[1] = gmean[1] - dense_h.state.gb[1];
            z[2] = gmean[2] - dense_h.state.gb[2];
            memset(H, 0, sizeof(H));
            memset(R, 0, sizeof(R));
            H[0][12] = H[1][13] = H[2][14] = (eskf_float_t)1.0;
            R[0][0] = gvar[0]; R[1][1] = gvar[1]; R[2][2] = gvar[2];
            check_true(eskf_update_zero_angular_rate(&sparse_h, gmean, gvar, &res),
                       "sparse equivalence ZARU update accepted");
            ref_update_3d_dense(&dense_h, z, H, R);
            compare_handles_equivalence(&sparse_h, &dense_h, state_tol, cov_tol, "zaru3d");
        }
    }

    /* High dynamic-range Joseph stability check (P_dd >> R_baro) */
    {
        eskf_float_t baro_h = -dense_h.state.p[2] + (eskf_float_t)0.01;
        eskf_float_t z = (-baro_h) - dense_h.state.p[2];
        eskf_float_t H[15];
        sparse_h.P[8][8] = (eskf_float_t)1.0e4;
        dense_h.P[8][8] = (eskf_float_t)1.0e4;
        memset(H, 0, sizeof(H));
        H[8] = (eskf_float_t)1.0;
        eskf_update_baro(&sparse_h, baro_h, (eskf_float_t)1.0e-4, &res);
        check_true(res.accepted, "high dynamic-range Joseph baro update accepted");
        ref_update_1d_dense(&dense_h, z, H, (eskf_float_t)1.0e-4);
        compare_handles_equivalence(&sparse_h, &dense_h, state_tol, cov_tol, "joseph_hdr");
        check_true(covariance_is_symmetric_psd(sparse_h.P),
                   "high dynamic-range sparse Joseph covariance stays PSD");
    }
    printf("  [sparse-vs-dense] max_state_err=%.3e max_cov_err=%.3e\n",
           g_sparse_max_state_err, g_sparse_max_cov_err);
}

int main(void)
{
    test_initialization();
    test_stationary_prediction();
    test_continuous_process_noise_discretization();
    test_yaw_integration();
    test_position_update_and_gate();
    test_velocity_update_and_gate();
    test_heading_measurement_models();
    test_joseph_covariance_stays_psd();
    test_navigation_reset_preserves_attitude_and_biases();
    test_static_bias_alignment();
    test_explicit_imu_bias_seed();
    test_zero_angular_rate_update();
    test_static_attitude_alignment();
    test_attitude_covariance_reset();
    test_sparse_matches_dense_reference();

    if (failures != 0) {
        fprintf(stderr, "%d ESKF assertion(s) failed\n", failures);
        return 1;
    }

    puts("ESKF tests passed");
    return 0;
}
