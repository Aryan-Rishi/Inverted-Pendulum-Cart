// Test harness for EKF + LQR + SimpleEstimator implementations.
// Compile: g++ -std=c++17 -I. test_ekf_lqr.cpp kalman.cpp pendulum_ekf_lqr.cpp -o test_ekf_lqr -lm

#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "kalman.h"
#include "simple_estimator.h"

// Same gains as inverted_pendulum_control.ino
static const float TUNED_K_LQR[12] = {
    -7.07106781e-01f, -1.47239077e+01f, -5.92821099e+01f, -1.48942602e+01f,  9.47867167e-02f,  1.83134977e-02f,
    -7.07106781e-01f, -1.47239077e+01f, -5.92821099e+01f, -1.48942602e+01f,  1.83134977e-02f,  9.47867167e-02f,
};

// LQI gains: augmented state [x, x_dot, theta, theta_dot, i1, i2, ∫x, ∫theta]
static const float TUNED_K_LQI[16] = {
    -2.40452217e+00f, -1.58301458e+01f, -6.28712763e+01f, -1.58009863e+01f,  9.53135933e-02f,  1.88403744e-02f, -2.73861279e-01f, -5.20970871e-04f,
    -2.40452217e+00f, -1.58301277e+01f, -6.28712711e+01f, -1.58009736e+01f,  1.88403744e-02f,  9.53135933e-02f, -2.73861279e-01f, -6.98120750e-04f,
};

static void print_state(const char *label, const casadi_real x[6]) {
    printf("%s: x=%.4f  x_dot=%.4f  theta=%.4f  theta_dot=%.4f  i1=%.4f  i2=%.4f\n",
           label, x[0], x[1], x[2], x[3], x[4], x[5]);
}

static void print_control(const casadi_real u[2]) {
    printf("  u = [%.4f, %.4f] V\n", u[0], u[1]);
}

// -----------------------------------------------------------------------
// Test 1: single predict step from rest
// -----------------------------------------------------------------------
static int test_predict_from_rest() {
    printf("\n=== Test 1: predict from rest ===\n");
    KalmanFilter kf(0.001);
    for (int i = 0; i < 12; i++) kf.K_lqr[i] = TUNED_K_LQR[i];

    casadi_real u[2] = {0.0, 0.0};
    print_state("before", kf.x_est);
    kf.predict(u);
    print_state("after predict", kf.x_est);

    // All states should stay ~0 with zero input and zero initial state
    for (int i = 0; i < 6; i++) {
        if (fabs(kf.x_est[i]) > 1e-6) {
            printf("  FAIL: x_est[%d] = %.6f (expected ~0)\n", i, kf.x_est[i]);
            return 1;
        }
    }
    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
// Test 2: predict + update recovers a position measurement
// -----------------------------------------------------------------------
static int test_update_with_position() {
    printf("\n=== Test 2: update converges toward measured position ===\n");
    KalmanFilter kf(0.001);
    for (int i = 0; i < 12; i++) kf.K_lqr[i] = TUNED_K_LQR[i];

    casadi_real u[2] = {0.0, 0.0};
    // Inject a small measured x position with zero theta
    casadi_real z[2] = {0.05, 0.0}; // [x, theta]

    kf.predict(u);
    kf.update(z);
    print_state("after update z=[0.05, 0.0]", kf.x_est);

    // x_est[0] should have moved toward 0.05
    if (kf.x_est[0] <= 0.0) {
        printf("  FAIL: x_est[0] = %.6f did not move toward z[0]=0.05\n", kf.x_est[0]);
        return 1;
    }
    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
// Test 3: LQR produces non-zero output for non-zero state
// -----------------------------------------------------------------------
static int test_lqr_nonzero() {
    printf("\n=== Test 3: LQR produces corrective control ===\n");
    KalmanFilter kf(0.001);
    for (int i = 0; i < 12; i++) kf.K_lqr[i] = TUNED_K_LQR[i];

    // Manually set a small lean angle (theta != 0)
    kf.x_est[2] = 0.1; // 0.1 rad lean

    casadi_real u[2] = {0.0, 0.0};
    kf.calculate_lqr(0.0, u);
    print_control(u);

    if (fabs(u[0]) < 1e-9 && fabs(u[1]) < 1e-9) {
        printf("  FAIL: LQR output is zero for non-zero theta\n");
        return 1;
    }
    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
// Test 4: LQR output is zero when state matches target
// -----------------------------------------------------------------------
static int test_lqr_at_equilibrium() {
    printf("\n=== Test 4: LQR is zero at equilibrium ===\n");
    KalmanFilter kf(0.001);
    for (int i = 0; i < 12; i++) kf.K_lqr[i] = TUNED_K_LQR[i];
    // x_est is all zeros (default), target = 0
    casadi_real u[2] = {1.0, 1.0};
    kf.calculate_lqr(0.0, u);
    print_control(u);

    if (fabs(u[0]) > 1e-9 || fabs(u[1]) > 1e-9) {
        printf("  FAIL: LQR not zero at equilibrium: u=[%.6f, %.6f]\n", u[0], u[1]);
        return 1;
    }
    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
// Test 5: closed-loop simulation – pendulum should remain bounded
// -----------------------------------------------------------------------
static int test_closed_loop_simulation() {
    printf("\n=== Test 5: closed-loop simulation (100 steps, small initial lean) ===\n");
    const double DT = 0.001;
    KalmanFilter kf(DT);
    for (int i = 0; i < 12; i++) kf.K_lqr[i] = TUNED_K_LQR[i];

    // Small initial disturbance
    kf.x_est[2] = 0.05; // 0.05 rad lean

    const double MAX_V = 10.9;
    casadi_real u_applied[2] = {0.0, 0.0};

    for (int step = 0; step < 100; step++) {
        // Sensor readings: observe current state (perfect sensor for this test)
        casadi_real z[2] = {kf.x_est[0], kf.x_est[2]};

        kf.predict(u_applied);
        kf.update(z);

        casadi_real u_new[2] = {0.0, 0.0};
        kf.calculate_lqr(0.0, u_new);

        for (int i = 0; i < 2; i++) {
            if (u_new[i] >  MAX_V) u_new[i] =  MAX_V;
            if (u_new[i] < -MAX_V) u_new[i] = -MAX_V;
        }
        u_applied[0] = u_new[0];
        u_applied[1] = u_new[1];

        if (step % 20 == 0) {
            printf("  step %3d: ", step);
            print_state("", kf.x_est);
            print_control(u_applied);
        }
    }

    // After 100ms the lean angle should have been reduced by LQR action
    double theta_final = kf.x_est[2];
    printf("  theta_final = %.6f rad (started at 0.05)\n", theta_final);
    if (fabs(theta_final) >= 0.05) {
        printf("  FAIL: theta did not decrease under closed-loop control\n");
        return 1;
    }
    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
// Test 6: LQI produces non-zero output for non-zero state
// -----------------------------------------------------------------------
static int test_lqi_nonzero() {
    printf("\n=== Test 6: LQI produces corrective control ===\n");
    KalmanFilter kf(0.001);
    for (int i = 0; i < 16; i++) kf.K_lqi[i] = TUNED_K_LQI[i];

    kf.x_est[2] = 0.1; // 0.1 rad lean
    casadi_real integral[2] = {0.0, 0.0};
    casadi_real u[2] = {0.0, 0.0};
    kf.calculate_lqi(0.0, integral, u);
    print_control(u);

    if (fabs(u[0]) < 1e-9 && fabs(u[1]) < 1e-9) {
        printf("  FAIL: LQI output is zero for non-zero theta\n");
        return 1;
    }
    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
// Test 7: LQI output is zero at equilibrium with zero integrals
// -----------------------------------------------------------------------
static int test_lqi_at_equilibrium() {
    printf("\n=== Test 7: LQI is zero at equilibrium ===\n");
    KalmanFilter kf(0.001);
    for (int i = 0; i < 16; i++) kf.K_lqi[i] = TUNED_K_LQI[i];
    // x_est all zeros, integrals zero, target = 0
    casadi_real integral[2] = {0.0, 0.0};
    casadi_real u[2] = {1.0, 1.0};
    kf.calculate_lqi(0.0, integral, u);
    print_control(u);

    if (fabs(u[0]) > 1e-9 || fabs(u[1]) > 1e-9) {
        printf("  FAIL: LQI not zero at equilibrium: u=[%.6f, %.6f]\n", u[0], u[1]);
        return 1;
    }
    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
// Test 8: LQI closed-loop simulation – integral action corrects residual lean
// -----------------------------------------------------------------------
static int test_lqi_closed_loop_simulation() {
    printf("\n=== Test 8: LQI closed-loop simulation (200 steps, small initial lean) ===\n");
    const double DT = 0.001;
    KalmanFilter kf(DT);
    for (int i = 0; i < 16; i++) kf.K_lqi[i] = TUNED_K_LQI[i];

    kf.x_est[2] = 0.05; // 0.05 rad lean
    const double MAX_V = 10.9;
    const double INTEGRAL_LIMIT_X     = 5.0;
    const double INTEGRAL_LIMIT_THETA = 2.0;

    casadi_real u_applied[2] = {0.0, 0.0};
    casadi_real integral[2]  = {0.0, 0.0};

    for (int step = 0; step < 200; step++) {
        casadi_real z[2] = {kf.x_est[0], kf.x_est[2]};
        kf.predict(u_applied);
        kf.update(z);

        integral[0] += kf.x_est[0] * DT;
        integral[1] += kf.x_est[2] * DT;
        if (integral[0] >  INTEGRAL_LIMIT_X)     integral[0] =  INTEGRAL_LIMIT_X;
        if (integral[0] < -INTEGRAL_LIMIT_X)     integral[0] = -INTEGRAL_LIMIT_X;
        if (integral[1] >  INTEGRAL_LIMIT_THETA) integral[1] =  INTEGRAL_LIMIT_THETA;
        if (integral[1] < -INTEGRAL_LIMIT_THETA) integral[1] = -INTEGRAL_LIMIT_THETA;

        casadi_real u_new[2] = {0.0, 0.0};
        kf.calculate_lqi(0.0, integral, u_new);

        for (int i = 0; i < 2; i++) {
            if (u_new[i] >  MAX_V) u_new[i] =  MAX_V;
            if (u_new[i] < -MAX_V) u_new[i] = -MAX_V;
        }
        u_applied[0] = u_new[0];
        u_applied[1] = u_new[1];

        if (step % 50 == 0) {
            printf("  step %3d: ", step);
            print_state("", kf.x_est);
            print_control(u_applied);
        }
    }

    double theta_final = kf.x_est[2];
    printf("  theta_final = %.6f rad (started at 0.05)\n", theta_final);
    if (fabs(theta_final) >= 0.05) {
        printf("  FAIL: LQI theta did not decrease under closed-loop control\n");
        return 1;
    }
    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
// Test 9: SimpleEstimator differentiator converges to correct velocity
// -----------------------------------------------------------------------
static int test_simple_estimator_ramp() {
    printf("\n=== Test 9: SimpleEstimator velocity from constant-rate ramp ===\n");
    SimpleEstimator est;
    const double DT = 0.001; // 1ms timestep
    const double RAMP_SLOPE = 0.5; // 0.5 m/s constant velocity

    // Feed 200 ramp samples: x = slope * t, theta = 0
    for (int i = 0; i < 200; i++) {
        double t = i * DT;
        casadi_real z[2] = {RAMP_SLOPE * t, 0.0};
        est.update(z, DT);
    }

    print_state("after ramp", est.x_est);

    // x_dot should have converged close to 0.5 m/s
    double x_dot_error = fabs(est.x_est[1] - RAMP_SLOPE);
    printf("  x_dot = %.4f (expected %.4f, error = %.6f)\n", est.x_est[1], RAMP_SLOPE, x_dot_error);
    if (x_dot_error > 0.01) {
        printf("  FAIL: x_dot did not converge to ramp slope\n");
        return 1;
    }

    // theta_dot should be ~0 (theta is constant 0)
    if (fabs(est.x_est[3]) > 0.01) {
        printf("  FAIL: theta_dot = %.6f (expected ~0)\n", est.x_est[3]);
        return 1;
    }

    // Motor currents should be 0
    if (fabs(est.x_est[4]) > 1e-12 || fabs(est.x_est[5]) > 1e-12) {
        printf("  FAIL: motor currents should be 0\n");
        return 1;
    }

    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
// Test 10: SimpleEstimator EMA smooths noisy velocity
// -----------------------------------------------------------------------
static int test_simple_estimator_noise_smoothing() {
    printf("\n=== Test 10: EMA filter smooths noisy position readings ===\n");
    SimpleEstimator est;
    const double DT = 0.001;
    const double TRUE_VEL = 1.0; // 1 m/s true velocity
    const double NOISE_AMP = 0.001; // ±1mm noise on position

    srand(42); // Deterministic seed

    // Collect raw derivative variance vs filtered variance
    double sum_raw_sq = 0, sum_raw = 0;
    double sum_filt_sq = 0, sum_filt = 0;
    int n_samples = 0;

    double prev_x = 0.0;

    for (int i = 0; i < 500; i++) {
        double t = i * DT;
        double noise = NOISE_AMP * (2.0 * ((double)rand() / RAND_MAX) - 1.0);
        double x_noisy = TRUE_VEL * t + noise;

        casadi_real z[2] = {x_noisy, 0.0};
        est.update(z, DT);

        if (i > 10) { // skip transient
            // Raw derivative (what we'd get without filtering)
            double raw_vel = (x_noisy - prev_x) / DT;
            double raw_err = raw_vel - TRUE_VEL;
            sum_raw_sq += raw_err * raw_err;
            sum_raw += raw_err;

            double filt_err = est.x_est[1] - TRUE_VEL;
            sum_filt_sq += filt_err * filt_err;
            sum_filt += filt_err;
            n_samples++;
        }
        prev_x = x_noisy;
    }

    double raw_var  = sum_raw_sq / n_samples - (sum_raw / n_samples) * (sum_raw / n_samples);
    double filt_var = sum_filt_sq / n_samples - (sum_filt / n_samples) * (sum_filt / n_samples);

    printf("  Raw derivative variance:      %.6f\n", raw_var);
    printf("  EMA-filtered velocity variance: %.6f\n", filt_var);
    printf("  Variance reduction ratio:      %.2fx\n", raw_var / filt_var);

    if (filt_var >= raw_var) {
        printf("  FAIL: EMA filter did not reduce velocity noise variance\n");
        return 1;
    }
    printf("  PASS\n");
    return 0;
}

// -----------------------------------------------------------------------
int main() {
    int failures = 0;
    failures += test_predict_from_rest();
    failures += test_update_with_position();
    failures += test_lqr_nonzero();
    failures += test_lqr_at_equilibrium();
    failures += test_closed_loop_simulation();
    failures += test_lqi_nonzero();
    failures += test_lqi_at_equilibrium();
    failures += test_lqi_closed_loop_simulation();
    failures += test_simple_estimator_ramp();
    failures += test_simple_estimator_noise_smoothing();

    printf("\n=== %s (%d failure(s)) ===\n", failures == 0 ? "ALL PASS" : "SOME FAILED", failures);
    return failures;
}
