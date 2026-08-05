// ==========================================
// ekf generated defines
// ==========================================
#define EKF_STATE_DIM 3
#define EKF_MEASURE_DIM 5
#define EKF_CONTROL_DIM 2
#define EKF_WHEEL_BASE 0.30f
#define EKF_K_R 1.0f
#define EKF_K_L 1.0f
#define EKF_TAU_R 0.15f
#define EKF_TAU_L 0.15f
#define EKF_IMU_RX 0.1f
#define EKF_IMU_RY 0.1f
// ==========================================
// end ekf generated defines
// ==========================================

#ifndef TINYEKF_H
#define TINYEKF_H

#include <array>
#include <cstdint>

// **********************************
// *       Class of TinyEKF         *
// **********************************

/**
 * Q (process noise) and R (measurement noise) are tuning, not filter state:
 * they only ever change when the operator edits settings.conf and reboots.
 * Keeping them `const`, set once from the constructor, lets predict()/
 * update() prove to the optimizer (-O3 -funroll-loops) that these matrices
 * cannot be aliased/mutated between iterations, which is what actually
 * unlocks loop unrolling for the matrix multiplications below — a mutable
 * member reloaded every iteration defeats that. x (state) and P (covariance)
 * remain mutable: they are the live filter output and change on every
 * predict()/update() call.
 */
class TinyEKF {
public:
    using StateMat = std::array<std::array<float, EKF_STATE_DIM>, EKF_STATE_DIM>;
    using MeasureMat = std::array<std::array<float, EKF_MEASURE_DIM>, EKF_MEASURE_DIM>;

    TinyEKF(const float x0[EKF_STATE_DIM],
            const float P0[EKF_STATE_DIM][EKF_STATE_DIM],
            const StateMat& Q_init,
            const MeasureMat& R_init)
        : Q(Q_init), R(R_init) {
        for (uint8_t i = 0; i < EKF_STATE_DIM; i++) {
            x[i] = x0[i];
            for (uint8_t j = 0; j < EKF_STATE_DIM; j++) {
                P[i][j] = P0[i][j];
            }
        }
    }

    void predict(const float u[EKF_CONTROL_DIM]);
    void update(const float z[EKF_MEASURE_DIM], const float u[EKF_CONTROL_DIM]);
    float get_state(uint8_t index) const { return x[index]; }
private:
    float x[EKF_STATE_DIM];
    float P[EKF_STATE_DIM][EKF_STATE_DIM];
    const StateMat Q;
    const MeasureMat R;
};

#endif // TINYEKF_H