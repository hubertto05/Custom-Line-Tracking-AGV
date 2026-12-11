/**
 * @file kinematics.h
 * @brief Differential-drive kinematics and odometry helpers.
 */
#ifndef KINEMATICS_H
#define KINEMATICS_H

typedef struct {
    float v_mps;     /**< forward speed of the axle centre */
    float omega_rps; /**< yaw rate, + = counter-clockwise (left) */
} kin_twist_t;

/** v = (vL + vR)/2, omega = (vR - vL)/b. */
kin_twist_t kin_body_from_wheels(float v_left_mps, float v_right_mps, float track_m);

/** vL = v_ref + u, vR = v_ref - u (context section 6). */
void kin_wheels_from_line_cmd(float v_ref_mps, float u_mps, float *v_left_mps,
                              float *v_right_mps);

#endif /* KINEMATICS_H */
