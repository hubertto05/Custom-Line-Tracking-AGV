/**
 * @file kinematics.c
 */
#include "control/kinematics.h"

kin_twist_t kin_body_from_wheels(float v_left_mps, float v_right_mps, float track_m)
{
    kin_twist_t t;
    t.v_mps = 0.5f * (v_left_mps + v_right_mps);
    t.omega_rps = (v_right_mps - v_left_mps) / track_m;
    return t;
}

void kin_wheels_from_line_cmd(float v_ref_mps, float u_mps, float *v_left_mps,
                              float *v_right_mps)
{
    *v_left_mps = v_ref_mps + u_mps;
    *v_right_mps = v_ref_mps - u_mps;
}
