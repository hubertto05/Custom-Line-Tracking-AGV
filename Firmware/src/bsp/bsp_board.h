/**
 * @file bsp_board.h
 * @brief Board KietPCB: the ONE place that maps the schematic names MOTOR1 /
 *        MOTOR2 to the robot sides.
 *
 *   MOTOR1 = driver U2, connector J3, PWM PB4/PB5 (TIM3 CH1/CH2),
 *            encoder PA8/PA9 (TIM1)
 *   MOTOR2 = driver U4, connector J4, PWM PB0/PB1 (TIM3 CH3/CH4),
 *            encoder PB6/PB7 (TIM4)
 * On this board the motor and its encoder share the connector, so one switch
 * moves both. Rotation direction is a separate matter (motor_sign_*,
 * enc_sign_* parameters).
 */
#ifndef BSP_BOARD_H
#define BSP_BOARD_H

/** 1: MOTOR1 (J3) drives the LEFT wheel, MOTOR2 (J4) the RIGHT wheel.
 *  0: swapped.  [ASSUMED] owner accepted the default, check with MOTOR_TEST L. */
#define BOARD_MOTOR1_IS_LEFT 1

#endif /* BSP_BOARD_H */
