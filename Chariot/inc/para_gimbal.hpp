/**
 ******************************************************************************
 * @file           : para_gimbal.hpp
 * @brief          : Foldable gimbal test-bench parameters
 ******************************************************************************
 */

#pragma once

#include "math_const.h"

/******************************************************************************
 *                            Motor IDs
 ******************************************************************************/
#define LOWER_PITCH_DM4310_CAN_ID    1U
#define LOWER_PITCH_DM4310_MASTER_ID 4U
#define UPPER_PITCH_DM4310_CAN_ID    2U
#define UPPER_PITCH_DM4310_MASTER_ID 5U

// The two M3508 IDs were not specified with the hardware note. Keep them
// centralized so the bench can be corrected without touching control logic.
#define LEFT_FRICTION_M3508_ID  1U
#define RIGHT_FRICTION_M3508_ID 2U
#define FEEDER_DM2325_CAN_ID    3U
#define FEEDER_DM2325_MASTER_ID 6U

/******************************************************************************
 *                            Motor buses
 ******************************************************************************/
#define PITCH_DM4310_CAN_HANDLE   hcan1
#define FRICTION_M3508_CAN_HANDLE hcan1
#define FEEDER_DM2325_CAN_HANDLE  hcan1

/******************************************************************************
 *                            Foldable pitch model
 ******************************************************************************/
#define LOWER_PITCH_OUTPUT_POLARITY     1.0f
#define UPPER_PITCH_OUTPUT_POLARITY     1.0f
#define UPPER_PITCH_IMU_OUTPUT_POLARITY (-UPPER_PITCH_OUTPUT_POLARITY)

// Gravity-compensation model identified from the five lower-joint-angle CSV
// measurements on 2026-07-28. The fitted direction/hysteresis term is
// intentionally excluded: these coefficients describe the d = 0 gravity
// midline in the final DM4310 torque-command sign convention.
#define PITCH_GRAVITY_COMPENSATION_ENABLED 1U
#define PITCH_GRAVITY_MODEL_PITCH_MIN      -0.5131f
#define PITCH_GRAVITY_MODEL_PITCH_MAX      0.5164f
#define PITCH_GRAVITY_MODEL_LOWER_MIN      -0.9699f
#define PITCH_GRAVITY_MODEL_LOWER_MAX      0.0000f

#define UPPER_GRAVITY_COS_PITCH_COEFF      -0.782976f
#define UPPER_GRAVITY_SIN_PITCH_COEFF      -0.060342f

#define LOWER_GRAVITY_COS_LOWER_COEFF      0.562788f
#define LOWER_GRAVITY_SIN_LOWER_COEFF      -3.286997f
#define LOWER_GRAVITY_COS_PITCH_COEFF      -0.894850f
#define LOWER_GRAVITY_SIN_PITCH_COEFF      -0.048572f

// Both pitch DM4310 instances are configured with TMAX = 10 N.m.
#define PITCH_DM4310_TORQUE_COMMAND_LIMIT 10.0f

// Compensate the reaction torque applied to the lower arm by the upper Pitch
// motor's dynamic PID command. The upper gravity term is intentionally
// excluded because it is already represented by the identified gravity model.
#define PITCH_DYNAMIC_COUPLING_COMPENSATION_ENABLED 1U
#define LOWER_UPPER_DYNAMIC_COUPLING_GAIN           +0.05f

// Fill these lower-joint angles after mechanical calibration. Unit: rad.
#define LOWER_PITCH_FOLDED_ANGLE    5.110f
#define UPPER_PITCH_FOLDED_ANGLE    1.100f
#define LOWER_PITCH_DEPLOYED_ANGLE  0.000f
#define FOLD_JOINT_RAMP_SPEED       2.0f
#define FOLD_JOINT_ANGLE_TOLERANCE  0.1f
#define PITCH_LEVEL_ANGLE_TOLERANCE 0.05f

#define PITCH_TARGET_UPPER_LIMIT    0.6f
#define PITCH_TARGET_LOWER_LIMIT    -0.6f

/******************************************************************************
 *                            PID parameters
 ******************************************************************************/
#define LOWER_PITCH_OUTER_KP                24.0f
#define LOWER_PITCH_OUTER_KI                0.3f
#define LOWER_PITCH_OUTER_KD                0.0f
#define LOWER_PITCH_OUTER_OUT_LIMIT         5.5f
#define LOWER_PITCH_OUTER_IOUT_LIMIT        1.0f
#define LOWER_PITCH_INNER_KP                0.8f
#define LOWER_PITCH_INNER_KI                0.0f
#define LOWER_PITCH_INNER_KD                0.5f
#define LOWER_PITCH_INNER_OUT_LIMIT         5.5f
#define LOWER_PITCH_INNER_IOUT_LIMIT        0.5f
#define LOWER_PITCH_INNER_LOWPASS_FILTER    0.8f

#define UPPER_PITCH_OUTER_KP                24.0f
#define UPPER_PITCH_OUTER_KI                0.2f
#define UPPER_PITCH_OUTER_KD                3.0f
#define UPPER_PITCH_OUTER_OUT_LIMIT         5.5f // 5.5
#define UPPER_PITCH_OUTER_IOUT_LIMIT        1.0f
#define UPPER_PITCH_INNER_KP                0.70f
#define UPPER_PITCH_INNER_KI                0.00f
#define UPPER_PITCH_INNER_KD                0.1f
#define UPPER_PITCH_INNER_OUT_LIMIT         5.5f
#define UPPER_PITCH_INNER_IOUT_LIMIT        0.6f
#define UPPER_PITCH_INNER_LOWPASS_FILTER    0.95f

#define FRICTION_KP                         380.0f
#define FRICTION_KI                         0.0f
#define FRICTION_KD                         0.0f
#define FRICTION_OUT_LIMIT                  15000.0f
#define FRICTION_IOUT_LIMIT                 2000.0f
#define FRICTION_TARGET_ANGULAR_VELOCITY    640.0f

#define FEEDER_KP                           50.0f
#define FEEDER_KI                           0.2f
#define FEEDER_KD                           0.0f
#define FEEDER_OUT_LIMIT                    8.0f
#define FEEDER_IOUT_LIMIT                   0.8f
#define FEEDER_DM2325_GEARBOX_RATIO         25.0f
#define FEEDER_BULLET_SLOT_COUNT            8.0f
#define FEEDER_BULLET_FREQ_HZ               28.0f
#define FEEDER_ACTUAL_BULLET_FREQ_LPF_ALPHA 0.10f
#define FEEDER_TARGET_DIRECTION             -1.0f

// Feeder single-shot / anti-jam cascade PID. Position and velocity use the
// feeder output shaft units: rad and rad/s. The inner-loop output is DM2325
// torque command. Keep its limits within the DM2325 TMAX used at construction.
#define FEEDER_POSITION_OUTER_KP          20.0f
#define FEEDER_POSITION_OUTER_KI          1.0f
#define FEEDER_POSITION_OUTER_KD          1.0f
#define FEEDER_POSITION_OUTER_OUT_LIMIT   8.0f
#define FEEDER_POSITION_OUTER_IOUT_LIMIT  2.0f
#define FEEDER_POSITION_INNER_KP          0.3f
#define FEEDER_POSITION_INNER_KI          0.0f
#define FEEDER_POSITION_INNER_KD          0.0f
#define FEEDER_POSITION_INNER_OUT_LIMIT   5.0f
#define FEEDER_POSITION_INNER_IOUT_LIMIT  0.2f

#define FEEDER_SINGLE_POSITION_TOLERANCE  0.035f
#define FEEDER_SINGLE_SETTLE_SPEED        0.8f
#define FEEDER_SINGLE_SETTLE_TIME_MS      60U
#define FEEDER_SINGLE_TIMEOUT_MS          4000U

#define FEEDER_WHEEL_TRIGGER_DIRECTION    1.0f
#define FEEDER_WHEEL_TRIGGER_THRESHOLD    0.55f
#define FEEDER_WHEEL_CENTER_THRESHOLD     0.12f
#define FEEDER_WHEEL_REARM_TIME_MS        100U
#define FEEDER_SINGLE_MIN_INTERVAL_MS     120U

#define FEEDER_JAM_DETECTION_ENABLED      0U // Temporary bench-test switch: 0 disables jam detection/reverse.
#define FEEDER_JAM_DETECT_TIME_MS         180U
#define FEEDER_JAM_MIN_PROGRESS           0.025f
#define FEEDER_JAM_ENABLE_SPEED           1.0f
#define FEEDER_UNJAM_SLOT_FRACTION        0.5f
#define FEEDER_UNJAM_POSITION_TOLERANCE   0.035f
#define FEEDER_UNJAM_SETTLE_SPEED         0.8f
#define FEEDER_UNJAM_TIMEOUT_MS           700U
#define FEEDER_MAX_AUTO_RECOVERY_COUNT    3U
#define FEEDER_CONTINUOUS_HEALTH_DISTANCE (2.0f * MATH_PI)

#define CAN_TX_FAILURE_LATCH_COUNT        3U
#define CAN_TX_RECOVERY_SUCCESS_COUNT     10U
#define CAN_BUS_BITRATE                   1000000U
#define CAN_STD_DATA_FRAME_WORST_BITS     135U
#define CAN_LOAD_WARNING_PERMILLE         750U

/******************************************************************************
 *                            IMU parameters
 ******************************************************************************/
#define AHRS_AUTO_FREQ              0.0f
#define EKF_QUAT_PROCESS_NOISE      10.0f
#define EKF_BIAS_PROCESS_NOISE      0.0001f
#define EKF_MEAS_NOISE              2.5e5f
#define EKF_LAMBDA                  0.9999f
#define EKF_ACCEL_LPF_TIME_CONSTANT 0.010f
#define EKF_ENABLE_CHI_SQUARE       true
#define EKF_CHI_SQUARE_THRESHOLD    4.0e-8f
#define EKF_TASK_PERIOD_MS          5U

// First C-board BMI088 calibration at 42 degC.
#define GYRO_OFFSET_X             -0.002845f
#define GYRO_OFFSET_Y             0.003159f
#define GYRO_OFFSET_Z             0.004362f
#define ACCEL_OFFSET_X            0.0f
#define ACCEL_OFFSET_Y            0.0f
#define ACCEL_OFFSET_Z            0.0f
#define MAG_OFFSET_X              0.0f
#define MAG_OFFSET_Y              0.0f
#define MAG_OFFSET_Z              0.0f
#define INSTALL_SPIN_MATRIX       GSRLMath::Matrix33f((fp32[3][3]){{0, -1, 0}, {-1, 0, 0}, {0, 0, -1}})

#define IMU_TEMP_CTRL_ENABLE      1
#define IMU_TEMP_CTRL_TARGET_TEMP 42.0f
#define IMU_TEMP_CTRL_KP          6.0f
#define IMU_TEMP_CTRL_KI          0.0003f
#define IMU_TEMP_CTRL_KD          0.0f
#define IMU_TEMP_CTRL_OUT_LIMIT   100.0f
#define IMU_TEMP_CTRL_IOUT_LIMIT  40.0f

/******************************************************************************
 *                            Remote control
 ******************************************************************************/
#define DT7_STICK_DEAD_ZONE         0.01f
#define DT7_STICK_PITCH_SENSITIVITY 0.006f
