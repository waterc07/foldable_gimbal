/**
 ******************************************************************************
 * @file           : para_gimbal.hpp
 * @brief          : 折叠云台测试台参数
 ******************************************************************************
 */

#pragma once

#include "math_const.h"

/******************************************************************************
 *                            电机 ID
 ******************************************************************************/
#define LOWER_PITCH_DM4310_CAN_ID    1U
#define LOWER_PITCH_DM4310_MASTER_ID 4U
#define UPPER_PITCH_DM4310_CAN_ID    2U
#define UPPER_PITCH_DM4310_MASTER_ID 5U

// 硬件说明中未指定两个 M3508 的 ID，因此将其集中定义，
// 便于在不修改控制逻辑的情况下校正测试台配置。
#define LEFT_FRICTION_M3508_ID  1U
#define RIGHT_FRICTION_M3508_ID 2U
#define FEEDER_DM2325_CAN_ID    3U
#define FEEDER_DM2325_MASTER_ID 6U

/******************************************************************************
 *                            电机总线
 ******************************************************************************/
#define PITCH_DM4310_CAN_HANDLE   hcan1
#define FRICTION_M3508_CAN_HANDLE hcan1
#define FEEDER_DM2325_CAN_HANDLE  hcan1

/******************************************************************************
 *                            折叠 Pitch 模型
 ******************************************************************************/
// 测试台方向检查：下 Pitch 从折叠姿态向展开零位运动时反馈增大，
// 因此编码器环输出极性保持为正。
#define LOWER_PITCH_OUTPUT_POLARITY     1.0f
#define UPPER_PITCH_OUTPUT_POLARITY     1.0f
#define UPPER_PITCH_IMU_OUTPUT_POLARITY (-UPPER_PITCH_OUTPUT_POLARITY)

// 重力补偿模型由 2026-07-28 采集的五组下关节角度 CSV 数据辨识得到。
// 拟合中的方向/迟滞项被有意排除：这些系数描述的是最终 DM4310
// 力矩指令符号约定下 d = 0 的重力中线。
#define PITCH_GRAVITY_COMPENSATION_ENABLED 0U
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

// 两个 Pitch DM4310 均配置为 TMAX = 10 N.m。
#define PITCH_DM4310_TORQUE_COMMAND_LIMIT 10.0f

// 补偿上 Pitch 电机动态 PID 指令施加到下臂的反作用力矩。
// 上 Pitch 重力项被有意排除，因为它已包含在辨识出的重力模型中。
#define PITCH_DYNAMIC_COUPLING_COMPENSATION_ENABLED 0U
#define LOWER_UPPER_DYNAMIC_COUPLING_GAIN           +0.05f

// 机械标定后填写这些下关节角度，单位：rad。
#define LOWER_PITCH_FOLDED_ANGLE    5.170f
#define UPPER_PITCH_FOLDED_ANGLE    1.200f
#define LOWER_PITCH_DEPLOYED_ANGLE  0.000f
#define FOLD_JOINT_RAMP_SPEED       2.0f
#define FOLD_JOINT_ANGLE_TOLERANCE  0.1f
#define PITCH_LEVEL_ANGLE_TOLERANCE 0.05f

// 展开状态下，上 Pitch 在 DM4310 原生编码器坐标中的机械限位。
// 抬头运动会使有符号编码器角度减小，并跨越 0/2PI。
#define UPPER_PITCH_NOSE_UP_ENCODER_LIMIT   5.720f
#define UPPER_PITCH_NOSE_DOWN_ENCODER_LIMIT 0.570f

// 标定拨杆操作顺序：
// 1. 将左拨杆从中位拨到上位，设置下 DM4310 零点。
// 2. 保持上位；当 IMU Pitch 和 Gyro Y 在配置的稳定时间内持续处于
//    以下阈值范围时，设置上 DM4310 零点。
#define CALIBRATION_IMU_PITCH_ZERO_TOLERANCE 0.005f
#define CALIBRATION_GYRO_Y_STABLE_THRESHOLD  0.02f
#define CALIBRATION_IMU_ZERO_SETTLE_TIME_MS  500U

/******************************************************************************
 *                            PID 参数
 ******************************************************************************/
// 仅用于标定的参数，取自 2201b84^，即启用当前重力补偿模型前的最后版本。
/*
#define LOWER_PITCH_OUTER_KP                42.0f
#define LOWER_PITCH_OUTER_KI                0.5f
#define LOWER_PITCH_OUTER_KD                0.0f
#define LOWER_PITCH_OUTER_OUT_LIMIT         11.0f
#define LOWER_PITCH_OUTER_IOUT_LIMIT        1.0f
#define LOWER_PITCH_INNER_KP                0.85f
#define LOWER_PITCH_INNER_KI                0.0f
#define LOWER_PITCH_INNER_KD                0.08f
#define LOWER_PITCH_INNER_OUT_LIMIT         10.0f
#define LOWER_PITCH_INNER_IOUT_LIMIT        0.5f
#define LOWER_PITCH_INNER_LOWPASS_FILTER    0.9f

#define UPPER_PITCH_OUTER_KP                40.0f
#define UPPER_PITCH_OUTER_KI                1.2f
#define UPPER_PITCH_OUTER_KD                80.0f
#define UPPER_PITCH_OUTER_OUT_LIMIT         10.0f
#define UPPER_PITCH_OUTER_IOUT_LIMIT        0.5f
#define UPPER_PITCH_INNER_KP                0.80f
#define UPPER_PITCH_INNER_KI                0.00f
#define UPPER_PITCH_INNER_KD                0.05f
#define UPPER_PITCH_INNER_OUT_LIMIT         10.0f
#define UPPER_PITCH_INNER_IOUT_LIMIT        0.5f
#define UPPER_PITCH_INNER_LOWPASS_FILTER    0.9f
*/

#define LOWER_PITCH_OUTER_KP                20.0f
#define LOWER_PITCH_OUTER_KI                0.0f
#define LOWER_PITCH_OUTER_KD                0.0f
#define LOWER_PITCH_OUTER_OUT_LIMIT         11.0f
#define LOWER_PITCH_OUTER_IOUT_LIMIT        1.0f
#define LOWER_PITCH_INNER_KP                0.40f
#define LOWER_PITCH_INNER_KI                0.0f
#define LOWER_PITCH_INNER_KD                0.0f
#define LOWER_PITCH_INNER_OUT_LIMIT         10.0f
#define LOWER_PITCH_INNER_IOUT_LIMIT        0.5f
#define LOWER_PITCH_INNER_LOWPASS_FILTER    0.9f

#define UPPER_PITCH_OUTER_KP                40.0f
#define UPPER_PITCH_OUTER_KI                0.8f
#define UPPER_PITCH_OUTER_KD                0.0f
#define UPPER_PITCH_OUTER_OUT_LIMIT         10.0f
#define UPPER_PITCH_OUTER_IOUT_LIMIT        0.5f
#define UPPER_PITCH_INNER_KP                0.60f
#define UPPER_PITCH_INNER_KI                0.00f
#define UPPER_PITCH_INNER_KD                0.05f
#define UPPER_PITCH_INNER_OUT_LIMIT         10.0f
#define UPPER_PITCH_INNER_IOUT_LIMIT        0.5f
#define UPPER_PITCH_INNER_LOWPASS_FILTER    0.9f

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

// 拨弹单发/防堵转串级 PID。位置和速度采用拨弹输出轴单位：rad 和 rad/s。
// 内环输出为 DM2325 力矩指令，其限幅应保持在构造时使用的 DM2325 TMAX 内。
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

#define FEEDER_JAM_DETECTION_ENABLED      0U // 临时测试台开关：0 表示禁用堵转检测/反转。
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
 *                            IMU 参数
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

// 第一次 C 板 BMI088 标定温度为 42 摄氏度。零偏采用修正后的机体坐标轴表示，
// 必须与 INSTALL_SPIN_MATRIX 同步旋转。
#define GYRO_OFFSET_X             0.003159f
#define GYRO_OFFSET_Y             0.002845f
#define GYRO_OFFSET_Z             0.004362f
#define ACCEL_OFFSET_X            0.0f
#define ACCEL_OFFSET_Y            0.0f
#define ACCEL_OFFSET_Z            0.0f
#define MAG_OFFSET_X              0.0f
#define MAG_OFFSET_Y              0.0f
#define MAG_OFFSET_Z              0.0f
#define INSTALL_SPIN_MATRIX       GSRLMath::Matrix33f((fp32[3][3]){{-1, 0, 0}, {0, 1, 0}, {0, 0, -1}})

#define IMU_TEMP_CTRL_ENABLE      1
#define IMU_TEMP_CTRL_TARGET_TEMP 42.0f
#define IMU_TEMP_CTRL_KP          6.0f
#define IMU_TEMP_CTRL_KI          0.0003f
#define IMU_TEMP_CTRL_KD          0.0f
#define IMU_TEMP_CTRL_OUT_LIMIT   100.0f
#define IMU_TEMP_CTRL_IOUT_LIMIT  40.0f

/******************************************************************************
 *                            遥控器
 ******************************************************************************/
#define DT7_STICK_DEAD_ZONE         0.01f
#define DT7_STICK_PITCH_SENSITIVITY 0.006f
