/**
 ******************************************************************************
 * @file           : tsk_vofa.cpp
 * @brief          : USART6 上的 VOFA 遥测任务
 ******************************************************************************
 */

#include "crt_gimbal.hpp"
#include "dvc_vofa.hpp"

extern CascadePID::PIDParam lowerPitchOuterParam;
extern CascadePID::PIDParam lowerPitchInnerParam;
extern CascadePID::PIDParam upperPitchOuterParam;
extern CascadePID::PIDParam upperPitchInnerParam;
extern CascadePID lowerPitchPID;
extern CascadePID upperPitchPID;
extern Gimbal gimbal;

static Vofa<14> vofa;

static void applyPitchPidParam(CascadePID &pid,
                               CascadePID::PIDParam &outerParam,
                               CascadePID::PIDParam &innerParam)
{
    UBaseType_t irqState = taskENTER_CRITICAL_FROM_ISR();
    pid.getOuterLoop().pidSetParam(outerParam);
    pid.getInnerLoop().pidSetParam(innerParam);
    pid.cascadeClear();
    taskEXIT_CRITICAL_FROM_ISR(irqState);
}

static void registerParameterListeners()
{
    static bool isRegistered = false;
    if (isRegistered) {
        return;
    }

    vofa.AddParameterListener("lower_pitch_outer_kp", [](fp32 *newValue) {
        lowerPitchOuterParam.Kp = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });
    vofa.AddParameterListener("lower_pitch_outer_ki", [](fp32 *newValue) {
        lowerPitchOuterParam.Ki = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });
    vofa.AddParameterListener("lower_pitch_outer_kd", [](fp32 *newValue) {
        lowerPitchOuterParam.Kd = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });
    vofa.AddParameterListener("lower_pitch_outer_out_limit", [](fp32 *newValue) {
        lowerPitchOuterParam.outputLimit = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });
    vofa.AddParameterListener("lower_pitch_outer_iout_limit", [](fp32 *newValue) {
        lowerPitchOuterParam.intergralLimit = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });

    vofa.AddParameterListener("lower_pitch_inner_kp", [](fp32 *newValue) {
        lowerPitchInnerParam.Kp = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });
    vofa.AddParameterListener("lower_pitch_inner_ki", [](fp32 *newValue) {
        lowerPitchInnerParam.Ki = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });
    vofa.AddParameterListener("lower_pitch_inner_kd", [](fp32 *newValue) {
        lowerPitchInnerParam.Kd = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });
    vofa.AddParameterListener("lower_pitch_inner_out_limit", [](fp32 *newValue) {
        lowerPitchInnerParam.outputLimit = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });
    vofa.AddParameterListener("lower_pitch_inner_iout_limit", [](fp32 *newValue) {
        lowerPitchInnerParam.intergralLimit = *newValue;
        applyPitchPidParam(lowerPitchPID, lowerPitchOuterParam, lowerPitchInnerParam);
    });

    vofa.AddParameterListener("upper_pitch_outer_kp", [](fp32 *newValue) {
        upperPitchOuterParam.Kp = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });
    vofa.AddParameterListener("upper_pitch_outer_ki", [](fp32 *newValue) {
        upperPitchOuterParam.Ki = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });
    vofa.AddParameterListener("upper_pitch_outer_kd", [](fp32 *newValue) {
        upperPitchOuterParam.Kd = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });
    vofa.AddParameterListener("upper_pitch_outer_out_limit", [](fp32 *newValue) {
        upperPitchOuterParam.outputLimit = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });
    vofa.AddParameterListener("upper_pitch_outer_iout_limit", [](fp32 *newValue) {
        upperPitchOuterParam.intergralLimit = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });

    vofa.AddParameterListener("upper_pitch_inner_kp", [](fp32 *newValue) {
        upperPitchInnerParam.Kp = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });
    vofa.AddParameterListener("upper_pitch_inner_ki", [](fp32 *newValue) {
        upperPitchInnerParam.Ki = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });
    vofa.AddParameterListener("upper_pitch_inner_kd", [](fp32 *newValue) {
        upperPitchInnerParam.Kd = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });
    vofa.AddParameterListener("upper_pitch_inner_out_limit", [](fp32 *newValue) {
        upperPitchInnerParam.outputLimit = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });
    vofa.AddParameterListener("upper_pitch_inner_iout_limit", [](fp32 *newValue) {
        upperPitchInnerParam.intergralLimit = *newValue;
        applyPitchPidParam(upperPitchPID, upperPitchOuterParam, upperPitchInnerParam);
    });

    isRegistered = true;
}

static void writeGimbalWaveData()
{
    // 重力标定通道。CH0..CH9 保持此前拟合数据的通道布局；
    // CH10 和 CH11 用于明确筛选模式与展开就绪状态。
    // CH0：下 Pitch 电机角度，rad，[0, 2PI)
    // CH1：上 Pitch 电机角度，rad，[0, 2PI)
    // CH2：IMU Pitch，rad
    // CH3：上 Pitch PID 内环输出（施加输出极性前），N.m
    // CH4：下 Pitch PID 内环输出（施加输出极性前），N.m
    // CH5：标定后的 Gyro Y，rad/s
    // CH6：下 Pitch 电机角速度，rad/s
    // CH7：上 Pitch 电机角速度，rad/s
    // CH8：IMU Pitch 目标角度，rad
    // CH9：下 Pitch 关节目标角度，rad
    // CH10：云台模式（0 无力，1 折叠，2 展开）
    // CH11：展开就绪标志（0/1）
    // CH12：IMU Yaw，rad
    // CH13：IMU Roll，rad
    vofa.writeData(gimbal.m_lowerPitchMotor->getCurrentAngle());
    vofa.writeData(gimbal.m_upperPitchMotor->getCurrentAngle());
    vofa.writeData(gimbal.m_eulerAngle.y);
    vofa.writeData(upperPitchPID.getInnerLoop().pidGetData().output);
    vofa.writeData(lowerPitchPID.getInnerLoop().pidGetData().output);
    vofa.writeData(gimbal.m_imu->getGyro().y);
    vofa.writeData(gimbal.m_lowerPitchMotor->getCurrentAngularVelocity());
    vofa.writeData(gimbal.m_upperPitchMotor->getCurrentAngularVelocity());
    vofa.writeData(gimbal.m_pitchTargetAngle);
    vofa.writeData(gimbal.m_lowerPitchJointTargetAngle);
    vofa.writeData(static_cast<fp32>(gimbal.m_gimbalMode));
    vofa.writeData(gimbal.m_isDeployPitchReady ? 1.0f : 0.0f);
    vofa.writeData(gimbal.m_eulerAngle.z);
    vofa.writeData(gimbal.m_eulerAngle.x);
}

extern "C" void vofa_task(void *argument)
{
    TickType_t taskLastWakeTime = xTaskGetTickCount();

    vofa.Init();
    registerParameterListeners();

    while (1) {
        writeGimbalWaveData();
        vofa.sendFrame();
        vTaskDelayUntil(&taskLastWakeTime, pdMS_TO_TICKS(10));
    }
}
