/**
 ******************************************************************************
 * @file           : crt_gimbal.hpp
 * @brief          : 折叠云台测试台控制器
 ******************************************************************************
 */

#pragma once

#include "GSRL.hpp"
#include "para_gimbal.hpp"

class Gimbal
{
public:
    using Vector3f = GSRLMath::Vector3f;

    struct ImuControlConfig {
        bool enableTemperatureControl = false;
        fp32 targetTemperature        = 0.0f;
    };

    enum GimbalMode : uint8_t {
        GIMBAL_NO_FORCE = 0,
        FOLD_CONTROL,
        DEPLOY_CONTROL,
    };

    enum FeederMode : uint8_t {
        FEEDER_IDLE = 0,
        FEEDER_CONTINUOUS,
        FEEDER_SINGLE_RUNNING,
        FEEDER_SINGLE_SETTLE,
        FEEDER_JAM_REVERSE,
        FEEDER_FAULT,
    };

    enum FeederResumeMode : uint8_t {
        FEEDER_RESUME_NONE = 0,
        FEEDER_RESUME_CONTINUOUS,
        FEEDER_RESUME_SINGLE,
    };

    MotorDM4310 *m_lowerPitchMotor;
    MotorDM4310 *m_upperPitchMotor;
    MotorM3508 *m_leftFrictionMotor;
    MotorM3508 *m_rightFrictionMotor;
    MotorDM2325 *m_feederMotor;

    BMI088 *m_imu;
    Vector3f m_eulerAngle;
    ImuControlConfig m_imuControlConfig;

    GimbalMode m_gimbalMode;
    GimbalMode m_lastGimbalMode;
    fp32 m_lowerPitchJointTargetAngle;
    fp32 m_upperPitchJointTargetAngle;
    fp32 m_pitchTargetAngle;
    fp32 m_upperPitchGravityTorque;
    fp32 m_lowerPitchGravityTorque;
    fp32 m_upperPitchDynamicTorque;
    fp32 m_lowerPitchCouplingTorque;
    bool m_frictionState;
    bool m_feederState;
    bool m_isDeployPitchReady;
    bool m_isFoldLowerReady;
    bool m_isLowerPitchZeroCommandSent = false;
    bool m_isUpperPitchZeroCommandSent = false;
    bool m_motorDisconnectFaultLatched = false;
    DR16RemoteControl m_remoteControl;
    bool m_isInitComplete;
    FeederMode m_feederMode             = FEEDER_IDLE;
    FeederResumeMode m_feederResumeMode = FEEDER_RESUME_NONE;
    fp32 m_feederOutputPosition         = 0.0f;
    fp32 m_feederTargetPosition         = 0.0f;
    fp32 m_feederOriginalSingleTarget   = 0.0f;
    fp32 m_feederCascadeTargetVelocity  = 0.0f;
    uint8_t m_feederRecoveryCount       = 0U;
    bool m_feederFaultLatched           = false;
    bool m_feederWheelArmed             = false;

    static constexpr uint32_t m_usbTxBufSize = 32U;
    uint8_t m_usbTxBuf[m_usbTxBufSize]       = {};
    uint8_t m_usbTxSOF                       = 0x3A;
    uint8_t m_usbTxEOF                       = 0xAA;
    uint8_t m_frictionFeederControlData[8]   = {};
    uint8_t m_lastDjiCan200TxStatus          = 0xFFU;
    uint8_t m_lastDjiCan1ffTxStatus          = 0xFFU;
    uint32_t m_lastDjiTxStdId                = 0U;
    uint32_t m_lastDjiCanTxFreeLevelBefore   = 0U;
    uint32_t m_lastDjiCanTxFreeLevelAfter    = 0U;
    uint32_t m_lastDjiCanError               = 0U;
    uint8_t m_lastLowerDmTxStatus            = 0xFFU;
    uint8_t m_lastUpperDmTxStatus            = 0xFFU;
    uint8_t m_lastFeederDmTxStatus           = 0xFFU;
    uint8_t m_canTxFailureStreak             = 0U;
    uint8_t m_canTxRecoverySuccessStreak     = 0U;
    bool m_isCanHealthy                      = false;
    bool m_canFaultLatched                   = false;
    uint32_t m_canRxFramesPerSecond          = 0U;
    uint32_t m_canTxFramesPerSecond          = 0U;
    uint32_t m_canEstimatedLoadPermille      = 0U;
    uint32_t m_canRxFifoFullCount            = 0U;
    uint32_t m_canRxFifoOverrunCount         = 0U;
    uint32_t m_canRxFifoPeakFillLevel        = 0U;
    uint32_t m_canTxMailboxFullCount         = 0U;
    uint8_t m_canTransmitErrorCounter        = 0U;
    uint8_t m_canReceiveErrorCounter         = 0U;
    bool m_isCanLoadHigh                     = false;

public:
    Gimbal(MotorDM4310 *lowerPitchMotor,
           MotorDM4310 *upperPitchMotor,
           MotorM3508 *leftFrictionMotor,
           MotorM3508 *rightFrictionMotor,
           MotorDM2325 *feederMotor,
           BMI088 *imu,
           ImuControlConfig imuControlConfig);

    void init();
    void controlLoop();
    void imuLoop();
    void receiveGimbalMotorDataFromISR(const can_rx_message_t *rxMessage);
    void receiveRemoteControlDataFromISR(const uint8_t *rxData);
    uint8_t sendUsbData();

private:
    void modeSelect();
    void calibrationSwitchControl();
    void handleModeTransition();
    void targetOrientationPlan();
    void pitchControl();
    void planLowerPitchJointTarget(fp32 lowerFinalAngle);
    fp32 rampJointTarget(fp32 currentTarget, fp32 finalTarget) const;
    bool isLowerPitchReached(fp32 targetAngle) const;
    bool isDeployReached() const;
    void updatePitchGravityCompensation();
    void jointAngleControl(MotorDM4310 *motor,
                           fp32 targetAngle,
                           fp32 outputPolarity,
                           fp32 gravityTorque);
    void imuPitchControl();
    void frictionControl();
    void feederControl(bool feederSafetyReady);
    void updateFeederSingleTrigger(bool feederSafetyReady);
    void enterFeederIdle(bool clearFault = false);
    void enterFeederContinuous();
    void enterFeederSingle();
    void enterFeederJamReverse(FeederResumeMode resumeMode);
    void enterFeederFault();
    void runFeederCascade(fp32 targetPosition);
    bool updateFeederJamDetector(fp32 requestedVelocity);
    bool feederPositionSettled(fp32 targetPosition, fp32 positionTolerance, fp32 speedTolerance) const;
    void resetFeederJamWindow();
    fp32 feederOutputPosition() const;
    void transmitGimbalMotorData();
    void mergeDjiMotorControlData(MotorGM6020 *motor);
    void applyMotorDisconnectSafety();
    void forceCanSafeState();
    void latchCanFault();
    void updateCanTxHealth(bool txCycleSucceeded);
    void updateCanLoadMonitor();

    inline void setPitchAngle(const fp32 &targetAngle);
    inline fp32 feederTargetAngularVelocity() const;

    bool m_feederContinuousRequested  = false;
    bool m_feederSingleRequested      = false;
    bool m_feederEntryHold            = false;
    uint32_t m_feederStateStartMs     = 0U;
    uint32_t m_feederSettleStartMs    = 0U;
    uint32_t m_feederSingleStartMs    = 0U;
    uint32_t m_feederLastSingleMs     = 0U;
    uint32_t m_feederWheelCenterMs    = 0U;
    uint32_t m_feederJamWindowMs      = 0U;
    fp32 m_feederJamWindowPosition    = 0.0f;
    fp32 m_feederHealthyStartPosition = 0.0f;
    bool m_lowerPitchZeroCommandPending = false;
    bool m_upperPitchZeroCommandPending = false;
    uint32_t m_upperPitchZeroStableStartMs = 0U;
};
