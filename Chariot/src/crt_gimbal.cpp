/**
 ******************************************************************************
 * @file           : crt_gimbal.cpp
 * @brief          : Foldable gimbal test-bench control
 ******************************************************************************
 */

#include "crt_gimbal.hpp"

#include "drv_can.h"
#include "drv_misc.h"
#include "drv_uart.h"
#include "task.h"
#include "tsk_isr.hpp"
#include "usbd_cdc_if.h"
#include <math.h>
#include <string.h>

extern CascadePID::PIDParam lowerPitchOuterParam;
extern CascadePID::PIDParam lowerPitchInnerParam;
extern CascadePID::PIDParam upperPitchOuterParam;
extern CascadePID::PIDParam upperPitchInnerParam;
extern CascadePID lowerPitchPID;
extern CascadePID upperPitchPID;
extern SimplePID feederPID;
extern CascadePID feederPositionPID;
extern fp32 feederBulletFrequencyHz;

static bool hasElapsed(uint32_t now, uint32_t start, uint32_t duration)
{
    return static_cast<uint32_t>(now - start) >= duration;
}

static fp32 clampValue(fp32 value, fp32 minimum, fp32 maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static void applyPitchPidProfile()
{
    taskENTER_CRITICAL();
    lowerPitchPID.getOuterLoop().pidSetParam(lowerPitchOuterParam);
    lowerPitchPID.getInnerLoop().pidSetParam(lowerPitchInnerParam);
    lowerPitchPID.cascadeClear();
    upperPitchPID.getOuterLoop().pidSetParam(upperPitchOuterParam);
    upperPitchPID.getInnerLoop().pidSetParam(upperPitchInnerParam);
    upperPitchPID.cascadeClear();
    taskEXIT_CRITICAL();
}

Gimbal::Gimbal(MotorDM4310 *lowerPitchMotor,
               MotorDM4310 *upperPitchMotor,
               MotorM3508 *leftFrictionMotor,
               MotorM3508 *rightFrictionMotor,
               MotorDM2325 *feederMotor,
               BMI088 *imu,
               ImuControlConfig imuControlConfig)
    : m_lowerPitchMotor(lowerPitchMotor),
      m_upperPitchMotor(upperPitchMotor),
      m_leftFrictionMotor(leftFrictionMotor),
      m_rightFrictionMotor(rightFrictionMotor),
      m_feederMotor(feederMotor),
      m_imu(imu),
      m_imuControlConfig(imuControlConfig),
      m_gimbalMode(GIMBAL_NO_FORCE),
      m_lastGimbalMode(GIMBAL_NO_FORCE),
      m_lowerPitchJointTargetAngle(0.0f),
      m_upperPitchJointTargetAngle(0.0f),
      m_pitchTargetAngle(0.0f),
      m_upperPitchGravityTorque(0.0f),
      m_lowerPitchGravityTorque(0.0f),
      m_upperPitchDynamicTorque(0.0f),
      m_lowerPitchCouplingTorque(0.0f),
      m_frictionState(false),
      m_feederState(false),
      m_isDeployPitchReady(false),
      m_isFoldLowerReady(false),
      m_remoteControl(DT7_STICK_DEAD_ZONE),
      m_isInitComplete(false)
{
}

void Gimbal::init()
{
    DWT_Init();
    m_isCanHealthy    = CAN_Init(&hcan1, can1RxCallback) == HAL_OK;
    m_canFaultLatched = !m_isCanHealthy;
    UART_Init(&huart3, dr16RxCallback, 36);
    m_imu->init();
    m_isInitComplete = true;
}

void Gimbal::controlLoop()
{
    if (!m_isInitComplete) return;

    m_isCanHealthy = CAN_Service(&FRICTION_M3508_CAN_HANDLE) == HAL_OK;
    if (!m_isCanHealthy) latchCanFault();
    updateCanLoadMonitor();

    modeSelect();
    applyMotorDisconnectSafety();
    if (m_canFaultLatched) forceCanSafeState();
    handleModeTransition();
    targetOrientationPlan();
    pitchControl();
    frictionControl();
    transmitGimbalMotorData();
}

uint8_t Gimbal::sendUsbData()
{
    uint32_t txbufIndex      = 0U;
    m_usbTxBuf[txbufIndex++] = m_usbTxSOF;

    const float pitchTarget = m_pitchTargetAngle;
    memcpy(m_usbTxBuf + txbufIndex, &pitchTarget, sizeof(float));
    txbufIndex += sizeof(float);

    const float pitchAngle = m_eulerAngle.y;
    memcpy(m_usbTxBuf + txbufIndex, &pitchAngle, sizeof(float));
    txbufIndex += sizeof(float);

    const float lowerAngle = m_lowerPitchMotor->getCurrentAngle();
    memcpy(m_usbTxBuf + txbufIndex, &lowerAngle, sizeof(float));
    txbufIndex += sizeof(float);

    const float upperAngle = m_upperPitchMotor->getCurrentAngle();
    memcpy(m_usbTxBuf + txbufIndex, &upperAngle, sizeof(float));
    txbufIndex += sizeof(float);

    m_usbTxBuf[txbufIndex++] = static_cast<uint8_t>(m_gimbalMode);
    m_usbTxBuf[txbufIndex++] = m_frictionState ? 1U : 0U;
    m_usbTxBuf[txbufIndex++] = m_feederState ? 1U : 0U;
    m_usbTxBuf[txbufIndex++] = m_usbTxEOF;

    return CDC_Transmit_FS(m_usbTxBuf, static_cast<uint16_t>(txbufIndex));
}

void Gimbal::imuLoop()
{
    if (!m_isInitComplete) return;

    m_eulerAngle = m_imu->solveAttitude();
    if (m_imuControlConfig.enableTemperatureControl) {
        m_imu->temperatureControl(m_imuControlConfig.targetTemperature);
    }
}

void Gimbal::receiveGimbalMotorDataFromISR(const can_rx_message_t *rxMessage)
{
    if (m_lowerPitchMotor->decodeCanRxMessageFromISR(rxMessage)) return;
    if (m_upperPitchMotor->decodeCanRxMessageFromISR(rxMessage)) return;
    if (m_leftFrictionMotor->decodeCanRxMessageFromISR(rxMessage)) return;
    if (m_rightFrictionMotor->decodeCanRxMessageFromISR(rxMessage)) return;
    if (m_feederMotor->decodeCanRxMessageFromISR(rxMessage)) return;
}

void Gimbal::receiveRemoteControlDataFromISR(const uint8_t *rxData)
{
    m_remoteControl.receiveRxDataFromISR(rxData);
}

void Gimbal::modeSelect()
{
    m_remoteControl.updateEvent();
    if (!m_remoteControl.isConnected()) {
        m_gimbalMode                = GIMBAL_NO_FORCE;
        m_frictionState             = false;
        m_feederState               = false;
        m_feederContinuousRequested = false;
        return;
    }

    RemoteControl::SwitchStatus3Pos rightSwitchStatus = m_remoteControl.getRightSwitchStatus();
    switch (rightSwitchStatus) {
        case RemoteControl::SwitchStatus3Pos::SWITCH_DOWN:
            m_gimbalMode                = GIMBAL_NO_FORCE;
            m_frictionState             = false;
            m_feederState               = false;
            m_feederContinuousRequested = false;
            return;

        case RemoteControl::SwitchStatus3Pos::SWITCH_MIDDLE:
            m_gimbalMode                = FOLD_CONTROL;
            m_frictionState             = false;
            m_feederState               = false;
            m_feederContinuousRequested = false;
            return;

        case RemoteControl::SwitchStatus3Pos::SWITCH_UP:
            m_gimbalMode = DEPLOY_CONTROL;
            break;

        default:
            m_gimbalMode                = GIMBAL_NO_FORCE;
            m_frictionState             = false;
            m_feederState               = false;
            m_feederContinuousRequested = false;
            return;
    }

    // Do not allow the operator to pre-arm the shooter while the gimbal is
    // still moving toward the fully deployed pose. A fresh command is required
    // after the deploy interlock has released.
    if (!m_isDeployPitchReady) {
        m_frictionState             = false;
        m_feederState               = false;
        m_feederContinuousRequested = false;
        return;
    }

    if (m_remoteControl.getLeftSwitchEvent() ==
        RemoteControl::SwitchEvent3Pos::SWITCH_TOGGLE_MIDDLE_UP) {
        m_frictionState = !m_frictionState;
        if (!m_frictionState) {
            enterFeederIdle(true);
            m_feederWheelArmed = false;
        }
    }

    m_feederContinuousRequested = m_frictionState &&
                                  m_remoteControl.getLeftSwitchStatus() == RemoteControl::SwitchStatus3Pos::SWITCH_DOWN;
}

void Gimbal::handleModeTransition()
{
    if (m_gimbalMode == m_lastGimbalMode) {
        return;
    }

    applyPitchPidProfile();

    m_lowerPitchJointTargetAngle = m_lowerPitchMotor->getCurrentAngle();
    m_upperPitchJointTargetAngle = m_upperPitchMotor->getCurrentAngle();
    m_isDeployPitchReady         = false;
    m_isFoldLowerReady           = false;
    m_upperPitchDynamicTorque    = 0.0f;
    m_lowerPitchCouplingTorque   = 0.0f;
    enterFeederIdle(true);
    m_feederWheelArmed = false;

    if (m_gimbalMode == FOLD_CONTROL || m_gimbalMode == DEPLOY_CONTROL) {
        setPitchAngle(0.0f);
    } else {
        m_pitchTargetAngle = m_eulerAngle.y;
    }

    m_lastGimbalMode = m_gimbalMode;
}

void Gimbal::targetOrientationPlan()
{
    if (m_gimbalMode != DEPLOY_CONTROL || !m_isDeployPitchReady) {
        return;
    }

    fp32 pitchIncrement = m_remoteControl.getRightStickY() * DT7_STICK_PITCH_SENSITIVITY;
    setPitchAngle(m_pitchTargetAngle + pitchIncrement);
}

void Gimbal::pitchControl()
{
    switch (m_gimbalMode) {
        case GIMBAL_NO_FORCE:
            m_pitchTargetAngle           = m_eulerAngle.y;
            m_lowerPitchJointTargetAngle = m_lowerPitchMotor->getCurrentAngle();
            m_upperPitchJointTargetAngle = m_upperPitchMotor->getCurrentAngle();
            m_isDeployPitchReady         = false;
            m_isFoldLowerReady           = false;
            m_upperPitchGravityTorque    = 0.0f;
            m_lowerPitchGravityTorque    = 0.0f;
            m_upperPitchDynamicTorque    = 0.0f;
            m_lowerPitchCouplingTorque   = 0.0f;
            m_lowerPitchMotor->openloopControl(0.0f);
            m_upperPitchMotor->openloopControl(0.0f);
            break;

        case FOLD_CONTROL:
            m_isDeployPitchReady       = false;
            m_lowerPitchCouplingTorque = 0.0f;
            setPitchAngle(0.0f);
            updatePitchGravityCompensation();
            planLowerPitchJointTarget(LOWER_PITCH_FOLDED_ANGLE);
            jointAngleControl(m_lowerPitchMotor,
                              m_lowerPitchJointTargetAngle,
                              LOWER_PITCH_OUTPUT_POLARITY,
                              m_lowerPitchGravityTorque);
            if (!m_isFoldLowerReady && isLowerPitchReached(LOWER_PITCH_FOLDED_ANGLE)) {
                m_isFoldLowerReady           = true;
                m_upperPitchJointTargetAngle = m_upperPitchMotor->getCurrentAngle();
                upperPitchPID.cascadeClear();
            }
            if (m_isFoldLowerReady) {
                m_upperPitchDynamicTorque = 0.0f;
                m_upperPitchJointTargetAngle =
                    rampJointTarget(m_upperPitchJointTargetAngle, UPPER_PITCH_FOLDED_ANGLE);
                jointAngleControl(m_upperPitchMotor,
                                  m_upperPitchJointTargetAngle,
                                  UPPER_PITCH_OUTPUT_POLARITY,
                                  m_upperPitchGravityTorque);
            } else {
                m_upperPitchJointTargetAngle = m_upperPitchMotor->getCurrentAngle();
                imuPitchControl();
            }
            break;

        case DEPLOY_CONTROL:
            m_isFoldLowerReady = false;
            updatePitchGravityCompensation();
#if PITCH_DYNAMIC_COUPLING_COMPENSATION_ENABLED
            m_lowerPitchCouplingTorque =
                m_isDeployPitchReady
                    ? LOWER_UPPER_DYNAMIC_COUPLING_GAIN * m_upperPitchDynamicTorque
                    : 0.0f;
#else
            m_lowerPitchCouplingTorque = 0.0f;
#endif
            planLowerPitchJointTarget(LOWER_PITCH_DEPLOYED_ANGLE);
            jointAngleControl(m_lowerPitchMotor,
                              m_lowerPitchJointTargetAngle,
                              LOWER_PITCH_OUTPUT_POLARITY,
                              m_lowerPitchGravityTorque + m_lowerPitchCouplingTorque);
            if (!m_isDeployPitchReady) {
                setPitchAngle(0.0f);
                m_isDeployPitchReady = isDeployReached();
            }
            imuPitchControl();
            break;

        default:
            break;
    }
}

void Gimbal::planLowerPitchJointTarget(fp32 lowerFinalAngle)
{
    m_lowerPitchJointTargetAngle = rampJointTarget(m_lowerPitchJointTargetAngle, lowerFinalAngle);
}

fp32 Gimbal::rampJointTarget(fp32 currentTarget, fp32 finalTarget) const
{
    const fp32 maxStep = FOLD_JOINT_RAMP_SPEED * 0.001f;
    if (maxStep <= 0.0f) {
        return finalTarget;
    }

    const fp32 delta = GSRLMath::normalizeDeltaAngle(finalTarget - currentTarget);
    if (fabsf(delta) <= maxStep) {
        return finalTarget;
    }

    return currentTarget + (delta > 0.0f ? maxStep : -maxStep);
}

bool Gimbal::isDeployReached() const
{
    return isLowerPitchReached(LOWER_PITCH_DEPLOYED_ANGLE) &&
           fabsf(m_eulerAngle.y) < PITCH_LEVEL_ANGLE_TOLERANCE;
}

bool Gimbal::isLowerPitchReached(fp32 targetAngle) const
{
    const fp32 lowerError =
        GSRLMath::normalizeDeltaAngle(m_lowerPitchMotor->getCurrentAngle() - targetAngle);
    return fabsf(lowerError) < FOLD_JOINT_ANGLE_TOLERANCE;
}

void Gimbal::updatePitchGravityCompensation()
{
#if PITCH_GRAVITY_COMPENSATION_ENABLED
    const fp32 pitchAngle = clampValue(m_eulerAngle.y,
                                       PITCH_GRAVITY_MODEL_PITCH_MIN,
                                       PITCH_GRAVITY_MODEL_PITCH_MAX);
    const fp32 lowerAngle = clampValue(
        GSRLMath::normalizeDeltaAngle(m_lowerPitchMotor->getCurrentAngle()),
        PITCH_GRAVITY_MODEL_LOWER_MIN,
        PITCH_GRAVITY_MODEL_LOWER_MAX);

    m_upperPitchGravityTorque = UPPER_GRAVITY_COS_PITCH_COEFF * cosf(pitchAngle) +
                                UPPER_GRAVITY_SIN_PITCH_COEFF * sinf(pitchAngle);
    m_lowerPitchGravityTorque = LOWER_GRAVITY_COS_LOWER_COEFF * cosf(lowerAngle) +
                                LOWER_GRAVITY_SIN_LOWER_COEFF * sinf(lowerAngle) +
                                LOWER_GRAVITY_COS_PITCH_COEFF * cosf(pitchAngle) +
                                LOWER_GRAVITY_SIN_PITCH_COEFF * sinf(pitchAngle);
#else
    m_upperPitchGravityTorque = 0.0f;
    m_lowerPitchGravityTorque = 0.0f;
#endif
}

void Gimbal::jointAngleControl(MotorDM4310 *motor,
                               fp32 targetAngle,
                               fp32 outputPolarity,
                               fp32 gravityTorque)
{
    fp32 fdbData[2] = {
        GSRLMath::normalizeDeltaAngle(motor->getCurrentAngle() - targetAngle),
        motor->getCurrentAngularVelocity()};

    const fp32 output = motor->externalClosedloopControl(0.0f, fdbData, 2);
    const fp32 torqueCommand =
        clampValue(output * outputPolarity + gravityTorque,
                   -PITCH_DM4310_TORQUE_COMMAND_LIMIT,
                   PITCH_DM4310_TORQUE_COMMAND_LIMIT);
    motor->openloopControl(torqueCommand);
}

void Gimbal::imuPitchControl()
{
    fp32 fdbData[2] = {
        GSRLMath::normalizeDeltaAngle(m_eulerAngle.y - m_pitchTargetAngle),
        m_imu->getGyro().y};

    const fp32 upperOutput    = m_upperPitchMotor->externalClosedloopControl(0.0f, fdbData, 2);
    m_upperPitchDynamicTorque = upperOutput * UPPER_PITCH_IMU_OUTPUT_POLARITY;
    const fp32 torqueCommand =
        clampValue(m_upperPitchDynamicTorque + m_upperPitchGravityTorque,
                   -PITCH_DM4310_TORQUE_COMMAND_LIMIT,
                   PITCH_DM4310_TORQUE_COMMAND_LIMIT);
    m_upperPitchMotor->openloopControl(torqueCommand);
}

void Gimbal::frictionControl()
{
    const bool frictionMotorsConnected = m_leftFrictionMotor->isMotorConected() &&
                                         m_rightFrictionMotor->isMotorConected();
    if (m_gimbalMode != DEPLOY_CONTROL || !m_isDeployPitchReady || !m_frictionState ||
        !frictionMotorsConnected) {
        m_leftFrictionMotor->openloopControl(0.0f);
        m_rightFrictionMotor->openloopControl(0.0f);
        feederControl(false);
        if (!frictionMotorsConnected) m_frictionState = false;
        return;
    }

    m_leftFrictionMotor->angularVelocityClosedloopControl(-FRICTION_TARGET_ANGULAR_VELOCITY);
    m_rightFrictionMotor->angularVelocityClosedloopControl(FRICTION_TARGET_ANGULAR_VELOCITY);

    feederControl(m_feederMotor->isMotorConected());
}

void Gimbal::feederControl(bool feederSafetyReady)
{
    const uint32_t now     = HAL_GetTick();
    m_feederOutputPosition = feederOutputPosition();
    updateFeederSingleTrigger(feederSafetyReady);

    if (!feederSafetyReady) {
        m_feederMotor->openloopControl(0.0f);
        feederPID.pidClear();
        feederPositionPID.cascadeClear();
        m_feederSingleRequested = false;
        m_feederState           = false;
        resetFeederJamWindow();
        if (!m_feederFaultLatched) m_feederMode = FEEDER_IDLE;
        return;
    }

    if (m_feederFaultLatched || m_feederMode == FEEDER_FAULT) {
        m_feederMotor->openloopControl(0.0f);
        m_feederState = false;
        return;
    }

    if (m_feederMode == FEEDER_SINGLE_RUNNING || m_feederMode == FEEDER_SINGLE_SETTLE) {
        if (m_feederContinuousRequested) enterFeederContinuous();
    } else if (m_feederMode == FEEDER_IDLE) {
        if (m_feederContinuousRequested) {
            enterFeederContinuous();
        } else if (m_feederSingleRequested) {
            enterFeederSingle();
        }
    } else if (m_feederMode == FEEDER_JAM_REVERSE) {
        if (m_feederResumeMode == FEEDER_RESUME_CONTINUOUS && !m_feederContinuousRequested) {
            enterFeederIdle();
        } else if (m_feederResumeMode == FEEDER_RESUME_SINGLE && m_feederContinuousRequested) {
            m_feederResumeMode = FEEDER_RESUME_CONTINUOUS;
        }
    }
    m_feederSingleRequested = false;

    if (m_feederEntryHold) {
        m_feederEntryHold = false;
        m_feederMotor->openloopControl(0.0f);
        m_feederState = m_feederMode != FEEDER_IDLE;
        return;
    }

    switch (m_feederMode) {
        case FEEDER_IDLE:
            m_feederMotor->openloopControl(0.0f);
            m_feederState = false;
            break;

        case FEEDER_CONTINUOUS:
            if (!m_feederContinuousRequested) {
                enterFeederIdle();
                m_feederMotor->openloopControl(0.0f);
                break;
            }
            m_feederMotor->angularVelocityClosedloopControl(feederTargetAngularVelocity());
            m_feederState = true;
            if (fabsf(m_feederOutputPosition - m_feederHealthyStartPosition) >= FEEDER_CONTINUOUS_HEALTH_DISTANCE) {
                m_feederRecoveryCount        = 0U;
                m_feederHealthyStartPosition = m_feederOutputPosition;
            }
            if (updateFeederJamDetector(feederTargetAngularVelocity())) {
                enterFeederJamReverse(FEEDER_RESUME_CONTINUOUS);
            }
            break;

        case FEEDER_SINGLE_RUNNING: {
            if (hasElapsed(now, m_feederSingleStartMs, FEEDER_SINGLE_TIMEOUT_MS)) {
                enterFeederFault();
                break;
            }
            runFeederCascade(m_feederOriginalSingleTarget);
            m_feederState            = true;
            const fp32 positionError = m_feederOriginalSingleTarget - m_feederOutputPosition;
            if (feederPositionSettled(m_feederOriginalSingleTarget,
                                      FEEDER_SINGLE_POSITION_TOLERANCE,
                                      FEEDER_SINGLE_SETTLE_SPEED)) {
                m_feederMode          = FEEDER_SINGLE_SETTLE;
                m_feederSettleStartMs = now;
                resetFeederJamWindow();
            } else if (fabsf(positionError) > FEEDER_SINGLE_POSITION_TOLERANCE &&
                       updateFeederJamDetector(m_feederCascadeTargetVelocity)) {
                enterFeederJamReverse(FEEDER_RESUME_SINGLE);
            }
        } break;

        case FEEDER_SINGLE_SETTLE:
            if (hasElapsed(now, m_feederSingleStartMs, FEEDER_SINGLE_TIMEOUT_MS)) {
                enterFeederFault();
                break;
            }
            runFeederCascade(m_feederOriginalSingleTarget);
            m_feederState = true;
            if (!feederPositionSettled(m_feederOriginalSingleTarget,
                                       FEEDER_SINGLE_POSITION_TOLERANCE,
                                       FEEDER_SINGLE_SETTLE_SPEED)) {
                m_feederMode = FEEDER_SINGLE_RUNNING;
                resetFeederJamWindow();
            } else if (hasElapsed(now, m_feederSettleStartMs, FEEDER_SINGLE_SETTLE_TIME_MS)) {
                enterFeederIdle();
            }
            break;

        case FEEDER_JAM_REVERSE:
            if (hasElapsed(now, m_feederStateStartMs, FEEDER_UNJAM_TIMEOUT_MS)) {
                enterFeederFault();
                break;
            }
            runFeederCascade(m_feederTargetPosition);
            m_feederState = true;
            if (feederPositionSettled(m_feederTargetPosition,
                                      FEEDER_UNJAM_POSITION_TOLERANCE,
                                      FEEDER_UNJAM_SETTLE_SPEED)) {
                if (m_feederSettleStartMs == 0U) m_feederSettleStartMs = now;
                if (hasElapsed(now, m_feederSettleStartMs, FEEDER_SINGLE_SETTLE_TIME_MS)) {
                    const FeederResumeMode resumeMode = m_feederResumeMode;
                    feederPositionPID.cascadeClear();
                    resetFeederJamWindow();
                    if (resumeMode == FEEDER_RESUME_CONTINUOUS && m_feederContinuousRequested) {
                        enterFeederContinuous();
                    } else if (resumeMode == FEEDER_RESUME_SINGLE) {
                        m_feederMode           = FEEDER_SINGLE_RUNNING;
                        m_feederTargetPosition = m_feederOriginalSingleTarget;
                        m_feederResumeMode     = FEEDER_RESUME_NONE;
                        m_feederEntryHold      = true;
                    } else {
                        enterFeederIdle();
                    }
                }
            } else {
                m_feederSettleStartMs = 0U;
                if (updateFeederJamDetector(m_feederCascadeTargetVelocity)) enterFeederFault();
            }
            break;

        case FEEDER_FAULT:
        default:
            m_feederMotor->openloopControl(0.0f);
            m_feederState = false;
            break;
    }
}

void Gimbal::updateFeederSingleTrigger(bool feederSafetyReady)
{
    const uint32_t now       = HAL_GetTick();
    const fp32 wheel         = m_remoteControl.getScrollWheel();
    const fp32 directedWheel = wheel * FEEDER_WHEEL_TRIGGER_DIRECTION;

    if (!feederSafetyReady || m_feederFaultLatched) {
        m_feederWheelArmed    = false;
        m_feederWheelCenterMs = 0U;
        return;
    }

    if (fabsf(wheel) <= FEEDER_WHEEL_CENTER_THRESHOLD) {
        if (m_feederWheelCenterMs == 0U) m_feederWheelCenterMs = now;
        if (hasElapsed(now, m_feederWheelCenterMs, FEEDER_WHEEL_REARM_TIME_MS)) {
            m_feederWheelArmed = true;
        }
    } else {
        m_feederWheelCenterMs = 0U;
    }

    if (m_feederWheelArmed && directedWheel >= FEEDER_WHEEL_TRIGGER_THRESHOLD) {
        m_feederWheelArmed    = false;
        m_feederWheelCenterMs = 0U;
        if (m_feederMode == FEEDER_IDLE && !m_feederContinuousRequested &&
            hasElapsed(now, m_feederLastSingleMs, FEEDER_SINGLE_MIN_INTERVAL_MS)) {
            m_feederSingleRequested = true;
            m_feederLastSingleMs    = now;
        }
    }
}

void Gimbal::enterFeederIdle(bool clearFault)
{
    feederPID.pidClear();
    feederPositionPID.cascadeClear();
    m_feederMotor->openloopControl(0.0f);
    m_feederMode                  = FEEDER_IDLE;
    m_feederResumeMode            = FEEDER_RESUME_NONE;
    m_feederState                 = false;
    m_feederEntryHold             = false;
    m_feederRecoveryCount         = 0U;
    m_feederCascadeTargetVelocity = 0.0f;
    if (clearFault) m_feederFaultLatched = false;
    resetFeederJamWindow();
}

void Gimbal::enterFeederContinuous()
{
    feederPositionPID.cascadeClear();
    feederPID.pidClear();
    m_feederMode                 = FEEDER_CONTINUOUS;
    m_feederResumeMode           = FEEDER_RESUME_NONE;
    m_feederHealthyStartPosition = m_feederOutputPosition;
    m_feederEntryHold            = true;
    resetFeederJamWindow();
}

void Gimbal::enterFeederSingle()
{
    feederPID.pidClear();
    feederPositionPID.cascadeClear();
    const uint32_t now           = HAL_GetTick();
    const fp32 slotAngle         = 2.0f * MATH_PI / FEEDER_BULLET_SLOT_COUNT;
    m_feederOriginalSingleTarget = m_feederOutputPosition + FEEDER_TARGET_DIRECTION * slotAngle;
    m_feederTargetPosition       = m_feederOriginalSingleTarget;
    m_feederMode                 = FEEDER_SINGLE_RUNNING;
    m_feederResumeMode           = FEEDER_RESUME_NONE;
    m_feederSingleStartMs        = now;
    m_feederRecoveryCount        = 0U;
    m_feederEntryHold            = true;
    resetFeederJamWindow();
}

void Gimbal::enterFeederJamReverse(FeederResumeMode resumeMode)
{
    if (m_feederRecoveryCount >= FEEDER_MAX_AUTO_RECOVERY_COUNT) {
        enterFeederFault();
        return;
    }
    ++m_feederRecoveryCount;
    feederPID.pidClear();
    feederPositionPID.cascadeClear();
    m_feederMotor->openloopControl(0.0f);
    const fp32 reverseAngle = FEEDER_UNJAM_SLOT_FRACTION * 2.0f * MATH_PI / FEEDER_BULLET_SLOT_COUNT;
    m_feederTargetPosition  = m_feederOutputPosition - FEEDER_TARGET_DIRECTION * reverseAngle;
    m_feederMode            = FEEDER_JAM_REVERSE;
    m_feederResumeMode      = resumeMode;
    m_feederStateStartMs    = HAL_GetTick();
    m_feederSettleStartMs   = 0U;
    m_feederEntryHold       = true;
    resetFeederJamWindow();
}

void Gimbal::enterFeederFault()
{
    feederPID.pidClear();
    feederPositionPID.cascadeClear();
    m_feederMotor->openloopControl(0.0f);
    m_feederMode         = FEEDER_FAULT;
    m_feederResumeMode   = FEEDER_RESUME_NONE;
    m_feederFaultLatched = true;
    m_feederState        = false;
    m_feederEntryHold    = false;
    resetFeederJamWindow();
}

void Gimbal::runFeederCascade(fp32 targetPosition)
{
    const fp32 feedback[2]        = {m_feederOutputPosition, m_feederMotor->getCurrentAngularVelocity()};
    const fp32 output             = feederPositionPID.controllerCalculate(targetPosition, feedback, 2U);
    m_feederCascadeTargetVelocity = feederPositionPID.getOuterLoop().pidGetData().output;
    m_feederMotor->openloopControl(output);
}

bool Gimbal::updateFeederJamDetector(fp32 requestedVelocity)
{
#if !FEEDER_JAM_DETECTION_ENABLED
    (void)requestedVelocity;
    resetFeederJamWindow();
    return false;
#else
    if (fabsf(requestedVelocity) < FEEDER_JAM_ENABLE_SPEED) {
        resetFeederJamWindow();
        return false;
    }

    const uint32_t now = HAL_GetTick();
    if (m_feederJamWindowMs == 0U) {
        m_feederJamWindowMs       = now;
        m_feederJamWindowPosition = m_feederOutputPosition;
        return false;
    }

    if (fabsf(m_feederOutputPosition - m_feederJamWindowPosition) >= FEEDER_JAM_MIN_PROGRESS) {
        m_feederJamWindowMs       = now;
        m_feederJamWindowPosition = m_feederOutputPosition;
        return false;
    }
    return hasElapsed(now, m_feederJamWindowMs, FEEDER_JAM_DETECT_TIME_MS);
#endif
}

bool Gimbal::feederPositionSettled(fp32 targetPosition, fp32 positionTolerance, fp32 speedTolerance) const
{
    return fabsf(targetPosition - m_feederOutputPosition) <= positionTolerance &&
           fabsf(m_feederMotor->getCurrentAngularVelocity()) <= speedTolerance;
}

void Gimbal::resetFeederJamWindow()
{
    m_feederJamWindowMs       = 0U;
    m_feederJamWindowPosition = m_feederOutputPosition;
}

fp32 Gimbal::feederOutputPosition() const
{
    // Bench-verified firmware feedback is motor-side position. Convert it to
    // feeder output-shaft position with the DM-S2325 reduction ratio.
    return m_feederMotor->getCurrentRevolutions() * 2.0f * MATH_PI / FEEDER_DM2325_GEARBOX_RATIO;
}

void Gimbal::transmitGimbalMotorData()
{
    static bool transmitUpperPitchThisCycle = false;

    // DM2325 has a shorter CAN command timeout than the pitch motors. Send its
    // MIT frame every 1 ms so it does not repeatedly fall back to COMMUNICATION_LOST.
    const HAL_StatusTypeDef feederDmStatus = CAN_Send_Data(
        &FEEDER_DM2325_CAN_HANDLE,
        const_cast<CAN_TxHeaderTypeDef *>(m_feederMotor->getMotorControlHeader()),
        const_cast<uint8_t *>(m_feederMotor->getMotorControlData()));
    m_lastFeederDmTxStatus = static_cast<uint8_t>(feederDmStatus);

    memset(m_frictionFeederControlData, 0, sizeof(m_frictionFeederControlData));
    mergeDjiMotorControlData(m_leftFrictionMotor);
    mergeDjiMotorControlData(m_rightFrictionMotor);

    m_lastDjiCanTxFreeLevelBefore       = HAL_CAN_GetTxMailboxesFreeLevel(&FRICTION_M3508_CAN_HANDLE);
    const HAL_StatusTypeDef djiTxStatus = CAN_Send_Data(&FRICTION_M3508_CAN_HANDLE,
                                                        const_cast<CAN_TxHeaderTypeDef *>(m_leftFrictionMotor->getMotorControlHeader()),
                                                        m_frictionFeederControlData);
    m_lastDjiCanTxFreeLevelAfter        = HAL_CAN_GetTxMailboxesFreeLevel(&FRICTION_M3508_CAN_HANDLE);
    m_lastDjiTxStdId                    = m_leftFrictionMotor->getMotorControlMessageID();
    m_lastDjiCan200TxStatus             = static_cast<uint8_t>(djiTxStatus);
    m_lastDjiCan1ffTxStatus             = 0xFEU;

    MotorDM4310 *pitchMotor             = transmitUpperPitchThisCycle ? m_upperPitchMotor : m_lowerPitchMotor;
    uint8_t *pitchTxStatus              = transmitUpperPitchThisCycle ? &m_lastUpperDmTxStatus : &m_lastLowerDmTxStatus;
    const HAL_StatusTypeDef pitchStatus = CAN_Send_Data(
        &PITCH_DM4310_CAN_HANDLE,
        const_cast<CAN_TxHeaderTypeDef *>(pitchMotor->getMotorControlHeader()),
        const_cast<uint8_t *>(pitchMotor->getMotorControlData()));
    *pitchTxStatus              = static_cast<uint8_t>(pitchStatus);
    transmitUpperPitchThisCycle = !transmitUpperPitchThisCycle;
    m_lastDjiCanError           = HAL_CAN_GetError(&FRICTION_M3508_CAN_HANDLE);
    updateCanTxHealth(feederDmStatus == HAL_OK && djiTxStatus == HAL_OK && pitchStatus == HAL_OK);
}

void Gimbal::mergeDjiMotorControlData(MotorGM6020 *motor)
{
    const uint8_t *motorData = motor->getMotorControlData();
    if (motor->getMotorControlMessageID() != m_leftFrictionMotor->getMotorControlMessageID()) return;

    const uint8_t motorId = motor->getDjiMotorID();
    if (motorId < 1U || motorId > 4U) return;

    const uint8_t offset                    = static_cast<uint8_t>((motorId - 1U) * 2U);
    m_frictionFeederControlData[offset]     = motorData[offset];
    m_frictionFeederControlData[offset + 1] = motorData[offset + 1];
}

void Gimbal::applyMotorDisconnectSafety()
{
    bool motorDisconnected = false;

    if (!m_lowerPitchMotor->isMotorConected()) {
        m_lowerPitchMotor->openloopControl(0.0f);
        motorDisconnected = true;
    }
    if (!m_upperPitchMotor->isMotorConected()) {
        m_upperPitchMotor->openloopControl(0.0f);
        motorDisconnected = true;
    }
    if (!m_leftFrictionMotor->isMotorConected()) {
        m_leftFrictionMotor->openloopControl(0.0f);
        motorDisconnected = true;
    }
    if (!m_rightFrictionMotor->isMotorConected()) {
        m_rightFrictionMotor->openloopControl(0.0f);
        motorDisconnected = true;
    }
    if (!m_feederMotor->isMotorConected()) {
        m_feederMotor->openloopControl(0.0f);
        motorDisconnected = true;
    }

    if (motorDisconnected) m_motorDisconnectFaultLatched = true;
    if (!m_motorDisconnectFaultLatched) return;

    forceCanSafeState();

    const bool rearmRequested = !motorDisconnected &&
                                m_remoteControl.isConnected() &&
                                m_remoteControl.getRightSwitchStatus() ==
                                    RemoteControl::SwitchStatus3Pos::SWITCH_DOWN;
    if (rearmRequested) m_motorDisconnectFaultLatched = false;
}

void Gimbal::updateCanLoadMonitor()
{
    static uint32_t lastSampleTick   = HAL_GetTick();
    static uint32_t lastRxFrameCount = 0U;
    static uint32_t lastTxFrameCount = 0U;

    const CAN_Manage_Object_t *stats = CAN_Get_Stats(&FRICTION_M3508_CAN_HANDLE);
    if (stats == nullptr) return;

    const uint32_t esr        = FRICTION_M3508_CAN_HANDLE.Instance->ESR;
    m_canTransmitErrorCounter = static_cast<uint8_t>((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos);
    m_canReceiveErrorCounter  = static_cast<uint8_t>((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos);
    m_canRxFifoFullCount      = stats->rxFifoFullCount;
    m_canRxFifoOverrunCount   = stats->rxFifoOverrunCount;
    m_canRxFifoPeakFillLevel  = stats->rxFifoPeakFillLevel;
    m_canTxMailboxFullCount   = stats->txMailboxFullCount;

    const uint32_t now       = HAL_GetTick();
    const uint32_t elapsedMs = now - lastSampleTick;
    if (elapsedMs < 1000U) return;

    const uint32_t rxFrames    = stats->rxFrameCount - lastRxFrameCount;
    const uint32_t txFrames    = stats->txFrameCount - lastTxFrameCount;
    const uint32_t totalFrames = rxFrames + txFrames;

    m_canRxFramesPerSecond     = static_cast<uint32_t>((static_cast<uint64_t>(rxFrames) * 1000U) / elapsedMs);
    m_canTxFramesPerSecond     = static_cast<uint32_t>((static_cast<uint64_t>(txFrames) * 1000U) / elapsedMs);
    m_canEstimatedLoadPermille = static_cast<uint32_t>(
        (static_cast<uint64_t>(totalFrames) * CAN_STD_DATA_FRAME_WORST_BITS * 1000000U) /
        (static_cast<uint64_t>(CAN_BUS_BITRATE) * elapsedMs));
    m_isCanLoadHigh = m_canEstimatedLoadPermille >= CAN_LOAD_WARNING_PERMILLE ||
                      m_canRxFifoOverrunCount != 0U ||
                      m_canTxMailboxFullCount != 0U;

    lastRxFrameCount = stats->rxFrameCount;
    lastTxFrameCount = stats->txFrameCount;
    lastSampleTick   = now;
}

void Gimbal::forceCanSafeState()
{
    m_gimbalMode                = GIMBAL_NO_FORCE;
    m_frictionState             = false;
    m_feederState               = false;
    m_feederContinuousRequested = false;
    m_feederSingleRequested     = false;
    m_feederWheelArmed          = false;
}

void Gimbal::latchCanFault()
{
    if (!m_canFaultLatched) CAN_Abort_Pending_Tx(&FRICTION_M3508_CAN_HANDLE);
    m_canFaultLatched = true;
    forceCanSafeState();
}

void Gimbal::updateCanTxHealth(bool txCycleSucceeded)
{
    if (txCycleSucceeded) {
        m_canTxFailureStreak = 0U;
        if (m_canFaultLatched && m_isCanHealthy) {
            if (m_canTxRecoverySuccessStreak < CAN_TX_RECOVERY_SUCCESS_COUNT) {
                m_canTxRecoverySuccessStreak++;
            }
            if (m_canTxRecoverySuccessStreak >= CAN_TX_RECOVERY_SUCCESS_COUNT) {
                m_canFaultLatched            = false;
                m_canTxRecoverySuccessStreak = 0U;
            }
        } else {
            m_canTxRecoverySuccessStreak = 0U;
        }
        return;
    }

    m_canTxRecoverySuccessStreak = 0U;
    if (m_canTxFailureStreak < 0xFFU) m_canTxFailureStreak++;
    if (m_canTxFailureStreak >= CAN_TX_FAILURE_LATCH_COUNT) {
        latchCanFault();
    }
}

inline void Gimbal::setPitchAngle(const fp32 &targetAngle)
{
    if (targetAngle > PITCH_TARGET_UPPER_LIMIT) {
        m_pitchTargetAngle = PITCH_TARGET_UPPER_LIMIT;
    } else if (targetAngle < PITCH_TARGET_LOWER_LIMIT) {
        m_pitchTargetAngle = PITCH_TARGET_LOWER_LIMIT;
    } else {
        m_pitchTargetAngle = targetAngle;
    }
}

inline fp32 Gimbal::feederTargetAngularVelocity() const
{
    return FEEDER_TARGET_DIRECTION * 2.0f * MATH_PI * feederBulletFrequencyHz / FEEDER_BULLET_SLOT_COUNT;
}
