#pragma once

#include "chai3d.h"

#ifdef _MSC_VER
#ifndef __ORDER_LITTLE_ENDIAN__
#define __ORDER_LITTLE_ENDIAN__ 1234
#endif
#ifndef __BYTE_ORDER__
#define __BYTE_ORDER__ __ORDER_LITTLE_ENDIAN__
#endif
#endif

#include "mjbots/moteus/lib/cpp/mjbots/moteus/moteus_protocol.h"
#include "Win32Fdcanusb.h"
#include "arduinoHaptics.h"
#include <array>
#include <string>
#include <vector>

class cMoteusArmDevice : public chai3d::cGenericHapticDevice
{
public:
    cMoteusArmDevice(unsigned int a_deviceNumber = 0, const std::string& a_comPort = "COM3");
    ~cMoteusArmDevice() override;

    bool open() override;
    bool close() override;
    bool calibrate(bool a_forceCalibration = false) override;
    bool getPosition(chai3d::cVector3d& a_position) override;
    bool getLinearVelocity(chai3d::cVector3d& a_linearVelocity) override;
    bool getUserSwitches(unsigned int& a_userSwitches) override;
    bool setForceAndTorqueAndGripperForce(const chai3d::cVector3d& a_force,
        const chai3d::cVector3d& a_torque,
        double a_gripperForce) override;

    void setDryRunMode(bool a_enabled) { m_dryRun = a_enabled; }

private:
    // Arm geometry [metres]
    static constexpr double H_BASE = 0.150; // Height of coaxial motors 2 & 3 above motor 1
    static constexpr double L1 = 0.180; // Lower link length (connected to motors 2 & 3)
    static constexpr double L2 = 0.200; // Upper link length (reconnecting at top joint)
    // Perpendicular offset from top joint along +e_t (flip to -0.065 if protruding opposite side)
    static constexpr double L_EE = 0.065;

    // Joint ordering: [0] = Motor 1 (Base), [1] = Motor 2, [2] = Motor 3
    static constexpr std::array<double, 3> GEAR_RATIOS = { 1.0, 1.0, 1.0 };

    // Base direction inverted (-1.0); motors 2 & 3 mounted back-to-back (1.0, -1.0)
    static constexpr std::array<double, 3> DIRECTIONS = { -1.0, 1.0, -1.0 };

    // Indexed by CAN ID (1, 2, 3); index 0 is unused.
    std::array<bool, 4> m_needsStopReset = { false, false, false, false };
    std::array<long, 4> m_missStreak = { 0, 0, 0, 0 };

    std::array<double, 3> m_jointVelRadPerSec = { 0.0, 0.0, 0.0 };

    std::array<double, 3> computeGravityAndDampingTorques(
        const std::array<double, 3>& a_theta,
        const std::array<double, 3>& a_vel) const;

    // Geometric angle [rad] of each joint when its moteus encoder reads 0.0 revolutions.
    // Default assumes at encoder=0: Base faces +X (0), Motor 2 link points +r (0), Motor 3 link points -r (pi).
    static constexpr std::array<double, 3> ZERO_OFFSETS_RAD = {
        0.0,
        0.0,
        3.14159265358979323846
    };

    // Motor IDs on CAN-FD bus
    static constexpr uint8_t ID_BASE = 1;
    static constexpr uint8_t ID_MOTOR2 = 2;
    static constexpr uint8_t ID_MOTOR3 = 3;

    // Conservative torque limits [N*m]
    static constexpr double MAX_BASE_TORQUE_NM = 0.50;
    static constexpr double MAX_ARM_TORQUE_NM = 0.60;

    static constexpr double MAX_RENDER_FORCE_N = 2.5;
    static constexpr double MAX_FORCE_STEP_N = 2.5;


    // Motor encoder limits in revolutions (directly from tview)
    static constexpr double MOTOR_MIN_REV[3] = { -0.65, -0.10, -0.12 };
    static constexpr double MOTOR_MAX_REV[3] = { 0.25,  0.58, 0.55 };

    // Virtual joint-limit wall gains (start low, then tune up)
    static constexpr double LIMIT_KP_NM_PER_REV = 10.0;  // Restoring spring (N*m per rev)
    static constexpr double LIMIT_KD_NMS_PER_REV = 0.05; // Damping to prevent bounce
    // Gravity compensation parameters 
    // Example starting values for ~50g links and ~100g end-effector:
    static constexpr double GRAV_K_LOW = 0.08;  // [N*m]  ~ 0.5 * 9.81 * L1 * (m1 + m2)
    static constexpr double GRAV_W_APEX = 1.40;  // [N]    ~ 9.81 * (m2 + m_ee)

    // Light joint damping [N*m*s/rad] to stop slow drift when released
    static constexpr std::array<double, 3> JOINT_DAMPING = { 0.015, 0.020, 0.020 };

    std::string m_comPort;
    Win32Fdcanusb m_bus;
    Win32ArduinoHaptic arduino;
    mjbots::moteus::PositionMode::Format m_posFormat;
    mjbots::moteus::Query::Format m_queryFormat;

    // Workspace center subtracted from raw FK so the arm's neutral pose maps to (0, 0, 0) in CHAI3D
    chai3d::cVector3d m_workspaceOriginOffset = chai3d::cVector3d(0.0, L_EE, 0.30);

    // [0] = theta1 (base), [1] = theta2 (motor 2), [2] = theta3 (motor 3)
    std::array<double, 3> m_jointAnglesRad = ZERO_OFFSETS_RAD;
    chai3d::cVector3d m_lastPosition = chai3d::cVector3d(0.0, 0.0, 0.0);
    bool m_dryRun = false;

    Win32CanFrame makeStopFrame(uint8_t a_id) const;
    Win32CanFrame makeQueryFrame(uint8_t a_id) const;
    Win32CanFrame makeTorqueFrame(uint8_t a_id, double a_torqueNm, double a_maxTorqueNm) const;

    chai3d::cVector3d computeForwardKinematics(const std::array<double, 3>& a_theta) const;
    std::array<double, 3> computeMotorTorques(const std::array<double, 3>& a_theta,
        const chai3d::cVector3d& a_force) const;
    void parseRepliesAndUpdateState(const std::vector<Win32CanFrame>& a_replies);
    static double clampVal(double a_val, double a_low, double a_high);
};