#pragma once

#include "chai3d.h"
#include "mjbots\moteus\lib\cpp\mjbots\moteus\moteus.h"

#include <array>
#include <memory>
#include <mutex>

class cMoteusArmDevice : public chai3d::cGenericHapticDevice
{
public:
    cMoteusArmDevice(unsigned int a_deviceNumber = 0);
    ~cMoteusArmDevice() override;

    // CHAI3D cGenericHapticDevice interface
    bool open() override;
    bool close() override;
    bool calibrate(bool a_forceCalibration = false) override;
    bool getPosition(chai3d::cVector3d& a_position) override;
    bool getLinearVelocity(chai3d::cVector3d& a_linearVelocity) override;
    bool getUserSwitches(unsigned int& a_userSwitches) override;
    bool setForceAndTorqueAndGripperForce(const chai3d::cVector3d& a_force,
        const chai3d::cVector3d& a_torque,
        double a_gripperForce) override;

    // Safety toggle: when true, arm outputs 0 Nm so you can verify FK safely
    void setDryRunMode(bool a_enabled) { m_dryRun = a_enabled; }

private:
    // Kinematics matching motor_test.py and torque_to_force_math.py
    // Joint order internally: [0]=shoulder (theta1), [1]=elbow (theta2), [2]=base (theta3)
    static constexpr double L1 = 0.200; // metres
    static constexpr double L2 = 0.180; // metres
    static constexpr std::array<double, 3> GEAR_RATIOS = { 1.0, 1.0, 1.0 };
    static constexpr std::array<double, 3> DIRECTIONS = { 1.0, -1.0, 1.0 };

    // Motor IDs on the CAN-FD bus: ID 1 = Base, ID 2 = Shoulder, ID 3 = Elbow
    static constexpr int ID_BASE = 1;
    static constexpr int ID_SHOULDER = 2;
    static constexpr int ID_ELBOW = 3;

    // Conservative initial torque limits (N*m) — raise only after sign verification
    static constexpr double MAX_ARM_TORQUE_NM = 0.30;
    static constexpr double MAX_BASE_TORQUE_NM = 0.40;

    // Offset subtracted from raw FK position so the middle of your arm's physical
    // reach maps to (0, 0, 0) in CHAI3D. Adjust after your first dry run.
    chai3d::cVector3d m_workspaceOriginOffset = chai3d::cVector3d(0.22, 0.0, 0.0);

    // Moteus transport & controllers
    std::shared_ptr<mjbots::moteus::Transport> m_transport;
    std::unique_ptr<mjbots::moteus::Controller> m_baseController;
    std::unique_ptr<mjbots::moteus::Controller> m_shoulderController;
    std::unique_ptr<mjbots::moteus::Controller> m_elbowController;

    // Cached state updated each CAN-FD cycle
    std::array<double, 3> m_jointAnglesRad = { 0.0, 0.0, 0.0 }; // [theta1, theta2, theta3]
    chai3d::cVector3d m_lastPosition = chai3d::cVector3d(0.0, 0.0, 0.0);
    bool m_dryRun = false;

    // Helpers
    chai3d::cVector3d computeForwardKinematics(const std::array<double, 3>& a_theta) const;
    std::array<double, 3> computeMotorTorques(const std::array<double, 3>& a_theta,
        const chai3d::cVector3d& a_force) const;
    void parseRepliesAndUpdateState(const std::vector<mjbots::moteus::CanFdFrame>& a_replies);
    static double clampVal(double a_val, double a_low, double a_high);
};