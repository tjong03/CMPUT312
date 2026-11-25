#include "cMoteusArmDevice.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

using namespace chai3d;
using namespace mjbots;

namespace {
    constexpr double TWO_PI = 6.28318530717958647692;
}

cMoteusArmDevice::cMoteusArmDevice(unsigned int a_deviceNumber)
    : cGenericHapticDevice(a_deviceNumber)
{
    // Fill in CHAI3D device specifications
    m_specifications.m_model = C_HAPTIC_DEVICE_CUSTOM;
    m_specifications.m_manufacturerName = "Custom";
    m_specifications.m_modelName = "Moteus 3-DOF Arm";
    m_specifications.m_maxLinearForce = 5.0;   // [N]
    m_specifications.m_maxAngularTorque = 0.0;
    m_specifications.m_maxGripperForce = 0.0;
    m_specifications.m_maxLinearStiffness = 400.0; // [N/m]
    m_specifications.m_maxAngularStiffness = 0.0;
    m_specifications.m_maxGripperLinearStiffness = 0.0;
    m_specifications.m_maxLinearDamping = 10.0;  // [N/(m/s)]
    m_specifications.m_maxAngularDamping = 0.0;
    m_specifications.m_maxGripperAngularDamping = 0.0;
    m_specifications.m_workspaceRadius = 0.25;  // [m] usable physical radius
    m_specifications.m_sensedPosition = true;
    m_specifications.m_sensedRotation = false;
    m_specifications.m_sensedGripper = false;
    m_specifications.m_actuatedPosition = true;
    m_specifications.m_actuatedRotation = false;
    m_specifications.m_actuatedGripper = false;
    m_specifications.m_leftHand = true;
    m_specifications.m_rightHand = true;

    m_deviceAvailable = true;
}

cMoteusArmDevice::~cMoteusArmDevice()
{
    close();
}

bool cMoteusArmDevice::open()
{
    if (m_deviceReady) return true;

    try
    {
        // Auto-discovers connected fdcanusb (or socketcan on Linux)
        m_transport = moteus::Controller::MakeSingletonTransport({});

        auto makeOptions = [&](int a_id) {
            moteus::Controller::Options opts;
            opts.id = a_id;
            opts.transport = m_transport;

            // Enable torque-mode command registers by default so every MakePosition()
            // frame includes feedforward_torque, kp_scale, kd_scale, and maximum_torque
            opts.position_format.position = moteus::kFloat;
            opts.position_format.velocity = moteus::kFloat;
            opts.position_format.feedforward_torque = moteus::kFloat;
            opts.position_format.kp_scale = moteus::kFloat;
            opts.position_format.kd_scale = moteus::kFloat;
            opts.position_format.maximum_torque = moteus::kFloat;

            // Minimal query format for maximum bus speed (only position & velocity)
            opts.query_format.mode = moteus::kInt8;
            opts.query_format.position = moteus::kFloat;
            opts.query_format.velocity = moteus::kFloat;
            opts.query_format.torque = moteus::kIgnore;
            opts.query_format.voltage = moteus::kIgnore;
            opts.query_format.temperature = moteus::kIgnore;
            opts.query_format.fault = moteus::kInt8;
            return opts;
        };

        m_baseController = std::make_unique<moteus::Controller>(makeOptions(ID_BASE));
        m_shoulderController = std::make_unique<moteus::Controller>(makeOptions(ID_SHOULDER));
        m_elbowController = std::make_unique<moteus::Controller>(makeOptions(ID_ELBOW));

        // Clear any faults and read initial encoder positions in one cycle
        std::vector<moteus::CanFdFrame> sendFrames;
        std::vector<moteus::CanFdFrame> replies;
        sendFrames.push_back(m_baseController->MakeStop());
        sendFrames.push_back(m_shoulderController->MakeStop());
        sendFrames.push_back(m_elbowController->MakeStop());
        m_transport->BlockingCycle(sendFrames.data(), sendFrames.size(), &replies);

        sendFrames.clear();
        replies.clear();
        sendFrames.push_back(m_baseController->MakeQuery());
        sendFrames.push_back(m_shoulderController->MakeQuery());
        sendFrames.push_back(m_elbowController->MakeQuery());
        m_transport->BlockingCycle(sendFrames.data(), sendFrames.size(), &replies);

        parseRepliesAndUpdateState(replies);

        m_deviceReady = true;
        std::cout << "[cMoteusArmDevice] Connected to moteus controllers." << std::endl;
        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[cMoteusArmDevice] Failed to open: " << e.what() << std::endl;
        m_deviceReady = false;
        return false;
    }
}

bool cMoteusArmDevice::close()
{
    if (!m_deviceReady) return true;

    try
    {
        std::vector<moteus::CanFdFrame> stopFrames;
        stopFrames.push_back(m_baseController->MakeStop());
        stopFrames.push_back(m_shoulderController->MakeStop());
        stopFrames.push_back(m_elbowController->MakeStop());
        m_transport->BlockingCycle(stopFrames.data(), stopFrames.size(), nullptr);
    }
    catch (...)
    {
        // Ignore shutdown errors
    }

    m_deviceReady = false;
    return true;
}

bool cMoteusArmDevice::calibrate(bool a_forceCalibration)
{
    (void)a_forceCalibration;
    return m_deviceReady;
}

bool cMoteusArmDevice::getPosition(cVector3d& a_position)
{
    if (!m_deviceReady) return false;

    // Return the latest position parsed during the previous CAN-FD cycle
    a_position = m_lastPosition;

    // Feed CHAI3D's built-in linear velocity estimator (used for damping & texture LRA)
    estimateLinearVelocity(a_position);
    return true;
}

bool cMoteusArmDevice::getLinearVelocity(cVector3d& a_linearVelocity)
{
    if (!m_deviceReady) return false;
    a_linearVelocity = m_linearVelocity;
    return true;
}

bool cMoteusArmDevice::getUserSwitches(unsigned int& a_userSwitches)
{
    // Return 0 until you wire a physical grab button to a GPIO / auxiliary input
    a_userSwitches = 0;
    return true;
}

bool cMoteusArmDevice::setForceAndTorqueAndGripperForce(const cVector3d& a_force,
    const cVector3d& a_torque,
    double a_gripperForce)
{
    (void)a_torque;
    (void)a_gripperForce;
    if (!m_deviceReady) return false;

    // 1. Convert CHAI3D Cartesian force [N] into motor torques [N*m] via J^T * F
    std::array<double, 3> motorTorques = { 0.0, 0.0, 0.0 };
    if (!m_dryRun)
    {
        motorTorques = computeMotorTorques(m_jointAnglesRad, a_force);
    }

    // Clamp torques for hardware safety
    const double tauShoulder = clampVal(motorTorques[0], -MAX_ARM_TORQUE_NM, MAX_ARM_TORQUE_NM);
    const double tauElbow = clampVal(motorTorques[1], -MAX_ARM_TORQUE_NM, MAX_ARM_TORQUE_NM);
    const double tauBase = clampVal(motorTorques[2], -MAX_BASE_TORQUE_NM, MAX_BASE_TORQUE_NM);

    // 2. Build pure-torque commands (kp=0, kd=0, position=NaN) for all 3 motors
    const double NaN = std::numeric_limits<double>::quiet_NaN();

    auto buildCmd = [&](double a_tau, double a_maxTau) {
        moteus::PositionMode::Command cmd;
        cmd.position = NaN;
        cmd.velocity = 0.0;
        cmd.kp_scale = 0.0;
        cmd.kd_scale = 0.0;
        cmd.feedforward_torque = a_tau;
        cmd.maximum_torque = a_maxTau;
        return cmd;
    };

    std::vector<moteus::CanFdFrame> sendFrames;
    sendFrames.reserve(3);
    sendFrames.push_back(m_baseController->MakePosition(buildCmd(tauBase, MAX_BASE_TORQUE_NM)));
    sendFrames.push_back(m_shoulderController->MakePosition(buildCmd(tauShoulder, MAX_ARM_TORQUE_NM)));
    sendFrames.push_back(m_elbowController->MakePosition(buildCmd(tauElbow, MAX_ARM_TORQUE_NM)));

    // 3. Single CAN-FD round-trip: sends torques AND receives new encoder positions
    std::vector<moteus::CanFdFrame> replies;
    m_transport->BlockingCycle(sendFrames.data(), sendFrames.size(), &replies);

    // 4. Update cached joint angles and FK position for the next getPosition() call
    parseRepliesAndUpdateState(replies);

    m_prevForce = a_force;
    return true;
}

cVector3d cMoteusArmDevice::computeForwardKinematics(const std::array<double, 3>& a_theta) const
{
    const double t1 = a_theta[0]; // shoulder
    const double t2 = a_theta[1]; // elbow
    const double t3 = a_theta[2]; // base

    const double r = L1 * std::cos(t1) + L2 * std::cos(t1 + t2);
    const double x = r * std::cos(t3);
    const double y = r * std::sin(t3);
    const double z = L1 * std::sin(t1) + L2 * std::sin(t1 + t2);

    // Subtract workspace center offset so the arm's center maps to CHAI3D's origin
    return cVector3d(x, y, z) - m_workspaceOriginOffset;
}

std::array<double, 3> cMoteusArmDevice::computeMotorTorques(
    const std::array<double, 3>& a_theta,
    const cVector3d& a_force) const
{
    const double t1 = a_theta[0];
    const double t2 = a_theta[1];
    const double t3 = a_theta[2];

    const double r = L1 * std::cos(t1) + L2 * std::cos(t1 + t2);
    const double r1 = L1 * std::sin(t1) + L2 * std::sin(t1 + t2);
    const double r2 = L2 * std::sin(t1 + t2);
    const double s1 = r;
    const double s2 = L2 * std::cos(t1 + t2);

    const double c3 = std::cos(t3);
    const double s3 = std::sin(t3);

    const double fx = a_force.x();
    const double fy = a_force.y();
    const double fz = a_force.z();

    // tau_joint = J^T * F
    const double tau1 = (-r1 * c3) * fx + (-r1 * s3) * fy + s1 * fz; // shoulder
    const double tau2 = (-r2 * c3) * fx + (-r2 * s3) * fy + s2 * fz; // elbow
    const double tau3 = (-r * s3) * fx + (r * c3) * fy;           // base

    // Map joint torques into motor frame using direction and gear ratio
    return {
        tau1 * DIRECTIONS[0] / GEAR_RATIOS[0],
        tau2 * DIRECTIONS[1] / GEAR_RATIOS[1],
        tau3 * DIRECTIONS[2] / GEAR_RATIOS[2]
    };
}

void cMoteusArmDevice::parseRepliesAndUpdateState(
    const std::vector<moteus::CanFdFrame>& a_replies)
{
    for (const auto& frame : a_replies)
    {
        const auto result = moteus::Query::Parse(frame.data, frame.size);
        const double rev = result.position;

        if (frame.source == ID_SHOULDER)
        {
            m_jointAnglesRad[0] = rev * TWO_PI / (GEAR_RATIOS[0] * DIRECTIONS[0]);
        }
        else if (frame.source == ID_ELBOW)
        {
            m_jointAnglesRad[1] = rev * TWO_PI / (GEAR_RATIOS[1] * DIRECTIONS[1]);
        }
        else if (frame.source == ID_BASE)
        {
            m_jointAnglesRad[2] = rev * TWO_PI / (GEAR_RATIOS[2] * DIRECTIONS[2]);
        }
    }

    m_lastPosition = computeForwardKinematics(m_jointAnglesRad);
}

double cMoteusArmDevice::clampVal(double a_val, double a_low, double a_high)
{
    return std::max(a_low, std::min(a_val, a_high));
}