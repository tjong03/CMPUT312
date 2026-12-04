#include "cMoteusArmDevice.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>

using namespace chai3d;
using namespace mjbots;

namespace {
    constexpr double TWO_PI = 6.28318530717958647692;
}

cMoteusArmDevice::cMoteusArmDevice(unsigned int a_deviceNumber, const std::string& a_comPort)
    : cGenericHapticDevice(a_deviceNumber), m_comPort(a_comPort)
{
    m_specifications.m_model = C_HAPTIC_DEVICE_CUSTOM;
    m_specifications.m_manufacturerName = "Custom";
    m_specifications.m_modelName = "Moteus Coaxial 5-Bar 3-DOF Arm";
    m_specifications.m_maxLinearForce = 5.0;
    m_specifications.m_maxAngularTorque = 0.0;
    m_specifications.m_maxGripperForce = 0.0;
    m_specifications.m_maxLinearStiffness = 400.0;
    m_specifications.m_maxAngularStiffness = 0.0;
    m_specifications.m_maxGripperLinearStiffness = 0.0;
    m_specifications.m_maxLinearDamping = 10.0;
    m_specifications.m_maxAngularDamping = 0.0;
    m_specifications.m_maxGripperAngularDamping = 0.0;
    m_specifications.m_workspaceRadius = 0.20;
    m_specifications.m_sensedPosition = true;
    m_specifications.m_sensedRotation = false;
    m_specifications.m_sensedGripper = false;
    m_specifications.m_actuatedPosition = true;
    m_specifications.m_actuatedRotation = false;
    m_specifications.m_actuatedGripper = false;
    m_specifications.m_leftHand = true;
    m_specifications.m_rightHand = true;

    m_posFormat.position = moteus::kFloat;
    m_posFormat.velocity = moteus::kFloat;
    m_posFormat.feedforward_torque = moteus::kFloat;
    m_posFormat.kp_scale = moteus::kFloat;
    m_posFormat.kd_scale = moteus::kFloat;
    m_posFormat.maximum_torque = moteus::kFloat;
    m_posFormat.watchdog_timeout = moteus::kFloat;

    m_queryFormat.mode = moteus::kInt8;
    m_queryFormat.position = moteus::kFloat;
    m_queryFormat.velocity = moteus::kFloat;
    m_queryFormat.torque = moteus::kFloat;
    m_queryFormat.voltage = moteus::kIgnore;
    m_queryFormat.temperature = moteus::kIgnore;
    m_queryFormat.fault = moteus::kInt8;

    m_deviceAvailable = true;
}

cMoteusArmDevice::~cMoteusArmDevice()
{
    close();
}

bool cMoteusArmDevice::open()
{
    if (m_deviceReady) return true;

    if (!m_bus.open(m_comPort))
    {
        std::cerr << "[cMoteusArmDevice] Failed to open " << m_comPort << std::endl;
        return false;
    }

    std::vector<Win32CanFrame> stopFrames = {
        makeStopFrame(ID_BASE),
        makeStopFrame(ID_MOTOR2),
        makeStopFrame(ID_MOTOR3)
    };
    m_bus.blockingCycle(stopFrames, nullptr);

    std::vector<Win32CanFrame> queryFrames = {
        makeQueryFrame(ID_BASE),
        makeQueryFrame(ID_MOTOR2),
        makeQueryFrame(ID_MOTOR3)
    };
    std::vector<Win32CanFrame> replies;
    m_bus.blockingCycle(queryFrames, &replies);
    parseRepliesAndUpdateState(replies);

    m_deviceReady = true;
    std::cout << "[cMoteusArmDevice] Connected on " << m_comPort << std::endl;
    return true;
}

bool cMoteusArmDevice::close()
{
    if (!m_bus.isOpen()) return true;

    const std::array<uint8_t, 3> ids = { ID_BASE, ID_MOTOR2, ID_MOTOR3 };
    std::array<bool, 3> stopped = { false, false, false };

    constexpr int MAX_ATTEMPTS = 10;
    for (int attempt = 0; attempt < MAX_ATTEMPTS; ++attempt)
    {
        std::vector<Win32CanFrame> sendFrames;
        for (size_t i = 0; i < ids.size(); ++i)
        {
            if (!stopped[i])
            {
                Win32CanFrame f = makeStopFrame(ids[i]);
                f.reply_required = true; // Force blockingCycle() to wait for an ack
                sendFrames.push_back(f);
            }
        }

        if (sendFrames.empty()) break;

        std::vector<Win32CanFrame> replies;
        m_bus.blockingCycle(sendFrames, &replies);

        for (const auto& r : replies)
        {
            for (size_t i = 0; i < ids.size(); ++i)
            {
                if (r.source == ids[i]) stopped[i] = true;
            }
        }

        if (stopped[0] && stopped[1] && stopped[2]) break;
        Sleep(5); // Brief pause before retrying any motor that missed the frame
    }

    for (size_t i = 0; i < ids.size(); ++i)
    {
        if (!stopped[i])
        {
            std::cerr << "[moteus] WARNING: motor " << static_cast<int>(ids[i])
                << " did not acknowledge STOP on exit!\n";
        }
    }

    m_deviceReady = false;
    m_bus.close();
    return stopped[0] && stopped[1] && stopped[2];
}

bool cMoteusArmDevice::calibrate(bool a_forceCalibration)
{
    (void)a_forceCalibration;
    return m_deviceReady;
}

bool cMoteusArmDevice::getPosition(cVector3d& a_position)
{
    if(!m_deviceReady) return false;
    a_position = m_lastPosition;
    a_position.x(-a_position.x());
    a_position.y(-a_position.y());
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
    a_userSwitches = 0;
    return true;
}

bool cMoteusArmDevice::setForceAndTorqueAndGripperForce(const cVector3d& a_force,
    const cVector3d& a_torque, double a_gripperForce)
{
    (void)a_torque;
    (void)a_gripperForce;

    // Limit force magnitude to what the device can actually render
    cVector3d F = a_force;
    const double fmag = F.length();
    if (fmag > MAX_RENDER_FORCE_N) F *= MAX_RENDER_FORCE_N / fmag;

    // Slew-rate limit so the force can't step 0 <-> max in one cycle
    const cVector3d dF = F - m_prevForce;
    const double dFmag = dF.length();
    if (dFmag > MAX_FORCE_STEP_N) F = m_prevForce + dF * (MAX_FORCE_STEP_N / dFmag);

    const bool stale = m_missStreak[ID_BASE] > 3 || m_missStreak[ID_MOTOR2] > 3 || m_missStreak[ID_MOTOR3] > 3;
    if (stale) F = cVector3d(0.0, 0.0, 0.0); // no haptic force from stale angles

    std::array<double, 3> motorTorques = { 0.0, 0.0, 0.0 };
    if (!m_dryRun)
    {
        // Map CHAI3D force back into the arm's physical frame (180 deg Z rotation)
        cVector3d F_arm = F;
        F_arm.x(-F_arm.x());
        F_arm.y(-F_arm.y());

        const auto h = computeMotorTorques(m_jointAnglesRad, F_arm);
        const auto g = computeGravityAndDampingTorques(m_jointAnglesRad, m_jointVelRadPerSec);
        const double maxT[3] = { MAX_BASE_TORQUE_NM, MAX_ARM_TORQUE_NM, MAX_ARM_TORQUE_NM };

        // Scale haptic torques uniformly so gravity + haptic fits in every motor
        double s = 1.0;
        for (int i = 0; i < 3; ++i)
        {
            const double room = std::max(0.0, (h[i] > 0.0 ? maxT[i] - g[i] : maxT[i] + g[i]));
            if (std::abs(h[i]) > room) s = std::min(s, room / std::abs(h[i]));
        }
        for (int i = 0; i < 3; ++i)
        {
            motorTorques[i] = g[i] + s * h[i];
        }

        // Software joint-limit virtual walls in raw motor encoder revolutions (matching tview)
        for (int i = 0; i < 3; ++i)
        {
            const double posRev = (m_jointAnglesRad[i] - ZERO_OFFSETS_RAD[i]) * GEAR_RATIOS[i] * DIRECTIONS[i] / TWO_PI;
            const double velRev = m_jointVelRadPerSec[i] * GEAR_RATIOS[i] * DIRECTIONS[i] / TWO_PI;

            if (posRev > MOTOR_MAX_REV[i])
            {
                const double penetration = posRev - MOTOR_MAX_REV[i];
                if (motorTorques[i] > 0.0) motorTorques[i] = 0.0;
                motorTorques[i] += -(LIMIT_KP_NM_PER_REV * penetration) - (LIMIT_KD_NMS_PER_REV * velRev);
            }
            else if (posRev < MOTOR_MIN_REV[i])
            {
                const double penetration = posRev - MOTOR_MIN_REV[i];
                if (motorTorques[i] < 0.0) motorTorques[i] = 0.0;
                motorTorques[i] += -(LIMIT_KP_NM_PER_REV * penetration) - (LIMIT_KD_NMS_PER_REV * velRev);
            }

            // Final safety clamp
            motorTorques[i] = clampVal(motorTorques[i], -maxT[i], maxT[i]);
        }
    }

    if (!m_deviceReady) return false;

    using clk = std::chrono::steady_clock;
    static auto last = clk::now();
    const auto t0 = clk::now();
    const double gapMs = std::chrono::duration<double, std::milli>(t0 - last).count();
    last = t0;

    auto buildFrame = [&](uint8_t a_id, double a_tau, double a_maxTau) -> Win32CanFrame {
        if (a_id < m_needsStopReset.size() && m_needsStopReset[a_id])
        {
            m_needsStopReset[a_id] = false;
            return makeStopFrame(a_id);
        }
        return makeTorqueFrame(a_id, a_tau, a_maxTau);
    };

    std::vector<Win32CanFrame> sendFrames = {
        buildFrame(ID_MOTOR3, motorTorques[2], MAX_ARM_TORQUE_NM),
        buildFrame(ID_MOTOR2, motorTorques[1], MAX_ARM_TORQUE_NM),
        buildFrame(ID_BASE,   motorTorques[0], MAX_BASE_TORQUE_NM)
    };

    std::vector<Win32CanFrame> replies;
    m_bus.blockingCycle(sendFrames, &replies);
    parseRepliesAndUpdateState(replies);

    const double busMs = std::chrono::duration<double, std::milli>(clk::now() - t0).count();
    if (gapMs > 20.0 || busMs > 10.0 || replies.size() < 2)
        std::cerr << "[slow] gap=" << gapMs << " bus=" << busMs << " replies=" << replies.size() << "\n";

    static long cycles = 0, miss[4] = { 0, 0, 0, 0 };
    ++cycles;
    for (const auto& f : sendFrames)
    {
        if (!f.reply_required) continue;
        bool got = false;
        for (const auto& r : replies) if (r.source == f.destination) got = true;
        if (got) m_missStreak[f.destination] = 0;
        else { ++miss[f.destination]; ++m_missStreak[f.destination]; }
    }
    if (cycles % 300 == 0)
        std::cerr << "[miss] m1=" << miss[1] << " m2=" << miss[2] << " m3=" << miss[3]
        << " of " << cycles << "\n";

    m_prevForce = F;
    return true;
}

Win32CanFrame cMoteusArmDevice::makeStopFrame(uint8_t a_id) const
{
    Win32CanFrame f;
    f.destination = a_id;
    f.reply_required = false;
    moteus::WriteCanData writer(f.data, &f.size);
    moteus::StopMode::Make(&writer, {}, {});
    return f;
}

Win32CanFrame cMoteusArmDevice::makeQueryFrame(uint8_t a_id) const
{
    Win32CanFrame f;
    f.destination = a_id;
    f.reply_required = true;
    moteus::WriteCanData writer(f.data, &f.size);
    moteus::Query::Make(&writer, m_queryFormat);
    return f;
}

Win32CanFrame cMoteusArmDevice::makeTorqueFrame(uint8_t a_id, double a_torqueNm, double a_maxTorqueNm) const
{
    Win32CanFrame f;
    f.destination = a_id;
    f.reply_required = true;

    moteus::PositionMode::Command cmd;
    cmd.position = std::numeric_limits<double>::quiet_NaN();
    cmd.velocity = 0.0;
    cmd.kp_scale = 0.0;
    cmd.kd_scale = 0.0;
    cmd.feedforward_torque = a_torqueNm;
    cmd.maximum_torque = a_maxTorqueNm;
    cmd.watchdog_timeout = 0.25;

    moteus::WriteCanData writer(f.data, &f.size);
    moteus::PositionMode::Make(&writer, cmd, m_posFormat);
    moteus::Query::Make(&writer, m_queryFormat);
    return f;
}

cVector3d cMoteusArmDevice::computeForwardKinematics(const std::array<double, 3>& a_theta) const
{
    const double t1 = a_theta[0]; // Motor 1: base yaw
    const double t2 = a_theta[1]; // Motor 2: coaxial 5-bar link A
    const double t3 = a_theta[2]; // Motor 3: coaxial 5-bar link B

    const double alpha = 0.5 * (t2 + t3);
    const double beta = 0.5 * (t3 - t2);

    const double sBeta = std::sin(beta);
    const double h = std::sqrt(std::max(1e-9, L2 * L2 - (L1 * sBeta) * (L1 * sBeta)));
    const double rho = L1 * std::cos(beta) + h;

    const double r = rho * std::cos(alpha);
    const double z = H_BASE + rho * std::sin(alpha);

    const double c1 = std::cos(t1);
    const double s1 = std::sin(t1);

    const double x = r * c1 - L_EE * s1;
    const double y = r * s1 + L_EE * c1;

    return cVector3d(x, y, z) - m_workspaceOriginOffset;
}

std::array<double, 3> cMoteusArmDevice::computeMotorTorques(
    const std::array<double, 3>& a_theta,
    const cVector3d& a_force) const
{
    const double t1 = a_theta[0];
    const double t2 = a_theta[1];
    const double t3 = a_theta[2];

    const double alpha = 0.5 * (t2 + t3);
    const double beta = 0.5 * (t3 - t2);

    const double cAlpha = std::cos(alpha);
    const double sAlpha = std::sin(alpha);
    const double cBeta = std::cos(beta);
    const double sBeta = std::sin(beta);

    const double h = std::sqrt(std::max(1e-9, L2 * L2 - (L1 * sBeta) * (L1 * sBeta)));
    const double rho = L1 * cBeta + h;
    const double drho = -(L1 * rho * sBeta) / h;

    const double r = rho * cAlpha;
    const double c1 = std::cos(t1);
    const double s1 = std::sin(t1);

    const double x = r * c1 - L_EE * s1;
    const double y = r * s1 + L_EE * c1;

    const double fx = a_force.x();
    const double fy = a_force.y();
    const double fz = a_force.z();

    // Radial force component in the rotating 5-bar plane
    const double fr = fx * c1 + fy * s1;

    // Generalized joint torques: tau = J^T * F
    const double tau1 = -y * fx + x * fy;
    const double tauAlpha = rho * (-fr * sAlpha + fz * cAlpha);
    const double tauBeta = drho * (fr * cAlpha + fz * sAlpha);

    const double tau2 = 0.5 * (tauAlpha - tauBeta);
    const double tau3 = 0.5 * (tauAlpha + tauBeta);

    // Map joint torques into motor shaft frames
    return {
        tau1 * DIRECTIONS[0] / GEAR_RATIOS[0],
        tau2 * DIRECTIONS[1] / GEAR_RATIOS[1],
        tau3 * DIRECTIONS[2] / GEAR_RATIOS[2]
    };
}

void cMoteusArmDevice::parseRepliesAndUpdateState(const std::vector<Win32CanFrame>& a_replies)
{
    for (const auto& frame : a_replies)
    {
        const auto result = moteus::Query::Parse(frame.data, frame.size);
        const double rev = result.position;
        const double revSec = result.velocity;

        // REMOVE LATER
        static int mDbg = 0;
        if (++mDbg % 400 == 0) {
            std::cout << "ID=" << (int)frame.source
                << " mode=" << (int)result.mode
                << " fault=" << (int)result.fault
                << " meas_tau=" << result.torque << "\n";
        }

        if (frame.source >= 1 && frame.source < m_needsStopReset.size()) {
            if (result.mode == moteus::Mode::kPositionTimeout ||
                result.mode == moteus::Mode::kFault) {
                std::cerr << "[FAULT] Motor " << (int)frame.source << " fault=" << (int)result.fault << "\n";

                m_needsStopReset[frame.source] = true;
            }
        }

        if (frame.source == ID_BASE)
        {
            m_jointAnglesRad[0] = ZERO_OFFSETS_RAD[0] + rev * TWO_PI / (GEAR_RATIOS[0] * DIRECTIONS[0]);
            m_jointVelRadPerSec[0] = revSec * TWO_PI / (GEAR_RATIOS[0] * DIRECTIONS[0]);
        }
        else if (frame.source == ID_MOTOR2)
        {
            m_jointAnglesRad[1] = ZERO_OFFSETS_RAD[1] + rev * TWO_PI / (GEAR_RATIOS[1] * DIRECTIONS[1]);
            m_jointVelRadPerSec[1] = revSec * TWO_PI / (GEAR_RATIOS[1] * DIRECTIONS[1]);
        }
        else if (frame.source == ID_MOTOR3)
        {
            m_jointAnglesRad[2] = ZERO_OFFSETS_RAD[2] + rev * TWO_PI / (GEAR_RATIOS[2] * DIRECTIONS[2]);
            m_jointVelRadPerSec[2] = revSec * TWO_PI / (GEAR_RATIOS[2] * DIRECTIONS[2]);
        }
    }

    m_lastPosition = computeForwardKinematics(m_jointAnglesRad);
}

std::array<double, 3> cMoteusArmDevice::computeGravityAndDampingTorques(
    const std::array<double, 3>& a_theta,
    const std::array<double, 3>& a_vel) const
{
    const double t2 = a_theta[1];
    const double t3 = a_theta[2];

    const double alpha = 0.5 * (t2 + t3);
    const double beta = 0.5 * (t3 - t2);

    const double cAlpha = std::cos(alpha);
    const double sAlpha = std::sin(alpha);
    const double cBeta = std::cos(beta);
    const double sBeta = std::sin(beta);

    const double h = std::sqrt(std::max(1e-9, L2 * L2 - (L1 * sBeta) * (L1 * sBeta)));
    const double rho = L1 * cBeta + h;
    const double drho = -(L1 * rho * sBeta) / h;

    // Joint-space gravity compensation torques
    const double tauG1 = 0.0;
    const double tauG2 = GRAV_K_LOW * std::cos(t2) + 0.5 * GRAV_W_APEX * (rho * cAlpha - drho * sAlpha);
    const double tauG3 = GRAV_K_LOW * std::cos(t3) + 0.5 * GRAV_W_APEX * (rho * cAlpha + drho * sAlpha);

    // Add light viscous damping
    const double tau1 = tauG1 - JOINT_DAMPING[0] * a_vel[0];
    const double tau2 = tauG2 - JOINT_DAMPING[1] * a_vel[1];
    const double tau3 = tauG3 - JOINT_DAMPING[2] * a_vel[2];

    // Map into motor shaft frames
    return {
        tau1 * DIRECTIONS[0] / GEAR_RATIOS[0],
        tau2 * DIRECTIONS[1] / GEAR_RATIOS[1],
        tau3 * DIRECTIONS[2] / GEAR_RATIOS[2]
    };
}

double cMoteusArmDevice::clampVal(double a_val, double a_low, double a_high)
{
    return std::max(a_low, std::min(a_val, a_high));
}