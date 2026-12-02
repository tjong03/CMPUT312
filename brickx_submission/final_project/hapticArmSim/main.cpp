//==============================================================================
/*
    Software License Agreement (BSD License)
    Copyright (c) 2003-2024, CHAI3D
    (www.chai3d.org)

    All rights reserved.

    Redistribution and use in source and binary forms, with or without
    modification, are permitted provided that the following conditions
    are met:

    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.

    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.

    * Neither the name of CHAI3D nor the names of its contributors may
      be used to endorse or promote products derived from this software
      without specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
    "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
    LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
    FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
    COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
    INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
    BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
    LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
    CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
    LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
    ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
    POSSIBILITY OF SUCH DAMAGE.

    Based on the CHAI3D 3.3.0 13-primitives example.
*/
//==============================================================================

#include "chai3d.h"
#include <GLFW/glfw3.h>
#include "cMoteusArmDevice.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <mutex>
#include <string>
#include <vector>

using namespace chai3d;
using namespace std;

//------------------------------------------------------------------------------
// GENERAL SETTINGS
//------------------------------------------------------------------------------

cStereoMode stereoMode = C_STEREO_DISABLED;
bool fullscreen = false;
bool mirroredDisplay = false;

//------------------------------------------------------------------------------
// SCENE CONSTANTS (metres)
//------------------------------------------------------------------------------

const double TABLE_HALF_X = 0.56;
const double TABLE_FRONT_Y = -0.44;
const double WALL_FRONT_Y = 0.43;
const double TABLE_TOP_Z = 0.0;
const double TOOL_RADIUS = 0.015;
const double GRAVITY = 9.81;
// Conservative starting stiffness. Increase only after testing the device and
// confirming its force/torque limits and workspace scaling.
const double INITIAL_HAPTIC_STIFFNESS = 50.0;
// Keep native CHAI3D device input disabled while testing the keyboard controls.
// Set this to true later when you want to use a supported CHAI3D haptic device.
const bool USE_NATIVE_HAPTIC_DEVICE = true;

//------------------------------------------------------------------------------
// SCENE OBJECTS
//------------------------------------------------------------------------------

cWorld* world = nullptr;
cCamera* camera = nullptr;
cViewport* viewport = nullptr;
cSpotLight* light = nullptr;

cHapticDeviceHandler* handler = nullptr;
cGenericHapticDevicePtr hapticDevice;
cToolCursor* tool = nullptr;

// Used only when no CHAI3D-compatible haptic device is connected.
cMesh* manualEndEffector = nullptr;
cVector3d manualCursorPosition(0.0, -0.20, 0.12);
std::mutex manualCursorMutex;

cBackground* background = nullptr;
cFontPtr font;
cLabel* labelRates = nullptr;
cLabel* labelStatus = nullptr;

GLFWwindow* window = nullptr;
int windowW = 0;
int windowH = 0;
int framebufferW = 0;
int framebufferH = 0;
int swapInterval = 1;

bool simulationRunning = false;
bool simulationFinished = true;

cFrequencyCounter freqCounterGraphics;
cFrequencyCounter freqCounterHaptics;
cThread* hapticsThread = nullptr;

//------------------------------------------------------------------------------
// SIMPLE SCENE PHYSICS
//------------------------------------------------------------------------------

struct PhysicsBody
{
    cMesh* mesh;
    cVector3d position;
    cVector3d velocity;
    double radius;
    double mass;
    double restitution;
};

struct SurfacePatch
{
    cMesh* mesh;
    const char* name;
    double grainSpacingMeters;
    double lraAmplitude;
};

vector<PhysicsBody> physicsBodies;
vector<SurfacePatch> surfacePatches;
PhysicsBody* selectedBody = nullptr;
cVector3d grabOffset(0.0, 0.0, 0.0);

// Read by the graphics thread; written by the haptics thread.
std::atomic<int> currentSurfaceIndex(-1);
std::atomic<double> currentTextureFrequencyHz(0.0);
std::atomic<double> currentTextureAmplitude(0.0);

//------------------------------------------------------------------------------
// FUNCTION DECLARATIONS
//------------------------------------------------------------------------------

void onWindowSizeCallback(GLFWwindow* a_window, int a_width, int a_height);
void onFrameBufferSizeCallback(GLFWwindow* a_window, int a_width, int a_height);
void onErrorCallback(int a_error, const char* a_description);
void onKeyCallback(GLFWwindow* a_window, int a_key, int a_scancode, int a_action, int a_mods);
void onWindowContentScaleCallback(GLFWwindow* a_window, float a_xscale, float a_yscale);
void renderGraphics(void);
void renderHaptics(void);
void close(void);

void createSceneObjects(double a_toolRadius);
void updatePhysics(double a_dt,
    const cVector3d& a_cursorPosition,
    const cVector3d& a_cursorVelocity,
    bool a_cursorCanPush);
void updateTextureFeedback(int a_surfaceIndex, const cVector3d& a_toolVelocity);
void updateManualTextureFeedback(const cVector3d& a_position,
    const cVector3d& a_velocity);
int findSurfaceUnderManualCursor(const cVector3d& a_position);

//------------------------------------------------------------------------------
// SMALL HELPERS
//------------------------------------------------------------------------------

static double dot3(const cVector3d& a, const cVector3d& b)
{
    return (a.x() * b.x() + a.y() * b.y() + a.z() * b.z());
}

static double clampValue(double value, double low, double high)
{
    return (std::max(low, std::min(value, high)));
}

//------------------------------------------------------------------------------
// MAIN
//------------------------------------------------------------------------------

int main(int argc, char* argv[])
{
    cout << endl;
    cout << "---------------------------------------------" << endl;
    cout << "CHAI3D - Dual-Modal Haptic Scene Prototype" << endl;
    cout << "---------------------------------------------" << endl;
    cout << "Controls when no haptic device is connected:" << endl;
    cout << "  I / K : move cursor in +X / -X" << endl;
    cout << "  L / J : move cursor in +Y / -Y" << endl;
    cout << "  O / U : move cursor in +Z / -Z" << endl;
    cout << "  F     : toggle full screen" << endl;
    cout << "  M     : toggle vertical mirroring" << endl;
    cout << "  Q/ESC : quit" << endl;
    cout << endl;

    //-------------------------------------------------------------------------
    // GLFW WINDOW
    //-------------------------------------------------------------------------

    if (!glfwInit())
    {
        cout << "Failed to initialize GLFW." << endl;
        cSleepMs(1000);
        return 1;
    }

    glfwSetErrorCallback(onErrorCallback);

    GLFWmonitor* monitor = glfwGetPrimaryMonitor();
    const GLFWvidmode* mode = glfwGetVideoMode(monitor);
    if (mode == nullptr)
    {
        cout << "Could not obtain monitor video mode." << endl;
        glfwTerminate();
        return 1;
    }

    windowW = static_cast<int>(0.8 * mode->height);
    windowH = static_cast<int>(0.5 * mode->height);
    int x = static_cast<int>(0.5 * (mode->width - windowW));
    int y = static_cast<int>(0.5 * (mode->height - windowH));

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_DOUBLEBUFFER, GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);
    glfwWindowHint(GLFW_STEREO, (stereoMode == C_STEREO_ACTIVE) ? GL_TRUE : GL_FALSE);



    window = glfwCreateWindow(windowW, windowH, "CHAI3D - Haptic Scene", nullptr, nullptr);
    if (!window)
    {
        cout << "Failed to create GLFW window." << endl;
        glfwTerminate();
        return 1;
    }

    glfwSetKeyCallback(window, onKeyCallback);
    glfwSetWindowSizeCallback(window, onWindowSizeCallback);
    glfwSetFramebufferSizeCallback(window, onFrameBufferSizeCallback);
    glfwSetWindowContentScaleCallback(window, onWindowContentScaleCallback);
    glfwGetFramebufferSize(window, &framebufferW, &framebufferH);
    glfwSetWindowPos(window, x, y);
    glfwSetWindowSize(window, windowW, windowH);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(swapInterval);

#ifdef GLEW_VERSION
    if (glewInit() != GLEW_OK)
    {
        cout << "Failed to initialize GLEW." << endl;
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }
#endif

    //-------------------------------------------------------------------------
    // WORLD, CAMERA, AND LIGHTING
    //-------------------------------------------------------------------------

    world = new cWorld();
    world->m_backgroundColor.setWhite();

    camera = new cCamera(world);
    world->addChild(camera);
    // Front-on view: keep the camera centred on X (no diagonal side angle),
    // with a small elevation so the tabletop remains visible.
    camera->set(cVector3d(0.0, -1.85, 0.58),
        cVector3d(0.0, 0.0, 0.16),
        cVector3d(0.0, 0.0, 1.0));
    camera->setClippingPlanes(0.01, 5.0);
    camera->setStereoMode(stereoMode);
    camera->setStereoEyeSeparation(0.03);
    camera->setStereoFocalLength(1.8);
    camera->setMirrorVertical(mirroredDisplay);

    light = new cSpotLight(world);
    world->addChild(light);
    light->setEnabled(true);
    light->setLocalPos(0.5, -0.7, 1.4);
    light->setDir(-0.2, 0.35, -1.0);
    light->setCutOffAngleDeg(55);

    //-------------------------------------------------------------------------
    // HAPTIC DEVICE (OPTIONAL FOR INITIAL SCENE TESTING)
    //-------------------------------------------------------------------------

    auto moteusArm = std::make_shared<cMoteusArmDevice>();
    // Start with dry-run enabled (0 Nm torque) to verify FK
    moteusArm->setDryRunMode(false);
    hapticDevice = moteusArm;

    if (hapticDevice && USE_NATIVE_HAPTIC_DEVICE)
    {
        cout << "Connecting to Moteus 3-DOF Arm via cToolCursor." << endl;
        tool = new cToolCursor(world);
        world->addChild(tool);
        tool->setHapticDevice(hapticDevice);
        tool->setWorkspaceRadius(0.60); // Scales physical 0.25 m radius across your 1.14 m table
        tool->setRadius(TOOL_RADIUS);
        tool->setShowContactPoints(true, false);
        tool->enableDynamicObjects(true);
        tool->setWaitForSmallForce(true);
        tool->start();
    }
    else
    {
        if (hapticDevice)
            cout << "A compatible device was detected, but native device mode is disabled for keyboard testing." << endl;
        else
            cout << "No CHAI3D haptic device detected." << endl;

        cout << "Keyboard-controlled end effector enabled." << endl;
        manualEndEffector = new cMesh();
        world->addChild(manualEndEffector);
        cCreateSphere(manualEndEffector, TOOL_RADIUS, 24, 24);
        manualEndEffector->m_material->setRedDark();
        manualEndEffector->setUseDisplayList(true);
        manualEndEffector->setLocalPos(manualCursorPosition);
    }

    //-------------------------------------------------------------------------
    // TABLE, WALL, TEXTURE PATCHES, AND DYNAMIC OBJECTS
    //-------------------------------------------------------------------------

    createSceneObjects(TOOL_RADIUS);

    //-------------------------------------------------------------------------
    // UI OVERLAY
    //-------------------------------------------------------------------------

    font = NEW_CFONT_CALIBRI_20();

    labelRates = new cLabel(font);
    labelRates->m_fontColor.setBlack();
    camera->m_frontLayer->addChild(labelRates);

    labelStatus = new cLabel(font);
    labelStatus->m_fontColor.setBlack();
    camera->m_frontLayer->addChild(labelStatus);

    background = new cBackground();
    camera->m_backLayer->addChild(background);
    background->setCornerColors(cColorf(1.0f, 1.0f, 1.0f),
        cColorf(1.0f, 1.0f, 1.0f),
        cColorf(0.88f, 0.90f, 0.94f),
        cColorf(0.88f, 0.90f, 0.94f));

    float contentScaleW = 1.0f;
    float contentScaleH = 1.0f;
    glfwGetWindowContentScale(window, &contentScaleW, &contentScaleH);
    viewport = new cViewport(camera, contentScaleW, contentScaleH);

    //-------------------------------------------------------------------------
    // START HAPTIC / PHYSICS THREAD
    //-------------------------------------------------------------------------

    simulationRunning = true;
    simulationFinished = false;
    hapticsThread = new cThread();
    hapticsThread->start(renderHaptics, CTHREAD_PRIORITY_HAPTICS);
    atexit(close);

    //-------------------------------------------------------------------------
    // GRAPHICS LOOP
    //-------------------------------------------------------------------------

    while (!glfwWindowShouldClose(window))
    {
        renderGraphics();
        glfwPollEvents();
    }

    glfwDestroyWindow(window);
    window = nullptr;
    glfwTerminate();
    return 0;
}

//------------------------------------------------------------------------------
// SCENE CREATION
//------------------------------------------------------------------------------

void createSceneObjects(double a_toolRadius)
{
    // Visual tabletop. Haptics are provided by the three separate top patches
    // below, rather than by this solid box, so the contact surfaces do not overlap.

    const double tableHalfX = 0.9;            // 0.75 (was 0.57)
    const double tableHalfY = 0.60;                    // was 0.47
    const double patchHalfY = tableHalfY - 0.04;       // same 0.04 margin as before
    const double wallThickness = 0.03;
    const double wallHeight = 0.64;                    // back was 0.50, sides were 0.24
    const double roofThickness = 0.04;

    cMesh* table = new cMesh();
    world->addChild(table);
    cCreateBox(table, 2.0 * tableHalfX, 2.0 * tableHalfY, 0.04,
        cVector3d(0.0, 0.0, -0.02), cIdentity3d());
    table->m_material->setGrayGainsboro();
    table->setHapticEnabled(false);
    table->setUseDisplayList(true);

    // Back wall: a haptically collidable mesh.
    cMesh* wall = new cMesh();
    world->addChild(wall);
    cCreateBox(wall, 2.0 * tableHalfX, wallThickness, wallHeight,
        cVector3d(0.0, patchHalfY + wallThickness * 0.5, wallHeight * 0.5),
        cIdentity3d());
    wall->m_material->setBlueCornflower();
    wall->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
    wall->createAABBCollisionDetector(a_toolRadius);
    wall->setUseDisplayList(true);

    // Left and right side walls. Their inside faces align with the physics
    // boundaries below so the balls visibly bounce instead of rolling off.
    const double sideWallThickness = 0.03;
    const double sideWallHeight = 0.64;
    const double sideWallCenterX = TABLE_HALF_X - sideWallThickness * 0.5;
    const double sideWallYLength = 2.0 * tableHalfY;
    for (int side = -1; side <= 1; side += 2)
    {
        cMesh* sideWall = new cMesh();
        world->addChild(sideWall);
        cCreateBox(sideWall, sideWallThickness, sideWallYLength, sideWallHeight,
            cVector3d(side * sideWallCenterX, 0.0, sideWallHeight * 0.5),
            cIdentity3d());
        sideWall->m_material->setBlueCornflower();
        sideWall->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
        sideWall->createAABBCollisionDetector(a_toolRadius);
        sideWall->setUseDisplayList(true);
    }
    // Three adjacent polygon-mesh surface strips. Each uses the same geometric
    // floor height but has different friction and stick-slip parameters.
    // Grain spacing is the virtual texture wavelength used later for
    // f_texture = tangential_speed / grain_spacing when driving the LRA.
    const double patchWidth = 0.65;
    const double patchLength = 0.86;
    const double patchZ = 0.001;

    const double patchCenters[3] = { -0.38, 0.0, 0.38 };
    const char* patchNames[3] = { "COARSE", "MEDIUM", "FINE" };
    const double grainSpacing[3] = { 0.0020, 0.0010, 0.0005 };
    const double lraAmplitude[3] = { 0.65, 0.45, 0.25 };
    const double staticFriction[3] = { 0.90, 0.55, 0.30 };
    const double dynamicFriction[3] = { 0.70, 0.40, 0.20 };
    const double stickSlipForce[3] = { 2.0, 1.1, 0.5 };
    const double stickSlipStiffness[3] = { 900.0, 600.0, 300.0 };

    for (int i = 0; i < 3; ++i)
    {
        cMesh* patch = new cMesh();
        world->addChild(patch);
        cCreatePlane(patch, patchWidth, patchLength,
            cVector3d(patchCenters[i], 0.0, patchZ), cIdentity3d());

        if (i == 0) { patch->m_material->setColorf(0.90f, 0.48f, 0.42f); }
        else if (i == 1) { patch->m_material->setColorf(0.45f, 0.78f, 0.48f); }
        else { patch->m_material->setColorf(0.42f, 0.62f, 0.90f); }

        patch->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
        //patch->m_material->setUseHapticFriction(true);
        patch->m_material->setStaticFriction(staticFriction[i]);
        patch->m_material->setDynamicFriction(dynamicFriction[i]);
        //patch->createEffectStickSlip();
        patch->m_material->setStickSlipForceMax(stickSlipForce[i]);
        patch->m_material->setStickSlipStiffness(stickSlipStiffness[i]);

        patch->createAABBCollisionDetector(a_toolRadius);
        patch->setUseDisplayList(true);

        SurfacePatch surface;
        surface.mesh = patch;
        surface.name = patchNames[i];
        surface.grainSpacingMeters = grainSpacing[i];
        surface.lraAmplitude = lraAmplitude[i];
        surfacePatches.push_back(surface);
    }

    // Gravity-driven balls. The simple body state is integrated in renderHaptics;
    // each mesh also has an AABB collision detector so the haptic cursor can
    // contact it using CHAI3D's proxy algorithm.
    const double ballRadii[3] = { 0.040, 0.035, 0.045 };
    const cVector3d initialPositions[3] = {
        cVector3d(-0.30, -0.16, 0.34),
        cVector3d(-0.05, -0.10, 0.46),
        cVector3d(0.25, -0.18, 0.39)
    };
    const double initialVelocities[3][3] = {
        { 0.10,  0.00, 0.00 },
        {-0.04,  0.02, 0.00 },
        { 0.00,  0.05, 0.00 }
    };

    for (int i = 0; i < 3; ++i)
    {
        PhysicsBody body;
        body.mesh = new cMesh();
        world->addChild(body.mesh);
        cCreateSphere(body.mesh, ballRadii[i], 28, 28);
        body.mesh->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
        if (i == 0) { body.mesh->m_material->setRedDark(); }
        else if (i == 1) { body.mesh->m_material->setGreenForest(); }
        else { body.mesh->m_material->setBlueCornflower(); }
        body.mesh->createAABBCollisionDetector(a_toolRadius);
        body.mesh->setUseDisplayList(true);

        body.position = initialPositions[i];
        body.velocity.set(initialVelocities[i][0],
            initialVelocities[i][1],
            initialVelocities[i][2]);
        body.radius = ballRadii[i];
        body.mass = (i == 1) ? 0.08 : 0.12;
        body.restitution = 0.42;
        body.mesh->setLocalPos(body.position);
        physicsBodies.push_back(body);
    }
}

//------------------------------------------------------------------------------
// SURFACE TEXTURE FREQUENCY CALCULATION
//------------------------------------------------------------------------------

void updateTextureFeedback(int a_surfaceIndex, const cVector3d& a_toolVelocity)
{
    if (a_surfaceIndex < 0 || a_surfaceIndex >= static_cast<int>(surfacePatches.size()))
    {
        currentSurfaceIndex.store(-1);
        currentTextureFrequencyHz.store(0.0);
        currentTextureAmplitude.store(0.0);
        return;
    }

    const SurfacePatch& patch = surfacePatches[a_surfaceIndex];

    // The table patches are horizontal, so only tangential (X/Y) motion
    // contributes to the virtual grain-crossing rate.
    const double tangentialSpeed = std::sqrt(
        a_toolVelocity.x() * a_toolVelocity.x() +
        a_toolVelocity.y() * a_toolVelocity.y());

    // A grain spacing is treated as a spatial wavelength:
    // f [Hz] = sliding speed [m/s] / wavelength [m].
    double frequency = 0.0;
    double amplitude = 0.0;
    if (tangentialSpeed > 0.002)
    {
        frequency = clampValue(tangentialSpeed / patch.grainSpacingMeters, 0.0, 300.0);
        amplitude = patch.lraAmplitude;
    }

    currentSurfaceIndex.store(a_surfaceIndex);
    currentTextureFrequencyHz.store(frequency);
    currentTextureAmplitude.store(amplitude);
}

int findSurfaceUnderManualCursor(const cVector3d& a_position)
{
    if (a_position.z() > 0.06 || a_position.y() < -0.43 || a_position.y() > 0.43)
    {
        return -1;
    }

    for (int i = 0; i < 3; ++i)
    {
        const double centerX = (i - 1) * 0.38;
        if (std::fabs(a_position.x() - centerX) <= 0.19)
        {
            return i;
        }
    }
    return -1;
}

void updateManualTextureFeedback(const cVector3d& a_position,
    const cVector3d& a_velocity)
{
    updateTextureFeedback(findSurfaceUnderManualCursor(a_position), a_velocity);
}

//------------------------------------------------------------------------------
// BASIC RIGID-BODY UPDATE
//------------------------------------------------------------------------------

void updatePhysics(double a_dt,
    const cVector3d& a_cursorPosition,
    const cVector3d& a_cursorVelocity,
    bool a_cursorCanPush)
{
    const double dt = clampValue(a_dt, 0.0001, 0.01);
    // Inner faces of the visible side walls.
    const double sideWallInnerX = TABLE_HALF_X - 0.03;
    const double tableMinX = -sideWallInnerX;
    const double tableMaxX = sideWallInnerX;
    const double tableFront = TABLE_FRONT_Y;
    const double wallFront = WALL_FRONT_Y;

    for (size_t i = 0; i < physicsBodies.size(); ++i)
    {
        PhysicsBody& body = physicsBodies[i];

        // A selected body follows the haptic cursor and is not integrated by gravity.
        if (&body == selectedBody)
        {
            body.mesh->setLocalPos(body.position);
            continue;
        }

        // Semi-implicit Euler integration.
        body.velocity.set(body.velocity.x(),
            body.velocity.y(),
            body.velocity.z() - GRAVITY * dt);
        body.position.set(body.position.x() + body.velocity.x() * dt,
            body.position.y() + body.velocity.y() * dt,
            body.position.z() + body.velocity.z() * dt);

        // Table contact and bounce.
        const double floorCenterZ = TABLE_TOP_Z + body.radius;
        if (body.position.z() < floorCenterZ)
        {
            body.position.set(body.position.x(), body.position.y(), floorCenterZ);
            if (body.velocity.z() < 0.0)
            {
                body.velocity.set(body.velocity.x(), body.velocity.y(),
                    -body.velocity.z() * body.restitution);
            }
            body.velocity.set(body.velocity.x() * 0.985,
                body.velocity.y() * 0.985,
                body.velocity.z());
            if (std::fabs(body.velocity.z()) < 0.06)
            {
                body.velocity.set(body.velocity.x(), body.velocity.y(), 0.0);
            }
        }

        // Back wall contact. The front face of the wall is at WALL_FRONT_Y.
        if (body.position.y() + body.radius > wallFront)
        {
            body.position.set(body.position.x(), wallFront - body.radius, body.position.z());
            if (body.velocity.y() > 0.0)
            {
                body.velocity.set(body.velocity.x(), -body.velocity.y() * body.restitution,
                    body.velocity.z());
            }
        }

        // Keep the demo objects on the tabletop instead of allowing them to fall
        // off the left, right, or front edges (these are simple invisible limits).
        if (body.position.x() - body.radius < tableMinX)
        {
            body.position.set(tableMinX + body.radius, body.position.y(), body.position.z());
            if (body.velocity.x() < 0.0)
                body.velocity.set(-body.velocity.x() * body.restitution, body.velocity.y(), body.velocity.z());
        }
        if (body.position.x() + body.radius > tableMaxX)
        {
            body.position.set(tableMaxX - body.radius, body.position.y(), body.position.z());
            if (body.velocity.x() > 0.0)
                body.velocity.set(-body.velocity.x() * body.restitution, body.velocity.y(), body.velocity.z());
        }
        if (body.position.y() - body.radius < tableFront)
        {
            body.position.set(body.position.x(), tableFront + body.radius, body.position.z());
            if (body.velocity.y() < 0.0)
                body.velocity.set(body.velocity.x(), -body.velocity.y() * body.restitution, body.velocity.z());
        }
    }

    // Simple sphere-sphere collision response so the falling objects can collide
    // with one another as well as with the table and wall.
    for (size_t i = 0; i < physicsBodies.size(); ++i)
    {
        for (size_t j = i + 1; j < physicsBodies.size(); ++j)
        {
            PhysicsBody& a = physicsBodies[i];
            PhysicsBody& b = physicsBodies[j];
            if (&a == selectedBody || &b == selectedBody) continue;

            double dx = a.position.x() - b.position.x();
            double dy = a.position.y() - b.position.y();
            double dz = a.position.z() - b.position.z();
            double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double minDistance = a.radius + b.radius;

            if (distance < minDistance)
            {
                if (distance < 1e-8)
                {
                    dx = 1.0; dy = 0.0; dz = 0.0;
                    distance = 1.0;
                }

                const double nx = dx / distance;
                const double ny = dy / distance;
                const double nz = dz / distance;
                const double overlap = minDistance - distance;
                const double invMassA = 1.0 / a.mass;
                const double invMassB = 1.0 / b.mass;
                const double invMassSum = invMassA + invMassB;

                // Separate the spheres proportionally to their inverse masses.
                a.position.set(a.position.x() + nx * overlap * (invMassA / invMassSum),
                    a.position.y() + ny * overlap * (invMassA / invMassSum),
                    a.position.z() + nz * overlap * (invMassA / invMassSum));
                b.position.set(b.position.x() - nx * overlap * (invMassB / invMassSum),
                    b.position.y() - ny * overlap * (invMassB / invMassSum),
                    b.position.z() - nz * overlap * (invMassB / invMassSum));

                const double relativeNormalVelocity =
                    (a.velocity.x() - b.velocity.x()) * nx +
                    (a.velocity.y() - b.velocity.y()) * ny +
                    (a.velocity.z() - b.velocity.z()) * nz;

                if (relativeNormalVelocity < 0.0)
                {
                    const double e = std::min(a.restitution, b.restitution);
                    const double impulse = -(1.0 + e) * relativeNormalVelocity / invMassSum;
                    a.velocity.set(a.velocity.x() + impulse * invMassA * nx,
                        a.velocity.y() + impulse * invMassA * ny,
                        a.velocity.z() + impulse * invMassA * nz);
                    b.velocity.set(b.velocity.x() - impulse * invMassB * nx,
                        b.velocity.y() - impulse * invMassB * ny,
                        b.velocity.z() - impulse * invMassB * nz);
                }
            }
        }
    }

    // The cursor pushes free bodies. The CHAI3D proxy still computes the actual
    // contact force; this small impulse/penetration correction makes the visual
    // balls respond to the cursor as well.
    if (a_cursorCanPush && selectedBody == nullptr)
    {
        for (size_t i = 0; i < physicsBodies.size(); ++i)
        {
            PhysicsBody& body = physicsBodies[i];
            double dx = body.position.x() - a_cursorPosition.x();
            double dy = body.position.y() - a_cursorPosition.y();
            double dz = body.position.z() - a_cursorPosition.z();
            double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double minDistance = body.radius + TOOL_RADIUS;

            if (distance < minDistance)
            {
                if (distance < 1e-8)
                {
                    dx = 0.0; dy = 0.0; dz = 1.0;
                    distance = 1.0;
                }
                const double nx = dx / distance;
                const double ny = dy / distance;
                const double nz = dz / distance;

                body.position.set(a_cursorPosition.x() + nx * minDistance,
                    a_cursorPosition.y() + ny * minDistance,
                    a_cursorPosition.z() + nz * minDistance);

                const double approachSpeed = dot3(a_cursorVelocity, cVector3d(nx, ny, nz));
                if (approachSpeed > 0.0)
                {
                    body.velocity.set(body.velocity.x() + nx * approachSpeed * 0.85,
                        body.velocity.y() + ny * approachSpeed * 0.85,
                        body.velocity.z() + nz * approachSpeed * 0.85);
                }
            }
        }
    }

    // Synchronize the visual meshes with the simulated body state.
    for (size_t i = 0; i < physicsBodies.size(); ++i)
    {
        physicsBodies[i].mesh->setLocalPos(physicsBodies[i].position);
    }
}

//------------------------------------------------------------------------------
// WINDOW CALLBACKS
//------------------------------------------------------------------------------

void onWindowSizeCallback(GLFWwindow* a_window, int a_width, int a_height)
{
    windowW = a_width;
    windowH = a_height;
    renderGraphics();
}

void onFrameBufferSizeCallback(GLFWwindow* a_window, int a_width, int a_height)
{
    framebufferW = a_width;
    framebufferH = a_height;
}

void onWindowContentScaleCallback(GLFWwindow* a_window, float a_xscale, float a_yscale)
{
    if (viewport != nullptr)
    {
        viewport->setContentScale(a_xscale, a_yscale);
    }
}

void onErrorCallback(int a_error, const char* a_description)
{
    cout << "GLFW error " << a_error << ": " << a_description << endl;
}

void onKeyCallback(GLFWwindow* a_window, int a_key, int a_scancode, int a_action, int a_mods)
{
    if (a_action != GLFW_PRESS && a_action != GLFW_REPEAT) return;

    if (a_key == GLFW_KEY_ESCAPE || a_key == GLFW_KEY_Q)
    {
        glfwSetWindowShouldClose(a_window, GLFW_TRUE);
        return;
    }

    if (a_key == GLFW_KEY_F)
    {
        fullscreen = !fullscreen;
        GLFWmonitor* monitor = glfwGetPrimaryMonitor();
        const GLFWvidmode* mode = glfwGetVideoMode(monitor);
        if (fullscreen)
        {
            glfwSetWindowMonitor(window, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
        }
        else
        {
            int w = static_cast<int>(0.8 * mode->height);
            int h = static_cast<int>(0.5 * mode->height);
            int x = static_cast<int>(0.5 * (mode->width - w));
            int y = static_cast<int>(0.5 * (mode->height - h));
            glfwSetWindowMonitor(window, nullptr, x, y, w, h, mode->refreshRate);
        }
        glfwSwapInterval(swapInterval);
        return;
    }

    if (a_key == GLFW_KEY_M)
    {
        mirroredDisplay = !mirroredDisplay;
        if (camera != nullptr) camera->setMirrorVertical(mirroredDisplay);
        return;
    }

    // Keyboard cursor controls are active in this prototype build. Native device
    // mode is disabled above so a detected device cannot silently steal input.
    if (!USE_NATIVE_HAPTIC_DEVICE || tool == nullptr)
    {
        const double step = 0.01;
        std::lock_guard<std::mutex> lock(manualCursorMutex);
        double px = manualCursorPosition.x();
        double py = manualCursorPosition.y();
        double pz = manualCursorPosition.z();

        if (a_key == GLFW_KEY_I) px += step;
        if (a_key == GLFW_KEY_K) px -= step;
        if (a_key == GLFW_KEY_L) py += step;
        if (a_key == GLFW_KEY_J) py -= step;
        if (a_key == GLFW_KEY_O) pz += step;
        if (a_key == GLFW_KEY_U) pz -= step;

        px = clampValue(px, -0.52, 0.52);
        py = clampValue(py, -0.42, 0.42);
        pz = clampValue(pz, 0.025, 0.55);
        manualCursorPosition.set(px, py, pz);
    }
}

//------------------------------------------------------------------------------
// CLEANUP
//------------------------------------------------------------------------------

void close(void)
{
    simulationRunning = false;
    while (!simulationFinished) cSleepMs(10);

    if (tool != nullptr)
    {
        tool->stop();
    }

    delete hapticsThread;
    hapticsThread = nullptr;

    delete world;
    world = nullptr;

    delete handler;
    handler = nullptr;
}

//------------------------------------------------------------------------------
// GRAPHICS RENDERING
//------------------------------------------------------------------------------

void renderGraphics(void)
{
    if (viewport == nullptr || world == nullptr) return;

    const int displayW = viewport->getDisplayWidth();
    const int displayH = viewport->getDisplayHeight();
    (void)displayH;

    if (labelRates != nullptr)
    {
        labelRates->setText(cStr(freqCounterGraphics.getFrequency(), 0) + " Hz graphics / " +
            cStr(freqCounterHaptics.getFrequency(), 0) + " Hz haptics");
        labelRates->setLocalPos(static_cast<int>(0.5 * (displayW - labelRates->getWidth())), 12);
    }

    if (labelStatus != nullptr)
    {
        const int surfaceIndex = currentSurfaceIndex.load();
        string status;
        if (tool == nullptr)
        {
            status = "Keyboard cursor: I/K X, J/L Y, U/O Z (10 mm per key press)";
        }
        else
        {
            status = "Move over a surface patch; press the device button to grab/release a ball";
        }

        if (surfaceIndex >= 0 && surfaceIndex < static_cast<int>(surfacePatches.size()))
        {
            status += " | " + string(surfacePatches[surfaceIndex].name);
            status += " | LRA target: " + cStr(currentTextureFrequencyHz.load(), 1) + " Hz";
            status += " | amplitude: " + cStr(currentTextureAmplitude.load(), 2);
        }
        else
        {
            status += " | no texture contact";
        }

        labelStatus->setText(status);
        labelStatus->setLocalPos(12, 36);
    }

    viewport->renderView(framebufferW, framebufferH);
    glFinish();

    GLenum error = glGetError();
    if (error != GL_NO_ERROR)
    {
        cout << "OpenGL error: " << gluErrorString(error) << endl;
    }

    glfwSwapBuffers(window);
    freqCounterGraphics.signal(1);
}

//------------------------------------------------------------------------------
// HAPTICS AND PHYSICS THREAD
//------------------------------------------------------------------------------

void renderHaptics(void)
{
    using clock_type = std::chrono::steady_clock;
    auto previousTime = clock_type::now();
    cVector3d previousManualPosition;
    {
        std::lock_guard<std::mutex> lock(manualCursorMutex);
        previousManualPosition = manualCursorPosition;
    }

    while (simulationRunning)
    {
        const auto now = clock_type::now();
        double dt = std::chrono::duration<double>(now - previousTime).count();
        previousTime = now;
        dt = clampValue(dt, 0.0001, 0.01);

        freqCounterHaptics.signal(1);
        world->computeGlobalPositions(true);

        if (tool != nullptr)
        {
            // Standard CHAI3D device -> proxy -> interaction force sequence.
            tool->updateFromDevice();
            tool->computeInteractionForces();

            const cVector3d cursorPosition = tool->getDeviceGlobalPos();
            const cVector3d cursorVelocity = tool->getDeviceGlobalLinVel();

            // Find which texture patch the proxy is touching, if any.
            int touchingSurface = -1;
            if (tool->m_hapticPoint != nullptr)
            {
                const unsigned int numEvents = tool->m_hapticPoint->getNumCollisionEvents();
                for (unsigned int eventIndex = 0; eventIndex < numEvents; ++eventIndex)
                {
                    cCollisionEvent* event = tool->m_hapticPoint->getCollisionEvent(eventIndex);
                    if (event == nullptr) continue;
                    for (int patchIndex = 0; patchIndex < static_cast<int>(surfacePatches.size()); ++patchIndex)
                    {
                        if (event->m_object == surfacePatches[patchIndex].mesh)
                        {
                            touchingSurface = patchIndex;
                            break;
                        }
                    }
                    if (touchingSurface >= 0) break;
                }
            }
            updateTextureFeedback(touchingSurface, cursorVelocity);

            // Pick up a falling ball while the device switch is held. Releasing
            // the switch returns it to gravity simulation with its last velocity.
            const bool buttonPressed = tool->getUserSwitch(0);
            if (selectedBody == nullptr && buttonPressed && tool->m_hapticPoint != nullptr)
            {
                const unsigned int numEvents = tool->m_hapticPoint->getNumCollisionEvents();
                for (unsigned int eventIndex = 0; eventIndex < numEvents && selectedBody == nullptr; ++eventIndex)
                {
                    cCollisionEvent* event = tool->m_hapticPoint->getCollisionEvent(eventIndex);
                    if (event == nullptr) continue;
                    for (size_t bodyIndex = 0; bodyIndex < physicsBodies.size(); ++bodyIndex)
                    {
                        if (event->m_object == physicsBodies[bodyIndex].mesh)
                        {
                            selectedBody = &physicsBodies[bodyIndex];
                            grabOffset.set(selectedBody->position.x() - cursorPosition.x(),
                                selectedBody->position.y() - cursorPosition.y(),
                                selectedBody->position.z() - cursorPosition.z());
                            selectedBody->velocity.zero();
                            break;
                        }
                    }
                }
            }

            if (selectedBody != nullptr)
            {
                if (buttonPressed)
                {
                    selectedBody->position.set(cursorPosition.x() + grabOffset.x(),
                        cursorPosition.y() + grabOffset.y(),
                        cursorPosition.z() + grabOffset.z());
                    selectedBody->velocity.set(
                        (selectedBody->position.x() - selectedBody->mesh->getLocalPos().x()) / dt,
                        (selectedBody->position.y() - selectedBody->mesh->getLocalPos().y()) / dt,
                        (selectedBody->position.z() - selectedBody->mesh->getLocalPos().z()) / dt);
                    selectedBody->mesh->setLocalPos(selectedBody->position);
                    tool->setDeviceGlobalForce(0.0, 0.0, 0.0);
                }
                else
                {
                    selectedBody = nullptr;
                }
            }

            updatePhysics(dt, cursorPosition, cursorVelocity, true);
            tool->applyToDevice();
        }
        else
        {
            cVector3d cursorPosition;
            {
                std::lock_guard<std::mutex> lock(manualCursorMutex);
                cursorPosition = manualCursorPosition;
            }

            cVector3d cursorVelocity;
            cursorVelocity.set((cursorPosition.x() - previousManualPosition.x()) / dt,
                (cursorPosition.y() - previousManualPosition.y()) / dt,
                (cursorPosition.z() - previousManualPosition.z()) / dt);
            previousManualPosition = cursorPosition;

            if (manualEndEffector != nullptr)
            {
                manualEndEffector->setLocalPos(cursorPosition);
            }

            updateManualTextureFeedback(cursorPosition, cursorVelocity);
            updatePhysics(dt, cursorPosition, cursorVelocity, true);

            // Keep the fallback simulation from consuming an entire CPU core.
            cSleepMs(1);
        }
    }

    simulationFinished = true;
}

//------------------------------------------------------------------------------
