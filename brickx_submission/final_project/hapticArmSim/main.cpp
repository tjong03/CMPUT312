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
#include "ArduinoHaptic.h"
#include "Platform.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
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

// Serial ports. Defaults are COM3/COM4 on Windows and /dev/ttyACM0 / /dev/ttyACM1 on Linux.
// Override on the command line:  --arm-port <port>  --arduino-port <port|none>
// (On Linux, /dev/serial/by-id/... paths are stable across reboots.)
string ARM_PORT = platform::defaultArmPort();         // mjbots fdcanusb
string ARDUINO_PORT = platform::defaultArduinoPort(); // Arduino (DRV2605 vibration driver)
ArduinoHaptic arduino;

// Meshes that trigger a one-shot tap on first contact (walls + floor patches).
// Order: [0] back wall, [1] left wall, [2] right wall, [3..5] floor strips.
vector<cMesh*> wallMeshes;
// Set by the haptics thread when contact begins; consumed by the graphics thread.
std::atomic<bool> wallHitPending(false);
std::atomic<bool> surfaceContact(false);

//------------------------------------------------------------------------------
// SCENE CONSTANTS (metres)
//------------------------------------------------------------------------------

const double TABLE_HALF_X = 0.50;
const double TABLE_HALF_Y = 0.43;
const double TABLE_CENTER_Y = -0.20;

const double TABLE_FRONT_Y = TABLE_CENTER_Y - TABLE_HALF_Y; // -0.63
const double TABLE_BACK_Y = TABLE_CENTER_Y + TABLE_HALF_Y;  //  0.23

const double WALL_THICKNESS = 0.03;
const double WALL_FRONT_Y = TABLE_BACK_Y - WALL_THICKNESS;  //  0.20

const double TABLE_TOP_Z = -0.10;

const double TOOL_RADIUS = 0.015;
const double GRAVITY = 9.81;

// Conservative starting stiffness. Increase only after testing the device and
// confirming its force/torque limits and workspace scaling.
const double INITIAL_HAPTIC_STIFFNESS = 50.0;

// When true, the CHAI3D haptic device (Moteus arm) drives the cursor.
// Set to false to test with the keyboard controls instead.
const bool USE_NATIVE_HAPTIC_DEVICE = true;

// tetures:
const char* BACK_WALL_IMG = "bee.jpg";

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
    cVector3d halfExtents;   // half box size along X, Y, Z (used for wall/table contact)
    double radius;           // bounding-sphere radius (used for box-box and cursor contact)
    double mass;
    double restitution;
};

struct SurfacePatch
{
    cMesh* mesh;
    const char* name;
    double grainSpacingMeters;
    double lraAmplitude;
    int normalAxis = 2;      // axis pointing out of the surface: 0 = X, 1 = Y, 2 = Z
};

vector<PhysicsBody> physicsBodies;
vector<SurfacePatch> surfacePatches;   // [0..2] floor strips, [3..5] walls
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
    for (int i = 1; i < argc; ++i)
    {
        const string arg = argv[i];
        if (arg == "--arm-port" && i + 1 < argc)          ARM_PORT = argv[++i];
        else if (arg == "--arduino-port" && i + 1 < argc) ARDUINO_PORT = argv[++i];
        else if (arg == "--help" || arg == "-h")
        {
            cout << "Usage: " << argv[0] << " [--arm-port <port>] [--arduino-port <port|none>]\n"
                << "  --arm-port      fdcanusb port    (default " << ARM_PORT << ")\n"
                << "  --arduino-port  Arduino port     (default " << ARDUINO_PORT << ", 'none' to disable)\n";
            return 0;
        }
        else
        {
            cout << "Unknown argument: " << arg << " (try --help)" << endl;
            return 1;
        }
    }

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

    auto moteusArm = std::make_shared<cMoteusArmDevice>(0, ARM_PORT);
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
    // ARDUINO (vibration) - opened exactly once
    //-------------------------------------------------------------------------

    if (ARDUINO_PORT == "none")
        cout << "Arduino vibration disabled (--arduino-port none)." << endl;
    else if (!arduino.open(ARDUINO_PORT))
        cout << "Could not open Arduino port " << ARDUINO_PORT << ": " << arduino.lastError() << endl;
    else
        cout << "Arduino connected on " << ARDUINO_PORT << endl;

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
    // ============================================================
    // 1. SCENE DIMENSIONS
    // ============================================================

    const double tableHalfX = 0.5;  // Wider left and right
    const double tableHalfY = 0.43;  // Match the patch length
    const double tableCenterY = -0.2; // Align front and back edges
    const double tableThickness = 0.04;
    const double sceneOffsetZ = -0.10;
    const double wallThickness = 0.03;
    const double wallHeight = 0.64;

    // ============================================================
    // 2. TABLETOP
    // ============================================================

    cMesh* table = new cMesh();
    world->addChild(table);

    cCreateBox(
        table,
        2.0 * tableHalfX,
        2.0 * tableHalfY,
        tableThickness,
        cVector3d(0.0, tableCenterY, sceneOffsetZ - tableThickness / 2.0),
        cIdentity3d()
    );

    table->m_material->setGrayGainsboro();
    table->setHapticEnabled(false);
    table->setUseDisplayList(true);


    // ============================================================
    // 3. BACK WALL
    // ============================================================

    cMesh* backWall = new cMesh();
    world->addChild(backWall);

    cCreateBox(
        backWall,
        2.0 * tableHalfX,
        wallThickness,
        wallHeight,
        cVector3d(
            0.0,
            tableCenterY + tableHalfY - wallThickness / 2.0,
            sceneOffsetZ + wallHeight / 2.0
        ),
        cIdentity3d()
    );

    backWall->m_material->setWhite();
    cTexture2dPtr wallTex = cTexture2d::create();
    if (wallTex->loadFromFile(BACK_WALL_IMG)) {
        backWall->setTexture(wallTex);
        backWall->setUseTexture(true);
    }
    else {
        backWall->m_material->setBlueCornflower();
    }
    backWall->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
    backWall->createAABBCollisionDetector(a_toolRadius);
    backWall->setUseDisplayList(true);
    wallMeshes.push_back(backWall);          // wallMeshes[0]


    // ============================================================
    // 4. LEFT AND RIGHT SIDE WALLS
    // ============================================================

    const double sideWallCenterX = tableHalfX - wallThickness / 2.0;
    const double sideWallYLength = 2.0 * tableHalfY;

    for (int side = -1; side <= 1; side += 2)
    {
        cMesh* sideWall = new cMesh();
        world->addChild(sideWall);

        cCreateBox(
            sideWall,
            wallThickness,
            sideWallYLength,
            wallHeight,
            cVector3d(
                side * sideWallCenterX,
                tableCenterY,
                sceneOffsetZ + wallHeight / 2.0
            ),
            cIdentity3d()
        );

        sideWall->m_material->setBlueCornflower();
        sideWall->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
        sideWall->createAABBCollisionDetector(a_toolRadius);
        sideWall->setUseDisplayList(true);
        wallMeshes.push_back(sideWall);      // wallMeshes[1] = left, [2] = right
    }


    // ============================================================
    // 5. SURFACE PATCHES
    // ============================================================

    // Three adjacent surface patches with different friction and
    // virtual texture properties.

    const double patchWidth = (2.0 * tableHalfX) / 3.0;
    const double patchLength = 2.0 * tableHalfY;
    const double patchZ = 0.001;

    const double patchCenters[3] = {
        -tableHalfX + patchWidth / 2.0,
         0.0,
         tableHalfX - patchWidth / 2.0
    };

    const char* patchNames[3] = {
        "COARSE",
        "MEDIUM",
        "FINE"
    };

    // Roughness: bigger spacing = slower pulses (coarse), smaller = faster (fine)
    const double grainSpacing[3] = {
       0.0060,   // COARSE
       0.0030,   // MEDIUM
       0.0015    // FINE
    };

    // Strength per strip, 0.0 to 1.0
    const double lraAmplitude[3] = {
        1.00,     // COARSE: strongest
        0.70,
        0.40      // FINE: gentlest
    };

    // Friction properties
    const double staticFriction[3] = {
        0.90,
        0.55,
        0.30
    };

    const double dynamicFriction[3] = {
        0.70,
        0.40,
        0.20
    };

    // Stick-slip properties
    const double stickSlipForce[3] = {
        2.0,
        1.1,
        0.5
    };

    const double stickSlipStiffness[3] = {
        900.0,
        600.0,
        300.0
    };

    for (int i = 0; i < 3; ++i)
    {
        cMesh* patch = new cMesh();
        world->addChild(patch);

        cCreatePlane(
            patch,
            patchWidth,
            patchLength,
            cVector3d(patchCenters[i], tableCenterY, sceneOffsetZ + patchZ),
            cIdentity3d()
        );

        // Patch colors
        if (i == 0)
        {
            patch->m_material->setColorf(0.90f, 0.48f, 0.42f);
        }
        else if (i == 1)
        {
            patch->m_material->setColorf(0.45f, 0.78f, 0.48f);
        }
        else
        {
            patch->m_material->setColorf(0.42f, 0.62f, 0.90f);
        }

        // Haptic properties
        patch->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
        // patch->m_material->setUseHapticFriction(true);

        patch->m_material->setStaticFriction(staticFriction[i]);
        patch->m_material->setDynamicFriction(dynamicFriction[i]);

        // patch->createEffectStickSlip();

        patch->m_material->setStickSlipForceMax(stickSlipForce[i]);
        patch->m_material->setStickSlipStiffness(stickSlipStiffness[i]);

        // Collision detection
        patch->createAABBCollisionDetector(a_toolRadius);
        patch->setUseDisplayList(true);
        wallMeshes.push_back(patch);   // floor also triggers the contact tap

        // Store surface properties (horizontal surface: normal is Z)
        SurfacePatch surface;
        surface.mesh = patch;
        surface.name = patchNames[i];
        surface.grainSpacingMeters = grainSpacing[i];
        surface.lraAmplitude = lraAmplitude[i];
        surface.normalAxis = 2;

        surfacePatches.push_back(surface);
    }

    // ---- Walls also vibrate when you slide along them ----
    // wallMeshes[0] = back wall, [1] = left wall, [2] = right wall
    for (int w = 0; w < 3; ++w)
    {
        SurfacePatch s;
        s.mesh = wallMeshes[w];
        s.name = (w == 0) ? "BACK WALL" : (w == 1) ? "LEFT WALL" : "RIGHT WALL";
        s.grainSpacingMeters = 0.0040;   // wall roughness (bigger = slower pulses)
        s.lraAmplitude = 0.80;           // wall strength, 0.0 to 1.0
        s.normalAxis = (w == 0) ? 1 : 0; // back wall faces Y, side walls face X
        surfacePatches.push_back(s);
    }


    // ============================================================
    // 6. BOX DIMENSIONS AND INITIAL CONDITIONS
    // ============================================================

    const cVector3d boxSizes[2] = {
        cVector3d(0.14, 0.14, 0.12),  // Small box
        cVector3d(0.20, 0.18, 0.15)   // Large box
    };

    const cVector3d initialPositions[2] = {
        cVector3d(0.08, -0.5, sceneOffsetZ + 0.08),    // Large box
        cVector3d(-0.08, -0.5, sceneOffsetZ + 0.08),  // Small box

    };

    const double initialVelocities[2][3] = {
        { 0.10,  0.00, 0.00 },
        {-0.04,  0.02, 0.00 }
    };

    const double boxMasses[2] = {
        2.0,  // Small box
        5.0   // Large box
    };

    const double restitution = 0.42;


    // ============================================================
    // 7. CREATE BOXES AND INITIALIZE PHYSICS
    // ============================================================

    for (int i = 0; i < 2; ++i)
    {
        PhysicsBody body;

        // Create mesh
        body.mesh = new cMesh();
        world->addChild(body.mesh);

        cCreateBox(
            body.mesh,
            boxSizes[i].x(),
            boxSizes[i].y(),
            boxSizes[i].z()
        );

        // Material
        body.mesh->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);

        if (i == 0)
        {
            body.mesh->m_material->setRedDark();
        }
        else
        {
            body.mesh->m_material->setGreenForest();
        }

        // Collision detection
        body.mesh->createAABBCollisionDetector(a_toolRadius);
        body.mesh->setUseDisplayList(true);

        // Initial position and velocity
        body.position = initialPositions[i];

        body.velocity.set(
            initialVelocities[i][0],
            initialVelocities[i][1],
            initialVelocities[i][2]
        );

        // Physics properties
        body.radius = 0.5 * std::max({
            boxSizes[i].x(),
            boxSizes[i].y(),
            boxSizes[i].z()
            });

        // Half-extents used for accurate box-vs-wall/table contact
        body.halfExtents.set(0.5 * boxSizes[i].x(),
            0.5 * boxSizes[i].y(),
            0.5 * boxSizes[i].z());

        body.mass = boxMasses[i];
        body.restitution = restitution;

        // Apply initial position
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

    // Only motion ALONG the surface counts (motion into it, like a tap, is ignored).
    const double vx = a_toolVelocity.x();
    const double vy = a_toolVelocity.y();
    const double vz = a_toolVelocity.z();
    double tangentialSpeed;
    if (patch.normalAxis == 0)      tangentialSpeed = std::sqrt(vy * vy + vz * vz);   // side walls
    else if (patch.normalAxis == 1) tangentialSpeed = std::sqrt(vx * vx + vz * vz);   // back wall
    else                            tangentialSpeed = std::sqrt(vx * vx + vy * vy);   // floor strips

    // A grain spacing is treated as a spatial wavelength:
    // f [Hz] = sliding speed [m/s] / wavelength [m].
    double frequency = 0.0;
    double amplitude = 0.0;
    if (tangentialSpeed > 0.1)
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
    const double sideWallInnerX = TABLE_HALF_X - WALL_THICKNESS;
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

        const cVector3d& h = body.halfExtents;

        // Table top (box bottom face rests on the surface).
        const double floorCenterZ = TABLE_TOP_Z + h.z();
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

        // Back wall (front face of the wall is at WALL_FRONT_Y).
        if (body.position.y() + h.y() > wallFront)
        {
            body.position.set(body.position.x(), wallFront - h.y(), body.position.z());
            if (body.velocity.y() > 0.0)
                body.velocity.set(body.velocity.x(),
                    -body.velocity.y() * body.restitution, body.velocity.z());
        }

        // Left side wall (inner face at tableMinX).
        if (body.position.x() - h.x() < tableMinX)
        {
            body.position.set(tableMinX + h.x(), body.position.y(), body.position.z());
            if (body.velocity.x() < 0.0)
                body.velocity.set(-body.velocity.x() * body.restitution,
                    body.velocity.y(), body.velocity.z());
        }

        // Right side wall (inner face at tableMaxX).
        if (body.position.x() + h.x() > tableMaxX)
        {
            body.position.set(tableMaxX - h.x(), body.position.y(), body.position.z());
            if (body.velocity.x() > 0.0)
                body.velocity.set(-body.velocity.x() * body.restitution,
                    body.velocity.y(), body.velocity.z());
        }

        // Front table edge (invisible limit).
        if (body.position.y() - h.y() < tableFront)
        {
            body.position.set(body.position.x(), tableFront + h.y(), body.position.z());
            if (body.velocity.y() < 0.0)
                body.velocity.set(body.velocity.x(),
                    -body.velocity.y() * body.restitution, body.velocity.z());
        }
    }

    // Simple sphere-sphere collision response so the objects can collide
    // with one another as well as with the table and walls.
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
    // boxes respond to the cursor as well.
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

    // Keyboard cursor controls are only active when no native device tool exists.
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

    arduino.close();   // sends 0 (stop vibration) and closes the port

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
            status = "Move over a surface patch; press the device button to grab/release a box";
        }

        if (surfaceIndex >= 0 && surfaceIndex < static_cast<int>(surfacePatches.size()))
        {
            status += " | " + string(surfacePatches[surfaceIndex].name);
            status += " | pulse rate: " + cStr(currentTextureFrequencyHz.load(), 1) + " Hz";
            status += " | amplitude: " + cStr(currentTextureAmplitude.load(), 2);
        }
        else
        {
            status += " | no texture contact";
        }

        labelStatus->setText(status);
        labelStatus->setLocalPos(12, 36);
    }

    // --- stream vibration to Arduino ---
    {
        using clk = std::chrono::steady_clock;
        static auto lastSlideTime = clk::time_point{};      // "long ago"
        static auto lastStream = clk::now();
        static auto clickUntil = clk::time_point{};
        static auto textureHoldUntil = clk::time_point{};
        static double heldFreq = 0.0, heldAmp = 0.0;

        // ---- Texture (sliding) settings ----
        const double VIB_GAIN = 1.2;         // constant scale factor on texture strength
        const double MIN_LEVEL = 40.0;       // floor so weak surfaces still spin the motor
        const double MIN_PULSE_HZ = 8.0;     // slowest pulse rate sent
        const double MAX_PULSE_HZ = 80.0;    // motors can't follow much faster

        // ---- Tap (touch) settings: identical on every surface ----
        const uint8_t CLICK_LEVEL = 100;     // tap strength, 1..127
        const int CLICK_MS = 80;             // tap length in milliseconds
        const uint8_t CLICK_HZ = 0;          // 0 = constant buzz; e.g. 30 = pulsed tap
        const int TEXTURE_DELAY_MS = 300;    // wait after a tap before texture can start

        const auto now = clk::now();

        // Touch detected: start the tap and hold the texture off for a moment
        if (wallHitPending.exchange(false))
        {
            clickUntil = now + std::chrono::milliseconds(CLICK_MS);
            textureHoldUntil = now + std::chrono::milliseconds(CLICK_MS + TEXTURE_DELAY_MS);
            lastSlideTime = clk::time_point{};   // cancel any lingering texture buzz
        }

        const bool sliding = now >= textureHoldUntil &&
            currentSurfaceIndex.load() >= 0 &&
            currentTextureAmplitude.load() > 0.0;
        if (sliding)
        {
            lastSlideTime = now;
            heldFreq = currentTextureFrequencyHz.load();
            heldAmp = currentTextureAmplitude.load();
        }

        const bool clicking = now < clickUntil;
        // stay on for 100 ms after the last "sliding" reading to ride out noise
        const bool buzzOn = (now - lastSlideTime) < std::chrono::milliseconds(100);

        // stream every 20 ms (including 0 when stopped)
        if (now - lastStream >= std::chrono::milliseconds(20))
        {
            if (clicking)
            {
                arduino.send(0xFF);
                arduino.send(CLICK_LEVEL);
                arduino.send(CLICK_HZ);
            }
            else if (buzzOn)
            {
                const uint8_t level =
                    (uint8_t)clampValue(heldAmp * 127.0 * VIB_GAIN, MIN_LEVEL, 127.0);
                const uint8_t hz =
                    (uint8_t)clampValue(heldFreq, MIN_PULSE_HZ, MAX_PULSE_HZ);
                arduino.send(0xFF);   // packet header
                arduino.send(level);  // strength 1..127
                arduino.send(hz);     // pulses per second
            }
            else
            {
                arduino.send(0);      // stop
            }
            lastStream = now;
        }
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

    // Used to detect the moment contact with a wall/floor begins.
    auto lastTouchTime = clock_type::now();

    // Smoothed cursor velocity measured over ~50 ms windows (much less noisy
    // than the raw encoder velocity).
    cVector3d speedRefPos(0.0, 0.0, 0.0);
    auto speedRefTime = clock_type::now();
    bool speedRefInit = false;
    cVector3d windowVel(0.0, 0.0, 0.0);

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

            // Velocity from actual movement over a 50 ms window (all 3 axes)
            if (!speedRefInit)
            {
                speedRefPos = cursorPosition;
                speedRefTime = now;
                speedRefInit = true;
            }
            const double windowSec = std::chrono::duration<double>(now - speedRefTime).count();
            if (windowSec >= 0.05)
            {
                const cVector3d d = cursorPosition - speedRefPos;
                windowVel.set(d.x() / windowSec, d.y() / windowSec, d.z() / windowSec);
                speedRefPos = cursorPosition;
                speedRefTime = now;
            }

            // Find which texture surface (strip or wall) the proxy is touching, if any.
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
            updateTextureFeedback(touchingSurface, windowVel);

            // Detect the moment the tool first touches a wall or the floor.
            // Only the transition (not touching -> touching) raises the flag.
            bool touchingWall = false;
            if (tool->m_hapticPoint != nullptr)
            {
                const unsigned int n = tool->m_hapticPoint->getNumCollisionEvents();
                for (unsigned int k = 0; k < n && !touchingWall; ++k)
                {
                    cCollisionEvent* ev = tool->m_hapticPoint->getCollisionEvent(k);
                    if (ev == nullptr) continue;
                    for (size_t w = 0; w < wallMeshes.size(); ++w)
                    {
                        if (ev->m_object == wallMeshes[w]) { touchingWall = true; break; }
                    }
                }
            }
            if (touchingWall)
            {
                lastTouchTime = now;
                if (!surfaceContact.load())
                {
                    surfaceContact = true;      // touch just began
                    wallHitPending = true;      // one tap
                }
            }
            else if (surfaceContact.load() &&
                std::chrono::duration<double, std::milli>(now - lastTouchTime).count() > 100.0)
            {
                surfaceContact = false;         // really left the surface
            }

            // Pick up a box while the device switch is held. Releasing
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