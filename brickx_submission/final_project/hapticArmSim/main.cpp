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
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <map>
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

// Set by the haptics thread when contact begins (or a detent clicks); consumed by the graphics thread.
std::atomic<bool> wallHitPending(false);
std::atomic<bool> surfaceContact(false);
// Space bar acts as a virtual "grab" button (the Moteus arm has no real button).
std::atomic<bool> gripKeyHeld(false);

//------------------------------------------------------------------------------
// SCENE CONSTANTS (metres)
//------------------------------------------------------------------------------

static const double PI = 3.14159265358979323846;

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

// ---- Workspace-switching additions ----
const int NUM_WORKSPACES = 6;                 // 0 = original scene, 1..5 = test spaces

// Reach of the cursor in world units, and the arm's physical reach (cMoteusArmDevice::m_workspaceRadius).
// world / physical = 3, so 1 cm in the scene is ~3.3 mm of real arm travel.
const double WORKSPACE_RADIUS = 0.60;
const double DEVICE_RADIUS = 0.20;

// Usable floor area between the walls.
const double SURF_Z = TABLE_TOP_Z + 0.001;               // top of every floor plane
const double INNER_X = TABLE_HALF_X - WALL_THICKNESS;    //  0.47
const double FRONT_Y = TABLE_FRONT_Y;                    // -0.63
const double BACK_Y = WALL_FRONT_Y;                      //  0.20

// Penalty contact used by "virtual" objects (bodies, buttons, ...) that are not
// handled by the CHAI3D proxy. Stay below ~130 N/m (device limit / scale) and
// keep forces under MAX_RENDER_FORCE_N in cMoteusArmDevice.h.
const double CONTACT_K = 60.0;     // N/m
const double CONTACT_B = 1.5;      // N*s/m (applied only while approaching)
const double GRAB_K = 70.0;        // N/m spring that holds a grabbed body to the cursor
const double HINGE_LEVELS[5] = { 0.25, 0.5, 1.0, 2.0, 3.0 };   // hinge resistance multipliers ( - / = keys )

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
cLabel* labelWorkspace = nullptr;
cLabel* labelHelp = nullptr;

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
// WORKSPACES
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
    cVector3d initialPosition;
    cVector3d initialVelocity;
};

struct SurfacePatch
{
    cMesh* mesh = nullptr;
    string name;
    double grainSpacingMeters = 0.004;
    double lraAmplitude = 0.0;   // 0 = no vibrotactile texture (the surface still taps on touch)
    int normalAxis = 2;          // axis pointing out of the surface: 0 = X, 1 = Y, 2 = Z
    double frictionMu = 0.0;     // custom Coulomb friction (0 = none), see renderHaptics()
};

struct WsObject
{
    cGenericObject* obj;
    bool haptic;                 // false = visual only
};

struct Workspace
{
    string title;
    string hint;
    vector<WsObject> objects;            // shown / hidden when the workspace is switched
    vector<SurfacePatch> surfaces;       // meshes the proxy can touch: tap, texture, HUD name, tint
};

Workspace workspaces[NUM_WORKSPACES];
std::atomic<int> activeWorkspace(0);
std::atomic<int> requestedWorkspace(0);   // set by number keys, applied by the haptics thread
std::atomic<bool> resetRequested(false);

vector<cMesh*> wallMeshes;                // [0] back wall, [1] left wall, [2] right wall (shared by all workspaces)
std::map<cMesh*, std::array<float, 3>> baseColors;   // for the touched-surface colour shift

// Workspace 0 (original) rigid boxes.
vector<PhysicsBody> physicsBodies;
PhysicsBody* selectedBody = nullptr;
cVector3d grabOffset(0.0, 0.0, 0.0);

// Read by the graphics thread; written by the haptics thread.
std::atomic<int> currentSurfaceIndex(-1);
std::atomic<double> currentTextureFrequencyHz(0.0);
std::atomic<double> currentTextureAmplitude(0.0);
std::atomic<cMesh*> touchedMesh(nullptr);

// Overlays (workspace 5 turns them on; G / B / V toggle them anywhere).
std::atomic<bool> showGrid(false);
std::atomic<bool> showCage(false);
std::atomic<bool> showForces(false);
vector<cGenericObject*> gridObjects;
vector<cGenericObject*> cageObjects;
cShapeLine* forceLine = nullptr;
cMesh* forceTip = nullptr;
struct IndicatorState { cVector3d pos; cVector3d force; };
IndicatorState indicator;
std::mutex indicatorMutex;

// HUD values written by the haptics thread.
std::atomic<int> hingeLevel(2);
std::atomic<int> mechButton(0), mechToggle(0), mechSlider(0);
std::atomic<double> mechDoorDeg(0.0);
std::atomic<int> padCount(0);
std::atomic<int> dynTouched(-1);
std::atomic<int> poolIndex(-1);

//------------------------------------------------------------------------------
// WORKSPACE 3: MECHANISM STATE (virtual objects driven by custom forces)
//------------------------------------------------------------------------------

struct VButton
{
    cMesh* cap = nullptr;
    cMesh* led = nullptr;
    double x = 0.0, y = 0.0, z0 = 0.0;   // z0 = top of the panel
    double r = 0.028, capH = 0.02;
    double d = 0.0;                      // current press depth
    bool pressed = false;
};

// 1-D handle along X with evenly spaced snap positions (toggle = 2 notches, slider = 5).
struct DetentSlider
{
    cMesh* handle = nullptr;
    double s = 0.0, s0 = 0.0, pitch = 0.05;
    int notches = 2;
    double y = 0.0, z0 = 0.0;
    double hx = 0.012, hy = 0.02, hh = 0.04;   // handle half length (X), half width (Y), height
    double detentForce = 1.0;                  // N, peak of the snap force
    bool engaged = false;
    double side = 1.0;
    int lastNotch = 0;
};

struct Door
{
    cMesh* mesh = nullptr;
    double px = 0.0, py = 0.0;           // hinge axis
    double length = 0.17, thick = 0.02, height = 0.12;
    double theta = 0.0;                  // 0 = closed
    double maxTheta = 1.92;              // ~110 deg
    bool engaged = false;
    double side = 1.0;
};

VButton g_button;
DetentSlider g_toggle, g_slider;
Door g_door;

//------------------------------------------------------------------------------
// WORKSPACE 2: VISCOUS POOLS, WORKSPACE 4: DYNAMIC BODIES
//------------------------------------------------------------------------------

struct Pool
{
    double x0, x1, y0, y1, z1;
    double b;                            // damping, N*s/m
    string name;
};
vector<Pool> pools;

struct DynBody
{
    string name;
    cMesh* mesh = nullptr;
    bool disc = false;        // sphere / puck that slides on the floor plane
    bool sphere = false;      // disc only: true = sphere (3D contact), false = flat puck
    bool floating = false;    // tethered ball: no gravity, held by a spring
    bool inArena = false;     // confined to the arena rectangle
    cVector3d pos, vel, initPos;
    cVector3d half;           // box: half extents; disc: x = radius, z = half height
    double mass = 1.0;
    double restitution = 0.3;
    double floorMu = 0.3;     // sliding deceleration = floorMu * g
    double meshDz = 0.0;      // mesh origin offset below the body centre
    cVector3d tetherHome;     // tether only
    cVector3d tetherAnchor;
    cShapeLine* tetherLine = nullptr;
};
vector<DynBody> dynBodies;
int dynGrabbed = -1;
cVector3d dynGrabOffset(0.0, 0.0, 0.0);

struct Rect2 { double x0, x1, y0, y1; };
Rect2 arenaRect = { 0.0, 0.0, 0.0, 0.0 };

cMesh* padMesh = nullptr;
Rect2 padRect = { 0.0, 0.0, 0.0, 0.0 };
vector<int> stackBlockIdx;

const double TETHER_KXY = 35.0;    // N/m lateral
const double TETHER_KZ = 60.0;     // N/m axial
const double TETHER_C = 0.25;      // N*s/m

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

static double sq(double v) { return v * v; }

static double wrapPi(double a)
{
    while (a > PI) a -= 2.0 * PI;
    while (a < -PI) a += 2.0 * PI;
    return a;
}

static vector<double> linspace(double a, double b, int n)
{
    vector<double> v(n);
    for (int i = 0; i < n; ++i) v[i] = a + (b - a) * i / static_cast<double>(n - 1);
    return v;
}

//------------------------------------------------------------------------------
// MESH BUILDERS (everything that CHAI3D has no ready-made primitive for)
//------------------------------------------------------------------------------

static void addTri(cMesh* m, const cVector3d& a, const cVector3d& b, const cVector3d& c)
{
    const unsigned int ia = m->newVertex(a);
    const unsigned int ib = m->newVertex(b);
    const unsigned int ic = m->newVertex(c);
    m->newTriangle(ia, ib, ic);
}

static void addQuad(cMesh* m, const cVector3d& a, const cVector3d& b, const cVector3d& c, const cVector3d& d)
{
    const unsigned int ia = m->newVertex(a);
    const unsigned int ib = m->newVertex(b);
    const unsigned int ic = m->newVertex(c);
    const unsigned int id = m->newVertex(d);
    m->newTriangle(ia, ib, ic);
    m->newTriangle(ia, ic, id);
}

static void addBand(cMesh* m, const array<cVector3d, 4>& A, const array<cVector3d, 4>& B)
{
    for (int i = 0; i < 4; ++i)
    {
        const int j = (i + 1) % 4;
        addQuad(m, A[i], A[j], B[j], B[i]);
    }
}

// Grid surface z = f(x, y) over the given sample positions; optional per-vertex colour.
static cMesh* createHeightfield(const vector<double>& xs, const vector<double>& ys,
    const std::function<double(double, double)>& heightFn,
    const std::function<void(double, double, double, float&, float&, float&)>& colorFn = nullptr)
{
    cMesh* m = new cMesh();
    const int nx = static_cast<int>(xs.size());
    const int ny = static_cast<int>(ys.size());
    vector<unsigned int> id(static_cast<size_t>(nx) * ny);
    vector<double> zs(static_cast<size_t>(nx) * ny);

    for (int j = 0; j < ny; ++j)
    {
        for (int i = 0; i < nx; ++i)
        {
            const double z = heightFn(xs[i], ys[j]);
            zs[static_cast<size_t>(j) * nx + i] = z;
            id[static_cast<size_t>(j) * nx + i] = m->newVertex(cVector3d(xs[i], ys[j], z));
        }
    }

    for (int j = 0; j < ny - 1; ++j)
    {
        for (int i = 0; i < nx - 1; ++i)
        {
            const unsigned int a = id[static_cast<size_t>(j) * nx + i];
            const unsigned int b = id[static_cast<size_t>(j) * nx + i + 1];
            const unsigned int c = id[static_cast<size_t>(j + 1) * nx + i + 1];
            const unsigned int d = id[static_cast<size_t>(j + 1) * nx + i];
            m->newTriangle(a, b, c);
            m->newTriangle(a, c, d);
        }
    }

    if (colorFn)
    {
        m->setUseVertexColors(true);
        for (int j = 0; j < ny; ++j)
        {
            for (int i = 0; i < nx; ++i)
            {
                float r = 1.0f, g = 1.0f, b = 1.0f;
                const size_t k = static_cast<size_t>(j) * nx + i;
                colorFn(xs[i], ys[j], zs[k], r, g, b);
                m->m_vertices->setColor(id[k], cColorf(r, g, b));
            }
        }
    }

    m->computeAllNormals();
    return m;
}

// Triangular prism: x in [-w/2, w/2], y in [0, run], rising from z = 0 at y = 0 to z = rise at y = run.
static cMesh* createWedgeMesh(double w, double run, double rise)
{
    cMesh* m = new cMesh();
    const double hw = 0.5 * w;
    const cVector3d A0(-hw, 0.0, 0.0), A1(hw, 0.0, 0.0);
    const cVector3d B0(-hw, run, 0.0), B1(hw, run, 0.0);
    const cVector3d C0(-hw, run, rise), C1(hw, run, rise);
    addQuad(m, A0, A1, C1, C0);   // slope
    addQuad(m, B1, B0, C0, C1);   // back face
    addTri(m, A0, C0, B0);        // left side
    addTri(m, A1, B1, C1);        // right side
    m->computeAllNormals();
    return m;
}

// Upright cylinder, base at z = 0, top at z = h. Sides share vertices (smooth normals), caps do not.
static cMesh* createCylinderMesh(double r, double h, int sides)
{
    cMesh* m = new cMesh();
    vector<unsigned int> bot(sides), top(sides);
    for (int i = 0; i < sides; ++i)
    {
        const double a = 2.0 * PI * i / sides;
        bot[i] = m->newVertex(cVector3d(r * std::cos(a), r * std::sin(a), 0.0));
        top[i] = m->newVertex(cVector3d(r * std::cos(a), r * std::sin(a), h));
    }
    for (int i = 0; i < sides; ++i)
    {
        const int j = (i + 1) % sides;
        m->newTriangle(bot[i], bot[j], top[j]);
        m->newTriangle(bot[i], top[j], top[i]);
    }
    const unsigned int ct = m->newVertex(cVector3d(0.0, 0.0, h));
    const unsigned int cb = m->newVertex(cVector3d(0.0, 0.0, 0.0));
    vector<unsigned int> rt(sides), rb(sides);
    for (int i = 0; i < sides; ++i)
    {
        const double a = 2.0 * PI * i / sides;
        rt[i] = m->newVertex(cVector3d(r * std::cos(a), r * std::sin(a), h));
        rb[i] = m->newVertex(cVector3d(r * std::cos(a), r * std::sin(a), 0.0));
    }
    for (int i = 0; i < sides; ++i)
    {
        const int j = (i + 1) % sides;
        m->newTriangle(ct, rt[i], rt[j]);
        m->newTriangle(cb, rb[j], rb[i]);
    }
    m->computeAllNormals();
    return m;
}

// Torus lying flat in the XY plane, centred on the origin.
static cMesh* createTorusMesh(double R, double r, int ringSegs, int tubeSegs)
{
    cMesh* m = new cMesh();
    vector<unsigned int> id(static_cast<size_t>(ringSegs) * tubeSegs);
    for (int u = 0; u < ringSegs; ++u)
    {
        const double th = 2.0 * PI * u / ringSegs;
        for (int v = 0; v < tubeSegs; ++v)
        {
            const double ph = 2.0 * PI * v / tubeSegs;
            const double rad = R + r * std::cos(ph);
            id[static_cast<size_t>(u) * tubeSegs + v] =
                m->newVertex(cVector3d(rad * std::cos(th), rad * std::sin(th), r * std::sin(ph)));
        }
    }
    for (int u = 0; u < ringSegs; ++u)
    {
        const int u1 = (u + 1) % ringSegs;
        for (int v = 0; v < tubeSegs; ++v)
        {
            const int v1 = (v + 1) % tubeSegs;
            const unsigned int a = id[static_cast<size_t>(u) * tubeSegs + v];
            const unsigned int b = id[static_cast<size_t>(u1) * tubeSegs + v];
            const unsigned int c = id[static_cast<size_t>(u1) * tubeSegs + v1];
            const unsigned int d = id[static_cast<size_t>(u) * tubeSegs + v1];
            m->newTriangle(a, b, c);
            m->newTriangle(a, c, d);
        }
    }
    m->computeAllNormals();
    return m;
}

// Square block (base at z = 0) with a square bore down to the floor and an optional chamfered entry.
static cMesh* createSocketMesh(double outerHalf, double h, double boreHalf, double chamferHalf, double chamferDepth)
{
    cMesh* m = new cMesh();
    auto ring = [](double half, double z) {
        array<cVector3d, 4> r = { {
            cVector3d(-half, -half, z), cVector3d(half, -half, z),
            cVector3d(half, half, z),   cVector3d(-half, half, z) } };
        return r;
    };
    const array<cVector3d, 4> outerTop = ring(outerHalf, h);
    const array<cVector3d, 4> outerBot = ring(outerHalf, 0.0);
    const array<cVector3d, 4> innerTop = ring(chamferHalf, h);
    const array<cVector3d, 4> boreTop = ring(boreHalf, h - chamferDepth);
    const array<cVector3d, 4> boreBot = ring(boreHalf, 0.0);
    addBand(m, outerBot, outerTop);
    addBand(m, outerTop, innerTop);
    if (chamferDepth > 1e-6) addBand(m, innerTop, boreTop);
    addBand(m, boreTop, boreBot);
    m->computeAllNormals();
    return m;
}

// Offset an XY polyline sideways by d (positive = left of travel direction), mitring the corners.
static vector<cVector3d> offsetPolyline(const vector<cVector3d>& p, double d)
{
    const int n = static_cast<int>(p.size());
    vector<cVector3d> out(n);
    vector<cVector3d> nrm(n - 1);
    for (int k = 0; k < n - 1; ++k)
    {
        const double dx = p[k + 1].x() - p[k].x();
        const double dy = p[k + 1].y() - p[k].y();
        double len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-9) len = 1e-9;
        nrm[k] = cVector3d(-dy / len, dx / len, 0.0);
    }
    for (int i = 0; i < n; ++i)
    {
        cVector3d mdir;
        if (i == 0) mdir = nrm[0];
        else if (i == n - 1) mdir = nrm[n - 2];
        else
        {
            mdir = nrm[i - 1] + nrm[i];
            const double l = mdir.length();
            if (l < 1e-9) mdir = nrm[i];
            else mdir = mdir * (1.0 / l);
        }
        const cVector3d& nseg = nrm[std::min(i, n - 2)];
        const double s = std::max(0.25, dot3(mdir, nseg));
        out[i] = p[i] + mdir * (d / s);
    }
    return out;
}

// Thin vertical wall following a polyline (straight or curved, sharp or rounded corners). Base at z = 0.
static cMesh* createWallStrip(const vector<cVector3d>& pts, double halfThick, double height)
{
    cMesh* m = new cMesh();
    const vector<cVector3d> L = offsetPolyline(pts, halfThick);
    const vector<cVector3d> R = offsetPolyline(pts, -halfThick);
    const int n = static_cast<int>(pts.size());
    auto P = [](const cVector3d& p, double z) { return cVector3d(p.x(), p.y(), z); };
    for (int k = 0; k < n - 1; ++k)
    {
        addQuad(m, P(L[k], height), P(R[k], height), P(R[k + 1], height), P(L[k + 1], height));
        addQuad(m, P(L[k], 0.0), P(L[k + 1], 0.0), P(L[k + 1], height), P(L[k], height));
        addQuad(m, P(R[k + 1], 0.0), P(R[k], 0.0), P(R[k], height), P(R[k + 1], height));
    }
    addQuad(m, P(R[0], 0.0), P(L[0], 0.0), P(L[0], height), P(R[0], height));
    addQuad(m, P(L[n - 1], 0.0), P(R[n - 1], 0.0), P(R[n - 1], height), P(L[n - 1], height));
    m->computeAllNormals();
    return m;
}

// Appends arc points (excluding the start point) to a polyline.
static void appendArc(vector<cVector3d>& pts, double cx, double cy, double r, double a0, double a1, int segs)
{
    for (int i = 1; i <= segs; ++i)
    {
        const double a = a0 + (a1 - a0) * i / segs;
        pts.push_back(cVector3d(cx + r * std::cos(a), cy + r * std::sin(a), 0.0));
    }
}

static cMesh* makeBox(double sx, double sy, double sz, const cVector3d& center)
{
    cMesh* m = new cMesh();
    cCreateBox(m, sx, sy, sz);
    m->setLocalPos(center);
    return m;
}

static cMesh* makePlane(double sx, double sy, const cVector3d& center)
{
    cMesh* m = new cMesh();
    cCreatePlane(m, sx, sy, cVector3d(0.0, 0.0, 0.0), cIdentity3d());
    m->setLocalPos(center);
    return m;
}

static cShapeLine* makeLine(const cVector3d& a, const cVector3d& b, float r, float g, float bl, double width)
{
    cShapeLine* l = new cShapeLine(a, b);
    l->m_colorPointA.set(r, g, bl);
    l->m_colorPointB.set(r, g, bl);
    l->setLineWidth(width);
    l->setHapticEnabled(false);
    return l;
}

//------------------------------------------------------------------------------
// WORKSPACE REGISTRATION HELPERS
//------------------------------------------------------------------------------

static void registerObject(Workspace& ws, cGenericObject* obj, bool haptic)
{
    world->addChild(obj);
    WsObject o;
    o.obj = obj;
    o.haptic = haptic;
    ws.objects.push_back(o);
}

static void addSurface(Workspace& ws, cMesh* m, const string& name,
    double grain = 0.004, double amp = 0.0, int axis = 2, double mu = 0.0)
{
    SurfacePatch s;
    s.mesh = m;
    s.name = name;
    s.grainSpacingMeters = grain;
    s.lraAmplitude = amp;
    s.normalAxis = axis;
    s.frictionMu = mu;
    ws.surfaces.push_back(s);
}

// Haptic, proxy-touchable mesh: registered for switching, tap, HUD name and tint.
static cMesh* addSolid(Workspace& ws, cMesh* m, const string& name, float r, float g, float b,
    double stiffness = INITIAL_HAPTIC_STIFFNESS,
    double grain = 0.004, double amp = 0.0, int axis = 2, double mu = 0.0)
{
    m->m_material->setColorf(r, g, b);
    m->m_material->setStiffness(stiffness);
    m->createAABBCollisionDetector(TOOL_RADIUS);
    m->setUseDisplayList(true);
    registerObject(ws, m, true);
    addSurface(ws, m, name, grain, amp, axis, mu);
    baseColors[m] = { { r, g, b } };
    return m;
}

// Visual-only mesh (no collision), optionally transparent.
static cMesh* addVisual(Workspace& ws, cMesh* m, float r, float g, float b, float alpha = 1.0f)
{
    m->m_material->setColorf(r, g, b);
    if (alpha < 0.999f)
    {
        m->setUseTransparency(true);
        m->setTransparencyLevel(alpha);
    }
    m->setHapticEnabled(false);
    registerObject(ws, m, false);
    return m;
}

static void addWallSurfaces(Workspace& ws, bool vibrate)
{
    const double amp = vibrate ? 0.80 : 0.0;
    addSurface(ws, wallMeshes[0], "BACK WALL", 0.0040, amp, 1);
    addSurface(ws, wallMeshes[1], "LEFT WALL", 0.0040, amp, 0);
    addSurface(ws, wallMeshes[2], "RIGHT WALL", 0.0040, amp, 0);
}

// Full-width haptic floor between y0 and y1 (used by every new workspace).
static void addFloor(Workspace& ws, double y0, double y1, float r, float g, float b)
{
    cMesh* f = makePlane(2.0 * INNER_X, y1 - y0, cVector3d(0.0, 0.5 * (y0 + y1), SURF_Z));
    addSolid(ws, f, "FLOOR", r, g, b);
}

//------------------------------------------------------------------------------
// SHARED SCENE: TABLE AND WALLS (present in every workspace)
//------------------------------------------------------------------------------

static void buildSharedScene()
{
    const double tableThickness = 0.04;
    const double sceneOffsetZ = TABLE_TOP_Z;
    const double wallHeight = 0.64;

    // ---- tabletop (visual only, floors are separate planes) ----
    cMesh* table = new cMesh();
    world->addChild(table);
    cCreateBox(
        table,
        2.0 * TABLE_HALF_X,
        2.0 * TABLE_HALF_Y,
        tableThickness,
        cVector3d(0.0, TABLE_CENTER_Y, sceneOffsetZ - tableThickness / 2.0),
        cIdentity3d()
    );
    table->m_material->setGrayGainsboro();
    table->setHapticEnabled(false);
    table->setUseDisplayList(true);

    // ---- back wall ----
    cMesh* backWall = new cMesh();
    world->addChild(backWall);
    cCreateBox(
        backWall,
        2.0 * TABLE_HALF_X,
        WALL_THICKNESS,
        wallHeight,
        cVector3d(
            0.0,
            TABLE_CENTER_Y + TABLE_HALF_Y - WALL_THICKNESS / 2.0,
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
    backWall->createAABBCollisionDetector(TOOL_RADIUS);
    backWall->setUseDisplayList(true);
    wallMeshes.push_back(backWall);          // wallMeshes[0]

    // ---- left and right side walls ----
    const double sideWallCenterX = TABLE_HALF_X - WALL_THICKNESS / 2.0;
    const double sideWallYLength = 2.0 * TABLE_HALF_Y;
    for (int side = -1; side <= 1; side += 2)
    {
        cMesh* sideWall = new cMesh();
        world->addChild(sideWall);
        cCreateBox(
            sideWall,
            WALL_THICKNESS,
            sideWallYLength,
            wallHeight,
            cVector3d(side * sideWallCenterX, TABLE_CENTER_Y, sceneOffsetZ + wallHeight / 2.0),
            cIdentity3d()
        );
        sideWall->m_material->setBlueCornflower();
        sideWall->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
        sideWall->createAABBCollisionDetector(TOOL_RADIUS);
        sideWall->setUseDisplayList(true);
        wallMeshes.push_back(sideWall);      // wallMeshes[1] = left, [2] = right
    }
}

//------------------------------------------------------------------------------
// WORKSPACE 0: ORIGINAL SCENE (texture strips, vibrating walls, pushable boxes)
//------------------------------------------------------------------------------

static void buildWorkspace0()
{
    Workspace& ws = workspaces[0];
    ws.title = "ORIGINAL: TEXTURE STRIPS & BOXES";
    ws.hint = "3 vibrotactile strips, vibrating walls, pushable boxes";

    const double tableHalfX = TABLE_HALF_X;
    const double tableHalfY = TABLE_HALF_Y;
    const double tableCenterY = TABLE_CENTER_Y;
    const double sceneOffsetZ = TABLE_TOP_Z;

    // ---- surface patches ----
    const double patchWidth = (2.0 * tableHalfX) / 3.0;
    const double patchLength = 2.0 * tableHalfY;
    const double patchZ = 0.001;

    const double patchCenters[3] = {
        -tableHalfX + patchWidth / 2.0,
         0.0,
         tableHalfX - patchWidth / 2.0
    };

    const char* patchNames[3] = { "COARSE", "MEDIUM", "FINE" };

    // Roughness: bigger spacing = slower pulses (coarse), smaller = faster (fine)
    const double grainSpacing[3] = { 0.0060, 0.0030, 0.0015 };

    // Strength per strip, 0.0 to 1.0
    const double lraAmplitude[3] = { 1.00, 0.70, 0.40 };

    // Friction properties
    const double staticFriction[3] = { 0.90, 0.55, 0.30 };
    const double dynamicFriction[3] = { 0.70, 0.40, 0.20 };

    // Stick-slip properties
    const double stickSlipForce[3] = { 2.0, 1.1, 0.5 };
    const double stickSlipStiffness[3] = { 900.0, 600.0, 300.0 };

    const float patchColors[3][3] = {
        { 0.90f, 0.48f, 0.42f }, { 0.45f, 0.78f, 0.48f }, { 0.42f, 0.62f, 0.90f }
    };

    for (int i = 0; i < 3; ++i)
    {
        cMesh* patch = new cMesh();
        cCreatePlane(
            patch,
            patchWidth,
            patchLength,
            cVector3d(patchCenters[i], tableCenterY, sceneOffsetZ + patchZ),
            cIdentity3d()
        );

        patch->m_material->setColorf(patchColors[i][0], patchColors[i][1], patchColors[i][2]);

        // Haptic properties
        patch->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
        // patch->m_material->setUseHapticFriction(true);

        patch->m_material->setStaticFriction(staticFriction[i]);
        patch->m_material->setDynamicFriction(dynamicFriction[i]);

        // patch->createEffectStickSlip();

        patch->m_material->setStickSlipForceMax(stickSlipForce[i]);
        patch->m_material->setStickSlipStiffness(stickSlipStiffness[i]);

        patch->createAABBCollisionDetector(TOOL_RADIUS);
        patch->setUseDisplayList(true);
        registerObject(ws, patch, true);
        baseColors[patch] = { { patchColors[i][0], patchColors[i][1], patchColors[i][2] } };

        // horizontal surface: normal is Z
        addSurface(ws, patch, patchNames[i], grainSpacing[i], lraAmplitude[i], 2);
    }

    // ---- walls also vibrate when you slide along them ----
    addWallSurfaces(ws, true);

    // ---- boxes ----
    const cVector3d boxSizes[2] = {
        cVector3d(0.14, 0.14, 0.12),  // Small box
        cVector3d(0.20, 0.18, 0.15)   // Large box
    };

    const cVector3d initialPositions[2] = {
        cVector3d(0.08, -0.5, sceneOffsetZ + 0.08),
        cVector3d(-0.08, -0.5, sceneOffsetZ + 0.08),
    };

    const double initialVelocities[2][3] = {
        { 0.10,  0.00, 0.00 },
        {-0.04,  0.02, 0.00 }
    };

    const double boxMasses[2] = { 2.0, 5.0 };
    const double restitution = 0.42;

    for (int i = 0; i < 2; ++i)
    {
        PhysicsBody body;

        body.mesh = new cMesh();
        cCreateBox(body.mesh, boxSizes[i].x(), boxSizes[i].y(), boxSizes[i].z());

        body.mesh->m_material->setStiffness(INITIAL_HAPTIC_STIFFNESS);
        if (i == 0) body.mesh->m_material->setRedDark();
        else        body.mesh->m_material->setGreenForest();

        body.mesh->createAABBCollisionDetector(TOOL_RADIUS);
        body.mesh->setUseDisplayList(true);
        registerObject(ws, body.mesh, true);

        body.position = initialPositions[i];
        body.velocity.set(initialVelocities[i][0], initialVelocities[i][1], initialVelocities[i][2]);
        body.initialPosition = body.position;
        body.initialVelocity = body.velocity;

        body.radius = 0.5 * std::max({ boxSizes[i].x(), boxSizes[i].y(), boxSizes[i].z() });
        body.halfExtents.set(0.5 * boxSizes[i].x(), 0.5 * boxSizes[i].y(), 0.5 * boxSizes[i].z());
        body.mass = boxMasses[i];
        body.restitution = restitution;

        body.mesh->setLocalPos(body.position);
        physicsBodies.push_back(body);
    }
}

//------------------------------------------------------------------------------
// WORKSPACE 1: GEOMETRY & SURFACE FEATURES
//------------------------------------------------------------------------------

static void buildWorkspace1()
{
    Workspace& ws = workspaces[1];
    ws.title = "GEOMETRY & SURFACE FEATURES";
    ws.hint = "sphere/cylinder/torus | ramps 15-30-45 + stairs | grooves | hills";
    addWallSurfaces(ws, false);

    const double grooveY1 = -0.34;
    addFloor(ws, grooveY1, BACK_Y, 0.86f, 0.88f, 0.92f);

    // ---- grooves: straight channel, curved channel, V groove (front strip, recessed) ----
    {
        const double depthRect = 0.025, depthV = 0.030;
        auto depthFn = [&](double x, double y) -> double {
            const double s1 = y - (-0.585);                                   // straight channel
            const double d1 = depthRect * clampValue((0.02 - std::fabs(s1)) / 0.005 + 0.5, 0.0, 1.0);

            const double yc = -0.485 + 0.03 * std::sin(2.0 * PI * x / 0.40);   // curved channel
            const double slope = 0.03 * 2.0 * PI / 0.40 * std::cos(2.0 * PI * x / 0.40);
            const double s2 = (y - yc) / std::sqrt(1.0 + slope * slope);
            const double d2 = depthRect * clampValue((0.02 - std::fabs(s2)) / 0.005 + 0.5, 0.0, 1.0);

            const double s3 = y - (-0.385);                                   // V groove
            const double d3 = depthV * clampValue(1.0 - std::fabs(s3) / 0.03, 0.0, 1.0);
            return std::max(d1, std::max(d2, d3));
        };
        cMesh* grooves = createHeightfield(
            linspace(-INNER_X, INNER_X, 189), linspace(FRONT_Y, grooveY1, 59),
            [&](double x, double y) { return SURF_Z - depthFn(x, y); },
            [&](double, double, double z, float& r, float& g, float& b) {
                const double t = clampValue((SURF_Z - z) / 0.03, 0.0, 1.0);
                r = static_cast<float>(0.86 - 0.60 * t);
                g = static_cast<float>(0.88 - 0.50 * t);
                b = static_cast<float>(0.92 - 0.30 * t);
            });
        addSolid(ws, grooves, "GROOVE FIELD", 0.8f, 0.8f, 0.85f);
    }

    // ---- curved primitives (back row) ----
    {
        cMesh* sphere = new cMesh();
        cCreateSphere(sphere, 0.07, 48, 48);
        sphere->setLocalPos(-0.30, 0.10, SURF_Z + 0.07);
        addSolid(ws, sphere, "SPHERE", 0.90f, 0.55f, 0.40f);

        cMesh* cyl = createCylinderMesh(0.045, 0.14, 48);
        cyl->setLocalPos(-0.05, 0.10, SURF_Z);
        addSolid(ws, cyl, "CYLINDER", 0.45f, 0.70f, 0.55f);

        cMesh* torus = createTorusMesh(0.07, 0.03, 64, 32);
        torus->setLocalPos(0.20, 0.085, SURF_Z + 0.03);
        addSolid(ws, torus, "TORUS", 0.55f, 0.55f, 0.85f);
    }

    // ---- ramps 15 / 30 / 45 deg ----
    {
        const double angles[3] = { 15.0, 30.0, 45.0 };
        const double xs[3] = { -0.38, -0.23, -0.08 };
        const double run = 0.15;
        for (int i = 0; i < 3; ++i)
        {
            const double rise = run * std::tan(angles[i] * PI / 180.0);
            cMesh* ramp = createWedgeMesh(0.12, run, rise);
            ramp->setLocalPos(xs[i], -0.30, SURF_Z);
            addSolid(ws, ramp, "RAMP " + std::to_string(static_cast<int>(angles[i])) + " DEG",
                0.95f, 0.78f - 0.12f * i, 0.45f);
        }
    }

    // ---- staircase (5 steps of 2.5 cm) ----
    for (int i = 0; i < 5; ++i)
    {
        const double h = 0.025 * (i + 1);
        cMesh* step = makeBox(0.12, 0.04, h, cVector3d(0.07, -0.30 + 0.02 + 0.04 * i, SURF_Z + 0.5 * h));
        addSolid(ws, step, "STAIR " + std::to_string(i + 1), 0.78f, 0.74f, 0.70f);
    }

    // ---- hills (raised, so they sit on the floor plane) ----
    {
        const double x0 = 0.20, y0 = -0.30, lx = 0.13, ly = 0.10, amp = 0.04;
        cMesh* hills = createHeightfield(
            linspace(x0, x0 + 2.0 * lx, 53), linspace(y0, y0 + 2.0 * ly, 41),
            [&](double x, double y) {
                const double u = 0.5 * (1.0 - std::cos(2.0 * PI * (x - x0) / lx));
                const double v = 0.5 * (1.0 - std::cos(2.0 * PI * (y - y0) / ly));
                return SURF_Z + amp * u * v;
            });
        addSolid(ws, hills, "HILLS", 0.55f, 0.78f, 0.50f);
    }
}

//------------------------------------------------------------------------------
// WORKSPACE 2: MATERIAL & COMPLIANCE PALETTE
//------------------------------------------------------------------------------

static void buildWorkspace2()
{
    Workspace& ws = workspaces[2];
    ws.title = "MATERIAL & COMPLIANCE PALETTE";
    ws.hint = "stiffness pads | friction lanes | viscous pools | geometry vs vibro texture";
    addWallSurfaces(ws, false);
    addFloor(ws, FRONT_Y, BACK_Y, 0.90f, 0.90f, 0.92f);

    // ---- row A (back): four identical pads, different stiffness ----
    {
        const char* names[4] = { "FOAM (k=10)", "RUBBER (k=25)", "WOOD (k=60)", "METAL (k=130)" };
        const double k[4] = { 10.0, 25.0, 60.0, 130.0 };
        const float col[4][3] = {
            { 0.96f, 0.90f, 0.55f }, { 0.25f, 0.25f, 0.28f }, { 0.64f, 0.44f, 0.26f }, { 0.72f, 0.75f, 0.80f }
        };
        for (int i = 0; i < 4; ++i)
        {
            cMesh* pad = makeBox(0.21, 0.15, 0.04, cVector3d(-0.345 + 0.23 * i, 0.115, SURF_Z + 0.02));
            addSolid(ws, pad, names[i], col[i][0], col[i][1], col[i][2], k[i]);
        }
    }

    // ---- row B: friction lanes (custom Coulomb friction, see renderHaptics) ----
    {
        const char* names[3] = { "RUBBER LANE (mu=1.0)", "WOOD LANE (mu=0.4)", "ICE LANE (mu=0.02)" };
        const double mu[3] = { 1.0, 0.4, 0.02 };
        const float col[3][3] = { { 0.20f, 0.20f, 0.22f }, { 0.72f, 0.52f, 0.32f }, { 0.78f, 0.92f, 1.00f } };
        for (int i = 0; i < 3; ++i)
        {
            cMesh* lane = makePlane(0.30, 0.18, cVector3d(-0.32 + 0.32 * i, -0.11, SURF_Z + 0.0015));
            addSolid(ws, lane, names[i], col[i][0], col[i][1], col[i][2], INITIAL_HAPTIC_STIFFNESS, 0.004, 0.0, 2, mu[i]);
        }
    }

    // ---- row C: viscous pools (transparent boxes, damping force while the tool is inside) ----
    {
        const char* names[3] = { "WATER (b=1.5)", "OIL (b=4)", "HONEY (b=9)" };
        const double b[3] = { 1.5, 4.0, 9.0 };
        const float col[3][3] = { { 0.35f, 0.65f, 1.00f }, { 0.95f, 0.80f, 0.25f }, { 0.85f, 0.50f, 0.10f } };
        for (int i = 0; i < 3; ++i)
        {
            const double cx = -0.32 + 0.32 * i, cy = -0.31;
            cMesh* vis = makeBox(0.28, 0.17, 0.12, cVector3d(cx, cy, SURF_Z + 0.06));
            addVisual(ws, vis, col[i][0], col[i][1], col[i][2], 0.30f);
            Pool p;
            p.x0 = cx - 0.14; p.x1 = cx + 0.14; p.y0 = cy - 0.085; p.y1 = cy + 0.085;
            p.z1 = SURF_Z + 0.12; p.b = b[i]; p.name = names[i];
            pools.push_back(p);
        }
    }

    // ---- row D (front): texture + geometry patches ----
    {
        const double y0 = -0.62, lenY = 0.198;          // 11 ridge periods
        const double ridgeLambda = 0.018, ridgeH = 0.006;
        const double bumpLambda = 0.020, bumpH = 0.006;
        const double xc[5] = { -0.38, -0.19, 0.0, 0.19, 0.38 };

        // 1) smooth reference
        addSolid(ws, makePlane(0.17, lenY, cVector3d(xc[0], y0 + 0.5 * lenY, SURF_Z + 0.0015)),
            "SMOOTH (no texture)", 0.86f, 0.86f, 0.88f);

        // 2) vibrotactile texture only
        addSolid(ws, makePlane(0.17, lenY, cVector3d(xc[1], y0 + 0.5 * lenY, SURF_Z + 0.0015)),
            "VIBRO ONLY", 0.45f, 0.78f, 0.48f, INITIAL_HAPTIC_STIFFNESS, 0.0030, 0.70, 2);

        // 3) geometric ridges only, 4) ridges + vibration
        for (int k = 0; k < 2; ++k)
        {
            const double cx = xc[2 + k];
            cMesh* ridges = createHeightfield(
                linspace(cx - 0.085, cx + 0.085, 2), linspace(y0, y0 + lenY, 89),
                [&](double, double y) {
                    return SURF_Z + ridgeH * 0.5 * (1.0 - std::cos(2.0 * PI * (y - y0) / ridgeLambda));
                });
            addSolid(ws, ridges, k == 0 ? "RIDGES (geometry only)" : "RIDGES + VIBRO",
                0.90f, 0.62f - 0.10f * k, 0.42f, INITIAL_HAPTIC_STIFFNESS, 0.0030, k == 0 ? 0.0 : 0.70, 2);
        }

        // 5) egg-crate bumps
        {
            const double cx = xc[4];
            cMesh* bumps = createHeightfield(
                linspace(cx - 0.08, cx + 0.08, 65), linspace(y0, y0 + 0.20, 81),
                [&](double x, double y) {
                    const double u = 0.5 * (1.0 - std::cos(2.0 * PI * (x - (cx - 0.08)) / bumpLambda));
                    const double v = 0.5 * (1.0 - std::cos(2.0 * PI * (y - y0) / bumpLambda));
                    return SURF_Z + bumpH * u * v;
                });
            addSolid(ws, bumps, "BUMPS (geometry only)", 0.62f, 0.50f, 0.85f);
        }
    }
}

//------------------------------------------------------------------------------
// WORKSPACE 3: INTERACTIVE MECHANISMS & PRECISION TASKS
//------------------------------------------------------------------------------

static void buildWorkspace3()
{
    Workspace& ws = workspaces[3];
    ws.title = "MECHANISMS & PRECISION TASKS";
    ws.hint = "peg slots | button/toggle/slider | hinged door (- / = resistance) | maze";
    addWallSurfaces(ws, false);
    addFloor(ws, FRONT_Y, BACK_Y, 0.90f, 0.91f, 0.93f);

    // ---- peg-in-hole: three sockets for the tool tip (tool diameter is 3 cm) ----
    {
        struct SocketSpec { const char* name; double x, bore, chamfer, depth; };
        const SocketSpec spec[3] = {
            { "SOCKET A (loose, chamfered)", -0.36, 0.0220, 0.045, 0.020 },
            { "SOCKET B (tight, chamfered)", -0.185, 0.0175, 0.040, 0.020 },
            { "SOCKET C (tight, sharp edge)", -0.01, 0.0175, 0.0175, 0.0 }
        };
        for (int i = 0; i < 3; ++i)
        {
            cMesh* s = createSocketMesh(0.07, 0.06, spec[i].bore, spec[i].chamfer, spec[i].depth);
            s->setLocalPos(spec[i].x, 0.105, SURF_Z);
            addSolid(ws, s, spec[i].name, 0.70f, 0.72f, 0.78f);
        }
    }

    // ---- control panel ----
    const double panelTop = SURF_Z + 0.03;
    {
        cMesh* panel = makeBox(0.33, 0.17, 0.03, cVector3d(0.295, 0.105, SURF_Z + 0.015));
        addSolid(ws, panel, "CONTROL PANEL", 0.30f, 0.32f, 0.38f);

        // spring-loaded click button (virtual: the cap is moved by custom forces)
        g_button = VButton();
        g_button.x = 0.20; g_button.y = 0.12; g_button.z0 = panelTop;
        g_button.cap = createCylinderMesh(g_button.r, g_button.capH, 32);
        g_button.cap->setLocalPos(g_button.x, g_button.y, g_button.z0);
        addVisual(ws, g_button.cap, 0.85f, 0.20f, 0.20f);
        g_button.led = makeBox(0.012, 0.012, 0.004, cVector3d(0.20, 0.172, panelTop + 0.002));
        addVisual(ws, g_button.led, 0.35f, 0.05f, 0.05f);

        // toggle switch (2 notches)
        g_toggle = DetentSlider();
        g_toggle.s0 = 0.26; g_toggle.s = 0.26; g_toggle.pitch = 0.06; g_toggle.notches = 2;
        g_toggle.y = 0.12; g_toggle.z0 = panelTop;
        g_toggle.hx = 0.012; g_toggle.hy = 0.020; g_toggle.hh = 0.045; g_toggle.detentForce = 1.2;
        addVisual(ws, makeBox(0.10, 0.04, 0.004, cVector3d(0.29, 0.12, panelTop + 0.002)), 0.10f, 0.10f, 0.12f);
        g_toggle.handle = makeBox(2.0 * g_toggle.hx, 2.0 * g_toggle.hy, g_toggle.hh,
            cVector3d(g_toggle.s, g_toggle.y, panelTop + 0.5 * g_toggle.hh));
        addVisual(ws, g_toggle.handle, 0.95f, 0.65f, 0.15f);

        // notched slider (5 notches)
        g_slider = DetentSlider();
        g_slider.s0 = 0.18; g_slider.s = 0.18; g_slider.pitch = 0.05; g_slider.notches = 5;
        g_slider.y = 0.055; g_slider.z0 = panelTop;
        g_slider.hx = 0.012; g_slider.hy = 0.020; g_slider.hh = 0.035; g_slider.detentForce = 0.8;
        addVisual(ws, makeBox(0.24, 0.012, 0.004, cVector3d(0.28, 0.055, panelTop + 0.002)), 0.10f, 0.10f, 0.12f);
        for (int i = 0; i < 5; ++i)
            addVisual(ws, makeBox(0.004, 0.034, 0.003, cVector3d(0.18 + 0.05 * i, 0.055, panelTop + 0.0015)), 0.85f, 0.85f, 0.88f);
        g_slider.handle = makeBox(2.0 * g_slider.hx, 2.0 * g_slider.hy, g_slider.hh,
            cVector3d(g_slider.s, g_slider.y, panelTop + 0.5 * g_slider.hh));
        addVisual(ws, g_slider.handle, 0.25f, 0.55f, 0.95f);
    }

    // ---- hinged door ----
    {
        g_door = Door();
        g_door.px = -0.40; g_door.py = -0.18;
        g_door.mesh = makeBox(g_door.length, g_door.thick, g_door.height,
            cVector3d(g_door.px + 0.5 * g_door.length, g_door.py, SURF_Z + 0.5 * g_door.height));
        addVisual(ws, g_door.mesh, 0.62f, 0.42f, 0.25f);
        cMesh* pin = createCylinderMesh(0.012, g_door.height + 0.02, 24);
        pin->setLocalPos(g_door.px, g_door.py, SURF_Z);
        addVisual(ws, pin, 0.35f, 0.35f, 0.38f);
    }

    // ---- maze: serpentine corridor, two sharp bends then two rounded bends ----
    {
        vector<cVector3d> c;
        c.push_back(cVector3d(0.00, -0.55, 0.0));
        c.push_back(cVector3d(0.30, -0.55, 0.0));
        c.push_back(cVector3d(0.30, -0.43, 0.0));     // sharp
        c.push_back(cVector3d(0.06, -0.43, 0.0));     // sharp
        appendArc(c, 0.06, -0.37, 0.06, -0.5 * PI, -PI, 12);   // rounded
        c.push_back(cVector3d(0.00, -0.31, 0.0));
        appendArc(c, 0.06, -0.31, 0.06, PI, 0.5 * PI, 12);     // rounded
        c.push_back(cVector3d(0.40, -0.25, 0.0));

        const double wallOffset = 0.0325;   // corridor 5 cm wide, walls 1.5 cm thick
        const char* names[2] = { "MAZE WALL (left)", "MAZE WALL (right)" };
        for (int i = 0; i < 2; ++i)
        {
            cMesh* wall = createWallStrip(offsetPolyline(c, i == 0 ? wallOffset : -wallOffset), 0.0075, 0.05);
            wall->setLocalPos(0.0, 0.0, SURF_Z);
            addSolid(ws, wall, names[i], 0.55f, 0.60f, 0.80f);
        }
        addVisual(ws, makePlane(0.04, 0.05, cVector3d(0.015, -0.55, SURF_Z + 0.002)), 0.25f, 0.80f, 0.35f);   // start
        addVisual(ws, makePlane(0.04, 0.05, cVector3d(0.385, -0.25, SURF_Z + 0.002)), 0.90f, 0.25f, 0.25f);   // finish
    }
}

//------------------------------------------------------------------------------
// WORKSPACE 4: DYNAMIC & MULTI-BODY OBJECTS
//------------------------------------------------------------------------------

static void addDynBox(const string& name, double sx, double sy, double sz, const cVector3d& center,
    double mass, double e, double mu, float r, float g, float b)
{
    cMesh* m = new cMesh();
    cCreateBox(m, sx, sy, sz);
    addVisual(workspaces[4], m, r, g, b);
    DynBody d;
    d.name = name; d.mesh = m;
    d.pos = center; d.initPos = center;
    d.half.set(0.5 * sx, 0.5 * sy, 0.5 * sz);
    d.mass = mass; d.restitution = e; d.floorMu = mu;
    dynBodies.push_back(d);
    m->setLocalPos(center);
}

static void addDynDisc(const string& name, bool sphere, double radius, double height, double x, double y,
    double mass, float r, float g, float b)
{
    cMesh* m;
    DynBody d;
    d.name = name; d.disc = true; d.sphere = sphere; d.inArena = true;
    if (sphere)
    {
        m = new cMesh();
        cCreateSphere(m, radius, 32, 32);
        d.half.set(radius, radius, radius);
        d.pos.set(x, y, SURF_Z + radius);
        d.meshDz = 0.0;
    }
    else
    {
        m = createCylinderMesh(radius, height, 40);
        d.half.set(radius, radius, 0.5 * height);
        d.pos.set(x, y, SURF_Z + 0.5 * height);
        d.meshDz = -0.5 * height;
    }
    addVisual(workspaces[4], m, r, g, b);
    d.mesh = m; d.initPos = d.pos;
    d.mass = mass; d.restitution = 0.92; d.floorMu = sphere ? 0.03 : 0.06;
    dynBodies.push_back(d);
    m->setLocalPos(d.pos.x(), d.pos.y(), d.pos.z() + d.meshDz);
}

static void buildWorkspace4()
{
    Workspace& ws = workspaces[4];
    ws.title = "DYNAMIC & MULTI-BODY OBJECTS";
    ws.hint = "mass set | stack to pad (Space = grab) | pucks in arena | tethered ball | R resets";
    addWallSurfaces(ws, false);
    addFloor(ws, FRONT_Y, BACK_Y, 0.90f, 0.91f, 0.93f);

    // ---- mass & inertia set: identical 10 cm cubes ----
    addDynBox("FOAM 0.03 kg", 0.10, 0.10, 0.10, cVector3d(-0.36, 0.10, SURF_Z + 0.05), 0.03, 0.10, 0.35, 0.96f, 0.90f, 0.55f);
    addDynBox("WOOD 0.12 kg", 0.10, 0.10, 0.10, cVector3d(-0.22, 0.10, SURF_Z + 0.05), 0.12, 0.30, 0.40, 0.62f, 0.42f, 0.24f);
    addDynBox("STEEL 0.24 kg", 0.10, 0.10, 0.10, cVector3d(-0.08, 0.10, SURF_Z + 0.05), 0.24, 0.15, 0.30, 0.55f, 0.58f, 0.62f);

    // ---- stackable blocks and a drop pad ----
    stackBlockIdx.clear();
    const float bc[3][3] = { { 0.85f, 0.30f, 0.30f }, { 0.30f, 0.70f, 0.35f }, { 0.30f, 0.45f, 0.85f } };
    for (int i = 0; i < 3; ++i)
    {
        stackBlockIdx.push_back(static_cast<int>(dynBodies.size()));
        addDynBox(string("BLOCK ") + static_cast<char>('A' + i), 0.07, 0.07, 0.07,
            cVector3d(0.10 + 0.12 * i, -0.02, SURF_Z + 0.035), 0.08, 0.10, 0.40, bc[i][0], bc[i][1], bc[i][2]);
    }
    padRect = { 0.28 - 0.065, 0.28 + 0.065, -0.22 - 0.065, -0.22 + 0.065 };
    padMesh = makePlane(0.13, 0.13, cVector3d(0.28, -0.22, SURF_Z + 0.002));
    addVisual(ws, padMesh, 0.60f, 0.60f, 0.65f);

    // ---- arena with spheres and pucks ----
    {
        arenaRect = { -0.44, -0.08, -0.59, -0.23 };
        const double t = 0.015, h = 0.05;
        const double cx = 0.5 * (arenaRect.x0 + arenaRect.x1), cy = 0.5 * (arenaRect.y0 + arenaRect.y1);
        const double w = arenaRect.x1 - arenaRect.x0, d = arenaRect.y1 - arenaRect.y0;
        addSolid(ws, makeBox(w + 2 * t, t, h, cVector3d(cx, arenaRect.y1 + 0.5 * t, SURF_Z + 0.5 * h)), "ARENA WALL", 0.55f, 0.60f, 0.80f);
        addSolid(ws, makeBox(w + 2 * t, t, h, cVector3d(cx, arenaRect.y0 - 0.5 * t, SURF_Z + 0.5 * h)), "ARENA WALL", 0.55f, 0.60f, 0.80f);
        addSolid(ws, makeBox(t, d, h, cVector3d(arenaRect.x0 - 0.5 * t, cy, SURF_Z + 0.5 * h)), "ARENA WALL", 0.55f, 0.60f, 0.80f);
        addSolid(ws, makeBox(t, d, h, cVector3d(arenaRect.x1 + 0.5 * t, cy, SURF_Z + 0.5 * h)), "ARENA WALL", 0.55f, 0.60f, 0.80f);

        addDynDisc("SPHERE S 0.04 kg", true, 0.030, 0.0, -0.35, -0.45, 0.04, 0.95f, 0.75f, 0.20f);
        addDynDisc("SPHERE L 0.08 kg", true, 0.040, 0.0, -0.20, -0.38, 0.08, 0.30f, 0.75f, 0.85f);
        addDynDisc("PUCK L 0.06 kg", false, 0.045, 0.025, -0.30, -0.30, 0.06, 0.85f, 0.35f, 0.55f);
        addDynDisc("PUCK S 0.03 kg", false, 0.035, 0.025, -0.15, -0.50, 0.03, 0.55f, 0.85f, 0.45f);
    }

    // ---- spring-tethered ball ----
    {
        const cVector3d anchor(0.28, -0.50, SURF_Z);
        const cVector3d home(0.28, -0.50, SURF_Z + 0.14);
        cMesh* ball = new cMesh();
        cCreateSphere(ball, 0.035, 32, 32);
        addVisual(ws, ball, 0.95f, 0.45f, 0.15f);

        DynBody d;
        d.name = "TETHER BALL 0.05 kg";
        d.mesh = ball; d.disc = true; d.sphere = true; d.floating = true;
        d.pos = home; d.initPos = home; d.tetherHome = home; d.tetherAnchor = anchor;
        d.half.set(0.035, 0.035, 0.035);
        d.mass = 0.05; d.restitution = 0.3;
        d.tetherLine = makeLine(anchor, home, 0.20f, 0.20f, 0.25f, 4.0);
        registerObject(ws, d.tetherLine, false);
        dynBodies.push_back(d);
        ball->setLocalPos(home);

        cMesh* post = createCylinderMesh(0.02, 0.006, 24);
        post->setLocalPos(anchor.x(), anchor.y(), SURF_Z);
        addVisual(ws, post, 0.20f, 0.20f, 0.25f);
    }
}

//------------------------------------------------------------------------------
// WORKSPACE 5: SPATIAL & VISUAL REFERENCE AIDS
//------------------------------------------------------------------------------

static void buildWorkspace5()
{
    Workspace& ws = workspaces[5];
    ws.title = "SPATIAL & VISUAL REFERENCE AIDS";
    ws.hint = "grid 2/10 cm (world) | blue cage = reach | arrow = force | amber = touched";
    addWallSurfaces(ws, false);
    addFloor(ws, FRONT_Y, BACK_Y, 0.93f, 0.93f, 0.95f);

    // calibrated reference solids (world sizes)
    addSolid(ws, makeBox(0.02, 0.02, 0.02, cVector3d(-0.36, -0.10, SURF_Z + 0.01)), "CUBE 2 cm", 0.90f, 0.45f, 0.40f);
    addSolid(ws, makeBox(0.05, 0.05, 0.05, cVector3d(-0.24, -0.10, SURF_Z + 0.025)), "CUBE 5 cm", 0.90f, 0.70f, 0.30f);
    addSolid(ws, makeBox(0.10, 0.10, 0.10, cVector3d(-0.08, -0.10, SURF_Z + 0.05)), "CUBE 10 cm", 0.45f, 0.75f, 0.45f);
    {
        cMesh* s = new cMesh();
        cCreateSphere(s, 0.05, 40, 40);
        s->setLocalPos(0.10, -0.10, SURF_Z + 0.05);
        addSolid(ws, s, "SPHERE r=5 cm", 0.40f, 0.65f, 0.90f);

        cMesh* c = createCylinderMesh(0.025, 0.10, 40);
        c->setLocalPos(0.24, -0.10, SURF_Z);
        addSolid(ws, c, "CYLINDER r=2.5 cm", 0.70f, 0.50f, 0.85f);
    }
    // soft pad: press it and read the depth against the ruler
    addSolid(ws, makeBox(0.15, 0.15, 0.06, cVector3d(0.38, -0.10, SURF_Z + 0.03)), "SOFT PAD (depth gauge)", 0.96f, 0.90f, 0.55f, 8.0);
}

//------------------------------------------------------------------------------
// OVERLAYS: grid, reach cage, ruler, contact-force arrow
//------------------------------------------------------------------------------

static void buildOverlays()
{
    // ---- floor grid: 2 cm minor, 10 cm major (world units) ----
    const double gz = SURF_Z + 0.004;
    for (int k = -23; k <= 23; ++k)
    {
        const bool major = (k % 5 == 0);
        cShapeLine* l = makeLine(cVector3d(k * 0.02, FRONT_Y, gz), cVector3d(k * 0.02, BACK_Y, gz),
            major ? 0.20f : 0.62f, major ? 0.25f : 0.66f, major ? 0.40f : 0.74f, major ? 2.0 : 1.0);
        world->addChild(l);
        l->setEnabled(false);
        gridObjects.push_back(l);
    }
    for (int k = -31; k <= 10; ++k)
    {
        const bool major = (k % 5 == 0);
        cShapeLine* l = makeLine(cVector3d(-INNER_X, k * 0.02, gz), cVector3d(INNER_X, k * 0.02, gz),
            major ? 0.20f : 0.62f, major ? 0.25f : 0.66f, major ? 0.40f : 0.74f, major ? 2.0 : 1.0);
        world->addChild(l);
        l->setEnabled(false);
        gridObjects.push_back(l);
    }

    // ---- vertical ruler (front-left corner): tick every 2 cm, long tick every 10 cm ----
    {
        const double rx = -INNER_X + 0.01, ry = FRONT_Y + 0.01;
        cShapeLine* pole = makeLine(cVector3d(rx, ry, SURF_Z), cVector3d(rx, ry, SURF_Z + 0.50), 0.15f, 0.15f, 0.30f, 3.0);
        world->addChild(pole);
        pole->setEnabled(false);
        gridObjects.push_back(pole);
        for (int k = 1; k <= 25; ++k)
        {
            const bool major = (k % 5 == 0);
            cShapeLine* t = makeLine(cVector3d(rx, ry, SURF_Z + 0.02 * k),
                cVector3d(rx + (major ? 0.04 : 0.02), ry, SURF_Z + 0.02 * k), 0.15f, 0.15f, 0.30f, major ? 3.0 : 2.0);
            world->addChild(t);
            t->setEnabled(false);
            gridObjects.push_back(t);
        }
    }

    // ---- reach cage: three great circles at the cursor reach plus the cube inscribed in that sphere ----
    {
        const double R = WORKSPACE_RADIUS;
        const int segs = 48;
        for (int axis = 0; axis < 3; ++axis)
        {
            for (int i = 0; i < segs; ++i)
            {
                const double a0 = 2.0 * PI * i / segs, a1 = 2.0 * PI * (i + 1) / segs;
                cVector3d p0, p1;
                if (axis == 0) { p0.set(R * std::cos(a0), R * std::sin(a0), 0.0); p1.set(R * std::cos(a1), R * std::sin(a1), 0.0); }
                else if (axis == 1) { p0.set(R * std::cos(a0), 0.0, R * std::sin(a0)); p1.set(R * std::cos(a1), 0.0, R * std::sin(a1)); }
                else { p0.set(0.0, R * std::cos(a0), R * std::sin(a0)); p1.set(0.0, R * std::cos(a1), R * std::sin(a1)); }
                cShapeLine* l = makeLine(p0, p1, 0.20f, 0.45f, 0.90f, 1.0);
                world->addChild(l);
                l->setEnabled(false);
                cageObjects.push_back(l);
            }
        }
        const double c = R / std::sqrt(3.0);
        for (int i = 0; i < 8; ++i)
        {
            for (int axis = 0; axis < 3; ++axis)
            {
                if (i & (1 << axis)) continue;   // each edge once
                const double sx = (i & 1) ? c : -c, sy = (i & 2) ? c : -c, sz = (i & 4) ? c : -c;
                cVector3d a(sx, sy, sz), b(sx, sy, sz);
                if (axis == 0) b.x(c); else if (axis == 1) b.y(c); else b.z(c);
                cShapeLine* l = makeLine(a, b, 0.20f, 0.45f, 0.90f, 2.0);
                world->addChild(l);
                l->setEnabled(false);
                cageObjects.push_back(l);
            }
        }
    }

    // ---- contact-force arrow (length 0.12 m per N) ----
    forceLine = makeLine(cVector3d(0, 0, 0), cVector3d(0, 0, 0.1), 0.2f, 0.8f, 0.2f, 4.0);
    world->addChild(forceLine);
    forceLine->setEnabled(false);
    forceTip = new cMesh();
    cCreateSphere(forceTip, 0.009, 16, 16);
    forceTip->m_material->setColorf(0.2f, 0.8f, 0.2f);
    forceTip->setHapticEnabled(false);
    world->addChild(forceTip);
    forceTip->setEnabled(false);
}

//------------------------------------------------------------------------------
// WORKSPACE SWITCHING
//------------------------------------------------------------------------------

static void applyWorkspace(int idx)
{
    if (idx < 0 || idx >= NUM_WORKSPACES) return;
    const int previous = activeWorkspace.load();

    for (int w = 0; w < NUM_WORKSPACES; ++w)
    {
        const bool on = (w == idx);
        for (size_t i = 0; i < workspaces[w].objects.size(); ++i)
        {
            const WsObject& o = workspaces[w].objects[i];
            o.obj->setEnabled(on);
            o.obj->setHapticEnabled(on && o.haptic);
        }
    }

    selectedBody = nullptr;
    dynGrabbed = -1;
    currentSurfaceIndex.store(-1);
    currentTextureFrequencyHz.store(0.0);
    currentTextureAmplitude.store(0.0);
    touchedMesh.store(nullptr);
    dynTouched.store(-1);
    poolIndex.store(-1);
    surfaceContact = false;
    wallHitPending = false;

    if (idx == 5)
    {
        showGrid = true; showCage = true; showForces = true;
    }
    else if (previous == 5)
    {
        showGrid = false; showCage = false; showForces = false;
    }

    activeWorkspace.store(idx);
    requestedWorkspace.store(idx);
    cout << "Workspace " << idx << ": " << workspaces[idx].title << endl;
}

static void resetCurrentWorkspace()
{
    const int ws = activeWorkspace.load();
    if (ws == 0)
    {
        selectedBody = nullptr;
        for (size_t i = 0; i < physicsBodies.size(); ++i)
        {
            physicsBodies[i].position = physicsBodies[i].initialPosition;
            physicsBodies[i].velocity = physicsBodies[i].initialVelocity;
            physicsBodies[i].mesh->setLocalPos(physicsBodies[i].position);
        }
    }
    else if (ws == 4)
    {
        dynGrabbed = -1;
        for (size_t i = 0; i < dynBodies.size(); ++i)
        {
            dynBodies[i].pos = dynBodies[i].initPos;
            dynBodies[i].vel.zero();
            dynBodies[i].mesh->setLocalPos(dynBodies[i].pos.x(), dynBodies[i].pos.y(), dynBodies[i].pos.z() + dynBodies[i].meshDz);
        }
    }
}

//------------------------------------------------------------------------------
// SCENE CREATION
//------------------------------------------------------------------------------

void createSceneObjects(double a_toolRadius)
{
    (void)a_toolRadius;   // TOOL_RADIUS is used for every collision detector

    buildSharedScene();
    buildWorkspace0();
    buildWorkspace1();
    buildWorkspace2();
    buildWorkspace3();
    buildWorkspace4();
    buildWorkspace5();
    buildOverlays();

    applyWorkspace(0);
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
    cout << "Workspaces (switch any time):" << endl;
    cout << "  0 : original texture strips & boxes" << endl;
    cout << "  1 : geometry & surface features" << endl;
    cout << "  2 : material & compliance palette" << endl;
    cout << "  3 : mechanisms & precision tasks" << endl;
    cout << "  4 : dynamic & multi-body objects" << endl;
    cout << "  5 : spatial & visual reference aids" << endl;
    cout << "Other keys:" << endl;
    cout << "  Space : hold to grab (workspaces 0 and 4)" << endl;
    cout << "  R     : reset boxes / bodies of the current workspace" << endl;
    cout << "  G / B / V : toggle grid / reach cage / force arrow + touch tint" << endl;
    cout << "  - / = : hinge resistance (workspace 3)" << endl;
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
    camera->set(cVector3d(0.0, -1.55, 0.68),
        cVector3d(0.0, 0.0, 0.06),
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
        tool->setWorkspaceRadius(WORKSPACE_RADIUS); // Scales the arm's physical reach across the 1.14 m table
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
    // TABLE, WALLS, AND ALL WORKSPACES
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

    labelWorkspace = new cLabel(font);
    labelWorkspace->m_fontColor.setBlack();
    camera->m_frontLayer->addChild(labelWorkspace);

    labelHelp = new cLabel(font);
    labelHelp->m_fontColor.setGrayDim();
    camera->m_frontLayer->addChild(labelHelp);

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
// SURFACE TEXTURE FREQUENCY CALCULATION
//------------------------------------------------------------------------------

void updateTextureFeedback(int a_surfaceIndex, const cVector3d& a_toolVelocity)
{
    const vector<SurfacePatch>& surfaces = workspaces[activeWorkspace.load()].surfaces;
    if (a_surfaceIndex < 0 || a_surfaceIndex >= static_cast<int>(surfaces.size()))
    {
        currentSurfaceIndex.store(-1);
        currentTextureFrequencyHz.store(0.0);
        currentTextureAmplitude.store(0.0);
        return;
    }

    const SurfacePatch& patch = surfaces[a_surfaceIndex];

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
    if (tangentialSpeed > 0.1 && patch.lraAmplitude > 0.0)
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
// WORKSPACE 0: BASIC RIGID-BODY UPDATE (unchanged behaviour)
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
// WORKSPACE 2: VISCOUS POOLS
//------------------------------------------------------------------------------

static void updatePools(const cVector3d& a_pos, const cVector3d& a_vel, cVector3d& a_force)
{
    int hit = -1;
    for (size_t i = 0; i < pools.size(); ++i)
    {
        const Pool& p = pools[i];
        if (a_pos.x() > p.x0 && a_pos.x() < p.x1 && a_pos.y() > p.y0 && a_pos.y() < p.y1 &&
            a_pos.z() < p.z1)
        {
            hit = static_cast<int>(i);
            break;
        }
    }
    poolIndex.store(hit);
    if (hit >= 0) a_force = a_force - a_vel * pools[hit].b;   // F = -b * v
}

//------------------------------------------------------------------------------
// WORKSPACE 3: MECHANISMS (custom force models)
//------------------------------------------------------------------------------

static void updateButton(double a_dt, const cVector3d& a_pos, cVector3d& a_force, bool& a_click, bool& a_contact)
{
    VButton& b = g_button;
    const double dxy = std::sqrt(sq(a_pos.x() - b.x) + sq(a_pos.y() - b.y));
    const double topUp = b.z0 + b.capH;
    const double target = topUp - (a_pos.z() - TOOL_RADIUS);   // how far the tool tip has pushed the cap down
    const double d1 = 0.55 * b.capH;                           // click point

    if (dxy < b.r && target > 0.0 && a_pos.z() > b.z0)
    {
        b.d = clampValue(target, 0.0, b.capH);
        if (!b.pressed && b.d > d1) { b.pressed = true; a_click = true; }
        else if (b.pressed && b.d < 0.6 * d1) { b.pressed = false; a_click = true; }

        // Force-vs-travel with a snap at the click point and hysteresis on release.
        double F;
        if (!b.pressed) F = 0.15 + 1.0 * (b.d / d1);
        else            F = 0.30 + 0.6 * ((b.d - 0.6 * d1) / (b.capH - 0.6 * d1));
        a_force = a_force + cVector3d(0.0, 0.0, F);
        a_contact = true;
    }
    else
    {
        b.d = std::max(0.0, b.d - 0.4 * a_dt);
        if (b.pressed && b.d < 0.6 * d1) { b.pressed = false; a_click = true; }
    }

    b.cap->setLocalPos(b.x, b.y, b.z0 - b.d);

    static int lastPressed = -1;
    const int p = b.pressed ? 1 : 0;
    if (p != lastPressed)
    {
        lastPressed = p;
        if (b.pressed) b.led->m_material->setColorf(0.10f, 0.90f, 0.20f);
        else           b.led->m_material->setColorf(0.35f, 0.05f, 0.05f);
        b.led->markForUpdate(false);
    }
    mechButton.store(p);
}

static void updateDetent(DetentSlider& d, double a_dt, const cVector3d& a_pos, cVector3d& a_force,
    bool& a_click, bool& a_contact)
{
    const double smin = d.s0;
    const double smax = d.s0 + (d.notches - 1) * d.pitch;
    const double reach = d.hx + TOOL_RADIUS;
    const bool inBand = std::fabs(a_pos.y() - d.y) < d.hy + TOOL_RADIUS &&
        a_pos.z() < d.z0 + d.hh + TOOL_RADIUS && a_pos.z() > d.z0;
    const double dx = a_pos.x() - d.s;

    if (inBand && !d.engaged && std::fabs(dx) < reach) { d.engaged = true; d.side = (dx >= 0.0) ? 1.0 : -1.0; }
    if (d.engaged && (!inBand || d.side * dx > reach + 0.004)) d.engaged = false;

    if (d.engaged)
    {
        // The handle sits against the tool; the snap force is what the hand feels.
        const double sDes = a_pos.x() - d.side * reach;
        const double sNew = clampValue(sDes, smin, smax);
        const double pen = std::fabs(sDes - sNew);
        d.s = sNew;
        const double u = 2.0 * PI * (d.s - d.s0) / d.pitch;
        double fx = -d.detentForce * std::sin(u);   // restoring toward the nearest notch, snapping past the midpoint
        fx += d.side * CONTACT_K * pen;             // hard end stops
        a_force = a_force + cVector3d(fx, 0.0, 0.0);
        a_contact = true;
    }
    else
    {
        const double n = clampValue(std::floor((d.s - d.s0) / d.pitch + 0.5), 0.0, d.notches - 1.0);
        d.s += (d.s0 + n * d.pitch - d.s) * std::min(1.0, 20.0 * a_dt);
    }

    const int idx = static_cast<int>(clampValue(std::floor((d.s - d.s0) / d.pitch + 0.5), 0.0, d.notches - 1.0));
    if (idx != d.lastNotch) { d.lastNotch = idx; a_click = true; }
    d.handle->setLocalPos(d.s, d.y, d.z0 + 0.5 * d.hh);
}

static void updateDoor(double a_dt, const cVector3d& a_pos, const cVector3d& a_vel, cVector3d& a_force, bool& a_contact)
{
    Door& d = g_door;
    const double rx = a_pos.x() - d.px;
    const double ry = a_pos.y() - d.py;
    const double dist = std::sqrt(rx * rx + ry * ry);
    const double phi = std::atan2(ry, rx);
    const double alpha = wrapPi(phi - d.theta);
    const double along = dist * std::cos(alpha);
    const double lateral = dist * std::sin(alpha);
    const double halfT = 0.5 * d.thick + TOOL_RADIUS;
    const bool inZ = a_pos.z() < SURF_Z + d.height + TOOL_RADIUS;
    const bool touching = inZ && along > -TOOL_RADIUS && along < d.length + TOOL_RADIUS &&
        std::fabs(lateral) < halfT + (d.engaged ? 0.004 : 0.0);

    if (touching)
    {
        if (!d.engaged) { d.engaged = true; d.side = (lateral >= 0.0) ? 1.0 : -1.0; }

        const double distC = std::max(dist, 0.04);
        const double delta = std::asin(clampValue(halfT / distC, 0.0, 0.99));
        const double thetaDes = phi - d.side * delta;
        const double thetaNew = clampValue(thetaDes, 0.0, d.maxTheta);
        const double pen = std::fabs(thetaDes - thetaNew) * distC;
        d.theta = thetaNew;

        // Tangential unit vector (direction of increasing angle) and the arm's angular speed.
        const double etx = -std::sin(phi), ety = std::cos(phi);
        const double omega = (a_vel.x() * etx + a_vel.y() * ety) / distC;

        const double res = HINGE_LEVELS[clampValue(static_cast<double>(hingeLevel.load()), 0.0, 4.0) < 0.5 ? 0 :
            static_cast<int>(clampValue(static_cast<double>(hingeLevel.load()), 0.0, 4.0))];
        // Hinge torque: Coulomb friction + viscous damping, plus the return spring while opening.
        double tau = res * (0.06 * std::tanh(std::fabs(omega) / 0.3) + 0.03 * std::fabs(omega));
        if (omega > 0.0) tau += res * 0.12 * d.theta;
        const double sgn = (omega > 0.02) ? 1.0 : ((omega < -0.02) ? -1.0 : 0.0);
        double ft = -sgn * tau / distC;
        ft += d.side * CONTACT_K * pen;                      // end stops (closed / fully open)

        a_force = a_force + cVector3d(ft * etx, ft * ety, 0.0);
        a_contact = true;
    }
    else
    {
        d.engaged = false;
        d.theta = std::max(0.0, d.theta - 0.8 * a_dt);       // spring-loaded: swings shut
    }

    d.mesh->setLocalRot(cIdentity3d());
    d.mesh->rotateAboutGlobalAxisRad(cVector3d(0.0, 0.0, 1.0), d.theta);
    d.mesh->setLocalPos(d.px + 0.5 * d.length * std::cos(d.theta),
        d.py + 0.5 * d.length * std::sin(d.theta),
        SURF_Z + 0.5 * d.height);
    mechDoorDeg.store(d.theta * 180.0 / PI);
}

static void updateMechanisms(double a_dt, const cVector3d& a_pos, const cVector3d& a_vel, cVector3d& a_force,
    bool& a_click, bool& a_contact)
{
    const double dt = clampValue(a_dt, 0.0001, 0.01);
    updateButton(dt, a_pos, a_force, a_click, a_contact);
    updateDetent(g_toggle, dt, a_pos, a_force, a_click, a_contact);
    updateDetent(g_slider, dt, a_pos, a_force, a_click, a_contact);
    updateDoor(dt, a_pos, a_vel, a_force, a_contact);

    mechToggle.store(g_toggle.lastNotch);
    mechSlider.store(g_slider.lastNotch);

    static int lastToggle = -1;
    if (lastToggle != g_toggle.lastNotch)
    {
        lastToggle = g_toggle.lastNotch;
        g_toggle.handle->m_material->setColorf(lastToggle == 1 ? 0.30f : 0.95f, lastToggle == 1 ? 0.85f : 0.65f,
            lastToggle == 1 ? 0.30f : 0.15f);
        g_toggle.handle->markForUpdate(false);
    }
}

//------------------------------------------------------------------------------
// WORKSPACE 4: DYNAMIC BODIES (penalty contact with the cursor, AABB stacking)
//------------------------------------------------------------------------------

// Penetration of the cursor sphere (radius toolR) into a body; n = unit normal from the body toward the cursor.
static double toolBodyPenetration(const DynBody& b, const cVector3d& tp, double toolR, cVector3d& n)
{
    if (!b.disc)
    {
        const cVector3d lo = b.pos - b.half;
        const cVector3d hi = b.pos + b.half;
        const double cx = clampValue(tp.x(), lo.x(), hi.x());
        const double cy = clampValue(tp.y(), lo.y(), hi.y());
        const double cz = clampValue(tp.z(), lo.z(), hi.z());
        const cVector3d d(tp.x() - cx, tp.y() - cy, tp.z() - cz);
        const double dist = d.length();
        if (dist > 1e-9)
        {
            if (dist >= toolR) return 0.0;
            n = d * (1.0 / dist);
            return toolR - dist;
        }
        // cursor centre is inside the box: push out through the nearest face
        double best = tp.x() - lo.x();
        n.set(-1.0, 0.0, 0.0);
        if (hi.x() - tp.x() < best) { best = hi.x() - tp.x(); n.set(1.0, 0.0, 0.0); }
        if (tp.y() - lo.y() < best) { best = tp.y() - lo.y(); n.set(0.0, -1.0, 0.0); }
        if (hi.y() - tp.y() < best) { best = hi.y() - tp.y(); n.set(0.0, 1.0, 0.0); }
        if (tp.z() - lo.z() < best) { best = tp.z() - lo.z(); n.set(0.0, 0.0, -1.0); }
        if (hi.z() - tp.z() < best) { best = hi.z() - tp.z(); n.set(0.0, 0.0, 1.0); }
        return toolR + best;
    }

    const double R = b.half.x();
    if (b.sphere)
    {
        const cVector3d d = tp - b.pos;
        const double dist = d.length();
        if (dist >= R + toolR) return 0.0;
        if (dist < 1e-9) { n.set(0.0, 0.0, 1.0); return R + toolR; }
        n = d * (1.0 / dist);
        return R + toolR - dist;
    }

    // flat puck: contact in the XY plane while the cursor is within its height
    if (std::fabs(tp.z() - b.pos.z()) > b.half.z() + toolR) return 0.0;
    const double dx = tp.x() - b.pos.x(), dy = tp.y() - b.pos.y();
    const double dist = std::sqrt(dx * dx + dy * dy);
    if (dist >= R + toolR) return 0.0;
    if (dist < 1e-9) { n.set(1.0, 0.0, 0.0); return R + toolR; }
    n.set(dx / dist, dy / dist, 0.0);
    return R + toolR - dist;
}

static void updateDynamics(double a_dt, const cVector3d& a_pos, const cVector3d& a_vel, bool a_grip,
    cVector3d& a_toolForce, bool& a_contact)
{
    const double dt = clampValue(a_dt, 0.0001, 0.01);
    const int N = static_cast<int>(dynBodies.size());

    // ---- grab: pick the body the cursor overlaps (with a little reach) ----
    if (!a_grip) dynGrabbed = -1;
    else if (dynGrabbed < 0)
    {
        double best = 0.0;
        for (int i = 0; i < N; ++i)
        {
            cVector3d n;
            const double p = toolBodyPenetration(dynBodies[i], a_pos, TOOL_RADIUS + 0.02, n);
            if (p > best) { best = p; dynGrabbed = i; }
        }
        if (dynGrabbed >= 0) dynGrabOffset = dynBodies[dynGrabbed].pos - a_pos;
    }

    // ---- forces and integration ----
    int touched = -1;
    for (int i = 0; i < N; ++i)
    {
        DynBody& b = dynBodies[i];
        cVector3d F(0.0, 0.0, b.floating ? 0.0 : -b.mass * GRAVITY);

        if (i == dynGrabbed)
        {
            // spring-damper between the cursor and the body: the hand feels weight and inertia
            const double cg = 1.2 * std::sqrt(GRAB_K * b.mass);
            const cVector3d Fs(
                GRAB_K * (a_pos.x() + dynGrabOffset.x() - b.pos.x()) - cg * (b.vel.x() - a_vel.x()),
                GRAB_K * (a_pos.y() + dynGrabOffset.y() - b.pos.y()) - cg * (b.vel.y() - a_vel.y()),
                GRAB_K * (a_pos.z() + dynGrabOffset.z() - b.pos.z()) - cg * (b.vel.z() - a_vel.z()));
            F = F + Fs;
            a_toolForce = a_toolForce - Fs;
            a_contact = true;
            touched = i;
        }
        else
        {
            cVector3d n;
            const double pen = toolBodyPenetration(b, a_pos, TOOL_RADIUS, n);
            if (pen > 0.0)
            {
                const double vrel = (a_vel.x() - b.vel.x()) * n.x() + (a_vel.y() - b.vel.y()) * n.y() +
                    (a_vel.z() - b.vel.z()) * n.z();
                const double Fc = std::min(5.0, CONTACT_K * pen + CONTACT_B * std::max(0.0, -vrel));
                F = F - n * Fc;
                a_toolForce = a_toolForce + n * Fc;
                a_contact = true;
                touched = i;
            }
        }

        if (b.floating)
        {
            F = F + cVector3d(-TETHER_KXY * (b.pos.x() - b.tetherHome.x()),
                -TETHER_KXY * (b.pos.y() - b.tetherHome.y()),
                -TETHER_KZ * (b.pos.z() - b.tetherHome.z()));
            F = F - b.vel * TETHER_C;
        }

        b.vel = b.vel + F * (dt / b.mass);
        if (b.disc && !b.floating) b.vel.z(0.0);
        b.pos = b.pos + b.vel * dt;
    }
    dynTouched.store(touched);

    // ---- box-box (axis aligned) so blocks can be stacked ----
    for (int it = 0; it < 3; ++it)
    {
        for (int i = 0; i < N; ++i)
        {
            for (int j = i + 1; j < N; ++j)
            {
                DynBody& a = dynBodies[i];
                DynBody& c = dynBodies[j];
                if (a.disc || c.disc) continue;

                const double dx = a.pos.x() - c.pos.x(), dy = a.pos.y() - c.pos.y(), dz = a.pos.z() - c.pos.z();
                const double ox = a.half.x() + c.half.x() - std::fabs(dx);
                const double oy = a.half.y() + c.half.y() - std::fabs(dy);
                const double oz = a.half.z() + c.half.z() - std::fabs(dz);
                if (ox <= 0.0 || oy <= 0.0 || oz <= 0.0) continue;

                int axis;
                if (oz <= ox * 1.2 && oz <= oy * 1.2) axis = 2;   // prefer vertical contacts: keeps stacks stable
                else axis = (ox < oy) ? 0 : 1;
                const double ov = (axis == 0) ? ox : (axis == 1 ? oy : oz);
                const double dd = (axis == 0) ? dx : (axis == 1 ? dy : dz);
                const double sgn = (dd >= 0.0) ? 1.0 : -1.0;
                const double nx = (axis == 0) ? sgn : 0.0, ny = (axis == 1) ? sgn : 0.0, nz = (axis == 2) ? sgn : 0.0;

                const double invA = 1.0 / a.mass, invC = 1.0 / c.mass, invS = invA + invC;
                a.pos.set(a.pos.x() + nx * ov * invA / invS, a.pos.y() + ny * ov * invA / invS, a.pos.z() + nz * ov * invA / invS);
                c.pos.set(c.pos.x() - nx * ov * invC / invS, c.pos.y() - ny * ov * invC / invS, c.pos.z() - nz * ov * invC / invS);

                const double vn = (a.vel.x() - c.vel.x()) * nx + (a.vel.y() - c.vel.y()) * ny + (a.vel.z() - c.vel.z()) * nz;
                if (vn < 0.0)
                {
                    const double e = (vn > -0.3) ? 0.0 : std::min(a.restitution, c.restitution);
                    const double jn = -(1.0 + e) * vn / invS;
                    a.vel.set(a.vel.x() + nx * jn * invA, a.vel.y() + ny * jn * invA, a.vel.z() + nz * jn * invA);
                    c.vel.set(c.vel.x() - nx * jn * invC, c.vel.y() - ny * jn * invC, c.vel.z() - nz * jn * invC);

                    if (axis == 2)   // Coulomb friction between stacked blocks
                    {
                        const double rvx = a.vel.x() - c.vel.x(), rvy = a.vel.y() - c.vel.y();
                        const double rv = std::sqrt(rvx * rvx + rvy * rvy);
                        if (rv > 1e-6)
                        {
                            const double mu = 0.5 * (a.floorMu + c.floorMu);
                            const double jt = std::min(rv / invS, mu * jn);
                            const double tx = rvx / rv, ty = rvy / rv;
                            a.vel.set(a.vel.x() - tx * jt * invA, a.vel.y() - ty * jt * invA, a.vel.z());
                            c.vel.set(c.vel.x() + tx * jt * invC, c.vel.y() + ty * jt * invC, c.vel.z());
                        }
                    }
                }
            }
        }
    }

    // ---- disc-disc inside the arena (elastic-ish) ----
    for (int i = 0; i < N; ++i)
    {
        for (int j = i + 1; j < N; ++j)
        {
            DynBody& a = dynBodies[i];
            DynBody& c = dynBodies[j];
            if (!a.inArena || !c.inArena) continue;
            const double dx = a.pos.x() - c.pos.x(), dy = a.pos.y() - c.pos.y();
            const double dist = std::sqrt(dx * dx + dy * dy);
            const double minD = a.half.x() + c.half.x();
            if (dist >= minD || dist < 1e-9) continue;

            const double nx = dx / dist, ny = dy / dist;
            const double invA = 1.0 / a.mass, invC = 1.0 / c.mass, invS = invA + invC;
            const double ov = minD - dist;
            a.pos.set(a.pos.x() + nx * ov * invA / invS, a.pos.y() + ny * ov * invA / invS, a.pos.z());
            c.pos.set(c.pos.x() - nx * ov * invC / invS, c.pos.y() - ny * ov * invC / invS, c.pos.z());
            const double vn = (a.vel.x() - c.vel.x()) * nx + (a.vel.y() - c.vel.y()) * ny;
            if (vn < 0.0)
            {
                const double jn = -(1.0 + std::min(a.restitution, c.restitution)) * vn / invS;
                a.vel.set(a.vel.x() + nx * jn * invA, a.vel.y() + ny * jn * invA, 0.0);
                c.vel.set(c.vel.x() - nx * jn * invC, c.vel.y() - ny * jn * invC, 0.0);
            }
        }
    }

    // ---- floor and walls ----
    for (int i = 0; i < N; ++i)
    {
        DynBody& b = dynBodies[i];
        double minX = -INNER_X + b.half.x(), maxX = INNER_X - b.half.x();
        double minY = FRONT_Y + (b.disc ? b.half.x() : b.half.y()), maxY = BACK_Y - (b.disc ? b.half.x() : b.half.y());
        if (b.inArena)
        {
            minX = arenaRect.x0 + b.half.x(); maxX = arenaRect.x1 - b.half.x();
            minY = arenaRect.y0 + b.half.x(); maxY = arenaRect.y1 - b.half.x();
        }

        double px = b.pos.x(), py = b.pos.y(), pz = b.pos.z();
        double vx = b.vel.x(), vy = b.vel.y(), vz = b.vel.z();
        if (px < minX) { px = minX; if (vx < 0.0) vx = -vx * b.restitution; }
        if (px > maxX) { px = maxX; if (vx > 0.0) vx = -vx * b.restitution; }
        if (py < minY) { py = minY; if (vy < 0.0) vy = -vy * b.restitution; }
        if (py > maxY) { py = maxY; if (vy > 0.0) vy = -vy * b.restitution; }

        bool onFloor = false;
        if (b.disc && !b.floating)
        {
            pz = SURF_Z + (b.sphere ? b.half.x() : b.half.z());
            vz = 0.0;
            onFloor = true;
        }
        else
        {
            const double bottom = b.floating ? b.half.x() : b.half.z();
            if (pz - bottom < SURF_Z)
            {
                pz = SURF_Z + bottom;
                if (vz < 0.0) vz = (vz < -0.35) ? -vz * b.restitution : 0.0;
                onFloor = !b.floating;
            }
        }

        if (onFloor)   // sliding friction on the floor
        {
            const double sp = std::sqrt(vx * vx + vy * vy);
            const double dec = b.floorMu * GRAVITY * dt;
            if (sp <= dec) { vx = 0.0; vy = 0.0; }
            else { vx *= (sp - dec) / sp; vy *= (sp - dec) / sp; }
        }

        b.pos.set(px, py, pz);
        b.vel.set(vx, vy, vz);
        b.mesh->setLocalPos(px, py, pz + b.meshDz);
        if (b.tetherLine != nullptr)
        {
            b.tetherLine->m_pointA = b.tetherAnchor;
            b.tetherLine->m_pointB = b.pos;
        }
    }

    // ---- drop pad: lights up when a block rests on it ----
    {
        int count = 0;
        for (size_t k = 0; k < stackBlockIdx.size(); ++k)
        {
            const DynBody& b = dynBodies[stackBlockIdx[k]];
            if (b.pos.x() > padRect.x0 && b.pos.x() < padRect.x1 && b.pos.y() > padRect.y0 && b.pos.y() < padRect.y1)
                ++count;
        }
        static int lastCount = -1;
        if (count != lastCount && padMesh != nullptr)
        {
            lastCount = count;
            if (count > 0) padMesh->m_material->setColorf(0.25f, 0.85f, 0.35f);
            else           padMesh->m_material->setColorf(0.60f, 0.60f, 0.65f);
            padMesh->markForUpdate(false);
        }
        padCount.store(count);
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
    // Space = virtual grab button (held)
    if (a_key == GLFW_KEY_SPACE)
    {
        gripKeyHeld = (a_action != GLFW_RELEASE);
        return;
    }

    if (a_action != GLFW_PRESS && a_action != GLFW_REPEAT) return;

    if (a_key == GLFW_KEY_ESCAPE || a_key == GLFW_KEY_Q)
    {
        glfwSetWindowShouldClose(a_window, GLFW_TRUE);
        return;
    }

    // Number keys switch workspace. The haptics thread applies the switch.
    if (a_action == GLFW_PRESS)
    {
        int ws = -1;
        if (a_key >= GLFW_KEY_0 && a_key <= GLFW_KEY_5) ws = a_key - GLFW_KEY_0;
        else if (a_key >= GLFW_KEY_KP_0 && a_key <= GLFW_KEY_KP_5) ws = a_key - GLFW_KEY_KP_0;
        if (ws >= 0 && ws < NUM_WORKSPACES)
        {
            requestedWorkspace.store(ws);
            return;
        }

        if (a_key == GLFW_KEY_G) { showGrid = !showGrid.load(); return; }
        if (a_key == GLFW_KEY_B) { showCage = !showCage.load(); return; }
        if (a_key == GLFW_KEY_V) { showForces = !showForces.load(); return; }
        if (a_key == GLFW_KEY_R) { resetRequested = true; return; }
        if (a_key == GLFW_KEY_MINUS) { hingeLevel.store(std::max(0, hingeLevel.load() - 1)); return; }
        if (a_key == GLFW_KEY_EQUAL) { hingeLevel.store(std::min(4, hingeLevel.load() + 1)); return; }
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

// Colour shift on the surface the tool is touching.
static void setTint(cMesh* m, bool on)
{
    if (m == nullptr) return;
    auto it = baseColors.find(m);
    if (it == baseColors.end()) return;
    const float t = on ? 0.45f : 0.0f;
    m->m_material->setColorf(it->second[0] * (1.0f - t) + 1.00f * t,
        it->second[1] * (1.0f - t) + 0.80f * t,
        it->second[2] * (1.0f - t) + 0.20f * t);
    m->markForUpdate(false);
}

static void updateOverlays()
{
    static int lastGrid = -1, lastCage = -1;
    static cMesh* tinted = nullptr;

    const int g = showGrid.load() ? 1 : 0;
    if (g != lastGrid)
    {
        lastGrid = g;
        for (size_t i = 0; i < gridObjects.size(); ++i) gridObjects[i]->setEnabled(g == 1);
    }
    const int c = showCage.load() ? 1 : 0;
    if (c != lastCage)
    {
        lastCage = c;
        for (size_t i = 0; i < cageObjects.size(); ++i) cageObjects[i]->setEnabled(c == 1);
    }

    // force arrow: green (light) to red (at the force limit)
    bool arrow = false;
    if (showForces.load() && forceLine != nullptr)
    {
        IndicatorState st;
        {
            std::lock_guard<std::mutex> lock(indicatorMutex);
            st = indicator;
        }
        const double mag = st.force.length();
        if (mag > 0.03)
        {
            arrow = true;
            const double s = 0.12;                       // metres of arrow per newton
            forceLine->m_pointA = st.pos;
            forceLine->m_pointB = st.pos + st.force * s;
            const float k = static_cast<float>(clampValue(mag / 2.5, 0.0, 1.0));
            forceLine->m_colorPointA.set(0.2f + 0.8f * k, 0.8f - 0.6f * k, 0.2f);
            forceLine->m_colorPointB.set(0.2f + 0.8f * k, 0.8f - 0.6f * k, 0.2f);
            forceTip->m_material->setColorf(0.2f + 0.8f * k, 0.8f - 0.6f * k, 0.2f);
            forceTip->setLocalPos(forceLine->m_pointB);
        }
    }
    if (forceLine != nullptr) forceLine->setEnabled(arrow);
    if (forceTip != nullptr) forceTip->setEnabled(arrow);

    cMesh* want = showForces.load() ? touchedMesh.load() : nullptr;
    if (want != tinted)
    {
        setTint(tinted, false);
        setTint(want, true);
        tinted = want;
    }
}

static string workspaceInfo(int ws)
{
    string s;
    if (ws == 2)
    {
        const int p = poolIndex.load();
        if (p >= 0 && p < static_cast<int>(pools.size())) s = "in " + pools[p].name;
    }
    else if (ws == 3)
    {
        s = string("button ") + (mechButton.load() ? "PRESSED" : "up") +
            " | toggle " + (mechToggle.load() ? "ON" : "OFF") +
            " | slider " + std::to_string(mechSlider.load() + 1) + "/5" +
            " | door " + cStr(mechDoorDeg.load(), 0) + " deg" +
            " | hinge x" + cStr(HINGE_LEVELS[clampValue(static_cast<double>(hingeLevel.load()), 0.0, 4.0) < 0.5 ? 0 :
                static_cast<int>(clampValue(static_cast<double>(hingeLevel.load()), 0.0, 4.0))], 2);
    }
    else if (ws == 4)
    {
        const int t = dynTouched.load();
        if (t >= 0 && t < static_cast<int>(dynBodies.size())) s = "touching " + dynBodies[t].name;
        s += (s.empty() ? "" : " | ");
        s += "blocks on pad: " + std::to_string(padCount.load());
    }
    return s;
}

void renderGraphics(void)
{
    if (viewport == nullptr || world == nullptr) return;

    const int displayW = viewport->getDisplayWidth();
    const int displayH = viewport->getDisplayHeight();
    (void)displayH;

    const int ws = activeWorkspace.load();

    if (labelRates != nullptr)
    {
        labelRates->setText(cStr(freqCounterGraphics.getFrequency(), 0) + " Hz graphics / " +
            cStr(freqCounterHaptics.getFrequency(), 0) + " Hz haptics");
        labelRates->setLocalPos(static_cast<int>(0.5 * (displayW - labelRates->getWidth())), 12);
    }

    if (labelStatus != nullptr)
    {
        const int surfaceIndex = currentSurfaceIndex.load();
        const vector<SurfacePatch>& surfaces = workspaces[ws].surfaces;
        string status;
        if (tool == nullptr)
        {
            status = "Keyboard cursor: I/K X, J/L Y, U/O Z (10 mm per key press)";
        }
        else
        {
            status = "Move over a surface; hold Space to grab";
        }

        if (surfaceIndex >= 0 && surfaceIndex < static_cast<int>(surfaces.size()))
        {
            status += " | " + surfaces[surfaceIndex].name;
            if (currentTextureAmplitude.load() > 0.0)
            {
                status += " | pulse rate: " + cStr(currentTextureFrequencyHz.load(), 1) + " Hz";
                status += " | amplitude: " + cStr(currentTextureAmplitude.load(), 2);
            }
        }
        else
        {
            status += " | no surface contact";
        }

        const string extra = workspaceInfo(ws);
        if (!extra.empty()) status += " | " + extra;

        labelStatus->setText(status);
        labelStatus->setLocalPos(12, 36);
    }

    if (labelWorkspace != nullptr)
    {
        labelWorkspace->setText("[" + std::to_string(ws) + "] " + workspaces[ws].title + "  -  " + workspaces[ws].hint);
        labelWorkspace->setLocalPos(12, 60);
    }

    if (labelHelp != nullptr)
    {
        labelHelp->setText("0-5 workspace | G grid | B cage | V force arrow | R reset | Space grab | - / = hinge");
        labelHelp->setLocalPos(12, 84);
    }

    updateOverlays();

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

    // Used to detect the moment contact with a surface begins.
    auto lastTouchTime = clock_type::now();

    // Smoothed cursor velocity measured over ~50 ms windows (much less noisy
    // than the raw encoder velocity).
    cVector3d speedRefPos(0.0, 0.0, 0.0);
    auto speedRefTime = clock_type::now();
    bool speedRefInit = false;
    cVector3d windowVel(0.0, 0.0, 0.0);

    // Fast low-pass velocity (~10 ms) used by the custom friction / viscosity forces.
    cVector3d prevCursor(0.0, 0.0, 0.0);
    bool prevCursorInit = false;
    cVector3d filtVel(0.0, 0.0, 0.0);

    while (simulationRunning)
    {
        const auto now = clock_type::now();
        double dt = std::chrono::duration<double>(now - previousTime).count();
        previousTime = now;
        dt = clampValue(dt, 0.0001, 0.01);

        // Workspace switch / reset requests from the keyboard are applied here, on the thread that owns the scene.
        const int requested = requestedWorkspace.load();
        if (requested != activeWorkspace.load())
        {
            applyWorkspace(requested);
            filtVel.zero();
        }
        if (resetRequested.exchange(false)) resetCurrentWorkspace();

        freqCounterHaptics.signal(1);
        world->computeGlobalPositions(true);

        const int ws = activeWorkspace.load();
        const vector<SurfacePatch>& surfaces = workspaces[ws].surfaces;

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

            // Fast filtered velocity
            if (prevCursorInit)
            {
                const cVector3d inst = (cursorPosition - prevCursor) * (1.0 / dt);
                filtVel = filtVel * 0.9 + inst * 0.1;
            }
            prevCursor = cursorPosition;
            prevCursorInit = true;

            // Find which surface of the active workspace the proxy is touching, if any.
            int touchingSurface = -1;
            if (tool->m_hapticPoint != nullptr)
            {
                const unsigned int numEvents = tool->m_hapticPoint->getNumCollisionEvents();
                for (unsigned int eventIndex = 0; eventIndex < numEvents; ++eventIndex)
                {
                    cCollisionEvent* event = tool->m_hapticPoint->getCollisionEvent(eventIndex);
                    if (event == nullptr) continue;
                    for (int patchIndex = 0; patchIndex < static_cast<int>(surfaces.size()); ++patchIndex)
                    {
                        if (event->m_object == surfaces[patchIndex].mesh)
                        {
                            touchingSurface = patchIndex;
                            break;
                        }
                    }
                    if (touchingSurface >= 0) break;
                }
            }
            updateTextureFeedback(touchingSurface, windowVel);
            touchedMesh.store(touchingSurface >= 0 ? surfaces[touchingSurface].mesh : nullptr);

            const bool buttonPressed = tool->getUserSwitch(0) || gripKeyHeld.load();
            const cVector3d contactForce = tool->getDeviceGlobalForce();
            cVector3d extraForce(0.0, 0.0, 0.0);
            bool virtualContact = false;
            bool clickEvent = false;

            // ---- custom Coulomb friction on lanes that define a friction coefficient ----
            if (touchingSurface >= 0 && surfaces[touchingSurface].frictionMu > 0.0)
            {
                const SurfacePatch& sp = surfaces[touchingSurface];
                const double Fn = std::fabs(sp.normalAxis == 0 ? contactForce.x() :
                    (sp.normalAxis == 1 ? contactForce.y() : contactForce.z()));
                cVector3d vt = filtVel;
                if (sp.normalAxis == 0) vt.x(0.0);
                else if (sp.normalAxis == 1) vt.y(0.0);
                else vt.z(0.0);
                const double speed = vt.length();
                if (speed > 1e-6 && Fn > 0.0)
                    extraForce = extraForce - vt * (sp.frictionMu * Fn / std::max(speed, 0.03));
            }

            // ---- per-workspace behaviour ----
            if (ws == 0)
            {
                // Pick up a box while the device switch (or Space) is held. Releasing
                // the switch returns it to gravity simulation with its last velocity.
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
            }
            else if (ws == 2)
            {
                updatePools(cursorPosition, filtVel, extraForce);
            }
            else if (ws == 3)
            {
                updateMechanisms(dt, cursorPosition, filtVel, extraForce, clickEvent, virtualContact);
            }
            else if (ws == 4)
            {
                updateDynamics(dt, cursorPosition, filtVel, buttonPressed, extraForce, virtualContact);
            }

            if (extraForce.length() > 0.0) tool->addDeviceGlobalForce(extraForce);

            // Detect the moment the tool first touches a surface (or a virtual object).
            // Only the transition (not touching -> touching) raises the flag.
            const bool touchingNow = (touchingSurface >= 0) || virtualContact;
            if (touchingNow)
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
            if (clickEvent) wallHitPending = true;   // detent / button click

            // Contact indicator (force arrow origin and vector).
            if (tool->m_hapticPoint != nullptr)
            {
                std::lock_guard<std::mutex> lock(indicatorMutex);
                indicator.pos = tool->m_hapticPoint->getGlobalPosProxy();
                indicator.force = tool->getDeviceGlobalForce();
            }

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

            if (ws == 0)
            {
                updateManualTextureFeedback(cursorPosition, cursorVelocity);
                updatePhysics(dt, cursorPosition, cursorVelocity, true);
            }
            else
            {
                // No proxy without a device: virtual objects still respond, forces are discarded.
                updateTextureFeedback(-1, cursorVelocity);
                cVector3d dummyForce(0.0, 0.0, 0.0);
                bool click = false, contact = false;
                if (ws == 3) updateMechanisms(dt, cursorPosition, cursorVelocity, dummyForce, click, contact);
                else if (ws == 4) updateDynamics(dt, cursorPosition, cursorVelocity, gripKeyHeld.load(), dummyForce, contact);
            }

            // Keep the fallback simulation from consuming an entire CPU core.
            cSleepMs(1);
        }
    }

    simulationFinished = true;
}

//------------------------------------------------------------------------------