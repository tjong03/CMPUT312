# Dual-Modal Haptic Arm
*Project files in: /brickx_submission/final_project/hapticArmSim*
A desktop haptic interface that renders virtual objects through **two channels at once**:

| Channel | Hardware | What it renders |
|---|---|---|
| **Kinesthetic** (force) | Custom 3-DOF arm: three mjbots moteus motors on a CAN-FD bus, via an mjbots fdcanusb | Shape, stiffness, friction, viscosity, mass, detents, joint limits |
| **Vibrotactile** | Arduino + Adafruit DRV2605 haptic driver + ERM vibration motor (LRA supported) | Contact taps and surface texture while sliding |

A [CHAI3D](https://www.chai3d.org) scene (`main.cpp`) simulates the virtual world, reads the arm's position, and sends the resulting forces to the motors and vibration cues to the Arduino. It runs on Windows and Linux.

---

## System overview

```
                 +--------------------- PC (C++17) ----------------------+
                 |                                                       |
 haptics thread  |  CHAI3D tool/proxy + custom force models              |
                 |        |  forces                      ^ position      |
                 |        v                              |              |
                 |  cMoteusArmDevice  --  Fdcanusb  --  SerialPort       |---- USB-CDC ---> fdcanusb ---> CAN-FD ---> 3x moteus
                 |  (kinematics, gravity comp,                           |
                 |   limits, torque frames)                              |
                 |                                                       |
 graphics thread |  render scene + HUD                                   |
                 |  streamVibration() -- ArduinoHaptic -- SerialPort     |---- USB serial --> Arduino --I2C--> DRV2605 --> motor
                 +-------------------------------------------------------+
```

The two threads communicate through atomics: the haptics thread decides *what the user is touching and how fast they are sliding*; the graphics thread turns that into vibration packets.

## The arm

Three moteus-driven joints, all in torque mode:

| CAN ID | Joint | Role |
|---|---|---|
| 1 | Base | Yaw about the vertical axis |
| 2, 3 | Coaxial 5-bar | Two links on a common axis. Their sum gives elevation (`alpha`), their difference gives reach (`beta`) |

Geometry (`cMoteusArmDevice.h`): lower link `L1` = 180 mm, upper link `L2` = 200 mm, motor axis height 150 mm, end-effector offset 65 mm. The physical workspace radius is 0.20 m and is scaled 3x into the scene (`WORKSPACE_RADIUS` = 0.60 in `main.cpp`), so 1 cm in the scene is about 3.3 mm of arm travel.

### Control details

- **Torque control.** Each cycle sends a moteus position-mode frame with `kp = kd = 0` and a feed-forward torque, plus a 0.25 s watchdog. If the PC stops talking, the motors time out on their own.
- **One batched USB write per cycle.** All three frames go out together; the driver then waits up to 3 ms for the replies (`Fdcanusb::blockingCycle`).
- **Forces to torques.** `tau = J^T F` for the base yaw and the 5-bar, then divided by gear ratio and signed per motor mounting direction.
- **Gravity compensation and light joint damping** keep the arm from sagging or drifting when released.
- **Torque headroom scaling.** Haptic torque is scaled down uniformly if gravity compensation plus the haptic torque would exceed a motor's limit, so the force *direction* is preserved.
- **Safety layers**
  - Force magnitude limit (`MAX_RENDER_FORCE_N` = 2.5 N)
  - Per-force-step slew limit (`MAX_FORCE_STEP_N`)
  - Torque clamps (0.50 N·m base, 0.60 N·m arm joints)
  - Software joint-limit virtual walls in motor revolutions
  - Zero force if any motor misses more than 3 consecutive replies (stale angles)
  - Automatic stop-frame reset when a motor reports a fault or position timeout
  - On exit, STOP is sent with an acknowledgement and retried up to 10 times

## Vibrotactile channel

`vibration_moto.ino` drives the DRV2605 in real-time-playback mode. Wire protocol (115200 baud, PC to Arduino only):

| Bytes | Meaning |
|---|---|
| `0` | Motor off |
| `128..251` | Play DRV2605 library effect `(byte - 128)` |
| `0xFF, level, hz` | Texture: pulse at `hz` pulses/s at strength `level` (1..127). `hz = 0` is a constant buzz; `level = 0` stops |

The PC streams a packet every 20 ms. If nothing arrives for 250 ms, the Arduino stops the motor itself.

How the PC chooses what to send (`streamVibration()` in `main.cpp`):

- **Tap.** The first moment of contact with a surface or virtual object sends an 80 ms tap. Texture is held off for a further 300 ms so the tap stays distinct.
- **Texture.** While sliding on a textured surface, pulse rate = sliding speed / grain spacing (a grain spacing is treated as a spatial wavelength). Speed is measured over a 50 ms window and only counts motion *along* the surface. The result is clamped to 8–80 pulses/s on the wire, and strength has a floor so weak surfaces are still felt.
- **Detents and buttons** in workspace 3 also trigger a tap.

## Virtual workspaces

Switch at any time with the number keys.

| Key | Workspace | Contents |
|---|---|---|
| `0` | Original | Three vibrotactile texture strips (coarse / medium / fine), vibrating walls, pushable boxes of different mass |
| `1` | Geometry and surface features | Sphere, cylinder, torus, ramps (15/30/45 degrees) and stairs, grooves, hills |
| `2` | Material and compliance palette | Stiffness pads, friction lanes, viscous pools, geometry vs. vibrotactile-only texture |
| `3` | Mechanisms and precision tasks | Peg slots, button, toggle, 5-notch slider, hinged door with adjustable resistance, maze |
| `4` | Dynamic and multi-body objects | Mass set, stack-to-pad task, pucks in an arena, tethered ball |
| `5` | Spatial and visual reference aids | Overlays on by default: grid, reach cage, contact-force arrow |

Surfaces can define custom Coulomb friction. Virtual objects that CHAI3D's proxy doesn't handle (bodies, buttons, pools, the door) use penalty contact (`CONTACT_K`, `CONTACT_B`).

## Controls

| Key | Action |
|---|---|
| `0`–`5` | Switch workspace |
| `Space` | Hold to grab (workspaces 0 and 4). The arm has no button, so this acts as one |
| `R` | Reset bodies in the current workspace |
| `G` / `B` / `V` | Toggle grid / reach cage / force arrow and touched-surface tint |
| `-` / `=` | Hinge resistance down / up (workspace 3) |
| `F` | Full screen |
| `M` | Mirror display vertically |
| `Q` / `Esc` | Quit |

If the arm cannot be opened, the program falls back to a keyboard cursor: `I`/`K` = ±X, `L`/`J` = ±Y, `O`/`U` = ±Z.

## Building

**Requirements:** C++17 compiler, CMake 3.16+, OpenGL, [CHAI3D](https://www.chai3d.org) (built), GLFW 3.3+ (or CHAI3D's bundled copy), and the header-only [mjbots/moteus](https://github.com/mjbots/moteus) protocol library (downloaded automatically unless you point at a local clone).

```bash
# 1. Build CHAI3D once
cd /path/to/chai3d && cmake -B build && cmake --build build -j

# 2. Build this project
cmake -B build -DCHAI3D_ROOT=/path/to/chai3d
cmake --build build -j
```

| CMake option | Purpose |
|---|---|
| `CHAI3D_ROOT` | CHAI3D source tree (required) |
| `CHAI3D_BUILD_DIR` | CHAI3D build directory, if not `<CHAI3D_ROOT>/build` |
| `MOTEUS_ROOT` | Local moteus clone. Empty = fetch `mjbots/moteus` `main` automatically |
| `USE_CHAI3D_GLFW` | Use CHAI3D's bundled GLFW instead of the system one |

The executable is `haptic_scene`. Run it from a folder containing `bee.jpg` (the back-wall texture), or the wall falls back to plain blue.

### Source layout

| File | Role |
|---|---|
| `main.cpp` | Scene, workspaces, force models, haptics thread, graphics loop, vibration streaming |
| `cMoteusArmDevice.{h,cpp}` | CHAI3D device: kinematics, torque mapping, gravity compensation, limits, safety |
| `Fdcanusb.{h,cpp}`, `CanFrame.h` | fdcanusb ASCII protocol driver |
| `ArduinoHaptic.{h,cpp}`, `vibration_moto.ino` | PC-side vibration link and the Arduino firmware |
| `SerialPort.h`, `SerialPortWin32.cpp`, `SerialPortPosix.cpp` | Cross-platform serial port (Win32 COM / POSIX termios) |
| `Platform.{h,cpp}` | Default port names, 1 ms timer scope on Windows |

## Running

```bash
./haptic_scene                                   # defaults below
./haptic_scene --arm-port /dev/ttyACM0 --arduino-port /dev/ttyACM1
./haptic_scene --arduino-port none               # arm only, no vibration
```

| | Windows | Linux |
|---|---|---|
| Arm (fdcanusb) default | `COM3` | `/dev/ttyACM0` |
| Arduino default | `COM4` | `/dev/ttyACM1` |

- **Linux permissions:** add yourself to the `dialout` group (`sudo usermod -aG dialout $USER`, then log out and in). Prefer `/dev/serial/by-id/...` paths, which survive re-plugging.
- **Arduino start-up:** opening its port resets most boards, so start-up pauses about 2 s.
- **Arduino sketch:** needs the `Adafruit_DRV2605` library. Select `useERM()` / library 1 for an ERM motor, or `useLRA()` / library 6 for an LRA.
- **Start-up check:** the arm should hold position against gravity but be freely movable. Before raising stiffness, torque limits or `MAX_RENDER_FORCE_N`, confirm joint-limit behaviour with the arm supported.

## Tuning

| Setting | Location | Effect |
|---|---|---|
| `INITIAL_HAPTIC_STIFFNESS` | `main.cpp` | Surface stiffness (conservative default 50) |
| `CONTACT_K`, `CONTACT_B`, `GRAB_K` | `main.cpp` | Virtual-object contact and grab springs |
| `MAX_RENDER_FORCE_N`, `MAX_FORCE_STEP_N` | `cMoteusArmDevice.h` | Output force cap and per-cycle slew |
| `MAX_*_TORQUE_NM`, `MOTOR_MIN/MAX_REV` | `cMoteusArmDevice.h` | Torque clamps and joint limits |
| `GRAV_K_LOW`, `GRAV_W_APEX` | `cMoteusArmDevice.h` | Gravity compensation (depends on link and end-effector mass) |
| `VIB_GAIN`, `MIN_LEVEL`, `CLICK_*` | `streamVibration()` | Vibration strength, floor, and tap shape |

## Diagnostics

Written to stderr:

- `[slow] gap=… bus=… replies=…` — a control cycle was late, the bus round trip was slow, or fewer than two motors replied
- `[miss] m1=… m2=… m3=… of N` — dropped-reply counts per motor, every 300 cycles
- `[fdcanusb] got … of N` — fewer replies than expected within the 3 ms deadline
- `[FAULT] Motor N fault=…` — a motor entered fault or position-timeout and will be reset with a stop frame
