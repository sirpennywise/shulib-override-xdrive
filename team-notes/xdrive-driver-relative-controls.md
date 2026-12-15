# X-drive: driver-relative controls ("Heading Mode")

Written 2026-12-14 for the X-drive program (`make ROBOT=xdrive`, uploaded to slot 2).

## What it does

In **Heading Mode**, the left stick moves the robot relative to **you, the driver**. It doesn't
matter which way the robot is facing.

| Left stick | The robot moves... |
|---|---|
| Push forward | **away** from you |
| Pull back | **toward** you |
| Push left | to **your** left |
| Push right | to **your** right |

The right stick still **turns** the robot, the same as before. Turning never changes what "away
from you" means.

In **Default Mode**, the sticks work the old way: forward means the way the *robot* is facing.

## Using it, step by step

1. **Place the robot facing away from you** before you start driving. The way it faces at that
   moment becomes "away from me".
2. **Start the program** (slot 2) and wait a couple of seconds for the IMU to finish calibrating.
   - The brain screen (top right) shows **WAITING FOR IMU** until the gyro is ready, then
     **HEADING MODE**.
   - The controller screen (bottom row) shows **Heading Mode**.
3. **Drive.** Push the left stick away from you, and the robot goes away from you, whichever
   way it's pointed.
4. **Re-zero any time with Y.** Point the robot straight away from you and press **Y**. That
   direction becomes the new "away from me". Use it after running the auton, or whenever the
   controls feel rotated.
5. **Press X to switch modes.** X flips between **Heading Mode** and **Default Mode**. The
   controller's bottom row shows which mode you're in. Switching keeps your zero, so going back
   to Heading Mode doesn't need a re-zero.

### If the screen says ROBOT-RELATIVE! (controller: "Heading Mode - Y!")

The program stopped trusting the gyro (for example, the IMU disconnected), so it **fell back to
robot-relative controls** to keep things safe. It stays that way, even if the gyro comes back,
until you **point the robot away from you and press Y**.

This is on purpose. Controls that silently switch between two different meanings in the middle
of a match would be worse than controls that stay in one.

## All the X-drive controller buttons (driver control)

| Button | What it does |
|---|---|
| Left stick | Drive (relative to you in Heading Mode, to the robot in Default Mode) |
| Right stick (left/right) | Turn |
| **X** | Toggle Heading Mode / Default Mode |
| **Y** | Re-zero: "the way the robot faces now is away from me" |
| **B** | Zero the X/Y position readout |
| **A** (press and release) | Run the autonomous route ("skills") |
| **UP** arrow | Drive tuner (feedforward + PID tests) |
| **DOWN** arrow | Tracking-wheel calibration (this used to be X) |

## How it works

### The idea: rotate the stick by the robot's heading

Each tick (every 10 ms) the program reads three things:

- your stick, as "forward/left" **in your frame**;
- the robot's heading from the IMU (fused with odometry);
- the **zero**, the heading the robot had when it faced away from you.

The angle between the robot's heading now and the zero is how far the robot has turned since
then. The program rotates your stick by **minus** that angle. That turns "away from the driver"
into "this direction relative to the robot", and the X-drive drives that direction. The X-drive
can drive any direction without turning, which is why this works so well on it.

In math, with `phi = heading - zero`:

```
robot_forward =  cos(phi) * stick_forward + sin(phi) * stick_left
robot_left    = -sin(phi) * stick_forward + cos(phi) * stick_left
```

Turning is never rotated: "spin left" means the same thing in every frame.

### Nothing touches the gyro or the robot's position

The zero is just a number kept by the driver-control code. Pressing Y does **not** reset the IMU
or the odometry. So a driver pressing Y can never mess up where the autonomous code thinks the
robot is.

## What each piece of code does

All of the X-drive's driver-relative code is in
[`src/programs/xdrive_program.cpp`](../src/programs/xdrive_program.cpp). The rotation, the
fallback and the re-zero themselves are library code that was already there.

### 1. The two drive profiles: what X switches between

```cpp
constexpr teleop::DriverProfile kProfile{.mode = teleop::DriveMode::ArcadeField};
constexpr teleop::DriverProfile kDefaultProfile{.mode = teleop::DriveMode::ArcadeBody};
```

- `kProfile` is **Heading Mode**. `ArcadeField` tells the library's stick-shaping layer
  (`DriveShaper`) to rotate the left stick into the driver's frame.
- `kDefaultProfile` is **Default Mode**. `ArcadeBody` is the plain robot-relative mapping.
- Everything else (the 0.05 deadband, no expo curve, no slew limit) is identical. A
  `static_assert` makes the build fail if the two ever differ in anything but the mode.
- The robot boots in Heading Mode (`bool headingMode = true;` in the program's state).

### 2. The re-zero button: Y

```cpp
constexpr teleop::DriverLoopConfig kLoopConfig{
    ...
    .rezeroButton = hal::ControllerButton::Y,
    ...};
```

The library's driver loop (`teleop::runDriverControl`) watches this button. On each press it
calls `shaper.rezero(heading)`, which stores the current heading as the new zero and clears the
fallback latch.

### 3. The heading the rotation uses

```cpp
[&r] { return driverHeading(r); },
```

`driverHeading()` is in [`src/common/driver_heading.hpp`](../src/common/driver_heading.hpp). It
returns the fused heading, plus a **trusted** flag that is true only when all three hold:

- the position estimate is live;
- the IMU says it's ready;
- no "IMU lost" fault has been raised this run.

If it's not trusted, the library falls back to robot-relative (see above).

### 4. Taking the starting heading as the zero

Inside the driver loop's per-tick callback:

```cpp
if (!st.driverZeroSet) {
    const teleop::HeadingSample h = driverHeading(r);
    if (h.trusted) {
        st.shaper.rezero(h.radians);
        st.driverZeroSet = true;
    }
}
```

- On the **first tick the heading is trusted** (the IMU finished calibrating), the program
  records that heading as the zero. That is what makes "away from me" equal "the way the robot
  faced when I started".
- It happens **once per boot**. After that, only **Y** changes the zero.
- It also clears the fallback that the library latches during the IMU's boot calibration, when
  the heading isn't trusted yet. Without this step you'd have to press Y once at every start.

### 5. The X toggle

```cpp
if (modeButton.update(master.pressed(hal::ControllerButton::X))) {
    st.headingMode = !st.headingMode;
    st.shaper.setProfile(st.headingMode ? kProfile : kDefaultProfile);
}
```

- `modeButton` is a `hal::ButtonEdge`, so it fires once per press, not every tick the button is
  held.
- `setProfile()` swaps the mode. The zero isn't touched, so switching back to Heading Mode uses
  the same "away from me".

### 6. The brain-screen indicator (top right)

`paintDriveMode` reads the library's report for the tick, `DriveShaperState::fieldCentric`, and
shows one of these:

| Brain screen | Controller row 3 | Meaning |
|---|---|---|
| HEADING MODE | Heading Mode | Rotating normally |
| WAITING FOR IMU | Heading Mode | The IMU isn't ready yet (just after boot) |
| ROBOT-RELATIVE! / press Y to fix | Heading Mode - Y! | Fell back. Point away from you and press Y |
| DEFAULT MODE | Default Mode | X turned Heading Mode off |

It only repaints when the mode changes.

### 7. The controller text: `SharedControllerLines`

The controller has a 3-row screen. The fault display was already using all three rows: status
and time, the first fault, and battery. `SharedControllerLines` sits between the fault display
and the controller:

- rows 1 and 2 still show the fault display's status and first fault;
- row 3, which used to show the battery, now shows **Heading Mode** or **Default Mode**;
- it **paces** the writes. The controller ignores text sent within about 50 ms of the last
  write, so the class keeps each row's latest text and sends at most one row every 60 ms. It
  also re-sends the mode row every 2 seconds, in case a write got dropped or the controller
  reconnected.

`flush()` is called every tick from the driver loop.

## Changing things later

- **Different toggle button:** change `hal::ControllerButton::X` in the `modeButton.update(...)`
  line. Don't pick A, B, Y, UP or DOWN, which are already used.
- **Boot in Default Mode instead:** change `bool headingMode = true;` to `false`, and change
  `teleop::DriveShaper shaper{kProfile};` to `shaper{kDefaultProfile}`.
- **Different re-zero button:** change `.rezeroButton` in `kLoopConfig`. The build refuses a
  shoulder button (L1/L2/R1/R2).
- **Different controller words:** edit the `kController` list in `paintDriveMode`. Keep them to
  19 characters or fewer, which is all the controller row shows.

## Troubleshooting

| Symptom | Likely cause, and the fix |
|---|---|
| "Away" is rotated (pushing forward goes sideways) | The zero is from a different direction. Point the robot away from you and press **Y**. |
| Right after running the auton, the directions are off | The auton resets the robot's heading to its route start (facing 0°). Press **Y** with the robot facing away from you. |
| It stays ROBOT-RELATIVE! even after Y | The heading still isn't trusted. Check the IMU cable (port 10) and look for an "IMU" fault on the controller. |
| Controller still shows the battery on row 3 | The old program is on the brain. Re-upload slot 2. |
| Directions drift slowly over a long session | IMU drift. Press **Y** to re-zero. |

## Also changed today: the motion tuning

The drive tuner's results are now in
[`src/robots/xdrive_config.hpp`](../src/robots/xdrive_config.hpp) under `.tuning`:

- **Feedforward:** kS 0.87 V and kV 0.3177 V per in/s.
- **Gains:** heading kP 6.0 and translation kP 4.5, with no kD.
- **Speed limits:** top wheel speed 31.9 in/s, forward speed 45.1 in/s, turning 3.62 rad/s.

Autonomous moves use these. Driver control uses them too, for turning stick positions into motor
voltage.
