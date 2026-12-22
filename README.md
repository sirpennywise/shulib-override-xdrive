# shulib X-drive: set it up on a new robot

This repo holds the code for our VEX V5 X-drive robot. To use it on another X-drive, you change the settings below, upload, and run three calibrations.

**You need:** a V5 brain and controller, four drive motors at 45°, an inertial sensor (IMU), and two unpowered tracking wheels (one rolls forward, one rolls sideways). Each tracking wheel can use a V5 Rotation Sensor or the red 3-wire encoder. The distance sensors, LED strip and AI Vision Sensor are optional.

- [What to change, at a glance](#what-to-change-at-a-glance)
- [Step by step](#step-by-step)
- [Controls](#controls)
- [Route builder](#route-builder)
- [Calibration programs, and how to install each one](#calibration-programs-and-how-to-install-each-one)
- [If something goes wrong](#if-something-goes-wrong)

## What to change, at a glance

"Ours" is the value for our robot, so you can see what a normal number looks like.

**Every robot: [`src/robots/xdrive_config.hpp`](src/robots/xdrive_config.hpp)**

| Field | What it is | Ours | Where you get it |
|---|---|---|---|
| `.ports` | Drive motors, in this order: **front left, back left, back right, front right**. A minus sign reverses a motor. | `{-12, -11, -10, -9}` | Your wiring, then step 5 |
| `.cartridge` | Motor cartridge: `Red`, `Green` or `Blue` | `Green` | Look at the motors |
| `.imuPort` | IMU port | `5` | Your wiring |
| `.driveRadius` | Robot centre to a drive wheel, inches | `5.2` | Tape measure, then the drive tuner |
| `.forward` → `.port` | Sensor on the tracking wheel that rolls **forward**: a Rotation Sensor's port number, or `k3WireEncoder` | `k3WireEncoder` | Your wiring, see step 3 |
| `.lateral` → `.port` | Same, for the tracking wheel that rolls **sideways** | `18` | Your wiring, see step 3 |
| `.reversed` (both wheels) | `true` if that sensor counts backwards | `true`, `false` | Step 5 |
| `.wheelDiameter` (both wheels) | Tracking wheel size, inches | `2.8086`, `2.8339` | Printed size, then wheel calibration |
| `.offset` (both wheels) | How far each tracking wheel is from the robot's centre, inches | `-0.45`, `-1.12` | Offset tool |
| `.walls` → `.left`, `.right` | Left and right distance sensor ports | `1`, `3` | Your wiring |
| `.tuning` | Motor power, PID and top speeds | see the file | Drive tuner |

The drive wheels' size isn't a setting. The drive tuner measures how fast the robot really goes.

**Only if your robot is different here**

| File | Field | What it is | Ours |
|---|---|---|---|
| [`include/shulib/hal/adi_pod.hpp`](include/shulib/hal/adi_pod.hpp) | `kAdiPodTopPort`, `kAdiPodBottomPort` | 3-wire encoder's two ports. Skip this if you use two Rotation Sensors. | `'A'`, `'B'` |
| [`src/programs/xdrive_wheel_cal.hpp`](src/programs/xdrive_wheel_cal.hpp) | `kFrontDistancePort`, `kBackDistancePort` | Front and back distance sensors | `2`, `4` |
| [`src/programs/xdrive_home.hpp`](src/programs/xdrive_home.hpp) | `kBackPort` | Back distance sensor (return home) | `4` |
| same file | `kBackLensIn` | Robot centre to the back sensor's lens, inches | `5.94` |
| [`src/programs/xdrive_home_plan.hpp`](src/programs/xdrive_home_plan.hpp) | `kRobotRadius` | Robot centre to its farthest corner, inches | `7.12` |
| [`src/programs/xdrive_auton.hpp`](src/programs/xdrive_auton.hpp) | `e.start` in `skillsEntry()` | Where the robot starts on the field | `(-64.205, 0)`, facing 0° |
| same file | `skillsSteps()` | The autonomous route | our skills route |
| [`src/common/led_picker.hpp`](src/common/led_picker.hpp) | `kLedPort`, `kLedCount` | LED strip | `'C'`, `70` |
| [`src/programs/xdrive_tags.hpp`](src/programs/xdrive_tags.hpp) | `kCameraPort`, `kFrontPort` | Camera and front distance sensor (AprilTag test) | `7`, `2` |
| [`src/programs/xdrive_tags_plan.hpp`](src/programs/xdrive_tags_plan.hpp) | `kFrontIn`, `kCameraFwdIn` | Robot centre to its front, and to the camera lens, inches | `6.0`, `5.0` |

## Step by step

### 1. Install the tools

1. Install [VS Code](https://code.visualstudio.com/) and its **PROS** extension. Let the extension install its toolchain.
2. Install [Python 3](https://www.python.org/downloads/) and [Git](https://git-scm.com/downloads).
3. Download this repo and open the folder in VS Code:

```powershell
git clone https://github.com/sirpennywise/shulib-override-xdrive.git
```

Run every command below in the **PROS Terminal** (the PROS icon in VS Code → **Integrated Terminal**), from the repo's folder.

### 2. Write down your ports

Edit [`RobotPortsList.txt`](RobotPortsList.txt) to match your robot. The code doesn't read this file. It's there so you have one list to copy from.

### 3. Put your ports in the code

1. In `src/robots/xdrive_config.hpp`, set the motor ports, cartridge, IMU port and distance sensor ports. For now, give **all four motors the same sign**.
2. Choose the sensor for each tracking wheel. `.forward` is the wheel that rolls forward, and `.lateral` is the one that rolls sideways:

   | Sensor on the wheel | What to type in `.port` |
   |---|---|
   | V5 Rotation Sensor | its port number, such as `18` |
   | Red 3-wire encoder | `k3WireEncoder` |

   **Two Rotation Sensors** (17 and 18 are examples, so use your own ports):

   ```text
   .forward = {.port = 17,
   .lateral = {.port = 18,
   ```

   **If you use a 3-wire encoder:** set its two ports in `adi_pod.hpp`, and leave smart port 21 empty, because the code uses that number for it. Only one wheel can use a 3-wire encoder.

   Set `.reversed` to `false` on both wheels for now. Step 5 checks it.
3. If you have front and back distance sensors, set their ports in `xdrive_wheel_cal.hpp` and `xdrive_home.hpp`.
4. No left or right distance sensor? Set that port to `0`.

### 4. Put in rough sizes and upload

1. Measure from the robot's centre to a drive wheel and put it in `.driveRadius`.
2. Set both `.wheelDiameter` values to the size printed on the wheels, such as `2.75`.
3. Plug the brain into the computer and upload to slot 1:

```powershell
python tools/upload_xdrive.py
```

To use another slot, add its number, for example `python tools/upload_xdrive.py 2`. The first build takes a few minutes.

**If the brain says `X-DRIVE REFUSED AT BOOT`,** a port doesn't match what's plugged in. The screen names the port. (It also says every port is "invented". That's old wording, so ignore it.)

### 5. Check the directions

Keep the robot still for about 3 seconds after starting the program, while the IMU calibrates.

**Sensors first.** Push the robot by hand and watch the numbers on the brain:

| Move the robot | This should go up | If it goes down |
|---|---|---|
| Forward | X | Change `.reversed` under `.forward`: `false` to `true`, or `true` to `false` |
| Left | Y | Change `.reversed` under `.lateral` the same way |
| Turn left (counter-clockwise) | H | Check that the IMU is mounted flat |

Upload again after changing `.reversed`, and get this right before you run the calibrations.

**Then the motors.** Put the robot on blocks with its wheels off the ground. Press **X** until the screen says `DEFAULT MODE`, then push the right stick left. All four wheels should turn the way that spins the robot left.

- **All four are backwards:** flip the sign of all four ports.
- **One is backwards:** flip that one.

Put it on the floor and drive gently. If it still moves in odd directions, check that the ports are in the right order.

### 6. Calibrate, in this order

Type each result into `xdrive_config.hpp` and upload again before starting the next one. The full instructions are [further down](#calibration-programs-and-how-to-install-each-one).

1. **Wheel calibration** gives both `.wheelDiameter` values.
2. **Offset tool** gives both `.offset` values.
3. **Drive tuner** gives `.driveRadius` and everything in `.tuning`.

### 7. Set the size and start position

Do this **before** using autonomous or return home. With the wrong size, the robot can hit a wall or a goal.

1. In `xdrive_auton.hpp`, set `e.start`. With the robot's back against the left wall, x is `-70.205` plus the distance from the robot's back to its centre. Ours is 6 in, which gives `-64.205`.
2. In `xdrive_home.hpp` and `xdrive_home_plan.hpp`, set `kBackLensIn` and `kRobotRadius`.
3. Make your own route with the [route builder](#route-builder). Our route is planned for a 12 in robot, so don't run it on a different one.

## Controls

These are for the main X-drive program.

| Button | What it does |
|---|---|
| Left stick / right stick | Move / turn |
| X | Switch between Heading Mode (moves relative to the driver) and Default Mode (moves relative to the robot) |
| Y | Heading Mode: make "away from me" the way the robot faces now |
| B | Set X and Y on the screen to zero |
| Down | Open wheel calibration |
| Up | Open the drive tuner |
| A | Run the autonomous route after a 3 second countdown. **Any button stops it.** |
| L1 + R1 | Drive back to the start position. **Any button or stick stops it.** |

Return home only works if the program was started with the robot at its start position, or an autonomous run set it. It avoids the goals and loaders, but **can't see other robots or loose game pieces**.

## Route builder

[`shulib-route-builder.html`](shulib-route-builder.html) is the page for planning routes. Download it and double-click it. It works offline in Edge, Chrome or Firefox. The same page is online at [sirpennywise.github.io/xdrive-auton](https://sirpennywise.github.io/xdrive-auton/). The [route builder changelog](ROUTE_BUILDER_CHANGELOG.md) lists what we added to the stock version.

1. Click **Robot outline** (top bar) and draw your robot's shape. **Don't skip this:** until you do, the page plans for a 19.5 in square, which was our old robot.
2. Place the start, add steps, and press **PREVIEW** to watch the route.
3. Press **Export**, then **Copy the code**.
4. In `src/programs/xdrive_auton.hpp`, replace the `r.` steps inside `skillsSteps()` with yours, and set `e.start` to your route's start.
5. Upload again.

Use **Copy the code**, not the page's options that write to the shulib folder. Those write a file for our other robots, and the X-drive doesn't use it.

## Calibration programs, and how to install each one

| Program | What it gives you | How it's installed |
|---|---|---|
| [Wheel calibration](#wheel-calibration) | Tracking wheel sizes | Built into the X-drive program |
| [Offset tool](#offset-tool) | Tracking wheel positions | Its own program |
| [Drive tuner](#drive-tuner) | Drive radius, motor power, PID, top speeds | Built into the X-drive program |
| [Encoder test](#encoder-test) | Checks that both tracking wheels are counting | Its own program |
| [3-wire port check](#3-wire-port-check) | Finds a bad or misplugged 3-wire encoder | Its own program |
| [AprilTag goal test](#apriltag-goal-test) | Not a calibration: tests the camera by driving to goals | Built from this repo |

### Wheel calibration

**Install:** nothing extra. It's in the X-drive program from step 4.

**Needs:** a distance sensor facing a wall, and about 5 ft of clear floor. Front or back sensors measure the forward wheel. Left or right sensors measure the sideways wheel.

1. Put the robot a few inches from a wall and square to it.
2. Press **Down** to open it.
3. Press **Up** or **Down** to drive 48 in forward or backward. Press **Left** or **Right** to strafe 48 in. **B stops it.**
4. Do at least two runs each way.
5. Copy the two green `USE` numbers into the `.wheelDiameter` fields: forward wheel into `.forward`, sideways wheel into `.lateral`.

**No distance sensors?** Zero the screen with **B**, push the robot exactly 48 in by hand, and read X (or Y for sideways). New diameter = old diameter × 48 ÷ the reading.

### Offset tool

**Install:**

1. Create an empty project next to this repo, and copy the tool into it:

```powershell
pros conductor new-project ../offset_tool v5 4.2.3
```

```powershell
Copy-Item tools/calibration/offset_tool/main.cpp ../offset_tool/src/main.cpp
```

2. Open `../offset_tool/src/main.cpp` and set your ports near the top: `drive`, `imu`, `kForwardPort` and `kLateralPort`. Use the same motor signs as `xdrive_config.hpp`, and copy each wheel's `.port` and `.reversed` from there too. Set the two wheel diameters to your wheel calibration results.
3. Build it and upload it to slot 4. Keep the word `all`: without it, the brain can end up with an empty program.

```powershell
pros make all --project ../offset_tool
```

```powershell
pros upload --project ../offset_tool --slot 4 --name "Offset Tool"
```

**Use it:**

1. Put the robot on field tiles with clear space all around. It spins 5 turns each way.
2. Push it by hand first. Both wheel numbers on the screen should change.
3. Press **A** to start. **B or any stick stops it.**
4. Copy the two results into the `.offset` fields: forward wheel into `.forward`, lateral wheel into `.lateral`. Keep the minus signs.

It should first spin **counter-clockwise**. If it doesn't, stop it and check the motor signs. If it says the directions disagree, run it again.

### Drive tuner

**Install:** nothing extra. It's in the X-drive program from step 4.

**Needs:** clear floor 20 in ahead of the robot and 4 in on the sides and behind, plus room to spin. Use a charged battery.

1. Press **Up** to open it. Use **Up** and **Down** to pick a test, and press and release **A** to run it. **Any button stops a test.**
2. Run **1 FEEDFORWARD**. Type these into `xdrive_config.hpp`:

| On the screen | Goes into |
|---|---|
| `kS`, `kV` | `.wheelFf` |
| `R` | `.driveRadius` |
| `top` | `.maxWheelSpeed` |
| `top` × 1.414 | `.maxLinearSpeed` |
| `top` ÷ `R` | `.maxAngularSpeed` |

3. Upload, then run **2 TURN PID** and **3 DRIVE PID**. Put the `TURN` numbers in `.heading` and the `DRIVE` numbers in `.translation`.
4. Upload again. The tuner doesn't save anything itself, so write the numbers down before you turn the robot off.

### Encoder test

This never moves the motors.

**Install:** follow the offset tool's steps, but use `encoder_test` in place of `offset_tool`, slot 5, and the name "Encoder Test". Set `kForwardPort` and `kLateralPort` at the top of its `main.cpp` to the same values as `.port` in `xdrive_config.hpp`.

**Use it:** spin each wheel by hand. One full turn should change its number by about 360. Press **A** to zero both.

### 3-wire port check

This never moves the motors. Use it when a 3-wire encoder reads nothing.

**Install:** follow the offset tool's steps, but use `adi_check` in place of `offset_tool`, slot 6, and the name "Port Check". There are no ports to set.

**Use it:** slowly spin the encoder's wheel. The screen shows which 3-wire ports are changing and tells you what's wrong. Press **A** to switch between ports and encoder counts, and **X** to zero them.

### AprilTag goal test

This drives to the goals with AprilTags 0, 3 and 2, using an AI Vision Sensor. **It's still being tested, so stay ready to stop it.**

**Install:** set the camera and front sensor fields in the table at the top, then build it and upload it to slot 3:

```powershell
make ROBOT=xdrive PROGRAM=tags
```

```powershell
pros upload --slot 3 --name AprilTags
```

**Use it:** put the robot at (-64, 0) facing the middle goal. Start the program, wait for `READY`, then press and release **A**. **Any button or stick stops it.** The goal positions are `kGoals` in `xdrive_tags_plan.hpp`.

## If something goes wrong

| Problem | Try this |
|---|---|
| `REFUSED AT BOOT` | The screen names the port that doesn't match. Fix the wiring or `xdrive_config.hpp`. |
| X or Y doesn't change when you push the robot | Run the encoder test. Check that the tracking wheel touches the floor. |
| X and Y change a lot when the robot spins in place | Run the offset tool again. |
| Distances are off by the same percentage every time | Run wheel calibration again. |
| The robot shakes or overshoots when it stops | Run the drive tuner again. |
| `pros` or `make` isn't found | Use the PROS Terminal in VS Code, not a normal one. |

To see the robot's full log, leave it plugged in and run:

```powershell
pros terminal
```

## More about the library

- [Library overview](docs/library-overview.md): what shulib does, how it's laid out, and how it's tested. This used to be the README.
- [User guide](docs/guide/README.md) and [recipes](docs/cookbook/README.md)
- [License](LICENSE) (MIT)
