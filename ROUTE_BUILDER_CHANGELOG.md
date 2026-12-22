# Route builder changelog

What we changed in the shulib route builder, compared with the stock version. All of it was added on December 14 and 15, 2026, for our X-drive robot.

- **Our version:** [`shulib-route-builder.html`](shulib-route-builder.html), or [open it online](https://sirpennywise.github.io/xdrive-auton/)
- **Source code:** [`tools/route_maker/src/`](tools/route_maker/src)
- **Stock version:** the page built from library commit `d45562130e`

Each snippet below is the main part of the change, not all of it. A `...` marks code that was left out.

## Summary

| # | Change | What it does |
|---|---|---|
| 1 | [Robot size](#1-robot-size) | The robot's square is 19.5 in instead of 15 in |
| 2 | [Robot Outline tool](#2-robot-outline-tool) | Draw or trace the robot's real shape |
| 3 | [Strafe step](#3-strafe-step) | Slide sideways or at any angle |
| 4 | [Strafe in PREVIEW](#4-strafe-in-preview) | PREVIEW can play a Strafe |
| 5 | [End facing on Strafe](#5-end-facing-on-strafe) | Turn while strafing |
| 6 | [End facing on Curve](#6-end-facing-on-curve) | Turn while following a curve |
| 7 | [Wall checks use the real outline](#7-wall-checks-use-the-real-outline) | Allows tighter turns near walls |
| 8 | [Flat 45° corners](#8-flat-45-corners) | Matches an X-drive's angled corners |

## 1. Robot size

**What's new:** the stock page treats every robot as a 15 in square with an open claw at the front. We changed it to a 19.5 in square with no claw, which was our robot's size at the time.

**How to use it:** nothing to do. This is the shape the page uses until you save an outline (change 2).

> **Our robot is now 12 in, and this number is still 19.5.** Use the Robot Outline tool to set the real shape.

**The code** (robot data inside the HTML file):

```json
"footprintIn":19.5
```

## 2. Robot Outline tool

**What's new:** a window for drawing the robot's real shape. The field then draws that shape and checks it against the goals and loaders, instead of using a plain square.

**How to use it:**

1. Click the **Robot outline** button in the top bar.
2. Start in one of two ways:
   - **From measurements:** type the length, width and corner size, then click **Make this shape**.
   - **From a photo:** click **Import a photo…** and choose a picture taken from straight above. Click **Set scale**, click two points, and type the real distance between them. Use **Move** to put the robot's centre on the cross with its front pointing up. Then trace around the edge.
3. Drag points to adjust them. Double-click the outline to add a point, or double-click a point to make it a curve.
4. Click **Save outline**.

The outline is saved in that browser only. Use **Export** and **Import** to move it to another computer. The spacing check between two robots still uses the plain square.

**The code:** `setOutline()` stores the shape, and the obstacle check uses it when there is one.

From [`outline.mjs`](tools/route_maker/src/model/outline.mjs):

```js
function setOutline(id, spec) {
    const poly = spec ? densify(spec) : [];
    if (poly.length < 3 || selfIntersects(poly)) {
        SHAPES.delete(id);
        return false;
    }
    SHAPES.set(id, { spec: { points: cleanPoints(spec.points) }, poly, reach: Math.max(...poly.map(([x, y]) => Math.hypot(x, y))) });
    return true;
}
```

From [`obstacles.mjs`](tools/route_maker/src/model/obstacles.mjs):

```js
    const own = robot && outlineOf(robot.id);  // the Robot outline tool: its own shape, against every structure
    if (own) {
        return { custom: own.poly, reach: own.reach };
    }
```

The window itself is in [`outline_editor.mjs`](tools/route_maker/src/ui/outline_editor.mjs).

## 3. Strafe step

**What's new:** a step that slides the robot straight to a point, sideways or at any angle, while it keeps facing the same way.

**How to use it:**

1. Click **Strafe** in the toolbar, or press **S**.
2. Click where the robot should end up. The field shows a dashed line and the robot at the end.

Only an X-drive or mecanum robot can do this. The page shows an error if the robot is a tank drive.

**The code:** the plan ends at the new point with the same heading, and the export writes `r.strafeTo(x, y)`. The page's robot data was also changed from a tank drive (`"tank":true`) to an X-drive (`"tank":false`).

From [`checks.mjs`](tools/route_maker/src/model/checks.mjs):

```js
                if (tank) {
                    out.push(issue('RC27', 'error', i, 'x', 'This robot is a tank drive: it cannot strafe (slide sideways). '
                        + 'Use Drive instead, or Turn then Drive.'));
                    break;
                }
```

From [`words.mjs`](tools/route_maker/src/ui/words.mjs), the toolbar button:

```js
    { id: 'strafeTo', label: 'Strafe', key: 'S', icon: 'strafe', help: 'Strafe: click where the robot slides to, sideways or at any angle, still facing the same way (X-drive or mecanum)' },
```

**What it exports:**

```cpp
r.strafeTo(-16.49_in, -3.561_in);
```

## 4. Strafe in PREVIEW

**What's new:** at first, PREVIEW refused any route with a Strafe, because it could only simulate a tank drive. We added a simulated X-drive.

**How to use it:** press **PREVIEW** as usual.

The simulated X-drive uses a drive radius of 8.8 in, from our old frame. The robot now uses 5.2 in, so turns in PREVIEW may not match the real robot's exactly.

**The code:** the page tells the engine which drive to use, and the engine switches to the X-drive.

From [`route_lines.mjs`](tools/route_maker/src/model/route_lines.mjs):

```js
                 + (robot.drive && robot.drive.tank === false ? ' drive=x' : '')];  // a holonomic robot: the X-drive stand-in
```

From [`route_preview_run.hpp`](test/route_preview_run.hpp):

```cpp
[[nodiscard]] inline const shulib::kinematics::MatrixKinematics& xDriveStandIn() {
    static const shulib::kinematics::MatrixKinematics k = shulib::kinematics::xDrive(shulib::units::Length{8.8});
    return k;
}
```

## 5. End facing on Strafe

**What's new:** a Strafe can also turn the robot on the way, so it arrives facing the direction you choose.

**How to use it:** select a Strafe step and type an angle in **End facing**. Leave it empty to keep the same heading. The turn usually finishes before the slide does.

**The code:** with an angle, the step exports `r.moveTo` instead of `r.strafeTo`.

From [`export.mjs`](tools/route_maker/src/model/export.mjs):

```js
            code.push(turns ? call('moveTo', [`math::Pose2d{${len(step.x)}, ${len(step.y)}, ${deg(step.headingDeg)}}`], opt)
                            : call('strafeTo', [len(step.x), len(step.y)], opt));
```

**What it exports:**

```cpp
r.moveTo(math::Pose2d{24_in, 12_in, 90_deg});
```

## 6. End facing on Curve

**What's new:** the robot can slide along a curve while turning to face any direction. A normal curve always faces along the path, like a car. The library had no command for this, so we also added a new one to shulib: `holoCurveTo`.

**How to use it:** select a Curve step and type an angle in **End facing**. Leave it empty for a normal curve. It doesn't work with a backwards curve or a tank drive.

**The code:**

From [`export.mjs`](tools/route_maker/src/model/export.mjs):

```js
            code.push(holo ? call('holoCurveTo', [`{${list.join(', ')}}`, deg(step.headingDeg)], opt)
                           : call(step.do, [`{${list.join(', ')}}`], opt));
```

From [`routine.hpp`](include/shulib/chassis/routine.hpp), the new robot command:

```cpp
    Routine& holoCurveTo(std::span<const CurvePoint> points, math::Angle endHeading,
                         const MotionOptions& options = {}) {
        return motionStep("holoCurveTo", [&] { return chassis_->holoCurveTo(points, endHeading, options); });
    }
```

The motion itself is in [`holo_curve.hpp`](include/shulib/motion/holo_curve.hpp).

**What it exports:**

```cpp
r.holoCurveTo({{-36_in, -12_in}, {-24_in, -24_in}}, 90_deg);
```

## 7. Wall checks use the real outline

**What's new:** the wall checks used the plain square even after you saved an outline. Its corners stick out further than the real robot's, so the page refused turns the robot could make. Now they use the outline too.

**How to use it:** save an outline (change 2). There's nothing else to turn on.

**The code:** the check now measures the outline's points instead of the square's four corners.

From [`geometry.mjs`](tools/route_maker/src/model/geometry.mjs):

```js
function bodyCorners(x, y, headingDeg, body) {
    if (typeof body === 'number') {
        return squareCorners(x, y, headingDeg, body);
    }
    const c = Math.cos(headingDeg * DEG);
    const s = Math.sin(headingDeg * DEG);
    return body.poly.map(([fx, fy]) => ({ x: x + fx * c - fy * s, y: y + fx * s + fy * c }));
}
```

From [`checks.mjs`](tools/route_maker/src/model/checks.mjs):

```js
    const own = outlineOf(primary.id);  // the Robot outline tool: the walls are checked with its real shape
    const body = own ? { poly: own.poly } : size;
```

## 8. Flat 45° corners

**What's new:** the outline tool could only round its corners. An X-drive's corners are flat, so it can now cut them at 45°.

**How to use it:**

1. In the Robot Outline tool, choose **Cut flat (45°)**.
2. Type the length of the flat face in **Corner cut**, measured across the corner.
3. Click **Make this shape**.

To change one corner, click its point and use **Cut this corner flat**.

**The code:** each cut corner is replaced by the two ends of its flat face.

From [`outline.mjs`](tools/route_maker/src/model/outline.mjs):

```js
        if (!p.smooth && p.cut > 0 && n >= 3) {
            ...
            const th = Math.acos(clamp(ax * bx + ay * by, -1, 1));  // the corner's inside angle
            if (la && lb && th > 1e-3 && th < Math.PI - 1e-3) {
                const t = Math.min(p.cut / (2 * Math.sin(th / 2)), la / 2, lb / 2);  // back along each side; never past half
                out.push({ x: p.x + ax * t, y: p.y + ay * t, smooth: false }, { x: p.x + bx * t, y: p.y + by * t, smooth: false });
                return;
            }
        }
```
