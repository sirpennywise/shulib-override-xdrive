// strafe.test.mjs — the Strafe step (strafeTo, 2026-12-15): Routine::strafeTo, a slide to a FIELD point that holds
// the robot's heading. Only a holonomic drive does it: the fixture robots are tanks (refused, RC27), so the slide
// itself is checked on a copy of robot x described as an X-drive (`tank: false`).
import test from 'node:test';
import assert from 'node:assert/strict';
import { checkRoute } from '../src/model/checks.mjs';
import { newRoute, setStart, addStep, plannedPoses, STEP_KINDS, MOTION_KINDS } from '../src/model/route.mjs';
import { exportRegion } from '../src/model/export.mjs';
import { routeLines } from '../src/model/route_lines.mjs';
import { stepPoses } from '../src/model/pair.mjs';
import { stepTitle } from '../src/ui/words.mjs';
import { fixtureRobot } from './helpers.mjs';

const TANK = fixtureRobot('x');
const XDRIVE = { ...TANK, drive: { ...TANK.drive, tank: false } };
const FIELD = TANK.field;
const START = { x: -36, y: -60, headingDeg: 0 };

function route(steps, start = START) {
    let r = setStart({ ...newRoute(), together: false }, start);
    for (const s of steps) {
        r = addStep(r, s);
    }
    return r;
}

test('strafeTo is a step kind and a motion (it carries speed, time limit and how close)', () => {
    assert.ok(STEP_KINDS.includes('strafeTo'));
    assert.ok(MOTION_KINDS.has('strafeTo'));
});

test('the plan: a strafe ends at its point STILL FACING the way it started', () => {
    const r = route([{ do: 'strafeTo', x: -36, y: -40 }]);
    const p = plannedPoses(r)[0];
    assert.deepEqual(p.to, { x: -36, y: -40, headingDeg: 0 });
    const poses = stepPoses(r.steps[0], p);
    assert.ok(poses.length > 10);
    assert.ok(poses.every((q) => q.headingDeg === 0));  // the swept square never turns
    assert.deepEqual(poses[poses.length - 1], { x: -36, y: -40, headingDeg: 0 });
});

test('the plan: a turn then a strafe at an angle keeps the turned heading', () => {
    const r = route([{ do: 'turnTo', headingDeg: 90 }, { do: 'strafeTo', x: -24, y: -48 }]);
    assert.deepEqual(plannedPoses(r)[1].to, { x: -24, y: -48, headingDeg: 90 });
});

test('the export writes r.strafeTo(x, y) with its words, and its care like any motion', () => {
    const r = route([{ do: 'strafeTo', x: -36, y: -40, care: { maxSpeedInPerS: 20 } }]);
    const text = exportRegion([r], XDRIVE);
    assert.match(text, /r\.strafeTo\(-36_in, -40_in, /);
    assert.match(text, /STRAFE to \(-36, -40\) in: about 20 in, sliding straight there, still facing 0 deg/);
});

test('checks: an X-drive strafe is clean; a tank is refused by name (RC27)', () => {
    const r = route([{ do: 'strafeTo', x: -36, y: -40 }]);
    assert.deepEqual(checkRoute(r, [XDRIVE], FIELD).filter((i) => i.level === 'error'), []);
    const tank = checkRoute(r, [TANK], FIELD).filter((i) => i.code === 'RC27');
    assert.equal(tank.length, 1);
    assert.match(tank[0].words, /tank drive: it cannot strafe/);
});

test('checks: a strafe needs a point, and its end may not be past a wall', () => {
    const none = checkRoute(route([{ do: 'strafeTo' }]), [XDRIVE], FIELD);
    assert.ok(none.some((i) => i.code === 'RC1' && /needs a point/.test(i.words)));
    const wall = checkRoute(route([{ do: 'strafeTo', x: -36, y: -70 }]), [XDRIVE], FIELD);
    assert.ok(wall.some((i) => i.code === 'RC1' && /into/.test(i.words)));
});

test('PREVIEW: the route lines refuse a strafe in words (its engine has none yet)', () => {
    assert.throws(() => routeLines(route([{ do: 'strafeTo', x: -36, y: -40 }]), XDRIVE), /cannot run a Strafe/);
});

test('the step list calls it a Strafe', () => {
    assert.deepEqual(stepTitle({ do: 'strafeTo', x: -36, y: -40 }, XDRIVE), ['Strafe to (-36, -40)', 'slides there, still facing the same way']);
});
