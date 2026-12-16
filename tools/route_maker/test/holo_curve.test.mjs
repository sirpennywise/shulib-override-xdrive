// holo_curve.test.mjs — End facing on a Curve step (2026-12-15): r.holoCurveTo, the HOLONOMIC curve
// (motion/holo_curve.hpp). The robot slides along the curve's path while it turns, on its own, to face the End facing;
// only an X-drive or a mecanum drive can (the fixture robots are tanks: refused, RC27).
import test from 'node:test';
import assert from 'node:assert/strict';
import { checkRoute } from '../src/model/checks.mjs';
import { newRoute, setStart, addStep, plannedPoses } from '../src/model/route.mjs';
import { exportRegion } from '../src/model/export.mjs';
import { routeLines } from '../src/model/route_lines.mjs';
import { stepPoses } from '../src/model/pair.mjs';
import { stepTitle } from '../src/ui/words.mjs';
import { fixtureRobot } from './helpers.mjs';

const TANK = fixtureRobot('x');
const XDRIVE = { ...TANK, drive: { ...TANK.drive, tank: false } };
const FIELD = TANK.field;
const START = { x: -60, y: -36, headingDeg: 0 };
const POINTS = [{ x: -36, y: -24 }, { x: -24, y: 0 }];

function route(steps, start = START) {
    let r = setStart({ ...newRoute(), together: false }, start);
    for (const s of steps) {
        r = addStep(r, s);
    }
    return r;
}

test('the plan: a curve with End facing ends at its last point FACING the End facing', () => {
    const r = route([{ do: 'curveTo', points: POINTS, headingDeg: 90 }]);
    const p = plannedPoses(r)[0];
    assert.equal(p.to.x, -24);
    assert.equal(p.to.y, 0);
    assert.equal(p.to.headingDeg, 90);
    assert.ok(p.holo);
});

test('the plan: the swept square turns along the path, from the start heading to the End facing', () => {
    const r = route([{ do: 'curveTo', points: POINTS, headingDeg: 90 }]);
    const poses = stepPoses(r.steps[0], plannedPoses(r)[0]);
    assert.equal(poses[0].headingDeg, 0);
    assert.equal(poses[poses.length - 1].headingDeg, 90);
    assert.ok(poses.some((q) => q.headingDeg > 30 && q.headingDeg < 60));  // partway round, partway along
    for (let k = 2; k < poses.length; k += 2) {
        assert.ok(poses[k].headingDeg >= poses[k - 2].headingDeg);  // never turns back
    }
});

test('the plan: the path leaves toward the first point, whichever way the robot faces (no "turn first")', () => {
    const r = route([{ do: 'curveTo', points: [{ x: -60, y: -12 }, { x: -48, y: 0 }], headingDeg: 0 }]);  // 90 deg off the nose
    const issues = checkRoute(r, [XDRIVE], FIELD).filter((i) => i.level === 'error');
    assert.deepEqual(issues, []);
    const plain = checkRoute(route([{ do: 'curveTo', points: [{ x: -60, y: -12 }, { x: -72 + 30, y: -60 }] }],
                                   { x: -60, y: -36, headingDeg: 180 }), [XDRIVE], FIELD);
    assert.ok(plain.some((i) => i.code === 'RC26'));  // a plain curve there still must face its first point
});

test('checks: a tank cannot turn on its own while it curves (RC27)', () => {
    const issues = checkRoute(route([{ do: 'curveTo', points: POINTS, headingDeg: 90 }]), [TANK], FIELD);
    assert.ok(issues.some((i) => i.code === 'RC27' && i.field === 'headingDeg'));
    const plain = checkRoute(route([{ do: 'curveTo', points: POINTS }]), [TANK], FIELD);
    assert.ok(!plain.some((i) => i.code === 'RC27'));
});

test('the export writes one r.holoCurveTo({points}, heading) with its care, and says it turns', () => {
    const text = exportRegion([route([{ do: 'curveTo', points: POINTS, headingDeg: 90, care: { timeoutS: 4 } }])], XDRIVE);
    assert.match(text, /r\.holoCurveTo\(\{\{-36_in, -24_in\}, \{-24_in, 0_in\}\}, 90_deg, \{\.timeout = 4_s\}\);/);
    assert.match(text.replace(/\n\s*\/\/\s*/g, ' '), /turning on the way to end facing 90 deg/);
    assert.doesNotMatch(text, /r\.curveTo/);
});

test('the preview line is holoCurveTo with h=; empty End facing stays a curveTo', () => {
    const lines = routeLines(route([{ do: 'curveTo', points: POINTS, headingDeg: -90 }]), XDRIVE).split('\n');
    assert.equal(lines[3], 'step do=holoCurveTo h=-90 p=-36,-24 p=-24,0');
    const plain = routeLines(route([{ do: 'curveTo', points: POINTS }]), XDRIVE).split('\n');
    assert.equal(plain[3], 'step do=curveTo p=-36,-24 p=-24,0');
});

test('the step list says it turns on the way', () => {
    assert.deepEqual(stepTitle({ do: 'curveTo', points: POINTS, headingDeg: 90 }, XDRIVE),
                     ['Curve through 2 points', 'ends at (-24, 0), turns to face 90° on the way']);
});

test('backwards curves ignore End facing (the planner and the export keep the plain reverse curve)', () => {
    const r = route([{ do: 'reverseCurveTo', points: [{ x: -84 + 0, y: -36 }].map(() => ({ x: -66, y: -48 })), headingDeg: 90 }],
                    { x: -48, y: -36, headingDeg: 0 });
    assert.ok(!plannedPoses(r)[0].holo);
    assert.doesNotMatch(exportRegion([r], XDRIVE), /holoCurveTo/);
});
