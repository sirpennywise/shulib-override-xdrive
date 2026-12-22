// outline.test.mjs — the Robot outline tool (model/outline.mjs): the robot's real shape, from a photo or its size, and
// (2026-12-15) the FLAT corner cut of an X-drive's 45 deg corners; the walls are checked with the outline when there is one.
import test from 'node:test';
import assert from 'node:assert/strict';
import { densify, rectSpec, setOutline, outlineOf, cleanPoints } from '../src/model/outline.mjs';
import { bodyCorners, squareCorners } from '../src/model/geometry.mjs';
import { checkRoute, wallOvershoot } from '../src/model/checks.mjs';
import { newRoute, setStart, addStep } from '../src/model/route.mjs';
import { fixtureRobot } from './helpers.mjs';

const near = (a, b, e = 1e-3) => Math.abs(a - b) <= e;

test('a flat cut: each square corner becomes a 45 deg face that long, starting face / 1.414 back along each side', () => {
    const poly = densify(rectSpec(19.5, 19.5, 0, 4));
    assert.equal(poly.length, 8);
    const back = 4 / Math.SQRT2;
    assert.ok(poly.some(([x, y]) => near(x, 9.75) && near(y, 9.75 - back)));
    assert.ok(poly.some(([x, y]) => near(x, 9.75 - back) && near(y, 9.75)));
    for (let i = 0; i < 8; i += 2) {  // each face: 4 in long, at 45 deg
        const [a, b] = [poly[i], poly[(i + 1) % 8]];
        const face = Math.hypot(b[0] - a[0], b[1] - a[1]);
        const side = Math.hypot(poly[(i + 2) % 8][0] - b[0], poly[(i + 2) % 8][1] - b[1]);
        assert.ok(near(face, 4) || near(side, 4), `face ${face} side ${side}`);
    }
    const reach = Math.max(...poly.map(([x, y]) => Math.hypot(x, y)));
    assert.ok(reach < 19.5 / Math.SQRT2 - 1.5);  // it turns closer than the square
});

test('a cut wins over a radius, is kept by cleanPoints, and never cuts past half a side', () => {
    assert.ok(rectSpec(10, 10, 2, 3).points.every((p) => p.cut === 3 && p.r === 0));
    assert.equal(cleanPoints([{ x: 1, y: 2, cut: 1.5 }])[0].cut, 1.5);
    assert.equal(cleanPoints([{ x: 1, y: 2, cut: -1 }])[0].cut, 0);
    const huge = densify({ points: [[5, 5], [-5, 5], [-5, -5], [5, -5]].map(([x, y]) => ({ x, y, cut: 100 })) });
    assert.ok(huge.length >= 4 && huge.every(([x, y]) => Math.abs(x) <= 5 + 1e-9 && Math.abs(y) <= 5 + 1e-9));
});

test('one corner cut alone: the other three stay sharp', () => {
    const spec = rectSpec(10, 10);
    spec.points[0].cut = 2;
    assert.equal(densify(spec).length, 5);
});

test('bodyCorners: a number is the plain square; an outline turns with the robot', () => {
    assert.deepEqual(bodyCorners(1, 2, 30, 15), squareCorners(1, 2, 30, 15));
    const c = bodyCorners(10, 0, 90, { poly: [[1, 0], [0, 1], [-1, 0]] });  // facing +y: forward 1 in is (10, 1)
    assert.ok(near(c[0].x, 10) && near(c[0].y, 1));
});

test('walls: a turn in place the square refuses, the cut corners allow (and with no outline, the square as before)', () => {
    const robot = fixtureRobot('x');  // a 15 in square
    const field = robot.field;
    const route = setStart({ ...newRoute(), together: false }, { x: -62, y: 0, headingDeg: 0 });
    const r = addStep(route, { do: 'turnTo', headingDeg: 45 });
    const wall = (issues) => issues.filter((i) => i.code === 'RC1' && /Turning in place/.test(i.words));
    setOutline(robot.id, null);
    assert.equal(wall(checkRoute(r, [robot], field)).length, 1);  // the square's corner: 2.5 in into the left wall
    assert.ok(setOutline(robot.id, rectSpec(15, 15, 0, 4)));
    try {
        assert.ok(outlineOf(robot.id));
        assert.deepEqual(wall(checkRoute(r, [robot], field)), []);  // the flat face: 0.5 in, inside the slack
        assert.ok(wallOvershoot(-62, 0, 45, field, { poly: outlineOf(robot.id).poly }) < 1);
        assert.ok(wallOvershoot(-62, 0, 45, field, 15) > 2);
    } finally {
        setOutline(robot.id, null);
    }
});

test('walls: a step ending against a wall names the outline, not the square, when there is one', () => {
    const robot = fixtureRobot('x');
    const field = robot.field;
    const r = addStep(setStart({ ...newRoute(), together: false }, { x: -36, y: 0, headingDeg: 180 }), { do: 'driveTo', x: -66, y: 0 });
    assert.ok(setOutline(robot.id, rectSpec(15, 15, 0, 4)));
    try {
        const words = checkRoute(r, [robot], field).filter((i) => i.code === 'RC1').map((i) => i.words).join(' ');
        assert.match(words, /robot's outline goes/);
    } finally {
        setOutline(robot.id, null);
    }
});
