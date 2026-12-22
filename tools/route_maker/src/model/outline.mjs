// outline.mjs — THE ROBOT'S OWN OUTLINE (the Robot Outline tool): the shape traced around the real robot -- over its
// photo, or from its measured length, width and corner radius -- that the page draws on the field and checks the
// field's structures with, in place of the plain square. The robot's frame, inches: x forward (its FRONT), y to its
// left, (0, 0) its turning centre (the pose the route is written in).
// A spec: {points: [{x, y, smooth, r, cut}]} -- a closed loop; a `smooth` point is passed through by a curve, a corner
// with `cut` above 0 is cut off FLAT, its flat face that long (an X-drive's 45 deg corner: a square corner's cut starts
// cut / 1.414 in back along each side), a corner with `r` above 0 is rounded with that radius, any other is sharp. densify() turns it into the polygon (at most
// MAX_POINTS corners) every check uses. Pure, but for the registry the page fills from this browser's storage.

export const MAX_POINTS = 160;
const DEG = Math.PI / 180;
const SHAPES = new Map();  // robot id -> {spec, poly: [[x, y]], reach}

const unit = (vx, vy) => {
    const l = Math.hypot(vx, vy);
    return l ? [vx / l, vy / l, l] : [0, 0, 0];
};
const clamp = (v, lo, hi) => Math.min(Math.max(v, lo), hi);

/** The spec's points, each a finite {x, y, smooth, r} (anything else dropped). */
export function cleanPoints(points) {
    return (Array.isArray(points) ? points : [])
        .filter((p) => p && Number.isFinite(+p.x) && Number.isFinite(+p.y))
        .map((p) => ({ x: +p.x, y: +p.y, smooth: !!p.smooth, r: Number.isFinite(+p.r) && +p.r > 0 ? +p.r : 0,
                       cut: Number.isFinite(+p.cut) && +p.cut > 0 ? +p.cut : 0 }));
}

/** Each cut corner replaced by its flat face's two ends, each rounded corner by its arc (as sharp points); the rest as
 *  they are. */
function filleted(points) {
    const n = points.length;
    const out = [];
    points.forEach((p, i) => {
        if (!p.smooth && p.cut > 0 && n >= 3) {
            const a = points[(i - 1 + n) % n];
            const b = points[(i + 1) % n];
            const [ax, ay, la] = unit(a.x - p.x, a.y - p.y);
            const [bx, by, lb] = unit(b.x - p.x, b.y - p.y);
            const th = Math.acos(clamp(ax * bx + ay * by, -1, 1));  // the corner's inside angle
            if (la && lb && th > 1e-3 && th < Math.PI - 1e-3) {
                const t = Math.min(p.cut / (2 * Math.sin(th / 2)), la / 2, lb / 2);  // back along each side; never past half
                out.push({ x: p.x + ax * t, y: p.y + ay * t, smooth: false }, { x: p.x + bx * t, y: p.y + by * t, smooth: false });
                return;
            }
        }
        if (p.smooth || !(p.r > 0) || n < 3) {
            out.push({ x: p.x, y: p.y, smooth: p.smooth });
            return;
        }
        const a = points[(i - 1 + n) % n];
        const b = points[(i + 1) % n];
        const [ax, ay, la] = unit(a.x - p.x, a.y - p.y);
        const [bx, by, lb] = unit(b.x - p.x, b.y - p.y);
        const th = Math.acos(clamp(ax * bx + ay * by, -1, 1));  // the corner's inside angle
        if (!la || !lb || th < 1e-3 || th > Math.PI - 1e-3) {
            out.push({ x: p.x, y: p.y, smooth: false });
            return;
        }
        const t = Math.min(p.r / Math.tan(th / 2), Math.min(la, lb) / 2);  // never past half of either side
        const rr = t * Math.tan(th / 2);
        const [mx, my] = unit(ax + bx, ay + by);
        const dc = rr / Math.sin(th / 2);
        const c = { x: p.x + mx * dc, y: p.y + my * dc };
        const a1 = Math.atan2(p.y + ay * t - c.y, p.x + ax * t - c.x);
        let d = Math.atan2(p.y + by * t - c.y, p.x + bx * t - c.x) - a1;
        while (d > Math.PI) {
            d -= 2 * Math.PI;
        }
        while (d < -Math.PI) {
            d += 2 * Math.PI;
        }
        const k = Math.max(2, Math.ceil(Math.abs(d) / (6 * DEG)));
        for (let j = 0; j <= k; ++j) {
            out.push({ x: c.x + rr * Math.cos(a1 + (d * j) / k), y: c.y + rr * Math.sin(a1 + (d * j) / k), smooth: false });
        }
    });
    return out;
}

/** The loop with a Catmull-Rom curve through each smooth point (cubic Hermite; a sharp end's tangent is 0). */
function curved(q) {
    const n = q.length;
    const out = [];
    for (let i = 0; i < n; ++i) {
        const [p0, p1] = [q[i], q[(i + 1) % n]];
        out.push([p0.x, p0.y]);
        if (!p0.smooth && !p1.smooth) {
            continue;
        }
        const [prev, next] = [q[(i - 1 + n) % n], q[(i + 2) % n]];
        const m0 = p0.smooth ? [(p1.x - prev.x) / 2, (p1.y - prev.y) / 2] : [0, 0];
        const m1 = p1.smooth ? [(next.x - p0.x) / 2, (next.y - p0.y) / 2] : [0, 0];
        const k = clamp(Math.ceil(Math.hypot(p1.x - p0.x, p1.y - p0.y) / 0.4), 4, 32);
        for (let j = 1; j < k; ++j) {
            const t = j / k;
            const [t2, t3] = [t * t, t * t * t];
            const [h00, h10, h01, h11] = [2 * t3 - 3 * t2 + 1, t3 - 2 * t2 + t, -2 * t3 + 3 * t2, t3 - t2];
            out.push([h00 * p0.x + h10 * m0[0] + h01 * p1.x + h11 * m1[0], h00 * p0.y + h10 * m0[1] + h01 * p1.y + h11 * m1[1]]);
        }
    }
    return out;
}

function segDist(p, a, b) {
    const [vx, vy] = [b[0] - a[0], b[1] - a[1]];
    const l2 = vx * vx + vy * vy;
    const t = l2 ? clamp(((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / l2, 0, 1) : 0;
    return Math.hypot(p[0] - a[0] - t * vx, p[1] - a[1] - t * vy);
}

/** Ramer-Douglas-Peucker on an open run of points. */
function rdp(pts, tol) {
    if (pts.length < 3) {
        return pts.slice();
    }
    let [best, at] = [-1, 0];
    for (let i = 1; i < pts.length - 1; ++i) {
        const d = segDist(pts[i], pts[0], pts[pts.length - 1]);
        if (d > best) {
            [best, at] = [d, i];
        }
    }
    if (best <= tol) {
        return [pts[0], pts[pts.length - 1]];
    }
    const left = rdp(pts.slice(0, at + 1), tol);
    return [...left.slice(0, -1), ...rdp(pts.slice(at), tol)];
}

/** A closed loop simplified until it has at most `max` corners (never more than 0.1 in off). */
function simplify(poly, max) {
    if (poly.length <= max) {
        return poly;
    }
    let far = 0;
    poly.forEach((p, i) => {
        if (Math.hypot(p[0] - poly[0][0], p[1] - poly[0][1]) > Math.hypot(poly[far][0] - poly[0][0], poly[far][1] - poly[0][1])) {
            far = i;
        }
    });
    let out = poly;
    for (let tol = 0.005; out.length > max && tol <= 0.1; tol *= 1.5) {
        const a = rdp(poly.slice(0, far + 1), tol);
        const b = rdp([...poly.slice(far), poly[0]], tol);
        out = [...a.slice(0, -1), ...b.slice(0, -1)];
    }
    return out;
}

/** The spec's polygon [[x, y]] (robot frame, inches), or [] when it has fewer than 3 points. */
export function densify(spec) {
    const points = cleanPoints(spec && spec.points);
    if (points.length < 3) {
        return [];
    }
    const raw = curved(filleted(points));
    const poly = raw.filter((p, i) => {
        const q = raw[(i + 1) % raw.length];
        return Math.hypot(p[0] - q[0], p[1] - q[1]) > 1e-6;
    });
    return simplify(poly, MAX_POINTS).map(([x, y]) => [Math.round(x * 1e4) / 1e4, Math.round(y * 1e4) / 1e4]);
}

/** A rectangle `length` (front to back) by `width` (side to side), centred: its corners rounded with radius `r`, or
 *  cut flat with a face `cut` long (an X-drive's 45 deg corners; a cut wins over a radius). */
export function rectSpec(length, width, r = 0, cut = 0) {
    const [hx, hy] = [length / 2, width / 2];
    const cc = clamp(cut || 0, 0, Math.SQRT2 * Math.min(hx, hy));
    const rr = cc > 0 ? 0 : clamp(r || 0, 0, Math.min(hx, hy));
    return { points: [[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]].map(([x, y]) => ({ x, y, smooth: false, r: rr, cut: cc })) };
}

const turn = (a, b, c) => Math.sign((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]));

/** True when two of the polygon's sides cross (a figure 8: no inside to check with). */
export function selfIntersects(poly) {
    const n = poly.length;
    for (let i = 0; i < n; ++i) {
        const [a, b] = [poly[i], poly[(i + 1) % n]];
        for (let k = i + 2; k < n; ++k) {
            if (i === 0 && k === n - 1) {
                continue;
            }
            const [c, d] = [poly[k], poly[(k + 1) % n]];
            if (turn(a, b, c) * turn(a, b, d) < 0 && turn(c, d, a) * turn(c, d, b) < 0) {
                return true;
            }
        }
    }
    return false;
}

/** {minX, maxX, minY, maxY, length, width} of a polygon. */
export function boundsOf(poly) {
    const xs = poly.map((p) => p[0]);
    const ys = poly.map((p) => p[1]);
    const b = { minX: Math.min(...xs), maxX: Math.max(...xs), minY: Math.min(...ys), maxY: Math.max(...ys) };
    return { ...b, length: b.maxX - b.minX, width: b.maxY - b.minY };
}

/** Keep `spec` as robot `id`'s outline (null, or one with no inside: the plain square again). */
export function setOutline(id, spec) {
    const poly = spec ? densify(spec) : [];
    if (poly.length < 3 || selfIntersects(poly)) {
        SHAPES.delete(id);
        return false;
    }
    SHAPES.set(id, { spec: { points: cleanPoints(spec.points) }, poly, reach: Math.max(...poly.map(([x, y]) => Math.hypot(x, y))) });
    return true;
}

/** Robot `id`'s outline {spec, poly, reach}, or undefined (the plain square). */
export const outlineOf = (id) => SHAPES.get(id);
