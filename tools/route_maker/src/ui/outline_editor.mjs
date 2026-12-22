// outline_editor.mjs — THE ROBOT OUTLINE TOOL: a dialog to draw each robot's real shape -- its size, its rounded
// corners and curves -- from its measurements, or traced over a photo of it, and keep it as the outline the field
// draws and checks the goals, the Loaders and the walls with. Drawn with the robot's FRONT up: the screen's x is the robot's -y
// (its left is the screen's left), the screen's y its -x. Everything is in inches.

import { h, s, icon, askText } from './dom.mjs';
import { densify, rectSpec, selfIntersects, boundsOf, cleanPoints } from '../model/outline.mjs';
import { robotName } from '../model/robot_names.mjs';

const DEG = Math.PI / 180;
const r2 = (v) => Math.round(v * 100) / 100;
const num = (v) => String(r2(v));
const MAX_PHOTO_PX = 1400;
const FILE_KIND = 'shulib-robot-outline';

/** A picked image file as a JPEG data URL, its long side at most MAX_PHOTO_PX: {src, w, h}. */
function loadPhoto(file) {
    return new Promise((resolve, reject) => {
        const url = URL.createObjectURL(file);
        const img = new Image();
        img.onload = () => {
            const k = Math.min(1, MAX_PHOTO_PX / Math.max(img.naturalWidth, img.naturalHeight));
            const [w, hh] = [Math.round(img.naturalWidth * k), Math.round(img.naturalHeight * k)];
            const c = document.createElement('canvas');
            [c.width, c.height] = [w, hh];
            c.getContext('2d').drawImage(img, 0, 0, w, hh);
            URL.revokeObjectURL(url);
            resolve({ src: c.toDataURL('image/jpeg', 0.85), w, h: hh });
        };
        img.onerror = () => {
            URL.revokeObjectURL(url);
            reject(new Error('That file is not a picture this browser can open.'));
        };
        img.src = url;
    });
}

/** Let the student pick a file (`accept`); resolves to the File, or null. */
function pickFile(accept) {
    return new Promise((resolve) => {
        const input = h('input', { type: 'file', accept, style: 'display:none' });
        input.addEventListener('change', () => {
            resolve(input.files && input.files[0] ? input.files[0] : null);
            input.remove();
        });
        document.body.append(input);
        input.click();
    });
}

/**
 * Open the tool. `ids`: the robots' ids; `current`: the one to show first; `sizeOf(id)`: its square's side (its code's
 * footprint, in); `load(id)`: its kept {spec, photo} or null; `save({id: record or null})`: keep the robots changed;
 * `toast(words, kind)`; `onClose()`.
 */
export function openOutlineEditor({ ids, current, sizeOf, load, save, toast, onClose = () => {} }) {
    const work = {};
    for (const id of ids) {
        const rec = load(id) || {};
        work[id] = { points: cleanPoints(rec.spec && rec.spec.points), photo: rec.photo ? { ...rec.photo } : null,
                     dirty: false, undo: [], redo: [], snap: !rec.photo };
    }
    let who = ids.includes(current) ? current : ids[0];
    const W = () => work[who];
    let sel = null;
    let mode = W().points.length ? 'edit' : 'trace';
    let view = null;  // the viewBox {x, y, w, h}, screen inches
    let scaleA = null;  // Set scale: the first point clicked
    let pointer = null;  // where the pointer is (screen inches), for the line to it
    let drag = null;

    // ── frames: the robot's (x forward, y left) and the screen's (X right, Y down), both inches ──
    const toScreen = (p) => ({ X: -p.y, Y: -p.x });
    const toRobot = (q) => ({ x: -q.Y, y: -q.X });

    const snapshot = (w) => ({ points: w.points.map((p) => ({ ...p })), photo: w.photo && { ...w.photo } });
    const remember = () => {
        const w = W();
        w.undo.push(snapshot(w));
        if (w.undo.length > 200) {
            w.undo.shift();
        }
        w.redo = [];
        w.dirty = true;
    };
    const change = (fn) => {
        remember();
        fn(W());
        refresh();
    };
    function undo(back = true) {
        const w = W();
        const from = back ? w.undo : w.redo;
        if (!from.length) {
            return;
        }
        (back ? w.redo : w.undo).push(snapshot(w));
        Object.assign(w, from.pop());
        w.dirty = true;
        sel = sel !== null && sel < w.points.length ? sel : null;
        refresh();
    }

    // ── the DOM ──
    const svg = s('svg', { class: 'ol-canvas', tabindex: '0', role: 'application',
                           'aria-label': 'The robot outline, front up. Click to add points; drag a point to move it.' });
    const hint = h('div', { class: 'ol-hint', role: 'status' });
    const readout = h('div', { class: 'hud ol-hud' });
    const toolBtns = {};
    const TOOLS = [['edit', 'Edit', 'select', 'E'], ['trace', 'Trace', 'edit', 'T'], ['photo', 'Move photo', 'grip', 'M'], ['scale', 'Set scale', 'straight', 'S']];
    const toolbar = h('div', { class: 'toolbar ol-toolbar', role: 'toolbar', 'aria-label': 'Outline tools' },
        TOOLS.map(([id, label, ic, key]) => (toolBtns[id] = h('button', { class: 'tool', 'aria-pressed': 'false', title: `${label} (${key})`,
                                                                          onclick: () => setMode(id) }, icon(ic), label))),
        h('span', { class: 'sep' }),
        h('button', { class: 'tool', title: 'Undo (Ctrl+Z)', onclick: () => undo(true) }, icon('undo'), 'Undo'),
        h('button', { class: 'tool', title: 'Redo (Ctrl+Shift+Z)', onclick: () => undo(false) }, icon('redo'), 'Redo'));
    const zoom = h('div', { class: 'zoom' },
        h('button', { class: 'btn icon ghost', 'aria-label': 'Zoom in', title: 'Zoom in (+)', onclick: () => zoomBy(1 / 1.25) }, icon('plus')),
        h('button', { class: 'btn icon ghost', 'aria-label': 'Zoom out', title: 'Zoom out (-)', onclick: () => zoomBy(1.25) }, icon('minus')),
        h('button', { class: 'btn icon ghost', 'aria-label': 'Fit', title: 'Fit (0)', onclick: () => { view = null; draw(); } }, icon('fit')));
    const stage = h('div', { class: 'ol-stage' }, svg, toolbar, zoom, readout, hint);
    const side = h('div', { class: 'ol-side' });
    const close = async (force = false) => {
        if (!force && ids.some((id) => work[id].dirty)) {
            const { ask } = __shulib["ui/dom.mjs"];
            const v = await ask({ title: 'Leave without saving?', words: 'The outline changes you made here are not kept.',
                                  choices: [{ label: 'Keep editing', value: 'stay', kind: 'primary' }, { label: 'Leave', value: 'leave', kind: 'danger' }],
                                  cancel: 'stay' });
            if (v !== 'leave') {
                return;
            }
        }
        scrim.remove();
        dlg.remove();
        document.removeEventListener('keydown', onKey, true);
        ro.disconnect();
        onClose();
    };
    const scrim = h('div', { class: 'scrim' });
    const dlg = h('div', { class: 'dialog ol-dialog', role: 'dialog', 'aria-modal': 'true', 'aria-labelledby': 'ol-title' },
        h('div', { class: 'row ol-head' },
          h('div', { class: 'ol-title' }, h('h2', { id: 'ol-title' }, 'Robot outline'),
            h('p', { class: 'hint' }, 'Draw the robot\'s real shape — its corners and curves — or trace it over a photo. The field draws it and checks the goals, the Loaders and the walls with it (turns near a wall included).')),
          h('span', { class: 'spacer' }),
          h('button', { class: 'btn icon ghost', 'aria-label': 'Close', onclick: () => close() }, icon('close'))),
        h('div', { class: 'ol-body' }, stage, side),
        h('div', { class: 'row ol-foot' },
          h('button', { class: 'btn ghost danger', title: 'Forget this robot\'s outline: the plain square again', onclick: useSquare }, icon('trash'), 'Use the plain square'),
          h('button', { class: 'btn ghost', title: 'Download this robot\'s outline as a file', onclick: exportFile }, icon('download'), 'Export'),
          h('button', { class: 'btn ghost', title: 'Open an outline file', onclick: importFile }, icon('open'), 'Import'),
          h('span', { class: 'spacer' }),
          h('button', { class: 'btn', onclick: () => close() }, 'Cancel'),
          h('button', { class: 'btn primary', onclick: saveAll }, icon('check'), 'Save outline')));

    // ── drawing ──
    const ppi = () => {  // screen pixels per inch
        const m = svg.getScreenCTM();
        return m && m.a ? m.a : 10;
    };
    const at = (e) => {
        const m = svg.getScreenCTM();
        if (!m) {
            return { X: 0, Y: 0 };
        }
        const p = new DOMPoint(e.clientX, e.clientY).matrixTransform(m.inverse());
        return { X: p.x, Y: p.y };
    };
    const photoCorners = (ph) => {
        const [c, sn] = [Math.cos(ph.rot * DEG), Math.sin(ph.rot * DEG)];
        const [hw, hh] = [(ph.w * ph.scale) / 2, (ph.h * ph.scale) / 2];
        return [[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]].map(([x, y]) => ({ X: ph.X + x * c - y * sn, Y: ph.Y + x * sn + y * c }));
    };
    function fitBox() {
        const size = sizeOf(who);
        const qs = [{ X: -size / 2, Y: -size / 2 }, { X: size / 2, Y: size / 2 }, ...W().points.map(toScreen)];
        if (W().photo) {
            qs.push(...photoCorners(W().photo));
        }
        const [x0, x1] = [Math.min(...qs.map((q) => q.X)), Math.max(...qs.map((q) => q.X))];
        const [y0, y1] = [Math.min(...qs.map((q) => q.Y)), Math.max(...qs.map((q) => q.Y))];
        const pad = Math.max(x1 - x0, y1 - y0) * 0.08 + 1;
        const [cw, ch] = [svg.clientWidth || 700, svg.clientHeight || 500];
        const [top, bottom] = [96, 72];  // room for the toolbar and the FRONT mark above, the hint below (px)
        let [w, hh] = [x1 - x0 + 2 * pad, ((y1 - y0 + 2 * pad) * ch) / Math.max(ch - top - bottom, 100)];
        if (w / hh < cw / ch) {
            w = (hh * cw) / ch;
        } else {
            hh = (w * ch) / cw;
        }
        const k = hh / ch;  // inches per pixel
        return { x: (x0 + x1) / 2 - w / 2, y: (y0 + y1) / 2 - hh / 2 - ((top - bottom) / 2) * k, w, h: hh };
    }
    function zoomBy(k, about = null) {
        const v = view || fitBox();
        const c = about || { X: v.x + v.w / 2, Y: v.y + v.h / 2 };
        const w = Math.min(Math.max(v.w * k, 2), 400);
        const kk = w / v.w;
        view = { x: c.X - (c.X - v.x) * kk, y: c.Y - (c.Y - v.y) * kk, w, h: v.h * kk };
        draw();
    }

    const poly = () => densify({ points: W().points });
    function draw() {
        const v = view || fitBox();
        svg.setAttribute('viewBox', `${v.x} ${v.y} ${v.w} ${v.h}`);
        const px = 1 / ppi();  // one screen pixel, in inches
        const w = W();
        const size = sizeOf(who);
        const out = [];
        // the grid: every inch, heavier every 6
        const step = px * 6 > 1 ? 6 : 1;
        const g = s('g', { class: 'ol-grid' });
        for (let x = Math.floor(v.x / step) * step; x <= v.x + v.w; x += step) {
            g.append(s('line', { x1: x, y1: v.y, x2: x, y2: v.y + v.h, class: Math.round(x) % 6 === 0 ? 'major' : '' }));
        }
        for (let y = Math.floor(v.y / step) * step; y <= v.y + v.h; y += step) {
            g.append(s('line', { x1: v.x, y1: y, x2: v.x + v.w, y2: y, class: Math.round(y) % 6 === 0 ? 'major' : '' }));
        }
        out.push(g);
        if (w.photo) {
            const ph = w.photo;
            out.push(s('image', { href: ph.src, x: (-ph.w * ph.scale) / 2, y: (-ph.h * ph.scale) / 2, width: ph.w * ph.scale, height: ph.h * ph.scale,
                                  opacity: ph.opacity, preserveAspectRatio: 'none', class: `ol-photo${mode === 'photo' ? ' movable' : ''}`,
                                  transform: `translate(${ph.X} ${ph.Y}) rotate(${ph.rot})` }));
        }
        // the code's square, the turning centre and the front
        out.push(s('rect', { class: 'ol-ref', x: -size / 2, y: -size / 2, width: size, height: size }, s('title', {}, `The ${num(size)} in square in the robot's code`)));
        out.push(s('line', { class: 'ol-axis', x1: -size * 0.15, y1: 0, x2: size * 0.15, y2: 0 }), s('line', { class: 'ol-axis', x1: 0, y1: -size * 0.15, x2: 0, y2: size * 0.15 }));
        const fy = -size / 2 - 14 * px;
        out.push(s('path', { class: 'ol-front', d: `M ${-8 * px} ${fy + 6 * px} L 0 ${fy - 4 * px} L ${8 * px} ${fy + 6 * px}` }),
                 s('text', { class: 'ol-label', x: 0, y: fy - 9 * px, 'font-size': 12 * px, 'text-anchor': 'middle' }, 'FRONT'));
        // the outline: its shape, then the points that make it
        const shape = poly();
        const bad = shape.length >= 3 && selfIntersects(shape);
        if (shape.length >= 3) {
            out.push(s('polygon', { class: `ol-shape${bad ? ' bad' : ''}`, 'data-shape': '1',
                                    points: shape.map(([x, y]) => toScreen({ x, y })).map((q) => `${q.X},${q.Y}`).join(' ') }));
        }
        if (w.points.length >= 2) {
            const ctrl = w.points.map(toScreen);
            out.push(s(w.points.length >= 3 ? 'polygon' : 'polyline', { class: 'ol-ctrl', points: ctrl.map((q) => `${q.X},${q.Y}`).join(' ') }));
        }
        if (mode === 'trace' && pointer && w.points.length) {  // the line to where the next point goes
            const from = toScreen(w.points[sel !== null ? sel : w.points.length - 1]);
            out.push(s('line', { class: 'ol-rubber', x1: from.X, y1: from.Y, x2: pointer.X, y2: pointer.Y }));
        }
        w.points.forEach((p, i) => {
            const q = toScreen(p);
            const r = (i === sel ? 7 : 5.5) * px;
            const cls = `ol-handle${i === sel ? ' sel' : ''}${i === 0 ? ' first' : ''}`;
            out.push(p.smooth
                ? s('circle', { class: cls, cx: q.X, cy: q.Y, r, 'data-i': i }, s('title', {}, `Point ${i + 1}: a curve passes through it`))
                : s('rect', { class: cls, x: q.X - r, y: q.Y - r, width: 2 * r, height: 2 * r, 'data-i': i },
                    s('title', {}, `Point ${i + 1}: a corner${p.cut > 0 ? `, cut flat ${num(p.cut)} in` : p.r > 0 ? `, rounded ${num(p.r)} in` : ''}`)));
        });
        if (mode === 'scale' && scaleA) {
            const b = pointer || scaleA;
            out.push(s('line', { class: 'ol-measure', x1: scaleA.X, y1: scaleA.Y, x2: b.X, y2: b.Y }),
                     s('circle', { class: 'ol-measure-end', cx: scaleA.X, cy: scaleA.Y, r: 4 * px }));
        }
        svg.replaceChildren(...out);
        // the readout: where the pointer is, in the robot's frame
        if (pointer) {
            const p = toRobot(pointer);
            readout.textContent = `x ${p.x.toFixed(2)} (forward)   y ${p.y.toFixed(2)} in (left)`;
        } else {
            readout.textContent = `${w.points.length} point${w.points.length === 1 ? '' : 's'}`;
        }
    }

    const HINTS = {
        edit: 'Drag a point to move it. Double-click the outline to add a point there, or a point to make it a curve. Delete removes the selected point. Drag the empty grid to pan; the wheel zooms.',
        trace: 'Click around the robot\'s edge to add points, in order. Click the first point (or press Enter) to finish. Hold Alt to place a point without snapping.',
        photo: 'Drag the photo so the robot\'s turning centre sits on the cross, its front pointing up. Turn it with the slider on the right.',
        scale: 'Click two points on the photo whose real distance you know (the robot\'s width, a 1 x 25 hole C-channel...), then type that distance.',
    };
    function setMode(m) {
        if (m === 'photo' || m === 'scale') {
            if (!W().photo) {
                toast('Import a photo first.', 'error');
                return;
            }
        }
        mode = m;
        scaleA = null;
        refresh();
    }

    // ── the side panel ──
    function unitInput(label, value, unit, onset, attrs = {}) {
        const input = h('input', { type: 'text', inputmode: 'decimal', value: num(value), 'aria-label': label, ...attrs });
        const box = h('span', { class: 'unit' }, input, h('em', {}, unit));
        input.addEventListener('change', () => {
            const v = Number(input.value.trim());
            if (!input.value.trim() || !Number.isFinite(v)) {
                box.classList.add('bad');
                toast(`Not a number: type digits, like 2.5 (${unit}).`, 'error');
                return;
            }
            box.classList.remove('bad');
            onset(v);
        });
        input.addEventListener('keydown', (e) => {
            if (e.key === 'Enter') {
                input.dispatchEvent(new Event('change'));
            }
        });
        return h('label', { class: 'fld' }, h('span', {}, label), box);
    }
    const rectIn = { length: null, width: null, r: 1, kind: 'round' };  // kind: 'round' (r: a radius) or 'cut' (r: the flat face)
    function renderSide() {
        const w = W();
        const size = sizeOf(who);
        const shape = poly();
        const bad = shape.length >= 3 && selfIntersects(shape);
        const b = shape.length >= 3 ? boundsOf(shape) : null;
        const p = sel !== null ? w.points[sel] : null;
        rectIn.length = rectIn.length === null ? size : rectIn.length;
        rectIn.width = rectIn.width === null ? size : rectIn.width;
        const parts = [];
        if (ids.length > 1) {
            parts.push(h('div', { class: 'ol-sec' }, h('h3', {}, 'Robot'),
                h('div', { class: 'seg wide', role: 'group', 'aria-label': 'Which robot' }, ids.map((id) => h('button', {
                    class: id === who ? 'on' : '', 'aria-pressed': String(id === who),
                    onclick: () => { who = id; sel = null; view = null; mode = work[id].points.length ? 'edit' : 'trace'; refresh(); } },
                    robotName(id), h('small', {}, work[id].points.length >= 3 ? 'its own outline' : 'the plain square'))))));
        }
        parts.push(h('div', { class: 'ol-sec' }, h('h3', {}, 'Size'),
            b ? h('p', { class: 'ol-size' }, h('strong', {}, `${num(b.length)} × ${num(b.width)} in`), ' front to back × side to side')
              : h('p', { class: 'hint' }, `No outline yet: the field uses the ${num(size)} in square from ${robotName(who)}'s code.`),
            b && (b.length > size + 0.05 || b.width > size + 0.05)
                ? h('div', { class: 'issue warn' }, h('span', { class: 'ic' }, icon('warn')),
                    h('span', {}, `Bigger than the ${num(size)} in square in the code. The goals, Loaders and walls are checked with this outline; the robot-to-robot spacing still uses the square.`))
                : null,
            bad ? h('div', { class: 'issue error' }, h('span', { class: 'ic' }, icon('error')),
                    h('span', {}, 'The outline crosses itself, so it has no inside to check with. Drag a point so the lines do not cross.')) : null,
            w.points.length > 0 && w.points.length < 3 ? h('div', { class: 'issue warn' }, h('span', { class: 'ic' }, icon('warn')),
                    h('span', {}, 'An outline needs at least 3 points.')) : null));
        parts.push(h('div', { class: 'ol-sec' }, h('h3', {}, 'Start from its size'),
            h('div', { class: 'field-row' },
              unitInput('Length (front to back)', rectIn.length, 'in', (v) => { rectIn.length = v; }),
              unitInput('Width (side to side)', rectIn.width, 'in', (v) => { rectIn.width = v; })),
            h('div', { class: 'field-row' },
              unitInput(rectIn.kind === 'cut' ? 'Corner cut (flat face)' : 'Corner radius', rectIn.r, 'in', (v) => { rectIn.r = Math.max(0, v); renderSide(); }),
              h('div', { class: 'fld ol-make' }, h('span', {}, ' '),
                h('button', { class: 'btn', onclick: () => {
                    if (!(rectIn.length > 0 && rectIn.width > 0)) {
                        toast('Type a length and a width above 0 in.', 'error');
                        return;
                    }
                    change((ww) => { ww.points = rectIn.kind === 'cut' ? rectSpec(rectIn.length, rectIn.width, 0, rectIn.r).points
                                                                       : rectSpec(rectIn.length, rectIn.width, rectIn.r).points; });
                    sel = null;
                    view = null;
                    setMode('edit');
                } }, 'Make this shape'))),
            h('div', { class: 'seg wide', role: 'group', 'aria-label': 'Corners' }, [['round', 'Rounded corners'], ['cut', 'Cut flat (45°)']].map(([k, words]) =>
                h('button', { class: rectIn.kind === k ? 'on' : '', 'aria-pressed': String(rectIn.kind === k), onclick: () => { rectIn.kind = k; renderSide(); } }, words))),
            h('p', { class: 'hint' }, rectIn.kind === 'cut'
                ? 'Cut flat: each corner cut off at 45°, like an X-drive\'s angled corners. Type the flat face\'s length, measured across it'
                  + `${rectIn.r > 0 ? ` (${num(rectIn.r)} in: it starts ${num(rectIn.r / Math.SQRT2)} in back from the corner along each side)` : ''}.`
                : 'A rounded rectangle to start from: then drag its points, round single corners, or add curves.')));
        parts.push(h('div', { class: 'ol-sec' }, h('h3', {}, 'Photo'),
            w.photo
                ? [h('div', { class: 'row' },
                     h('button', { class: 'btn', onclick: () => setMode('scale') }, icon('straight'), 'Set scale'),
                     h('button', { class: 'btn', onclick: () => setMode('photo') }, icon('grip'), 'Move'),
                     h('button', { class: 'btn ghost', onclick: importPhoto }, 'Replace'),
                     h('button', { class: 'btn ghost danger', onclick: () => change((ww) => { ww.photo = null; if (mode === 'photo' || mode === 'scale') { mode = 'edit'; } }) }, 'Remove')),
                   rangeRow('Turn', w.photo.rot, -180, 180, 0.5, '°', (v) => { w.photo.rot = v; w.dirty = true; draw(); }),
                   rangeRow('See-through', Math.round((1 - w.photo.opacity) * 100), 0, 90, 1, '%', (v) => { w.photo.opacity = 1 - v / 100; w.dirty = true; draw(); }),
                   h('p', { class: 'hint' }, w.photo.scaled ? `Scaled: 1 in is ${num(1 / w.photo.scale)} of the photo's pixels.`
                       : 'Not scaled yet: use Set scale so the photo\'s inches are real inches.')]
                : [h('button', { class: 'btn', onclick: importPhoto }, icon('open'), 'Import a photo…'),
                   h('p', { class: 'hint' }, 'A photo taken straight down from above the robot works best. Then set its scale, line it up on the cross, and trace around it.')]));
        parts.push(h('div', { class: 'ol-sec' }, h('h3', {}, p ? `Point ${sel + 1}` : 'Points'),
            p ? [h('div', { class: 'field-row' },
                   unitInput('x (forward)', p.x, 'in', (v) => change((ww) => { ww.points[sel].x = v; })),
                   unitInput('y (left)', p.y, 'in', (v) => change((ww) => { ww.points[sel].y = v; }))),
                 h('label', { class: 'switch' }, h('span', {}, 'A curve passes through it', h('small', {}, 'off: a corner')),
                   h('input', { type: 'checkbox', role: 'switch', checked: p.smooth, onchange: (e) => change((ww) => { ww.points[sel].smooth = e.target.checked; }) })),
                 p.smooth ? null : h('div', { class: 'field-row' },
                   unitInput('Round this corner', p.cut > 0 ? 0 : p.r, 'in', (v) => change((ww) => { ww.points[sel].r = Math.max(0, v); if (v > 0) { ww.points[sel].cut = 0; } })),
                   h('div', { class: 'fld ol-make' }, h('span', {}, ' '),
                     h('button', { class: 'btn ghost', title: 'Give every corner this radius', onclick: () => change((ww) => { const r = ww.points[sel].r; ww.points.forEach((q) => { if (!q.smooth) { q.r = r; if (r > 0) { q.cut = 0; } } }); }) }, 'All corners'))),
                 p.smooth ? null : h('div', { class: 'field-row' },
                   unitInput('Cut this corner flat', p.cut || 0, 'in', (v) => change((ww) => { ww.points[sel].cut = Math.max(0, v); if (v > 0) { ww.points[sel].r = 0; } })),
                   h('div', { class: 'fld ol-make' }, h('span', {}, ' '),
                     h('button', { class: 'btn ghost', title: 'Cut every corner flat this much', onclick: () => change((ww) => { const c = ww.points[sel].cut || 0; ww.points.forEach((q) => { if (!q.smooth) { q.cut = c; if (c > 0) { q.r = 0; } } }); }) }, 'All corners'))),
                 p.smooth || !(p.cut > 0) ? null : h('p', { class: 'hint' }, `A flat face ${num(p.cut)} in across the corner (a square corner: it starts ${num(p.cut / Math.SQRT2)} in back along each side).`),
                 h('div', { class: 'row' },
                   h('button', { class: 'btn ghost danger', onclick: removeSel }, icon('trash'), 'Delete point'),
                   h('button', { class: 'btn ghost', title: 'Add the next points after this one', onclick: () => setMode('trace') }, 'Add after it'))]
              : [h('p', { class: 'hint' }, 'Click a point to change it. Double-click the outline to add a point; double-click a point to turn it into a curve.'),
                 w.points.length ? h('div', { class: 'row' },
                   h('button', { class: 'btn ghost', title: 'Copy the left half (robot\'s left) onto the right, mirrored', onclick: mirrorLeft }, icon('mirror'), 'Mirror left onto right'),
                   h('button', { class: 'btn ghost danger', onclick: () => { change((ww) => { ww.points = []; }); sel = null; setMode('trace'); } }, 'Clear points')) : null]),
            h('label', { class: 'switch' }, h('span', {}, 'Snap to ¼ in', h('small', {}, 'Alt while placing: no snap')),
              h('input', { type: 'checkbox', role: 'switch', checked: w.snap, onchange: (e) => { w.snap = e.target.checked; } })));
        side.replaceChildren(...parts);
    }
    function rangeRow(label, value, min, max, step, unit, oninput) {
        const out = h('output', {}, `${value}${unit}`);
        let started = false;
        return h('label', { class: 'ol-range' }, h('span', {}, label),
            h('input', { type: 'range', min, max, step, value, oninput: (e) => {
                if (!started) {
                    remember();
                    started = true;
                }
                out.textContent = `${e.target.value}${unit}`;
                oninput(Number(e.target.value));
            }, onchange: () => { started = false; } }), out);
    }
    function refresh() {
        for (const [id, b] of Object.entries(toolBtns)) {
            b.setAttribute('aria-pressed', String(mode === id));
            b.disabled = (id === 'photo' || id === 'scale') && !W().photo;
        }
        svg.dataset.mode = mode;
        hint.textContent = mode === 'scale' && scaleA ? 'Now click the second point.' : HINTS[mode];
        draw();
        renderSide();
    }

    // ── actions ──
    function removeSel() {
        if (sel === null) {
            return;
        }
        const i = sel;
        change((w) => { w.points.splice(i, 1); });
        sel = W().points.length ? Math.min(i, W().points.length - 1) : null;
        refresh();
    }
    function mirrorLeft() {
        const left = W().points.filter((p) => p.y >= -1e-9);
        if (left.length < 2) {
            toast('Put at least 2 points on the robot\'s left half (the screen\'s left) first.', 'error');
            return;
        }
        // around the loop from the front to the back down the left side, then back up the right, mirrored
        const sorted = [...left].sort((a, b) => b.x - a.x);
        const right = sorted.filter((p) => p.y > 1e-6).reverse().map((p) => ({ ...p, y: -p.y }));
        change((w) => { w.points = [...sorted.map((p) => ({ ...p })), ...right]; });
        sel = null;
        refresh();
    }
    async function importPhoto() {
        const file = await pickFile('image/*');
        if (!file) {
            return;
        }
        try {
            const img = await loadPhoto(file);
            const size = sizeOf(who);
            change((w) => {
                const scale = (size * 1.25) / Math.max(img.w, img.h);  // a first guess: the robot about its square
                w.photo = { src: img.src, w: img.w, h: img.h, X: 0, Y: 0, rot: 0, scale, opacity: 0.85, scaled: false };
                w.snap = false;
            });
            view = null;
            setMode('scale');
            toast('Photo in. Now set its scale: click two points whose distance you know.');
        } catch (e) {
            toast(e.message, 'error');
        }
    }
    async function finishScale(b) {
        const a = scaleA;
        scaleA = null;
        const d = Math.hypot(b.X - a.X, b.Y - a.Y);
        if (d < 0.05) {
            refresh();
            return;
        }
        const typed = await askText({ title: 'How far apart are they?', words: 'The real distance between the two points you clicked, in inches.',
                                      value: '', ok: 'Set scale', label: 'Distance (in)',
                                      check: (t) => (Number(t) > 0 ? null : 'Type a distance above 0, like 17.5.') });
        if (typed === null || typed === undefined) {
            refresh();
            return;
        }
        const k = Number(typed) / d;
        const m = { X: (a.X + b.X) / 2, Y: (a.Y + b.Y) / 2 };
        change((w) => {
            const ph = w.photo;
            ph.scale *= k;
            ph.X = m.X + (ph.X - m.X) * k;
            ph.Y = m.Y + (ph.Y - m.Y) * k;
            ph.scaled = true;
        });
        view = null;
        setMode('photo');
        toast('Scaled. Now drag the photo so the turning centre is on the cross, front up.');
    }
    function useSquare() {
        change((w) => { w.points = []; });
        sel = null;
        mode = 'trace';
        refresh();
        toast(`${robotName(who)} uses the plain square once you save.`);
    }
    function exportFile() {
        const w = W();
        const shape = poly();
        if (shape.length < 3) {
            toast('Nothing to export yet: draw at least 3 points.', 'error');
            return;
        }
        const data = { kind: FILE_KIND, version: 1, robot: who, units: 'in', frame: 'x forward, y left, (0, 0) the turning centre',
                       points: w.points, polygon: shape };
        const a = h('a', { href: URL.createObjectURL(new Blob([`${JSON.stringify(data, null, 2)}\n`], { type: 'application/json' })),
                           download: `robot_${who}_outline.json` });
        document.body.append(a);
        a.click();
        setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 0);
    }
    async function importFile() {
        const file = await pickFile('.json,application/json');
        if (!file) {
            return;
        }
        try {
            const data = JSON.parse(await file.text());
            const pts = cleanPoints(data && data.points);
            if (!data || data.kind !== FILE_KIND || pts.length < 3) {
                throw new Error('That is not a robot outline file (one this tool exported).');
            }
            change((w) => { w.points = pts; });
            sel = null;
            view = null;
            setMode('edit');
            toast(`Outline opened for ${robotName(who)}. Save to use it.`);
        } catch (e) {
            toast(e instanceof SyntaxError ? 'That file is not JSON.' : e.message, 'error');
        }
    }
    function saveAll() {
        const out = {};
        for (const id of ids) {
            const w = work[id];
            if (!w.dirty) {
                continue;
            }
            const shape = densify({ points: w.points });
            if (w.points.length && (shape.length < 3 || selfIntersects(shape))) {
                who = id;
                refresh();
                toast(`${robotName(id)}'s outline ${shape.length < 3 ? 'needs at least 3 points' : 'crosses itself'}: fix it, or use the plain square.`, 'error');
                return;
            }
            out[id] = shape.length >= 3 || w.photo ? { spec: shape.length >= 3 ? { points: w.points } : null, photo: w.photo } : null;
        }
        save(out);
        close(true);
    }

    // ── the pointer ──
    const snapTo = (q, e) => {
        if (!W().snap || e.altKey) {
            return q;
        }
        const r = toRobot(q);
        return toScreen({ x: Math.round(r.x * 4) / 4, y: Math.round(r.y * 4) / 4 });
    };
    /** The point within 10 px of `q` (screen inches), nearest first, or null. */
    const nearestPoint = (q) => {
        let [best, at0] = [10 / ppi(), null];
        W().points.forEach((p, k) => {
            const d = Math.hypot(toScreen(p).X - q.X, toScreen(p).Y - q.Y);
            if (d <= best) {
                [best, at0] = [d, k];
            }
        });
        return at0;
    };
    const handleAt = (e) => {
        const t = e.target.closest && e.target.closest('[data-i]');
        return t ? Number(t.dataset.i) : null;
    };
    let lastDown = { t: 0, x: 0, y: 0 };  // a double-click, told by hand: each press redraws what was under it
    svg.addEventListener('pointerdown', (e) => {
        if (e.button !== 0) {
            return;
        }
        svg.focus({ preventScroll: true });
        view = view || fitBox();
        const twice = e.timeStamp - lastDown.t < 400 && Math.hypot(e.clientX - lastDown.x, e.clientY - lastDown.y) < 6;
        lastDown = twice ? { t: 0, x: 0, y: 0 } : { t: e.timeStamp, x: e.clientX, y: e.clientY };
        if (twice && mode === 'edit') {
            drag = null;
            doubleClick(e);
            return;
        }
        const q = at(e);
        const i = handleAt(e);
        const w = W();
        if (mode === 'trace' && i === 0 && w.points.length >= 3 && sel === w.points.length - 1) {  // back to the first: done
            sel = null;
            setMode('edit');
            return;
        }
        if (i !== null && mode !== 'scale' && mode !== 'photo') {
            sel = i;
            drag = { kind: 'point', i, started: false, from: q };
            svg.setPointerCapture(e.pointerId);
            refresh();
            return;
        }
        if (mode === 'trace') {
            const p = toRobot(snapTo(q, e));
            const k = sel !== null ? sel + 1 : w.points.length;
            change((ww) => { ww.points.splice(k, 0, { x: r2(p.x), y: r2(p.y), smooth: false, r: 0 }); });
            sel = k;
            refresh();
            return;
        }
        if (mode === 'scale') {
            if (!scaleA) {
                scaleA = q;
                refresh();
            } else {
                finishScale(q);
            }
            return;
        }
        if (mode === 'photo' && w.photo) {
            remember();
            drag = { kind: 'photo', from: q, X: w.photo.X, Y: w.photo.Y };
            svg.setPointerCapture(e.pointerId);
            return;
        }
        // the empty grid: pan (a click without a move clears the selection)
        const v = view || fitBox();
        drag = { kind: 'pan', cx: e.clientX, cy: e.clientY, v: { ...v }, moved: false };
        svg.setPointerCapture(e.pointerId);
    });
    svg.addEventListener('pointermove', (e) => {
        const q = at(e);
        pointer = q;
        if (!drag) {
            if (mode === 'trace' || mode === 'scale') {
                draw();
            } else {
                const p = toRobot(q);
                readout.textContent = `x ${p.x.toFixed(2)} (forward)   y ${p.y.toFixed(2)} in (left)`;
            }
            return;
        }
        if (drag.kind === 'point') {
            if (!drag.started) {
                if (Math.hypot(q.X - drag.from.X, q.Y - drag.from.Y) * ppi() < 3) {
                    return;
                }
                remember();
                drag.started = true;
            }
            const p = toRobot(snapTo(q, e));
            Object.assign(W().points[drag.i], { x: r2(p.x), y: r2(p.y) });
            draw();
        } else if (drag.kind === 'photo') {
            Object.assign(W().photo, { X: drag.X + q.X - drag.from.X, Y: drag.Y + q.Y - drag.from.Y });
            draw();
        } else if (drag.kind === 'pan') {
            const k = drag.v.w / svg.clientWidth;
            const [dx, dy] = [(e.clientX - drag.cx) * k, (e.clientY - drag.cy) * k];
            drag.moved = drag.moved || Math.hypot(e.clientX - drag.cx, e.clientY - drag.cy) > 3;
            view = { ...drag.v, x: drag.v.x - dx, y: drag.v.y - dy };
            draw();
        }
    });
    const endDrag = () => {
        if (drag && drag.kind === 'pan' && !drag.moved && mode === 'edit') {
            sel = null;
        }
        if (drag) {
            drag = null;
            refresh();
        }
    };
    svg.addEventListener('pointerup', endDrag);
    svg.addEventListener('pointercancel', endDrag);
    svg.addEventListener('pointerleave', () => {
        if (!drag) {
            pointer = null;
            draw();
        }
    });
    function doubleClick(e) {
        const i = nearestPoint(at(e));
        if (i !== null) {
            change((w) => { w.points[i].smooth = !w.points[i].smooth; });
            sel = i;
            refresh();
            return;
        }
        const w = W();
        if (w.points.length < 2) {
            return;
        }
        // the nearest side of the points' loop: a new point there
        const q = toRobot(at(e));
        let [best, k, pt] = [Infinity, 0, null];
        const n = w.points.length;
        for (let j = 0; j < (n >= 3 ? n : n - 1); ++j) {
            const [a, b] = [w.points[j], w.points[(j + 1) % n]];
            const [vx, vy] = [b.x - a.x, b.y - a.y];
            const l2 = vx * vx + vy * vy;
            const t = l2 ? Math.min(Math.max(((q.x - a.x) * vx + (q.y - a.y) * vy) / l2, 0), 1) : 0;
            const c = { x: a.x + t * vx, y: a.y + t * vy };
            const d = Math.hypot(q.x - c.x, q.y - c.y);
            if (d < best) {
                [best, k, pt] = [d, j + 1, c];
            }
        }
        if (best * ppi() > 24) {
            return;
        }
        change((ww) => { ww.points.splice(k, 0, { x: r2(pt.x), y: r2(pt.y), smooth: false, r: 0 }); });
        sel = k;
        refresh();
    }
    svg.addEventListener('wheel', (e) => {
        e.preventDefault();
        zoomBy(e.deltaY > 0 ? 1.15 : 1 / 1.15, at(e));
    }, { passive: false });

    // ── the keys (while the dialog is open: the page's own shortcuts wait) ──
    const onKey = (e) => {
        if (!document.body.contains(dlg) || document.querySelector('.dialog.ask')) {
            return;
        }
        const typing = /INPUT|TEXTAREA|SELECT/.test(document.activeElement.tagName);
        const ctrl = e.ctrlKey || e.metaKey;
        if (e.key === 'Escape') {
            e.preventDefault();
            e.stopPropagation();
            if (mode === 'scale' && scaleA) {
                scaleA = null;
                refresh();
            } else if (mode === 'trace' && W().points.length >= 3) {
                setMode('edit');
            } else {
                close();
            }
            return;
        }
        if (typing) {
            return;
        }
        e.stopPropagation();
        if (ctrl && e.key.toLowerCase() === 'z') {
            e.preventDefault();
            undo(!e.shiftKey);
        } else if (ctrl && e.key.toLowerCase() === 'y') {
            e.preventDefault();
            undo(false);
        } else if ((e.key === 'Delete' || e.key === 'Backspace') && sel !== null) {
            e.preventDefault();
            removeSel();
        } else if (e.key === 'Enter' && mode === 'trace') {
            e.preventDefault();
            sel = null;
            setMode('edit');
        } else if (!ctrl && !e.altKey && ({ e: 'edit', t: 'trace', m: 'photo', s: 'scale' })[e.key.toLowerCase()]) {
            setMode(({ e: 'edit', t: 'trace', m: 'photo', s: 'scale' })[e.key.toLowerCase()]);
        } else if (e.key === '+' || e.key === '=') {
            zoomBy(1 / 1.25);
        } else if (e.key === '-') {
            zoomBy(1.25);
        } else if (e.key === '0') {
            view = null;
            draw();
        } else if (sel !== null && e.key.startsWith('Arrow')) {
            e.preventDefault();
            const d = e.shiftKey ? 1 : 0.1;
            const [dX, dY] = { ArrowLeft: [-d, 0], ArrowRight: [d, 0], ArrowUp: [0, -d], ArrowDown: [0, d] }[e.key];
            change((w) => {
                const q = toScreen(w.points[sel]);
                const p = toRobot({ X: q.X + dX, Y: q.Y + dY });
                Object.assign(w.points[sel], { x: r2(p.x), y: r2(p.y) });
            });
        }
    };
    document.addEventListener('keydown', onKey, true);
    const ro = new ResizeObserver(() => draw());

    document.body.append(scrim, dlg);
    ro.observe(svg);
    refresh();
    svg.focus({ preventScroll: true });
    return { close };
}
