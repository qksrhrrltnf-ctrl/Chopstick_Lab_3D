/* =========================================================================
 *  app.js — 화면과 조작을 잇는다
 * -------------------------------------------------------------------------
 *  두 가지 모드가 있다.
 *
 *  **설계** — 중력이 없다. 젓가락을 공중에 자유롭게 놓고, 돌리고, 자른다.
 *            중력이 있으면 놓는 족족 쓰러져서 아무것도 못 만든다.
 *  **시험** — 물리 세계를 새로 짓고 하중을 올린다. 여기서 진짜가 드러난다.
 * ======================================================================= */

const App = {
    lab: null, cam: null, view: null,
    mode: 'design',          // 'design' | 'test'
    built: null,             // 시험 중일 때의 물리 세계
    load: 0,                 // 지금 올려 둔 무게 (kg)
    stepIndex: 0,            // 다음에 올릴 추 번호
    running: false,
    snap: 0.002,             // 2 mm 격자
    showForce: true,
    hist: null,              // 되돌리기 기록 (Lab.makeHistory)
    buckled: 0,              // 이번 시험에서 휘어 버린 부재 수
};

/**
 * 설계를 바꾸기 **직전에** 부른다. 이 한 줄만 앞에 붙이면 되돌리기가 된다.
 * 무엇을 어떻게 되돌릴지 따로 짜지 않는다 — 통째로 찍어 두고 통째로 되돌린다.
 */
function beforeChange() {
    if (!App.hist) App.hist = Lab.makeHistory();
    Lab.remember(App.hist, App.lab);
}

/** 되돌린(또는 다시한) 설계로 갈아 끼운다 */
function swapLab(next) {
    if (!next) return false;
    const keep = App.lab.selected ? App.lab.selected.id : null;
    App.lab = next;
    App.lab.selected = keep ? (next.sticks.find(s => s.id === keep) || null) : null;
    return true;
}

/* ---------- 색 ---------- */

const COLOR = {
    bg    : [0.086, 0.094, 0.110],
    ground: [0.145, 0.157, 0.180],
    rod   : [0.42, 0.45, 0.50],
    stick : [0.847, 0.706, 0.463],   // 나무
    picked: [1.0, 0.78, 0.32],
    buckled: [0.72, 0.26, 0.24],     // 눌려서 휘어 버린 부재
    plate : [0.60, 0.48, 0.38],      // MDF
    weight: [0.35, 0.38, 0.44],
    screw : [0.55, 0.60, 0.68],
};

/** 피스가 받는 힘 → 색. 파랑(여유) → 노랑 → 빨강(한계 근처) */
function forceColor(ratio) {
    const t = Math.max(0, Math.min(1, ratio));
    if (t < 0.5) {
        const u = t / 0.5;                       // 파랑 → 노랑
        return [0.25 + 0.72 * u, 0.55 + 0.32 * u, 0.95 - 0.72 * u];
    }
    const u = (t - 0.5) / 0.5;                   // 노랑 → 빨강
    return [0.97, 0.87 - 0.62 * u, 0.23 - 0.16 * u];
}

/* ---------- 예제 구조물 ---------- */

/**
 * 처음 열었을 때 보여 줄 것 — 네 기둥 + 위 테두리 + 옆면 가새.
 *
 * **실제로 만들 수 있는 형태로 놓는다.** 부재끼리 파고들게 두면 안 된다 —
 * 손으로는 그렇게 못 만들뿐더러, 물리에서도 서로 밀어내며 구조가 풀린다.
 * 겹치는 게 아니라 **면끼리 맞대고**, 그 자리에 피스를 박는다.
 *
 *   기둥 넷을 세운다 (높이 H).
 *   그 위에 가로재 두 개를 **얹고**, 그 위에 다시 두 개를 얹어 테두리를 만든다.
 *   네 옆면에는 가새를 바깥쪽 면에 **덧대어** 붙인다.
 */
function sampleTower(lab) {
    const SEC = Lab.STICK.section;
    const H = 0.15, S = 0.09;
    const cs = [[-1,-1], [1,-1], [1,1], [-1,1]].map(([sx, sz]) =>
        ({ x: sx * S / 2, z: sz * S / 2 }));
    const upright = Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2);
    const alongZ  = Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2);

    // 기둥 넷 — 지그 위에 선다
    for (const c of cs) {
        Lab.addStick(lab, { len: H, pos: { x: c.x, y: H / 2, z: c.z }, rot: upright });
    }

    // 위 테두리 — 기둥 머리에 얹고, 그 위에 다시 얹는다
    for (const z of [-S/2, S/2]) {
        Lab.addStick(lab, { len: S + 2 * SEC,
            pos: { x: 0, y: H + SEC / 2, z }, rot: Quat.identity() });
    }
    for (const x of [-S/2, S/2]) {
        Lab.addStick(lab, { len: S + 2 * SEC,
            pos: { x, y: H + SEC * 1.5, z: 0 }, rot: alongZ });
    }

    /* 옆면 가새 — 바깥 면에 덧댄다. 이게 없으면 그냥 눕는다.
     *
     * 비스듬히 놓으면 아래쪽 **모서리가 지그 판을 파고든다** (1.4 mm쯤).
     * 실제로는 젓가락이 MDF 판에 박히지 않는다 — 안 들어가니까 잘라 맞춘다.
     * 그대로 두면 판이 밀어내려 하고 피스는 붙잡으면서 계속 떨고,
     * 그 떨림을 바닥 마찰이 **걸음걸이로** 바꿔서 구조물이 슬금슬금 걸어다닌다. */
    const len = Math.hypot(S, H);
    for (let i = 0; i < 4; i++) {
        const a = cs[i], b = cs[(i + 1) % 4];
        const dx = b.x - a.x, dz = b.z - a.z;
        const span = Math.hypot(dx, dz);
        const out = { x: dz / span * SEC, z: -dx / span * SEC };   // 면 바깥쪽
        const rot = Quat.fromTo({ x: 1, y: 0, z: 0 }, V3.unit({ x: dx, y: H, z: dz }));
        // 비스듬한 부재의 가장 낮은 모서리가 판 위로 올라오게 띄운다
        const lift = Math.max(0, ...[-1, 1].flatMap(sx => [-1, 1].flatMap(sy => [-1, 1].map(sz =>
            -Quat.rotate(rot, { x: sx*len/2, y: sy*SEC/2, z: sz*SEC/2 }).y))))- H / 2;
        Lab.addStick(lab, {
            len,
            pos: { x: (a.x + b.x) / 2 + out.x, y: H / 2 + Math.max(0, lift),
                   z: (a.z + b.z) / 2 + out.z },
            rot,
        });
    }
    /* 피스는 **두 개씩** 박는다.
     * 한 개만 박으면 그 자리가 돌아가서, 이 형태는 실제로 눕는다
     * (직접 해 보면 안다 — 예제를 불러온 뒤 피스를 1개로 다시 박아 보라).
     * 학생이 배워야 할 것이 바로 그거다. */
    Lab.autoScrew(lab, 2);
}

/* ---------- 그리기 ---------- */

function draw() {
    const A = App;
    const aspect = A.view.resize();
    const m = A.cam.matrices(aspect);
    A.view.begin(m.proj, m.view, m.eye, COLOR.bg);

    // 지그 바닥
    A.view.box({ x: 0, y: -Lab.RIG.baseThick / 2, z: 0 },
        { x: Lab.RIG.baseSize / 2, y: Lab.RIG.baseThick / 2, z: Lab.RIG.baseSize / 2 },
        Quat.identity(), COLOR.ground);
    // 가운데 봉
    A.view.box({ x: 0, y: Lab.RIG.rodHeight / 2, z: 0 },
        { x: Lab.RIG.rodDia / 2, y: Lab.RIG.rodHeight / 2, z: Lab.RIG.rodDia / 2 },
        Quat.identity(), COLOR.rod, 0.55);

    /* 젓가락.
     * 시험 중에는 **얼마나 눌리고 있는지**를 색으로 보여 준다.
     * 좌굴 한계에 가까워질수록 붉어지고, 넘으면 아예 붉게 굳는다 —
     * 어느 기둥이 먼저 위험해지는지가 눈에 보여야 배울 것이 있다. */
    for (const s of A.lab.sticks) {
        let c = COLOR.stick;
        if (s === A.lab.selected) c = COLOR.picked;
        else if (s.buckled) c = COLOR.buckled;
        else if (A.showForce && A.mode === 'test' && s.pcr && isFinite(s.pcr) && s.axial > 0) {
            c = forceColor(s.axial / s.pcr);
        }
        A.view.box(s.pos, Lab.halfOf(s), s.rot, c);
    }

    // 피스 — 받는 힘을 색으로
    const limit = 150;                      // N, breakForce 와 같은 값
    for (const w of A.lab.screws) {
        if (w.broken) continue;
        const c = (A.showForce && A.mode === 'test')
            ? forceColor(w.force / limit) : COLOR.screw;
        /* 피스는 실제로 2 mm 굵기지만, 그 크기로 그리면 색이 안 보인다.
         * 색이 이 화면의 핵심이라 부재보다 조금 크게 그린다. */
        const r = Lab.STICK.section * 0.85;
        A.view.box(w.at || w.point, { x: r, y: r, z: r }, Quat.identity(), c);
    }

    // 재하판과 추
    if (A.built && A.built.plate) {
        const p = A.built.plate;
        /* 재하판은 구조물보다 훨씬 넓어서 그대로 그리면 밑이 하나도 안 보인다.
         * 비치게 그려서 무엇이 어떻게 버티고 있는지 볼 수 있게 한다. */
        A.view.box(p.pos, p.half, p.rot, COLOR.plate, 0.5);
        // 올려 둔 무게를 층으로 쌓아 보여 준다 (물리로는 판 질량에 더해져 있다)
        const h = 0.012;
        for (let i = 0; i < A.stepIndex; i++) {
            A.view.box(
                { x: 0, y: p.pos.y + p.half.y + h / 2 + i * (h + 0.001), z: 0 },
                { x: 0.045, y: h / 2, z: 0.045 }, p.rot, COLOR.weight, 0.75);
        }
    }
}

/* ---------- 한 프레임 ---------- */

/**
 * 한 걸음 나아가고 그린다.
 * 화면 갱신(requestAnimationFrame)과 따로 떼어 두었다 —
 * 시험 코드가 화면 갱신을 기다리지 않고 직접 돌려 볼 수 있어야 한다.
 */
function tick(dt) {
    const A = App;
    if (A.mode === 'test' && A.running && A.built) {
        World.advance(A.built.world, dt, { dt: 1 / 300, maxSteps: 12 });
        Lab.holdPlateOnRod(A.built.plate);
        /* 눌려서 휘어 버린 부재를 찾는다.
         * 젓가락 트러스가 무너지는 가장 큰 이유가 이것이다 — 피스가 빠지기
         * 훨씬 전에 긴 기둥이 먼저 휜다. */
        const bent = Lab.checkBuckling(A.built, A.lab, 1 / 300);
        if (bent.length) A.buckled = (A.buckled || 0) + bent.length;
        Lab.syncFromWorld(A.lab, A.built);
        if (typeof updateReadout === 'function') updateReadout();
    }
    draw();
}

let lastTime = 0;
function frame(now) {
    const dt = lastTime ? Math.min((now - lastTime) / 1000, 0.05) : 0;
    lastTime = now;
    tick(dt);
    requestAnimationFrame(frame);
}

/* ---------- 조작 ---------- */

function bindMouse(canvas) {
    const A = App;
    let drag = null;

    const ray = (e) => {
        const r = canvas.getBoundingClientRect();
        return Pick.rayFromScreen(A.cam, r.width / r.height,
            e.clientX - r.left, e.clientY - r.top, r.width, r.height);
    };

    canvas.addEventListener('pointerdown', (e) => {
        canvas.setPointerCapture(e.pointerId);
        const shift = e.shiftKey, right = e.button === 2 || e.button === 1;

        if (A.mode === 'design' && e.button === 0 && !shift) {
            const hit = Pick.pickStick(A.lab, ray(e));
            A.lab.selected = hit ? hit.stick : null;
            if (hit) {
                // 집은 젓가락 높이의 수평면 위에서 끈다
                drag = { kind: 'move', stick: hit.stick, planeY: hit.stick.pos.y,
                         grab: hit.point };
                refreshPanel();
                return;
            }
            refreshPanel();
        }
        drag = drag || { kind: (right || shift) ? 'pan' : 'orbit', x: e.clientX, y: e.clientY };
    });

    canvas.addEventListener('pointermove', (e) => {
        if (!drag) return;
        if (drag.kind === 'move') {
            const p = Pick.rayPlaneY(ray(e), drag.planeY);
            if (!p) return;
            const s = drag.stick;
            const d = V3.sub(p, drag.grab);
            s.pos = snapVec(V3.add(s.pos, d));
            drag.grab = p;
            refreshPanel();
            return;
        }
        const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
        drag.x = e.clientX; drag.y = e.clientY;
        if (drag.kind === 'pan') A.cam.pan(dx, dy); else A.cam.orbit(dx, dy);
    });

    const end = () => { drag = null; };
    canvas.addEventListener('pointerup', end);
    canvas.addEventListener('pointercancel', end);
    canvas.addEventListener('contextmenu', (e) => e.preventDefault());
    canvas.addEventListener('wheel', (e) => {
        e.preventDefault();
        A.cam.zoom(e.deltaY);
    }, { passive: false });
}

/** 격자에 붙인다 (정확히 만들 수 있어야 한다) */
function snapVec(p) {
    const g = App.snap;
    if (!g) return p;
    return { x: Math.round(p.x / g) * g, y: Math.round(p.y / g) * g, z: Math.round(p.z / g) * g };
}

if (typeof window !== 'undefined') window.App = App;
if (typeof window !== 'undefined') window.forceColor = forceColor;
if (typeof window !== 'undefined') window.sampleTower = sampleTower;
if (typeof window !== 'undefined') window.bindMouse = bindMouse;
if (typeof window !== 'undefined') window.drawScene = draw;
if (typeof window !== 'undefined') App.tick = tick;
if (typeof window !== 'undefined') window.startFrames = () => requestAnimationFrame(frame);
if (typeof module !== 'undefined') module.exports = { App, forceColor, sampleTower };
