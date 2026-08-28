/* =========================================================================
 *  lab.js — 학생이 만드는 구조물
 * -------------------------------------------------------------------------
 *  화면에서 다루는 것은 "젓가락 몇 개를 어디에 어떻게 놓았나" 뿐이다.
 *  물리 세계는 **시험을 누를 때** 이 목록으로부터 새로 만든다.
 *
 *  왜 나눠 두는가 —
 *  설계하는 동안 중력이 작동하면 놓는 족족 쓰러져서 아무것도 못 만든다.
 *  틴커캐드처럼 일단 공중에 자유롭게 놓고, 다 만든 뒤에 시험한다.
 *  실제로도 학생은 지그 위에서 조립한 다음 하중을 올린다.
 * ======================================================================= */

const MM = 0.001;

/** 나무젓가락 한 벌의 기본 치수 */
const STICK = {
    length : 200 * MM,     // 자르지 않은 길이
    section:   4 * MM,     // 단면 한 변
    density: 500,          // kg/m³ — 200×4×4 mm 가 약 1.6 g
    /* 탄성계수 (Pa). 좌굴 하중을 정하는 값이다.
     * 싸구려 일회용 나무젓가락은 6 GPa 언저리로 본다.
     * 단단한 나무면 10 GPa 까지 가고, 그만큼 더 버틴다.
     * 실제 젓가락을 재서 넣으면 결과가 실제와 맞아떨어진다. */
    E: 6e9,
    /* 실제 부재는 이론보다 **일찍** 휜다.
     *   · 젓가락이 원래 조금 휘어 있다
     *   · 하중이 정확히 가운데로 안 들어온다
     *   · 피스 구멍 둘레가 약하다
     * 오일러 식은 완벽히 곧은 기둥을 가정하므로 그만큼 깎아 쓴다.
     * **이 값과 E 가 "몇 kg 에서 무너지나" 를 그대로 정한다.**
     * 실제로 몇 개 부러뜨려 재 보고 맞추는 것이 가장 확실하다. */
    buckleFactor: 0.7,
};

/** 재하 시험 장치 */
const RIG = {
    baseSize : 300 * MM,   // 지그 바닥
    baseThick:  10 * MM,
    rodDia   :   4 * MM,   // 가운데 봉 (구조물을 여기 끼운다)
    rodHeight: 400 * MM,
    plateSize: 200 * MM,   // MDF 4t 재하판
    plateThick:  4 * MM,
    plateMass: 0.16,       // kg
    // 1 → 2 → 3 → 5 → 이후 5씩, 모두 15개 = 누적 66 kg
    weights  : [1, 2, 3, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5],
};

let _nextId = 1;

function makeLab() {
    return {
        sticks: [],        // {id, len, pos, rot, screws}
        screws: [],        // {id, a, b, point, count}
        selected: null,
        nextId: () => _nextId++,
    };
}

/**
 * 젓가락 하나 놓기
 * @param lab
 * @param o  len(m) · pos{x,y,z} · rot(Quat)
 */
function addStick(lab, o = {}) {
    const s = {
        id  : _nextId++,
        len : o.len !== undefined ? o.len : STICK.length,
        pos : o.pos ? V3.copy(o.pos) : { x: 0, y: STICK.section / 2, z: 0 },
        rot : o.rot ? Quat.copy(o.rot) : Quat.identity(),
    };
    lab.sticks.push(s);
    return s;
}

function removeStick(lab, s) {
    const i = lab.sticks.indexOf(s);
    if (i < 0) return;
    lab.sticks.splice(i, 1);
    lab.screws = lab.screws.filter(w => w.a !== s.id && w.b !== s.id);
    if (lab.selected === s) lab.selected = null;
}

/** 젓가락의 반크기 (길이 방향이 국소 x 축) */
const halfOf = (s) => ({ x: s.len / 2, y: STICK.section / 2, z: STICK.section / 2 });

/** 젓가락 양 끝점 (월드) */
function endsOf(s) {
    const d = Quat.rotate(s.rot, { x: s.len / 2, y: 0, z: 0 });
    return [V3.sub(s.pos, d), V3.add(s.pos, d)];
}

/* ---------- 피스 박기 ---------- */

/**
 * 두 젓가락이 겹친 자리를 찾는다.
 * 실제로는 겹쳐 놓고 그 자리에 피스를 박으므로, 겹침이 곧 접합 후보다.
 * @returns 겹친 한가운데(월드) 또는 null
 */
function overlapPoint(a, b) {
    const A = { half: halfOf(a), pos: a.pos, rot: a.rot };
    const B = { half: halfOf(b), pos: b.pos, rot: b.rot };
    const hit = Collide.collideBoxBox(A, B, 0.0005);
    if (!hit || !hit.points.length) return null;
    // 닿은 지점들의 한가운데
    const c = V3.zero();
    for (const p of hit.points) V3.addScaled(c, p.point, 1 / hit.points.length);
    return c;
}

/** 겹쳐 있는 모든 짝을 찾아 준다 (아직 안 박은 자리만) */
function findJoinable(lab) {
    const out = [];
    for (let i = 0; i < lab.sticks.length; i++) {
        for (let j = i + 1; j < lab.sticks.length; j++) {
            const a = lab.sticks[i], b = lab.sticks[j];
            if (lab.screws.some(w =>
                (w.a === a.id && w.b === b.id) || (w.a === b.id && w.b === a.id))) continue;
            const p = overlapPoint(a, b);
            if (p) out.push({ a, b, point: p });
        }
    }
    return out;
}

/**
 * 피스를 박는다.
 * @param count 1 = 한 개(그 자리에서 돌아간다) · 2 = 두 개(굳는다)
 */
function addScrew(lab, a, b, point, count = 1) {
    const w = {
        id: _nextId++,
        a: a.id, b: b.id,
        point: V3.copy(point),
        count: count === 2 ? 2 : 1,
        // 겉으로 보여 줄 값 (시험 중에 갱신된다)
        force: 0, broken: false,
    };
    lab.screws.push(w);
    return w;
}

function removeScrew(lab, w) {
    const i = lab.screws.indexOf(w);
    if (i >= 0) lab.screws.splice(i, 1);
}

/** 겹친 자리를 전부 찾아 한 번에 박는다 */
function autoScrew(lab, count = 1) {
    const found = findJoinable(lab);
    for (const f of found) addScrew(lab, f.a, f.b, f.point, count);
    return found.length;
}

/* ---------- 물리 세계 만들기 ---------- */

/**
 * 지금 설계대로 물리 세계를 짓는다.
 *
 * 피스가 뚫고 지나가는 방향은 **두 젓가락 길이 방향에 모두 수직인 쪽**으로 잡는다.
 * 실제로 겹쳐 놓고 위에서 박으면 그 방향이 된다.
 * 나란히 겹친 경우처럼 수직 방향이 안 나오면 아무 수직 방향이나 쓴다.
 */
function screwAxis(a, b) {
    const da = Quat.rotate(a.rot, { x: 1, y: 0, z: 0 });
    const db = Quat.rotate(b.rot, { x: 1, y: 0, z: 0 });
    const n = V3.cross(da, db);
    return V3.lenSq(n) > 1e-8 ? V3.unit(n) : V3.anyPerp(da);
}

/**
 * @param lab
 * @param opt  breakForce(N) · breakTorque(N·m) · load(kg, 재하판에 실을 무게)
 * @returns {world, bodies:Map(stickId→body), joints:Map(screwId→joint), plate}
 */
function buildWorld(lab, opt = {}) {
    const world = World.make();
    const bodies = new Map();
    const joints = new Map();

    // 지그 바닥 — 구조물을 여기 얹고 밑동을 고정한다
    const base = Body.make({
        tag: 'jig', static: true,
        half: { x: RIG.baseSize / 2, y: RIG.baseThick / 2, z: RIG.baseSize / 2 },
        pos : { x: 0, y: -RIG.baseThick / 2, z: 0 },
        friction: 0.7,
        // 이 판은 **언제나 위로만** 밀어낸다 (아래로 뱉어 내지 않는다)
        floor: true,
    });
    World.addBody(world, base);

    // 가운데 봉 — 구조물이 이 둘레를 지난다
    const rod = Body.make({
        tag: 'rod', static: true,
        half: { x: RIG.rodDia / 2, y: RIG.rodHeight / 2, z: RIG.rodDia / 2 },
        pos : { x: 0, y: RIG.rodHeight / 2, z: 0 },
        friction: 0.2,
    });
    World.addBody(world, rod);

    for (const s of lab.sticks) {
        const b = Body.make({
            tag: 'stick', density: STICK.density,
            half: halfOf(s), pos: s.pos, rot: s.rot, friction: 0.6,
            user: s,
        });
        World.addBody(world, b);
        bodies.set(s.id, b);
    }

    for (const w of lab.screws) {
        const A = bodies.get(w.a), B = bodies.get(w.b);
        if (!A || !B) continue;
        const sa = A.user, sb = B.user;
        const j = Joint.make(A, B, w.point, {
            screws: w.count,
            axis  : screwAxis(sa, sb),
            breakForce : opt.breakForce  !== undefined ? opt.breakForce  : 150,
            breakTorque: opt.breakTorque !== undefined ? opt.breakTorque : 0.35,
        });
        j.user = w;
        World.addJoint(world, j);
        joints.set(w.id, j);
        w.force = 0; w.broken = false;
    }

    let plate = null;
    if (opt.load !== undefined) {
        // 구조물 꼭대기 바로 위에 재하판을 놓는다
        let top = 0;
        for (const b of bodies.values()) {
            const bb = Body.aabb(b);
            if (bb.max.y > top) top = bb.max.y;
        }
        plate = Body.make({
            tag: 'plate',
            half: { x: RIG.plateSize / 2, y: RIG.plateThick / 2, z: RIG.plateSize / 2 },
            /* 딱 맞닿게 놓는다. 0.5 mm 라도 띄워 놓으면 떨어지면서 부딪히는데,
             * 3 kg 이 0.5 mm 를 떨어지는 충격만으로도 피스가 끊어졌다.
             * 실제로는 판을 가만히 내려놓는다. */
            pos : { x: 0, y: top + RIG.plateThick / 2, z: 0 },
            mass: RIG.plateMass + opt.load,
            friction: 0.6,
        });
        World.addBody(world, plate);
        plate.startY = plate.pos.y;
        /* 실제 재하판 가운데에는 봉이 지나갈 구멍이 뚫려 있다.
         * 상자로만 다루면 그 구멍이 없어서 봉이 판을 밀어내 버린다.
         * 판이 봉을 따라가는 것은 holdPlateOnRod 가 대신 맡는다. */
        World.ignorePair(world, plate, rod);
    }

    const built = { world, bodies, joints, plate };
    /* 걸음 안에서, 적분 직전에 손본다 —
     * 봉이 재하판과 구조물을 붙들고 있는 몫이다. */
    world.beforeIntegrate = () => { holdPlateOnRod(plate); holdOnRod(built); };
    return built;
}

/**
 * 재하판은 봉에 끼워져 있다 — 위아래로만 움직이고 봉 둘레로만 돈다.
 * 걸음마다 불러 준다. 이게 없으면 판이 옆으로 미끄러져 빠지는,
 * 실제로는 일어나지 않는 실패가 난다.
 */
function holdPlateOnRod(plate) {
    if (!plate) return;
    plate.pos.x = 0; plate.pos.z = 0;
    plate.vel.x = 0; plate.vel.z = 0;
    /* 판은 **돌지 않는다.**
     * 봉에 끼운 판은 봉 둘레로 돌 수야 있지만, 실제 시험에서 그럴 일이 없다 —
     * 손으로 가만히 얹고 추를 올릴 뿐이다.
     * 반면 계산에서는 아주 작은 어긋남이 쌓여 판이 저 혼자 돌기 시작하고,
     * 판 밑면과 구조물 사이 마찰이 구조물을 통째로 끌고 돈다
     * (초당 27도씩 돌면서 6초에 160도까지 갔다).
     * 실험에 없는 움직임이라 아예 막는다. */
    /* 판은 봉에 끼워져 있으니 기울지 않는다 — 위아래로만 움직인다.
     * 봉 둘레로 도는 것은 막지 않는다. 막아 봤더니 접촉 풀이가 판을
     * 기울이며 힘을 나누려는 것을 매 걸음 지워 버려서, 6 kg 을 얹어도
     * 피스가 0.7 N 밖에 안 받는 것으로 나왔다 — 틀린 숫자가 나오느니
     * 흔들림이 남는 편이 낫다. */
    plate.angVel.x = 0; plate.angVel.z = 0;
    const q = plate.rot, s = Math.hypot(q.y, q.w);
    if (s > 1e-9) {
        plate.rot = { x: 0, y: q.y / s, z: 0, w: q.w / s };
        Body.refreshInertia(plate);
    }
}

/**
 * 봉이 구조물을 붙잡아 준다 — **온전한 동안만.**
 *
 * 실제 장치는 바닥 가운데 Ø4 봉에 구조물을 끼워 넣는다. 그래서 구조물은
 * 옆으로 걸어가거나 제자리에서 돌 수가 없다. 그게 봉이 있는 이유다.
 *
 * 계산에서는 이게 꼭 필요하다. 이음이 아주 조금씩 떠는 것을 바닥 마찰이
 * **걸음걸이로 바꿔** 놓기 때문이다 (진동하는 물건이 마찰면 위를 스스로
 * 옮겨 가는 것과 같다). 실제 젓가락 구조물은 떨지 않으니 순전히 계산 부산물인데,
 * 그대로 두면 재하 시험을 누르자마자 구조물이 슬금슬금 돌아가 버린다.
 *
 * 다만 **통째로 밀리고 도는 것만** 걷어낸다. 휘고 주저앉고 기울어지는 것은
 * 그대로 둔다 — 그게 봐야 할 것이다.
 * 그리고 피스가 하나라도 끊어지면 손을 뗀다. 무너지는 장면은 진짜여야 한다.
 */
function holdOnRod(built) {
    const bodies = [...built.bodies.values()].filter(b => b.invMass > 0);
    if (!bodies.length) return;
    for (const j of built.joints.values()) if (j.broken) return;   // 무너지는 중이면 놔둔다

    /* 통째로 옆으로 가는 속도를 걷어낸다 */
    let m = 0, vx = 0, vz = 0;
    for (const b of bodies) { m += b.mass; vx += b.mass * b.vel.x; vz += b.mass * b.vel.z; }
    if (m <= 0) return;
    vx /= m; vz /= m;

    /* 통째로 도는 속도(세로축 둘레)를 걷어낸다.
     * 각운동량 L = Σ [ m (r × v) + I ω ] 를 구하고,
     * 같은 각운동량을 내는 한 덩어리 회전을 빼면 된다. */
    let Ly = 0, Iy = 0;
    for (const b of bodies) {
        const rx = b.pos.x, rz = b.pos.z;
        const ux = b.vel.x - vx, uz = b.vel.z - vz;
        // (r × mv)_y = m (z·vx − x·vz)
        Ly += b.mass * (rz * ux - rx * uz);
        const iyy = (b.invInertiaWorld && b.invInertiaWorld[4] > 1e-12)
            ? 1 / b.invInertiaWorld[4] : 0;
        Ly += iyy * b.angVel.y;
        Iy += b.mass * (rx * rx + rz * rz) + iyy;
    }
    const wy = Iy > 1e-12 ? Ly / Iy : 0;

    /* 세로축 둘레로 각속도 wy 만큼 도는 것을 빼면
     * 각 점의 속도에서 wy·(z, 0, −x) 를 빼면 된다. */
    for (const b of bodies) {
        b.vel.x -= vx + wy * b.pos.z;
        b.vel.z -= vz - wy * b.pos.x;
        b.angVel.y -= wy;
    }
}

/** 물리 결과를 설계 쪽으로 되돌린다 (화면은 설계를 그린다) */
function syncFromWorld(lab, built) {
    for (const s of lab.sticks) {
        const b = built.bodies.get(s.id);
        if (!b) continue;
        s.pos = V3.copy(b.pos);
        s.rot = Quat.copy(b.rot);
    }
    for (const w of lab.screws) {
        const j = built.joints.get(w.id);
        if (!j) continue;
        w.force = j.force;
        w.torque = j.torque;
        w.broken = j.broken;
        /* 피스가 박힌 자리도 부재를 따라 움직인다.
         * 설계할 때 찍은 자리에 그대로 두면, 구조물이 기울거나 무너질 때
         * 피스만 허공에 남는다. */
        w.at = Body.toWorld(j.a, j.localA);
    }
}

/* ---------- 좌굴 ---------- */

/**
 * 긴 부재가 눌리면 **휘어서** 무너진다. 젓가락 트러스가 무너지는 가장 큰 이유다.
 *
 * 눌러 부수는 힘(압축 강도)은 4×4 mm 젓가락에서 600 N 이 넘지만,
 * 150 mm 짜리 기둥은 **56 N 만 눌러도 휘어 버린다.** 열 배 넘게 차이 난다.
 * 그래서 압축 강도만 보면 "20 kg 도 버틴다" 는 엉뚱한 답이 나온다.
 *
 *   오일러 좌굴 하중  P_cr = π²EI / (K·L)²
 *
 * K 는 양 끝이 어떻게 잡혀 있느냐다.
 *   양 끝 다 피스로 물림  → K = 1     (제일 잘 버틴다)
 *   한쪽만 물림            → K = 2     (좌굴 하중이 1/4 로 줄어든다)
 *   아예 안 물림            → 기둥이 아니다 (그냥 얹혀 있는 것)
 *
 * 밑동을 지그에 안 물리고 그냥 세워 두면 K=2 가 되어,
 * 150 mm 기둥 넷이 5.7 kg 에서 휘기 시작한다.
 */
function bucklingLoad(lab, s) {
    const a = STICK.section;
    const I = (a * a * a * a) / 12;                 // m⁴ (정사각 단면)
    const ends = screwedEnds(lab, s);
    if (ends === 0) return Infinity;                // 기둥 노릇을 안 한다
    const K = ends >= 2 ? 1.0 : 2.0;
    const euler = (Math.PI * Math.PI * STICK.E * I) / ((K * s.len) ** 2);
    return euler * STICK.buckleFactor;
}

/** 이 부재의 양 끝 중 피스가 박힌 끝이 몇 개인가 (가운데는 안 센다) */
function screwedEnds(lab, s) {
    const half = s.len / 2;
    let neg = false, pos = false;
    for (const w of lab.screws) {
        if (w.broken) continue;
        if (w.a !== s.id && w.b !== s.id) continue;
        // 피스 자리를 이 부재의 국소 좌표로 (길이 방향이 국소 x)
        const local = Quat.rotateInv(s.rot, V3.sub(w.point, s.pos));
        if (local.x < -half * 0.4) neg = true;
        else if (local.x > half * 0.4) pos = true;
    }
    return (neg ? 1 : 0) + (pos ? 1 : 0);
}

/**
 * 지금 이 부재가 길이 방향으로 얼마나 눌리고 있나 (N, 양수면 압축).
 *
 * 한쪽 끝에 붙은 이음들이 주는 힘을 모아 길이 방향으로 사영한다.
 * 양 끝을 다 더하면 서로 상쇄되므로 **한쪽만** 본다.
 */
function axialLoad(built, lab, s, dt) {
    const body = built.bodies.get(s.id);
    if (!body) return 0;
    const axis = Quat.rotate(body.rot, { x: 1, y: 0, z: 0 });
    let n = 0;
    for (const w of lab.screws) {
        if (w.broken) continue;
        const j = built.joints.get(w.id);
        if (!j || j.broken) continue;
        const local = Joint.anchorOn(j, body);
        if (!local || local.x <= 0) continue;        // 양(+) 쪽 끝만 센다
        // 축을 향해 미는 만큼이 압축이다
        n -= V3.dot(Joint.forceOn(j, body, dt), axis);
    }
    return n;
}

/**
 * 좌굴한 부재를 찾아 꺾는다.
 * 꺾인 부재는 더는 하중을 못 받으므로 붙어 있던 피스를 놓아 버린다 —
 * 실제로도 휘기 시작하면 그 순간 힘을 잃는다.
 * @returns 이번에 새로 좌굴한 부재들
 */
/** 한계를 넘은 채 이만큼 버텨야 꺾인 것으로 본다 (초) */
const BUCKLE_HOLD = 0.12;

function checkBuckling(built, lab, dt) {
    const gone = [];
    for (const s of lab.sticks) {
        if (s.buckled) continue;
        const pcr = bucklingLoad(lab, s);
        if (!isFinite(pcr)) continue;
        const n = axialLoad(built, lab, s, dt);
        s.axial = n;
        s.pcr = pcr;

        /* **한순간 넘은 것으로는 안 휜다.**
         * 추를 올리는 순간이나 무언가 부딪히는 순간에는 힘이 잠깐 튄다.
         * 실제 좌굴은 눌린 상태가 이어져야 일어나므로, 한계를 넘은 채로
         * 얼마간 버텨야 꺾인 것으로 본다.
         * (이걸 안 두었더니 3 kg 을 올리는 순간의 충격만으로 무너졌다.) */
        s.overTime = (n > pcr) ? (s.overTime || 0) + dt : 0;
        if (s.overTime > BUCKLE_HOLD) {
            s.buckled = true;
            gone.push(s);
            for (const w of lab.screws) {
                if (w.broken) continue;
                if (w.a !== s.id && w.b !== s.id) continue;
                w.broken = true;
                const j = built.joints.get(w.id);
                if (j) { j.broken = true; Body.wake(j.a); Body.wake(j.b); }
            }
        }
    }
    return gone;
}

/* ---------- 바닥에 앉히기 ---------- */

/** 부재의 여덟 꼭짓점 중 가장 낮은 점의 높이 */
function lowestOf(s) {
    const h = halfOf(s);
    let lo = Infinity;
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1]) {
        const p = Quat.rotate(s.rot, { x: h.x*sx, y: h.y*sy, z: h.z*sz });
        lo = Math.min(lo, s.pos.y + p.y);
    }
    return lo;
}

/**
 * 부재를 지그 판 위에 딱 얹는다 (D 키).
 *
 * 어떻게 기울어져 있든 **가장 낮은 모서리가 판에 닿게** 내려 놓는다.
 * 그래야 시험을 눌렀을 때 파고들지도, 공중에서 떨어지지도 않는다.
 * 판에 파묻힌 채로 두면 물리 쪽에서 밀어 올리느라 구조물이 흔들리고,
 * 완전히 판 밑에 있으면 받쳐 줄 것이 없어 그대로 떨어진다.
 */
function dropToFloor(s) {
    s.pos.y -= lowestOf(s);
    return s;
}

/** 지금 판 밑으로 내려가 있는 부재들 */
function belowFloor(lab, tol = 1e-6) {
    return lab.sticks.filter(s => lowestOf(s) < -tol);
}

/* ---------- 되돌리기 ---------- */

/**
 * 되돌리기는 **통째로 찍어 두는** 방식이다.
 * 무엇을 어떻게 되돌릴지 하나하나 짜는 대신, 바꾸기 직전 상태를 통째로
 * 저장해 두고 그대로 되돌린다. 구조물이 커야 젓가락 수십 개라
 * 한 번 찍는 데 몇 킬로바이트면 되고, 새 기능을 넣을 때마다
 * 되돌리기를 따로 챙길 필요가 없다.
 */
function makeHistory(limit = 60) {
    return { past: [], future: [], limit };
}

/** 바꾸기 **직전에** 부른다 */
function remember(hist, lab) {
    if (!hist) return;
    hist.past.push(toJSON(lab));
    if (hist.past.length > hist.limit) hist.past.shift();
    hist.future.length = 0;        // 새로 바꾸면 "다시하기" 는 사라진다
}

/** @returns 되돌린 lab, 되돌릴 게 없으면 null */
function undo(hist, lab) {
    if (!hist || !hist.past.length) return null;
    hist.future.push(toJSON(lab));
    return fromJSON(hist.past.pop());
}

function redo(hist, lab) {
    if (!hist || !hist.future.length) return null;
    hist.past.push(toJSON(lab));
    return fromJSON(hist.future.pop());
}

/* ---------- 저장 · 불러오기 ---------- */

function toJSON(lab) {
    return JSON.stringify({
        v: 1,
        sticks: lab.sticks.map(s => ({
            id: s.id, len: s.len,
            pos: [s.pos.x, s.pos.y, s.pos.z],
            rot: [s.rot.x, s.rot.y, s.rot.z, s.rot.w],
        })),
        screws: lab.screws.map(w => ({
            id: w.id, a: w.a, b: w.b, count: w.count,
            point: [w.point.x, w.point.y, w.point.z],
        })),
    });
}

function fromJSON(text) {
    const d = JSON.parse(text);
    const lab = makeLab();
    let top = 0;
    for (const s of d.sticks || []) {
        lab.sticks.push({
            id: s.id, len: s.len,
            pos: { x: s.pos[0], y: s.pos[1], z: s.pos[2] },
            rot: { x: s.rot[0], y: s.rot[1], z: s.rot[2], w: s.rot[3] },
        });
        top = Math.max(top, s.id);
    }
    for (const w of d.screws || []) {
        lab.screws.push({
            id: w.id, a: w.a, b: w.b, count: w.count,
            point: { x: w.point[0], y: w.point[1], z: w.point[2] },
            force: 0, broken: false,
        });
        top = Math.max(top, w.id);
    }
    _nextId = top + 1;
    return lab;
}

const Lab = {
    MM, STICK, RIG,
    make: makeLab, addStick, removeStick, halfOf, endsOf,
    overlapPoint, findJoinable, addScrew, removeScrew, autoScrew,
    screwAxis, buildWorld, holdPlateOnRod, holdOnRod, syncFromWorld,
    lowestOf, dropToFloor, belowFloor,
    bucklingLoad, screwedEnds, axialLoad, checkBuckling,
    makeHistory, remember, undo, redo,
    toJSON, fromJSON,
    resetIds() { _nextId = 1; },
};

if (typeof window !== 'undefined') window.Lab = Lab;
if (typeof module !== 'undefined') module.exports = { Lab };
