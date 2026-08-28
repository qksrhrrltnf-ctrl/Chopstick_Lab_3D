/* =========================================================================
 *  world.js — 물리 세계
 * -------------------------------------------------------------------------
 *  한 걸음(step)마다 이 순서로 푼다.
 *    1. 중력을 속도에 더한다
 *    2. 닿은 곳을 찾는다 (넓은 단계 → 좁은 단계)
 *    3. 접촉과 구속을 **여러 번 반복해서** 푼다 (순차 충격량)
 *    4. 위치를 적분한다
 *    5. 파고든 만큼 살짝 밀어낸다
 *    6. 멈춘 물체를 재운다
 *
 *  반복해서 푸는 이유는, 여러 접촉이 서로 영향을 주기 때문이다.
 *  한 번만 풀면 쌓아 놓은 것이 스르르 무너진다.
 * ======================================================================= */

const GRAVITY = { x: 0, y: -9.80665, z: 0 };

function makeWorld(opt = {}) {
    return {
        bodies : [],
        joints : [],
        gravity: opt.gravity ? V3.copy(opt.gravity) : V3.copy(GRAVITY),

        /* 반복이 모자라면 쌓아 놓은 것이 스르르 가라앉는다.
         * 20회에서 5층 젓가락 탑의 어긋남이 0.03mm 로 떨어진다. */
        iterations   : opt.iterations   || 20,  // 속도 반복
        /* 접촉까지 이음과 **한 연립방정식**에 넣는다.
         *
         * 재하판 3 kg 이 젓가락 1.9 g 위에 얹히면 질량비가 1600 배다.
         * 번갈아 풀면 접촉은 젓가락의 맨몸 질량만 보고 충격량을 정하니
         * 무거운 판이 거의 안 멈추고, 이음이 도로 붙잡고, 다시 밀고… 를
         * 되풀이하며 영영 못 따라잡는다. 겉보기엔 멀쩡한데 속으로는
         * 부재가 초당 몇 미터로 내려가고, 그 숨은 속도가 바닥 마찰을 타고
         * 구조물을 슬금슬금 돌려 세운다.
         *
         * 한꺼번에 풀면 66 kg 까지 **옆으로 0.0 mm**, 게다가 6배 빠르다. */
        blockContacts: opt.blockContacts !== false,
        /* 안전밸브. 실험에 나올 수 있는 값보다 훨씬 위로 잡는다 —
         * 1 m 에서 떨어뜨려도 4.4 m/s, 3 m 라야 7.7 m/s 다.
         * 무너지는 순간 계산이 폭주하면 초속 수십 km 가 나오는데 그것만 자른다.
         * 너무 낮게 잡으면 자유낙하까지 틀어진다 (8 로 뒀더니 1초 뒤 속도가
         * 9.81 이 아니라 8.00 이 됐다). */
        maxSpeed     : opt.maxSpeed || 30,       // m/s
        maxSpin      : opt.maxSpin  || 300,      // rad/s
        posIterations: opt.posIterations|| 8,
        /* 이음을 당겨 붙이는 세기.
         * 세게 잡을수록 틈은 줄지만, **과보정이 되면 부재가 계속 떤다** —
         * 위치를 고칠 때 속도는 안 건드리므로, 크게 당길수록 다음 걸음에
         * 그만큼 되튄다. 0.9 에서 부재가 초당 2.8도씩 흔들렸고
         * (200mm 젓가락 끝이 5mm), 0.4 로 낮추니 0.5도로 잦아들면서
         * 구조물이 비로소 잠들기 시작했다. 틈은 0.10 → 0.36 mm. */
        jointCorrect : opt.jointCorrect !== undefined ? opt.jointCorrect : 0.4,
        angularDamping: opt.angularDamping !== undefined ? opt.angularDamping : 0.4,
        jointEvery   : opt.jointEvery || 1,      // 이음을 몇 번에 한 번 풀 것인가    // 위치 보정 반복
        slop         : 0.00005,                  // 이만큼 파고드는 건 봐준다 (0.05mm)
        correction   : 0.3,                      // 위치 보정 비율
        /* 닿기 전 이만큼 가까워지면 미리 접촉으로 잡는다.
         * 얇은 젓가락(4mm)이 한 스텝에 뚫고 지나가는 것을 막는 장치다. */
        margin       : opt.margin || 0.004,
        cache        : new Map(),                // 지난 프레임 충격량 (쌓기 안정용)
        /* 서로 밀지 않기로 한 짝. 재하판 가운데에는 봉이 지나갈 구멍이 있는데,
         * 상자로만 다루면 그 구멍을 표현할 수 없어서 봉이 판을 뚫고 밀어낸다. */
        ignore       : new Set(),

        /* 재우기 기준 — 이만큼도 안 움직였으면 sleepTime 뒤에 잠든다.
         * 속도가 아니라 **실제로 옮겨 간 양**으로 본다 (아래 7번 참고).
         *
         * 트러스처럼 이음이 얽힌 구조물은 자리를 잡는 데 시간이 걸리고,
         * 그동안 아주 조금씩 계속 움직인다. 기준을 헐겁게 잡으면
         * **덜 잡힌 채로 굳어 버린다** — 0.5도로 두었더니 이음 틈이
         * 0.43 mm 까지 줄기 전에 0.70 mm 에서 그대로 잠들었다.
         * 그래서 빡빡하게 잡는다. 대신 트러스는 잘 안 잔다
         * (그래도 실시간은 나온다). 흩어져 쌓인 젓가락들은 잘 잔다. */
        sleepMove   : 0.00004,                 // m
        sleepTurn   : 0.3 * Math.PI / 180,    // rad
        sleepTime   : 0.5,                     // s
        /* 이음이 이보다 벌어져 있으면 아직 자리를 잡는 중이니 못 잔다.
         * 다 잡히고 나면 0.4 mm 언저리에서 평형을 이룬다 — 그보다 빡빡하게
         * 잡으면 영영 못 자고, 헐겁게 잡으면 벌어진 채로 굳는다. */
        sleepGap    : 0.0006,                  // m

        contacts: [],
        time    : 0,
        stats   : { contacts: 0, awake: 0, brokenJoints: 0 },
    };
}

function addBody(w, b) { w.bodies.push(b); Body.refreshInertia(b); return b; }
function addJoint(w, j) { w.joints.push(j); return j; }

/** 이 두 물체는 서로 밀지 않는다 (봉이 판의 구멍을 지나가는 것 같은 경우) */
const pairKey = (a, b) => (a.id < b.id ? a.id + ':' + b.id : b.id + ':' + a.id);
function ignorePair(w, a, b) { w.ignore.add(pairKey(a, b)); }

function removeBody(w, b) {
    const i = w.bodies.indexOf(b);
    if (i >= 0) w.bodies.splice(i, 1);
    w.joints = w.joints.filter(j => j.a !== b && j.b !== b);
}

/* ---------------------- 닿은 곳 찾기 ---------------------- */

/**
 * 이 걸음에 이 물체가 얼마나 멀리 갈 수 있는가.
 * 빠른 물체는 그만큼 **미리** 잡아야 뚫고 지나가지 않는다.
 * 1 m 위에서 떨어뜨리면 한 걸음에 18 mm 를 가는데, 여유가 4 mm 뿐이라
 * 지그를 그대로 통과해 버렸다.
 */
function reachOf(b, dt, base) {
    if (b.invMass === 0 || b.sleeping) return 0;
    /* 기본 여유로 이미 덮이는 만큼은 더하지 않는다.
     * 그냥 속도만큼 더하면, 자리를 잡느라 미세하게 떠는 부재들까지
     * 서로 멀찍이서 잡히면서 접촉 수가 폭발한다 (2.9 → 8.4 ms/걸음). */
    return Math.max(0, V3.len(b.vel) * dt - base);
}

/**
 * 바닥 노릇을 하는 판과의 충돌은 **평면으로 직접 잰다.**
 *
 * 일반 상자끼리 충돌 계산은 "가장 짧게 빠져나가는 방향" 으로 밀어내는데,
 * 부재가 판 두께의 절반보다 깊이 들어가 있으면 그 방향이 **아래쪽**이 된다.
 * 그러면 지그가 부재를 밑으로 뱉어 내고 부재는 그대로 떨어져 버린다.
 *
 * 판은 어차피 넓고 평평하니, 부재의 여덟 꼭짓점이 판 윗면보다
 * 얼마나 아래에 있는지만 재면 된다. 정확하고 빠르고 뒤집힐 일이 없다.
 */
function floorContacts(floor, other, margin, out) {
    const top = floor.pos.y + floor.half.y;
    const hx = floor.half.x, hz = floor.half.z;
    const cx = floor.pos.x, cz = floor.pos.z;
    const up = { x: 0, y: 1, z: 0 };

    // 깊이 들어간 것부터 최대 네 곳
    const found = [];
    for (const p of Body.boxCorners(other)) {
        const depth = top - p.y;                      // 양수면 파고든 것
        if (depth < -margin) continue;                // 아직 멀리 떨어져 있다
        if (p.x < cx - hx || p.x > cx + hx) continue; // 판 밖으로 벗어난 자리
        if (p.z < cz - hz || p.z > cz + hz) continue;
        found.push({ point: { x: p.x, y: top, z: p.z }, depth });
    }
    if (!found.length) return;
    found.sort((a, b) => b.depth - a.depth);
    for (const f of found.slice(0, 4)) {
        // 법선은 A→B 방향이어야 한다
        const nUp = (floor === out.A) ? up : { x: 0, y: -1, z: 0 };
        out.list.push(makeContact(out.A, out.B, nUp, f.point, f.depth));
    }
}

function findContacts(w, dt) {
    const list = [];
    const n = w.bodies.length;
    const step = dt || 1 / 240;
    const reach = w.bodies.map(b => reachOf(b, step, w.margin));
    const boxes = w.bodies.map((b, i) => Body.aabb(b, 0.001 + reach[i]));

    for (let i = 0; i < n; i++) {
        const A = w.bodies[i];
        for (let j = i + 1; j < n; j++) {
            const B = w.bodies[j];
            if (A.invMass === 0 && B.invMass === 0) continue;
            if (A.sleeping && B.sleeping) continue;
            if (jointedRigidly(w, A, B)) continue;      // 피스로 묶인 것끼리는 안 민다
            if (w.ignore.size && w.ignore.has(pairKey(A, B))) continue;
            if (!Body.aabbOverlap(boxes[i], boxes[j])) continue;

            /* 여유는 **서로 얼마나 빨리 다가오는가**로 잡는다.
             * 각자의 속도를 그냥 더하면, 같이 떨어지는 젓가락 더미처럼
             * 서로 뚫을 일이 없는 짝까지 멀찍이서 잡혀 접촉 수가 폭발한다. */
            const closing = Math.hypot(A.vel.x - B.vel.x, A.vel.y - B.vel.y, A.vel.z - B.vel.z) * step;
            const margin = w.margin + Math.max(0, closing - w.margin);
            if (A.floor || B.floor) {
                floorContacts(A.floor ? A : B, A.floor ? B : A, margin, { A, B, list });
                continue;
            }
            const m = Collide.collideBoxBox(A, B, margin);
            if (!m) continue;
            for (const p of m.points) {
                list.push(makeContact(A, B, m.normal, p.point, p.depth));
            }
        }
    }
    return list;
}

/**
 * 피스로 이어 놓은 두 부재는 서로 밀어내지 않는다.
 *
 * 겹쳐 놓는 것이 정상이기 때문이다 — 실제로는 옆으로 나란히 대고 피스를
 * 박지만, 모델에서는 겹쳐 놓아 그 자리를 나타낸다.
 *
 * **피스가 끊어진 뒤에도 마찬가지다.** 끊어졌다고 갑자기 밀어내기 시작하면,
 * 4 mm 씩 겹쳐 있던 부재들이 한꺼번에 튕겨 나간다 (무너지는 순간
 * 젓가락이 14 km 까지 날아갔다). 원래 붙어 있던 사이였으니 계속 통과시킨다.
 */
function jointedRigidly(w, A, B) {
    for (const j of w.joints) {
        if ((j.a === A && j.b === B) || (j.a === B && j.b === A)) return true;
    }
    return false;
}

function makeContact(A, B, normal, point, depth) {
    const t1 = V3.anyPerp(normal);
    const t2 = V3.cross(normal, t1);
    return {
        A, B, normal, point, depth,
        /* 닿은 지점을 두 물체의 국소 좌표로 기억해 둔다.
         * 위치를 보정할 때 충돌 계산을 처음부터 다시 하지 않아도 되어
         * 훨씬 빠르다. */
        localA: Body.toLocal(A, point),
        localB: Body.toLocal(B, point),
        t1, t2,
        nImpulse: 0, t1Impulse: 0, t2Impulse: 0,
        restitution: Math.max(A.restitution, B.restitution),
        friction   : Math.sqrt(A.friction * B.friction),
    };
}

/* ---------------------- 충격량 풀기 ----------------------
 * 이 부분은 한 걸음마다 (접촉 수 × 반복 횟수) 번 돈다.
 * 벡터 객체를 만들면 그만큼 쓰레기가 쌓여 느려지므로,
 * 여기서는 숫자만 다룬다. 읽기는 나쁘지만 몇 배 빨라진다.
 * -------------------------------------------------------- */

/** 접촉마다 한 번만 구해 두면 되는 값들 */
function prepareContact(c) {
    const { A, B } = c;
    c.rax = c.point.x - A.pos.x; c.ray = c.point.y - A.pos.y; c.raz = c.point.z - A.pos.z;
    c.rbx = c.point.x - B.pos.x; c.rby = c.point.y - B.pos.y; c.rbz = c.point.z - B.pos.z;
    c.kn = invEffMass(c, c.normal.x, c.normal.y, c.normal.z);
    c.k1 = invEffMass(c, c.t1.x, c.t1.y, c.t1.z);
    c.k2 = invEffMass(c, c.t2.x, c.t2.y, c.t2.z);
}

/** 이 방향으로 밀 때의 유효 질량 (역수가 아니라 질량 자체) */
function invEffMass(c, dx, dy, dz) {
    const A = c.A, B = c.B;
    // ra × d
    const ax = c.ray*dz - c.raz*dy, ay = c.raz*dx - c.rax*dz, az = c.rax*dy - c.ray*dx;
    const bx = c.rby*dz - c.rbz*dy, by = c.rbz*dx - c.rbx*dz, bz = c.rbx*dy - c.rby*dx;
    const IA = A.invInertiaWorld, IB = B.invInertiaWorld;
    // I⁻¹ (r × d)
    const iax = IA[0]*ax + IA[3]*ay + IA[6]*az;
    const iay = IA[1]*ax + IA[4]*ay + IA[7]*az;
    const iaz = IA[2]*ax + IA[5]*ay + IA[8]*az;
    const ibx = IB[0]*bx + IB[3]*by + IB[6]*bz;
    const iby = IB[1]*bx + IB[4]*by + IB[7]*bz;
    const ibz = IB[2]*bx + IB[5]*by + IB[8]*bz;
    // ((I⁻¹(r×d)) × r) · d
    const ta = (iay*c.raz - iaz*c.ray)*dx + (iaz*c.rax - iax*c.raz)*dy + (iax*c.ray - iay*c.rax)*dz;
    const tb = (iby*c.rbz - ibz*c.rby)*dx + (ibz*c.rbx - ibx*c.rbz)*dy + (ibx*c.rby - iby*c.rbx)*dz;
    const k = A.invMass + B.invMass + ta + tb;
    return k > 1e-12 ? 1 / k : 0;
}

/** 접촉점에서의 상대속도를 방향 d 로 사영 */
function relVelOn(c, dx, dy, dz) {
    const A = c.A, B = c.B;
    const vax = A.vel.x + (A.angVel.y*c.raz - A.angVel.z*c.ray);
    const vay = A.vel.y + (A.angVel.z*c.rax - A.angVel.x*c.raz);
    const vaz = A.vel.z + (A.angVel.x*c.ray - A.angVel.y*c.rax);
    const vbx = B.vel.x + (B.angVel.y*c.rbz - B.angVel.z*c.rby);
    const vby = B.vel.y + (B.angVel.z*c.rbx - B.angVel.x*c.rbz);
    const vbz = B.vel.z + (B.angVel.x*c.rby - B.angVel.y*c.rbx);
    return (vbx-vax)*dx + (vby-vay)*dy + (vbz-vaz)*dz;
}

/** 충격량 P·d 를 양쪽에 적용 */
function pushImpulse(c, dx, dy, dz, P) {
    const A = c.A, B = c.B, px = dx*P, py = dy*P, pz = dz*P;
    if (A.invMass > 0) {
        A.vel.x -= px*A.invMass; A.vel.y -= py*A.invMass; A.vel.z -= pz*A.invMass;
        const tx = c.ray*pz - c.raz*py, ty = c.raz*px - c.rax*pz, tz = c.rax*py - c.ray*px;
        const I = A.invInertiaWorld;
        A.angVel.x -= I[0]*tx + I[3]*ty + I[6]*tz;
        A.angVel.y -= I[1]*tx + I[4]*ty + I[7]*tz;
        A.angVel.z -= I[2]*tx + I[5]*ty + I[8]*tz;
    }
    if (B.invMass > 0) {
        B.vel.x += px*B.invMass; B.vel.y += py*B.invMass; B.vel.z += pz*B.invMass;
        const tx = c.rby*pz - c.rbz*py, ty = c.rbz*px - c.rbx*pz, tz = c.rbx*py - c.rby*px;
        const I = B.invInertiaWorld;
        B.angVel.x += I[0]*tx + I[3]*ty + I[6]*tz;
        B.angVel.y += I[1]*tx + I[4]*ty + I[7]*tz;
        B.angVel.z += I[2]*tx + I[5]*ty + I[8]*tz;
    }
}

function solveContact(c, useBias, dt, world) {
    const n = c.normal;
    const vn = relVelOn(c, n.x, n.y, n.z);

    let bias = 0;
    if (useBias) {
        if (c.depth < 0) {
            /* 아직 떨어져 있다 — 남은 틈만큼만 다가올 수 있게 한다.
             * 이것이 예측 접촉의 핵심이다. 닿는 순간 이미 속도가 죽어 있으므로
             * 얇은 막대를 뚫거나 깊이 박히지 않는다. */
            bias = (-c.depth) / dt;
        } else {
            const pen = c.depth - world.slop;
            if (pen > 0) bias = -(world.correction / dt) * pen;
            if (vn < -0.3) bias += c.restitution * vn;  // 빠르게 부딪히면 살짝 튕긴다
        }
    }

    let dPn = -c.kn * (vn + bias);
    const oldPn = c.nImpulse;
    c.nImpulse = oldPn + dPn > 0 ? oldPn + dPn : 0;   // 당기지는 못한다
    dPn = c.nImpulse - oldPn;
    if (dPn !== 0) pushImpulse(c, n.x, n.y, n.z, dPn);

    solveFriction(c);
}

/**
 * 마찰 — 두 접선 방향.
 * 법선힘의 μ배 안으로 잘라야 해서 연립방정식으로는 못 푼다. 따로 훑는다.
 */
function solveFriction(c) {
    const maxF = c.friction * c.nImpulse;
    const t1 = c.t1, t2 = c.t2;

    let vt = relVelOn(c, t1.x, t1.y, t1.z);
    let dPt = -c.k1 * vt;
    let old = c.t1Impulse;
    c.t1Impulse = Math.min(maxF, Math.max(-maxF, old + dPt));
    dPt = c.t1Impulse - old;
    if (dPt !== 0) pushImpulse(c, t1.x, t1.y, t1.z, dPt);

    vt = relVelOn(c, t2.x, t2.y, t2.z);
    dPt = -c.k2 * vt;
    old = c.t2Impulse;
    c.t2Impulse = Math.min(maxF, Math.max(-maxF, old + dPt));
    dPt = c.t2Impulse - old;
    if (dPt !== 0) pushImpulse(c, t2.x, t2.y, t2.z, dPt);
}

/* ---------------------- 한 걸음 ---------------------- */

function step(w, dt) {
    // 1) 중력
    for (const b of w.bodies) {
        if (b.invMass === 0 || b.sleeping) continue;
        V3.addScaled(b.vel, w.gravity, dt);
        /* 바깥에서 걸어 준 힘 (재하판에 얹은 추의 무게 같은 것).
         * 무게를 **질량이 아니라 힘으로** 주면, 푸는 쪽에서는 가벼운 물체
         * 그대로라 계산이 잘 되면서도 누르는 힘은 제대로 전달된다. */
        if (b.force) V3.addScaled(b.vel, b.force, dt * b.invMass);
        /* 직선 속도는 건드리지 않는다. 조금만 줄여도 자유낙하가 이론과 어긋난다.
         * 회전만 아주 약하게 재운다 — 얇은 막대가 접촉점 오차로 저절로
         * 떨리는 것을 막는 정도다. (시간 기준이라 dt 가 바뀌어도 같다) */
        const angDamp = Math.max(0, 1 - w.angularDamping * dt);
        b.angVel.x *= angDamp; b.angVel.y *= angDamp; b.angVel.z *= angDamp;
    }

    // 2) 닿은 곳
    w.contacts = findContacts(w, dt);
    w.stats.contacts = w.contacts.length;
    markLevels(w);
    for (const c of w.contacts) prepareContact(c);

    /* 어느 접촉을 연립에 넣을지 **먼저** 정한다.
     * 워밍 스타트가 그걸 알아야 하기 때문이다 — 연립에 들어갈 접촉은
     * 거기서 지난 충격량을 이어받으므로 여기서 또 넣으면 두 번 주는 셈이 되고,
     * 안 들어갈 접촉은 여기서 안 넣으면 **아무도 안 넣는다.**
     * 실제로 그렇게 돼서 법선 충격량이 매 걸음 쌓이기만 했고
     * (필요량의 8배), 마찰이 그만큼 세져 40° 경사에서도 안 미끄러졌다. */
    const blockOn = !!(w.blockContacts && w.joints.length);
    const inJoint = new Set();
    if (blockOn) for (const j of w.joints) {
        if (!j.broken) { inJoint.add(j.a); inJoint.add(j.b); }
    }
    for (const c of w.contacts) {
        c.inBlock = blockOn && (inJoint.has(c.A) || inJoint.has(c.B)) && c.depth > -0.0002;
    }

    warmStart(w, dt);

    /* 움직이는 것에 닿은 물체만 깨운다.
     * 닿아 있다는 이유만으로 매번 깨우면, 가만히 쌓여 있는 것도 영영 잠들지 못해
     * 계속 계산되고 미세하게 흔들린다. */
    for (const c of w.contacts) {
        if (c.A.sleeping && !c.B.sleeping && c.B.invMass > 0) Body.wake(c.A);
        if (c.B.sleeping && !c.A.sleeping && c.A.invMass > 0) Body.wake(c.B);
    }
    wakeIslands(w);

    // 3) 반복해서 풀기
    for (const j of w.joints) if (j.prepare) j.prepare(dt);
    /* 이음은 하나씩 풀지 않는다. 트러스는 구속이 서로 겹쳐 있어서
     * 순서대로 풀면 이웃끼리 되돌리기를 반복하다 터진다. 통째로 푼다. */
    const sys = w.joints.length ? JointSolver.gatherRows(
        w.joints.filter(j => !j.broken && j.rows && j.active)) : null;
    /* 이음이 하나도 없으면 연립으로 풀 것이 없다.
     * 그냥 쌓아 둔 젓가락 더미 같은 경우인데, 예전 방식이 더 빠르고
     * 결과도 같다 (연립 쪽으로 보냈더니 40° 경사에서 안 미끄러졌다). */
    if (blockOn) {
        /* 이음과 **닿아 있는 접촉**을 한 연립방정식에 넣어 푼다.
         * 무거운 판이 가벼운 부재 위에 얹히는 짝(질량비 수천 배)은
         * 번갈아 풀어서는 수렴하지 않기 때문이다. */
        JointSolver.solveVelocity(w, dt, () => {
            /* 연립에 안 들어간 접촉은 예전처럼 하나씩 푼다.
             * 이쪽은 solveContact 안에서 마찰까지 같이 처리한다. */
            for (const c of w.apartContacts) solveContact(c, true, dt, w);
            /* 연립으로 푼 접촉만 마찰을 따로 훑는다 (법선은 이미 풀렸다). */
            for (let f = 0; f < 2; f++) for (const c of w.nearContacts) solveFriction(c);
        }, { rounds: w.iterations });
    } else {
        if (sys) JointSolver.warmStart(sys);
        for (let it = 0; it < w.iterations; it++) {
            for (const c of w.contacts) solveContact(c, true, dt, w);
            /* 첫 번째만 넉넉히 돌린다. 그 뒤로는 접촉이 바꿔 놓은 만큼만
             * 손보면 되므로 몇 번이면 끝난다. */
            if (sys) JointSolver.solveAll(w, sys,
                { maxIter: it === 0 ? JointSolver.velIter : JointSolver.velIterMore });
        }
    }

    /* 4) 적분 — 그 직전에 바깥에서 손볼 기회를 준다.
     * 재하판을 봉 축에 붙들거나, 구조물이 통째로 걸어가는 것을 막는 일은
     * **적분 전에** 해야 한다. 적분이 끝난 뒤에 속도를 지워 봐야
     * 그 걸음만큼은 이미 움직인 뒤다. */
    if (w.beforeIntegrate) w.beforeIntegrate(w, dt);

    for (const b of w.bodies) {
        if (b.invMass === 0 || b.sleeping) continue;
        /* 속도 상한 — 안전밸브다.
         * 이 실험에서 초당 몇 미터보다 빨리 움직이는 것은 없다. 무너지는
         * 순간 수십 kg 짜리 판이 1.6 g 젓가락을 덮치면 계산이 잠깐 폭주하는데,
         * 그걸 그대로 두면 젓가락이 500 km 밖으로 날아간다.
         * 여기서 잘라 주면 무너지는 장면이 화면 안에서 끝난다. */
        const sp = V3.len(b.vel);
        if (sp > w.maxSpeed) V3.scale(b.vel, w.maxSpeed / sp);
        const sw = V3.len(b.angVel);
        if (sw > w.maxSpin) V3.scale(b.angVel, w.maxSpin / sw);

        V3.addScaled(b.pos, b.vel, dt);
        b.rot = Quat.integrate(b.rot, b.angVel, dt);
        Body.refreshInertia(b);
    }

    // 5) 파고든 것 밀어내기 / 벌어진 이음 당겨 붙이기 (위치 직접 보정)
    /* 이음을 먼저 당겨 붙이고, **파고든 것을 밀어내는 일을 마지막에** 한다.
     * 순서를 뒤집으면 이음이 마지막에 말을 하면서 접촉이 벌려 놓은 것을
     * 도로 밀어 넣는다. 그러면 재하판이 매 걸음 조금씩 눌려 들어가다
     * 어느 순간 부재 사이로 빠져나간다. */
    /* 파고든 것 밀어내기 / 벌어진 이음 당겨 붙이기.
     * 접촉은 밀어내기만(회전 없이) 한다 — 젓가락은 회전 관성이 워낙 작아서
     * 접촉을 회전까지 포함해 되돌리면 부재가 팽이처럼 돌아 버린다. */
    for (let it = 0; it < w.posIterations; it++) {
        for (const c of w.contacts) pushApart(c, w);
        if (sys && w.jointCorrect > 0) JointSolver.correctAll(w, sys, w.jointCorrect);
    }

    // 6) 끊어질 접합 확인
    let broke = 0;
    for (const j of w.joints) {
        if (!j.broken && j.checkBreak && j.checkBreak(dt)) broke++;
    }
    w.stats.brokenJoints += broke;

    /* 7) 재우기 — **속도가 아니라 실제로 움직였는지**로 본다.
     *
     * 트러스는 이음이 잔뜩 얽혀 있어서, 제자리에 가만히 서 있어도
     * 부재들이 초당 2 라디안씩 떤다 (풀이가 매 걸음 넣었다 뺐다 한다).
     * 속도만 보고 판정하면 이런 구조물은 **영영 못 잔다** — 실제로
     * 1초 동안 위치는 0.01 mm, 자세는 0.8도밖에 안 변하는데도.
     * 그래서 지난번 확인 때와 견주어 **얼마나 옮겨 갔는지**를 본다. */
    let awake = 0;
    for (const b of w.bodies) {
        if (b.invMass === 0) continue;
        if (b.sleeping) continue;
        if (!b._restPos) { b._restPos = V3.copy(b.pos); b._restRot = Quat.copy(b.rot); }

        const moved = V3.dist(b.pos, b._restPos);
        let q = Quat.mul(b.rot, Quat.conj(b._restRot));
        if (q.w < 0) q = { x: -q.x, y: -q.y, z: -q.z, w: -q.w };
        const turned = 2 * Math.atan2(Math.hypot(q.x, q.y, q.z), q.w);

        if (moved < w.sleepMove && turned < w.sleepTurn) {
            b.sleepTimer += dt;
        } else {
            b.sleepTimer = 0;
            b._restPos = V3.copy(b.pos); b._restRot = Quat.copy(b.rot);
        }
    }

    /* 피스로 이어진 덩어리는 **통째로 같이** 잠든다.
     *
     * 하나씩 재우면, 먼저 잠든 부재의 무게가 사라져서 옆 이음이 받던 힘이
     * 같이 사라진다. 그러면 "이 피스가 얼마나 버티고 있나" 가 화면에서
     * 스르르 0 이 된다 — 이 도구가 보여 줘야 할 바로 그 값이. */
    sleepIslands(w);
    for (const b of w.bodies) if (b.invMass > 0 && !b.sleeping) awake++;
    w.stats.awake = awake;
    w.time += dt;
    return broke;
}

/**
 * 지난 프레임에서 쓴 충격량을 이어받는다.
 *
 * 매번 0에서 다시 풀면, 쌓아 놓은 것이 무게를 버틸 만큼의 힘을 찾기 전에
 * 한 스텝이 끝나 버려 스르르 가라앉거나 옆으로 흐른다.
 * 지난 값에서 출발하면 몇 번만 반복해도 제자리를 찾는다.
 */
function warmStart(w, dt) {
    const next = new Map();
    for (const c of w.contacts) {
        const key = c.A.id + ':' + c.B.id;
        const prev = w.cache.get(key);
        if (prev) {
            /* 가장 가까운 지난 접촉점의 값을 물려받는다.
             *
             * **물체에 붙은 좌표로 견준다.** 월드 좌표로 견주면 물체가 움직인
             * 만큼이 그대로 오차가 된다.
             *
             * 그리고 허용 거리는 **부재 굵기보다 훨씬 작아야** 한다.
             * 젓가락 단면이 4 mm 라 네 모서리가 서로 4 mm 안에 있는데,
             * 허용 거리를 4 mm 로 두었더니 **엉뚱한 모서리의 마찰 충격량을
             * 물려받았다.** 그러면 있지도 않은 힘과 회전이 매 걸음 생기고,
             * 구조물이 지그 위를 슬금슬금 걸어다닌다 (6초에 14 cm 씩). */
            let best = null, bestD = 0.004;
            for (const p of prev) {
                const d = V3.dist(p.point, c.point);
                if (d < bestD) { bestD = d; best = p; }
            }
            if (best) {
                c.nImpulse  = best.nImpulse;
                c.t1Impulse = best.t1Impulse;
                c.t2Impulse = best.t2Impulse;
                /* 물려받은 충격량을 먼저 적용해 둔다.
                 * 통합 풀이일 때는 법선 몫을 그쪽이 lam 으로 이어받으므로
                 * 여기서 또 넣으면 두 번 주는 셈이 된다. */
                if (!c.inBlock)
                    pushImpulse(c, c.normal.x, c.normal.y, c.normal.z, c.nImpulse);
                pushImpulse(c, c.t1.x, c.t1.y, c.t1.z, c.t1Impulse);
                pushImpulse(c, c.t2.x, c.t2.y, c.t2.z, c.t2Impulse);
            }
        }
        if (!next.has(key)) next.set(key, []);
        next.get(key).push(c);
    }
    w.cache = next;
}

/**
 * 겹친 만큼 위치를 직접 밀어낸다 — 속도만으로는 다 못 푼다.
 *
 * 기억해 둔 국소 좌표로 지금 얼마나 겹쳤는지만 다시 재고 밀어낸다.
 * 충돌 계산(SAT)을 다시 돌리면 반복 횟수만큼 비용이 곱해져 느려진다.
 */
/**
 * 물체마다 "바닥에서 몇 겹 위에 있나" 를 매긴다.
 *
 * 왜 필요한가 —
 * 재하판(수 kg)이 젓가락(1.9 g) 위에 얹히면, 파고든 것을 밀어낼 때
 * 질량만 보고 나누면 **가벼운 젓가락이 99% 비켜난다.**
 * 그런데 그 젓가락은 아래로 지그까지 받쳐져 있어서 실제로는 못 비킨다.
 * 다음 순간 아래 것들이 도로 밀어 올리고, 판은 또 파고든다 —
 * 매 걸음 조금씩 파고들다 결국 부재를 뚫고 빠져나간다.
 *
 * 그래서 밑에 있는 쪽은 밀어낼 때 **안 비킨다**고 본다.
 *   · 지그·봉 같은 고정된 것이 0겹
 *   · 피스로 이어진 것끼리는 **같은 겹** (한 덩어리니까)
 *   · 무언가를 딛고 있으면 그것보다 한 겹 위
 */
function markLevels(w) {
    for (const b of w.bodies) b.level = (b.invMass === 0) ? 0 : Infinity;
    // 겹 수는 물체 수를 넘을 수 없으니 그만큼만 돌리면 반드시 정해진다
    for (let pass = 0; pass < w.bodies.length + 1; pass++) {
        let changed = false;
        for (const j of w.joints) {
            if (j.broken) continue;
            const lo = Math.min(j.a.level, j.b.level);
            if (j.a.level > lo) { j.a.level = lo; changed = true; }
            if (j.b.level > lo) { j.b.level = lo; changed = true; }
        }
        for (const c of w.contacts) {
            // 아래에 있는 쪽이 받쳐 주는 쪽이다
            const aLower = c.A.pos.y <= c.B.pos.y;
            const low = aLower ? c.A : c.B, high = aLower ? c.B : c.A;
            if (high.level > low.level + 1) { high.level = low.level + 1; changed = true; }
        }
        if (!changed) break;
    }
}

function pushApart(c, w) {
    const { A, B } = c;
    /* 아래에 있는 쪽(받쳐 주는 쪽)은 **아예 안 비킨다** 고 본다.
     * 어중간하게 무겁게만 치면 소용이 없다 — 젓가락의 역질량이 재하판보다
     * 수백 배 커서, 조금 줄여 봐야 여전히 젓가락이 거의 다 비켜난다. */
    let ia = A.invMass, ib = B.invMass;
    if (A.level !== B.level) {
        if (A.level < B.level) ia = 0; else ib = 0;
    }
    const total = ia + ib;
    if (total <= 0) return;

    const pa = Body.toWorld(A, c.localA);
    const pb = Body.toWorld(B, c.localB);
    // 처음 겹친 깊이에서, 그동안 벌어진 만큼을 뺀다
    const pen = c.depth - V3.dot(V3.sub(pb, pa), c.normal) - w.slop;
    if (pen <= 0) return;

    const move = V3.mul(c.normal, (pen * 0.5) / total);
    if (ia > 0) V3.addScaled(A.pos, move, -ia);
    if (ib > 0) V3.addScaled(B.pos, move,  ib);
}

/** 피스로 이어진 덩어리를 찾아, 전부 쉬고 있을 때만 다 같이 재운다 */
/**
 * 피스로 이어진 덩어리는 **깨어날 때도 통째로** 깨어난다.
 *
 * 잘 때 같이 잤으니 깰 때도 같이 깨야 한다 — 는 것보다 더 중요한 이유가 있다.
 * 풀이기는 잠든 부재도 움직일 수 있는 것으로 보고 충격량을 준다.
 * 그런데 적분은 잠든 것을 건너뛰므로 그 몫이 아무 데도 안 간다.
 * 풀이기는 "아직 안 맞았네" 하고 매 걸음 더 세게 밀고, 그렇게 쌓인 힘이
 * 그 부재가 깨어나는 순간 한꺼번에 터진다.
 * (실제로 24개짜리 탑이 0.58초에 초당 3.6 m 로 튀어 올랐다.)
 */
function wakeIslands(w) {
    let changed = true;
    while (changed) {
        changed = false;
        for (const j of w.joints) {
            if (j.broken) continue;
            if (j.a.sleeping && !j.b.sleeping && j.b.invMass > 0) { Body.wake(j.a); changed = true; }
            else if (j.b.sleeping && !j.a.sleeping && j.a.invMass > 0) { Body.wake(j.b); changed = true; }
        }
    }
}

function sleepIslands(w) {
    const seen = new Set();
    for (const b of w.bodies) {
        if (b.invMass === 0 || b.sleeping || seen.has(b)) continue;
        // 이 부재에서 피스를 타고 갈 수 있는 데까지
        const island = [], queue = [b];
        seen.add(b);
        while (queue.length) {
            const cur = queue.pop();
            island.push(cur);
            for (const j of w.joints) {
                if (j.broken) continue;
                const other = j.a === cur ? j.b : (j.b === cur ? j.a : null);
                if (!other || other.invMass === 0 || seen.has(other)) continue;
                seen.add(other); queue.push(other);
            }
        }
        /* 이음이 아직 벌어져 있으면 자리를 잡는 중이다 — 재우지 않는다.
         * 안 그러면 벌어진 채로 굳어 버린다 (0.7 mm 짜리 틈이 그대로 남았다). */
        const tight = w.joints.every(j => j.broken ||
            !(island.includes(j.a) || island.includes(j.b)) ||
            V3.len(V3.sub(Body.toWorld(j.b, j.localB), Body.toWorld(j.a, j.localA))) < w.sleepGap);

        if (tight && island.every(m => m.sleepTimer > w.sleepTime)) {
            for (const m of island) {
                m.sleeping = true;
                m.vel = V3.zero(); m.angVel = V3.zero();
            }
        }
    }
}

/** 고정 시간 간격으로 흘려보낸다 (프레임이 튀어도 물리는 일정하게) */
function advance(w, elapsed, opt = {}) {
    const h = opt.dt || 1 / 300;
    const maxSteps = opt.maxSteps || 40;
    w._acc = (w._acc || 0) + Math.min(elapsed, 0.1);
    let n = 0;
    while (w._acc >= h && n < maxSteps) {
        step(w, h);
        w._acc -= h;
        n++;
    }
    return n;
}

const World = {
    make: makeWorld, addBody, addJoint, ignorePair, removeBody,
    step, advance, findContacts, GRAVITY,
};

if (typeof window !== 'undefined') window.World = World;
if (typeof module !== 'undefined') module.exports = { World };
