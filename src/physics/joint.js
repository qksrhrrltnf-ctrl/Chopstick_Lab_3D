/* =========================================================================
 *  joint.js — 접합 (2 × 12 mm 피스)
 * -------------------------------------------------------------------------
 *  두 젓가락을 겹쳐 놓고 피스를 박은 자리다.
 *
 *  피스 한 개는 **회전이 되는 이음**이다 — 나사 축 둘레로 돌아간다.
 *  두 개를 박으면 돌아가지 못하고 **굳은 이음**이 된다.
 *  이 차이가 구조를 완전히 다르게 만들기 때문에 둘 다 다룬다.
 *
 *  그리고 피스는 **끊어진다.** 목재가 쪼개지거나 피스가 빠지는 힘을 넘으면
 *  그 자리가 풀리고, 구조물은 거기서부터 무너진다.
 *  실제 재하 시험에서 벌어지는 일이 바로 이것이다.
 *
 *  이 파일은 이음 하나가 무엇을 막는지만 정의한다.
 *  실제로 푸는 일은 jointsolver.js 가 **전체를 한꺼번에** 맡는다 —
 *  트러스는 구속이 서로 겹쳐서, 하나씩 풀면 이웃끼리 되돌리기를
 *  반복하다 터지기 때문이다.
 * ======================================================================= */

/**
 * @param {object} A,B    이어 붙일 두 강체
 * @param {object} worldPoint  피스를 박은 자리 (월드 좌표)
 * @param {object} opt
 *   screws     1 | 2       피스 개수 (1 = 회전 허용, 2 = 굳음)
 *   axis       {x,y,z}     피스가 뚫고 지나가는 방향 (회전 허용 축)
 *   breakForce N           이 힘을 넘으면 끊어진다
 *   breakTorque N·m        이 모멘트를 넘으면 끊어진다 (굳은 이음일 때)
 */
function makeJoint(A, B, worldPoint, opt = {}) {
    const screws = opt.screws === 2 ? 2 : 1;
    const axis   = V3.unit(opt.axis || { x: 0, y: 1, z: 0 });

    const j = {
        kind: 'screw',
        a: A, b: B,
        screws,
        localA: Body.toLocal(A, worldPoint),
        localB: Body.toLocal(B, worldPoint),
        // 피스 축을 각 물체의 국소 좌표로 (물체가 돌아가도 축이 따라간다)
        axisA: Quat.rotateInv(A.rot, axis),
        axisB: Quat.rotateInv(B.rot, axis),
        // 박은 순간의 두 물체 사이 각도 — 굳은 이음은 이 각도를 지켜야 한다
        relRot: Quat.mul(Quat.conj(A.rot), B.rot),

        breakForce : opt.breakForce  !== undefined ? opt.breakForce  : 150,   // N
        breakTorque: opt.breakTorque !== undefined ? opt.breakTorque : 0.35,  // N·m

        broken: false,
        // 이번 걸음에 이 이음이 받은 힘 (화면에 색으로 보여 준다)
        force : 0,
        torque: 0,

        /* 행마다 쌓인 충격량 배수. 걸음을 넘어 이어진다 —
         * 구조물이 가만히 있으면 필요한 힘도 거의 그대로라서,
         * 지난 답에서 출발하면 반복이 몇 번 만에 끝난다. */
        lam: null,

        active: true,
        n: 0, rows: null, resp: null, gamma: null, diag: null,
    };

    j.prepare    = (dt) => prepareJoint(j, dt);
    j.checkBreak = (dt) => checkBreak(j, dt);
    return j;
}

/* =====================================================================
 *  구속의 행 —
 *    lin  : 이음매에 방향 d 로 충격량을 주고, 그 방향 상대속도를 잰다
 *    !lin : 방향 d 로 각충격량을 주고, 그 방향 상대 회전속도를 잰다
 *
 *  피스 한 개면 위치 3 + 각도 2 = 5행 (나사 축 둘레는 자유),
 *  두 개면 위치 3 + 각도 3 = 6행 (아예 못 돈다).
 * =================================================================== */

/** 단위 충격량 하나가 두 물체에 만드는 속도 변화 */
function responseOf(j, row) {
    const A = j.a, B = j.b;
    if (row.lin) {
        const d = row.d;
        return {
            dvA: A.invMass > 0 ? V3.mul(d, -A.invMass) : V3.zero(),
            dwA: A.invMass > 0 ? Mat3.mulVec(A.invInertiaWorld, V3.cross(j.ra, V3.neg(d))) : V3.zero(),
            dvB: B.invMass > 0 ? V3.mul(d,  B.invMass) : V3.zero(),
            dwB: B.invMass > 0 ? Mat3.mulVec(B.invInertiaWorld, V3.cross(j.rb, d)) : V3.zero(),
        };
    }
    return {
        dvA: V3.zero(),
        dwA: A.invMass > 0 ? Mat3.mulVec(A.invInertiaWorld, V3.neg(row.d)) : V3.zero(),
        dvB: V3.zero(),
        dwB: B.invMass > 0 ? Mat3.mulVec(B.invInertiaWorld, row.d) : V3.zero(),
    };
}

/** 어떤 응답이 이 행의 측정값을 얼마나 바꾸는가 (유효질량 행렬의 한 칸) */
function measure(j, row, r) {
    if (row.lin) {
        const vA = V3.add(r.dvA, V3.cross(r.dwA, j.ra));
        const vB = V3.add(r.dvB, V3.cross(r.dwB, j.rb));
        return V3.dot(V3.sub(vB, vA), row.d);
    }
    return V3.dot(V3.sub(r.dwB, r.dwA), row.d);
}

/* ---------- 걸음마다 한 번 ---------- */

function prepareJoint(j, dt) {
    if (j.broken) return;
    const A = j.a, B = j.b;

    /* 양쪽이 다 잠들어 있으면 이번 걸음은 건너뛴다.
     * 다만 **받고 있던 힘은 그대로 둔다.** 다시 계산하면 0 이 나오는데
     * (잠든 물체엔 중력도 안 걸리니까), 그러면 "이 피스가 얼마나 버티고
     * 있나" 가 화면에서 사라진다. 그게 이 도구의 핵심이다. */
    j.active = (A.invMass > 0 && !A.sleeping) || (B.invMass > 0 && !B.sleeping);
    if (!j.active) return;


    j.ra = V3.sub(Body.toWorld(A, j.localA), A.pos);
    j.rb = V3.sub(Body.toWorld(B, j.localB), B.pos);

    // 회전을 막을 축
    let lock;
    if (j.screws === 2) {
        lock = [{x:1,y:0,z:0}, {x:0,y:1,z:0}, {x:0,y:0,z:1}];
    } else {
        // 피스 한 개 — 나사 축 둘레만 자유롭다
        const axis = V3.unit(V3.add(Quat.rotate(A.rot, j.axisA),
                                    Quat.rotate(B.rot, j.axisB)));
        const p1 = V3.anyPerp(axis);
        lock = [p1, V3.unit(V3.cross(axis, p1))];
        j.axisW = axis;
    }
    j.lock = lock;

    j.rows = [
        { lin: true, d: {x:1,y:0,z:0} },
        { lin: true, d: {x:0,y:1,z:0} },
        { lin: true, d: {x:0,y:0,z:1} },
        ...lock.map(d => ({ lin: false, d })),
    ];
    const n = j.n = j.rows.length;
    j.resp = j.rows.map(r => responseOf(j, r));

    /* 정규화 세기. **행마다 제 대각선 기준**으로 잡는다 —
     * 위치 행과 각도 행은 단위가 달라 값이 수십만 배 차이 나서,
     * 하나의 기준으로 묶으면 위치 구속이 통째로 물러 버린다. */
    j.gamma = new Array(n);
    j.diag  = new Array(n);
    for (let i = 0; i < n; i++) {
        const kii = Math.abs(measure(j, j.rows[i], j.resp[i]));
        /* **피스 개수에 따라 무름이 다르다.**
         *
         * 두 개를 박아 굳힌 이음은 거의 안 늘어난다 — 그래서 아주 작게 준다.
         * 이게 커지면 하중이 피스까지 전달되지 않는다 (66 kg 을 얹어도
         * 2 N 밖에 안 받는 것으로 나온다).
         *
         * 한 개짜리 이음은 실제로도 헐겁다 — 나사 하나로 물려 있으니
         * 구멍 유격만큼 논다. 계산에서도 너무 뻣뻣하게 잡으면,
         * 고리가 닫힌 구조에서 겹친 구속끼리 표류하다 터진다
         * (가새 넣은 트러스가 3.7 mm 에서 버티다가 60 mm 로 주저앉았다). */
        j.gamma[i] = kii * (j.screws === 2 ? Joint.cfmTight : Joint.cfm);
        // 전처리용 대각선. 위치 행과 각도 행은 값이 1억 배까지 차이 나서
        // 이걸로 눈금을 맞춰 주지 않으면 반복 풀이가 수렴하지 못한다.
        j.diag[i] = kii + j.gamma[i];
    }

    if (!j.lam || j.lam.length !== n) j.lam = new Array(n).fill(0);
}

/** 두 물체 사이 각도 오차를 회전벡터로 (월드) */
function angleError(j) {
    const A = j.a, B = j.b;
    if (j.screws === 2) {
        // 박은 순간의 각도로 되돌린다
        let q = Quat.mul(B.rot, Quat.conj(Quat.mul(A.rot, j.relRot)));
        if (q.w < 0) q = { x: -q.x, y: -q.y, z: -q.z, w: -q.w };
        const s = Math.hypot(q.x, q.y, q.z);
        if (s < 1e-12) return V3.zero();
        const ang = 2 * Math.atan2(s, q.w);
        return { x: q.x/s*ang, y: q.y/s*ang, z: q.z/s*ang };
    }
    // 피스 한 개 — 나사 축만 나란하면 된다 (그 둘레 회전은 자유)
    const c = V3.cross(Quat.rotate(B.rot, j.axisB), Quat.rotate(A.rot, j.axisA));
    const s = V3.len(c);
    if (s < 1e-12) return V3.zero();
    return V3.mul(c, Math.asin(Math.min(1, s)) / s);
}

/* ---------- 끊어짐 ---------- */

/** 이번 걸음에 받은 힘이 한계를 넘었으면 끊는다 */
function checkBreak(j, dt) {
    if (j.broken || !j.lam || !j.active) return false;
    let P = V3.zero(), Pa = V3.zero();
    for (let i = 0; i < j.n; i++) {
        const r = j.rows[i];
        V3.addScaled(r.lin ? P : Pa, r.d, j.lam[i]);
    }
    j.force  = V3.len(P)  / dt;     // 충격량 → 힘
    j.torque = V3.len(Pa) / dt;     // 각충격량 → 모멘트

    if (j.force > j.breakForce || (j.screws === 2 && j.torque > j.breakTorque)) {
        j.broken = true;
        j.lam.fill(0);
        Body.wake(j.a); Body.wake(j.b);
        return true;
    }
    return false;
}

/**
 * 이 이음이 그 물체에 주고 있는 힘 (N).
 * 좌굴을 보려면 "이 부재가 양 끝에서 얼마나 눌리고 있나" 를 알아야 한다.
 */
function forceOn(j, body, dt) {
    if (j.broken || !j.lam || !j.rows) return V3.zero();
    const P = V3.zero();
    for (let i = 0; i < j.n; i++) {
        const r = j.rows[i];
        if (r.lin) V3.addScaled(P, r.d, j.lam[i]);
    }
    // 충격량은 b 에 +, a 에 − 로 준다
    const sign = (body === j.b) ? 1 : (body === j.a ? -1 : 0);
    return V3.mul(P, sign / dt);
}

/** 이 이음이 그 물체의 어디에 박혀 있나 (그 물체의 국소 좌표) */
function anchorOn(j, body) {
    if (body === j.a) return j.localA;
    if (body === j.b) return j.localB;
    return null;
}

const Joint = {
    make: makeJoint,
    forceOn, anchorOn,
    angleError,

    /* 정규화 세기.
     *
     * 트러스는 삼각형을 겹쳐 만들어서 구속이 서로 겹친다. 겹친 구속은
     * "서로 반대로 세게 밀면서 균형만 맞추는" 답도 정답으로 받아들이고,
     * 그대로 두면 그 힘이 걸음마다 커져 어느 순간 구조물이 터진다.
     * 이 값이 답 중에서 **힘을 가장 적게 쓰는 것**을 고르게 한다.
     *
     * **아주 작아야 한다.** 이음과 접촉을 한꺼번에 풀 때는 이음이 큰
     * 충격량을 내야 하는데, 이 값이 크면 그걸 눌러 버린다.
     * 0.02 로 뒀더니 3 kg 재하에서 피스가 4 N 밖에 못 받고 재하판이
     * 그대로 가라앉았다. 2e-6 으로 낮추니 66 kg 까지 제대로 전달된다. */
    cfm: 0.005,

    /* 피스 두 개로 굳힌 이음의 무름. 아주 작아야 하중이 제대로 전달된다. */
    cfmTight: 2e-6,

    /* 접촉을 이음과 함께 풀 때 접촉 쪽 정규화 세기 */
    contactCfm: 1e-4,
};

if (typeof window !== 'undefined') window.Joint = Joint;
if (typeof module !== 'undefined') module.exports = { Joint };
