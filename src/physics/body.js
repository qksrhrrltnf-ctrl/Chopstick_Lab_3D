/* =========================================================================
 *  body.js — 강체 (rigid body)
 * -------------------------------------------------------------------------
 *  젓가락 한 개, 재하판, 추 하나가 각각 강체다.
 *  모양은 전부 직육면체(박스)로 다룬다 — 젓가락 단면이 사각이라 잘 맞고,
 *  충돌 계산이 단순해진다.
 *
 *  단위는 SI. 길이 m, 질량 kg.
 *    젓가락 200mm × 4×4mm, 밀도 500kg/m³  →  약 1.6 g
 * ======================================================================= */

let _nextBodyId = 1;

/**
 * @param {object} o
 *   half     {x,y,z}  박스 반크기 (m)
 *   pos      {x,y,z}  질량중심 위치 (m)
 *   rot      Quat     회전
 *   density  number   kg/m³  (mass 를 직접 주면 무시)
 *   mass     number   kg     (0 이면 고정 — 바닥·지그)
 *   static   boolean  true 면 절대 움직이지 않는다
 */
function makeBody(o = {}) {
    const half = o.half || { x: 0.002, y: 0.002, z: 0.1 };
    const isStatic = !!o.static;

    // 질량과 관성
    const vol = 8 * half.x * half.y * half.z;
    let mass = isStatic ? 0
             : (o.mass !== undefined ? o.mass : (o.density !== undefined ? o.density : 500) * vol);
    if (!(mass > 0)) mass = 0;

    const invMass = mass > 0 ? 1 / mass : 0;
    // 직육면체 관성 모멘트  I = m/12 * (b² + c²)
    let invInertia = { x: 0, y: 0, z: 0 };
    if (mass > 0) {
        const w = 2*half.x, h = 2*half.y, d = 2*half.z;
        const ix = mass / 12 * (h*h + d*d);
        const iy = mass / 12 * (w*w + d*d);
        const iz = mass / 12 * (w*w + h*h);
        invInertia = { x: 1/ix, y: 1/iy, z: 1/iz };
    }

    return {
        id      : _nextBodyId++,
        tag     : o.tag || 'body',      // 'stick' | 'plate' | 'weight' | 'ground'
        half,
        pos     : o.pos ? V3.copy(o.pos) : V3.zero(),
        rot     : o.rot ? Quat.copy(o.rot) : Quat.identity(),
        vel     : V3.zero(),
        angVel  : V3.zero(),

        mass, invMass,
        invInertiaLocal: invInertia,
        invInertiaWorld: Mat3.identity(),

        isStatic,
        /* 바닥 노릇을 하는 판인가.
         * 그렇다면 충돌을 평면으로 직접 재서 **언제나 위로만** 밀어낸다.
         * 일반 상자 충돌은 가장 짧게 빠져나가는 방향을 고르는데,
         * 깊이 파묻힌 부재에게는 그 방향이 아래쪽이라 밑으로 뱉어 낸다. */
        floor: !!o.floor,
        restitution: o.restitution !== undefined ? o.restitution : 0.02,
        friction   : o.friction    !== undefined ? o.friction    : 0.55,

        // 잠들기 — 멈춘 물체는 계산에서 빼 흔들림과 부하를 줄인다
        sleeping   : false,
        sleepTimer : 0,

        // 바깥에서 붙이는 정보 (젓가락 번호 등)
        user: o.user || null,
    };
}

/** 회전이 바뀌었으면 월드 관성 역텐서를 다시 만든다 */
function refreshInertia(b) {
    if (b.invMass === 0) { b.invInertiaWorld = [0,0,0, 0,0,0, 0,0,0]; return; }
    const R = Quat.toMat3(b.rot);
    b.invInertiaWorld = Mat3.rotateInertia(R, b.invInertiaLocal);
}

/** 국소 좌표 → 월드 */
function toWorld(b, local) {
    return V3.add(b.pos, Quat.rotate(b.rot, local));
}
/** 월드 → 국소 */
function toLocal(b, world) {
    return Quat.rotateInv(b.rot, V3.sub(world, b.pos));
}

/** 물체 위 한 점(월드)의 속도 */
function pointVelocity(b, worldPoint) {
    const r = V3.sub(worldPoint, b.pos);
    return V3.add(b.vel, V3.cross(b.angVel, r));
}

/** 한 점에 충격량을 준다 */
function applyImpulse(b, impulse, worldPoint) {
    if (b.invMass === 0) return;
    V3.addScaled(b.vel, impulse, b.invMass);
    const r = V3.sub(worldPoint, b.pos);
    const dw = Mat3.mulVec(b.invInertiaWorld, V3.cross(r, impulse));
    b.angVel.x += dw.x; b.angVel.y += dw.y; b.angVel.z += dw.z;
}

/** 박스의 8 꼭짓점 (월드) */
function boxCorners(b) {
    const h = b.half;
    const out = [];
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1]) {
        out.push(toWorld(b, { x: h.x*sx, y: h.y*sy, z: h.z*sz }));
    }
    return out;
}

/** 축 정렬 경계상자 (넓은 단계 충돌 걸러내기) */
function aabb(b, margin = 0) {
    const R = Quat.toMat3(b.rot);
    const ex = Math.abs(R[0])*b.half.x + Math.abs(R[3])*b.half.y + Math.abs(R[6])*b.half.z;
    const ey = Math.abs(R[1])*b.half.x + Math.abs(R[4])*b.half.y + Math.abs(R[7])*b.half.z;
    const ez = Math.abs(R[2])*b.half.x + Math.abs(R[5])*b.half.y + Math.abs(R[8])*b.half.z;
    return {
        min: { x: b.pos.x-ex-margin, y: b.pos.y-ey-margin, z: b.pos.z-ez-margin },
        max: { x: b.pos.x+ex+margin, y: b.pos.y+ey+margin, z: b.pos.z+ez+margin },
    };
}

function aabbOverlap(a, b) {
    return a.min.x <= b.max.x && a.max.x >= b.min.x
        && a.min.y <= b.max.y && a.max.y >= b.min.y
        && a.min.z <= b.max.z && a.max.z >= b.min.z;
}

function wake(b) { b.sleeping = false; b.sleepTimer = 0; }

const Body = {
    make: makeBody, refreshInertia, toWorld, toLocal,
    pointVelocity, applyImpulse, boxCorners, aabb, aabbOverlap, wake,
    resetIds() { _nextBodyId = 1; },
};

if (typeof window !== 'undefined') window.Body = Body;
if (typeof module !== 'undefined') module.exports = { Body };
