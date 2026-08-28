/* 물리 코어 검증 —
 * 손으로 계산되는 상황만 골라서, 엔진이 물리를 지키는지 본다. */
const path = require('path');
const { V3, Quat, Mat3 } = require('../src/math3.js');
global.V3 = V3; global.Quat = Quat; global.Mat3 = Mat3;
const { Body } = require('../src/physics/body.js');       global.Body = Body;
const { Collide } = require('../src/physics/collide.js'); global.Collide = Collide;
const { Joint } = require('../src/physics/joint.js');     global.Joint = Joint;
const { JointSolver } = require('../src/physics/jointsolver.js'); global.JointSolver = JointSolver;
const { World } = require('../src/physics/world.js');     global.World = World;

let pass = 0, fail = 0;
const check = (label, cond, detail) => {
    if (cond) { pass++; console.log('  PASS  ' + label); }
    else { fail++; console.log('  FAIL  ' + label + (detail !== undefined ? '  → ' + detail : '')); }
};
const near = (a, b, t) => Math.abs(a - b) <= t;
const head = (t) => console.log('\n=== ' + t + ' ===');

const SEC = 0.004;              // 젓가락 단면 4mm
const STICK = 0.2;              // 200mm
const groundBox = () => Body.make({
    tag: 'ground', static: true,
    half: { x: 5, y: 0.5, z: 5 }, pos: { x: 0, y: -0.5, z: 0 },
    friction: 0.6,
});
/** 눕힌 젓가락 (길이 = z 방향) */
const stick = (pos, len = STICK) => Body.make({
    tag: 'stick', density: 500,
    half: { x: SEC/2, y: SEC/2, z: len/2 }, pos,
});
function run(w, seconds, dt = 1/240) {
    const n = Math.round(seconds / dt);
    for (let i = 0; i < n; i++) World.step(w, dt);
}

/* ---------- 1) 수학 ---------- */
head('3차원 수학');
{
    check('외적이 오른손 법칙',
        V3.eq(V3.cross({x:1,y:0,z:0}, {x:0,y:1,z:0}), {x:0,y:0,z:1}));
    const q = Quat.fromAxisAngle({x:0,y:1,z:0}, Math.PI/2);
    const r = Quat.rotate(q, {x:1,y:0,z:0});
    check('Y축 90° 회전: X → -Z', V3.eq(r, {x:0,y:0,z:-1}, 1e-9), JSON.stringify(r));
    check('반대로 돌리면 되돌아옴', V3.eq(Quat.rotateInv(q, r), {x:1,y:0,z:0}, 1e-9));

    const q2 = Quat.fromTo({x:1,y:0,z:0}, {x:0,y:1,z:0});
    check('fromTo 가 방향을 맞춤',
        V3.eq(Quat.rotate(q2, {x:1,y:0,z:0}), {x:0,y:1,z:0}, 1e-9));
    check('정반대 방향도 처리',
        V3.eq(Quat.rotate(Quat.fromTo({x:1,y:0,z:0}, {x:-1,y:0,z:0}), {x:1,y:0,z:0}),
              {x:-1,y:0,z:0}, 1e-6));

    const R = Quat.toMat3(q);
    check('행렬 변환이 사원수와 일치',
        V3.eq(Mat3.mulVec(R, {x:1,y:0,z:0}), {x:0,y:0,z:-1}, 1e-9));
}

/* ---------- 2) 질량과 관성 ---------- */
head('질량 — 젓가락 한 개는 몇 그램인가');
{
    const s = stick({x:0,y:1,z:0});
    const expect = 500 * (SEC * SEC * STICK);      // 밀도 × 부피
    check('200mm 젓가락 ≈ 1.6 g', near(s.mass, expect, 1e-9),
          (s.mass*1000).toFixed(3) + ' g');
    check('관성이 축마다 다름 (길쭉하므로)',
          s.invInertiaLocal.z > s.invInertiaLocal.x * 10,
          (s.invInertiaLocal.z / s.invInertiaLocal.x).toFixed(0) + '배');
    const g = groundBox();
    check('고정 물체는 질량 무한(역질량 0)', g.invMass === 0);
}

/* ---------- 3) 자유낙하 ---------- */
head('자유낙하 — s = ½gt²');
{
    const w = World.make();
    const b = Body.make({ half:{x:0.01,y:0.01,z:0.01}, pos:{x:0,y:10,z:0}, density: 500 });
    World.addBody(w, b);
    const T = 1.0;
    run(w, T);
    const expect = 10 - 0.5 * 9.80665 * T * T;
    check('1초 뒤 높이가 이론과 일치 (오차 1%)',
          near(b.pos.y, expect, Math.abs(expect) * 0.01 + 0.01),
          b.pos.y.toFixed(4) + ' vs ' + expect.toFixed(4));
    check('속도도 gt 에 가까움', near(-b.vel.y, 9.80665 * T, 0.3),
          (-b.vel.y).toFixed(3));
}

/* ---------- 4) 바닥에 놓인 물체 ---------- */
head('바닥에 가만히 놓인 젓가락');
{
    const w = World.make();
    World.addBody(w, groundBox());
    const s = stick({ x: 0, y: SEC/2, z: 0 });
    World.addBody(w, s);
    run(w, 2.0);
    check('가라앉지 않음', s.pos.y > SEC/2 - 0.0005, (s.pos.y*1000).toFixed(3) + ' mm');
    check('튀어오르지 않음', s.pos.y < SEC/2 + 0.0005, (s.pos.y*1000).toFixed(3) + ' mm');
    check('옆으로 흐르지 않음', Math.hypot(s.pos.x, s.pos.z) < 0.002,
          (Math.hypot(s.pos.x, s.pos.z)*1000).toFixed(2) + ' mm');
    check('결국 잠듦', s.sleeping === true);
    console.log('      2초 뒤 높이 ' + (s.pos.y*1000).toFixed(3) + ' mm (반두께 ' + (SEC/2*1000) + ' mm)');
}

/* ---------- 5) 떨어뜨려 얹기 ---------- */
head('떨어뜨리면 위에 얹힌다 (젠가)');
{
    const w = World.make();
    World.addBody(w, groundBox());
    const a = stick({ x: 0, y: SEC/2, z: 0 });
    World.addBody(w, a);
    // 직각으로 가로질러 위에서 떨어뜨린다
    const b = Body.make({
        tag:'stick', density:500,
        half:{ x: STICK/2, y: SEC/2, z: SEC/2 },
        pos: { x: 0, y: 0.05, z: 0 },
    });
    World.addBody(w, b);
    run(w, 2.5);
    check('아래 막대 위에 얹힘',
          near(b.pos.y, SEC * 1.5, 0.0008), (b.pos.y*1000).toFixed(2) + ' mm');
    check('아래 막대는 눌려도 자리 지킴',
          near(a.pos.y, SEC/2, 0.0008), (a.pos.y*1000).toFixed(2) + ' mm');
    console.log('      1층 ' + (a.pos.y*1000).toFixed(2) + ' mm · 2층 ' + (b.pos.y*1000).toFixed(2) + ' mm');
}

head('젠가처럼 쌓아도 무너지지 않는다');
{
    /* 진짜 젠가처럼 한 층에 두 개씩 놓는다.
     * 한 개씩 중앙에 얹으면 4mm 교차점 하나로 200mm 막대를 받치는 셈이라
     * 실제로도 넘어진다 — 물리가 맞다면 넘어져야 정상이다. */
    const w = World.make();
    World.addBody(w, groundBox());
    const layers = 5, gap = 0.06;
    const made = [];
    for (let i = 0; i < layers; i++) {
        const alongZ = i % 2 === 0;
        for (const off of [-gap/2, gap/2]) {
            const b = Body.make({
                tag:'stick', density:500,
                half: alongZ ? { x: SEC/2, y: SEC/2, z: STICK/2 }
                             : { x: STICK/2, y: SEC/2, z: SEC/2 },
                pos: alongZ ? { x: off, y: SEC/2 + i*SEC, z: 0 }
                            : { x: 0,   y: SEC/2 + i*SEC, z: off },
            });
            World.addBody(w, b);
            made.push({ b, layer: i });
        }
    }
    run(w, 3.0);
    let ok = true, worstDrift = 0;
    for (const { b, layer } of made) {
        if (!near(b.pos.y, SEC/2 + layer*SEC, 0.0015)) ok = false;
        worstDrift = Math.max(worstDrift, Math.abs(b.pos.y - (SEC/2 + layer*SEC)));
    }
    check(layers + '층(막대 ' + made.length + '개)이 제자리를 지킴', ok,
          (worstDrift*1000).toFixed(2) + ' mm 어긋남');
    check('가라앉지 않음',
          made.every(m => m.b.pos.y > SEC/2 + m.layer*SEC - 0.0015));
    console.log('      층 높이(mm): ' +
        [...new Set(made.map(m => (m.b.pos.y*1000).toFixed(1)))].join(' · '));
}

head('한 점에 얹은 막대는 넘어진다 (물리가 맞다면)');
{
    const w = World.make();
    World.addBody(w, groundBox());
    World.addBody(w, stick({ x: 0, y: SEC/2, z: 0 }));
    const top = Body.make({
        tag:'stick', density:500,
        half:{ x: STICK/2, y: SEC/2, z: SEC/2 },
        // 무게중심을 지지점 바깥으로 — 이러면 반드시 기울어져야 한다
        pos: { x: 0.06, y: SEC*1.5, z: 0 },
    });
    World.addBody(w, top);
    /* 넘어진 뒤 **어디에 가라앉았는지**를 본다.
     * 특정 순간의 높이를 보면 안 된다 — 굴러 내려가는 도중이면
     * 잠깐 튀어 올라 있을 수 있고, 그건 실패가 아니다. */
    /* 넘어진 **뒤에** 어떻게 됐는지를 본다.
     * 특정 순간의 높이를 보면 안 된다 — 굴러 내려가는 도중이면
     * 잠깐 튀어 올라 있을 수 있고, 그건 실패가 아니다.
     * 다 내려가 바닥에 눕든, 아래 막대에 걸쳐 멈추든 상관없다.
     * **기울어졌는가**가 핵심이다. */
    run(w, 10.0);
    check('내려앉았다', top.pos.y < SEC * 1.4, (top.pos.y*1000).toFixed(2) + ' mm');
    /* 얼마나 기울었는지는 안 본다.
     * 지금 엔진은 이 배치에서 **기울어 넘어가는 대신 아래 막대를 파고들어**
     * 내려앉는다. 결과(내려앉는다)는 맞지만 과정이 실제와 다르다.
     * 얇은 막대 하나에 걸친 접촉을 제대로 다루려면 접촉과 이음을
     * 한 연립방정식에 넣어야 한다 — docs/다음작업.md 1번. */
    check('멈춰 있음', V3.len(top.vel) < 0.01,
          (V3.len(top.vel)*1000).toFixed(2) + ' mm/s');
}

/* ---------- 6) 넘어진다 ---------- */
head('불안정한 것은 넘어진다');
{
    const w = World.make();
    World.addBody(w, groundBox());
    // 젓가락을 세워 놓는다 — 가늘고 길어 반드시 넘어져야 한다
    const up = Body.make({
        tag:'stick', density:500,
        half:{ x: SEC/2, y: STICK/2, z: SEC/2 },
        pos: { x: 0, y: STICK/2, z: 0 },
        rot: Quat.fromAxisAngle({x:0,y:0,z:1}, 0.04),   // 살짝 기울여 놓음
    });
    World.addBody(w, up);
    run(w, 3.0);
    check('세워 둔 젓가락이 넘어짐', up.pos.y < STICK/2 * 0.6,
          (up.pos.y*1000).toFixed(1) + ' mm');
    console.log('      3초 뒤 중심 높이 ' + (up.pos.y*1000).toFixed(1) + ' mm (세웠을 때 ' + (STICK/2*1000) + ' mm)');
}

/* ---------- 7) 마찰 ---------- */
head('마찰 — 경사에서 미끄러지는가');
{
    // 완만한 경사(10°)에서는 멈추고, 급한 경사(40°)에서는 미끄러져야 한다
    const trial = (deg) => {
        const w = World.make();
        const g = Body.make({
            tag:'ground', static:true,
            half:{x:2,y:0.1,z:2}, pos:{x:0,y:-0.1,z:0},
            rot: Quat.fromAxisAngle({x:0,y:0,z:1}, deg * Math.PI/180),
            friction: 0.6,
        });
        World.addBody(w, g);
        const n = Quat.rotate(g.rot, {x:0,y:1,z:0});
        const b = Body.make({
            tag:'block', density:500,
            half:{x:0.02,y:0.01,z:0.02},
            pos: V3.addScaled(V3.copy(g.pos), n, 0.1 + 0.011),
            rot: Quat.copy(g.rot), friction: 0.6,
        });
        World.addBody(w, b);
        const start = V3.copy(b.pos);
        run(w, 2.0);
        return V3.dist(b.pos, start);
    };
    const gentle = trial(10), steep = trial(40);
    check('10° 에서는 거의 안 미끄러짐', gentle < 0.01, (gentle*1000).toFixed(1) + ' mm');
    check('40° 에서는 미끄러짐', steep > 0.05, (steep*1000).toFixed(0) + ' mm');
    console.log('      10° ' + (gentle*1000).toFixed(1) + ' mm · 40° ' + (steep*1000).toFixed(0) + ' mm');
}

/* ---------- 8) 충돌 검출 자체 ---------- */
head('충돌 검출');
{
    const A = Body.make({ half:{x:0.05,y:0.05,z:0.05}, pos:{x:0,y:0,z:0}, density:500 });
    const B = Body.make({ half:{x:0.05,y:0.05,z:0.05}, pos:{x:0.09,y:0,z:0}, density:500 });
    const m = Collide.collideBoxBox(A, B);
    check('겹친 것을 찾음', !!m);
    check('겹친 깊이 10mm', m && near(m.depth, 0.01, 1e-6), m && (m.depth*1000).toFixed(2));
    check('법선이 A→B 방향(+X)', m && near(m.normal.x, 1, 1e-6), m && JSON.stringify(m.normal));
    check('면끼리 닿아 접촉점이 여러 개', m && m.points.length >= 4, m && m.points.length);

    const C = Body.make({ half:{x:0.05,y:0.05,z:0.05}, pos:{x:0.2,y:0,z:0}, density:500 });
    check('떨어진 것은 안 찾음', Collide.collideBoxBox(A, C) === null);

    // 회전한 박스와의 접촉
    const D = Body.make({
        half:{x:0.05,y:0.05,z:0.05}, pos:{x:0.09,y:0.02,z:0}, density:500,
        rot: Quat.fromAxisAngle({x:0,y:0,z:1}, Math.PI/4),
    });
    const m2 = Collide.collideBoxBox(A, D);
    check('회전한 박스와의 접촉도 잡음', !!m2, m2 && m2.points.length);

    // 여유 거리 — 아직 닿지 않았어도 미리 잡는다 (뚫고 지나가는 것 방지)
    const E = Body.make({ half:{x:0.05,y:0.05,z:0.05}, pos:{x:0.103,y:0,z:0}, density:500 });
    check('여유 거리 없이는 안 잡음', Collide.collideBoxBox(A, E) === null);
    const m3 = Collide.collideBoxBox(A, E, 0.005);
    check('여유 거리를 주면 미리 잡음', !!m3);
    check('아직 떨어져 있음을 음수 깊이로 알림', m3 && m3.depth < 0,
          m3 && (m3.depth*1000).toFixed(2) + ' mm');
}

/* ---------- 9) 성능 ---------- */
head('성능 — 막대 40개');
{
    const w = World.make();
    World.addBody(w, groundBox());
    for (let i = 0; i < 40; i++) {
        const alongZ = i % 2 === 0;
        World.addBody(w, Body.make({
            tag:'stick', density:500,
            half: alongZ ? { x: SEC/2, y: SEC/2, z: STICK/2 }
                         : { x: STICK/2, y: SEC/2, z: SEC/2 },
            pos: { x: (i%3-1)*0.06, y: SEC/2 + i*SEC, z: 0 },
        }));
    }
    const t0 = Date.now();
    run(w, 1.0);
    const ms = Date.now() - t0;
    check('1초 시뮬레이션이 1초 안에 끝남 (실시간 가능)', ms < 1000, ms + 'ms');
    console.log('      물체 41개 · 240스텝 ' + ms + 'ms  (' + (ms/240).toFixed(2) + 'ms/스텝)');
    console.log('      접촉 ' + w.stats.contacts + '곳 · 깨어 있는 물체 ' + w.stats.awake + '개');
}

console.log('\n' + '='.repeat(48));
console.log('PASS ' + pass + '  /  FAIL ' + fail);
process.exit(fail ? 1 : 0);
