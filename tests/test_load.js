/* 재하 시험 —
 * 실제로 하는 일 그대로: 지그에 세운 탑 위에 판을 깔고 추를 쌓는다.
 * 여기서 확인할 것은 "몇 kg 을 버티나" 가 아니라
 * **엔진이 무거운 하중 아래에서 흔들리지 않고 도는가** 이다. */
const { V3, Quat, Mat3 } = require('../src/math3.js');
global.V3 = V3; global.Quat = Quat; global.Mat3 = Mat3;
const { Body } = require('../src/physics/body.js');       global.Body = Body;
const { Collide } = require('../src/physics/collide.js'); global.Collide = Collide;
const { World } = require('../src/physics/world.js');     global.World = World;
const { Joint } = require('../src/physics/joint.js');     global.Joint = Joint;
const { JointSolver } = require('../src/physics/jointsolver.js'); global.JointSolver = JointSolver;
const { cpuScale } = require('./_cpu.js');

let pass = 0, fail = 0;
const check = (label, cond, detail) => {
    if (cond) { pass++; console.log('  PASS  ' + label); }
    else { fail++; console.log('  FAIL  ' + label + (detail !== undefined ? '  → ' + detail : '')); }
};
const head = (t) => console.log('\n=== ' + t + ' ===');

const SEC = 0.004;            // 젓가락 단면 4 × 4 mm
const H   = 0.15;             // 탑 높이 150 mm
const S   = 0.09;             // 한 변 90 mm
const PLATE_T = 0.004;        // MDF 4t
const PLATE_W = 0.20;         // 재하판 200 × 200 mm

/**
 * 네 기둥 + 옆면 가새로 세운 탑.
 * 실제 학생 작품처럼 피스 하나로만 이어 붙인다(=이음마다 돌아간다).
 * 그래도 가새 덕분에 삼각형이 되어 선다.
 */
function tower(world) {
    const sticks = [], joints = [];
    const mk = (pos, half, rot, isStatic) => {
        const b = Body.make({ tag: isStatic ? 'jig' : 'stick', density: 500,
                              half, pos, rot, static: !!isStatic, friction: 0.6 });
        World.addBody(world, b); if (!isStatic) sticks.push(b); return b;
    };
    const J = (a, b, p, ax) => {
        const j = World.addJoint(world, Joint.make(a, b, p,
            { screws: 1, axis: ax, breakForce: 1e9 }));
        joints.push(j); return j;
    };

    const corners = [[-1,-1], [1,-1], [1,1], [-1,1]].map(([sx, sz]) =>
        ({ x: sx*S/2, z: sz*S/2 }));

    // 기둥 네 개 — 밑동은 지그에 물려 있다
    const legs = corners.map(c => {
        const anchor = mk({ x: c.x, y: 0, z: c.z }, { x:SEC/2, y:SEC/2, z:SEC/2 }, null, true);
        const leg = mk({ x: c.x, y: (H+SEC)/2, z: c.z }, { x:SEC/2, y:(H+SEC)/2, z:SEC/2 });
        J(anchor, leg, { x: c.x, y: 0, z: c.z }, { x:0, y:0, z:1 });
        return leg;
    });

    /* 위 테두리 — 기둥 머리를 네 방향으로 묶는다.
     * 실제로 만들 때처럼 두 쌍을 **위아래로 겹쳐** 놓는다.
     * 같은 높이에 놓으면 네 모서리에서 서로 파고들어 밀어낸다. */
    for (let i = 0; i < 4; i++) {
        const a = corners[i], b = corners[(i+1) % 4];
        const alongX = Math.abs(a.x - b.x) > 1e-9;
        const y = H + (alongX ? SEC/2 : SEC*1.5);
        const mid = { x: (a.x+b.x)/2, y, z: (a.z+b.z)/2 };
        const half = alongX ? { x: S/2 + SEC, y: SEC/2, z: SEC/2 }
                            : { x: SEC/2, y: SEC/2, z: S/2 + SEC };
        const beam = mk(mid, half);
        J(legs[i], beam, { x: a.x, y, z: a.z }, { x:0, y:0, z:1 });
        J(legs[(i+1)%4], beam, { x: b.x, y, z: b.z }, { x:0, y:0, z:1 });
    }

    // 옆면 가새 — 네 면 전부. 이게 없으면 그냥 눕는다
    for (let i = 0; i < 4; i++) {
        const a = corners[i], b = corners[(i+1) % 4];
        const dx = b.x - a.x, dz = b.z - a.z;
        const span = Math.hypot(dx, dz);
        const len = Math.hypot(span, H);
        const out = { x: dz / span * SEC, z: -dx / span * SEC };   // 옆면 바깥쪽으로 덧댄다
        const mid = { x: (a.x+b.x)/2 + out.x, y: H/2, z: (a.z+b.z)/2 + out.z };
        // 밑변 방향 → 대각선 방향으로 눕힌 회전
        const dir = V3.unit({ x: dx, y: H, z: dz });
        const rot = Quat.fromTo({ x:1, y:0, z:0 }, dir);
        const br = mk(mid, { x: len/2, y: SEC/2, z: SEC/2 }, rot);
        J(legs[i], br, { x: a.x + out.x, y: 0, z: a.z + out.z }, { x:0, y:0, z:1 });
        J(legs[(i+1)%4], br, { x: b.x + out.x, y: H, z: b.z + out.z }, { x:0, y:0, z:1 });
    }
    return { sticks, joints };
}

head('탑이 제 무게로 서 있는다');
{
    const w = World.make();
    const t = tower(w);
    for (let i = 0; i < 480; i++) World.step(w, 1/240);
    const top = Math.max(...t.sticks.map(s => s.pos.y));
    const gap = Math.max(...t.joints.map(j =>
        V3.len(V3.sub(Body.toWorld(j.b, j.localB), Body.toWorld(j.a, j.localA)))));
    check('높이를 지킨다', Math.abs(top - (H + SEC*1.5)) < 0.004,
          (top*1000).toFixed(1) + ' mm');
    check('이음이 벌어지지 않는다 (0.5mm 이내)', gap < 0.0005,
          (gap*1000).toFixed(3) + ' mm');
    console.log('      젓가락 ' + t.sticks.length + '개 · 피스 자리 ' + t.joints.length
        + '곳 · 최대 틈 ' + (gap*1000).toFixed(3) + ' mm');
}

/**
 * 재하판. 실제 시험 장치는 바닥 가운데에 **Ø4 봉**이 서 있고,
 * 학생 구조물을 그 봉에 끼운 뒤 판을 얹는다. 그래서 판은 옆으로 못 간다 —
 * 위아래로만 움직이고, 봉 둘레로만 돈다.
 * 이걸 구속으로 넣어 주면 실제와 같아질 뿐 아니라
 * "판이 스르르 미끄러져 빠지는" 가짜 실패도 없어진다.
 */
function loadPlate(world, kg) {
    const y0 = H + SEC*2 + PLATE_T/2 + 0.0005;
    const plate = Body.make({
        tag: 'plate', half: { x: PLATE_W/2, y: PLATE_T/2, z: PLATE_W/2 },
        pos: { x: 0, y: y0, z: 0 }, mass: 0.16 + kg, friction: 0.6 });
    World.addBody(world, plate);
    plate.guide = { x: 0, z: 0 };      // 봉 위치
    return { plate, y0 };
}

/** 봉이 잡아 주는 만큼 — 판을 봉 축 위에 붙들어 둔다 */
function holdOnRod(plate) {
    plate.pos.x = plate.guide.x; plate.pos.z = plate.guide.z;
    plate.vel.x = 0; plate.vel.z = 0;
    // 봉 둘레(세로축) 회전만 남기고 기울어짐을 없앤다
    plate.angVel.x = 0; plate.angVel.z = 0;
    const q = plate.rot, s = Math.hypot(q.y, q.w);
    if (s > 1e-9) { plate.rot = { x: 0, y: q.y/s, z: 0, w: q.w/s }; Body.refreshInertia(plate); }
}

head('판을 얹고 추를 쌓는다');
{
    /* 실제 시험 순서: 1 → 2 → 3 → 5 → 이후 5씩, 15개까지 = 누적 66 kg.
     * 여기서는 누적값만 골라 확인한다. */
    /* **오래 돌려야 한다.** 3초만 보면 21 kg 도 버티는 것처럼 보이는데,
     * 6초까지 가면 무너진다. 짧게 재고 "버틴다" 고 말하면 안 된다 —
     * 틀린 답을 자신 있게 내놓는 게 이 도구가 절대 하면 안 되는 일이다. */
    const steps = [1, 3, 6, 11, 21, 31, 46, 66];   // 누적 kg (실제 시험은 66 까지)
    const SEC_RUN = 6;
    const log = [];
    for (const kg of steps) {
        const w = World.make();
        const t = tower(w);
        const { plate, y0 } = loadPlate(w, kg);
        const marks = [];
        for (let i = 0; i < 240 * SEC_RUN; i++) {
            World.step(w, 1/240); holdOnRod(plate);
            if ((i + 1) % 480 === 0) marks.push((y0 - plate.pos.y) * 1000);
        }
        const worst = Math.max(0, ...t.joints.filter(j => !j.broken).map(j => j.force));
        log.push({ kg, sink: (y0 - plate.pos.y) * 1000, worst, marks });
    }
    console.log('      하중 |  2초      4초      6초  | 가장 센 피스');
    for (const r of log) {
        console.log('      ' + String(r.kg).padStart(2) + ' kg |'
            + r.marks.map(v => v.toFixed(2).padStart(8)).join(' ')
            + ' | ' + r.worst.toFixed(1).padStart(6) + ' N');
    }
    const at = (kg) => log.find(r => r.kg === kg);
    // "버텼다" = 재하판이 구조물 위에 남아 있다 (탑 높이 156mm 의 5분의 1 이내)
    const HELD = 30;   // mm
    const held = (r) => isFinite(r.sink) && r.sink < HELD;

    /* 여기는 **재하 장치 자체**를 보는 시험이다 (지그·봉·판·추).
     * 부재가 휘어서 무너지는 것(좌굴)은 test_lab.js 에서 따로 본다 —
     * 그쪽은 실제 설계 모델을 쓰고, 여기는 물리만 직접 짠 탑이라
     * 강체 그대로 얼마나 버티는지를 본다. */
    check('11 kg 을 6초 내내 버틴다', held(at(11)), at(11).sink.toFixed(2) + ' mm');
    check('버티는 동안 자리를 지킨다 (계속 내려가지 않는다)',
          Math.abs(at(11).marks[2] - at(11).marks[1]) < 1.0,
          at(11).marks.map(v => v.toFixed(2)).join(' → ') + ' mm');
    check('피스가 받는 힘이 하중에 따라 커진다',
          at(21).worst > at(3).worst * 1.5,
          at(3).worst.toFixed(1) + ' N (3kg) → ' + at(21).worst.toFixed(1) + ' N (21kg)');
    // 21 kg = 206 N 을 기둥 넷이 나눠 받으니 한 곳당 50 N 언저리
    check('피스가 받는 힘이 이론과 비슷한 자릿수', at(6).worst > 5 && at(6).worst < 120,
          at(6).worst.toFixed(1) + ' N (6kg = 59N 을 넷이 나눠 받는다)');

    /* 지금 엔진이 제대로 다루는 범위를 못 박아 둔다.
     * 통과한 척하지 않는다 — docs/다음작업.md 맨 위에 남겨 두었다. */
    let limit = 0;
    for (const r of log) { if (held(r)) limit = r.kg; else break; }
    console.log('');
    console.log('      -- 버틴 범위: ' + limit + ' kg 까지 --');
    const broke = log.find(r => !held(r));
    if (broke) console.log('      ' + broke.kg + ' kg 에서 피스가 한계에 닿는다 ('
        + '한 곳당 ' + (log[log.indexOf(broke)-1] || {worst:0}).worst.toFixed(0)
        + ' N 을 넘김 · 한계 150 N).');
    console.log('      짧게 재면 안 된다 — 3초만 보면 버티는 것처럼 보이는 하중이 있다.');
}

head('속도');
{
    const w = World.make();
    const t = tower(w);
    const { plate } = loadPlate(w, 5);        // 5 kg 얹은 상태로 잰다
    const tick = () => { World.step(w, 1/240); holdOnRod(plate); };
    for (let i = 0; i < 60; i++) tick();      // 예열
    /* 세 번 재서 가장 빠른 값을 쓴다.
     * 한 번만 재면 다른 프로그램이 도는 순간 그대로 실패로 잡힌다 —
     * 엔진이 느려진 게 아니라 컴퓨터가 바빴던 것뿐인데. */
    const N = 240;
    let ms = Infinity;
    for (let t = 0; t < 3; t++) {
        const t0 = Date.now();
        for (let i = 0; i < N; i++) tick();
        ms = Math.min(ms, (Date.now() - t0) / N);
    }
    /* 지금은 실시간에 못 미친다 (dt=1/300 이면 1초에 300걸음이 필요한데
     * 한 걸음이 13 ms 쯤 걸린다). 화면에 붙이기 전에 반드시 손봐야 한다 —
     * docs/다음작업.md 2번.
     * 여기서는 "더 나빠지지 않았는가" 만 지킨다. */
    /* 기준은 이 컴퓨터 속도에 맞춰 늘린다 (_cpu.js 참고).
     * 안 그러면 절전 모드에서 코드가 아니라 전원 설정이 시험에 걸린다. */
    const budget = 10 * cpuScale();
    check('한 걸음이 ' + budget.toFixed(1) + ' ms 를 넘지 않는다 (되돌아감 방지)', ms < budget,
          ms.toFixed(2) + ' ms/걸음 · 기준 ' + budget.toFixed(1));
    console.log('      물체 ' + w.bodies.length + '개 · 피스 ' + t.joints.length
        + '곳 · ' + ms.toFixed(2) + ' ms/걸음');
    console.log('      dt=1/300 실시간에 필요한 값은 3.3 ms/걸음 — 아직 '
        + (ms / 3.33).toFixed(1) + '배 느리다.');
}

console.log('\n' + '='.repeat(48));
console.log('PASS ' + pass + '  /  FAIL ' + fail);
process.exit(fail ? 1 : 0);
