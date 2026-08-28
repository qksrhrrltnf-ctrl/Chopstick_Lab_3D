/* 접합(피스) 검증 —
 * 붙어 있는가 · 회전이 되는가/막히는가 · 한계를 넘으면 끊어지는가 */
const { V3, Quat, Mat3 } = require('../src/math3.js');
global.V3 = V3; global.Quat = Quat; global.Mat3 = Mat3;
const { Body } = require('../src/physics/body.js');       global.Body = Body;
const { Collide } = require('../src/physics/collide.js'); global.Collide = Collide;
const { World } = require('../src/physics/world.js');     global.World = World;
const { Joint } = require('../src/physics/joint.js');     global.Joint = Joint;
const { JointSolver } = require('../src/physics/jointsolver.js'); global.JointSolver = JointSolver;

let pass = 0, fail = 0;
const check = (label, cond, detail) => {
    if (cond) { pass++; console.log('  PASS  ' + label); }
    else { fail++; console.log('  FAIL  ' + label + (detail !== undefined ? '  → ' + detail : '')); }
};
const near = (a, b, t) => Math.abs(a - b) <= t;
const head = (t) => console.log('\n=== ' + t + ' ===');

const SEC = 0.004, STICK = 0.2, G = 9.80665;
const ground = () => Body.make({
    tag:'ground', static:true, half:{x:5,y:.5,z:5}, pos:{x:0,y:-.5,z:0}, friction:.6 });
/** 길이 방향이 X 인 눕힌 젓가락 */
const barX = (pos, len = STICK, opt = {}) => Body.make({
    tag:'stick', density:500, half:{x:len/2, y:SEC/2, z:SEC/2}, pos, ...opt });
const run = (w, sec, dt = 1/240) => { for (let i = 0; i < Math.round(sec/dt); i++) World.step(w, dt); };

/* ---------- 1) 붙어 있는가 ---------- */
head('피스로 이으면 붙어 있는다');
{
    const w = World.make();
    // 고정된 벽에 젓가락 하나를 매단다 (외팔보)
    const wall = Body.make({ tag:'wall', static:true, half:{x:.01,y:.05,z:.05}, pos:{x:0,y:.3,z:0} });
    World.addBody(w, wall);
    const bar = barX({ x: 0.1, y: 0.3, z: 0 });
    World.addBody(w, bar);
    const at = { x: 0.005, y: 0.3, z: 0 };
    World.addJoint(w, Joint.make(wall, bar, at, { screws: 2, axis: {x:0,y:0,z:1} }));

    run(w, 2.0);
    const held = V3.dist(Body.toWorld(wall, Body.toLocal(wall, at)),
                         Body.toWorld(bar,  Body.toLocal(bar,  at)));
    check('이음매가 벌어지지 않음 (1mm 이내)', held < 0.001, (held*1000).toFixed(3) + ' mm');
    check('막대가 떨어지지 않음', bar.pos.y > 0.25, (bar.pos.y*1000).toFixed(0) + ' mm');
    console.log('      이음매 벌어짐 ' + (held*1000).toFixed(3) + ' mm');
}

/* ---------- 2) 피스 1개 = 돌아간다 / 2개 = 굳는다 ---------- */
head('피스 개수에 따라 회전이 달라진다');
{
    const trial = (screws) => {
        const w = World.make();
        const wall = Body.make({ tag:'wall', static:true, half:{x:.01,y:.05,z:.05}, pos:{x:0,y:.3,z:0} });
        World.addBody(w, wall);
        const bar = barX({ x: 0.1, y: 0.3, z: 0 });
        World.addBody(w, bar);
        World.addJoint(w, Joint.make(wall, bar, { x: 0.005, y: 0.3, z: 0 },
            { screws, axis: {x:0,y:0,z:1}, breakForce: 1e9, breakTorque: 1e9 }));
        run(w, 1.5);
        // 막대가 얼마나 처졌나 (끝점 높이)
        const tip = Body.toWorld(bar, { x: STICK/2, y: 0, z: 0 });
        return 0.3 - tip.y;
    };
    const one = trial(1), two = trial(2);
    check('피스 1개면 아래로 돌아간다', one > 0.05, (one*1000).toFixed(0) + ' mm 처짐');
    check('피스 2개면 거의 안 돌아간다', two < 0.005, (two*1000).toFixed(2) + ' mm 처짐');
    console.log('      1개 ' + (one*1000).toFixed(0) + ' mm  ·  2개 ' + (two*1000).toFixed(2) + ' mm');
}

/* ---------- 3) 회전 축은 자유롭다 ---------- */
head('피스 1개는 나사 축 둘레로만 돈다');
{
    const w = World.make({ gravity: { x: 0, y: 0, z: 0 } });
    const hub = Body.make({ tag:'hub', static:true, half:{x:.01,y:.01,z:.01}, pos:{x:0,y:.3,z:0} });
    World.addBody(w, hub);
    const bar = barX({ x: 0.1, y: 0.3, z: 0 });
    World.addBody(w, bar);
    World.addJoint(w, Joint.make(hub, bar, { x: 0, y: 0.3, z: 0 },
        { screws: 1, axis: {x:0,y:1,z:0}, breakForce: 1e9 }));

    /* 나사 축(Y) 둘레로 돌린다.
     * 이음매를 축으로 도는 것이므로 질량중심도 같이 돌아야 앞뒤가 맞는다.
     * 각속도만 주면 이음매가 그 어긋남을 고치느라 회전이 줄어든다. */
    const spin = (wy) => {
        bar.angVel = { x: 0, y: wy, z: 0 };
        bar.vel = V3.cross(bar.angVel, V3.sub(bar.pos, { x: 0, y: 0.3, z: 0 }));
    };
    spin(2);
    run(w, 0.5);
    check('나사 축 둘레 회전은 살아 있음', Math.abs(bar.angVel.y) > 1.5,
          bar.angVel.y.toFixed(3) + ' rad/s');
    console.log('      나사 축 둘레 ' + bar.angVel.y.toFixed(3) + ' rad/s (감쇠만큼만 준다)');

    // 다른 축(Z) 둘레로는 막혀야 한다
    bar.angVel = { x: 0, y: 0, z: 2 }; bar.vel = V3.zero();
    run(w, 0.5);
    check('다른 축 둘레 회전은 막힘', Math.abs(bar.angVel.z) < 0.2,
          bar.angVel.z.toFixed(4) + ' rad/s');
}

/* ---------- 4) 끊어진다 ---------- */
head('한계를 넘으면 피스가 끊어진다');
{
    const trial = (breakForce, hangMass) => {
        const w = World.make();
        const wall = Body.make({ tag:'wall', static:true, half:{x:.01,y:.05,z:.05}, pos:{x:0,y:.5,z:0} });
        World.addBody(w, wall);
        const bar = barX({ x: 0.05, y: 0.5, z: 0 }, 0.1);
        World.addBody(w, bar);
        const j = World.addJoint(w, Joint.make(wall, bar, { x: 0.005, y: 0.5, z: 0 },
            { screws: 2, breakForce, breakTorque: 1e9, axis: {x:0,y:0,z:1} }));
        // 무거운 추를 막대 끝에 매단다 (막대와 함께 떨어지도록 접합)
        const weight = Body.make({
            tag:'weight', half:{x:.01,y:.01,z:.01},
            pos:{ x: 0.1, y: 0.5, z: 0 }, mass: hangMass });
        World.addBody(w, weight);
        World.addJoint(w, Joint.make(bar, weight, { x: 0.1, y: 0.5, z: 0 },
            { screws: 2, breakForce: 1e9, breakTorque: 1e9, axis: {x:0,y:0,z:1} }));
        run(w, 1.2);
        return { broken: j.broken, force: j.force, barY: bar.pos.y };
    };

    // 50 g 을 매달면 약 0.5 N — 한계 20 N 은 버티고, 0.2 N 은 끊어져야 한다
    const strong = trial(20, 0.05);
    check('한계 20N · 하중 0.5N → 버팀', strong.broken === false,
          '받은 힘 ' + strong.force.toFixed(2) + ' N');
    const weak = trial(0.2, 0.05);
    check('한계 0.2N · 하중 0.5N → 끊어짐', weak.broken === true);
    check('끊어지면 아래로 떨어짐', weak.barY < 0.45, (weak.barY*1000).toFixed(0) + ' mm');
    console.log('      버틸 때 받은 힘 ' + strong.force.toFixed(3) + ' N (이론 ≈ 0.50 N)');
}

head('받는 힘이 이론과 맞는가');
{
    // 벽에 매단 막대 끝에 m kg 을 걸면 이음매는 대략 (m + 막대질량) × g 를 받는다
    const w = World.make();
    const wall = Body.make({ tag:'wall', static:true, half:{x:.01,y:.05,z:.05}, pos:{x:0,y:.5,z:0} });
    World.addBody(w, wall);
    const bar = barX({ x: 0.05, y: 0.5, z: 0 }, 0.1);
    World.addBody(w, bar);
    const j = World.addJoint(w, Joint.make(wall, bar, { x: 0.005, y: 0.5, z: 0 },
        { screws: 2, breakForce: 1e9, breakTorque: 1e9, axis: {x:0,y:0,z:1} }));
    const m = 0.05;
    const weight = Body.make({ tag:'weight', half:{x:.01,y:.01,z:.01}, pos:{x:0.1,y:0.5,z:0}, mass: m });
    World.addBody(w, weight);
    World.addJoint(w, Joint.make(bar, weight, { x: 0.1, y: 0.5, z: 0 },
        { screws: 2, breakForce: 1e9, breakTorque: 1e9, axis: {x:0,y:0,z:1} }));
    run(w, 2.0);
    const expect = (m + bar.mass) * G;
    check('이음매가 받는 힘 ≈ (추 + 막대) × g',
          near(j.force, expect, expect * 0.15),
          j.force.toFixed(2) + ' N vs ' + expect.toFixed(2) + ' N');
    console.log('      측정 ' + j.force.toFixed(2) + ' N · 이론 ' + expect.toFixed(2) + ' N');
}

/* ---------- 5) 트러스 한 칸 ---------- */
head('삼각형은 버티고 사각형은 무너진다');
{
    /* 지그에 물린 기둥 둘 + 위 가로재 = ㄷ 자.
     * 피스 한 개씩만 박았으므로 이음마다 돌아간다 → 그냥 두면 옆으로 눕는다.
     * 대각선으로 가새를 하나 넣으면 삼각형이 되어 더는 못 눕는다. */
    const H = 0.12, TW = 0.12;
    const build = (withBrace) => {
        const w = World.make();
        const mk = (pos, half, isStatic, rot) => {
            const b = Body.make({ tag:'stick', density:500, half, pos, static:!!isStatic, rot });
            World.addBody(w, b); return b;
        };
        // 지그에 물린 자리 — 다리 밑동 안에 박힌 작은 고정점
        const anchorL = mk({x:-TW/2, y:0, z:0}, {x:SEC/2, y:SEC/2, z:SEC/2}, true);
        const anchorR = mk({x: TW/2, y:0, z:0}, {x:SEC/2, y:SEC/2, z:SEC/2}, true);
        const legL = mk({x:-TW/2, y:H/2, z:0}, {x:SEC/2, y:H/2, z:SEC/2});
        const legR = mk({x: TW/2, y:H/2, z:0}, {x:SEC/2, y:H/2, z:SEC/2});
        const top  = mk({x:0, y:H+SEC/2, z:0}, {x:TW/2+SEC, y:SEC/2, z:SEC/2});

        const J = (a, b, p) => World.addJoint(w, Joint.make(a, b, p,
            { screws: 1, axis: {x:0,y:0,z:1}, breakForce: 1e9 }));
        J(anchorL, legL, {x:-TW/2, y:0, z:0});
        J(anchorR, legR, {x: TW/2, y:0, z:0});
        J(legL, top, {x:-TW/2, y:H, z:0});
        J(legR, top, {x: TW/2, y:H, z:0});

        if (withBrace) {
            // 가새 — 왼쪽 밑에서 오른쪽 위로 (옆면에 덧대어 박는다)
            const len = Math.hypot(TW, H);
            const br = mk({x:0, y:H/2, z:SEC}, {x:len/2, y:SEC/2, z:SEC/2}, false,
                          Quat.fromAxisAngle({x:0,y:0,z:1}, Math.atan2(H, TW)));
            J(legL, br, {x:-TW/2, y:0, z:SEC/2});
            J(legR, br, {x: TW/2, y:H, z:SEC/2});
        }
        // 하중이 치우쳤을 때 생기는 옆 방향 힘
        top.vel = { x: 0.25, y: 0, z: 0 };
        let worst = 0, settled = 0;
        for (let i = 0; i < 720; i++) {
            World.step(w, 1/240);
            if (i > 120) worst = Math.max(worst, Math.abs(top.pos.x));
            // 흔들림이 잦아든 뒤 어디에 있는가 — 이게 버텼는지 아닌지를 가른다
            if (i > 540) settled = Math.max(settled, Math.abs(top.pos.x));
        }
        return { worst, settled, endY: top.pos.y };
    };
    const bare = build(false), braced = build(true);
    check('가새 없으면 옆으로 눕는다', bare.settled > 0.05,
          (bare.settled*1000).toFixed(1) + ' mm');
    check('눕고 나면 높이가 사라진다', bare.endY < H * 0.5,
          (bare.endY*1000).toFixed(1) + ' mm');
    check('가새를 넣으면 버틴다', braced.settled < 0.005,
          (braced.settled*1000).toFixed(2) + ' mm');
    check('가새를 넣으면 높이를 지킨다', Math.abs(braced.endY - (H+SEC/2)) < 0.002,
          (braced.endY*1000).toFixed(1) + ' mm');
    console.log('      가새 없음 ' + (bare.settled*1000).toFixed(1) + ' mm (높이 '
        + (bare.endY*1000).toFixed(0) + ' mm)  ·  가새 있음 '
        + (braced.settled*1000).toFixed(2) + ' mm, 순간 최대 '
        + (braced.worst*1000).toFixed(1) + ' mm (높이 '
        + (braced.endY*1000).toFixed(1) + ' mm)');
}

console.log('\n' + '='.repeat(48));
console.log('PASS ' + pass + '  /  FAIL ' + fail);
process.exit(fail ? 1 : 0);
