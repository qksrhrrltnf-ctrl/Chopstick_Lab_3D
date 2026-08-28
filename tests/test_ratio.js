/* 질량비 —
 * 재하판은 무겁고 젓가락은 가볍다. 3 kg 판과 1.9 g 부재는 **1600 배** 차이다.
 * 이 짝을 제대로 다루는지가 이 시뮬레이터의 성패를 가른다.
 *
 * 여기서 보는 것은 "겉보기"가 아니라 **숨은 속도**다.
 * 위치 보정이 매 걸음 도로 올려 놓기 때문에, 화면으로는 멀쩡해 보이면서
 * 속으로는 부재가 초당 몇 미터로 내려가고 있을 수 있다.
 * 그 숨은 속도가 바닥 마찰을 타고 구조물을 슬금슬금 돌려 세운다. */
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
const head = (t) => console.log('\n=== ' + t + ' ===');
const SEC = 0.004;

/** 판 → (가벼운 받침) → 바닥.  받침은 바닥에 피스로 물려 있다. */
function stand(kg, opt = {}) {
    const w = World.make(opt);
    const jig = Body.make({ tag: 'jig', static: true,
        half: { x: 0.2, y: 0.005, z: 0.2 }, pos: { x: 0, y: -0.005, z: 0 }, friction: 0.7 });
    World.addBody(w, jig);
    const pad = Body.make({ tag: 'stick', density: 500,
        half: { x: 0.05, y: SEC/2, z: 0.05 }, pos: { x: 0, y: SEC/2, z: 0 }, friction: 0.6 });
    World.addBody(w, pad);
    const j = World.addJoint(w, Joint.make(jig, pad, { x: 0, y: 0, z: 0 },
        { screws: 2, axis: { x: 0, y: 1, z: 0 }, breakForce: 1e9, breakTorque: 1e9 }));
    const y0 = SEC + 0.002;
    const plate = Body.make({ tag: 'plate', half: { x: 0.1, y: 0.002, z: 0.1 },
        pos: { x: 0, y: y0, z: 0 }, mass: kg, friction: 0.6 });
    World.addBody(w, plate);

    let hidden = 0;
    for (let i = 0; i < 720; i++) {
        World.step(w, 1 / 240);
        if (i > 240) hidden = Math.max(hidden, Math.abs(plate.vel.y), Math.abs(pad.vel.y));
    }
    return { hidden: hidden * 1000, sink: (y0 - plate.pos.y) * 1000,
             force: j.force, want: kg * 9.80665 };
}

head('무거운 판이 가벼운 받침 위에 얹혀 있다');
{
    for (const kg of [0.16, 1, 3]) {
        const r = stand(kg);
        console.log('      ' + String(kg).padStart(4) + ' kg  숨은속도 '
            + r.hidden.toFixed(1).padStart(8) + ' mm/s   주저앉음 '
            + r.sink.toFixed(3).padStart(7) + ' mm   피스 '
            + r.force.toFixed(1).padStart(6) + ' N (필요 ' + r.want.toFixed(1) + ')');
    }
    const r = stand(3);
    check('겉만이 아니라 속도까지 멎는다', r.hidden < 200, r.hidden.toFixed(1) + ' mm/s');
    check('안 주저앉는다', Math.abs(r.sink) < 2, r.sink.toFixed(3) + ' mm');
    check('피스가 하중을 그대로 받는다', Math.abs(r.force - r.want) < r.want * 0.3,
          r.force.toFixed(1) + ' N vs ' + r.want.toFixed(1) + ' N');
}

head('이음과 접촉을 한꺼번에 풀면 (blockContacts)');
{
    /* 이 방식은 **깨끗한 배치에서는 완벽하다.**
     * 다만 부재 여러 곳에 걸쳐 얹히는 실제 트러스에서는 아직 안 된다 —
     * 그래서 기본값은 꺼져 있다. docs/다음작업.md 1번. */
    const a = stand(3);
    const b = stand(3, { blockContacts: true });
    console.log('      번갈아  숨은속도 ' + a.hidden.toFixed(1).padStart(8)
        + ' mm/s   피스 ' + a.force.toFixed(1) + ' N');
    console.log('      한꺼번에 숨은속도 ' + b.hidden.toFixed(1).padStart(8)
        + ' mm/s   피스 ' + b.force.toFixed(1) + ' N (필요 ' + b.want.toFixed(1) + ')');
    check('한꺼번에 풀면 숨은 속도가 사라진다', b.hidden < 5, b.hidden.toFixed(2) + ' mm/s');
    check('그때 피스 힘도 정확하다', Math.abs(b.force - b.want) < b.want * 0.05,
          b.force.toFixed(2) + ' N vs ' + b.want.toFixed(2) + ' N');
}

console.log('\n' + '='.repeat(48));
console.log('PASS ' + pass + '  /  FAIL ' + fail);
process.exit(fail ? 1 : 0);
