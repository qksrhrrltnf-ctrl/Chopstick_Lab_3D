/* 설계 모델 —
 * 젓가락을 놓고, 자르고, 겹친 자리를 찾아 피스를 박고,
 * 그 설계대로 물리 세계가 지어지는가. */
const { V3, Quat, Mat3 } = require('../src/math3.js');
global.V3 = V3; global.Quat = Quat; global.Mat3 = Mat3;
const { Body } = require('../src/physics/body.js');       global.Body = Body;
const { Collide } = require('../src/physics/collide.js'); global.Collide = Collide;
const { Joint } = require('../src/physics/joint.js');     global.Joint = Joint;
const { JointSolver } = require('../src/physics/jointsolver.js'); global.JointSolver = JointSolver;
const { World } = require('../src/physics/world.js');     global.World = World;
const { Lab } = require('../src/model/lab.js');           global.Lab = Lab;
const { Pick } = require('../src/ui/pick.js');            global.Pick = Pick;
const { sampleTower } = require('../src/app.js');

let pass = 0, fail = 0;
const check = (label, cond, detail) => {
    if (cond) { pass++; console.log('  PASS  ' + label); }
    else { fail++; console.log('  FAIL  ' + label + (detail !== undefined ? '  → ' + detail : '')); }
};
const head = (t) => console.log('\n=== ' + t + ' ===');

head('젓가락 놓고 다루기');
{
    Lab.resetIds();
    const lab = Lab.make();
    const a = Lab.addStick(lab);
    check('기본 길이가 200 mm', Math.abs(a.len - 0.2) < 1e-9, (a.len * 1000).toFixed(1) + ' mm');
    check('단면이 4 mm', Lab.STICK.section === 0.004);

    a.len = 0.12;                      // 자르기
    const h = Lab.halfOf(a);
    check('자른 길이가 반크기에 반영된다', Math.abs(h.x - 0.06) < 1e-9);

    const [p, q] = Lab.endsOf(a);
    check('양 끝 사이가 잘린 길이와 같다', Math.abs(V3.dist(p, q) - 0.12) < 1e-9,
          (V3.dist(p, q) * 1000).toFixed(1) + ' mm');

    Lab.removeStick(lab, a);
    check('지우면 목록에서 사라진다', lab.sticks.length === 0);
}

head('겹친 자리를 찾아 피스를 박는다');
{
    Lab.resetIds();
    const lab = Lab.make();
    // 十 자로 겹쳐 놓는다
    const a = Lab.addStick(lab, { len: 0.1, pos: { x: 0, y: 0.002, z: 0 } });
    const b = Lab.addStick(lab, { len: 0.1, pos: { x: 0, y: 0.006, z: 0 },
        rot: Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2) });
    const found = Lab.findJoinable(lab);
    check('겹친 자리를 찾는다', found.length === 1, found.length + '곳');
    if (found.length) {
        const p = found[0].point;
        check('겹친 자리가 가운데다', Math.hypot(p.x, p.z) < 0.003,
              `(${(p.x*1000).toFixed(1)}, ${(p.z*1000).toFixed(1)}) mm`);
    }

    // 떨어뜨려 놓으면 없어야 한다
    b.pos.y = 0.05;
    check('떨어져 있으면 못 찾는다', Lab.findJoinable(lab).length === 0);

    b.pos.y = 0.006;
    const n = Lab.autoScrew(lab, 2);
    check('한 번에 박는다', n === 1 && lab.screws.length === 1);
    check('두 번 박지 않는다', Lab.autoScrew(lab, 2) === 0);
    check('피스 개수가 기록된다', lab.screws[0].count === 2);
}

head('설계대로 물리 세계가 지어진다');
{
    Lab.resetIds();
    const lab = Lab.make();
    sampleTower(lab);
    check('예제 탑은 젓가락 12개', lab.sticks.length === 12, lab.sticks.length + '개');
    check('겹친 자리가 전부 박혀 있다', Lab.findJoinable(lab).length === 0);
    check('피스가 여러 곳', lab.screws.length >= 16, lab.screws.length + '곳');

    const built = Lab.buildWorld(lab, {});
    check('물체가 다 만들어진다', built.bodies.size === 12);
    check('이음이 다 만들어진다', built.joints.size === lab.screws.length);
    check('지그와 봉이 있다',
          built.world.bodies.some(b => b.tag === 'jig') &&
          built.world.bodies.some(b => b.tag === 'rod'));
}

head('예제 탑이 지그 위에 그냥 서 있는다');
{
    Lab.resetIds();
    const lab = Lab.make();
    sampleTower(lab);
    const built = Lab.buildWorld(lab, {});
    const top0 = Math.max(...lab.sticks.map(s => s.pos.y));
    for (let i = 0; i < 1440; i++) World.step(built.world, 1 / 240);
    Lab.syncFromWorld(lab, built);
    const top = Math.max(...lab.sticks.map(s => s.pos.y));
    check('6초 뒤에도 높이를 지킨다', Math.abs(top - top0) < 0.003,
          (top0 * 1000).toFixed(1) + ' → ' + (top * 1000).toFixed(1) + ' mm');
    const worst = Math.max(...lab.screws.map(w => w.force));
    check('피스가 제 무게를 받고 있다', worst > 0.005 && worst < 5,
          worst.toFixed(3) + ' N');
}

head('판을 얹고 추를 올린다');
{
    const log = [];
    for (const kg of [0, 1, 3, 6]) {
        Lab.resetIds();
        const lab = Lab.make();
        sampleTower(lab);
        const built = Lab.buildWorld(lab, { load: kg });
        for (let i = 0; i < 1440; i++) {
            World.step(built.world, 1 / 240);
            Lab.holdPlateOnRod(built.plate);
        }
        Lab.syncFromWorld(lab, built);
        const sink = (built.plate.startY - built.plate.pos.y) * 1000;
        const alive = lab.screws.filter(w => !w.broken);
        const worst = alive.length ? Math.max(...alive.map(w => w.force)) : 0;
        log.push({ kg, sink, worst, broken: lab.screws.length - alive.length });
    }
    for (const r of log) {
        console.log('      ' + String(r.kg).padStart(2) + ' kg  →  주저앉음 '
            + r.sink.toFixed(2).padStart(8) + ' mm   가장 센 피스 '
            + r.worst.toFixed(2).padStart(7) + ' N   끊어짐 ' + r.broken + '곳');
    }
    const at = (kg) => log.find(r => r.kg === kg);
    check('판만 얹으면 그대로 있는다', at(0).sink < 5, at(0).sink.toFixed(2) + ' mm');
    check('1 kg 을 버틴다', at(1).sink < 20, at(1).sink.toFixed(2) + ' mm');
    check('3 kg 을 버틴다', at(3).sink < 20, at(3).sink.toFixed(2) + ' mm');
    check('하중이 커지면 피스가 더 센 힘을 받는다', at(3).worst > at(0).worst * 2,
          at(0).worst.toFixed(2) + ' → ' + at(3).worst.toFixed(2) + ' N');
}

head('저장하고 불러오면 그대로다');
{
    Lab.resetIds();
    const lab = Lab.make();
    sampleTower(lab);
    const back = Lab.fromJSON(Lab.toJSON(lab));
    check('젓가락 수가 같다', back.sticks.length === lab.sticks.length);
    check('피스 수가 같다', back.screws.length === lab.screws.length);
    const same = lab.sticks.every((s, i) =>
        V3.dist(s.pos, back.sticks[i].pos) < 1e-9 &&
        Math.abs(s.len - back.sticks[i].len) < 1e-12);
    check('자리와 길이가 같다', same);
}

head('화면에서 집기');
{
    Lab.resetIds();
    const lab = Lab.make();
    const s = Lab.addStick(lab, { len: 0.1, pos: { x: 0, y: 0.05, z: 0 } });
    // 바로 위에서 내려다보는 광선
    const hit = Pick.pickStick(lab, { origin: { x: 0, y: 0.3, z: 0 },
                                      dir: { x: 0, y: -1, z: 0 } });
    check('겨냥한 젓가락이 집힌다', hit && hit.stick === s);
    check('맞은 자리가 윗면이다', hit && Math.abs(hit.point.y - 0.052) < 0.001,
          hit ? (hit.point.y * 1000).toFixed(2) + ' mm' : '-');
    const miss = Pick.pickStick(lab, { origin: { x: 0.5, y: 0.3, z: 0 },
                                       dir: { x: 0, y: -1, z: 0 } });
    check('빗나가면 아무것도 안 집힌다', miss === null);
}

/* ---------- 바닥에 앉히기 ---------- */
head('D 키 — 지그 판 위에 딱 얹는다');
{
    Lab.resetIds();
    const lab = Lab.make();

    const flat = Lab.addStick(lab, { len: 0.2, pos: { x: 0, y: 0.137, z: 0 } });
    Lab.dropToFloor(flat);
    check('눕힌 부재는 두께 절반 높이에 온다',
          Math.abs(flat.pos.y - Lab.STICK.section / 2) < 1e-9,
          (flat.pos.y * 1000).toFixed(3) + ' mm');

    const up = Lab.addStick(lab, { len: 0.15, pos: { x: 0.05, y: 0.9, z: 0 },
        rot: Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2) });
    Lab.dropToFloor(up);
    check('세운 부재는 길이 절반 높이에 온다',
          Math.abs(up.pos.y - 0.075) < 1e-6, (up.pos.y * 1000).toFixed(3) + ' mm');

    // 비스듬한 것 — 가장 낮은 **모서리**가 닿아야 한다
    const tilt = Lab.addStick(lab, { len: 0.2, pos: { x: -0.05, y: 0.5, z: 0 },
        rot: Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, 0.6) });
    Lab.dropToFloor(tilt);
    check('비스듬한 부재도 모서리가 판에 닿는다',
          Math.abs(Lab.lowestOf(tilt)) < 1e-9,
          (Lab.lowestOf(tilt) * 1000).toFixed(4) + ' mm');

    check('판 아래에 남은 부재가 없다', Lab.belowFloor(lab).length === 0);
    tilt.pos.y -= 0.05;
    check('판 밑으로 내려간 것을 찾아낸다', Lab.belowFloor(lab).length === 1);
    Lab.dropToFloor(tilt);
    check('다시 앉히면 없어진다', Lab.belowFloor(lab).length === 0);
}

/* ---------- 되돌리기 ---------- */
head('되돌리기 · 다시하기');
{
    Lab.resetIds();
    let lab = Lab.make();
    const hist = Lab.makeHistory();
    Lab.addStick(lab, { len: 0.2, pos: { x: 0, y: 0.002, z: 0 } });

    Lab.remember(hist, lab);
    lab.sticks[0].pos.x = 0.05;
    lab = Lab.undo(hist, lab);
    check('옮긴 것을 되돌린다', Math.abs(lab.sticks[0].pos.x) < 1e-12,
          (lab.sticks[0].pos.x * 1000).toFixed(1) + ' mm');
    lab = Lab.redo(hist, lab);
    check('다시하기로 되살린다', Math.abs(lab.sticks[0].pos.x - 0.05) < 1e-12,
          (lab.sticks[0].pos.x * 1000).toFixed(1) + ' mm');

    Lab.remember(hist, lab);
    Lab.removeStick(lab, lab.sticks[0]);
    check('지웠다', lab.sticks.length === 0);
    lab = Lab.undo(hist, lab);
    check('지운 것도 되살아난다', lab.sticks.length === 1);

    Lab.addStick(lab, { len: 0.2, pos: { x: 0, y: 0.006, z: 0 },
        rot: Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2) });
    Lab.remember(hist, lab);
    Lab.autoScrew(lab, 2);
    check('피스를 박았다', lab.screws.length > 0);
    const before = lab.screws.length;
    lab = Lab.undo(hist, lab);
    check('박은 피스도 되돌아간다', lab.screws.length === 0,
          before + '곳 → ' + lab.screws.length + '곳');

    Lab.remember(hist, lab);
    lab.sticks[0].pos.z = 0.02;
    check('새로 바꾸면 다시하기가 지워진다', Lab.redo(hist, lab) === null);

    const h2 = Lab.makeHistory(3);
    for (let i = 0; i < 10; i++) Lab.remember(h2, lab);
    check('기록은 정해진 개수만 남는다', h2.past.length === 3, h2.past.length + '개');
    check('되돌릴 게 없으면 null', Lab.undo(Lab.makeHistory(), lab) === null);
}

/* ---------- 좌굴 ---------- */
head('긴 기둥은 눌리면 휜다 (좌굴)');
{
    Lab.resetIds();
    const lab = Lab.make();
    // 150 mm 기둥, 양 끝에 피스
    const col = Lab.addStick(lab, { len: 0.15, pos: { x: 0, y: 0.075, z: 0 },
        rot: Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2) });
    const capA = Lab.addStick(lab, { len: 0.05, pos: { x: 0, y: 0.002, z: 0 } });
    const capB = Lab.addStick(lab, { len: 0.05, pos: { x: 0, y: 0.148, z: 0 } });
    Lab.autoScrew(lab, 2);
    check('양 끝이 물렸다', Lab.screwedEnds(lab, col) === 2,
          Lab.screwedEnds(lab, col) + '개');

    const pcr = Lab.bucklingLoad(lab, col);
    // π²EI/L² × 계수 — 손으로 계산한 값과 맞는가
    const a = Lab.STICK.section, I = a*a*a*a/12;
    const want = Math.PI**2 * Lab.STICK.E * I / (0.15**2) * Lab.STICK.buckleFactor;
    check('좌굴 하중이 오일러 식과 맞는다', Math.abs(pcr - want) < 1e-6,
          pcr.toFixed(2) + ' N');
    console.log('      150 mm 기둥 · 양끝 물림 → ' + pcr.toFixed(1) + ' N');

    // 한쪽만 물리면 네 배 약해진다
    const one = Lab.make();
    const c2 = Lab.addStick(one, { len: 0.15, pos: { x: 0, y: 0.075, z: 0 },
        rot: Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2) });
    Lab.addStick(one, { len: 0.05, pos: { x: 0, y: 0.148, z: 0 } });
    Lab.autoScrew(one, 2);
    check('한쪽만 물리면 한쪽 끝으로 센다', Lab.screwedEnds(one, c2) === 1);
    check('한쪽만 물리면 좌굴 하중이 1/4 이 된다',
          Math.abs(Lab.bucklingLoad(one, c2) * 4 - pcr) < 1e-6,
          Lab.bucklingLoad(one, c2).toFixed(1) + ' N (양끝 ' + pcr.toFixed(1) + ' N)');
    console.log('      한쪽만 물림 → ' + Lab.bucklingLoad(one, c2).toFixed(1)
        + ' N  (밑동을 안 잡으면 이만큼 약해진다)');

    // 짧을수록 강하다 — 길이의 제곱에 반비례
    const half = Lab.make();
    const c3 = Lab.addStick(half, { len: 0.075, pos: { x: 0, y: 0.0375, z: 0 },
        rot: Quat.fromAxisAngle({ x: 0, y: 0, z: 1 }, Math.PI / 2) });
    Lab.addStick(half, { len: 0.05, pos: { x: 0, y: 0.002, z: 0 } });
    Lab.addStick(half, { len: 0.05, pos: { x: 0, y: 0.073, z: 0 } });
    Lab.autoScrew(half, 2);
    check('길이를 절반으로 하면 네 배 강해진다',
          Math.abs(Lab.bucklingLoad(half, c3) - pcr * 4) < 1e-5,
          Lab.bucklingLoad(half, c3).toFixed(1) + ' N');

    check('피스가 없으면 기둥이 아니다',
          !isFinite(Lab.bucklingLoad(Lab.make(), { len: 0.15, pos:{x:0,y:0,z:0}, rot: Quat.identity() })));
}

head('예제 탑은 좌굴로 무너진다');
{
    const at = (kg) => {
        Lab.resetIds();
        const lab = Lab.make(); sampleTower(lab);
        const built = Lab.buildWorld(lab, { load: kg });
        for (let i = 0; i < 1200; i++) {
            World.step(built.world, 1 / 240);
            Lab.checkBuckling(built, lab, 1 / 240);
        }
        Lab.syncFromWorld(lab, built);
        return {
            bent: lab.sticks.filter(s => s.buckled).length,
            top : Math.max(...lab.sticks.map(s => s.pos.y)) * 1000,
            axial: Math.max(...lab.sticks.map(s => s.axial || 0)),
        };
    };
    const ok16 = at(16), bad21 = at(21);
    check('16 kg 은 버틴다', ok16.bent === 0, ok16.axial.toFixed(1) + ' N');
    check('21 kg 은 기둥이 휘어 무너진다', bad21.bent > 0, bad21.bent + '개');
    check('무너지면 높이가 사라진다', bad21.top < 60, bad21.top.toFixed(0) + ' mm');
    console.log('      16 kg 기둥 압축 ' + ok16.axial.toFixed(1)
        + ' N · 21 kg ' + bad21.axial.toFixed(1) + ' N · 좌굴 한계 39.3 N');
}

console.log('\n' + '='.repeat(48));
console.log('PASS ' + pass + '  /  FAIL ' + fail);
process.exit(fail ? 1 : 0);
