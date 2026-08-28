/* 무결성 감사 —
 * 기능이 "되나" 가 아니라 **믿을 수 있나** 를 본다.
 * 같은 입력에 같은 답이 나오는가, 이상한 값을 넣어도 안 터지는가,
 * 오래 쓰면 새는 곳은 없는가, 학생이 만들 크기에서 돌아가는가. */
const { V3, Quat, Mat3 } = require('../src/math3.js');
global.V3 = V3; global.Quat = Quat; global.Mat3 = Mat3;
const { Body } = require('../src/physics/body.js');       global.Body = Body;
const { Collide } = require('../src/physics/collide.js'); global.Collide = Collide;
const { Joint } = require('../src/physics/joint.js');     global.Joint = Joint;
const { JointSolver } = require('../src/physics/jointsolver.js'); global.JointSolver = JointSolver;
const { World } = require('../src/physics/world.js');     global.World = World;
const { Lab } = require('../src/model/lab.js');           global.Lab = Lab;
const { sampleTower } = require('../src/app.js');
const { cpuScale } = require('./_cpu.js');

let pass = 0, fail = 0;
const check = (label, cond, detail) => {
    if (cond) { pass++; console.log('  PASS  ' + label + (detail ? '  ' + detail : '')); }
    else { fail++; console.log('  FAIL  ' + label + (detail !== undefined ? '  → ' + detail : '')); }
};
const head = (t) => console.log('\n=== ' + t + ' ===');

/** 세계 전체를 한 줄로 요약 — 두 번 돌린 결과를 견주기 위한 지문 */
function fingerprint(lab) {
    let s = '';
    for (const k of lab.sticks) {
        s += k.id + ':' + k.pos.x.toFixed(9) + ',' + k.pos.y.toFixed(9) + ',' + k.pos.z.toFixed(9)
           + ',' + k.rot.x.toFixed(9) + ',' + k.rot.w.toFixed(9) + '|';
    }
    for (const w of lab.screws) s += w.id + ':' + w.force.toFixed(6) + ',' + (w.broken ? 1 : 0) + '|';
    return s;
}

function runTower(opt = {}) {
    Lab.resetIds();
    const lab = Lab.make();
    sampleTower(lab);
    const built = Lab.buildWorld(lab, { load: opt.load || 0 });
    for (let i = 0; i < (opt.steps || 600); i++) {
        World.step(built.world, 1 / 240);
        Lab.checkBuckling(built, lab, 1 / 240);
    }
    Lab.syncFromWorld(lab, built);
    return { lab, built };
}

/* ---------- 1) 같은 입력이면 같은 답이 나오는가 ---------- */
head('되풀이해도 같은 답이 나온다 (결정성)');
{
    /* 물리 계산에 시계나 난수가 섞여 있으면 같은 구조물을 두 번 돌려도
     * 다른 답이 나온다. 학생이 "왜 아까랑 다르죠" 라고 물으면 답할 수 없다. */
    const a = fingerprint(runTower({ load: 6 }).lab);
    const b = fingerprint(runTower({ load: 6 }).lab);
    check('두 번 돌린 결과가 완전히 같다', a === b,
          a === b ? '(' + a.length + '자 지문 일치)' : '어긋남');

    // 순서를 바꿔도 (다른 걸 먼저 돌려도) 같아야 한다
    runTower({ load: 21 });
    const c = fingerprint(runTower({ load: 6 }).lab);
    check('앞에 다른 걸 돌려도 영향이 없다', a === c);

    const src = require('fs').readFileSync(__dirname + '/../src/physics/world.js', 'utf8')
        + require('fs').readFileSync(__dirname + '/../src/physics/jointsolver.js', 'utf8');
    check('물리 코드에 난수가 없다', !/Math\.random/.test(src));
    check('물리 코드에 시계가 없다', !/Date\.now|performance\.now/.test(src));
}

/* ---------- 2) 이상한 값을 넣어도 안 터지는가 ---------- */
head('막다른 입력에도 안 터진다');
{
    const safe = (label, fn) => {
        let err = null, out = null;
        try { out = fn(); } catch (e) { err = e; }
        check(label, !err, err ? err.message.slice(0, 60) : undefined);
        return out;
    };

    safe('빈 구조물로 시험을 돌린다', () => {
        const lab = Lab.make();
        const built = Lab.buildWorld(lab, { load: 5 });
        for (let i = 0; i < 60; i++) World.step(built.world, 1 / 240);
        Lab.checkBuckling(built, lab, 1 / 240);
        Lab.syncFromWorld(lab, built);
    });

    safe('젓가락 하나만 있어도 돌아간다', () => {
        const lab = Lab.make();
        Lab.addStick(lab, { len: 0.2, pos: { x: 0.05, y: 0.002, z: 0 } });
        const built = Lab.buildWorld(lab, { load: 5 });
        for (let i = 0; i < 60; i++) World.step(built.world, 1 / 240);
    });

    safe('피스 없이 겹쳐만 놓아도 돌아간다', () => {
        const lab = Lab.make();
        Lab.addStick(lab, { len: 0.2, pos: { x: 0, y: 0.002, z: 0 } });
        Lab.addStick(lab, { len: 0.2, pos: { x: 0, y: 0.006, z: 0 },
            rot: Quat.fromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 2) });
        const built = Lab.buildWorld(lab, {});
        for (let i = 0; i < 60; i++) World.step(built.world, 1 / 240);
    });

    safe('아주 짧은 부재도 다룬다', () => {
        const lab = Lab.make();
        Lab.addStick(lab, { len: 0.005, pos: { x: 0, y: 0.002, z: 0 } });
        const built = Lab.buildWorld(lab, {});
        for (let i = 0; i < 60; i++) World.step(built.world, 1 / 240);
        Lab.checkBuckling(built, lab, 1 / 240);
    });

    safe('같은 자리에 여러 개를 겹쳐 놓아도 안 터진다', () => {
        const lab = Lab.make();
        for (let i = 0; i < 5; i++)
            Lab.addStick(lab, { len: 0.2, pos: { x: 0.05, y: 0.002, z: 0 } });
        Lab.autoScrew(lab, 2);
        const built = Lab.buildWorld(lab, { load: 3 });
        for (let i = 0; i < 120; i++) World.step(built.world, 1 / 240);
    });

    safe('아주 큰 하중을 한 번에 얹어도 안 터진다', () => {
        const { built } = runTower({ load: 500, steps: 240 });
        return built;
    });

    safe('되돌리기 기록이 비어 있어도 안 터진다', () => {
        const h = Lab.makeHistory();
        Lab.undo(h, Lab.make()); Lab.redo(h, Lab.make());
    });

    safe('망가진 JSON 은 예외로 알린다', () => {
        try { Lab.fromJSON('{'); } catch (e) { return; }   // 던지는 것이 정상
        throw new Error('망가진 JSON 인데 그냥 넘어갔다');
    });
}

/* ---------- 3) 숫자가 성한가 ---------- */
head('숫자가 성한가 (NaN · 무한대)');
{
    const sane = (v) => Number.isFinite(v);
    const scanWorld = (w) => {
        for (const b of w.bodies) {
            for (const k of ['x', 'y', 'z']) {
                if (!sane(b.pos[k]) || !sane(b.vel[k]) || !sane(b.angVel[k])) return b;
            }
            for (const k of ['x', 'y', 'z', 'w']) if (!sane(b.rot[k])) return b;
            for (const v of b.invInertiaWorld) if (!sane(v)) return b;
        }
        return null;
    };

    for (const load of [0, 6, 21, 66, 500]) {
        const { built, lab } = runTower({ load, steps: 720 });
        const bad = scanWorld(built.world);
        check(load + ' kg — 값이 다 성하다', !bad,
              bad ? (bad.tag + ' 가 이상함') : undefined);
        const badForce = lab.screws.find(w => !sane(w.force));
        check(load + ' kg — 피스 힘이 다 성하다', !badForce);
    }
}

/* ---------- 4) 오래 써도 새지 않는가 ---------- */
head('설계 ↔ 시험을 되풀이해도 새지 않는다');
{
    /* 학생은 시험을 돌리고 고치고 다시 돌리기를 수십 번 한다.
     * 그때마다 무언가 쌓이면 점점 느려지고 결과도 달라진다. */
    Lab.resetIds();
    let lab = Lab.make();
    sampleTower(lab);
    const saved = Lab.toJSON(lab);

    const cycle = () => {
        lab = Lab.fromJSON(saved);
        const built = Lab.buildWorld(lab, { load: 3 });
        for (let i = 0; i < 240; i++) {
            World.step(built.world, 1 / 240);
            Lab.checkBuckling(built, lab, 1 / 240);
        }
        Lab.syncFromWorld(lab, built);
        return { fp: fingerprint(lab), n: built.world.bodies.length,
                 j: built.world.joints.length, cache: built.world.cache.size };
    };

    const first = cycle();
    let same = true, grew = false;
    for (let i = 0; i < 8; i++) {
        const r = cycle();
        if (r.fp !== first.fp) same = false;
        if (r.n !== first.n || r.j !== first.j) grew = true;
    }
    check('열 번 되풀이해도 결과가 같다', same);
    check('물체·이음 수가 안 늘어난다', !grew, first.n + '개 / ' + first.j + '곳');

    // 접촉 기억(cache)이 무한히 자라지 않는가
    const { built } = runTower({ load: 6, steps: 1200 });
    check('접촉 기억이 물체 수를 크게 넘지 않는다',
          built.world.cache.size < built.world.bodies.length * built.world.bodies.length,
          built.world.cache.size + '개 (물체 ' + built.world.bodies.length + '개)');
}

/* ---------- 5) 저장하고 불러오면 정말 그대로인가 ---------- */
head('저장 ↔ 불러오기가 물리까지 같은가');
{
    /* 자리와 길이가 같다는 것만으로는 모자라다.
     * **불러온 것을 돌렸을 때 같은 답이 나와야** 진짜 같은 것이다. */
    Lab.resetIds();
    const a = Lab.make(); sampleTower(a);
    const text = Lab.toJSON(a);
    const b = Lab.fromJSON(text);

    check('두 번 저장하면 글자까지 같다', Lab.toJSON(b) === text);

    const spin = (lab) => {
        const built = Lab.buildWorld(lab, { load: 6 });
        for (let i = 0; i < 480; i++) {
            World.step(built.world, 1 / 240);
            Lab.checkBuckling(built, lab, 1 / 240);
        }
        Lab.syncFromWorld(lab, built);
        return fingerprint(lab);
    };
    check('불러온 것을 돌려도 같은 답이 나온다', spin(Lab.fromJSON(text)) === spin(Lab.fromJSON(text)));

    // 좌굴·파손 흔적이 저장에 섞여 들어가면 안 된다
    const { lab: wrecked } = runTower({ load: 66, steps: 720 });
    const back = Lab.fromJSON(Lab.toJSON(wrecked));
    check('불러온 구조물에 파손 흔적이 안 남는다',
          back.screws.every(w => !w.broken) && back.sticks.every(s => !s.buckled));
}

/* ---------- 6) 학생이 만들 크기에서 돌아가는가 ---------- */
head('학생이 만들 크기에서 돌아간다');
{
    /* 실제 과제는 젓가락 40~60개쯤 쓴다. 예제 탑(12개)만 빠르면 소용없다. */
    Lab.resetIds();
    const lab = Lab.make();
    const SEC = Lab.STICK.section, S = 0.09, H = 0.12;
    // 3층 탑 — 기둥 12 + 테두리 12 + 가새 12 = 36개
    const cs = [[-1,-1],[1,-1],[1,1],[-1,1]].map(([sx, sz]) => ({ x: sx*S/2, z: sz*S/2 }));
    for (let f = 0; f < 3; f++) {
        const y0 = f * H;
        for (const c of cs)
            Lab.addStick(lab, { len: H, pos: { x: c.x, y: y0 + H/2, z: c.z },
                rot: Quat.fromAxisAngle({ x:0, y:0, z:1 }, Math.PI/2) });
        for (let i = 0; i < 4; i++) {
            const a = cs[i], b = cs[(i+1) % 4];
            const alongX = Math.abs(a.x - b.x) > 1e-9;
            Lab.addStick(lab, { len: S + 2*SEC,
                pos: { x: (a.x+b.x)/2, y: y0 + H + (alongX ? SEC/2 : SEC*1.5), z: (a.z+b.z)/2 },
                rot: alongX ? Quat.identity() : Quat.fromAxisAngle({ x:0, y:1, z:0 }, Math.PI/2) });
        }
        for (let i = 0; i < 4; i++) {
            const a = cs[i], b = cs[(i+1) % 4];
            const dx = b.x - a.x, dz = b.z - a.z, span = Math.hypot(dx, dz);
            const out = { x: dz/span*SEC, z: -dx/span*SEC };
            const len = Math.hypot(span, H);
            const rot = Quat.fromTo({ x:1, y:0, z:0 }, V3.unit({ x: dx, y: H, z: dz }));
            const st = Lab.addStick(lab, { len,
                pos: { x: (a.x+b.x)/2 + out.x, y: y0 + H/2, z: (a.z+b.z)/2 + out.z }, rot });
            if (f === 0) Lab.dropToFloor(st);
        }
    }
    Lab.autoScrew(lab, 2);
    console.log('      젓가락 ' + lab.sticks.length + '개 · 피스 ' + lab.screws.length + '곳');
    check('젓가락 30개가 넘는다', lab.sticks.length >= 30);
    check('피스가 넉넉히 박혔다', lab.screws.length >= 30, lab.screws.length + '곳');

    const top0 = Math.max(...lab.sticks.map(s => s.pos.y));
    const built = Lab.buildWorld(lab, { load: 3 });
    for (let i = 0; i < 120; i++) World.step(built.world, 1/240);   // 예열
    const t0 = Date.now();
    for (let i = 0; i < 240; i++) {
        World.step(built.world, 1 / 240);
        Lab.checkBuckling(built, lab, 1 / 240);
    }
    const ms = (Date.now() - t0) / 240;
    Lab.syncFromWorld(lab, built);
    /* **제자리를 지키는지**를 본다.
     * "무너지지 않았다" 만 보면 안 된다 — 위로 튀어 오른 것도 통과해 버린다.
     * 실제로 그래서 366 mm 짜리 탑이 875 mm 로 솟은 것을 못 잡았다. */
    const top = Math.max(...lab.sticks.map(s => s.pos.y));
    check('제자리를 지킨다 (내려앉지도 솟지도 않는다)',
          Math.abs(top - top0) < 0.005,
          (top * 1000).toFixed(0) + ' mm (처음 ' + (top0 * 1000).toFixed(0) + ' mm)');
    check('피스가 저절로 끊어지지 않는다', lab.screws.every(w => !w.broken),
          lab.screws.filter(w => w.broken).length + '곳 끊어짐');
    const budget = 40 * cpuScale();   // CPU 속도로 보정 (_cpu.js)
    check('한 걸음이 ' + budget.toFixed(0) + ' ms 를 넘지 않는다', ms < budget,
          ms.toFixed(2) + ' ms/걸음 · 기준 ' + budget.toFixed(0));
    console.log('      ' + ms.toFixed(2) + ' ms/걸음 — 화면은 ' + (1000/60/ms).toFixed(1)
        + '배 여유 (60프레임 기준 16.7 ms)');
}

/* ---------- 7) 좌굴 값이 손계산과 맞는가 (다시 한 번, 독립적으로) ---------- */
head('좌굴 값을 독립적으로 다시 검산한다');
{
    const a = Lab.STICK.section, E = Lab.STICK.E, f = Lab.STICK.buckleFactor;
    const I = a*a*a*a/12;
    for (const [L, K, name] of [[0.15, 1, '150mm 양끝'], [0.15, 2, '150mm 한쪽'], [0.2, 1, '200mm 양끝']]) {
        const want = Math.PI*Math.PI*E*I/((K*L)**2) * f;
        // 모델이 내놓는 값
        const lab = Lab.make();
        const s = Lab.addStick(lab, { len: L, pos: { x: 0, y: L/2, z: 0 },
            rot: Quat.fromAxisAngle({ x:0, y:0, z:1 }, Math.PI/2) });
        Lab.addStick(lab, { len: 0.05, pos: { x: 0, y: L - 0.002, z: 0 } });
        if (K === 1) Lab.addStick(lab, { len: 0.05, pos: { x: 0, y: 0.002, z: 0 } });
        Lab.autoScrew(lab, 2);
        const got = Lab.bucklingLoad(lab, s);
        check(name + ' 좌굴 하중', Math.abs(got - want) < 1e-6,
              got.toFixed(2) + ' N (손계산 ' + want.toFixed(2) + ' N)');
    }
    // 압축 강도와 견주어 — 좌굴이 훨씬 먼저 온다는 것을 못 박아 둔다
    const crush = 40e6 * a * a;          // 40 MPa × 단면적
    const lab2 = Lab.make();
    const col = Lab.addStick(lab2, { len: 0.15, pos: { x:0, y:0.075, z:0 },
        rot: Quat.fromAxisAngle({ x:0, y:0, z:1 }, Math.PI/2) });
    Lab.addStick(lab2, { len: 0.05, pos: { x:0, y:0.002, z:0 } });
    Lab.addStick(lab2, { len: 0.05, pos: { x:0, y:0.148, z:0 } });
    Lab.autoScrew(lab2, 2);
    const buckle = Lab.bucklingLoad(lab2, col);
    check('좌굴이 눌러 부수는 것보다 훨씬 먼저 온다', buckle < crush / 10,
          '좌굴 ' + buckle.toFixed(0) + ' N vs 압축파괴 ' + crush.toFixed(0) + ' N');
}

/* ---------- 8) 에너지가 저절로 늘지 않는가 ---------- */
head('가만히 두면 저절로 움직이지 않는다');
{
    /* 계산이 에너지를 만들어 내면 아무도 안 건드렸는데 구조물이 흔들린다.
     * 오래 두고 봐야 드러난다. */
    const { built, lab } = runTower({ load: 0, steps: 2400 });   // 10초
    const sticks = [...built.bodies.values()];
    const fastest = Math.max(...sticks.map(b => V3.len(b.vel))) * 1000;
    const spin = Math.max(...sticks.map(b => V3.len(b.angVel)));
    check('10초 뒤에도 거의 멈춰 있다', fastest < 30, fastest.toFixed(1) + ' mm/s');
    check('저절로 돌지 않는다', spin < 1.0, spin.toFixed(3) + ' rad/s');

    // 하중을 얹고도
    const b2 = runTower({ load: 6, steps: 2400 });
    const s2 = [...b2.built.bodies.values()];
    const f2 = Math.max(...s2.map(b => V3.len(b.vel))) * 1000;
    check('6 kg 을 얹고 10초 뒤에도 안정적이다', f2 < 60, f2.toFixed(1) + ' mm/s');
    const sink = (b2.built.plate.startY - b2.built.plate.pos.y) * 1000;
    check('재하판이 계속 내려가지 않는다', sink < 5, '주저앉음 ' + sink.toFixed(2) + ' mm');
}

console.log('\n' + '='.repeat(48));
console.log('PASS ' + pass + '  /  FAIL ' + fail);
process.exit(fail ? 1 : 0);
