/* =========================================================================
 *  panel.js — 옆에 붙는 조작판
 * -------------------------------------------------------------------------
 *  학생이 손으로 하는 일을 그대로 옮긴다:
 *  젓가락을 가져와서, 원하는 길이로 자르고, 놓고, 돌리고, 피스를 박고,
 *  그다음 판을 얹고 추를 올린다.
 * ======================================================================= */

const $ = (id) => document.getElementById(id);
const mm = (m) => (m * 1000).toFixed(1);

/** 판 밑으로는 내려가지 않게 한다 — 내려가 봐야 시험에서 떨어질 뿐이다 */
function clampToFloor(s) {
    const lo = Lab.lowestOf(s);
    if (lo < 0) s.pos.y -= lo;
}

/** 지금 고른 젓가락의 값들을 조작판에 옮겨 적는다 */
function refreshPanel() {
    const A = App, s = A.lab.selected;
    const box = $('sel');
    if (!s) {
        box.classList.add('empty');
        box.innerHTML = '<p class="hint">젓가락을 눌러서 고르세요.</p>';
        updateCounts();
        return;
    }
    box.classList.remove('empty');
    box.innerHTML = `
      <div class="row"><label>길이</label>
        <input id="f-len" type="number" step="5" min="10" max="240" value="${mm(s.len)}"><span>mm</span></div>
      <div class="row"><label>가로</label>
        <input id="f-x" type="number" step="1" value="${mm(s.pos.x)}"><span>mm</span></div>
      <div class="row"><label>높이</label>
        <input id="f-y" type="number" step="1" value="${mm(s.pos.y)}"><span>mm</span></div>
      <div class="row"><label>세로</label>
        <input id="f-z" type="number" step="1" value="${mm(s.pos.z)}"><span>mm</span></div>
      <div class="turn">
        <span>돌리기 15°</span>
        <button data-ax="x">가로축</button>
        <button data-ax="y">세로축</button>
        <button data-ax="z">높이축</button>
      </div>
      <div class="turn">
        <span>눕히기</span>
        <button data-lay="x">가로로</button>
        <button data-lay="y">세로로</button>
        <button data-lay="z">앞뒤로</button>
      </div>
      <button id="f-drop" class="wide">지그 판에 앉히기 <kbd>D</kbd></button>
      <button id="f-dup" class="wide">이 젓가락 복제</button>
      <button id="f-del" class="wide danger">지우기</button>`;

    const num = (id, set) => {
        const el = $(id);
        el.addEventListener('change', () => {
            const v = parseFloat(el.value);
            if (!isFinite(v)) return;
            beforeChange();                    // 이 한 줄로 Ctrl+Z 가 된다
            set(v * 0.001);
            clampToFloor(s);
            refreshPanel();
        });
    };
    num('f-len', (v) => { s.len = Math.max(0.01, Math.min(0.24, v)); });
    num('f-x', (v) => { s.pos.x = v; });
    num('f-y', (v) => { s.pos.y = v; });
    num('f-z', (v) => { s.pos.z = v; });

    for (const b of box.querySelectorAll('[data-ax]')) {
        b.addEventListener('click', () => {
            beforeChange();
            const ax = { x: 0, y: 0, z: 0 }; ax[b.dataset.ax] = 1;
            s.rot = Quat.mul(Quat.fromAxisAngle(ax, Math.PI / 12), s.rot);
            clampToFloor(s);
            refreshPanel();
        });
    }
    for (const b of box.querySelectorAll('[data-lay]')) {
        b.addEventListener('click', () => {
            beforeChange();
            // 길이 방향(국소 x)을 고른 축에 맞춘다
            const to = { x: 0, y: 0, z: 0 }; to[b.dataset.lay] = 1;
            s.rot = Quat.fromTo({ x: 1, y: 0, z: 0 }, to);
            clampToFloor(s);
            refreshPanel();
        });
    }
    $('f-drop').addEventListener('click', () => {
        beforeChange(); Lab.dropToFloor(s); refreshPanel();
    });
    $('f-dup').addEventListener('click', () => {
        beforeChange();
        const n = Lab.addStick(App.lab, {
            len: s.len, rot: Quat.copy(s.rot),
            pos: V3.add(s.pos, { x: 0, y: Lab.STICK.section, z: 0 }),
        });
        App.lab.selected = n; refreshPanel();
    });
    $('f-del').addEventListener('click', () => {
        beforeChange();
        Lab.removeStick(App.lab, s); refreshPanel();
    });
    updateCounts();
}

function updateCounts() {
    const A = App;
    const joinable = A.mode === 'design' ? Lab.findJoinable(A.lab).length : 0;
    const sunk = A.mode === 'design' ? Lab.belowFloor(A.lab).length : 0;
    $('counts').innerHTML =
        `젓가락 <b>${A.lab.sticks.length}</b>개 · 피스 <b>${A.lab.screws.length}</b>곳`
        + (joinable ? ` · <span class="warn">겹친 자리 ${joinable}곳 아직 안 박음</span>` : '')
        + (sunk ? ` · <span class="warn">${sunk}개가 판 아래 (D 로 앉히세요)</span>` : '');
}

/** 시험 중에 계속 바뀌는 값들 */
function updateReadout() {
    const A = App;
    if (!A.built) return;
    const alive = A.lab.screws.filter(w => !w.broken);
    const worst = alive.length ? Math.max(...alive.map(w => w.force)) : 0;
    const broken = A.lab.screws.length - alive.length;
    const sink = A.built.plate
        ? (A.built.plate.startY - A.built.plate.pos.y) * 1000 : 0;
    const bent = A.lab.sticks.filter(s => s.buckled).length;

    $('readout').innerHTML = `
      <div class="stat"><span>올린 무게</span><b>${A.load} kg</b></div>
      <div class="stat"><span>주저앉음</span><b>${sink.toFixed(1)} mm</b></div>
      <div class="stat"><span>가장 센 피스</span><b>${worst.toFixed(1)} N</b></div>
      <div class="stat ${broken ? 'bad' : ''}"><span>끊어진 피스</span><b>${broken}곳</b></div>
      <div class="stat ${bent ? 'bad' : ''}"><span>휘어진 부재</span><b>${bent}개</b></div>`;
}

/* ---------- 모드 ---------- */

function setMode(mode) {
    const A = App;
    A.mode = mode;
    document.body.dataset.mode = mode;
    $('btn-design').classList.toggle('on', mode === 'design');
    $('btn-test').classList.toggle('on', mode === 'test');

    if (mode === 'test') {
        A.saved = Lab.toJSON(A.lab);     // 시험은 구조물을 망가뜨린다 — 되돌릴 수 있게
        A.load = 0; A.stepIndex = 0;
        A.built = Lab.buildWorld(A.lab, { load: 0 });
        A.running = true;
        updateReadout();
    } else {
        A.running = false; A.built = null;
        if (A.saved) { A.lab = Lab.fromJSON(A.saved); A.saved = null; }
        for (const w of A.lab.screws) w.at = null;
        refreshPanel();
    }
    updateCounts();
}

/** 다음 추를 올린다 (1 → 2 → 3 → 5 → 이후 5씩) */
function addWeight() {
    const A = App;
    if (A.mode !== 'test') return;
    const list = Lab.RIG.weights;
    if (A.stepIndex >= list.length) return;
    A.load += list[A.stepIndex];
    A.stepIndex++;
    // 무게만 바꾸고 지금 상태는 그대로 이어 간다
    const p = A.built.plate;
    if (p) {
        const m = Lab.RIG.plateMass + A.load;
        p.mass = m; p.invMass = 1 / m;
        const k = m / (Lab.RIG.plateMass + A.load - list[A.stepIndex - 1]);
        p.invInertiaLocal = {
            x: p.invInertiaLocal.x / k, y: p.invInertiaLocal.y / k, z: p.invInertiaLocal.z / k };
        Body.refreshInertia(p);
        Body.wake(p);
    }
    for (const b of A.built.world.bodies) if (b.invMass > 0) Body.wake(b);
    $('btn-weight').textContent = A.stepIndex >= list.length
        ? '추를 다 올렸습니다' : `추 올리기 (다음 ${list[A.stepIndex]} kg)`;
    updateReadout();
}

function resetTest() {
    if (App.mode !== 'test') return;
    setMode('design'); setMode('test');
    $('btn-weight').textContent = `추 올리기 (다음 ${Lab.RIG.weights[0]} kg)`;
}

const Panel = { refreshPanel, updateCounts, updateReadout, setMode, addWeight, resetTest };
if (typeof window !== 'undefined') {
    window.Panel = Panel;
    window.refreshPanel = refreshPanel;
    window.updateCounts = updateCounts;
    window.updateReadout = updateReadout;
}
