/* =========================================================================
 *  keys.js — 키보드로 옮기기
 * -------------------------------------------------------------------------
 *  마우스로 끄는 것만으로는 정확히 못 맞춘다. 2 mm 격자를 한 칸씩
 *  또박또박 옮길 수 있어야 학생이 원하는 자리에 정확히 놓는다.
 *
 *    ← ↑ → ↓          바닥면에서 옮긴다
 *    Ctrl + ↑ ↓        높이를 바꾼다
 *    Shift 를 같이     다섯 칸씩 (10 mm)
 *
 *  ── 왜 세계 축이 아니라 보이는 방향인가 ──
 *  카메라를 돌려 놓고 ↑ 를 눌렀는데 부재가 옆으로 가면 그때부터 감이 안 온다.
 *  그래서 **지금 화면에서 안쪽으로 보이는 방향**을 ↑ 로 삼는다.
 *  다만 아무 방향으로나 가면 격자가 흐트러지므로,
 *  가장 가까운 세계 축(x 나 z)에 붙여서 간다 — 보이는 대로 가되 반듯하게.
 * ======================================================================= */

/** 지금 카메라에서 "화면 안쪽" 과 "오른쪽" 에 해당하는 세계 축 */
function screenAxes(cam) {
    const e = cam.eye(), t = cam.target;
    // 바닥면에 눕힌 시선
    let fx = t.x - e.x, fz = t.z - e.z;
    const L = Math.hypot(fx, fz);
    if (L < 1e-9) { fx = 0; fz = -1; } else { fx /= L; fz /= L; }
    // 오른쪽 = 시선 × 위 (카메라 옮기기와 같은 규칙)
    const rx = -fz, rz = fx;

    const snap = (ax, az) => (Math.abs(ax) >= Math.abs(az))
        ? { x: Math.sign(ax) || 1, y: 0, z: 0 }
        : { x: 0, y: 0, z: Math.sign(az) || 1 };

    return { forward: snap(fx, fz), right: snap(rx, rz) };
}

/** 글자를 치고 있는 중이면 키를 가로채면 안 된다 */
function typing() {
    const el = document.activeElement;
    if (!el) return false;
    const tag = el.tagName;
    return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || el.isContentEditable;
}

function bindKeys() {
    window.addEventListener('keydown', (e) => {
        if (typing()) return;
        const A = App;

        /* 되돌리기 — 부재를 고르지 않았어도 된다 */
        const z = e.key === 'z' || e.key === 'Z';
        const y = e.key === 'y' || e.key === 'Y';
        if ((e.ctrlKey || e.metaKey) && (z || y)) {
            const redoIt = y || e.shiftKey;               // Ctrl+Shift+Z 도 다시하기
            const next = redoIt ? Lab.redo(A.hist, A.lab) : Lab.undo(A.hist, A.lab);
            if (swapLab(next)) refreshPanel();
            e.preventDefault();
            return;
        }

        if (e.key === 'Escape') {
            if (A.lab.selected) { A.lab.selected = null; refreshPanel(); e.preventDefault(); }
            return;
        }

        const s = A.lab.selected;
        if (!s || A.mode !== 'design') return;

        if (e.key === 'Delete' || e.key === 'Backspace') {
            beforeChange();
            Lab.removeStick(A.lab, s); refreshPanel(); e.preventDefault();
            return;
        }

        /* D — 지그 판 위에 딱 얹는다.
         * 어떻게 기울어져 있든 가장 낮은 모서리가 판에 닿게 내려 놓는다. */
        if (e.key === 'd' || e.key === 'D') {
            beforeChange();
            Lab.dropToFloor(s);
            refreshPanel(); e.preventDefault();
            return;
        }

        const arrows = { ArrowUp: 1, ArrowDown: -1, ArrowLeft: -1, ArrowRight: 1 };
        if (!(e.key in arrows)) return;

        /* 화살표를 누르고 있는 동안은 한 덩어리로 되돌린다.
         * 한 칸씩 다 기록하면 Ctrl+Z 를 스무 번 눌러야 원래대로 온다. */
        const now = Date.now();
        if (!A._lastNudge || now - A._lastNudge > 600) beforeChange();
        A._lastNudge = now;

        const step = A.snap * (e.shiftKey ? 5 : 1);
        const sign = arrows[e.key];
        const vertical = (e.key === 'ArrowUp' || e.key === 'ArrowDown');
        let move;

        if ((e.ctrlKey || e.metaKey) && vertical) {
            move = { x: 0, y: sign * step, z: 0 };          // 높이
        } else if (e.ctrlKey || e.metaKey) {
            return;                                          // Ctrl + 좌우는 안 쓴다
        } else {
            const ax = screenAxes(A.cam);
            const dir = vertical ? ax.forward : ax.right;
            move = V3.mul(dir, sign * step);
        }

        /* 격자에 붙이지 않는다 — **누른 만큼 정확히** 간다.
         * 붙이려 들면 누르지도 않은 축까지 딸려 움직인다
         * (45 mm 에 있던 부재가 2 mm 격자에 붙으면서 세 축이 다 흔들렸다).
         * 격자는 마우스로 대충 끌 때 쓰는 것이고,
         * 키보드는 정확히 놓으라고 있는 것이다. */
        s.pos = V3.add(s.pos, move);
        // 판 밑으로는 내려가지 않는다 — 내려가 봐야 시험에서 떨어질 뿐이다
        const lo = Lab.lowestOf(s);
        if (lo < 0) s.pos.y -= lo;
        refreshPanel();
        e.preventDefault();
    });
}

if (typeof window !== 'undefined') {
    window.bindKeys = bindKeys;
    window.screenAxes = screenAxes;
}
if (typeof module !== 'undefined') module.exports = { bindKeys, screenAxes };
