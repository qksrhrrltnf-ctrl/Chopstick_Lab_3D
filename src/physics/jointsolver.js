/* =========================================================================
 *  jointsolver.js — 접합을 통째로 한 번에 푼다
 * -------------------------------------------------------------------------
 *  트러스는 삼각형을 겹쳐 만든다. 그래서 구속이 **서로 겹친다** —
 *  같은 일을 여러 피스가 나눠 맡고, 나누는 방법은 무수히 많다.
 *
 *  이음을 하나씩 순서대로 풀면, 각 이음이 제 몫을 "완벽하게" 처리하면서
 *  이웃이 방금 한 일을 되돌린다. 겉으로는 균형이 맞는데 속으로는 서로
 *  점점 세게 밀어대다가, 어느 순간 구조물이 터진다.
 *  실제로 그랬다 — 가새를 넣은 삼각형이 접합부가 몇 밀리씩 벌어졌다.
 *
 *  그래서 이음 전체를 **하나의 연립방정식**으로 놓고 켤레기울기법으로 푼다.
 *  행렬을 실제로 만들지는 않는다. 필요한 건 "이 충격량을 주면 속도가
 *  어떻게 변하나" 뿐이고, 그건 물체마다 더해 보면 바로 나온다.
 *
 *  겹친 구속에는 답이 여러 개다. 정규화 항이 그중 **가장 힘을 적게 쓰는**
 *  답을 고르게 한다 — 서로 밀어대는 답을 애초에 배제한다.
 * ======================================================================= */

/* =====================================================================
 *  접촉도 같은 형태의 "행" 으로 만든다.
 *
 *  왜 같이 풀어야 하는가 —
 *  재하판 3 kg 이 젓가락 1.9 g 위에 얹힌다. **질량비가 1600 배**다.
 *  접촉과 이음을 번갈아 풀면, 접촉이 부재를 밀고 이음이 도로 당기기를
 *  끝없이 반복하면서 좀처럼 답에 못 간다. 실제로 이렇게 됐다 —
 *  겉보기엔 멀쩡한데 테두리 부재가 초당 3.3 m 로 아래를 향하고 있고,
 *  위치 보정이 매 걸음 도로 올려 그걸 가리고 있었다.
 *  그 숨은 속도가 바닥 마찰을 타고 구조물을 슬금슬금 돌려 세웠다.
 *
 *  접촉은 **밀기만 하고 당기지는 못한다.** 연립방정식은 그런 조건을
 *  직접 못 다루니, 밀고 있는 것만 넣어 풀고 → 당기는 쪽으로 나온 것을
 *  빼고 다시 푸는 식으로 몇 번 되풀이한다 (활성 집합).
 * =================================================================== */

/** 접촉 하나를 법선 방향 한 행으로 (이음 행과 같은 모양) */
function prepareContactRow(c, dt, world) {
    const A = c.A, B = c.B;
    c.a = A; c.b = B; c.kind = 'contact';
    c.ra = { x: c.rax, y: c.ray, z: c.raz };
    c.rb = { x: c.rbx, y: c.rby, z: c.rbz };
    c.n = 1;
    c.rows = [{ lin: true, d: c.normal }];
    c.resp = [{
        dvA: A.invMass > 0 ? V3.mul(c.normal, -A.invMass) : V3.zero(),
        dwA: A.invMass > 0 ? Mat3.mulVec(A.invInertiaWorld, V3.cross(c.ra, V3.neg(c.normal))) : V3.zero(),
        dvB: B.invMass > 0 ? V3.mul(c.normal,  B.invMass) : V3.zero(),
        dwB: B.invMass > 0 ? Mat3.mulVec(B.invInertiaWorld, V3.cross(c.rb, c.normal)) : V3.zero(),
    }];
    const r = c.resp[0];
    const vA = V3.add(r.dvA, V3.cross(r.dwA, c.ra));
    const vB = V3.add(r.dvB, V3.cross(r.dwB, c.rb));
    const kii = Math.abs(V3.dot(V3.sub(vB, vA), c.normal));
    /* 접촉도 정규화가 필요하다.
     * 판 하나가 부재 여러 곳에 얹히면 접촉점이 8개, 16개가 되는데
     * 판의 자유도는 셋뿐이다. 남는 만큼은 "서로 반대로 세게 밀면서
     * 균형만 맞추는" 답으로 흘러가고, 그게 걸음마다 커지면 터진다. */
    c.gamma = [kii * Joint.contactCfm];
    c.diag  = [kii + c.gamma[0]];
    c.lam   = c.lam || [0];
    c.lam[0] = c.nImpulse;          // 지난 걸음에서 이어받은 값

    /* 이 접촉이 바라는 상대속도 (world.js 의 solveContact 와 같은 규칙) */
    let bias = 0;
    if (c.depth < 0) bias = (-c.depth) / dt;
    else {
        const pen = c.depth - world.slop;
        if (pen > 0) bias = -(world.correction / dt) * pen;
    }
    c.want = -bias;
    c.active = true;
}

/** 이번 걸음에 풀 행들을 모은다 */
function gatherRows(joints) {
    const rows = [], bodies = [];
    const seen = new Set();
    const touch = (b) => {
        if (seen.has(b)) return;
        seen.add(b);
        /* 고정된 물체도 누산기를 0 으로 만들어 둔다.
         * 움직이지 않으니 목록에는 안 넣지만, 값을 안 채워 두면
         * 읽는 쪽에서 undefined 가 섞여 계산 전체가 NaN 이 된다. */
        b._dvx = b._dvy = b._dvz = 0;
        b._dwx = b._dwy = b._dwz = 0;
        if (b.invMass > 0) bodies.push(b);
    };
    for (const j of joints) {
        if (j.broken || !j.rows || !j.active) continue;
        touch(j.a); touch(j.b);
        for (let i = 0; i < j.n; i++) rows.push({ j, i });
    }
    return { rows, bodies };
}

const clearAcc = (bodies) => {
    for (const b of bodies) {
        b._dvx = b._dvy = b._dvz = 0;
        b._dwx = b._dwy = b._dwz = 0;
    }
};

/** 충격량 배수 x 를 물체별 속도 변화로 모은다 */
function scatter(sys, x) {
    clearAcc(sys.bodies);
    const rows = sys.rows;
    for (let k = 0; k < rows.length; k++) {
        const s = x[k];
        if (s === 0) continue;
        const { j, i } = rows[k];
        const r = j.resp[i], A = j.a, B = j.b;
        if (A.invMass > 0) {
            A._dvx += r.dvA.x*s; A._dvy += r.dvA.y*s; A._dvz += r.dvA.z*s;
            A._dwx += r.dwA.x*s; A._dwy += r.dwA.y*s; A._dwz += r.dwA.z*s;
        }
        if (B.invMass > 0) {
            B._dvx += r.dvB.x*s; B._dvy += r.dvB.y*s; B._dvz += r.dvB.z*s;
            B._dwx += r.dwB.x*s; B._dwy += r.dwB.y*s; B._dwz += r.dwB.z*s;
        }
    }
}

/** 모인 속도 변화를 각 행이 보는 값으로 되돌린다 */
function gather(sys, out) {
    const rows = sys.rows;
    for (let k = 0; k < rows.length; k++) {
        const { j, i } = rows[k];
        const row = j.rows[i], A = j.a, B = j.b, d = row.d;
        let v;
        if (row.lin) {
            // 이음매 지점의 속도 = 질량중심 속도 + 회전에 의한 몫
            const ax = A._dvx + (A._dwy*j.ra.z - A._dwz*j.ra.y);
            const ay = A._dvy + (A._dwz*j.ra.x - A._dwx*j.ra.z);
            const az = A._dvz + (A._dwx*j.ra.y - A._dwy*j.ra.x);
            const bx = B._dvx + (B._dwy*j.rb.z - B._dwz*j.rb.y);
            const by = B._dvy + (B._dwz*j.rb.x - B._dwx*j.rb.z);
            const bz = B._dvz + (B._dwx*j.rb.y - B._dwy*j.rb.x);
            v = (bx-ax)*d.x + (by-ay)*d.y + (bz-az)*d.z;
        } else {
            v = (B._dwx-A._dwx)*d.x + (B._dwy-A._dwy)*d.y + (B._dwz-A._dwz)*d.z;
        }
        out[k] = v;
    }
}

/** A·x = (J M⁻¹ Jᵀ + Γ)·x — 행렬을 만들지 않고 곱만 한다 */
function applyOperator(sys, x, out) {
    scatter(sys, x);
    gather(sys, out);
    const rows = sys.rows;
    for (let k = 0; k < rows.length; k++) {
        const { j, i } = rows[k];
        out[k] += j.gamma[i] * x[k];
    }
}

/** 지금 이음들이 보고 있는 속도(또는 위치) 어긋남 */
function residual(sys, mode, out) {
    const rows = sys.rows;
    for (let k = 0; k < rows.length; k++) {
        const { j, i } = rows[k];
        const row = j.rows[i];
        let e;
        if (mode === 'vel') {
            const A = j.a, B = j.b;
            if (row.lin) {
                const va = Body.pointVelocity(A, V3.add(A.pos, j.ra));
                const vb = Body.pointVelocity(B, V3.add(B.pos, j.rb));
                e = V3.dot(V3.sub(vb, va), row.d);
            } else {
                e = V3.dot(V3.sub(B.angVel, A.angVel), row.d);
            }
            // 접촉은 "붙어 있어라" 가 아니라 "이만큼까지만 다가와라" 다
            if (j.kind === 'contact') e -= j.want;
            /* 지금까지 쓴 힘을 0 쪽으로 조금 되끌어 준다.
             * 겹친 구속은 "서로 반대로 세게 밀면서 균형만 맞추는" 답도
             * 정답으로 받아들인다. 그대로 두면 걸음마다 그 힘이 조금씩 커져
             * 멀쩡해 보이던 구조물이 어느 순간 터진다.
             * 이 항이 답 중에서 **힘을 가장 적게 쓰는 것**을 고르게 한다. */
            e += j.gamma[i] * j.lam[i];
        } else {
            e = V3.dot(row.lin ? j.posErr : (j.angErr || V3.zero()), row.d);
        }
        out[k] = -e;
    }
}

/**
 * 전처리 켤레기울기법. A 가 대칭이고 양의 정부호라서 쓸 수 있다
 * (정규화 항이 그걸 보장한다).
 *
 * 전처리가 반드시 필요하다. 위치를 막는 행과 각도를 막는 행은 단위가 달라
 * 행렬 성분이 **1억 배**까지 차이 난다. 그대로 풀면 큰 쪽만 붙잡느라
 * 작은 쪽이 영영 안 맞춰지고, 구조물 전체가 스르르 풀어진다.
 * 각 행을 제 대각선으로 나눠 눈금을 맞추면 몇십 번 만에 끝난다.
 */
/* 작업 배열은 한 번 만들어 두고 계속 쓴다.
 * 한 걸음에 이음 풀이를 스무 번 부르는데, 그때마다 배열을 새로 만들면
 * 그 비용이 실제 계산보다 커진다. */
const scratch = { m: 0 };
function ensureScratch(m) {
    if (scratch.m >= m) return scratch;
    scratch.m = m;
    for (const k of ['Ax', 'r', 'z', 'p', 'Ap', 'iM', 'b', 'x']) {
        scratch[k] = new Float64Array(m);
    }
    return scratch;
}

function conjugateGradient(sys, b, x, maxIter, tol) {
    /* 행 수는 **계에서** 가져온다. b 는 여러 계가 돌려 쓰는 버퍼라
     * 길이가 지금까지 본 가장 큰 계에 맞춰져 있다 — 그걸 행 수로 쓰면
     * 작은 계에서 빈 칸까지 읽는다. */
    const rows = sys.rows, m = rows.length;
    if (m === 0) return 0;
    const sc = ensureScratch(m);
    const Ax = sc.Ax, r = sc.r, z = sc.z, p = sc.p, Ap = sc.Ap, iM = sc.iM;

    for (let k = 0; k < m; k++) {
        const { j, i } = rows[k];
        const d = j.diag[i];
        iM[k] = d > 1e-30 ? 1 / d : 1;
    }

    applyOperator(sys, x, Ax);
    let rz = 0, rNorm = 0, bNorm = 0;
    for (let k = 0; k < m; k++) {
        r[k] = b[k] - Ax[k];
        z[k] = iM[k] * r[k];
        p[k] = z[k];
        rz += r[k]*z[k];
        rNorm += r[k]*r[k]*iM[k];
        bNorm += b[k]*b[k]*iM[k];
    }
    const stop = Math.max(bNorm * tol * tol, 1e-30);
    if (rNorm <= stop) return 0;

    let it = 0;
    for (; it < maxIter; it++) {
        applyOperator(sys, p, Ap);
        let pAp = 0;
        for (let k = 0; k < m; k++) pAp += p[k]*Ap[k];
        if (!(pAp > 1e-30)) break;
        const alpha = rz / pAp;
        let rz2 = 0, rn = 0;
        for (let k = 0; k < m; k++) {
            x[k] += alpha * p[k];
            r[k] -= alpha * Ap[k];
            z[k]  = iM[k] * r[k];
            rz2  += r[k]*z[k];
            rn   += r[k]*r[k]*iM[k];
        }
        it++;
        if (rn <= stop) break;
        const beta = rz2 / rz;
        for (let k = 0; k < m; k++) p[k] = z[k] + beta * p[k];
        rz = rz2;
    }
    return it;
}

/** 푼 결과를 실제 속도 또는 위치에 반영한다 */
function commit(sys, x, toPosition) {
    scatter(sys, x);
    for (const b of sys.bodies) {
        if (toPosition) {
            b.pos.x += b._dvx; b.pos.y += b._dvy; b.pos.z += b._dvz;
            b.rot = Quat.integrate(b.rot, { x: b._dwx, y: b._dwy, z: b._dwz }, 1);
            Body.refreshInertia(b);
        } else {
            b.vel.x += b._dvx; b.vel.y += b._dvy; b.vel.z += b._dvz;
            b.angVel.x += b._dwx; b.angVel.y += b._dwy; b.angVel.z += b._dwz;
        }
    }
}

/* ---------- 바깥에서 부르는 두 가지 ---------- */

/**
 * 걸음을 시작할 때, 지난 걸음에 쓴 충격량을 그대로 한 번 넣어 준다.
 * 구조물이 가만히 서 있는 동안은 필요한 힘이 거의 그대로라서,
 * 이렇게 출발하면 남은 어긋남이 거의 없어 몇 번 안 돌고 끝난다.
 * 없으면 매 걸음 중력이 조금씩 새어 나가 구조물이 서서히 가라앉는다.
 */
function warmStart(sys) {
    const rows = sys.rows, m = rows.length;
    if (m === 0) return;
    const x = ensureScratch(m).x;
    for (let k = 0; k < m; k++) {
        const { j, i } = rows[k];
        x[k] = j.lam[i];
    }
    commit(sys, x, false);
}

/**
 * 속도: 이음이 벌어지지 않도록 붙잡는다.
 * 한 걸음 안에서 여러 번 불린다 (사이사이 접촉이 물체를 움직이므로).
 * 그래서 **남은 어긋남만큼만** 더 밀고, 총량은 lam 에 쌓아 간다.
 * 매번 전량을 다시 넣으면 누적값이 0 으로 수렴해 버려
 * "이 피스가 얼마나 힘을 받았나" 를 잃는다.
 */
function solveAll(world, sys, opt = {}) {
    const rows = sys.rows, m = rows.length;
    if (m === 0) return 0;
    const sc = ensureScratch(m);
    const b = sc.b, dx = sc.x;
    dx.fill(0, 0, m);
    residual(sys, 'vel', b);
    /* 남은 어긋남을 **한 번에 다 없애지 않는다.**
     * 접촉은 따로 풀리기 때문에, 이음이 매번 제 몫을 완벽히 처리하면
     * 접촉이 방금 한 일을 그대로 되돌린다. 얇은 부재 위에 무거운 판을
     * 얹으면 둘이 번갈아 밀고 당기며 판이 계속 떤다.
     * 조금씩 양보하면 둘이 같이 수렴한다. */
    const relax = opt.relax !== undefined ? opt.relax : JointSolver.relax;
    if (relax !== 1) for (let k = 0; k < m; k++) b[k] *= relax;
    const its = conjugateGradient(sys, b, dx, opt.maxIter || JointSolver.velIter, opt.tol || 1e-6);
    commit(sys, dx, false);
    for (let k = 0; k < m; k++) {
        const { j, i } = rows[k];
        j.lam[i] += dx[k];
    }
    return its;
}

/** 속도 상태를 찍어 두고 되돌리기 (활성 집합을 바꿔 가며 다시 풀려면 필요하다) */
function snapshot(bodies) {
    return bodies.map(b => ({
        b, vx: b.vel.x, vy: b.vel.y, vz: b.vel.z,
        wx: b.angVel.x, wy: b.angVel.y, wz: b.angVel.z,
    }));
}
function restore(snap) {
    for (const s of snap) {
        s.b.vel.x = s.vx; s.b.vel.y = s.vy; s.b.vel.z = s.vz;
        s.b.angVel.x = s.wx; s.b.angVel.y = s.wy; s.b.angVel.z = s.wz;
    }
}

/**
 * 속도 — 이음과 접촉을 **한꺼번에** 푼다.
 *
 * 왜 한꺼번에 —
 * 재하판 3 kg 이 젓가락 1.9 g 위에 얹히면 질량비가 1600 배다. 번갈아 풀면
 * 접촉은 젓가락의 맨몸 질량만 보고 충격량을 정하니 3 kg 판이 거의 안 멈추고,
 * 이음이 도로 붙잡고, 다시 밀고… 를 되풀이하며 영영 못 따라잡는다.
 *
 * 접촉은 **밀기만 하고 당기지는 못한다.** 연립방정식은 등식만 다루므로
 * "밀고 있는 것" 만 골라 넣고 풀어 본다. 풀고 나서
 *   · 당기는 쪽으로 나온 접촉은 빼고
 *   · 빠져 있었는데 파고들고 있는 접촉은 도로 넣고
 * 목록이 더 안 바뀔 때까지 되풀이한다.
 *
 * **되풀이할 때마다 속도를 원래대로 돌려놓고 처음부터 다시 푼다.**
 * 안 그러면 앞서 빼 버린 접촉이 남긴 자국이 그대로 남아, 아무도 안 받치는데
 * 받치는 줄 알고 지나간다 — 실제로 그래서 부재가 자유낙하했다.
 *
 * @param frictionPass  마찰은 "법선힘의 μ배 안" 이라는 조건이라 연립에 못 넣는다.
 */
function solveVelocity(world, dt, frictionPass, opt = {}) {
    const joints = world.joints.filter(j => !j.broken && j.rows && j.active);

    /* 아직 떨어져 있는(예측) 접촉은 연립에 넣지 않는다.
     * "이만큼보다 빨리 다가오지 마라" 는 부등식인데, 연립은 그걸 등식으로
     * 알아듣고 떨어져 있는 것들을 서로 끌어당긴다. 그건 따로 훑는다. */
    /* 이음에 얽힌 접촉만 연립에 넣는다.
     *
     * 연립으로 푸는 이유는 "가벼운 부재가 이음으로 붙들려 있어서 실제로는
     * 안 비킨다" 를 반영하기 위해서다. 이음이 전혀 없는 짝 — 그냥 쌓아 둔
     * 젓가락 더미 같은 것 — 은 예전 방식이 더 빠르고 결과도 같다.
     * 다 집어넣었더니 젠가 40개가 2.9 → 7.5 ms/걸음 이 됐다. */
    /* 어느 접촉이 연립에 들어갈지는 world.step 이 이미 정해 두었다
     * (워밍 스타트가 그걸 알아야 해서 먼저 정한다). */
    const near = [], apart = [];
    for (const c of world.contacts) {
        if (c.inBlock) { prepareContactRow(c, dt, world); near.push(c); }
        else apart.push(c);          // 연립에 안 들어가는 것은 손대지 않는다
    }
    world.apartContacts = apart;
    world.nearContacts = near;

    // 되돌릴 수 있게 지금 속도를 찍어 둔다
    const all = gatherRows(joints.concat(near));
    const snap = snapshot(all.bodies);

    let active = near.slice();
    let its = 0;
    for (let round = 0; round < (opt.rounds || 6); round++) {
        restore(snap);
        const sys = gatherRows(joints.concat(active));
        const rows = sys.rows, m = rows.length;
        if (!m) break;

        const sc = ensureScratch(m);
        const b = sc.b, x = sc.x;
        // 지난 답에서 출발한다 (총량을 바로 푼다)
        for (let k = 0; k < m; k++) x[k] = rows[k].j.lam[rows[k].i];
        commit(sys, x, false);
        residual(sys, 'vel', b);
        const dx = new Float64Array(m);
        its += conjugateGradient(sys, b, dx,
            round === 0 ? (opt.maxIter || JointSolver.velIter) : JointSolver.velIterMore, JointSolver.velTol);
        commit(sys, dx, false);
        for (let k = 0; k < m; k++) {
            rows[k].j.lam[rows[k].i] = x[k] + dx[k];
        }
        if (JointSolver.debug) {
            let bn = 0, dn = 0, cn = 0, cl = 0;
            for (let k = 0; k < m; k++) { bn += b[k]*b[k]; dn += dx[k]*dx[k];
                if (rows[k].j.kind === 'contact') { cn++; cl += Math.abs(rows[k].j.lam[0]); } }
            console.log('      라운드' + round + ' 행 ' + m + '(접촉' + cn + ') CG ' + its
                + '  잔차놈 ' + Math.sqrt(bn).toExponential(2)
                + '  풀린놈 ' + Math.sqrt(dn).toExponential(2)
                + '  접촉람다합 ' + cl.toExponential(2));
        }

        /* 목록을 다시 짠다 */
        const next = [];
        let changed = false;
        for (const c of near) {
            const was = active.includes(c);
            let keep;
            if (was) {
                keep = c.lam[0] >= 0;                 // 당기고 있으면 뺀다
            } else {
                // 빠져 있었는데 파고들고 있으면 도로 넣는다
                const va = Body.pointVelocity(c.a, V3.add(c.a.pos, c.ra));
                const vb = Body.pointVelocity(c.b, V3.add(c.b.pos, c.rb));
                keep = V3.dot(V3.sub(vb, va), c.normal) < c.want - 1e-6;
            }
            if (keep !== was) changed = true;
            if (keep) next.push(c); else c.lam[0] = 0;
        }
        active = next;
        if (!changed) break;
    }

    /* 목록이 정해졌으면, 이제 **다듬는다.**
     * 사이사이 마찰과 예측 접촉이 속도를 바꾸므로, 그때마다 남은 어긋남을
     * 조금씩 더 없앤다. 이 단계가 없으면 (목록이 한 번에 정해지는 경우)
     * 딱 한 번만 풀고 끝나서, 가새 넣은 트러스가 35 mm 씩 처졌다. */
    const sys = gatherRows(joints.concat(active));
    const rows = sys.rows, m = rows.length;
    /* 연립에 넣을 게 없으면(이음이 없는 젓가락 더미 같은 것) 예전 방식만
     * 남는다. 그때는 그쪽을 넉넉히 돌려 줘야 한다 — 한 번만 돌렸더니
     * 바닥에 놓인 젓가락이 4.6 mm 흐르고 젠가가 무너졌다. */
    const polish = m ? (opt.polish || 8) : (opt.rounds || 20);
    for (let pass = 0; pass < polish; pass++) {
        for (const c of near) c.nImpulse = Math.max(0, c.lam[0]);
        if (frictionPass) frictionPass();
        if (!m) continue;
        const sc = ensureScratch(m);
        const b = sc.b, dx = sc.x;
        dx.fill(0, 0, m);
        residual(sys, 'vel', b);
        its += conjugateGradient(sys, b, dx, JointSolver.velIterMore, JointSolver.velTol);
        commit(sys, dx, false);
        for (let k = 0; k < m; k++) {
            const r = rows[k];
            r.j.lam[r.i] += dx[k];
            // 접촉은 당기지 못한다
            if (r.j.kind === 'contact' && r.j.lam[r.i] < 0) {
                commit(gatherRows([r.j]), new Float64Array([-r.j.lam[r.i]]), false);
                r.j.lam[r.i] = 0;
            }
        }
    }

    for (const c of near) c.nImpulse = Math.max(0, c.lam[0]);
    return its;
}

/**
 * 위치: 벌어진 이음을 당겨 붙이고, 파고든 접촉을 밀어낸다 — **같이**.
 * 속도가 아니라 위치를 직접 옮기므로 에너지가 만들어지지 않는다.
 *
 * 접촉은 미는 것만 할 수 있다(당길 수는 없다). 그래서 파고든 것만 골라
 * 식에 넣고, 풀고 나서 "당기는 쪽" 으로 나온 접촉은 빼고 다시 푼다.
 */
function correctAll(world, sys, gain = 0.9, opt = {}) {
    const m = sys.rows.length;
    if (m === 0) return 0;
    for (const j of world.joints) {
        if (j.broken || !j.rows) continue;
        j.posErr = V3.mul(V3.sub(Body.toWorld(j.b, j.localB),
                                 Body.toWorld(j.a, j.localA)), gain);
        j.angErr = V3.mul(Joint.angleError(j), gain);
    }
    const sc = ensureScratch(m);
    const b = sc.b, x = sc.x;
    x.fill(0, 0, m);
    residual(sys, 'pos', b);
    const its = conjugateGradient(sys, b, x, opt.maxIter || JointSolver.posIter, opt.tol || 1e-4);
    commit(sys, x, true);
    return its;
}

const JointSolver = { gatherRows, warmStart, solveAll, correctAll, prepareContactRow, solveVelocity,
    relax: 1.0,

    /* 반복 예산.
     *
     * 위치 보정(posIter)은 넉넉할수록 좋다 — 60 → 150 으로 올리니
     * 6 kg 재하에서 주저앉음이 21 mm → 7 mm 로 줄었다.
     *
     * 속도 풀이(velIter)는 **넉넉하다고 좋은 게 아니다.** 접촉은 따로 풀리기
     * 때문에, 이음이 매번 제 몫을 너무 완벽히 처리하면 접촉이 방금 한 일을
     * 그만큼 세게 되돌린다. 120 → 150 으로 올렸더니 오히려 나빠졌다. */
    /* 목표 오차. 작은 구조물에서는 이 값에 닿아 일찍 끝나지만,
     * 부재 서른 개가 넘어가면 아래 반복 상한에 먼저 걸린다
     * (1e-6 부터 1e-3 까지 바꿔 봐도 반복 횟수가 606회로 같았다).
     * 그러니 큰 구조물의 정확도를 정하는 것은 사실상 상한 쪽이다. */
    velTol: 1e-6,
    velIter: 120,        // 걸음의 첫 풀이
    /* 그 뒤 손보기. 24 로 뒀더니 가새 넣은 트러스가 15.85 mm 눌린 채로
     * 남았다 — 접촉이 매번 바꿔 놓은 만큼을 다 못 따라잡았기 때문이다.
     * 60 으로 올리니 1.31 mm 로 잡혔다. */
    velIterMore: 60,
    posIter: 150,        // 위치 보정
};

if (typeof window !== 'undefined') window.JointSolver = JointSolver;
if (typeof module !== 'undefined') module.exports = { JointSolver };
