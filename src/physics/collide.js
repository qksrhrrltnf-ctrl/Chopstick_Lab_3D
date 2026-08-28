/* =========================================================================
 *  collide.js — 박스끼리의 충돌
 * -------------------------------------------------------------------------
 *  두 직육면체가 겹쳤는지, 겹쳤다면 **어느 방향으로 얼마나** 겹쳤고
 *  **어디서 닿았는지**를 구한다.
 *
 *  방법은 분리축 정리(SAT)다.
 *    · 두 박스의 면 방향 6개 + 모서리 조합 9개 = 15개 축을 본다
 *    · 하나라도 완전히 갈라지는 축이 있으면 안 닿은 것이다
 *    · 전부 겹치면, 가장 얕게 겹친 축이 밀어내야 할 방향이다
 *
 *  닿은 지점은 면끼리 닿았을 때와 모서리끼리 닿았을 때를 나눠 구한다.
 *  면끼리는 넓게 닿으므로 여러 점이 나오고 — 그래야 쌓아 놓은 것이
 *  넘어지지 않고 버틴다.
 * ======================================================================= */

/** 축 방향으로 박스가 뻗은 길이 (중심에서) */
function extentOn(b, R, axis) {
    return Math.abs(V3.dot(V3.of(R[0], R[1], R[2]), axis)) * b.half.x
         + Math.abs(V3.dot(V3.of(R[3], R[4], R[5]), axis)) * b.half.y
         + Math.abs(V3.dot(V3.of(R[6], R[7], R[8]), axis)) * b.half.z;
}

/** 국소 축 세 개를 월드 벡터로 */
function axesOf(R) {
    return [
        { x: R[0], y: R[1], z: R[2] },
        { x: R[3], y: R[4], z: R[5] },
        { x: R[6], y: R[7], z: R[8] },
    ];
}

/**
 * 두 박스의 충돌.
 *
 * margin 을 주면 **아직 닿지 않았어도** 그만큼 가까우면 접촉으로 돌려준다.
 * 이렇게 미리 잡아 두면, 빠르게 떨어지는 물체를 닿기 전에 멈출 수 있어
 * 얇은 막대를 뚫고 지나가거나 깊이 박히는 일이 없다.
 *
 * @returns {null | {normal, depth, points:[{point, depth}]}}
 *          depth 가 양수면 파고든 깊이, 음수면 아직 떨어진 거리다.
 *          normal 은 A 에서 B 로 향한다.
 */
function collideBoxBox(A, B, margin = 0) {
    const RA = Quat.toMat3(A.rot), RB = Quat.toMat3(B.rot);
    const axA = axesOf(RA), axB = axesOf(RB);
    const d = V3.sub(B.pos, A.pos);

    let best = { depth: Infinity, score: Infinity, axis: null, kind: '', ia: -1, ib: -1 };

    /* 면 방향 축을 살짝 우대한다. 얇은 막대는 면끼리 닿는 것이 정상인데,
     * 수치 오차 때문에 모서리 축이 아주 근소하게 이길 때가 있어
     * 접촉점이 하나로 줄고 쌓아 놓은 것이 흔들린다. */
    const FACE_BONUS = 1e-4;

    const test = (axis, kind, ia, ib) => {
        const L2 = V3.lenSq(axis);
        if (L2 < 1e-12) return true;                 // 평행한 모서리 — 이 축은 건너뛴다
        const n = V3.mul(axis, 1 / Math.sqrt(L2));
        const overlap = extentOn(A, RA, n) + extentOn(B, RB, n) - Math.abs(V3.dot(d, n));
        if (overlap <= -margin) return false;        // 여유 거리보다 멀다 → 볼 것 없음
        // 더 작은 score 가 이긴다 → 모서리 축에 **벌점**을 줘서 면이 먼저 뽑히게 한다
        const score = overlap + (kind === 'edge' ? FACE_BONUS : 0);
        if (score < best.score) {
            best = {
                depth: overlap,
                axis: V3.dot(d, n) < 0 ? V3.neg(n) : n,   // 언제나 A → B
                kind, ia, ib,
                score,
            };
        }
        return true;
    };

    for (let i = 0; i < 3; i++) if (!test(axA[i], 'faceA', i, -1)) return null;
    for (let i = 0; i < 3; i++) if (!test(axB[i], 'faceB', -1, i)) return null;
    for (let i = 0; i < 3; i++) {
        for (let j = 0; j < 3; j++) {
            if (!test(V3.cross(axA[i], axB[j]), 'edge', i, j)) return null;
        }
    }
    if (!best.axis) return null;

    best.margin = margin;
    const points = (best.kind === 'edge')
        ? edgeContact(A, B, axA, axB, best)
        : faceContact(A, B, RA, RB, axA, axB, best);

    if (!points.length) return null;
    return { normal: best.axis, depth: best.depth, points };
}

/* ---------------------- 면끼리 닿았을 때 ---------------------- */

/** 축 방향으로 가장 멀리 나간 면의 네 꼭짓점 (월드) */
function faceOf(b, R, ax, axisIndex, sign) {
    const h = [b.half.x, b.half.y, b.half.z];
    const u = ax[axisIndex];
    // 면 위의 두 방향
    const i1 = (axisIndex + 1) % 3, i2 = (axisIndex + 2) % 3;
    const v = ax[i1], w = ax[i2];
    const c = V3.addScaled(V3.copy(b.pos), u, sign * h[axisIndex]);
    const a = h[i1], bb = h[i2];
    return [
        V3.add(V3.add(c, V3.mul(v,  a)), V3.mul(w,  bb)),
        V3.add(V3.add(c, V3.mul(v,  a)), V3.mul(w, -bb)),
        V3.add(V3.add(c, V3.mul(v, -a)), V3.mul(w, -bb)),
        V3.add(V3.add(c, V3.mul(v, -a)), V3.mul(w,  bb)),
    ];
}

/** 상대 박스에서 기준면과 가장 마주 보는 면을 고른다 */
function incidentFace(b, R, ax, refNormal) {
    let bestI = 0, bestS = 1, bestDot = Infinity;
    for (let i = 0; i < 3; i++) {
        for (const s of [1, -1]) {
            const dot = V3.dot(V3.mul(ax[i], s), refNormal);
            if (dot < bestDot) { bestDot = dot; bestI = i; bestS = s; }
        }
    }
    return faceOf(b, R, ax, bestI, bestS);
}

/** 다각형을 평면(n·x <= d)으로 자른다 — Sutherland–Hodgman */
function clipToPlane(poly, n, dist) {
    const out = [];
    for (let i = 0; i < poly.length; i++) {
        const a = poly[i], b = poly[(i + 1) % poly.length];
        const da = V3.dot(n, a) - dist;
        const db = V3.dot(n, b) - dist;
        if (da <= 0) out.push(a);
        if ((da > 0) !== (db > 0)) {
            const t = da / (da - db);
            out.push(V3.add(a, V3.mul(V3.sub(b, a), t)));
        }
    }
    return out;
}

function faceContact(A, B, RA, RB, axA, axB, best) {
    // 기준면은 더 얕게 겹친 쪽의 면
    const aIsRef = best.kind === 'faceA';
    const refBody = aIsRef ? A : B;
    const incBody = aIsRef ? B : A;
    const refR    = aIsRef ? RA : RB;
    const incR    = aIsRef ? RB : RA;
    const refAx   = aIsRef ? axA : axB;
    const incAx   = aIsRef ? axB : axA;
    const idx     = aIsRef ? best.ia : best.ib;

    // 기준면 바깥 법선 (상대 쪽을 향하도록)
    const toOther = V3.sub(incBody.pos, refBody.pos);
    const sign = V3.dot(refAx[idx], toOther) >= 0 ? 1 : -1;
    const refN = V3.mul(refAx[idx], sign);

    const refFace = faceOf(refBody, refR, refAx, idx, sign);
    let poly = incidentFace(incBody, incR, incAx, refN);

    // 기준면의 옆면 네 개로 잘라낸다
    const h = [refBody.half.x, refBody.half.y, refBody.half.z];
    for (const k of [(idx + 1) % 3, (idx + 2) % 3]) {
        for (const s of [1, -1]) {
            const n = V3.mul(refAx[k], s);
            const dist = V3.dot(n, refBody.pos) + h[k];
            poly = clipToPlane(poly, n, dist);
            if (!poly.length) return [];
        }
    }

    // 기준면 근처의 점을 접촉으로 본다 (여유 거리 안이면 아직 떨어져 있어도 잡는다)
    const planeD = V3.dot(refN, refFace[0]);
    const keep = (best.margin || 0) + 1e-6;
    const pts = [];
    for (const p of poly) {
        const sep = V3.dot(refN, p) - planeD;
        if (sep > keep) continue;
        pts.push({ point: p, depth: -sep });
    }
    // 너무 많으면 깊은 것 4개만 (충분하고 안정적이다)
    if (pts.length > 4) {
        pts.sort((a, b) => b.depth - a.depth);
        pts.length = 4;
    }
    return pts;
}

/* ---------------------- 모서리끼리 닿았을 때 ---------------------- */

/** 축 방향으로 가장 멀리 나간 모서리 (두 끝점) */
function supportEdge(b, ax, dir) {
    const h = [b.half.x, b.half.y, b.half.z];
    // 각 축에서 dir 과 같은 쪽 부호를 고른다
    const s = [0, 1, 2].map(i => (V3.dot(ax[i], dir) >= 0 ? 1 : -1));
    // dir 과 가장 수직인 축이 모서리 방향
    let edgeAxis = 0, minAbs = Infinity;
    for (let i = 0; i < 3; i++) {
        const a = Math.abs(V3.dot(ax[i], dir));
        if (a < minAbs) { minAbs = a; edgeAxis = i; }
    }
    let c = V3.copy(b.pos);
    for (let i = 0; i < 3; i++) {
        if (i === edgeAxis) continue;
        c = V3.addScaled(c, ax[i], s[i] * h[i]);
    }
    const e = V3.mul(ax[edgeAxis], h[edgeAxis]);
    return [V3.sub(c, e), V3.add(c, e)];
}

/** 두 선분의 가장 가까운 지점 */
function closestOnSegments(p1, p2, q1, q2) {
    const d1 = V3.sub(p2, p1), d2 = V3.sub(q2, q1), r = V3.sub(p1, q1);
    const a = V3.dot(d1, d1), e = V3.dot(d2, d2), f = V3.dot(d2, r);
    let s = 0, t = 0;
    if (a < 1e-12 && e < 1e-12) return { pa: p1, pb: q1 };
    if (a < 1e-12) { t = Math.min(1, Math.max(0, f / e)); }
    else {
        const c = V3.dot(d1, r);
        if (e < 1e-12) { s = Math.min(1, Math.max(0, -c / a)); }
        else {
            const b = V3.dot(d1, d2);
            const den = a*e - b*b;
            s = den > 1e-12 ? Math.min(1, Math.max(0, (b*f - c*e) / den)) : 0;
            t = (b*s + f) / e;
            if (t < 0)      { t = 0; s = Math.min(1, Math.max(0, -c / a)); }
            else if (t > 1) { t = 1; s = Math.min(1, Math.max(0, (b - c) / a)); }
        }
    }
    return { pa: V3.add(p1, V3.mul(d1, s)), pb: V3.add(q1, V3.mul(d2, t)) };
}

function edgeContact(A, B, axA, axB, best) {
    const ea = supportEdge(A, axA, best.axis);
    const eb = supportEdge(B, axB, V3.neg(best.axis));
    const { pa, pb } = closestOnSegments(ea[0], ea[1], eb[0], eb[1]);
    return [{ point: V3.mul(V3.add(pa, pb), 0.5), depth: best.depth }];
}

const Collide = { collideBoxBox, closestOnSegments };

if (typeof window !== 'undefined') window.Collide = Collide;
if (typeof module !== 'undefined') module.exports = { Collide };
