/* =========================================================================
 *  pick.js — 화면에서 집기
 * -------------------------------------------------------------------------
 *  마우스가 가리키는 곳에서 화면 안쪽으로 광선을 하나 쏘고,
 *  그 광선이 젓가락(직육면체)에 맞는지 본다.
 *
 *  상자는 제 좌표계에서 보면 축에 나란한 상자다.
 *  그러니 광선을 상자의 좌표계로 옮겨 놓고 재면 계산이 아주 단순해진다.
 * ======================================================================= */

/** 화면 좌표(픽셀) → 월드 광선 */
function rayFromScreen(cam, aspect, px, py, width, height) {
    const eye = cam.eye();
    const fwd = V3.unit(V3.sub(cam.target, eye));
    const right = V3.unit(V3.cross(fwd, { x: 0, y: 1, z: 0 }));
    const up = V3.cross(right, fwd);

    // 화면 가운데가 (0,0), 오른쪽·위가 +
    const ndcX = (px / width) * 2 - 1;
    const ndcY = 1 - (py / height) * 2;
    const t = Math.tan(cam.fov / 2);

    const dir = V3.unit(V3.add(fwd, V3.add(
        V3.mul(right, ndcX * t * aspect),
        V3.mul(up, ndcY * t))));
    return { origin: eye, dir };
}

/**
 * 광선과 상자가 만나는 가장 가까운 거리. 안 맞으면 Infinity.
 * @param box {pos, half, rot}
 */
function rayBox(ray, box) {
    // 광선을 상자 좌표계로
    const o = Quat.rotateInv(box.rot, V3.sub(ray.origin, box.pos));
    const d = Quat.rotateInv(box.rot, ray.dir);
    let tmin = -Infinity, tmax = Infinity;

    for (const ax of ['x', 'y', 'z']) {
        const h = box.half[ax];
        if (Math.abs(d[ax]) < 1e-12) {
            // 이 축과 나란히 지나간다 — 상자 밖이면 영영 안 만난다
            if (o[ax] < -h || o[ax] > h) return Infinity;
            continue;
        }
        let t1 = (-h - o[ax]) / d[ax];
        let t2 = ( h - o[ax]) / d[ax];
        if (t1 > t2) { const s = t1; t1 = t2; t2 = s; }
        if (t1 > tmin) tmin = t1;
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) return Infinity;
    }
    if (tmax < 0) return Infinity;          // 뒤쪽
    return tmin >= 0 ? tmin : tmax;         // 안에서 시작했으면 나가는 쪽
}

/** 광선과 수평면 y = h 가 만나는 점. 안 만나면 null */
function rayPlaneY(ray, h) {
    if (Math.abs(ray.dir.y) < 1e-9) return null;
    const t = (h - ray.origin.y) / ray.dir.y;
    if (t < 0) return null;
    return V3.addScaled(V3.copy(ray.origin), ray.dir, t);
}

/** 젓가락 목록에서 가장 앞에 있는 것 집기 */
function pickStick(lab, ray) {
    let best = null, bestT = Infinity;
    for (const s of lab.sticks) {
        const t = rayBox(ray, { pos: s.pos, half: Lab.halfOf(s), rot: s.rot });
        if (t < bestT) { bestT = t; best = s; }
    }
    return best ? { stick: best, t: bestT,
                    point: V3.addScaled(V3.copy(ray.origin), ray.dir, bestT) } : null;
}

const Pick = { rayFromScreen, rayBox, rayPlaneY, pickStick };

if (typeof window !== 'undefined') window.Pick = Pick;
if (typeof module !== 'undefined') module.exports = { Pick };
