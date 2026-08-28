/* =========================================================================
 *  math3.js — 3차원 수학
 * -------------------------------------------------------------------------
 *  물리 엔진이 쓰는 최소한의 도구만 둔다.
 *    벡터(Vec3) · 회전(Quat) · 3×3 행렬(Mat3)
 *
 *  단위는 전부 **SI**다. 길이 m, 질량 kg, 시간 s.
 *  화면과 사용자에게만 mm·g 로 바꿔 보여 준다.
 * ======================================================================= */

const V3 = {
    of   : (x = 0, y = 0, z = 0) => ({ x, y, z }),
    copy : (a) => ({ x: a.x, y: a.y, z: a.z }),
    zero : () => ({ x: 0, y: 0, z: 0 }),

    add  : (a, b) => ({ x: a.x + b.x, y: a.y + b.y, z: a.z + b.z }),
    sub  : (a, b) => ({ x: a.x - b.x, y: a.y - b.y, z: a.z - b.z }),
    mul  : (a, s) => ({ x: a.x * s,   y: a.y * s,   z: a.z * s   }),
    neg  : (a)    => ({ x: -a.x, y: -a.y, z: -a.z }),

    /** a += b * s  (새 객체를 만들지 않는다 — 물리 루프에서 자주 쓴다) */
    /** 제자리에서 배수 (새로 만들지 않는다) */
    scale(v, s) { v.x *= s; v.y *= s; v.z *= s; return v; },

    addScaled(a, b, s) { a.x += b.x * s; a.y += b.y * s; a.z += b.z * s; return a; },

    dot  : (a, b) => a.x * b.x + a.y * b.y + a.z * b.z,
    cross: (a, b) => ({
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }),
    len   : (a) => Math.sqrt(a.x*a.x + a.y*a.y + a.z*a.z),
    lenSq : (a) => a.x*a.x + a.y*a.y + a.z*a.z,
    dist  : (a, b) => Math.hypot(a.x-b.x, a.y-b.y, a.z-b.z),

    unit(a) {
        const L = Math.sqrt(a.x*a.x + a.y*a.y + a.z*a.z);
        return L > 1e-12 ? { x: a.x/L, y: a.y/L, z: a.z/L } : { x: 0, y: 0, z: 0 };
    },

    /** 성분별 최소·최대 (경계상자에 쓴다) */
    min: (a, b) => ({ x: Math.min(a.x,b.x), y: Math.min(a.y,b.y), z: Math.min(a.z,b.z) }),
    max: (a, b) => ({ x: Math.max(a.x,b.x), y: Math.max(a.y,b.y), z: Math.max(a.z,b.z) }),

    /** a 에 수직인 단위벡터 하나 (아무거나) */
    anyPerp(a) {
        const ax = Math.abs(a.x), ay = Math.abs(a.y), az = Math.abs(a.z);
        const other = (ax < ay && ax < az) ? { x:1,y:0,z:0 }
                    : (ay < az)            ? { x:0,y:1,z:0 }
                                           : { x:0,y:0,z:1 };
        return V3.unit(V3.cross(a, other));
    },

    eq: (a, b, tol = 1e-9) =>
        Math.abs(a.x-b.x) <= tol && Math.abs(a.y-b.y) <= tol && Math.abs(a.z-b.z) <= tol,
};

/* -------------------------------------------------------------------------
 *  Quat — 회전
 *  (x, y, z, w) 순서. 단위 사원수만 다룬다.
 * ---------------------------------------------------------------------- */
const Quat = {
    identity: () => ({ x: 0, y: 0, z: 0, w: 1 }),
    copy    : (q) => ({ x: q.x, y: q.y, z: q.z, w: q.w }),

    /** 축(단위벡터) 둘레로 angle 라디안 */
    fromAxisAngle(axis, angle) {
        const u = V3.unit(axis);
        const h = angle / 2, s = Math.sin(h);
        return { x: u.x*s, y: u.y*s, z: u.z*s, w: Math.cos(h) };
    },

    /** from 방향을 to 방향으로 돌리는 최단 회전 */
    fromTo(from, to) {
        const a = V3.unit(from), b = V3.unit(to);
        const d = V3.dot(a, b);
        if (d > 1 - 1e-9) return Quat.identity();
        if (d < -1 + 1e-9) {
            // 정반대 — 수직인 축 아무거나로 180°
            return Quat.fromAxisAngle(V3.anyPerp(a), Math.PI);
        }
        const c = V3.cross(a, b);
        const q = { x: c.x, y: c.y, z: c.z, w: 1 + d };
        return Quat.unit(q);
    },

    mul(a, b) {
        return {
            x: a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
            y: a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
            z: a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
            w: a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        };
    },

    conj: (q) => ({ x: -q.x, y: -q.y, z: -q.z, w: q.w }),

    unit(q) {
        const L = Math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
        return L > 1e-12 ? { x:q.x/L, y:q.y/L, z:q.z/L, w:q.w/L } : Quat.identity();
    },

    /** 벡터를 이 회전으로 돌린다 */
    rotate(q, v) {
        // v' = v + 2 * cross(q.xyz, cross(q.xyz, v) + q.w * v)
        const tx = 2 * (q.y*v.z - q.z*v.y);
        const ty = 2 * (q.z*v.x - q.x*v.z);
        const tz = 2 * (q.x*v.y - q.y*v.x);
        return {
            x: v.x + q.w*tx + (q.y*tz - q.z*ty),
            y: v.y + q.w*ty + (q.z*tx - q.x*tz),
            z: v.z + q.w*tz + (q.x*ty - q.y*tx),
        };
    },
    /** 반대로 돌린다 (월드 → 물체 국소) */
    rotateInv(q, v) { return Quat.rotate(Quat.conj(q), v); },

    /**
     * 각속도 w 로 dt 만큼 회전을 적분한다.
     * q' = q + 0.5 * (0, w) * q * dt  를 정규화 — 작은 각도에서 충분히 정확하다.
     */
    integrate(q, w, dt) {
        const half = { x: w.x*dt*0.5, y: w.y*dt*0.5, z: w.z*dt*0.5, w: 0 };
        const d = Quat.mul(half, q);
        return Quat.unit({ x: q.x + d.x, y: q.y + d.y, z: q.z + d.z, w: q.w + d.w });
    },

    /** 회전을 3×3 행렬로 (열이 물체의 국소 축) */
    toMat3(q) {
        const { x, y, z, w } = q;
        const x2 = x+x, y2 = y+y, z2 = z+z;
        const xx = x*x2, xy = x*y2, xz = x*z2;
        const yy = y*y2, yz = y*z2, zz = z*z2;
        const wx = w*x2, wy = w*y2, wz = w*z2;
        return [
            1-(yy+zz), xy+wz,     xz-wy,
            xy-wz,     1-(xx+zz), yz+wx,
            xz+wy,     yz-wx,     1-(xx+yy),
        ];
    },
};

/* -------------------------------------------------------------------------
 *  Mat3 — 3×3 행렬 (열 우선: [c0x,c0y,c0z, c1x,...])
 *  관성 텐서와 그 역행렬에 쓴다.
 * ---------------------------------------------------------------------- */
const Mat3 = {
    identity: () => [1,0,0, 0,1,0, 0,0,1],
    diag: (a, b, c) => [a,0,0, 0,b,0, 0,0,c],

    /** 열 i 를 벡터로 */
    col: (m, i) => ({ x: m[i*3], y: m[i*3+1], z: m[i*3+2] }),

    mulVec(m, v) {
        return {
            x: m[0]*v.x + m[3]*v.y + m[6]*v.z,
            y: m[1]*v.x + m[4]*v.y + m[7]*v.z,
            z: m[2]*v.x + m[5]*v.y + m[8]*v.z,
        };
    },

    mul(a, b) {
        const o = new Array(9);
        for (let c = 0; c < 3; c++) {
            for (let r = 0; r < 3; r++) {
                o[c*3+r] = a[r]*b[c*3] + a[3+r]*b[c*3+1] + a[6+r]*b[c*3+2];
            }
        }
        return o;
    },

    transpose: (m) => [m[0],m[3],m[6], m[1],m[4],m[7], m[2],m[5],m[8]],

    add: (a, b) => a.map((v, i) => v + b[i]),
    scale: (m, s) => m.map(v => v * s),

    /** 벡터 v 에 대한 반대칭 행렬 (v × x = skew(v)·x) */
    skew: (v) => [ 0, v.z, -v.y,  -v.z, 0, v.x,   v.y, -v.x, 0 ],

    /** 역행렬. 특이하면 null */
    inverse(m) {
        const a=m[0],b=m[3],c=m[6], d=m[1],e=m[4],f=m[7], g=m[2],h=m[5],i=m[8];
        const A= e*i-f*h, B=-(d*i-f*g), C= d*h-e*g;
        const det = a*A + b*B + c*C;
        if (Math.abs(det) < 1e-18) return null;
        const s = 1/det;
        return [ A*s, B*s, C*s,
                 (c*h-b*i)*s, (a*i-c*g)*s, (b*g-a*h)*s,
                 (b*f-c*e)*s, (c*d-a*f)*s, (a*e-b*d)*s ];
    },

    /**
     * 국소 관성 역텐서를 월드 좌표로:  I⁻¹_world = R · I⁻¹_local · Rᵀ
     */
    rotateInertia(R, invLocalDiag) {
        const I = Mat3.diag(invLocalDiag.x, invLocalDiag.y, invLocalDiag.z);
        return Mat3.mul(Mat3.mul(R, I), Mat3.transpose(R));
    },
};

/* 브라우저 · 테스트 양쪽에서 쓰기 */
if (typeof window !== 'undefined') { window.V3 = V3; window.Quat = Quat; window.Mat3 = Mat3; }
if (typeof module !== 'undefined') { module.exports = { V3, Quat, Mat3 }; }
