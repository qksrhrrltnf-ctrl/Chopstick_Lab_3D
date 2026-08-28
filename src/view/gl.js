/* =========================================================================
 *  gl.js — 화면에 그리기
 * -------------------------------------------------------------------------
 *  그릴 것은 직육면체뿐이다. 젓가락도, 재하판도, 추도, 지그도.
 *  그래서 상자 하나를 만들어 두고 위치·크기·색만 바꿔 가며 여러 번 그린다.
 *
 *  피스가 받는 힘을 **색으로** 보여 주는 게 이 화면의 핵심이다.
 *  학생이 "여기가 제일 위험하다" 를 눈으로 알아야 설계를 고칠 수 있다.
 * ======================================================================= */

const VERT = `
attribute vec3 aPos;
attribute vec3 aNormal;
uniform mat4 uProj;
uniform mat4 uView;
uniform mat4 uModel;
uniform mat3 uNormalMat;
varying vec3 vNormal;
varying vec3 vWorld;
void main() {
    vec4 world = uModel * vec4(aPos, 1.0);
    vWorld = world.xyz;
    vNormal = normalize(uNormalMat * aNormal);
    gl_Position = uProj * uView * world;
}`;

const FRAG = `
precision mediump float;
uniform vec3 uColor;
uniform float uAlpha;
uniform vec3 uEye;
varying vec3 vNormal;
varying vec3 vWorld;
void main() {
    vec3 n = normalize(vNormal);
    // 위에서 비스듬히 오는 빛 하나 + 반대쪽에서 약하게 채워 주는 빛 하나
    vec3 key  = normalize(vec3(0.4, 1.0, 0.6));
    vec3 fill = normalize(vec3(-0.6, 0.3, -0.5));
    float d = max(dot(n, key), 0.0) * 0.75 + max(dot(n, fill), 0.0) * 0.2 + 0.28;
    // 모서리를 살짝 밝혀 상자끼리 구분되게
    vec3 v = normalize(uEye - vWorld);
    float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0) * 0.18;
    gl_FragColor = vec4(uColor * d + rim, uAlpha);
}`;

/** 단위 상자 (±1). 면마다 법선이 달라야 해서 꼭짓점을 나눠 갖는다 */
function boxGeometry() {
    const faces = [
        // [법선, 네 꼭짓점]
        [[ 0, 0, 1], [[-1,-1, 1],[ 1,-1, 1],[ 1, 1, 1],[-1, 1, 1]]],
        [[ 0, 0,-1], [[ 1,-1,-1],[-1,-1,-1],[-1, 1,-1],[ 1, 1,-1]]],
        [[ 1, 0, 0], [[ 1,-1, 1],[ 1,-1,-1],[ 1, 1,-1],[ 1, 1, 1]]],
        [[-1, 0, 0], [[-1,-1,-1],[-1,-1, 1],[-1, 1, 1],[-1, 1,-1]]],
        [[ 0, 1, 0], [[-1, 1, 1],[ 1, 1, 1],[ 1, 1,-1],[-1, 1,-1]]],
        [[ 0,-1, 0], [[-1,-1,-1],[ 1,-1,-1],[ 1,-1, 1],[-1,-1, 1]]],
    ];
    const pos = [], nrm = [], idx = [];
    for (const [n, quad] of faces) {
        const base = pos.length / 3;
        for (const p of quad) { pos.push(p[0], p[1], p[2]); nrm.push(n[0], n[1], n[2]); }
        idx.push(base, base+1, base+2, base, base+2, base+3);
    }
    return {
        pos: new Float32Array(pos),
        nrm: new Float32Array(nrm),
        idx: new Uint16Array(idx),
    };
}

function compile(gl, type, src) {
    const sh = gl.createShader(type);
    gl.shaderSource(sh, src);
    gl.compileShader(sh);
    if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
        throw new Error('셰이더 오류: ' + gl.getShaderInfoLog(sh));
    }
    return sh;
}

function makeRenderer(canvas) {
    /* preserveDrawingBuffer: 그린 결과를 다음 프레임까지 남겨 둔다.
     * 이게 없으면 화면을 넘긴 뒤 readPixels 가 검은 화면을 돌려줘서,
     * "정말 그려졌는가" 를 확인할 방법이 없다. */
    const gl = canvas.getContext('webgl',
        { antialias: true, alpha: false, preserveDrawingBuffer: true });
    if (!gl) throw new Error('이 브라우저에서 WebGL 을 쓸 수 없습니다.');

    const prog = gl.createProgram();
    gl.attachShader(prog, compile(gl, gl.VERTEX_SHADER, VERT));
    gl.attachShader(prog, compile(gl, gl.FRAGMENT_SHADER, FRAG));
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
        throw new Error('셰이더 연결 오류: ' + gl.getProgramInfoLog(prog));
    }

    const g = boxGeometry();
    const buf = {
        pos: gl.createBuffer(), nrm: gl.createBuffer(), idx: gl.createBuffer(),
    };
    gl.bindBuffer(gl.ARRAY_BUFFER, buf.pos);
    gl.bufferData(gl.ARRAY_BUFFER, g.pos, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, buf.nrm);
    gl.bufferData(gl.ARRAY_BUFFER, g.nrm, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, buf.idx);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, g.idx, gl.STATIC_DRAW);

    const loc = {
        aPos: gl.getAttribLocation(prog, 'aPos'),
        aNormal: gl.getAttribLocation(prog, 'aNormal'),
        uProj: gl.getUniformLocation(prog, 'uProj'),
        uView: gl.getUniformLocation(prog, 'uView'),
        uModel: gl.getUniformLocation(prog, 'uModel'),
        uNormalMat: gl.getUniformLocation(prog, 'uNormalMat'),
        uColor: gl.getUniformLocation(prog, 'uColor'),
        uAlpha: gl.getUniformLocation(prog, 'uAlpha'),
        uEye: gl.getUniformLocation(prog, 'uEye'),
    };

    const r = { gl, canvas, prog, buf, loc, count: g.idx.length, eye: V3.zero() };

    r.resize = () => {
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        const w = Math.round(canvas.clientWidth * dpr);
        const h = Math.round(canvas.clientHeight * dpr);
        if (canvas.width !== w || canvas.height !== h) {
            canvas.width = w; canvas.height = h;
        }
        gl.viewport(0, 0, canvas.width, canvas.height);
        return canvas.width / Math.max(1, canvas.height);
    };

    r.begin = (proj, view, eye, bg) => {
        gl.enable(gl.DEPTH_TEST);
        gl.enable(gl.CULL_FACE);
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.clearColor(bg[0], bg[1], bg[2], 1);
        gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

        gl.useProgram(prog);
        gl.bindBuffer(gl.ARRAY_BUFFER, buf.pos);
        gl.enableVertexAttribArray(loc.aPos);
        gl.vertexAttribPointer(loc.aPos, 3, gl.FLOAT, false, 0, 0);
        gl.bindBuffer(gl.ARRAY_BUFFER, buf.nrm);
        gl.enableVertexAttribArray(loc.aNormal);
        gl.vertexAttribPointer(loc.aNormal, 3, gl.FLOAT, false, 0, 0);
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, buf.idx);

        gl.uniformMatrix4fv(loc.uProj, false, proj);
        gl.uniformMatrix4fv(loc.uView, false, view);
        gl.uniform3f(loc.uEye, eye.x, eye.y, eye.z);
        r.eye = eye;
    };

    /**
     * 상자 하나 그리기
     * @param pos {x,y,z} 중심 · half {x,y,z} 반크기 · rot Quat · color [r,g,b] 0~1
     */
    const model = new Float32Array(16);
    const nmat = new Float32Array(9);
    r.box = (pos, half, rot, color, alpha = 1) => {
        const R = Quat.toMat3(rot || Quat.identity());
        // 열 우선 4×4 = 회전 × 크기, 마지막 열이 위치
        model[0] = R[0]*half.x; model[1] = R[1]*half.x; model[2] = R[2]*half.x; model[3] = 0;
        model[4] = R[3]*half.y; model[5] = R[4]*half.y; model[6] = R[5]*half.y; model[7] = 0;
        model[8] = R[6]*half.z; model[9] = R[7]*half.z; model[10]= R[8]*half.z; model[11]= 0;
        model[12]= pos.x; model[13]= pos.y; model[14]= pos.z; model[15]= 1;
        // 크기가 축마다 달라도 법선이 안 틀어지도록 회전만 쓴다
        for (let i = 0; i < 9; i++) nmat[i] = R[i];

        gl.uniformMatrix4fv(loc.uModel, false, model);
        gl.uniformMatrix3fv(loc.uNormalMat, false, nmat);
        gl.uniform3f(loc.uColor, color[0], color[1], color[2]);
        gl.uniform1f(loc.uAlpha, alpha);
        gl.drawElements(gl.TRIANGLES, r.count, gl.UNSIGNED_SHORT, 0);
    };

    return r;
}

/* ---------- 카메라 ---------- */

/** 원근 투영 (열 우선) */
function perspective(fovy, aspect, near, far) {
    const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
    return new Float32Array([
        f / aspect, 0, 0, 0,
        0, f, 0, 0,
        0, 0, (far + near) * nf, -1,
        0, 0, 2 * far * near * nf, 0,
    ]);
}

/** 한 점을 바라보는 시선 (열 우선) */
function lookAt(eye, target, up) {
    const z = V3.unit(V3.sub(eye, target));
    const x = V3.unit(V3.cross(up, z));
    const y = V3.cross(z, x);
    return new Float32Array([
        x.x, y.x, z.x, 0,
        x.y, y.y, z.y, 0,
        x.z, y.z, z.z, 0,
        -V3.dot(x, eye), -V3.dot(y, eye), -V3.dot(z, eye), 1,
    ]);
}

/**
 * 궤도 카메라 — 가운데를 중심으로 돌려 보고 확대한다.
 * 위아래로 뒤집히지 않게 각도를 막아 둔다 (뒤집히면 조작이 헷갈린다).
 */
function makeCamera(target = { x: 0, y: 0.08, z: 0 }) {
    return {
        target: V3.copy(target),
        yaw: -0.7, pitch: 0.30, dist: 0.46,
        fov: 45 * Math.PI / 180,
        eye() {
            const cp = Math.cos(this.pitch);
            return V3.add(this.target, {
                x: this.dist * cp * Math.sin(this.yaw),
                y: this.dist * Math.sin(this.pitch),
                z: this.dist * cp * Math.cos(this.yaw),
            });
        },
        orbit(dx, dy) {
            this.yaw -= dx * 0.008;
            this.pitch = Math.max(-1.45, Math.min(1.45, this.pitch + dy * 0.008));
        },
        pan(dx, dy) {
            // 화면에서 끄는 대로 따라오게, 화면 축을 월드로 바꿔서 옮긴다
            const e = this.eye();
            const fwd = V3.unit(V3.sub(this.target, e));
            const right = V3.unit(V3.cross(fwd, { x: 0, y: 1, z: 0 }));
            const up = V3.cross(right, fwd);
            const k = this.dist * 0.0016;
            V3.addScaled(this.target, right, -dx * k);
            V3.addScaled(this.target, up, dy * k);
        },
        zoom(delta) {
            this.dist = Math.max(0.06, Math.min(3, this.dist * Math.exp(delta * 0.0013)));
        },
        matrices(aspect) {
            const eye = this.eye();
            return {
                proj: perspective(this.fov, aspect, 0.005, 20),
                view: lookAt(eye, this.target, { x: 0, y: 1, z: 0 }),
                eye,
            };
        },
    };
}

const View = { make: makeRenderer, camera: makeCamera, perspective, lookAt };

if (typeof window !== 'undefined') window.View = View;
if (typeof module !== 'undefined') module.exports = { View };
