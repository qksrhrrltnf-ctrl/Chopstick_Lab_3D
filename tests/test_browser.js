/* 진짜 브라우저에서 열어 본다.
 *
 * 콘솔 오류가 하나라도 있으면 실패다 — "오류 없이" 가 목표니까.
 * 그리고 **화면에 실제로 그려졌는지**(빈 화면이 아닌지)까지 본다.
 * 셰이더가 조용히 실패하면 아무것도 안 그려지는데, 오류는 안 나기 때문이다.
 *
 * 크롬이 없으면 건너뛴다 (실패로 치지 않는다).
 */
const fs = require('fs');
const os = require('os');
const path = require('path');
const { spawnSync } = require('child_process');

const ROOT = path.join(__dirname, '..');

const CANDIDATES = [
    'C:/Program Files/Google/Chrome/Application/chrome.exe',
    'C:/Program Files (x86)/Google/Chrome/Application/chrome.exe',
    'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe',
    'C:/Program Files/Microsoft/Edge/Application/msedge.exe',
    '/usr/bin/google-chrome', '/usr/bin/chromium',
    '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
];
const browser = CANDIDATES.find(p => { try { return fs.statSync(p).isFile(); } catch { return false; } });
if (!browser) {
    console.log('  브라우저를 찾지 못해 건너뜁니다 (Chrome 또는 Edge 필요).');
    process.exit(0);
}

/* ---------- 페이지 안에서 돌릴 검사 ---------- */
const PROBE = `
<pre id="smoke-out" style="position:fixed;left:0;top:0;z-index:9;background:#fff;color:#000;font:12px monospace;padding:8px;white-space:pre-wrap">시작 안 함</pre>
<script>
(function () {
  var lines = [], pass = 0, fail = 0, errs = [];
  window.addEventListener('error', function (e) {
    errs.push(e.message + ' @' + String(e.filename||'').split('/').pop() + ':' + e.lineno);
  });
  window.addEventListener('unhandledrejection', function (e) { errs.push('promise: ' + e.reason); });
  var realErr = console.error;
  console.error = function () { errs.push('console: ' + [].join.call(arguments, ' ')); realErr.apply(console, arguments); };

  function ok(label, cond, detail) {
    if (cond) { pass++; lines.push('PASS  ' + label); }
    else { fail++; lines.push('FAIL  ' + label + (detail !== undefined ? '  -> ' + detail : '')); }
  }
  function note(s) { lines.push('      ' + s); }
  function show() {
    document.getElementById('smoke-out').textContent =
      lines.join('\\n') + '\\n---\\nPASS ' + pass + ' / FAIL ' + fail;
  }

  /** 화면이 정말 칠해졌는가 — 배경 말고 다른 픽셀이 얼마나 되나 */
  function litPercent() {
    var gl = App.view.gl, W = gl.drawingBufferWidth, H = gl.drawingBufferHeight;
    var px = new Uint8Array(W * H * 4);
    gl.readPixels(0, 0, W, H, gl.RGBA, gl.UNSIGNED_BYTE, px);
    var lit = 0;
    for (var i = 0; i < px.length; i += 4) {
      if (px[i] > 45 || px[i+1] > 45 || px[i+2] > 45) lit++;
    }
    return 100 * lit / (W * H);
  }

  /** 화면 갱신을 기다리지 않고 직접 시간을 흘려보낸다 */
  function run(seconds) {
    var n = Math.round(seconds * 60);
    for (var i = 0; i < n; i++) App.tick(1 / 60);
  }

  var steps = [
    function () {
      App.tick(0);
      ok('구조물이 실려 있다', App.lab.sticks.length === 12 && App.lab.screws.length > 0,
         '젓가락 ' + App.lab.sticks.length + ' · 피스 ' + App.lab.screws.length);
      ok('WebGL 이 살아 있다', !!App.view && !App.view.gl.isContextLost());
      var p = litPercent();
      ok('화면에 실제로 그려진다', p > 1, p.toFixed(2) + '%');
      note('그려진 픽셀 ' + p.toFixed(2) + '%');

      /* 부재를 정확히 겨냥해서 그게 집히는지 본다.
       * (탑은 속이 비어 있어서 화면 한가운데를 쏘면 아무것도 안 맞는다) */
      var wrong = 0, aimed = 0;
      for (var k = 0; k < App.lab.sticks.length; k++) {
        var want = App.lab.sticks[k];
        var eye = App.cam.eye();
        var hit = Pick.pickStick(App.lab,
          { origin: eye, dir: V3.unit(V3.sub(want.pos, eye)) });
        aimed++;
        // 가려져 있을 수 있으니 "뭔가는 맞아야 한다" 까지만 본다
        if (!hit) wrong++;
      }
      ok('겨냥한 부재가 집힌다', wrong === 0, (aimed - wrong) + '/' + aimed);
      note('겨냥 집기 ' + (aimed - wrong) + '/' + aimed);

      // 돌려보기 — 카메라가 실제로 움직이나
      var before = App.cam.yaw;
      App.cam.orbit(60, 0);
      ok('카메라가 돌아간다', Math.abs(App.cam.yaw - before) > 0.1);
      App.cam.yaw = before;
    },
    function () {
      /* 키보드로 옮기기 — 진짜 키 이벤트를 쏴 본다 */
      var key = function (k, mods) {
        mods = mods || {};
        window.dispatchEvent(new KeyboardEvent('keydown', {
          key: k, bubbles: true, cancelable: true,
          ctrlKey: !!mods.ctrl, shiftKey: !!mods.shift }));
      };
      var s = App.lab.sticks[0];
      App.lab.selected = s;
      var p0 = { x: s.pos.x, y: s.pos.y, z: s.pos.z };

      key('ArrowRight');
      var moved = { x: s.pos.x - p0.x, y: s.pos.y - p0.y, z: s.pos.z - p0.z };
      ok('→ 는 바닥면에서 2 mm 옮긴다',
         Math.abs(moved.y) < 1e-9 && Math.abs(Math.hypot(moved.x, moved.z) - 0.002) < 1e-9,
         '(' + (moved.x*1000).toFixed(1) + ', ' + (moved.y*1000).toFixed(1)
         + ', ' + (moved.z*1000).toFixed(1) + ') mm');

      key('ArrowLeft');
      ok('← 는 되돌아온다', V3.dist(s.pos, p0) < 1e-9,
         (V3.dist(s.pos, p0) * 1000).toFixed(3) + ' mm');

      key('ArrowUp'); key('ArrowDown');
      ok('↑↓ 도 높이를 안 바꾼다', Math.abs(s.pos.y - p0.y) < 1e-9);

      key('ArrowUp', { ctrl: true });
      ok('Ctrl+↑ 는 높이를 2 mm 올린다', Math.abs(s.pos.y - p0.y - 0.002) < 1e-9,
         ((s.pos.y - p0.y) * 1000).toFixed(2) + ' mm');
      key('ArrowDown', { ctrl: true });
      ok('Ctrl+↓ 는 내린다', Math.abs(s.pos.y - p0.y) < 1e-9);

      key('ArrowRight', { shift: true });
      ok('Shift 를 같이 누르면 다섯 칸', Math.abs(V3.dist(s.pos, p0) - 0.010) < 1e-9,
         (V3.dist(s.pos, p0) * 1000).toFixed(1) + ' mm');
      key('ArrowLeft', { shift: true });

      /* 카메라를 반대로 돌리면 같은 키가 반대쪽으로 가야 한다 */
      var before = { x: s.pos.x, z: s.pos.z };
      key('ArrowUp');
      var a = { x: s.pos.x - before.x, z: s.pos.z - before.z };
      key('ArrowDown');
      var yaw0 = App.cam.yaw;
      App.cam.yaw = yaw0 + Math.PI;
      key('ArrowUp');
      var b = { x: s.pos.x - before.x, z: s.pos.z - before.z };
      key('ArrowDown');
      App.cam.yaw = yaw0;
      ok('카메라를 돌리면 ↑ 방향도 따라 돈다',
         Math.abs(a.x + b.x) < 1e-9 && Math.abs(a.z + b.z) < 1e-9,
         '앞 (' + (a.x*1000).toFixed(0) + ',' + (a.z*1000).toFixed(0) + ') → 뒤 ('
         + (b.x*1000).toFixed(0) + ',' + (b.z*1000).toFixed(0) + ')');

      ok('키를 눌러도 제자리로 돌아와 있다', V3.dist(s.pos, p0) < 1e-9);

      /* 숫자를 치는 중에는 부재가 움직이면 안 된다 */
      var input = document.getElementById('f-x');
      if (input) {
        input.focus();
        key('ArrowRight');
        ok('숫자를 치는 중에는 안 움직인다', V3.dist(s.pos, p0) < 1e-9);
        input.blur();
      } else {
        ok('숫자를 치는 중에는 안 움직인다', false, '입력칸을 못 찾음');
      }

      /* D — 지그 판 위에 앉히기 */
      s.pos.y = 0.15;
      key('d');
      ok('D 로 판 위에 앉는다', Math.abs(Lab.lowestOf(s)) < 1e-9,
         (Lab.lowestOf(s) * 1000).toFixed(4) + ' mm');

      /* 판 밑으로는 안 내려간다 */
      for (var i = 0; i < 10; i++) key('ArrowDown', { ctrl: true });
      ok('Ctrl+↓ 로도 판 밑으로 안 내려간다', Lab.lowestOf(s) >= -1e-9,
         (Lab.lowestOf(s) * 1000).toFixed(4) + ' mm');

      /* Ctrl+Z 되돌리기 */
      var n0 = App.lab.sticks.length;
      var before = { x: s.pos.x, y: s.pos.y, z: s.pos.z };
      key('ArrowRight'); key('ArrowRight');
      var moved = App.lab.selected.pos.x !== before.x;
      key('z', { ctrl: true });
      var back = App.lab.selected;
      ok('Ctrl+Z 로 옮긴 것이 되돌아온다',
         moved && Math.abs(back.pos.x - before.x) < 1e-9,
         (back.pos.x * 1000).toFixed(2) + ' → 기대 ' + (before.x * 1000).toFixed(2) + ' mm');

      key('y', { ctrl: true });
      ok('Ctrl+Y 로 다시 간다', Math.abs(App.lab.selected.pos.x - before.x) > 1e-9);
      key('z', { ctrl: true });

      /* 지운 것도 되돌아온다 */
      key('Delete');
      var afterDel = App.lab.sticks.length;
      key('z', { ctrl: true });
      ok('Ctrl+Z 로 지운 젓가락이 되살아난다',
         afterDel === n0 - 1 && App.lab.sticks.length === n0,
         n0 + ' → ' + afterDel + ' → ' + App.lab.sticks.length + '개');

      App.lab.selected = App.lab.sticks[0];
      key('Escape');
      ok('Esc 로 고른 것을 푼다', App.lab.selected === null);

      /* 키보드 시험이 구조물을 조금 건드려 놓았으니 예제를 새로 깐다.
       * 어긋난 채로 재하 시험에 들어가면 구조물이 무너지는데,
       * 그건 재하 시험이 잘못된 게 아니라 시험 순서가 잘못된 것이다. */
      Lab.resetIds();
      App.lab = Lab.make();
      sampleTower(App.lab);
      App.hist = null;
      refreshPanel();

      Panel.setMode('test'); run(1.5);
    },
    function () {
      ok('시험 모드로 넘어간다', App.mode === 'test' && !!App.built && !!App.built.plate);
      Panel.addWeight(); run(1.5);
    },
    function () { Panel.addWeight(); run(1.5); },
    function () {
      ok('추를 두 번 올리면 3 kg', App.load === 3, App.load + ' kg');
      var sink = (App.built.plate.startY - App.built.plate.pos.y) * 1000;
      ok('재하판이 구조물 위에 남아 있다', App.built.plate.pos.y > 0.02,
         '주저앉음 ' + sink.toFixed(1) + ' mm');
      note('주저앉음 ' + sink.toFixed(2) + ' mm');
      var alive = App.lab.screws.filter(function (w) { return !w.broken; });
      var worst = alive.length ? Math.max.apply(null, alive.map(function (w) { return w.force; })) : 0;
      ok('피스가 힘을 받고 있다', worst > 0.1, worst.toFixed(2) + ' N');
      note('가장 센 피스 ' + worst.toFixed(2) + ' N');
      ok('시험 중에도 화면이 그려진다', litPercent() > 1);
      Panel.setMode('design');
    },
    function () {
      ok('설계로 되돌아온다', App.mode === 'design' && App.lab.sticks.length === 12);
      // 되돌아온 구조물이 원래 자리에 있어야 한다 (시험으로 망가진 채면 안 된다)
      var top = Math.max.apply(null, App.lab.sticks.map(function (s) { return s.pos.y; }));
      ok('구조물이 원래대로 돌아온다', top > 0.14, '가장 높은 부재 ' + (top*1000).toFixed(0) + ' mm');

      // 새 젓가락을 놓고 지우는 것까지
      var n0 = App.lab.sticks.length;
      var s = Lab.addStick(App.lab, { pos: { x: 0.05, y: 0.05, z: 0.05 } });
      ok('젓가락을 새로 놓을 수 있다', App.lab.sticks.length === n0 + 1);
      Lab.removeStick(App.lab, s);
      ok('젓가락을 지울 수 있다', App.lab.sticks.length === n0);

      ok('콘솔 오류가 없다', errs.length === 0, errs.join(' | '));
      show();
    },
  ];

  var i = 0;
  (function next() {
    if (i >= steps.length) { show(); return; }
    var fn = steps[i++];
    try { fn(); } catch (e) { fail++; lines.push('FAIL  단계 ' + i + ' 에서 예외: ' + e.message); }
    show();
    setTimeout(next, 60);
  })();
})();
<\/script>`;

/* ---------- 검사 코드를 붙인 사본 만들기 ---------- */
const html = fs.readFileSync(path.join(ROOT, 'index.html'), 'utf8');
const tmpPath = path.join(ROOT, '_smoke.html');
fs.writeFileSync(tmpPath, html.replace('</body>', PROBE + '</body>'), 'utf8');

const profile = fs.mkdtempSync(path.join(os.tmpdir(), 'chop3d-'));
let out = '';
try {
    const r = spawnSync(browser, [
        '--headless=new', '--no-sandbox', '--disable-gpu-sandbox',
        // 그래픽카드 없이도 WebGL 이 돌아가게 (CI·원격에서도 같은 결과)
        '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader',
        '--user-data-dir=' + profile,
        '--window-size=900,650',
        '--virtual-time-budget=12000',
        '--dump-dom',
        'file:///' + tmpPath.replace(/\\/g, '/'),
    ], { encoding: 'utf8', maxBuffer: 64 * 1024 * 1024, timeout: 120000 });
    out = (r.stdout || '') + '\n' + (r.stderr || '');
} finally {
    try { fs.unlinkSync(tmpPath); } catch (_) {}
    try { fs.rmSync(profile, { recursive: true, force: true }); } catch (_) {}
}

/* ---------- 결과 뽑기 ---------- */
const start = out.indexOf('id="smoke-out"');
const block = start >= 0
    ? out.slice(out.indexOf('>', start) + 1, out.indexOf('</pre>', start)) : '';
const text = block.replace(/&lt;/g, '<').replace(/&gt;/g, '>').replace(/&amp;/g, '&').trim();

console.log('\n=== 브라우저에서 열어 보기 ===');
if (!text || text === '시작 안 함') {
    console.log('  FAIL  브라우저에서 결과를 받지 못했습니다.');
    const tail = out.split('\n').filter(l => l.trim() && !l.startsWith('['));
    console.log('  ' + tail.slice(-8).join('\n  '));
    process.exit(1);
}
console.log(text.split('\n').map(l => '  ' + l).join('\n'));
const m = text.match(/PASS (\d+) \/ FAIL (\d+)/);
const fail = m ? parseInt(m[2], 10) : 1;
console.log('\n' + '='.repeat(48));
console.log(m ? 'PASS ' + m[1] + '  /  FAIL ' + m[2] : '결과를 읽지 못했습니다');
process.exit(fail ? 1 : 0);
