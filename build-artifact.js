/* Artifact 로 올릴 판 만들기 —  node build-artifact.js
 *
 * Artifact 는 페이지를 <!doctype html><head></head><body> 안에 넣어 준다.
 * 그래서 그 껍데기는 빼고 알맹이만 남긴다.
 * 그리고 body 대신 우리 컨테이너가 화면을 꽉 채우게 바꾼다 —
 * 바깥 body 가 어떻게 생겼는지 알 수 없기 때문이다.
 */
const fs = require('fs');
const path = require('path');

const ROOT = __dirname;
const src = fs.readFileSync(path.join(ROOT, 'dist', 'index.html'), 'utf8');

const title = (src.match(/<title>([^<]*)<\/title>/) || [])[1] || '나무젓가락 트러스 실험실';
const style = (src.match(/<style>([\s\S]*?)<\/style>/) || [])[1] || '';
const body  = (src.match(/<body[^>]*>([\s\S]*?)<\/body>/) || [])[1] || '';

/* body 에 걸어 둔 것들을 컨테이너로 옮긴다 */
const fixed = style
    .replace('html,body { height:100%; margin:0; }', '')
    .replace(/^body \{[\s\S]*?\}$/m, `#lab {
  position:fixed; inset:0; display:flex; background:var(--bg); color:var(--ink);
  font:14px/1.55 "Malgun Gothic","맑은 고딕","Apple SD Gothic Neo",system-ui,sans-serif;
  -webkit-font-smoothing:antialiased;
}`)
    .replace(/body\[data-mode="test"\]/g, '#lab[data-mode="test"]')
    .replace(/body\[data-mode="design"\]/g, '#lab[data-mode="design"]');

/* document.body.dataset.mode 를 쓰던 곳을 컨테이너로 */
const fixedBody = body
    .replace(/document\.body\.dataset\.mode/g, "document.getElementById('lab').dataset.mode");

const out = `<title>${title}</title>
<style>
${fixed}
</style>
<div id="lab" data-mode="design">
${fixedBody}
</div>
`;

fs.writeFileSync(path.join(ROOT, 'dist', 'artifact.html'), out, 'utf8');
console.log('dist/artifact.html  (' + (Buffer.byteLength(out, 'utf8') / 1024).toFixed(0) + ' KB)');
