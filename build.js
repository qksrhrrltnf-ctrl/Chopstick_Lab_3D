/* 파일 하나로 묶기 —  node build.js
 *
 * 교실에서는 인터넷이 없을 수도 있고, 학생에게 폴더째 주기도 번거롭다.
 * HTML 하나만 주면 더블클릭으로 열린다.
 */
const fs = require('fs');
const path = require('path');

const ROOT = __dirname;
const OUT = path.join(ROOT, 'dist');

const html = fs.readFileSync(path.join(ROOT, 'index.html'), 'utf8');

// <script src="..."> 를 그 파일 내용으로 바꿔 넣는다
const inlined = html.replace(
    /[ \t]*<script src="([^"]+)"><\/script>\r?\n/g,
    (whole, src) => {
        const file = path.join(ROOT, src);
        if (!fs.existsSync(file)) {
            console.log('  ! 없는 파일: ' + src);
            return whole;
        }
        const code = fs.readFileSync(file, 'utf8');
        return '<script>\n/* ===== ' + src + ' ===== */\n' + code + '\n</script>\n';
    });

if (inlined.includes('<script src=')) {
    console.log('  ! 아직 바깥 파일을 부르고 있습니다.');
    process.exit(1);
}

fs.mkdirSync(OUT, { recursive: true });
const name = '나무젓가락트러스실험실.html';
fs.writeFileSync(path.join(OUT, name), inlined, 'utf8');
fs.writeFileSync(path.join(OUT, 'index.html'), inlined, 'utf8');

const kb = (Buffer.byteLength(inlined, 'utf8') / 1024).toFixed(0);
console.log('dist/' + name + '  (' + kb + ' KB)');
console.log('dist/index.html      (같은 내용 — 웹으로 띄울 때)');
