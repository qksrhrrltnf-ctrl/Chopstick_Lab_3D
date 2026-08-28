/* 전체 시험 한 번에 */
const { execFileSync } = require('child_process');
const path = require('path');
const files = ['test_physics.js', 'test_joint.js', 'test_ratio.js',
               'test_load.js', 'test_lab.js', 'test_audit.js', 'test_browser.js'];
let bad = 0;
for (const f of files) {
    console.log('\n' + '#'.repeat(56));
    console.log('#  ' + f);
    console.log('#'.repeat(56));
    try {
        console.log(execFileSync(process.execPath, [path.join(__dirname, f)],
            { encoding: 'utf8' }));
    } catch (e) {
        console.log(e.stdout || '');
        console.log(e.stderr || '');
        bad++;
    }
}
console.log(bad ? '\n실패한 묶음 ' + bad + '개' : '\n전부 통과');
process.exit(bad ? 1 : 0);
