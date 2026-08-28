/* CPU 자체 속도를 재서 성능 기준을 보정한다.
 *
 * 성능 시험이 보려는 것은 "엔진이 느려졌나" 이지 "이 컴퓨터가 빠른가" 가 아니다.
 * 그런데 노트북이 절전으로 E코어·기본클럭에 묶이면 **같은 코드**가 4~5배
 * 느리게 나온다. 실측(i7-14650HX · 젓가락 12개 무하중):
 *
 *   P코어 고정   보정치 130 ms → 12.9 ms/걸음
 *   E코어 기본   보정치 315 ms → 25.2 ms/걸음
 *
 * 이걸 그대로 두면 시험이 코드가 아니라 전원 설정을 재게 된다.
 * 그래서 기준을 CPU 속도만큼 늘린다. 진짜 회귀(2배쯤 느려짐)는 그대로 잡힌다. */

const REF = 60;      // 아래 기준들을 정한 컴퓨터의 보정치(ms)

function measure() {
    let best = Infinity;
    for (let t = 0; t < 3; t++) {
        const t0 = Date.now();
        let a = 0;
        for (let i = 0; i < 3e7; i++) a += Math.sqrt(i) * 1.0000001;
        if (a < 0) throw new Error('안 지워지게');   // 최적화로 통째로 사라지는 것 방지
        best = Math.min(best, Date.now() - t0);
    }
    return best;
}

let cached = null;
/** 기준을 몇 배로 늘려야 하는가 (빠른 컴퓨터에서도 1 미만으로는 안 내린다) */
function cpuScale() {
    if (cached === null) cached = Math.max(1, measure() / REF);
    return cached;
}

module.exports = { cpuScale, CPU_REF: REF };
