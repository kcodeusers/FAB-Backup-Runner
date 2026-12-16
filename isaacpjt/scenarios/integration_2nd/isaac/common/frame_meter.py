"""화면 프레임 측정기: 실제 시간으로 초당 몇 장이 그려지는지, 끊김(드랍)이 있는지 기록 (2026-12-15)

    팀 주행 루프는 물리 240 Hz 로 돌고 4걸음마다 한 번 그림(시뮬 시간 60 장/초). 그 '한 장'에 실제 시간이 얼마 걸렸는지를 잼
    -> 실제 초당 장수 = 1 / (한 장에 걸린 실제 시간).  30 장/초가 되려면 한 장이 33.3 ms 안이어야 함 (= 시뮬 속도 0.5배 이상)
    기록: <run>/frames.jsonl  1초(실제 시간)마다 한 줄 {wall, sim, fps, rtf, ms_p50, ms_max, over33, over50, over100, tags}
    요약: tools/frame_report.py <run 폴더>
"""
import json
import time


class FrameMeter:
    def __init__(self, path, stride, physics_dt, log=print):
        self.f = open(path, "w")
        self.stride, self.dt = int(stride), float(physics_dt)
        self.n = 0                      # 물리 걸음 수
        self.t_frame = None             # 지난 '한 장'이 끝난 실제 시각
        self.ms = []                    # 이번 1초 동안의 장별 실제 시간 (ms)
        self.t_sec, self.sim_sec = time.perf_counter(), 0.0
        self.tags = {}
        self.acc, self.t_lap = {}, None  # 구간별 실제 시간 누적 (lap)
        log(f"[프레임] 측정 시작: 한 장 = 물리 {self.stride}걸음 (시뮬 {1 / (self.stride * self.dt):.0f} 장/초), 기록 {path}")

    def tag(self, **kw):
        """지금 상태 꼬리표 (켜진 카메라 수 등) — 다음 줄부터 같이 기록"""
        self.tags.update(kw)

    def lap(self, label):
        """직전 lap 부터 지금까지의 실제 시간을 label 구간에 더함 (물리 걸음 안의 경계마다 부름). 기록의 seg = 화면 한 장당 ms"""
        now = time.perf_counter()
        if self.t_lap is not None:
            self.acc[label] = self.acc.get(label, 0.0) + now - self.t_lap
        self.t_lap = now

    def tick(self):
        """물리 걸음마다 한 번 부름"""
        self.n += 1
        if self.n % self.stride:
            return
        now = time.perf_counter()
        if self.t_frame is not None:
            self.ms.append((now - self.t_frame) * 1000.0)
        self.t_frame = now
        if now - self.t_sec >= 1.0 and self.ms:
            m = sorted(self.ms)
            wall, sim = now - self.t_sec, self.n * self.dt - self.sim_sec
            self.f.write(json.dumps(dict(wall=round(now, 2), sim=round(self.n * self.dt, 2), fps=round(len(m) / wall, 1), rtf=round(sim / wall, 3),
                                         ms_p50=round(m[len(m) // 2], 1), ms_max=round(m[-1], 1), over33=sum(x > 33.4 for x in m),
                                         over50=sum(x > 50 for x in m), over100=sum(x > 100 for x in m), n=len(m),
                                         seg={k: round(1000 * v / len(m), 2) for k, v in self.acc.items()}, **self.tags), ensure_ascii=False) + "\n")
            self.acc = {}
            self.f.flush()
            self.ms, self.t_sec, self.sim_sec = [], now, self.n * self.dt
