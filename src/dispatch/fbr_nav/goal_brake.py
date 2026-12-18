"""목표(접근 지점) 앞 감속 계획 (2026-12-17). FAB_GOAL_BRAKE=0 이면 예전 식 그대로.

예전: 속도 한도 = sqrt(2 · a · (남은 거리 − 여유)). a 는 로봇 런타임의 축 가속 한도(0.212) 그대로이고, 로봇이 바로 따라온다고 봄.
실제: 런타임이 명령을 저크 제한(0.212 m/s3)으로 다듬어 감속이 약 1 s 늦게 걸림 -> 1.5 m/s 로 오다 접근 지점을 0.5 ~ 1.05 m 지나치고
      돌면서 되돌아옴 (demo_1217_112945: s2 앞 y 14.87 이 목표인데 15.92 까지 갔다 14.29 로 물러난 뒤 다시 옴, 매번 약 12 s).
여기: 감속을 한도보다 낮게 잡고(K), 지금 속도로 늦는 시간(LEAD_T) 동안 가는 거리만큼 일찍 줄이기 시작.
"""
import math
import os

ON = os.environ.get("FAB_GOAL_BRAKE", "1") == "1"
K = float(os.environ.get("FAB_GOAL_BRAKE_K", "0.8"))            # 계획 감속 = K x 로봇 한도
LEAD_T = float(os.environ.get("FAB_GOAL_BRAKE_LEAD", "0.7"))    # 명령이 늦게 걸리는 시간 s


def cap(a, dist, v, margin, plus):
    """남은 거리 dist, 지금 속력 v(뒤로 · 옆으로 갈 때도 크기로: brake5 완료 선반에 뒤로 들어가며 0.7 m 지나침) 일 때 목표 쪽 속도 한도. margin · plus 는 예전 식의 여유 거리 · 더하는 속도."""
    if not ON:
        return math.sqrt(2 * a * max(dist - margin, 0.0)) + plus
    return math.sqrt(2 * K * a * max(dist - margin - LEAD_T * abs(v), 0.0)) + plus


FLOOR_D = float(os.environ.get("FAB_GOAL_BRAKE_FLOOR_D", "0.8"))   # 목표에서 이 거리 안이면 최저 속도를 낮춤


def floor(dist):
    """주행 중 최저 속도. 예전은 늘 0.25 m/s: 목표 바로 앞까지 0.25 로 들어가 저크 제한 때문에 0.2 m 쯤 더 밀림 -> 가까이에서는 0.10"""
    return 0.10 if ON and dist < FLOOR_D else 0.25
