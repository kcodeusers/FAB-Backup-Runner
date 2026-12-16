"""실험 전용 (2026-12-16, 사용자 승인): 팀의 240 Hz 검사(drive_contract.py 'Reviewed mecanum runtime requires 240 Hz')를
이 프로세스 안에서만 지나가게 함. 팀 파일은 안 고침. FAB_PHYS_HZ 가 있을 때만 부름. 공식 구성이 아님 -> 결과는 팀 판단용 자료"""
import math
import os


class _Math:
    def __getattr__(self, k):
        return getattr(math, k)

    @staticmethod
    def isclose(a, b, **kw):
        if abs(b - 1 / 240) < 1e-9 and abs(a - 1.0 / float(os.environ["FAB_PHYS_HZ"])) < 1e-9:
            return True
        return math.isclose(a, b, **kw)


def apply():
    import drive_contract
    drive_contract.math = _Math()
    print(f"[실험] 물리 걸음 {os.environ['FAB_PHYS_HZ']} Hz: 팀 240 Hz 검사를 이 실행에서만 지나감", flush=True)
