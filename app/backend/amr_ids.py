"""관제와 ROS 브리지가 동일한 AMR 식별자 목록을 사용합니다."""
import os
import re


def configured_amrs(variable="FAB_AMRS", default="amr_1"):
    ids = tuple(item.strip() for item in os.getenv(variable, default).split(","))
    if len(set(ids)) != len(ids) or any(not re.fullmatch(r"amr_[1-9][0-9]*", item) for item in ids):
        raise ValueError(f"{variable}에는 서로 다른 amr_번호를 쉼표로 구분해 입력하세요.")
    return ids


def bridge_amr(devices, fleet):
    if not fleet and "FAB_BRIDGE_AMRS" in os.environ:
        raise ValueError("FAB_BRIDGE_AMRS는 다중 AMR 모드에서만 사용합니다.")
    assigned = configured_amrs("FAB_BRIDGE_AMRS", ",".join(devices)) if fleet else devices
    if len(assigned) != 1:
        raise ValueError("브리지 하나는 AMR 한 대만 담당합니다. FAB_BRIDGE_AMRS에 하나만 지정하세요.")
    return assigned[0]
