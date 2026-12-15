"""인증을 설정한 관제에서는 운영자와 AMR·Isaac 자격을 분리합니다."""
from dataclasses import dataclass
from hmac import compare_digest
import json
import os

from fastapi import Depends, HTTPException, Request
from fastapi.security import HTTPBasic, HTTPBasicCredentials, HTTPBearer

operator_basic = HTTPBasic(auto_error=False)
bridge_bearer = HTTPBearer(auto_error=False)


def valid_secret(value):
    return isinstance(value, str) and len(value) >= 16 and value.isascii() and not any(c.isspace() for c in value)


@dataclass(frozen=True)
class ControlAccess:
    operator: str
    bridges: dict[str, str]
    runtime: str | None = None

    @classmethod
    def from_env(cls, devices, require_runtime=False):
        operator = os.getenv("FAB_OPERATOR_PASSWORD")
        bridge_tokens = os.getenv("FAB_BRIDGE_TOKENS")
        runtime = os.getenv("FAB_SCENE_TOKEN")
        # 자격증명을 하나라도 지정하면 기존의 인증 구성을 모두 검증합니다.
        if operator is None and bridge_tokens is None and runtime is None:
            return None
        bridges = json.loads(bridge_tokens if bridge_tokens is not None else "{}")
        if (not valid_secret(operator) or not isinstance(bridges, dict) or set(bridges) != set(devices)
                or any(not valid_secret(token) for token in bridges.values())
                or len(set(bridges.values()) | {operator}) != len(devices) + 1):
            raise ValueError("실물 운전에는 운영자 암호와 AMR별로 서로 다른 브리지 토큰이 필요합니다.")
        if require_runtime and (not valid_secret(runtime) or runtime in {operator, *bridges.values()}):
            raise ValueError("Isaac 완료 보고에는 운영자·AMR과 다른 FAB_SCENE_TOKEN이 필요합니다.")
        return cls(operator, bridges, runtime if require_runtime else None)


def operator_access(request: Request, credentials: HTTPBasicCredentials | None = Depends(operator_basic)):
    access = request.app.state.control_access
    if access is None:
        return
    if (credentials is None or credentials.username != "operator"
            or not compare_digest(credentials.password.encode(), access.operator.encode())):
        raise HTTPException(401, "관제 운영자 인증이 필요합니다.",
                            headers={"WWW-Authenticate": 'Basic realm="FabFlow"'})


async def check_bridge_access(request, amr):
    access = request.app.state.control_access
    if access is None:
        return
    credentials = await bridge_bearer(request)
    token = access.bridges.get(amr)
    if credentials is None or token is None or not compare_digest(credentials.credentials.encode(), token.encode()):
        raise HTTPException(401, "AMR 전용 브리지 인증이 필요합니다.",
                            headers={"WWW-Authenticate": "Bearer"})


async def runtime_access(request: Request):
    """인증을 사용하는 경우 Isaac 전용 토큰으로만 장면 보고를 받습니다."""
    access = request.app.state.control_access
    if access is None:
        return
    credentials = await bridge_bearer(request)
    if (access.runtime is None or credentials is None
            or not compare_digest(credentials.credentials.encode(), access.runtime.encode())):
        raise HTTPException(401, "Isaac 장면 전용 인증이 필요합니다.",
                            headers={"WWW-Authenticate": "Bearer"})
