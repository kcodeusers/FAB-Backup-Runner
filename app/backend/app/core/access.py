"""실물 운전의 운영자와 AMR 브리지 자격을 분리합니다."""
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

    @classmethod
    def from_env(cls, devices):
        operator = os.getenv("FAB_OPERATOR_PASSWORD")
        bridges = json.loads(os.getenv("FAB_BRIDGE_TOKENS", "{}"))
        if (not valid_secret(operator) or not isinstance(bridges, dict) or set(bridges) != set(devices)
                or any(not valid_secret(token) for token in bridges.values())
                or len(set(bridges.values()) | {operator}) != len(devices) + 1):
            raise ValueError("실물 운전에는 운영자 암호와 AMR별로 서로 다른 브리지 토큰이 필요합니다.")
        return cls(operator, bridges)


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
