from functools import partial

from anyio import to_thread
from fastapi import HTTPException
from pymongo.errors import PyMongoError


async def control_call(request, operation, *args, **kwargs):
    limiter = getattr(request.app.state, "mongo_limiter", None)
    if limiter is None:
        return operation(*args, **kwargs)
    try:
        # Keep each full control operation serialized, including its in-memory state transitions.
        async with limiter:
            if await request.is_disconnected():
                raise HTTPException(499, "요청 연결이 종료되었습니다.")
            return await to_thread.run_sync(partial(operation, *args, **kwargs))
    except PyMongoError:
        raise HTTPException(503, "MongoDB 작업을 완료하지 못했습니다. 연결 상태를 확인하세요.") from None
