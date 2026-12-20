"""표준 JSON 결과에서 관측되지 않은 숫자는 null로 저장한다."""

import json
import math


def _json_value(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: _json_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_value(item) for item in value]
    return value


def dumps(value, **options):
    return json.dumps(_json_value(value), ensure_ascii=False, allow_nan=False, **options)
