"""Shared 95% confidence interval for verification and replay reports."""
import math
import statistics
from functools import lru_cache


@lru_cache(maxsize=256)
def tcrit(df):
    from scipy.stats import t

    return float(t.ppf(0.975, df))


def ci(values):
    xs = [x for x in values if x is not None and math.isfinite(x)]
    if len(xs) < 2:
        return (xs[0] if xs else float("nan")), float("nan")
    return statistics.mean(xs), tcrit(len(xs) - 1) * statistics.stdev(xs) / math.sqrt(len(xs))
