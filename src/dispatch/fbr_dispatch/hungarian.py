"""의존성 없는 직사각 헝가리안(최소 비용 할당). scipy가 있으면 그것을 쓴다."""
from __future__ import annotations

INF = float("inf")


def linear_sum_assignment(cost: list[list[float]]) -> list[tuple[int, int]]:
    if not cost or not cost[0]:
        return []
    try:
        from scipy.optimize import linear_sum_assignment as lsa
        r, c = lsa(cost)
        return list(zip(r.tolist(), c.tolist()))
    except ImportError:
        pass
    n, m = len(cost), len(cost[0])
    transposed = n > m
    a = [list(col) for col in zip(*cost)] if transposed else cost
    n, m = len(a), len(a[0])
    # e-maxx O(n^2 m), 1-indexed
    u, v, p, way = [0.0] * (n + 1), [0.0] * (m + 1), [0] * (m + 1), [0] * (m + 1)
    for i in range(1, n + 1):
        p[0], j0 = i, 0
        minv, used = [INF] * (m + 1), [False] * (m + 1)
        while True:
            used[j0] = True
            i0, delta, j1 = p[j0], INF, 0
            for j in range(1, m + 1):
                if not used[j]:
                    cur = a[i0 - 1][j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j], way[j] = cur, j0
                    if minv[j] < delta:
                        delta, j1 = minv[j], j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    pairs = [(p[j] - 1, j - 1) for j in range(1, m + 1) if p[j] != 0]
    if transposed:
        pairs = [(c, r) for r, c in pairs]
    return sorted(pairs)
