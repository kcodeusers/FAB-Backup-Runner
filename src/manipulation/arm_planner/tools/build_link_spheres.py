"""링크 겉모양 메시 점(tools/extract_link_meshes.py) -> 구 묶음 (계획기 자기충돌 검사용)
    python3 tools/build_link_spheres.py 메시.npz isaac/common/link_spheres.npz
k-means 로 표면 점을 묶고, 각 묶음의 모든 점을 덮는 구 (점은 빠짐없이 덮임 -> 표면끼리 닿으면 구도 겹침)
1단계 구 겹침으로 거르고, 2단계로 겹친 묶음의 실제 점끼리 거리 (common/self_collision.py)"""
import sys
import numpy as np
from scipy.cluster.vq import kmeans2

N = {"arm_shoulder_link": 30, "arm_upper_arm_link": 80, "arm_forearm_link": 60, "arm_wrist_1_link": 30,
     "arm_wrist_2_link": 30, "arm_wrist_3_link": 20, "gripper_fixed": 120, "gripper_moving": 30}


def vox(P, s=0.004):
    k = np.floor(P / s).astype(np.int64)
    _, i = np.unique(k, axis=0, return_index=True)
    return P[np.sort(i)]


def main():
    d = dict(np.load(sys.argv[1]))
    out = {}
    for n, k in N.items():
        P = vox(d[n])
        C, lab = kmeans2(P, k, minit="++", seed=0)
        C = np.array([P[lab == i].mean(0) for i in range(k) if np.any(lab == i)])
        lab = np.argmin(((P[:, None] - C[None]) ** 2).sum(-1), 1)
        r = np.array([np.linalg.norm(P[lab == i] - C[i], axis=1).max() for i in range(len(C))])
        out[n + "__c"], out[n + "__r"] = C, r
        out[n + "__p"], out[n + "__l"] = P, lab                 # 묶음별 실제 점 (2단계 정밀 검사용)
        print(f"{n}: 구 {len(C)}개, 반지름 최대 {r.max() * 1000:.0f} mm 평균 {r.mean() * 1000:.0f} mm")
    np.savez(sys.argv[2], **out)


if __name__ == "__main__":
    main()
