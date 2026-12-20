import json
from pathlib import Path

import pytest

from realfab.make3d import verify_results
from realfab.report_stats import ci, tcrit
from realfab.verify import RealConfig, _set, format_report, paired_delta


ARCHIVE = Path(__file__).resolve().parent / "fixtures" / "verify_codex_foup73.json"  # 고정 픽스처 (results/ 는 재실행 때 바뀜)


def test_delivered_qtime_pairs_include_all_zero_baselines():
    # 결과 파일(재실행 시 바뀜) 대신 고정 픽스처: A 기준 0 건인 시드도 쌍에 포함돼야 한다
    qa = [1, 0, 0, 0, 0, 3, 0, 0]
    qc = [0, 0, 0, 0, 0, 0, 0, 0]
    base = {"A": {str(10 + i): {"qtime_violations": v} for i, v in enumerate(qa)},
            "C": {str(10 + i): {"qtime_violations": v} for i, v in enumerate(qc)}}
    d = paired_delta(base["C"], base["A"], base["A"], "qtime_violations")
    assert d == [-1, 0, 0, 0, 0, -3, 0, 0]
    mean, half_width = ci(d)
    assert mean == -0.5 and half_width > abs(mean)
    report = format_report({"base": base}, ("A", "C"), base["A"], RealConfig())
    assert "FOUP 8.2 kg" in report
    assert "Q-time 위반 -0.5±0.9건 (차이 불확실) (n=8)" in report


def test_optional_setting_and_nested_setting_keep_their_declared_types():
    cfg = _set(RealConfig(), ["amr_handling=40", "hoist.vehicle_mass=30", "use_stb=no"])
    assert cfg.amr_handling == 40.0 and isinstance(cfg.amr_handling, float)
    assert cfg.hoist.vehicle_mass == 30.0
    assert cfg.use_stb is False


def test_replay_uses_real_dof_and_omits_ci_for_one_sample(tmp_path):
    base = json.loads(ARCHIVE.read_text())["base"]
    report = tmp_path / "verify.json"
    report.write_text(json.dumps({"base": {"A": {"10": base["A"]["10"]},
                                          "S": {k: dict(base["S"][k], qtime_violations=0) for k in ("10", "11")},
                                          "C": {k: dict(base["C"][k], qtime_violations=1) for k in ("10", "11")}}}))
    result = verify_results(report)["base"]
    values = [base["C"][k]["delivery_avg_s"] for k in ("10", "11")]
    assert result["A"]["delivery_avg_s"][1] is None
    assert result["C"]["delivery_avg_s"] == [round(x, 1) for x in ci(values)]
    assert result["pairs"]["S"]["qtime_violations"] == [1.0, 0.0, True, 2]
    assert result["pairs"]["A"]["qtime_violations"][1:] == [None, False, 1]
    assert tcrit(99) == pytest.approx(1.984217, abs=1e-6)
