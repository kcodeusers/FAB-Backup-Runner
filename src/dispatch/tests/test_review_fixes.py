"""PR 65 리뷰 지적 중 주행 동작을 바꾸지 않는 수정 확인: 빈 경로, 시험 속도 상한의 직진 상한,
옆 속도를 못 내는 소비자에서 병진 끔."""
from fbr_nav import corr_time as CT
from fbr_nav.navigator import Navigator


def test_band_of_and_plan_accept_empty_path():
    assert CT.band_of([]) is None
    assert CT.band_of(None) is None

    class GP:
        def plan_field(self, *a):
            pass

        def path(self, xy):
            return []

    nav = Navigator("e")
    nav.gp = GP()
    assert CT.plan(nav, 0.0, (0.0, 0.0, 0.0), (1.0, 1.0), None) == []


def test_vmax_cap_limits_forward_speed(monkeypatch):
    from fbr_nav import robot_model
    monkeypatch.setenv("FBR_VMAX", "0.2")
    r = robot_model.load_robot()
    assert r.v_fwd <= 0.2 + 1e-9


def test_navigator_without_lateral_consumer_never_sets_vy():
    assert Navigator("n").lateral_cmd is False
    from isaac_control.isaac_nav import NavFleet
    f = NavFleet(["a1"], "fusion", "raycast", [])
    assert f.navs["a1"].lateral_cmd is True
