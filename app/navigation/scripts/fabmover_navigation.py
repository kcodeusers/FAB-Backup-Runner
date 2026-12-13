#!/usr/bin/env python3
"""Isaac Sim 5.1에서 기물 이름 이동용 Nav2 로봇 한 대를 구동한다.

RViz의 목표는 Nav2가 처리한다. Isaac Sim은 차체 포즈와 전후 센서를 발행하고,
Nav2 속도 명령을 바퀴에 적용하기 전에 LiDAR·깊이 영상으로 진행 공간을 확인한다.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np

DEFAULT_ASSETS = Path(__file__).resolve().parents[3] / "isaacpjt"
FIRST_ROBOT = "/World/FABMOVER_01"
SECOND_ROBOT = "/World/FABMOVER_02"
ROBOT_PATHS = (FIRST_ROBOT, SECOND_ROBOT)
FLOOR_PATH = "/World/Floor/Slab"
RESOLUTION = 0.15  # 점유 격자 한 칸의 길이 [m]
CONTROL_HZ = 60
SCAN_TIMEOUT = 0.30  # 마지막으로 수신한 유효 프레임의 최대 경과 시간 [시뮬레이션 초]


def parse_args():
    parser = argparse.ArgumentParser(description="FABMOVER Nav2 및 직선 왕복 실습")
    parser.add_argument("--assets", type=Path, default=DEFAULT_ASSETS, help="isaacpjt 폴더")
    return parser.parse_args()


def place_robot(stage, robot_asset):
    """실습 장면의 기존 1번 출발 위치에 robot.usda를 참조한다."""
    from pxr import Sdf, Usd, UsdPhysics

    prim = stage.GetPrimAtPath(FIRST_ROBOT)
    if not prim:
        raise RuntimeError(f"장면의 출발 슬롯을 찾을 수 없습니다. {FIRST_ROBOT}")

    # 세션 레이어에서 참조만 교체한다. 이 슬롯의 시작 자세와 원본 USD는 보존된다.
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        reference = Sdf.Reference(str(robot_asset), "/FABMOVER")
        if not prim.GetReferences().SetReferences([reference]):
            raise RuntimeError(f"로봇 참조를 적용할 수 없습니다. {FIRST_ROBOT}")

    base = stage.GetPrimAtPath(f"{FIRST_ROBOT}/links/base_link")
    if not base or not base.HasAPI(UsdPhysics.ArticulationRootAPI):
        raise RuntimeError(f"차체 articulation root가 없습니다. {FIRST_ROBOT}")


def load_scene(app, assets):
    """기존 실습 환경을 로드하고 1번 로봇 참조를 연결한다."""
    import omni.usd

    scene = assets / "fab_scene/fab_practice_fabmover.usda"
    context = omni.usd.get_context()
    if not context.open_stage(str(scene)):
        raise RuntimeError(f"장면을 열 수 없습니다. {scene}")
    while context.get_stage_loading_status()[2] > 0 and app.is_running():
        app.update()
    stage = context.get_stage()
    place_robot(stage, assets / "amr_arm/robot.usda")
    return stage


def build_static_map(stage):
    """바닥 범위와 벽·장비 충돌 형상의 XY 투영으로 점유 격자를 만든다."""
    from pxr import UsdGeom, UsdPhysics

    cache = UsdGeom.BBoxCache(0, ["default", "render", "proxy"])
    floor = cache.ComputeWorldBound(stage.GetPrimAtPath(FLOOR_PATH)).ComputeAlignedRange()
    low, high = np.asarray(floor.GetMin()), np.asarray(floor.GetMax())
    origin = low[:2]
    nx, ny = np.ceil((high[:2] - origin) / RESOLUTION).astype(int)
    centers_x = origin[0] + (np.arange(nx) + 0.5) * RESOLUTION
    centers_y = origin[1] + (np.arange(ny) + 0.5) * RESOLUTION
    x, y = np.meshgrid(centers_x, centers_y)
    # 그림에는 환경의 실제 점유 영역만 기록한다. 로봇 여유 거리는 Nav2 costmap이 적용한다.
    # 셀 모서리에 걸친 얇은 벽이 지도에서 끊기지 않도록 반 셀 대각선을 사용한다.
    clearance = RESOLUTION / math.sqrt(2)
    occupied = ((x < low[0] + clearance) | (x > high[0] - clearance)
                | (y < low[1] + clearance) | (y > high[1] - clearance))
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if any(path.startswith(robot_path + "/") for robot_path in ROBOT_PATHS) or path == FLOOR_PATH:
            continue
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
            continue
        bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if bounds.IsEmpty():
            continue
        a, b = bounds.GetMin(), bounds.GetMax()
        # 바닥 표면 아래의 형상과 팔보다 높은 설비는 주행 평면에서 제외한다.
        if b[2] <= high[2] + 0.01 or a[2] > high[2] + 1.50:
            continue
        dx = np.maximum(np.maximum(a[0] - x, x - b[0]), 0)
        dy = np.maximum(np.maximum(a[1] - y, y - b[1]), 0)
        occupied |= dx * dx + dy * dy <= clearance * clearance
    return occupied, origin


def export_map(stage, output_directory):
    """Nav2 map_server가 읽는 PGM 이미지와 YAML 메타데이터를 기록한다."""
    occupied, origin = build_static_map(stage)
    height, width = occupied.shape
    # ROS 격자 0행은 남쪽이지만 PGM의 첫 행은 이미지 상단(북쪽)이다.
    pixels = np.where(occupied[::-1], 0, 254).astype(np.uint8)
    (output_directory / "fabmover_map.pgm").write_bytes(
        f"P5\n{width} {height}\n255\n".encode("ascii") + pixels.tobytes())
    (output_directory / "fabmover_map.yaml").write_text(
        f"image: fabmover_map.pgm\nmode: trinary\nresolution: {RESOLUTION}\n"
        f"origin: [{origin[0]}, {origin[1]}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
        encoding="utf-8")


def read_spawn_pose(stage, robot_path=FIRST_ROBOT):
    """물리 초기화 전에 USD에 작성된 차체 시작 위치와 방향을 확보한다."""
    from pxr import UsdGeom

    base = stage.GetPrimAtPath(f"{robot_path}/links/base_link")
    matrix = UsdGeom.XformCache().GetLocalToWorldTransform(base)
    q = matrix.ExtractRotationQuat()
    return (np.asarray(matrix.ExtractTranslation()),
            np.array([q.GetReal(), *q.GetImaginary()]))


def hold_spawn(drive, spawn):
    """첫 유효 속도 명령 전까지 팔/접촉 반력으로 밀린 차체를 시작 자세에 고정한다."""
    robot, wheel_indices, _, _ = drive
    robot.set_world_pose(position=spawn[0], orientation=spawn[1])
    robot.set_linear_velocity(np.zeros(3))
    robot.set_angular_velocity(np.zeros(3))
    robot.set_joint_velocities(np.zeros(len(wheel_indices)), joint_indices=wheel_indices)


def initialize_drive(robot, config):
    """차체 articulation을 초기화하고 팔과 그리퍼를 에셋의 표시 자세로 유지한다."""
    wheel_indices = np.array([robot.get_dof_index(name) for name in config["base"]["drive_joint_names"]])
    hold_names = [*config["arm"]["joint_names"], config["gripper"]["joint"]]
    hold_indices = np.array([robot.get_dof_index(name) for name in hold_names])
    hold_positions = np.array([*config["arm"]["travel_candidate_rad"],
                               0.418 - config["gripper"]["initial_gap_m"]])
    robot.set_joint_positions(hold_positions, joint_indices=hold_indices)
    return robot, wheel_indices, hold_indices, hold_positions


def setup_lidars(stage, robot_path, sensor_config):
    """로봇 USD에 장착된 SICK 전후 센서의 평면 거리 데이터를 구독한다."""
    from isaacsim.sensors.rtx import LidarRtx

    lidars = []
    for setting in sensor_config["lidars"]:
        path = setting["native_sensor_prim"].replace("/FABMOVER", robot_path, 1)
        if stage.GetPrimAtPath(path).GetTypeName() != "OmniLidar":
            raise RuntimeError(f"RTX LiDAR 프림을 찾을 수 없습니다. {path}")
        lidar = LidarRtx(prim_path=path, name=f"{robot_path.rsplit('/', 1)[-1]}_{setting['id']}")
        lidar.initialize()
        lidar.attach_annotator("IsaacComputeRTXLidarFlatScan")
        lidars.append((lidar, setting))
    if not lidars:
        raise RuntimeError("센서 설정에 LiDAR가 없습니다.")
    return lidars


def read_scan(lidar, setting):
    """거리 배열과 방위각을 차체 기준의 XY 반사점으로 변환한다."""
    frame = lidar.get_current_frame()
    scan = frame.get("IsaacComputeRTXLidarFlatScan")
    stamp = frame.get("rendering_frame")
    if not isinstance(scan, dict) or not stamp or not stamp[1]:
        return None
    distances = np.asarray(scan.get("linearDepthData", []), dtype=float).ravel()
    limits = np.asarray(scan.get("azimuthRange", []), dtype=float).ravel()
    if distances.size < 2 or limits.size != 2 or not np.all(np.isfinite(limits)):
        return None
    if abs(limits[1] - limits[0]) < 0.01:
        return None

    # RTX FlatScan은 각도를 도 단위로, 거리를 미터로 제공한다.
    # 무응답 값(0, 음수, 무한대)은 반사점 목록에서 제외한다.
    base_from_sensor = np.asarray(setting["base_T_sensor"])
    if limits[1] < limits[0]:
        limits, distances = limits[::-1], distances[::-1]
    angles = np.deg2rad(np.linspace(limits[0], limits[1], distances.size))
    hit = np.isfinite(distances) & (distances >= 0.05) & (distances <= 64.0)
    distance = distances[hit]
    xy = distance[:, None] * np.column_stack((np.cos(angles[hit]), np.sin(angles[hit])))
    body_xy = xy @ base_from_sensor[:2, :2].T + base_from_sensor[:2, 3]

    # 스캔 높이(0.19 m)에서 차체 및 장착 케이스가 만든 자기 반사를 걸러낸다.
    chassis = (np.abs(body_xy[:, 0]) <= 0.58) & (np.abs(body_xy[:, 1]) <= 0.35)
    near_mount = (np.abs(np.abs(body_xy[:, 0]) - 0.60) <= 0.085) & (
        np.abs(body_xy[:, 1] - np.sign(body_xy[:, 0]) * 0.31) <= 0.085)
    kept = ~(chassis | near_mount)
    ranges = np.full(distances.shape, np.inf, dtype=np.float32)
    ranges[np.flatnonzero(hit)[kept]] = distances[hit][kept]
    return stamp, body_xy[kept], ranges, np.deg2rad(limits)


def obstacle_in_motion(points, linear, angular):
    """다음 1초의 차체 위치와 방향을 샘플링해 반사점과의 간섭을 확인한다."""
    # 예측 범위보다 멀리 있는 점은 회전이나 이동 중에도 차체와 겹치지 않는다.
    points = points[np.linalg.norm(points, axis=1) <= 1.40 + abs(linear)]
    for time_ahead in np.linspace(0.0, 1.0, 11):
        turn = angular * time_ahead
        c, s = math.cos(turn), math.sin(turn)
        if abs(angular) < 1e-6:
            dx, dy = linear * time_ahead, 0.0
        else:
            dx, dy = linear / angular * s, linear / angular * (1 - c)
        x, y = (points - (dx, dy)).T
        ahead_x, ahead_y = c * x + s * y, -s * x + c * y
        # 팔, 센서, 랙을 포함한 모델 외곽과 제동 여유를 사각형으로 근사한다.
        if np.any((ahead_x > -1.23) & (ahead_x < 0.80) & (np.abs(ahead_y) < 0.52)):
            return True
    return False


def set_wheel_command(robot, wheel_indices, base, linear, angular):
    """선속도 [m/s], 각속도 [rad/s]를 좌우 바퀴 속도 [rad/s]로 변환한다."""
    from isaacsim.core.utils.types import ArticulationAction

    radius = base["wheel_radius_assumption_m"]
    half_track = base["wheel_track_assumption_m"] / 2
    velocities = np.array([(linear - angular * half_track) / radius,
                           (linear + angular * half_track) / radius])
    robot.apply_action(ArticulationAction(joint_velocities=velocities, joint_indices=wheel_indices))


def update_robot(world, state, base, ros, stamp):
    """전후 센서가 확보된 경우에만 Nav2 속도 명령을 차체에 적용한다."""
    from isaacsim.core.utils.types import ArticulationAction

    robot, wheel_indices, hold_indices, hold_positions = state["drive"]
    now = world.current_time
    scans = state["scans"]
    position_3d, orientation = robot.get_world_pose()
    wheel_speeds = robot.get_joint_velocities()[wheel_indices]
    radius = base["wheel_radius_assumption_m"]
    track = base["wheel_track_assumption_m"]
    measured_linear = radius * float(wheel_speeds[0] + wheel_speeds[1]) / 2
    measured_angular = radius * float(wheel_speeds[1] - wheel_speeds[0]) / track
    ros.publish_pose(stamp, position_3d, orientation, measured_linear, measured_angular)
    update_cameras(state, now, position_3d, orientation, ros, stamp)
    for lidar, setting in state["lidars"]:
        reading = read_scan(lidar, setting)
        if reading is not None and (lidar.name not in scans or scans[lidar.name][0] != reading[0]):
            frame_id, points, ranges, limits = reading
            if lidar.name not in scans:
                print(f"[{setting['id']}] 첫 LaserScan 수신: {len(ranges)}개 빔, "
                      f"유효 반사점 {len(points)}개, 시야 {np.degrees(limits[1] - limits[0]):.1f}°",
                      flush=True)
            scans[lidar.name] = (frame_id, now, points)
            if ros is not None:
                ros.publish_scan(state["namespace"], setting, ranges, limits, stamp)

    linear, angular = 0.0, 0.0
    if len(scans) < len(state["lidars"]) or any(now - scan[1] > SCAN_TIMEOUT for scan in scans.values()):
        status = "전후 LiDAR 프레임 대기"
    elif len(state["depth"]) < 2 or any(now - depth[0] > 0.50 for depth in state["depth"].values()):
        status = "전후 D455 깊이 프레임 대기"
    else:
        linear, angular = ros.get_command(base["cmd_vel_limits_proposal"])
        lidar_points = np.concatenate([scan[2] for scan in scans.values()])
        camera_points = np.concatenate([depth[1] for depth in state["depth"].values()])
        status = "Nav2 속도 명령 적용" if linear or angular else "RViz Nav2 Goal 대기"
        if linear or angular:
            if obstacle_in_motion(lidar_points, linear, angular):
                linear, angular = 0.0, 0.0
                status = "LiDAR 장애물 감지로 정지"
            elif obstacle_in_motion(camera_points, linear, angular):
                linear, angular = 0.0, 0.0
                status = "D455 깊이 영상에서 장애물 감지로 정지"
    if status != state["status"]:
        print(f"[{robot.name}] {status} (v={linear:.3f} m/s, w={angular:.3f} rad/s)",
              flush=True)
        state["status"] = status

    # 팔·그리퍼 위치와 바퀴 속도를 서로 다른 DOF 인덱스에 적용한다.
    robot.apply_action(ArticulationAction(joint_positions=hold_positions, joint_indices=hold_indices))
    set_wheel_command(robot, wheel_indices, base, linear, angular)
    return bool(linear or angular)


def navigate(app, world, state, base, ros, spawn):
    """첫 주행 전에는 출발 자세에서 스캔과 TF를 계속 발행한다."""
    has_started = False
    while app.is_running():
        # Stop 이후에는 기존 물리 뷰가 무효화되므로 주행을 다시 초기화해야 한다.
        if world.is_stopped():
            print("[FABMOVER] 타임라인이 정지되었습니다. 주행을 재개하려면 스크립트를 재실행하세요.", flush=True)
            while app.is_running():
                app.update()
            break
        if not world.is_playing():
            app.update()
            continue
        ros.poll()
        stamp = ros.publish_clock(world.current_time)
        moving = update_robot(world, state, base, ros, stamp)
        has_started = has_started or moving
        if has_started:
            world.step(render=True)
        else:
            # 120 Hz 물리 2스텝 뒤 차체를 되돌리고 60 Hz 영상/스캔을 렌더링한다.
            # Nav2의 첫 속도 명령부터는 PhysX가 차체를 자유롭게 갱신한다.
            world.step(render=False)
            world.step(render=False)
            hold_spawn(state["drive"], spawn)
            world.render()


def setup_cameras(stage, robot_path, sensor_config):
    """베이스에 고정된 전후 D455에서 RGB와 optical-Z 깊이를 각각 읽는다."""
    from isaacsim.sensors.camera import Camera

    cameras = []
    for device in sensor_config["cameras"]:
        if device["id"] not in ("camera_front", "camera_rear"):
            continue
        for kind in ("color", "depth"):
            setting = device["streams"][kind]
            path = setting["camera_prim"].replace("/FABMOVER", robot_path, 1)
            if stage.GetPrimAtPath(path).GetTypeName() != "Camera":
                raise RuntimeError(f"D455 카메라 프림이 없습니다. {path}")
            camera = Camera(prim_path=path, frequency=15, resolution=(640, 360))
            camera.initialize(attach_rgb_annotator=(kind == "color"))
            if kind == "depth":
                camera.add_distance_to_image_plane_to_frame()
            cameras.append((device["id"], kind, camera, setting))
    if len(cameras) != 4:
        raise RuntimeError("차체 전후 D455의 RGB/깊이 스트림이 모두 필요합니다.")
    return cameras


def depth_obstacle_points(depth, setting, position, orientation):
    """깊이 픽셀을 차체 XY로 투영하고 월드 높이로 바닥 반사를 제거한다."""
    # D455 깊이는 광선 방향 거리가 아니라 optical 좌표계 Z 값이다.
    # 광학 좌표축은 오른쪽(+X), 아래(+Y), 전방(+Z)이다.
    v, u = np.mgrid[:depth.shape[0]:4, :depth.shape[1]:4]
    z = depth[v, u]
    valid = np.isfinite(z) & (z >= 0.12) & (z <= 3.0)
    z = z[valid]
    intrinsics = np.asarray(setting["K"])
    xyz = np.column_stack(((u[valid] - intrinsics[0, 2]) * z / intrinsics[0, 0],
                           (v[valid] - intrinsics[1, 2]) * z / intrinsics[1, 1], z))
    transform = np.asarray(setting["base_T_optical"])
    body = xyz @ transform[:3, :3].T + transform[:3, 3]

    # 경사나 물리 엔진의 차체 피치가 생겨도 바닥 제거 기준은 월드 Z를 사용한다.
    w, x, y, z = orientation
    up = np.array([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x*x + y*y)])
    world_z = body @ up + position[2]
    # 차체 안쪽과 카메라 바로 앞의 장착 브래킷은 로봇 자신의 영상이다.
    chassis = (np.abs(body[:, 0]) < 0.59) & (np.abs(body[:, 1]) < 0.36)
    keep = (world_z > 0.07) & (world_z < 1.50) & ~chassis
    return body[keep, :2]


def update_cameras(state, now, position, orientation, ros, stamp):
    """새 카메라 프레임만 사용하고, 깊이와 RGB는 용도에 맞게 각각 처리한다."""
    for device, kind, camera, setting in state["cameras"]:
        key = (device, kind)
        frame = camera.get_current_frame()
        render_time = frame.get("rendering_frame")
        if not isinstance(render_time, dict) or not render_time.get("referenceTimeDenominator"):
            continue
        # Camera의 프레임 번호는 Fabric 시간의 분자/분모 사전으로 전달된다.
        frame_id = (render_time["referenceTimeNumerator"], render_time["referenceTimeDenominator"])
        if state["camera_frames"].get(key) == frame_id:
            continue
        data = frame.get("distance_to_image_plane" if kind == "depth" else "rgb")
        if data is None:
            continue
        data = np.asarray(data)
        if kind == "depth":
            data = data.squeeze()
            if data.shape != (360, 640):
                continue
            points = depth_obstacle_points(data, setting, position, orientation)
            state["depth"][device] = (now, points)
        elif data.shape[:2] != (360, 640) or data.ndim != 3 or data.shape[2] < 3:
            continue
        if ros is not None:
            ros.publish_image(state["namespace"], device, kind, setting, data, stamp)
        state["camera_frames"][key] = frame_id


def main():
    args = parse_args()
    assets = args.assets.expanduser().resolve()
    config_dir = assets / "amr_arm/config"
    config = json.loads((config_dir / "robot.json").read_text())
    sensors = json.loads((config_dir / "sensors.json").read_text())

    # Isaac 및 Omniverse 확장 모듈은 SimulationApp이 초기화된 뒤 불러온다.
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": False, "renderer": "RayTracedLighting"})
    ros = None
    try:
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.extensions import enable_extension
        from isaacsim.core.utils.viewports import set_camera_view

        enable_extension("isaacsim.sensors.rtx")
        enable_extension("isaacsim.sensors.camera")
        app.update()
        stage = load_scene(app, assets)
        spawn = read_spawn_pose(stage)
        set_camera_view(eye=[5.0, -5.0, 5.2], target=[0.0, 2.0, 0.3])
        world = World(physics_dt=1 / 120, rendering_dt=1 / CONTROL_HZ,
                      stage_units_in_meters=1.0, physics_prim_path="/World/PhysicsScene")
        from fabmover_rviz import RvizPublisher

        robot = world.scene.add(SingleArticulation(f"{FIRST_ROBOT}/links/base_link", name="fabmover_01"))
        world.reset()
        drive = initialize_drive(robot, config)
        hold_spawn(drive, spawn)
        lidars = setup_lidars(stage, FIRST_ROBOT, sensors)
        cameras = setup_cameras(stage, FIRST_ROBOT, sensors)
        ros = RvizPublisher(robot.name, lidars, cameras)
        state = {"drive": drive, "lidars": lidars, "cameras": cameras,
                 "namespace": robot.name, "scans": {}, "status": None,
                 "camera_frames": {}, "depth": {}}
        world.play()
        navigate(app, world, state, config["base"], ros, spawn)
    finally:
        if ros is not None:
            ros.close()
        app.close()


if __name__ == "__main__":
    main()
