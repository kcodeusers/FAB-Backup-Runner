#!/usr/bin/env python3
"""예: python3 go_to.py s1, --list, --dry-run tool1, --interactive."""
import argparse
import json
import sys

from stations import DEFAULT_GOALS, load_stations, resolve_station


def positive_seconds(value):
    import math
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("시간은 양의 유한 숫자여야 합니다.")
    return number


def main():
    parser = argparse.ArgumentParser(description="기물 이름으로 FABMOVER_01을 해당 기물 앞에 이동")
    parser.add_argument("station", nargs="?", help="s1–s8 또는 tool1–tool5")
    parser.add_argument("--list", action="store_true", help="기물별 접근 좌표 조회")
    parser.add_argument("--dry-run", action="store_true", help="ROS 명령 없이 목표만 출력")
    parser.add_argument("--interactive", action="store_true", help="이름을 반복 입력 (q: 종료)")
    parser.add_argument("--goals", default=DEFAULT_GOALS, help="접근 좌표 JSON 경로")
    parser.add_argument("--action", default="/navigate_to_pose")
    parser.add_argument("--server-timeout", type=positive_seconds, default=15.0)
    parser.add_argument("--timeout", type=positive_seconds, default=600.0, help="이동 제한 시간(초)")
    args = parser.parse_args()
    if args.interactive and (args.station or args.dry_run):
        parser.error("--interactive는 station/--dry-run과 함께 사용할 수 없습니다.")
    try:
        stations = load_stations(args.goals)
        station = resolve_station(stations, args.station) if args.station else None
    except (ValueError, OSError, KeyError, TypeError) as error:
        parser.error(str(error))
    if args.list:
        for item in stations.values():
            print(f"{item.name:6s} x={item.x:7.3f} y={item.y:7.3f} yaw={item.yaw:6.3f} rad")
        return 0
    if args.dry_run:
        if station is None:
            parser.error("--dry-run에는 기물 이름이 필요합니다.")
        print(json.dumps(station.as_dict(), ensure_ascii=False, indent=2))
        return 0
    if station is None and not args.interactive:
        parser.error("기물 이름 또는 --interactive/--list를 지정하세요.")

    # 조회와 dry-run은 ROS 설치 없이도 실행할 수 있다.
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from nav_client import NamedNavigator

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = NamedNavigator(args.action)
    node.set_parameters([Parameter("use_sim_time", value=True)])
    try:
        while True:
            if args.interactive:
                try:
                    name = input("기물 이름 (s1–s8, tool1–tool5 / q 종료): ")
                except EOFError:
                    return 0
                if name.strip().lower() in ("q", "quit", "exit"):
                    return 0
                try:
                    station = resolve_station(stations, name)
                except ValueError as error:
                    print(error, file=sys.stderr)
                    continue
            if not node.client.wait_for_server(timeout_sec=args.server_timeout):
                print("Nav2 연결 실패. run_sim.sh 실행 및 ROS_DOMAIN_ID를 확인하세요.", file=sys.stderr)
                if args.interactive:
                    continue
                return 2
            # use_sim_time의 첫 /clock을 처리해 목표 타임스탬프를 시뮬레이션과 맞춘다.
            rclpy.spin_once(node, timeout_sec=0.1)
            node.start(station)
            if not node.wait(args.timeout):
                print("이동 제한 시간 초과. 취소를 요청합니다.", file=sys.stderr)
                node.cancel()
                if not node.wait(5.0):
                    print("취소 확인을 받지 못했습니다. RViz에서 로봇 정지를 확인하세요.", file=sys.stderr)
                return 3
            if not args.interactive:
                return 0 if node.succeeded else 1
    except KeyboardInterrupt:
        if node.target is not None and not node.done:
            node.cancel()
            if not node.wait(5.0):
                print("취소 확인을 받지 못했습니다. RViz에서 로봇 정지를 확인하세요.", file=sys.stderr)
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
