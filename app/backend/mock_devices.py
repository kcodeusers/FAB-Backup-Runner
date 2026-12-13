"""공정 장비와 AMR의 시간 기반 ROS 2 Action 모사."""
from signal import SIGINT, SIGTERM, signal
from threading import Event, Lock
from time import monotonic, sleep

import rclpy
from fab_interfaces.action import DeviceJob, LoadPods
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from bridge import DEVICES


# 장치마다 Action 서버를 하나 엽니다. 정해진 시간으로 가공과 운반을 모사하고 진행률을 반환합니다.
class MockDevice:
    def __init__(self, node, name, stopping):
        self.stopping = stopping
        self.lock = Lock()
        self.busy = False
        self.job_id = ""
        self.elapsed = 0.0
        self.server = ActionServer(
            node, DeviceJob, f"{name}/run_job", self.execute,
            goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

    def accept(self, goal):
        # 실행 콜백과 수락 콜백이 다른 스레드에서 돌아도 장치 하나에는 목표 하나만 수락합니다.
        with self.lock:
            if self.busy or not goal.job_id or not 0 < goal.seconds:
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def execute(self, goal):
        try:
            job = goal.request
            # 작업 ID가 같으면 이전 누적 시간을 이어서 사용합니다. 새 작업 ID를 받으면 진행률을 초기화합니다.
            if self.job_id != job.job_id:
                self.job_id = job.job_id
                self.elapsed = 0.0
            started = monotonic() - self.elapsed
            while not self.stopping.is_set():
                # 취소가 오면 마지막 진행을 남기고 결과를 돌려줍니다. 다음번 같은 작업 목표에서 해당 지점부터 시간을 계산합니다.
                if goal.is_cancel_requested:
                    goal.canceled()
                    return DeviceJob.Result()
                self.elapsed = min(monotonic() - started, job.seconds)
                goal.publish_feedback(DeviceJob.Feedback(progress=self.elapsed / job.seconds))
                if self.elapsed >= job.seconds:
                    goal.succeed()
                    return DeviceJob.Result(completed=True)
                sleep(0.1)
            goal.abort()
            return DeviceJob.Result()
        finally:
            with self.lock:
                self.busy = False


class MockLoad:
    def __init__(self, node, name):
        self.server = ActionServer(
            node, LoadPods, f"{name}/load", self.execute,
            callback_group=ReentrantCallbackGroup(), cancel_callback=lambda _: CancelResponse.ACCEPT,
        )

    def execute(self, goal):
        job = goal.request
        pods = list(job.pods)
        slots = list(job.rack_slots) or ["S3", "S4"][:len(pods)]
        if not pods or len(set(pods)) != len(pods) or len(pods) != len(slots) or len(set(slots)) != len(slots) or any(slot not in {"S3", "S4"} for slot in slots):
            goal.abort()
            return LoadPods.Result(failed_pods=pods, reasons=["지원하는 랙 칸은 S3·S4입니다."] * len(pods))
        result = LoadPods.Result()
        for pod, slot in zip(pods, slots):
            if goal.is_cancel_requested:
                break
            # 취소가 들어와도 시작한 Pod는 랙에 올린 뒤 취소 결과를 보냅니다.
            for phase in ("관찰", "집기", "싣기"):
                goal.publish_feedback(LoadPods.Feedback(loaded=result.loaded, current_pod=pod, phase=phase))
                sleep(0.3)
            result.loaded_pods = [*result.loaded_pods, pod]
            result.loaded_slots = [*result.loaded_slots, slot]
            result.loaded += 1
        result.success = result.loaded == len(pods)
        if goal.is_cancel_requested:
            goal.canceled()
        else:
            goal.succeed()
        return result


def main():
    # 프로세스 종료 신호를 직접 받아 실행 콜백을 먼저 마칩니다. ROS 컨텍스트는 콜백 정리가 끝난 뒤 내립니다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = Event()
    for sig in (SIGINT, SIGTERM):
        signal(sig, lambda *_: stopping.set())
    node = Node("mock_devices", namespace="/fabflow")
    devices = [MockDevice(node, name, stopping) for name in DEVICES]
    loads = [MockLoad(node, name) for name in DEVICES]
    # 여러 장치의 목표와 취소 콜백이 동시에 처리되도록 실행 스레드를 장치 수보다 넉넉하게 둡니다.
    executor = MultiThreadedExecutor(num_threads=len(devices) + 2)
    executor.add_node(node)
    try:
        while not stopping.is_set():
            executor.spin_once(timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stopping.set()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
