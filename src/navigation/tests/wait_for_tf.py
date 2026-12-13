"""Read-only launch prerequisite; never sends motion commands."""
import sys
import time
import rclpy
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('amr_trial_tf_readiness')
buffer = Buffer()
listener = TransformListener(buffer, node)
deadline = time.monotonic() + 12.
first = None
ready = False
try:
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        if buffer.can_transform('map', sys.argv[1] + '/base_link', rclpy.time.Time()):
            first = first or time.monotonic()
            if time.monotonic() - first >= .5:
                ready = True
                break
        else:
            first = None
finally:
    print('TF ready' if ready else 'TF startup timeout', flush=True)
    node.destroy_node()
    rclpy.shutdown()
raise SystemExit(0 if ready else 1)
