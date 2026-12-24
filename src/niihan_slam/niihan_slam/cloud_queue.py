"""Wait briefly for measurement-time TF without blocking the executor."""
from collections import deque


class CloudQueue:
    def __init__(self, now, ready, process):
        self.now = now
        self.ready = ready
        self.process = process
        self.pending = deque(maxlen=12)
        self.last = 0

    def push(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp > self.last and stamp <= self.now() + 50_000_000:
            self.pending.append((stamp, msg))
            self.drain()

    def drain(self):
        now = self.now()
        while self.pending:
            stamp, msg = self.pending[0]
            if stamp <= self.last or now-stamp > 1_000_000_000:
                self.pending.popleft()
                continue
            if not self.ready(msg):
                return
            self.last = stamp
            self.pending.popleft()
            self.process(msg)
            return  # bound work per callback


def attach_cloud_queue(node, target, extra_frame=None):
    from rclpy.time import Time

    def ready(msg):
        stamp = Time.from_msg(msg.header.stamp)
        return (node.tf.can_transform(target, msg.header.frame_id, stamp)
                and (not extra_frame or node.tf.can_transform(target, extra_frame, stamp)))

    queue = CloudQueue(lambda: node.get_clock().now().nanoseconds, ready, node.cloud)
    node.create_timer(.02, queue.drain)
    return queue.push
