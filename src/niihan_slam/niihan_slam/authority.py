"""Fail closed on competing authorities in the dedicated Pi ROS domain."""


class Authorities:
    def __init__(self, model, mapping):
        self.edges = {name: tuple(edge) for name, edge in model.items()}
        self.edges.update(odom=('map', False), base_nav=('odom', False),
                          base_footprint=('odom', False))
        self.dynamic = {'lio_tf_filter', 'robot_state_publisher'}
        if not mapping:
            self.dynamic.add('saved_map_localizer')
        self.pending = {'base_link', 'unitree_l2_link', 'imu_link'}
        self.ready = False

    def observe(self, parent, child, fixed):
        if self.edges.get(child) != (parent, fixed):
            raise RuntimeError(f'Unexpected TF parent, child or stream for {parent} -> {child}')
        self.pending.discard(child)

    def check(self, dynamic, publishers):
        # Jazzy rclpy does not expose the writer GID in callback metadata.
        # Check the dedicated graph and the actual parent/child pairs independently.
        self.ready = False
        if len(dynamic) != len(set(dynamic)) or not set(dynamic) <= self.dynamic:
            raise RuntimeError(f'Unexpected or duplicate /tf broadcasters: {dynamic}')
        ready = not self.pending and 'lio_tf_filter' in dynamic
        for topic, (expected, names) in publishers.items():
            if len(names) > 1 or any(name != expected for name in names):
                raise RuntimeError(f'Conflicting publishers on {topic}: {names}')
            if not names:
                ready = False
        self.ready = ready
