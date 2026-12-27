"""Fail closed on competing authorities in the dedicated Pi ROS domain."""


import time


_UNKNOWN = {'_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_', '_NODE_NAME_UNKNOWN_'}


class Authorities:
    def __init__(self, model, mapping, *, clock=time.monotonic):
        self.edges = {name: tuple(edge) for name, edge in model.items()}
        self.edges.update(odom=('map', False), base_nav=('odom', False),
                          base_footprint=('odom', False))
        self.dynamic = {'lio_tf_filter', 'robot_state_publisher'}
        if not mapping:
            self.dynamic.add('saved_map_localizer')
        self.pending = {'base_link', 'unitree_l2_link', 'imu_link'}
        self.ready = False
        self._clock = clock
        self._deadline = clock() + 10.0
        self._established = False

    def observe(self, parent, child, fixed):
        if self.edges.get(child) != (parent, fixed):
            raise RuntimeError(f'Unexpected TF parent, child or stream for {parent} -> {child}')
        self.pending.discard(child)

    def check(self, dynamic, publishers):
        # DDS endpoint metadata can precede node discovery. Never grant authority
        # while ownership is unresolved, and never ignore known conflicts.
        self.ready = False
        unresolved = []

        def known(topic, names):
            result = []
            for name in names:
                if name.lstrip('/') in _UNKNOWN:
                    unresolved.append(topic)
                else:
                    result.append(name)
            return result

        named = known('/tf', dynamic)
        if len(named) != len(set(named)) or not set(named) <= self.dynamic:
            raise RuntimeError(f'Unexpected or duplicate /tf broadcasters: {dynamic}')
        ready = not self.pending and 'lio_tf_filter' in named
        for topic, (expected, names) in publishers.items():
            named = known(topic, names)
            if len(named) > 1 or any(name != expected for name in named):
                raise RuntimeError(f'Conflicting publishers on {topic}: {names}')
            if not named:
                ready = False
        if unresolved:
            if self._established or self._clock() >= self._deadline:
                raise RuntimeError(f'Unresolved publisher identities on {sorted(set(unresolved))}')
            return
        self.ready = ready
        self._established |= ready
