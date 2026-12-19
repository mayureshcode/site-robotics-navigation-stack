"""Exercise installed simulation changes without ROS or a running robot."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import unittest

from patch_dashboard import patch_gateway, patch_intent

SRC = Path(__file__).resolve().parents[2] / "src"


class TransitionTests(unittest.TestCase):
    def test_goal_acceptance(self):
        source = patch_intent((SRC / "niihan_dashboard/niihan_dashboard/ros_bridge.py").read_text())
        auto, = [n.value for n in ast.walk(ast.parse(source)) if isinstance(n, ast.Assign)
                 and any(isinstance(t, ast.Name) and t.id == "auto" for t in n.targets)]
        check = compile(ast.Expression(auto), "auto", "eval")
        op = {}
        ctx = dict(self=NS(safety_manager=NS(mode="AUTO")), op=op, holding=False)
        for handle in (None, object(), None, object()):
            op.update(handle=handle)
            self.assertEqual(eval(check, ctx), handle is not None)
        for flag in ("arrival_pending", "cancelling", "capture_pending", "paused", "pausing"):
            op[flag] = True
            self.assertFalse(eval(check, ctx))
            del op[flag]
        ctx["holding"] = True
        self.assertFalse(eval(check, ctx))

    def test_tf_boundary(self):
        source = patch_gateway((SRC / "niihan_bringup/niihan_bringup/common_nodes.py").read_text())
        method, = [n for n in ast.walk(ast.parse(source)) if isinstance(n, ast.FunctionDef)
                   and n.name == "policy_pose"]
        ctx = dict(math=math, rclpy=Mock(), TransformException=RuntimeError)
        exec(compile(ast.Module([method], []), "policy_pose", "exec"), ctx)
        robot = Mock(limits={"tf": .5}, timing_diagnostics=False)
        robot.get_clock.return_value.now.return_value.nanoseconds = 1000000000
        tf = robot.policy_tf.lookup_transform.return_value
        tf.transform.translation = NS(x=1., y=2.)
        for ns, expected in [(100000000, (1., 2.)), (100000001, None)]:
            tf.header.stamp = NS(sec=1, nanosec=ns)
            self.assertEqual(ctx["policy_pose"](robot, 0), expected)

    def test_guard(self):
        pkg = SRC / "niihan_bringup/niihan_bringup"
        source = (pkg / "common_nodes.py").read_text()
        def run(code, age, lease, limits):
            cls, = [n for n in ast.parse(code).body if getattr(n, "name", "") == "MotionGateway"]
            tick, = [n for n in cls.body if getattr(n, "name", "") == "tick"]
            ctx = dict(timed=lambda fn: fn, time=NS(monotonic=lambda: 10.), math=math,
                       Twist=lambda: NS(linear=NS(), angular=NS()))
            exec((pkg / "deployment_guard.py").read_text(), ctx)
            exec(compile(ast.Module([tick], []), "tick", "exec"), ctx)
            robot = Mock(limits={"health": .3, "lease": .5}, hardened=True, intent=True, intent_since=9., intent_time=9.95, permission_time=10.,
                         require_lease=True, lease_time=10., lease_ok=lease, require_spatial=True,
                         last_tick=9.98, last_output=(.1, 0.), last_guard_report=10.,
                         linear_accel=.3, angular_accel=.6, guard=ctx["FaultLatch"]())
            robot.guard.reset(8., True, True, True)
            robot.state.received = 10.-age
            robot.state.timeout = .25
            robot.state.output.return_value = (.1, 0.)
            robot.prerequisites.return_value = lease and limits != (0., 0.)
            robot.spatial_limits.return_value = limits
            robot.policy_time = robot.map_time = 10.
            ctx["tick"](robot)
            return (robot.guard.reason, robot.last_output, robot.state.received), robot.get_logger().warning
        for age, lease, limits, reason in [
                (.25, True, (.3, .6), None), (.251, True, (.3, .6), "command_gap"),
                (.01, False, (.3, .6), "lease_unavailable"),
                (.01, True, (0., 0.), "spatial_inhibit"),
                (math.inf, True, (.3, .6), "no_valid_command")]:
            old, _ = run(source, age, lease, limits)
            new, warning = run(patch_gateway(source), age, lease, limits)
            self.assertEqual(old, new)
            if reason:
                self.assertEqual(new[1], (0., 0.))
                self.assertIn(reason, warning.call_args.args[0])
            else:
                warning.assert_not_called()


if __name__ == "__main__":
    unittest.main()
