"""Offline regression checks for the simulation-only dashboard overlay.

Run from repository root:
    python3 docker/simulation/test_dashboard_overlay.py
Node.js, if installed, additionally checks the patched JavaScript syntax.
"""
import ast
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from patch_dashboard import patch_browser, patch_server, patch_viewer, replace_once


ROOT = Path(__file__).resolve().parents[2]


class OverlayTests(unittest.TestCase):
    def test_server_safety_unchanged(self):
        source = (ROOT / "src/niihan_dashboard/niihan_dashboard/dashboard_node.py").read_text()
        result = patch_server(source)
        compile(result, "dashboard_node.py", "exec")
        def functions(text):
            return {node.name: ast.dump(node) for node in ast.walk(ast.parse(text))
                    if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))}
        old, new = functions(source), functions(result)
        for name in old:
            if name not in {"ws_handler", "safe_send", "send_telemetry", "run_websocket_server"}:
                self.assertEqual(old[name], new[name], name)
        self.assertIn("if self.ros_node.map_generation != last_map_generation:", result)
        self.assertIn("self.stop_owner(connection)", result)

    def test_browser_safety_and_syntax(self):
        web = ROOT / "src/niihan_dashboard/web/js"
        result = patch_browser((web / "dashboard.js").read_text())
        self.assertNotIn("if (confirm(", result)
        self.assertNotIn("if(confirm(", result)
        self.assertIn("now-lastTelemetryAt > 1500", result)
        self.assertIn("now-lastRenewSentAt >= 1000", result)
        self.assertIn("age > 1000", result)
        self.assertIn("performance.now()-lastTelemetryAt < 1000", result)
        self.assertIn("t.hardware_health?.ready && g?.fresh && g.enabled && !g.latched && g.prerequisites", result)
        self.assertIn("mapData = valid ? data : null", result)
        self.assertIn("Never reconnect or reacquire control automatically.", result)
        viewer = patch_viewer((web / "viewer3d.js").read_text())
        if shutil.which("node"):
            with tempfile.TemporaryDirectory() as directory:
                for name, content in [("dashboard.js", result), ("viewer3d.js", viewer)]:
                    path = Path(directory) / name
                    path.write_text(content)
                    subprocess.run(["node", "--check", str(path)], check=True)
                subprocess.run(["node", str(Path(__file__).with_name("test_confirmation.cjs")),
                                str(Path(directory) / "dashboard.js")], check=True)

    def test_unknown_upstream_fails_closed(self):
        for content in ["missing", "anchor anchor"]:
            with self.assertRaises(RuntimeError):
                replace_once(content, "anchor", "replacement")


if __name__ == "__main__":
    unittest.main()
