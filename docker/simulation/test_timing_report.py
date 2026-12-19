"""Pure Python checks for the Testyard observer and offline analyzer."""
import json
from pathlib import Path
import tempfile
import unittest

from analyze_timing import analyze
from timing_scenario import matches, ROUTE


class ReportTest(unittest.TestCase):
    def test_route(self):
        mission = dict(waypoints=[dict(frame="map", x=x, y=y, z=-.48) for x,y in ROUTE])
        self.assertTrue(matches(mission))
        mission["waypoints"][-1]["x"] = 20
        self.assertFalse(matches(mission))

    def test_missing_data_and_idle(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            trace = path / "trace.jsonl"
            trace.write_text("")
            (path/"container.log").write_text(
                "protected_command_timeout cause=command_gap\n"
                "first_fault protected_command_timeout\n"
                "[collision_monitor-1] extrapolation into the future\n"
                "Localization unavailable or stale. Navigation stopped.\n")
            result = analyze(path)
            self.assertFalse(result["recording_complete"])
            self.assertIsNone(result["margin_to_250ms_s"])
            rows = [dict(event="start", t=0),
                    dict(event="guard", t=.5, latched=True, reason="interlock_unavailable")]
            for t, epoch in [(1,1), (1.05,1), (1.12,1), (20,None), (30,3), (30.05,3)]:
                rows.append(dict(event="sample", t=t, name="safe", age=None,
                                 epoch=epoch, source=round(t*1e9)))
            rows.append(dict(event="end", t=600))
            trace.write_text("".join(json.dumps(r)+"\n" for r in rows))
            (path/"complete").touch()
            result = analyze(path)
            self.assertTrue(result["recording_complete"])
            self.assertFalse(result["route_completed"])
            for name in ("safe.active_dds", "safe.active_receive"):
                self.assertAlmostEqual(result["seconds"][name]["p95"], .07)
                self.assertEqual(result["seconds"][name]["n"], 3)
            self.assertAlmostEqual(result["margin_to_250ms_s"], .18)
            for key in ("protected_command_timeout", "interlock_latches",
                        "collision_tf_extrapolation", "localization_stops"):
                self.assertEqual(result["events"][key], 1)


if __name__ == "__main__":
    unittest.main()
