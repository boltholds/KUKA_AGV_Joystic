import json
import tempfile
import unittest
from pathlib import Path
from vda_mission import Visit, draft, load_draft, telemetry_evidence, evidence_summary, capabilities


class MissionTests(unittest.TestCase):
    def test_branch_revisit_and_lift_intents(self):
        points = [Visit("1", 0, 0), Visit("2", 0, 1),
                  Visit("3", 1, 1, "Lift up"), Visit("2", 0, 1),
                  Visit("4", 0, 2), Visit("5", 1, 2, "Lift down")]
        obj = draft("1591131", "lab", points)
        self.assertEqual([v["sequence_id"] for v in obj["visits"]], [0,2,4,6,8,10])
        self.assertEqual([e["sequence_id"] for e in obj["legs"]], [1,3,5,7,9])
        self.assertEqual(obj["visits"][3]["point_id"], "2")
        self.assertEqual(obj["visits"][2]["intent"], "Lift up")
        self.assertEqual(obj["visits"][-1]["intent"], "Lift down")
        self.assertTrue(obj["draft"])
        self.assertIsNone(obj["vda_map_id"])
        self.assertNotIn("headerId", obj)
        self.assertNotIn("nodes", obj)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/"mission.json"
            p.write_text(json.dumps(obj))
            self.assertEqual(load_draft(p, "1591131"), ("lab", points))
            with self.assertRaises(ValueError):
                load_draft(p, "different")

    def test_reject_conflicting_point_identity(self):
        with self.assertRaises(ValueError):
            draft("1591131", "lab", [Visit("P1", 1, 1), Visit("P1", 2, 1)])

    def test_invalid_coordinates_and_intent(self):
        for bad in [True, float("nan"), float("inf"), "not a number", 1e7, None]:
            with self.assertRaises(ValueError):
                Visit("P", bad, 0)
        with self.assertRaises(ValueError):
            Visit("P", 0, 0, "pick")

    def test_reject_missing_map_or_short_route(self):
        with self.assertRaises(ValueError):
            draft("1591131", "", [Visit("P", 0, 0), Visit("B", 1, 0)])
        with self.assertRaises(ValueError):
            draft("1591131", "lab", [Visit("P", 0, 0)])

    def test_no_assumption_from_missing_or_other_robot_reports(self):
        messages = {
            "connection": ({"serialNumber":"1591131", "connectionState":"ONLINE"}, True, 10.),
            "factsheet": ({"serialNumber":"wrong", "protocolFeatures":{"agvActions":[{"actionType":"pick"}]}}, False, 10.)
        }
        evidence = telemetry_evidence(messages, "1591131", 12.)
        self.assertEqual(evidence["connection"]["received_age_s"], 2.)
        self.assertTrue(evidence["connection"]["retained"])
        self.assertEqual(capabilities(evidence), [])
        self.assertIn("retained", evidence_summary(evidence))
        self.assertIn("No advertised actions", evidence_summary(evidence))

    def test_capability_report_preserves_parameters(self):
        action = {"actionType":"vendorAction", "actionScopes":["NODE"], "actionParameters":[{"key":"height"}]}
        reports = {"factsheet": ({"serialNumber":"1591131", "protocolFeatures":{"agvActions":[None, action]}}, True, 1.)}
        evidence = telemetry_evidence(reports, "1591131", 5.)
        self.assertEqual(capabilities(evidence), [action])
        self.assertIn("height", evidence_summary(evidence))
        self.assertNotIn("pick", evidence_summary(evidence))

    def test_malformed_factsheet_does_not_infer_support(self):
        evidence = {"factsheet":{"report":{"protocolFeatures": "invalid"}}}
        self.assertEqual(capabilities(evidence), [])
