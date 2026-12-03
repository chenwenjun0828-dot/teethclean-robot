"""Generic registration evaluation and retired calibration input boundaries."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from perception.registration.evaluation import evaluate_checkpoints, quality_assessment
from perception.registration.registration_workflow import register_capture


class EvaluationTests(unittest.TestCase):
    def setUp(self):
        self.report = {"capture_id": "capture", "source_hashes": {"mandibular": "sha"}}
        self.payload = {**self.report, "source_scan_mm": [[0, 0, 0], [1, 0, 0], [0, 1, 0]],
                        "target_camera_mm": [[0, 0, 1], [1, 0, 1], [0, 1, 1]],
                        "independent_of_registration": True}

    def test_checkpoint_errors_are_withheld_3d_distances(self):
        result = evaluate_checkpoints(np.eye(4), self.payload, self.report)
        self.assertEqual(result["rms_mm"], 1.)
        self.assertEqual(result["p95_mm"], 1.)
        self.assertEqual(result["max_mm"], 1.)

    def test_capture_scan_and_landmark_reuse_are_checked(self):
        for change in ({"capture_id": "other"}, {"source_hashes": {}},
                       {"independent_of_registration": False}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                evaluate_checkpoints(np.eye(4), dict(self.payload, **change), self.report)
        with self.assertRaisesRegex(ValueError, "reuses"):
            evaluate_checkpoints(np.eye(4), self.payload, self.report, self.payload)

    def test_unconfigured_and_missing_evidence_do_not_pass_quality(self):
        self.assertEqual(quality_assessment({}, None, {})["status"], "not_configured")
        self.assertEqual(quality_assessment({}, None, {"max_checkpoint_p95_mm": .5})["status"], "not_evaluable")
        self.assertEqual(quality_assessment({"fitness": .5}, None, {"min_fitness": .9})["status"], "failed")
        self.assertFalse(quality_assessment({"fitness": 1.}, None, {"min_fitness": .9})["tooth_identity_verified"])


class RetiredFixedCameraTests(unittest.TestCase):
    def test_calibration_inputs_are_rejected_before_capture_io_or_output(self):
        for legacy in ({"T_base_camera_m": np.eye(4).tolist()},
                       {"base_calibration": {"path": "old-calibration.json", "sha256": "old"}},
                       {"base_calibration": {}}):
            with self.subTest(legacy=legacy), tempfile.TemporaryDirectory() as temporary:
                folder = Path(temporary)
                config = folder/'config.json'
                config.write_text(json.dumps({"data_source": "realsense", **legacy}), encoding='utf-8')
                output = folder/'registration'
                with patch('perception.registration.registration_workflow.load_capture') as capture:
                    with self.assertRaisesRegex(ValueError, 'Fixed external-camera calibration is retired'):
                        register_capture(folder/'missing-capture', config, 'mandibular', output)
                    capture.assert_not_called()
                self.assertFalse(output.exists())


if __name__ == '__main__':
    unittest.main()
