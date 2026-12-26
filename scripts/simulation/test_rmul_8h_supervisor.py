#!/usr/bin/env python3
"""Unit tests for debug-console recording ownership in the RMUL supervisor."""

import importlib.util
import io
from pathlib import Path
import unittest
import urllib.error
from unittest.mock import patch


SCRIPT = Path(__file__).with_name("rmul_8h_supervisor.py")
SPEC = importlib.util.spec_from_file_location("rmul_8h_supervisor", SCRIPT)
SUPERVISOR = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(SUPERVISOR)


class RecordingLifecycleTest(unittest.TestCase):
    def test_api_http_error_preserves_debug_console_reason(self):
        body = '{"valid":false,"error":"已有实时录制在运行"}'.encode("utf-8")
        error = urllib.error.HTTPError(
            "http://debug/api/record/start", 400, "Bad Request", {}, io.BytesIO(body))
        with patch.object(SUPERVISOR.urllib.request, "urlopen", side_effect=error):
            with self.assertRaisesRegex(RuntimeError, "已有实时录制在运行"):
                SUPERVISOR.api_json("/api/record/start", {})

    def test_start_refuses_to_take_over_an_existing_recording(self):
        with patch.object(SUPERVISOR, "api_json", return_value={
                "state": "recording", "id": "another-session"}) as request:
            with self.assertRaisesRegex(RuntimeError, "another-session"):
                SUPERVISOR.start_recording()
        request.assert_called_once_with("/api/record/status")

    def test_stop_reviews_then_discards_only_owned_recording(self):
        responses = [
            {"state": "stopped", "id": "owned-session"},
            {"duration_ms": 123, "controller": [1, 2], "truth": [1],
             "trajectory": [1, 2, 3]},
            {"ok": True},
        ]
        with patch.object(SUPERVISOR, "api_json", side_effect=responses) as request:
            _, review = SUPERVISOR.stop_review_discard("owned-session")
        self.assertEqual(review, {
            "duration_ms": 123, "diagnostics": 2, "truth_samples": 1,
            "trajectory_samples": 3, "controller_sample_stride": 1,
            "controller_samples": [1, 2],
        })
        self.assertEqual(
            request.call_args_list[-1].args,
            ("/api/recordings/discard", {"id": "owned-session"}),
        )

    def test_review_keeps_only_bounded_controller_diagnostic_samples(self):
        rows = [[index, {"phase": index, "requested_vx": index / 10,
                         "unrelated_blob": "x" * 1000}] for index in range(20)]
        responses = [
            {"state": "stopped", "id": "owned-session"},
            {"controller": rows, "truth": [], "trajectory": []},
            {"ok": True},
        ]
        with patch.object(SUPERVISOR, "api_json", side_effect=responses):
            _, review = SUPERVISOR.stop_review_discard("owned-session")
        self.assertEqual(review["controller_sample_stride"], 2)
        self.assertEqual(len(review["controller_samples"]), 10)
        self.assertEqual(
            review["controller_samples"][0],
            [0, {"phase": 0, "requested_vx": 0.0, "unrelated_blob": "x" * 128}],
        )

    def test_stop_refuses_to_stop_a_recording_owned_by_another_session(self):
        with patch.object(SUPERVISOR, "api_json", return_value={
                "state": "recording", "id": "another-session"}) as request:
            with self.assertRaisesRegex(RuntimeError, "another-session"):
                SUPERVISOR.stop_review_discard("owned-session")
        request.assert_called_once_with("/api/record/status")


if __name__ == "__main__":
    unittest.main()
