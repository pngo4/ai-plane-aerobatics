"""Offline regression checks for causal training-data conversion.

    python3 -m unittest discover -s tests
"""

import csv
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "tools"))
from log_to_csv import (Attempt, Calibration, build_rows, collect_topics,
                        normalize_actions, read_attempts, validate_output)
import log_to_csv
from log_io import iter_log_messages


def message(kind, t_s, **fields):
    return SimpleNamespace(get_type=lambda: kind, TimeUS=round(t_s * 1e6), **fields)


class TrainingDataTests(unittest.TestCase):
    def setUp(self):
        self.calibration = Calibration((1, 2, 4, 3), (1000,) * 4,
                                       (1500,) * 4, (2000,) * 4)
        self.attempt = Attempt("one", "roll", 1, 1.2, "accepted", "train")
        self.messages = [message("MODE", 0, ModeNum=5)]
        for t_s in (1, 1.05, 1.1, 1.15, 1.2):
            self.messages.extend((message("IMU", t_s, GyrX=0.1, GyrY=0.2, GyrZ=0.3, I=0),
                                  message("ARSP", t_s, Airspeed=22, I=0),
                                  message("POS", t_s, RelHomeAlt=100),
                                  message("RCIN", t_s, C1=1750, C2=1500, C3=1250, C4=1000),
                                  message("ATT", t_s, Roll=90, Pitch=0, Yaw=180)))

    def topics(self, messages=None):
        return collect_topics(self.messages if messages is None else messages,
                              "rcin", self.calibration)

    def test_conversion_units_mapping_split_and_exclusive_end(self):
        rows, report = build_rows(self.topics(), [self.attempt], self.calibration, "rcin")
        self.assertEqual(len(rows), 4)
        self.assertAlmostEqual(rows[0]["roll_rad"], math.pi / 2)
        self.assertEqual(rows[0]["aileron"], 0.5)
        self.assertEqual(rows[0]["rudder"], -1)
        self.assertEqual(rows[0]["throttle"], 0.25)
        self.assertEqual(rows[0]["mode_num"], 5)
        self.assertTrue(all(row["split"] == "train" for row in rows))
        self.assertEqual(report[0]["kept"], 4)

    def test_no_future_action_leakage(self):
        records = [m for m in self.messages if m.get_type() != "RCIN"]
        records.append(message("RCIN", 1.075, C1=2000, C2=1500, C3=1500, C4=1500))
        rows, report = build_rows(self.topics(records), [self.attempt], self.calibration, "rcin")
        self.assertEqual([round(row["t_s"], 2) for row in rows], [1.1, 1.15])
        self.assertEqual(report[0]["dropped"], {"missing_RCIN": 2})

    def test_stale_data_rejected_without_interpolation(self):
        topics = self.topics()
        topics["POS"] = [(1, (100,)), (1.2, (110,))]
        rows, report = build_rows(topics, [self.attempt], self.calibration, "rcin", max_age_s=0.06)
        self.assertEqual(len(rows), 2)
        self.assertEqual(report[0]["dropped"], {"stale_POS": 2})

    def test_rejected_attempts_never_exported(self):
        rejected = Attempt("bad", "loop", 0, 0.5, "rejected", "test")
        rows, report = build_rows(self.topics(), [rejected, self.attempt], self.calibration, "rcin")
        self.assertTrue(all(row["attempt_id"] == "one" for row in rows))
        self.assertEqual(report[0]["kept"], 0)

    def test_pwm_is_not_clipped_and_reverse_is_explicit(self):
        with self.assertRaisesRegex(ValueError, "invalid_pwm"):
            normalize_actions((999, 1500, 1500, 1500), self.calibration)
        reverse = Calibration((1, 2, 4, 3), (1000,) * 4, (1400,) * 4,
                              (2000,) * 4, ("aileron", "throttle"))
        self.assertEqual(normalize_actions((1700, 1200, 1400, 1250), reverse),
                         (-0.5, -0.5, 0, 0.75))

    def test_throttle_trim_can_equal_calibration_endpoints(self):
        for throttle_trim in (1000, 2000):
            calibration = Calibration((1, 2, 4, 3), (1000,) * 4,
                                      (1500, 1500, 1500, throttle_trim), (2000,) * 4)
            calibration.validate()
            self.assertEqual(normalize_actions((1500, 1500, 1500, 1250), calibration)[3], 0.25)
        with self.assertRaisesRegex(ValueError, "surface trim"):
            Calibration((1, 2, 4, 3), (1000,) * 4, (1000,) * 4, (2000,) * 4).validate()

    def test_cli_writes_csv_and_provenance_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as temp:
            source = Path(temp) / "flight.BIN"
            labels = Path(temp) / "attempts.csv"
            output = Path(temp) / "training.csv"
            source.write_bytes(b"mock decoder source")
            labels.write_text("attempt_id,maneuver,start_s,end_s,status,split\n"
                              "one,roll,1,1.2,accepted,train\n", encoding="utf-8")
            argv = ["log_to_csv.py", str(source), "--attempts", str(labels),
                    "--actions", "rcin", "--channels", "1,2,4,3",
                    "--pwm-min", "1000,1000,1000,1000", "--pwm-trim", "1500,1500,1500,1000",
                    "--pwm-max", "2000,2000,2000,2000", "--out", str(output)]
            with patch.object(sys, "argv", argv), \
                 patch.object(log_to_csv, "iter_log_messages", return_value=iter(self.messages)), \
                 patch("builtins.print"):
                log_to_csv.main()
            with output.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            metadata = json.loads(output.with_suffix(".metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(len(rows), 4)
            self.assertEqual(metadata["row_count"], 4)
            self.assertEqual(metadata["source_sha256"], log_to_csv.file_sha256(source))
            self.assertEqual(metadata["labels"][0]["start_s"], 1)
            self.assertEqual(metadata["calibration"]["trim"][-1], 1000)
            original = output.read_bytes()
            with patch.object(sys, "argv", argv), self.assertRaisesRegex(SystemExit, "already exists"):
                log_to_csv.main()
            self.assertEqual(output.read_bytes(), original)

    def test_shared_reader_closes_after_success_and_decode_error(self):
        with tempfile.TemporaryDirectory() as temp:
            source = Path(temp) / "flight.BIN"
            source.write_bytes(b"mock decoder source")
            connection = MagicMock()
            fake_pymavlink = SimpleNamespace(mavutil=SimpleNamespace(
                mavlink_connection=MagicMock(return_value=connection)))
            with patch.dict(sys.modules, {"pymavlink": fake_pymavlink}):
                connection.recv_match.side_effect = [self.messages[0], None]
                self.assertEqual(list(iter_log_messages(source, ["MODE"])), [self.messages[0]])
                connection.close.assert_called_once()
                connection.reset_mock()
                connection.recv_match.side_effect = ValueError("bad log record")
                with self.assertRaisesRegex(ValueError, "bad log record"):
                    list(iter_log_messages(source, ["MODE"]))
                connection.close.assert_called_once()

    def test_nonfinite_and_invalid_pwm_counted(self):
        topics = self.topics()
        topics["RCIN"][0] = (1, (999, 1500, 1500, 1500))
        topics["ATT"][1] = (1.05, (math.nan, 0, 0))
        rows, report = build_rows(topics, [self.attempt], self.calibration, "rcin")
        self.assertEqual(len(rows), 2)
        self.assertEqual(report[0]["dropped"], {"invalid_pwm": 1, "non_finite": 1})

    def test_multiple_instances_do_not_mix(self):
        records = self.messages + [message("IMU", 0, I=1, GyrX=99, GyrY=99, GyrZ=99)]
        self.assertEqual(self.topics(records)["IMU"][0][1], (0.1, 0.2, 0.3))

    def test_time_reset_and_missing_fields_fail(self):
        with self.assertRaisesRegex(ValueError, "backwards"):
            self.topics(self.messages + [message("ATT", 0.1, Roll=0, Pitch=0, Yaw=0)])
        with self.assertRaisesRegex(ValueError, "required numeric"):
            self.topics([message("ATT", 0, Roll=0)])

    def test_empty_accepted_attempt_fails(self):
        topics = self.topics()
        topics["RCIN"] = [(2, (1500,) * 4)]
        with self.assertRaisesRegex(ValueError, "no usable samples"):
            build_rows(topics, [self.attempt], self.calibration, "rcin")

    def test_attempt_validation_blocks_overlap_and_unknown_status(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "attempts.csv"
            header = "attempt_id,maneuver,start_s,end_s,status,split\n"
            path.write_text(header + "one,roll,1,3,accepted,train\ntwo,roll,2,4,accepted,test\n")
            with self.assertRaisesRegex(ValueError, "overlap"):
                read_attempts(path)
            path.write_text(header + "one,roll,1,3,aborted,train\n")
            with self.assertRaisesRegex(ValueError, "status"):
                read_attempts(path)

    def test_output_guard_and_calibration_validation(self):
        repo = Path(__file__).resolve().parents[1]
        with self.assertRaisesRegex(ValueError, "data/processed"):
            validate_output(repo / "tracked.csv")
        validate_output(repo / "data" / "processed" / "new.csv")
        with self.assertRaisesRegex(ValueError, "distinct"):
            Calibration((1, 1, 2, 3), (1000,) * 4, (1500,) * 4, (2000,) * 4).validate()


if __name__ == "__main__":
    unittest.main()
