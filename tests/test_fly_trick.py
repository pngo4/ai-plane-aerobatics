"""Guard and geometry regression tests; no SITL, hardware, or pymavlink required."""

from __future__ import annotations

import hashlib
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "tools"))
import fly_trick as tricks


class Message(SimpleNamespace):
    def get_type(self) -> str:
        return self.name

    def get_srcSystem(self) -> int:
        return getattr(self, "system", 1)

    def get_srcComponent(self) -> int:
        return getattr(self, "component", 1)


MAVUTIL = SimpleNamespace(mavlink=SimpleNamespace(MAV_AUTOPILOT_ARDUPILOTMEGA=3,
                          MAV_CMD_REQUEST_MESSAGE=512, MAVLINK_MSG_ID_AUTOPILOT_VERSION=148),
                          mode_string_v10=lambda msg: msg.mode)


def fresh_state() -> tricks.FlightState:
    state = tricks.FlightState(MAVUTIL, 8)
    for message in [
        Message(name="HEARTBEAT", autopilot=3, mode="FBWA"),
        Message(name="RC_CHANNELS", chan8_raw=2000, chan9_raw=1000),
        Message(name="ATTITUDE", roll=0.0, pitch=0.0, yaw=0.0),
        Message(name="GLOBAL_POSITION_INT", relative_alt=40000),
        Message(name="VFR_HUD", airspeed=12.0),
    ]:
        state.observe(message)
    state.expected_mode = "FBWA"
    return state


class GeometryTests(unittest.TestCase):
    def test_left_turn_uses_negative_radius_and_bank(self) -> None:
        command, args = tricks.trick_arguments("left-turn", 30, 12)
        self.assertEqual(command, 28)
        self.assertEqual(args[0], -30)
        self.assertLess(args[1], 0)
        self.assertEqual(args[2:], (90, 0))

    def test_loop_phase_survives_euler_pitch_singularity(self) -> None:
        phases = []
        # Euler representations of an upright inside loop through the top.
        for rotation_deg in range(0, 361, 15):
            rotation_rad = math.radians(rotation_deg)
            pitch_rad = math.asin(math.sin(rotation_rad))
            yaw_rad = 0.0 if math.cos(rotation_rad) >= 0 else math.pi
            phases.append(tricks.loop_phase_deg(pitch_rad, yaw_rad, 0))
        total_deg = sum(tricks.wrap_deg(b - a) for a, b in zip(phases, phases[1:]))
        self.assertAlmostEqual(total_deg, 360)

    def test_pinned_verification_uses_git_blob_header(self) -> None:
        data = b"exact pinned script\n"
        expected = hashlib.sha1(b"blob 20\0" + data).hexdigest()
        path = Path("script.lua")
        with patch.object(Path, "read_bytes", return_value=data), \
             patch.object(tricks, "LUA_GIT_BLOB", expected):
                tricks.verify_lua(path)
        with patch.object(Path, "read_bytes", return_value=data + b"-- changed\n"), \
             patch.object(tricks, "LUA_GIT_BLOB", expected):
                with self.assertRaisesRegex(ValueError, "does not match"):
                    tricks.verify_lua(path)


class GuardTests(unittest.TestCase):
    def test_observer_filters_other_systems_and_components(self) -> None:
        messages = iter([Message(name="ATTITUDE", system=2),
                         Message(name="ATTITUDE", component=190),
                         Message(name="ATTITUDE")])
        seen = []
        connection = SimpleNamespace(target_system=1, target_component=1,
                                     recv_match=lambda **_kwargs: next(messages))
        observed = tricks.ObservedConnection(connection, seen.append)
        message = observed.recv_match(blocking=True, timeout=1)
        self.assertEqual(seen, [message])
        self.assertEqual(message.get_srcSystem(), 1)
        self.assertEqual(message.get_srcComponent(), 1)

    def test_physical_trick_switch_must_start_cancelled(self) -> None:
        state = fresh_state()
        state.expected_mode = None
        state.trick_switch_pwm = 1500
        connection = SimpleNamespace(motors_armed=lambda: False, target_system=1, target_component=1,
                                     mav=SimpleNamespace(command_long_send=lambda *_args: None),
                                     recv_match=lambda **_kwargs: Message(name="AUTOPILOT_VERSION",
                                                                        flight_sw_version=0x040603FF))
        plane = SimpleNamespace(m=connection, get_param=lambda name: 10 if name == "SIM_SPEEDUP" else 46,
                                update=lambda _timeout: None)
        fake_roll = SimpleNamespace(field_rectangle=None, setup_aerobatics=lambda *_args: self.fail("setup ran"))
        with patch.dict(sys.modules, {"fly_roll": fake_roll, "pymavlink": SimpleNamespace(mavutil=MAVUTIL)}):
            with self.assertRaisesRegex(tricks.FlightAbort, "Physical RC9"):
                tricks.configure(plane, state, tricks.parse_args("loop", []), "loop")

    def test_pilot_switch_has_priority_over_stale_stream(self) -> None:
        state = fresh_state()
        state.switch_pwm = 1000
        state.seen.clear()
        with self.assertRaises(tricks.PilotTakeover):
            state.check(airborne=True)

    def test_pilot_mode_change_has_priority_over_autonomous_abort(self) -> None:
        state = fresh_state()
        state.mode = "MANUAL"
        state.breached = True
        with self.assertRaises(tricks.PilotTakeover):
            state.check(airborne=True)

    def test_stale_attitude_aborts_during_initial_climb(self) -> None:
        state = fresh_state()
        state.seen["ATTITUDE"] -= 2
        with self.assertRaisesRegex(tricks.FlightAbort, "ATTITUDE"):
            state.check(airborne=False)

    def test_other_gcs_heartbeat_cannot_refresh_vehicle_stream(self) -> None:
        state = fresh_state()
        previous_s = state.seen["HEARTBEAT"]
        state.observe(Message(name="HEARTBEAT", autopilot=8, mode="GCS", system=255))
        self.assertEqual(state.seen["HEARTBEAT"], previous_s)
        self.assertEqual(state.mode, "FBWA")

    def test_fence_breach_is_sticky(self) -> None:
        state = fresh_state()
        state.observe(Message(name="FENCE_STATUS", breach_status=1))
        state.observe(Message(name="FENCE_STATUS", breach_status=0))
        with self.assertRaisesRegex(tricks.FlightAbort, "geofence"):
            state.check(airborne=True)

    def test_actual_lua_start_message_and_abort(self) -> None:
        state = fresh_state()
        state.observe(Message(name="STATUSTEXT", text="Trick 1 started (Loop)"))
        self.assertTrue(state.started)
        state.observe(Message(name="STATUSTEXT", text="Too low altitude, aborting"))
        state.observe(Message(name="STATUSTEXT", text="Finishing Loop"))
        with self.assertRaisesRegex(tricks.FlightAbort, "aborted"):
            state.check(airborne=True)

    def test_nonfinite_attitude_fails_loudly(self) -> None:
        state = fresh_state()
        state.pitch_rad = math.nan
        with self.assertRaisesRegex(tricks.FlightAbort, "non-finite"):
            state.check()

    def test_release_values_for_extended_channels(self) -> None:
        calls = []
        plane = SimpleNamespace(m=SimpleNamespace(target_system=1, target_component=1,
                                mav=SimpleNamespace(rc_channels_override_send=lambda *args: calls.append(args))))
        tricks.release_overrides(plane)
        self.assertEqual(calls[0][2:10], (0,) * 8)
        self.assertEqual(calls[0][10:], (65534,) * 10)

    def test_failed_sitl_gate_sends_no_cleanup_commands(self) -> None:
        calls = []
        connection = SimpleNamespace(target_system=1, target_component=1,
                                     close=lambda: calls.append("close"))
        plane = SimpleNamespace(m=connection)
        fake_roll = SimpleNamespace(Plane=lambda _: plane, SWITCH_CANCEL=1000)
        fake_pymavlink = SimpleNamespace(mavutil=MAVUTIL)
        with patch.dict(sys.modules, {"fly_roll": fake_roll, "pymavlink": fake_pymavlink}), \
             patch.object(tricks, "verify_lua"), \
             patch.object(tricks, "configure", side_effect=tricks.FlightAbort("not SITL")), \
             patch.object(tricks, "release_overrides") as release:
            result = tricks.main("loop", [])
        self.assertEqual(result, 1)
        release.assert_not_called()
        self.assertEqual(calls, ["close"])

    def test_pilot_takeover_releases_without_rtl_or_cancel(self) -> None:
        calls = []
        connection = SimpleNamespace(target_system=1, target_component=1,
                                     close=lambda: calls.append("close"),
                                     set_mode=lambda mode: calls.append(mode))
        plane = SimpleNamespace(m=connection, override=lambda *args: calls.append(args))
        def configure(_plane: object, state: tricks.FlightState, *_args: object) -> None:
            state.sitl_verified = True
        fake_roll = SimpleNamespace(Plane=lambda _: plane, SWITCH_CANCEL=1000)
        with patch.dict(sys.modules, {"fly_roll": fake_roll, "pymavlink": SimpleNamespace(mavutil=MAVUTIL)}), \
             patch.object(tricks, "verify_lua"), patch.object(tricks, "configure", side_effect=configure), \
             patch.object(tricks, "change_mode", side_effect=tricks.PilotTakeover("MANUAL")), \
             patch.object(tricks, "release_overrides") as release:
            result = tricks.main("loop", [])
        self.assertEqual(result, 2)
        release.assert_called_once()
        self.assertEqual(calls, ["close"])

    def test_abort_and_sigint_cancel_then_rtl_then_release(self) -> None:
        for failure in (tricks.FlightAbort("timeout"), KeyboardInterrupt()):
            with self.subTest(failure=type(failure).__name__):
                calls = []
                connection = SimpleNamespace(target_system=1, target_component=1,
                                             close=lambda: calls.append("close"),
                                             motors_armed=lambda: True,
                                             set_mode=lambda mode: calls.append(mode))
                plane = SimpleNamespace(m=connection, override=lambda *args: calls.append(args))
                def configure(_plane: object, state: tricks.FlightState, *_args: object) -> None:
                    state.sitl_verified = True
                fake_roll = SimpleNamespace(Plane=lambda _: plane, SWITCH_CANCEL=1000)
                with patch.dict(sys.modules, {"fly_roll": fake_roll,
                                             "pymavlink": SimpleNamespace(mavutil=MAVUTIL)}), \
                     patch.object(tricks, "verify_lua"), patch.object(tricks, "configure", side_effect=configure), \
                     patch.object(tricks, "change_mode"), \
                     patch.object(tricks, "wait_checked", side_effect=failure), \
                     patch.object(tricks, "release_overrides", side_effect=lambda _: calls.append("release")):
                    result = tricks.main("loop", [])
                self.assertEqual(result, 1)
                self.assertEqual(calls, [(1000,), "RTL", "release", "close"])


if __name__ == "__main__":
    unittest.main()
