#!/usr/bin/env python3
"""Comprehensive test suite for 2025 NUEDC Problem H planner and PX4 Offboard controller."""

from __future__ import annotations

import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from grid_model import (
    CRUISE_ALT_M,
    all_cells,
    all_valid_nfzs,
    format_cell,
    parse_cell,
    segment_hits_nfz_ned,
    validate_nfz,
)
from offboard_px4 import (
    BODY_REST_HEIGHT_M,
    CAM_FX_DEFAULT,
    CAM_X_OFFSET_M,
    CAM_Z_OFFSET_M,
    MAV_LANDED_STATE_IN_AIR,
    MAV_LANDED_STATE_ON_GROUND,
    PX4_CUSTOM_MAIN_MODE_OFFBOARD,
    PX4MissionRunner,
    load_and_validate_scenario,
    parse_gazebo_pose_v_text,
    pixel_offset_to_ned_delta,
    run_dry_run,
)
from planner import plan_mission, plot_plan


class _FakeMsg:
    def __init__(self, mtype: str, src_sys: int = 1, src_comp: int = 1, **fields):
        self._mtype = mtype
        self._src_sys = src_sys
        self._src_comp = src_comp
        for k, v in fields.items():
            setattr(self, k, v)

    def get_type(self) -> str:
        return self._mtype

    def get_srcSystem(self) -> int:
        return self._src_sys

    def get_srcComponent(self) -> int:
        return self._src_comp


class _MockPX4Master:
    """Minimal deterministic mock MAVLink autopilot for unit testing PX4MissionRunner."""

    def __init__(self, *, allow_arrival: bool = True, drop_offboard_after: int | None = None,
                 stale_after: int | None = None, confirm_on_ground: bool = True) -> None:
        self.target_system = 1
        self.target_component = 1
        self.allow_arrival = allow_arrival
        self.drop_offboard_after = drop_offboard_after
        self.stale_after = stale_after
        self.confirm_on_ground = confirm_on_ground

        self.queue: list[_FakeMsg] = []
        self.commands: list[tuple[int, float, float]] = []
        self.setpoints: list[tuple[float, float, float]] = []
        self.pos = [0.0, 0.0, 0.0]
        self.offboard = False
        self.armed = False
        self.landed_state = MAV_LANDED_STATE_ON_GROUND
        self.sp_count = 0

        self.mav = SimpleNamespace(
            command_long_send=self._command_long_send,
            set_position_target_local_ned_send=self._set_pos_target,
        )

    def wait_heartbeat(self, timeout: float = 10.0) -> _FakeMsg:
        return _FakeMsg("HEARTBEAT", custom_mode=0, base_mode=0)

    def _push_state(self) -> None:
        if self.stale_after is not None and self.sp_count >= self.stale_after:
            return
        cm = (PX4_CUSTOM_MAIN_MODE_OFFBOARD << 16) if self.offboard else 0
        bm = 0x80 if self.armed else 0
        self.queue.append(_FakeMsg("HEARTBEAT", custom_mode=cm, base_mode=bm))
        # Inject an unrelated system's garbage message to ensure filtering ignores it
        self.queue.append(_FakeMsg("LOCAL_POSITION_NED", src_sys=99, src_comp=1, x=99.0, y=99.0, z=-99.0))
        self.queue.append(_FakeMsg("LOCAL_POSITION_NED", x=self.pos[0], y=self.pos[1], z=self.pos[2]))
        self.queue.append(_FakeMsg("EXTENDED_SYS_STATE", landed_state=self.landed_state))

    def _command_long_send(self, _ts, _tc, cmd, _conf, p1, p2, *_rest) -> None:
        self.commands.append((int(cmd), float(p1), float(p2)))
        if int(cmd) == 176 and int(p2) == PX4_CUSTOM_MAIN_MODE_OFFBOARD:
            self.offboard = True
            self.queue.append(_FakeMsg("COMMAND_ACK", command=176, result=0))
        elif int(cmd) == 400:
            if p1 == 1.0:
                self.armed = True
            elif p1 == 0.0:
                assert p2 == 0.0, f"Unexpected force disarm param2={p2}"
                self.armed = False
            self.queue.append(_FakeMsg("COMMAND_ACK", command=400, result=0))
        self._push_state()

    def _set_pos_target(self, _t, _ts, _tc, _frame, _mask, x, y, z, *_rest) -> None:
        self.sp_count += 1
        self.setpoints.append((x, y, z))
        if self.drop_offboard_after is not None and self.sp_count >= self.drop_offboard_after:
            self.offboard = False
        if self.armed and self.allow_arrival:
            if z > 0.05:  # gentle contact push
                self.pos = [x, y, 0.0]
                if self.confirm_on_ground:
                    self.landed_state = MAV_LANDED_STATE_ON_GROUND
            else:
                self.pos = [x, y, z]
                if -z > 0.35:
                    self.landed_state = MAV_LANDED_STATE_IN_AIR
        self._push_state()

    def recv_match(self, blocking: bool = False):
        return self.queue.pop(0) if self.queue else None


class TestPlannerExhaustive(unittest.TestCase):
    def test_nfz_validation(self) -> None:
        validate_nfz([parse_cell("A3B3"), parse_cell("A4B3"), parse_cell("A5B3")])
        validate_nfz([parse_cell("A2B2"), parse_cell("A2B3"), parse_cell("A2B4")])
        with self.assertRaises(ValueError):
            validate_nfz([parse_cell("A7B1"), parse_cell("A8B1"), parse_cell("A9B1")])
        with self.assertRaises(ValueError):
            validate_nfz([parse_cell("A3B3"), parse_cell("A4B3"), parse_cell("A4B4")])
        with self.assertRaises(ValueError):
            validate_nfz([parse_cell("A1B1"), parse_cell("A3B1"), parse_cell("A4B1")])

    def test_planner_input_validation(self) -> None:
        for bad_alt in (float("nan"), float("inf"), 0.5, 1.09, 1.31, 2.0):
            with self.assertRaises(ValueError):
                plan_mission(["A3B3", "A4B3", "A5B3"], cruise_alt=bad_alt)
        for bad_steps in (-1, 0, 1):
            with self.assertRaises(ValueError):
                plan_mission(["A3B3", "A4B3", "A5B3"], landing_steps=bad_steps)

    def test_all_valid_nfzs_exhaustive(self) -> None:
        nfzs = all_valid_nfzs()
        self.assertEqual(len(nfzs), 92)

        worst_patrol_steps = 0
        worst_total_steps = 0
        worst_nfz = None

        for triple in nfzs:
            codes = [format_cell(c) for c in triple]
            plan = plan_mission(codes)
            nfz_set = set(triple)
            expected_allowed = set(all_cells()) - nfz_set

            self.assertEqual(plan.patrol_cells[0], "A9B1")

            patrol_parsed = [parse_cell(c) for c in plan.patrol_cells]
            self.assertEqual(set(patrol_parsed), expected_allowed, f"Missed cells for {codes}")
            self.assertTrue(nfz_set.isdisjoint(patrol_parsed), f"Entered NFZ for {codes}")

            full_grid_walk = patrol_parsed + [parse_cell(c) for c in plan.approach_transit_cells[1:]]
            self.assertTrue(nfz_set.isdisjoint(full_grid_walk), f"Transit hit NFZ for {codes}")
            for i in range(1, len(full_grid_walk)):
                dc = abs(full_grid_walk[i][0] - full_grid_walk[i - 1][0])
                dr = abs(full_grid_walk[i][1] - full_grid_walk[i - 1][1])
                self.assertEqual(dc + dr, 1, f"Non-cardinal step at {i} for {codes}")

            # Verify EVERY executed 2D waypoint segment (including approach_align & landing_45) avoids NFZ
            for i in range(1, len(plan.waypoints_ned)):
                w0, w1 = plan.waypoints_ned[i - 1], plan.waypoints_ned[i]
                self.assertFalse(
                    segment_hits_nfz_ned((w0.north, w0.east), (w1.north, w1.east), nfz_set, margin=0.015),
                    f"Executed segment {i} ({w0.phase}->{w1.phase}) hits NFZ for {codes}",
                )

            ap_n, ap_e, ap_d = plan.approach_point_ned
            self.assertAlmostEqual(math.hypot(ap_n, ap_e), CRUISE_ALT_M, places=4)
            self.assertAlmostEqual(-ap_d, CRUISE_ALT_M, places=4)

            landing_wps = [w for w in plan.waypoints_ned if w.phase == "landing_45"]
            self.assertGreaterEqual(len(landing_wps), 10)
            prev_n, prev_e, prev_d = ap_n, ap_e, ap_d
            for w in landing_wps:
                dh = math.hypot(w.north - prev_n, w.east - prev_e)
                dz = w.down - prev_d
                self.assertAlmostEqual(math.degrees(math.atan2(dz, dh)), 45.0, delta=0.5)
                prev_n, prev_e, prev_d = w.north, w.east, w.down
            self.assertAlmostEqual(prev_n, 0.0, places=4)
            self.assertAlmostEqual(prev_e, 0.0, places=4)
            self.assertAlmostEqual(prev_d, 0.0, places=4)

            if plan.patrol_steps > worst_patrol_steps:
                worst_patrol_steps = plan.patrol_steps
                worst_nfz = codes
            worst_total_steps = max(worst_total_steps, plan.total_grid_steps)

        print(
            f"\n[EXHAUSTIVE PASS] Verified all {len(nfzs)} valid 3-cell NFZs | "
            f"worst_patrol_steps={worst_patrol_steps} (at {worst_nfz}) | "
            f"worst_total_steps={worst_total_steps}"
        )
        self.assertLessEqual(worst_patrol_steps, 72)

    def test_plot_output(self) -> None:
        plan = plan_mission(["A3B3", "A4B3", "A5B3"])
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "route.png"
            plot_plan(plan, out)
            self.assertTrue(out.exists() and out.stat().st_size > 1000)


class TestScenarioAndController(unittest.TestCase):
    def test_scenario_missing_and_mismatch_rejected(self) -> None:
        with self.assertRaises(FileNotFoundError):
            load_and_validate_scenario(Path("/tmp/definitely_missing_scenario_2025h.json"))

        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "sc.json"
            p.write_text(
                json.dumps({
                    "nfz_cells": ["A3B3", "A4B3", "A5B3"],
                    "animals": [{"species": "elephant", "cell": "A3B7", "center_enu_m": [-3.0, 2.95, 0.0]}],
                }),
                encoding="utf-8",
            )
            # Matching NFZ succeeds
            nfz, animals = load_and_validate_scenario(p, nfz_override=["A3B3", "A4B3", "A5B3"])
            self.assertEqual(nfz, ["A3B3", "A4B3", "A5B3"])
            self.assertIn("A3B7", animals)

            # Mismatched --nfz rejected by default
            with self.assertRaises(ValueError):
                load_and_validate_scenario(p, nfz_override=["A3B7", "A4B7", "A5B7"])

            # Bad animal in A9B1 rejected
            p.write_text(
                json.dumps({
                    "nfz_cells": ["A3B3", "A4B3", "A5B3"],
                    "animals": [{"species": "tiger", "cell": "A9B1", "center_enu_m": [0.0, 0.0, 0.0]}],
                }),
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                load_and_validate_scenario(p)

            # Animal coords outside declared cell rejected
            p.write_text(
                json.dumps({
                    "nfz_cells": ["A3B3", "A4B3", "A5B3"],
                    "animals": [{"species": "tiger", "cell": "A1B1", "center_enu_m": [0.0, 0.0, 0.0]}],
                }),
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                load_and_validate_scenario(p)

    def test_dry_run_includes_detour_time(self) -> None:
        plan = plan_mission(["A3B3", "A4B3", "A5B3"])
        animals = {
            "A3B7": [{"species": "elephant", "cell": "A3B7", "north_ned": 2.85, "east_ned": -3.15}]
        }
        rep = run_dry_run(plan, animals, cruise_speed=0.75, landing_speed=0.35, laser_dwell=1.0)
        self.assertGreater(rep["detour_travel_s"], 0.5)
        self.assertTrue(rep["within_300s_limit"])

    def test_mock_px4_full_mission_ordering_and_normal_disarm(self) -> None:
        master = _MockPX4Master()
        t_now = [0.0]
        def fake_clock() -> float:
            return t_now[0]
        def fake_sleep(dt: float) -> None:
            t_now[0] += dt
            master._push_state()

        master._push_state()
        runner = PX4MissionRunner(master=master, clock=fake_clock, sleeper=fake_sleep)
        runner.connect()
        plan = plan_mission(["A3B3", "A4B3", "A5B3"])
        report = runner.execute(plan, {})

        # Verify OFFBOARD (176) was commanded strictly BEFORE ARM (400, 1.0)
        mode_idx = next(i for i, c in enumerate(master.commands) if c[0] == 176)
        arm_idx = next(i for i, c in enumerate(master.commands) if c[0] == 400 and c[1] == 1.0)
        disarm_cmds = [c for c in master.commands if c[0] == 400 and c[1] == 0.0]
        self.assertLess(mode_idx, arm_idx)
        self.assertTrue(len(disarm_cmds) >= 1 and all(c[2] == 0.0 for c in disarm_cmds))
        self.assertTrue(report["within_300s_limit"])
        self.assertTrue(report["within_10cm_alt_band"])
        self.assertTrue(report["within_45deg_band"])
        self.assertTrue(report["inside_red_takeoff_zone"])
        self.assertEqual(report["nfz_violations"], 0)

    def test_mock_px4_detects_waypoint_timeout_and_offboard_loss(self) -> None:
        def make_runner(master: _MockPX4Master) -> PX4MissionRunner:
            t_now = [0.0]
            def fake_clock() -> float:
                return t_now[0]
            def fake_sleep(dt: float) -> None:
                t_now[0] += dt
                master._push_state()
            master._push_state()
            r = PX4MissionRunner(master=master, clock=fake_clock, sleeper=fake_sleep)
            r.connect()
            return r

        # Waypoint never reached -> must raise TimeoutError
        runner_stuck = make_runner(_MockPX4Master(allow_arrival=False))
        with self.assertRaises(TimeoutError):
            runner_stuck.execute(plan_mission(["A3B3", "A4B3", "A5B3"]), {})

        # Offboard lost mid-flight -> must raise RuntimeError
        runner_drop = make_runner(_MockPX4Master(drop_offboard_after=40))
        with self.assertRaises(RuntimeError):
            runner_drop.execute(plan_mission(["A3B3", "A4B3", "A5B3"]), {})

        # Stale telemetry -> must raise RuntimeError
        runner_stale = make_runner(_MockPX4Master(stale_after=35))
        with self.assertRaises(RuntimeError):
            runner_stale.execute(plan_mission(["A3B3", "A4B3", "A5B3"]), {})

        # Touchdown never reaches ON_GROUND -> must raise TimeoutError (no force kill!)
        runner_nognd = make_runner(_MockPX4Master(confirm_on_ground=False))
        with self.assertRaises(TimeoutError):
            runner_nognd.execute(plan_mission(["A3B3", "A4B3", "A5B3"]), {})

    def test_pixel_offset_and_live_vision_consensus_and_a9b1_lock(self) -> None:
        # Center pixel (0,0) maps to +CAM_X_OFFSET_M forward (North when yaw=0)
        dn0, de0 = pixel_offset_to_ned_delta(0.0, 0.0, 1.20, yaw_rad=0.0)
        self.assertAlmostEqual(dn0, CAM_X_OFFSET_M, places=5)
        self.assertAlmostEqual(de0, 0.0, places=5)

        # Positive du_px -> East (+E), negative dv_px (up in image) -> North (+N)
        dn1, de1 = pixel_offset_to_ned_delta(50.0, -40.0, 1.20, yaw_rad=0.0)
        self.assertGreater(dn1, CAM_X_OFFSET_M)
        self.assertGreater(de1, 0.0)

        # Mock vision receiver: emits a consistent wolf in A8B2, a 1-frame low-score glitch elsewhere,
        # and an A9B1 red-circle offset during landing to test visual drift compensation.
        master = _MockPX4Master()
        t_now = [0.0]

        class _MockVisionRx:
            def __init__(self) -> None:
                self.fid = 0
                self.glitch_sent = False

            def poll(self, _now: float):
                self.fid += 1
                rn, re, rd = master.pos
                # Cell A8B2 is at NED (N=0.5, E=-0.5)
                if math.hypot(rn - 0.5, re - (-0.5)) < 0.15 and -rd > 0.8:
                    return {
                        "frame": self.fid,
                        "animals": [
                            {"species": "wolf", "score": 0.84, "cx": 320.0, "cy": 240.0, "w": 45, "h": 45, "du_px": 0.0, "dv_px": 0.0}
                        ],
                        "red_circle": None,
                        "laser_spot": {"cx": 320.0, "cy": 248.0, "area_px": 18.0},
                    }
                # Cell A9B2 (N=0.5, E=0.0): single-frame low-score glitch (must be rejected by consensus)
                if math.hypot(rn - 0.5, re - 0.0) < 0.12 and not self.glitch_sent:
                    self.glitch_sent = True
                    return {
                        "frame": self.fid,
                        "animals": [
                            {"species": "elephant", "score": 0.79, "cx": 320.0, "cy": 240.0, "w": 80, "h": 50, "du_px": 0.0, "dv_px": 0.0}
                        ],
                        "red_circle": None,
                        "laser_spot": None,
                    }
                # Hovering over A9B1 at cruise altitude (1.20m) before approach_align:
                # emit unclipped red circle shifted +0.10m North, -0.08m East from (0,0)
                if math.hypot(rn, re) < 0.15 and -rd >= 1.10:
                    cam_h = max(-rd + BODY_REST_HEIGHT_M - CAM_Z_OFFSET_M, 0.15)
                    fx = CAM_FX_DEFAULT
                    du_px = ((-0.08) - re) / cam_h * fx
                    dv_px = -((0.10 - rn) - CAM_X_OFFSET_M) / cam_h * fx
                    return {
                        "frame": self.fid,
                        "animals": [],
                        "red_circle": {"cx": 320.0 + du_px, "cy": 240.0 + dv_px, "radius_px": 60.0, "du_px": du_px, "dv_px": dv_px},
                        "laser_spot": None,
                    }
                return {"frame": self.fid, "animals": [], "red_circle": None, "laser_spot": None}

        def fake_clock() -> float:
            return t_now[0]

        def fake_sleep(dt: float) -> None:
            t_now[0] += dt
            master._push_state()

        master._push_state()
        runner = PX4MissionRunner(master=master, vision_rx=_MockVisionRx(), clock=fake_clock, sleeper=fake_sleep)
        runner.connect()
        plan = plan_mission(["A3B3", "A4B3", "A5B3"])
        report = runner.execute(plan, {})

        self.assertEqual(report["simulation_scope"], "live_k230_vision")
        self.assertEqual(report["animal_totals"], {"wolf": 1})
        self.assertEqual(report["laser_hits_verified_in_camera"], 1)
        self.assertGreaterEqual(report["visual_a9b1_locks"], 2)
        self.assertTrue(report["within_45deg_band"], f"Glide broken: {report['measured_landing_angle_deg']}")
        self.assertEqual(report["nfz_violations"], 0)
        bias_n, bias_e = report["visual_landing_bias_ned"]
        self.assertAlmostEqual(bias_n, 0.10, delta=0.03)
        self.assertAlmostEqual(bias_e, -0.08, delta=0.03)

    def test_visual_landing_bias_rejects_nfz_clip_and_pose_parser_isolated(self) -> None:
        # With A9B2-A9B4 blocked, a +0.33m north landing shift would clip A9B2 -> must be rejected cleanly
        master = _MockPX4Master()
        t_now = [0.0]

        class _NorthBiasVision:
            def __init__(self) -> None:
                self.fid = 0

            def poll(self, _now: float):
                self.fid += 1
                rn, re, rd = master.pos
                if math.hypot(rn, re) < 0.15 and -rd >= 1.10:
                    cam_h = max(-rd + BODY_REST_HEIGHT_M - CAM_Z_OFFSET_M, 0.15)
                    fx = CAM_FX_DEFAULT
                    du_px = (0.0 - re) / cam_h * fx
                    dv_px = -((0.33 - rn) - CAM_X_OFFSET_M) / cam_h * fx
                    return {
                        "frame": self.fid,
                        "animals": [],
                        "red_circle": {"cx": 320.0 + du_px, "cy": 240.0 + dv_px, "radius_px": 60.0, "du_px": du_px, "dv_px": dv_px},
                        "laser_spot": None,
                    }
                return {"frame": self.fid, "animals": [], "red_circle": None, "laser_spot": None}

        def fake_clock() -> float:
            return t_now[0]

        def fake_sleep(dt: float) -> None:
            t_now[0] += dt
            master._push_state()

        master._push_state()
        runner = PX4MissionRunner(master=master, vision_rx=_NorthBiasVision(), clock=fake_clock, sleeper=fake_sleep)
        runner.connect()
        plan = plan_mission(["A9B2", "A9B3", "A9B4"])
        report = runner.execute(plan, {})
        self.assertEqual(report["nfz_violations"], 0)
        self.assertEqual(report["visual_a9b1_locks"], 0)
        self.assertEqual(report["visual_landing_bias_ned"], (0.0, 0.0))
        self.assertTrue(report["within_45deg_band"])

        # Structured Gazebo pose parser handles uav_5inch_k230_0 without cross-entity bleed
        sample_txt = '''
        pose {
          name: "ground_plane"
          position { x: 99.0 y: 88.0 z: -1.0 }
        }
        pose {
          name: "uav_5inch_k230_0"
          position { x: -0.045 y: 0.032 z: 0.144 }
        }
        pose {
          name: "other_model"
          position { x: 5.0 y: 6.0 z: 7.0 }
        }
        '''
        self.assertEqual(parse_gazebo_pose_v_text(sample_txt), (-0.045, 0.032, 0.144))
        self.assertIsNone(parse_gazebo_pose_v_text('pose { name: "uav_5inch_k230_0" } pose { name: "other" position { x: 1 y: 2 z: 3 } }'))

    def test_border_yaw_lock_and_b7_a9_drift_rezero(self) -> None:
        master = _MockPX4Master()
        t_now = [0.0]

        class _BorderVision:
            def __init__(self) -> None:
                self.fid = 0

            def poll(self, _now: float):
                self.fid += 1
                rn, re, rd = master.pos
                if -rd < 1.0:
                    return {"frame": self.fid, "animals": [], "red_circle": None, "laser_spot": None, "borders": None}
                # At takeoff A9B1 (near 0,0): East black line tilted +6.0 deg (Shanghai magnetic declination)
                if math.hypot(rn, re) < 0.15:
                    return {
                        "frame": self.fid,
                        "animals": [],
                        "red_circle": None,
                        "laser_spot": None,
                        "borders": {"north_line": None, "east_line": {"len": 420.0, "tilt_deg": 6.0, "du_px": 75.0}},
                    }
                # When at B7 row (rotated N ≈ 3.0), simulate +0.12m North drift (line 0.13m ahead instead of 0.25m)
                ang = math.radians(6.0)
                rn_rot = rn * math.cos(ang) + re * math.sin(ang)
                if abs(rn_rot - 3.0) < 0.25:
                    cam_h = max(-rd + BODY_REST_HEIGHT_M - CAM_Z_OFFSET_M, 0.15)
                    # n_true = rn_rot + 0.12 -> dist_n = 3.25 - (rn_rot + 0.12)
                    dist_n = 3.25 - (rn_rot + 0.12)
                    dv_px = -(dist_n - CAM_X_OFFSET_M) / cam_h * CAM_FX_DEFAULT
                    return {
                        "frame": self.fid,
                        "animals": [],
                        "red_circle": None,
                        "laser_spot": None,
                        "borders": {"north_line": {"len": 500.0, "tilt_deg": 0.2, "dv_px": dv_px}, "east_line": None},
                    }
                return {"frame": self.fid, "animals": [], "red_circle": None, "laser_spot": None, "borders": None}

        def fake_clock() -> float:
            return t_now[0]

        def fake_sleep(dt: float) -> None:
            t_now[0] += dt
            master._push_state()

        master._push_state()
        runner = PX4MissionRunner(master=master, vision_rx=_BorderVision(), clock=fake_clock, sleeper=fake_sleep)
        runner.connect()
        plan = plan_mission(["A3B3", "A4B3", "A5B3"])
        report = runner.execute(plan, {})

        self.assertAlmostEqual(report["visual_yaw_lock_deg"], 6.0, delta=0.1)
        self.assertGreaterEqual(report["border_xy_updates"], 1)
        # drift_grid_n = rn_rot - n_true_meas = -0.12m (command 12cm South to cancel +12cm North drift)
        self.assertAlmostEqual(report["border_drift_corr_grid_ned"][0], -0.12, delta=0.03)
        self.assertEqual(report["nfz_violations"], 0)
        self.assertTrue(report["within_45deg_band"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
