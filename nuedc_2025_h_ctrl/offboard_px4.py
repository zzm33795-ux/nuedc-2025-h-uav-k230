#!/usr/bin/env python3
"""PX4 SITL Offboard mission controller for 2025 NUEDC Problem H ("野生动物巡查系统").

Phase-1 SITL flight controller scope:
  - Real PX4 SITL MAVLink Offboard flight (`udpin:127.0.0.1:14540`), enforcing:
    * Target autopilot system/component filtering & telemetry freshness checks
    * Settled estimator check before anchoring local origin at A9B1
    * Stationary setpoint -> confirm OFFBOARD -> confirm ARM -> single smooth climb
    * Strict horizontal (<=0.10m) & vertical (<=0.08m) arrival checks (timeout fails, never fakes arrival)
    * Continuous cruise altitude error, NFZ intrusion monitoring, and 300s mission budget tracking
    * Full 45-degree glide-slope descent with measured flight-sample angle calculation
    * Fresh EXTENDED_SYS_STATE ON_GROUND confirmation + normal disarm (never airborne force-kill)
      + fresh post-contact heartbeat & A9B1 offset verification
  - Scenario-driven hooks for animal reporting, laser-lock hover detours, and LED blink events
    (actual Gazebo camera YOLO perception + real laser/LED hardware drivers are Phase-2).

Use `--dry-run` to validate scenario consistency, timing (including detours), and route geometry
without PX4 running.
"""

from __future__ import annotations

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import socket
import time
from typing import Any, Callable, Sequence

from grid_model import (
    CRUISE_ALT_M,
    HALF_CELL_M,
    TAKEOFF_CELL,
    TAKEOFF_RADIUS_M,
    Cell,
    cell_to_ned,
    format_cell,
    ned_to_cell,
    parse_cell,
    segment_hits_nfz_ned,
    validate_nfz,
)
from planner import MissionPlan, plan_mission

# MAVLink position-only type mask (ignore vx, vy, vz, ax, ay, az, yaw_rate; use x, y, z, yaw)
POS_YAW_TYPE_MASK = (
    (1 << 3) | (1 << 4) | (1 << 5)    # ignore velocity
    | (1 << 6) | (1 << 7) | (1 << 8)  # ignore acceleration
    | (1 << 11)                       # ignore yaw_rate
)
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
MAV_LANDED_STATE_ON_GROUND = 1
MAV_LANDED_STATE_IN_AIR = 2
MAV_LANDED_STATE_TAKEOFF = 3
MAV_LANDED_STATE_LANDING = 4
MAVLINK_MSG_ID_LOCAL_POSITION_NED = 32
MAVLINK_MSG_ID_EXTENDED_SYS_STATE = 245

MISSION_TIME_LIMIT_S = 300.0
CAM_FX_DEFAULT = 390.4213  # Calibrated rectified intrinsics from uav_5inch_k230/model.sdf
CAM_X_OFFSET_M = 0.005  # k230_camera +X offset in base_link
CAM_Z_OFFSET_M = 0.043  # k230_camera -Z offset in base_link
BODY_REST_HEIGHT_M = 0.153  # base_link resting height above map mat on landing feet (-0.149 - 0.004)
MAX_VISUAL_LANDING_SHIFT_M = 0.45
MAX_VISION_TILT_RAD = math.radians(10.0)
MAX_CALIB_TILT_RAD = math.radians(4.0)
MAX_BORDER_STEP_SLEW_M = 0.12


class LiveVisionReceiver:
    """Non-blocking UDP receiver for live JSON detections from vision_k230.py."""

    def __init__(self, port: int = 15555, max_age_s: float = 0.8) -> None:
        self.port = port
        self.max_age_s = max_age_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", port))
        self.sock.setblocking(False)
        self.latest: dict[str, Any] | None = None
        self.latest_rx_ts: float = -1e9

    def poll(self, now: float) -> dict[str, Any] | None:
        while True:
            try:
                raw, _ = self.sock.recvfrom(65535)
                self.latest = json.loads(raw.decode("utf-8"))
                self.latest_rx_ts = now
            except BlockingIOError:
                break
            except (OSError, ValueError):
                break
        if self.latest is not None and (now - self.latest_rx_ts) <= self.max_age_s:
            return self.latest
        return None

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass


def pixel_offset_to_ned_delta(
    du_px: float,
    dv_px: float,
    alt_climb_m: float,
    yaw_rad: float = 0.0,
    fx: float = CAM_FX_DEFAULT,
    cam_x_offset_m: float = CAM_X_OFFSET_M,
    body_rest_height_m: float = BODY_REST_HEIGHT_M,
) -> tuple[float, float]:
    """Convert downward camera pixel offset (du_px right, dv_px down) to body-center NED (d_north, d_east)."""
    cam_h = max(alt_climb_m + body_rest_height_m - CAM_Z_OFFSET_M, 0.15)
    d_fwd = cam_x_offset_m - (dv_px / fx) * cam_h
    d_right = (du_px / fx) * cam_h
    cy = math.cos(yaw_rad)
    sy = math.sin(yaw_rad)
    return (d_fwd * cy - d_right * sy, d_fwd * sy + d_right * cy)


def parse_gazebo_pose_v_text(
    stdout_text: str,
    model_names: Sequence[str] = ("uav_5inch_k230_0", "uav_5inch_k230"),
) -> tuple[float, float, float] | None:
    """Parse structured per-pose blocks from `gz topic -e` output without cross-entity bleed."""
    import re

    wanted = set(model_names)
    # Split on top-level `pose {` blocks so each block belongs to exactly one entity
    blocks = re.split(r'\bpose\s*\{', stdout_text)
    for blk in blocks[1:]:
        nm = re.search(r'\bname:\s*"([^"]+)"', blk)
        if not nm or nm.group(1) not in wanted:
            continue
        pm = re.search(r'\bposition\s*\{([^}]*)\}', blk, re.DOTALL)
        if not pm:
            continue
        pos_block = pm.group(1)
        vals: dict[str, float] = {}
        try:
            for axis in ("x", "y", "z"):
                am = re.search(rf'\b{axis}:\s*([-+0-9.eE]+)', pos_block)
                vals[axis] = float(am.group(1)) if am else 0.0
        except ValueError:
            continue
        if all(math.isfinite(vals[a]) for a in ("x", "y", "z")):
            return (vals["x"], vals["y"], vals["z"])
    return None


def sample_gazebo_model_pose_enu(
    model_names: Sequence[str] = ("uav_5inch_k230_0", "uav_5inch_k230"),
    world_name: str = "nuedc_2025_h",
    gz_partition: str = "nuedc_2025_h",
    timeout_s: float = 2.0,
) -> tuple[float, float, float] | None:
    """Read-only ground-truth pose sampler called ONLY while grounded before/after flight."""
    import os
    import subprocess

    env = dict(os.environ)
    env["GZ_PARTITION"] = gz_partition
    try:
        proc = subprocess.run(
            ["gz", "topic", "-e", "-n", "1", "-t", f"/world/{world_name}/dynamic_pose/info"],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            env=env,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if proc.returncode != 0 or not proc.stdout:
        return None
    return parse_gazebo_pose_v_text(proc.stdout, model_names=model_names)


def load_and_validate_scenario(
    scenario_path: Path | None,
    nfz_override: Sequence[str] | None = None,
    allow_nfz_mismatch: bool = False,
) -> tuple[list[str], dict[str, list[dict[str, Any]]]]:
    """Load scenario JSON, enforce NFZ sync, and validate every animal coordinate."""
    scenario_nfz: list[str] | None = None
    raw_animals: list[dict[str, Any]] = []

    if scenario_path is not None:
        if not scenario_path.exists():
            raise FileNotFoundError(
                f"Scenario file not found: {scenario_path}. Pass an existing --scenario or --no-scenario."
            )
        data = json.loads(scenario_path.read_text(encoding="utf-8"))
        raw_nfz = data.get("nfz_cells") or data.get("nfz")
        if raw_nfz is not None:
            scenario_nfz = [format_cell(c) for c in sorted(validate_nfz([parse_cell(x) for x in raw_nfz]))]
        raw_animals = list(data.get("animals", []))

    if nfz_override is not None:
        eff_nfz_set = validate_nfz([parse_cell(x) for x in nfz_override])
        eff_nfz = [format_cell(c) for c in sorted(eff_nfz_set)]
        if scenario_nfz is not None and eff_nfz != scenario_nfz and not allow_nfz_mismatch:
            raise ValueError(
                f"NFZ mismatch: --nfz={eff_nfz} does not match scenario/Gazebo map NFZ={scenario_nfz}. "
                f"Regenerate matched map & scenario via: "
                f"python3 sim/scripts/generate_map_texture.py --nfz {' '.join(eff_nfz)} "
                f"(or pass --allow-nfz-mismatch for offline experiments)."
            )
    elif scenario_nfz is not None:
        eff_nfz = scenario_nfz
        eff_nfz_set = validate_nfz([parse_cell(x) for x in eff_nfz])
    else:
        eff_nfz = ["A3B3", "A4B3", "A5B3"]
        eff_nfz_set = validate_nfz([parse_cell(x) for x in eff_nfz])

    by_cell: dict[str, list[dict[str, Any]]] = {}
    for rec in raw_animals:
        cell_str = str(rec["cell"]).strip().upper()
        cell = parse_cell(cell_str)
        if cell == TAKEOFF_CELL:
            raise ValueError(f"Animal record cannot be placed inside takeoff cell A9B1: {rec}")
        if cell in eff_nfz_set:
            if allow_nfz_mismatch:
                continue
            raise ValueError(f"Animal record in cell {cell_str} lies inside active NFZ {eff_nfz}: {rec}")

        norm = dict(rec)
        if "north_ned" in norm and "east_ned" in norm:
            n_val = float(norm["north_ned"])
            e_val = float(norm["east_ned"])
        else:
            enu = rec.get("center_enu_m")
            if enu is None or len(enu) < 2:
                raise ValueError(f"Animal record missing coordinates (center_enu_m or north_ned/east_ned): {rec}")
            e_val = float(enu[0])
            n_val = float(enu[1])
            norm["north_ned"] = n_val
            norm["east_ned"] = e_val

        if not (math.isfinite(n_val) and math.isfinite(e_val)):
            raise ValueError(f"Non-finite animal coordinates in {rec}")

        actual_cell = ned_to_cell(n_val, e_val)
        if actual_cell != cell:
            raise ValueError(
                f"Animal coordinates NED=({n_val:.3f}, {e_val:.3f}) fall in "
                f"{format_cell(actual_cell) if actual_cell else 'OUTSIDE_GRID'}, not declared cell {cell_str}"
            )

        cn, ce, _ = cell_to_ned(cell)
        if segment_hits_nfz_ned((cn, ce), (n_val, e_val), eff_nfz_set, margin=0.02):
            raise ValueError(
                f"Animal targeting detour in cell {cell_str} to NED=({n_val:.3f}, {e_val:.3f}) clips NFZ {eff_nfz}"
            )

        by_cell.setdefault(cell_str, []).append(norm)

    return eff_nfz, by_cell


class GroundStationLogger:
    """Simulated non-PC ground-station record store (real-time report + post-flight query)."""

    def __init__(self) -> None:
        self.records: dict[str, list[str]] = {}
        self.events: list[dict[str, Any]] = []

    def report_cell(self, cell: str, species_list: list[str], elapsed_s: float) -> None:
        if cell in self.records:
            return
        self.records[cell] = list(species_list)
        counts = dict(Counter(species_list))
        self.events.append({"t": round(elapsed_s, 2), "event": "detect", "cell": cell, "counts": counts})
        print(f"[GS REALTIME t={elapsed_s:6.1f}s] Cell {cell}: {counts}")

    def log_event(self, name: str, elapsed_s: float, **kwargs: Any) -> None:
        entry = {"t": round(elapsed_s, 2), "event": name, **kwargs}
        self.events.append(entry)
        print(f"[EVENT       t={elapsed_s:6.1f}s] {name} {kwargs if kwargs else ''}")

    def summary(self) -> dict[str, int]:
        total: Counter[str] = Counter()
        for sp_list in self.records.values():
            total.update(sp_list)
        return dict(total)


def compute_glide_angle_deg(samples: Sequence[tuple[float, float, float]]) -> float | None:
    """Compute realized descent trajectory angle (degrees downward from horizontal) from fresh samples."""
    if len(samples) < 2:
        return None
    n0, e0, d0 = samples[0]
    n1, e1, d1 = samples[-1]
    dh = math.hypot(n1 - n0, e1 - e0)
    dz = d1 - d0
    if dh < 0.05:
        return None
    return round(math.degrees(math.atan2(dz, dh)), 2)


def run_dry_run(
    plan: MissionPlan,
    animals_by_cell: dict[str, list[dict[str, Any]]],
    cruise_speed: float,
    landing_speed: float,
    laser_dwell: float,
    detour_speed: float = 0.45,
) -> dict[str, Any]:
    """Simulate full mission timing (including animal targeting detours) without PX4."""
    gs = GroundStationLogger()
    t = 0.0
    cur_n, cur_e, cur_d = 0.0, 0.0, 0.0
    gs.log_event("takeoff_start", t, cell="A9B1")

    led_started = False
    visited_animal_cells: set[str] = set()
    detour_travel_s = 0.0

    for wp in plan.waypoints_ned:
        dist = math.sqrt((wp.north - cur_n) ** 2 + (wp.east - cur_e) ** 2 + (wp.down - cur_d) ** 2)
        if wp.phase == "landing_45":
            if not led_started:
                led_started = True
                gs.log_event("led_blink_start_45deg_landing", t, approach=plan.approach_direction)
            speed = landing_speed * math.sqrt(2.0)
        else:
            speed = cruise_speed
        t += dist / max(speed, 0.05)
        cur_n, cur_e, cur_d = wp.north, wp.east, wp.down

        if wp.phase == "patrol" and wp.cell and wp.cell in animals_by_cell and wp.cell not in visited_animal_cells:
            visited_animal_cells.add(wp.cell)
            recs = animals_by_cell[wp.cell]
            gs.report_cell(wp.cell, [r["species"] for r in recs], t)
            for r in recs:
                tn, te = float(r["north_ned"]), float(r["east_ned"])
                dt_move = math.hypot(tn - cur_n, te - cur_e) / max(detour_speed, 0.05)
                t += dt_move
                detour_travel_s += dt_move
                cur_n, cur_e = tn, te
                gs.log_event("laser_lock_animal", t, cell=wp.cell, species=r["species"])
                t += laser_dwell
            # Return to grid cell center
            dt_back = math.hypot(wp.north - cur_n, wp.east - cur_e) / max(detour_speed, 0.05)
            t += dt_back
            detour_travel_s += dt_back
            cur_n, cur_e = wp.north, wp.east

    gs.log_event("landed_disarmed", t, final_ned=(cur_n, cur_e, cur_d))
    report = {
        "mode": "dry_run",
        "simulation_scope": "scenario_truth_hooks",
        "nfz": plan.nfz_cells,
        "patrol_steps": plan.patrol_steps,
        "total_grid_steps": plan.total_grid_steps,
        "approach_direction": plan.approach_direction,
        "detour_travel_s": round(detour_travel_s, 2),
        "estimated_duration_s": round(t, 2),
        "within_300s_limit": t <= MISSION_TIME_LIMIT_S,
        "animal_totals": gs.summary(),
        "records_by_cell": gs.records,
    }
    print("\n=== DRY-RUN MISSION SUMMARY ===")
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return report


class PX4MissionRunner:
    """MAVLink Offboard mission runner with strict telemetry/safety verification."""

    def __init__(
        self,
        connect_url: str = "udpin:127.0.0.1:14540",
        cruise_speed: float = 0.75,
        landing_horiz_speed: float = 0.35,
        rate_hz: float = 20.0,
        horiz_tol_m: float = 0.10,
        vert_tol_m: float = 0.08,
        laser_dwell_s: float = 1.2,
        laser_offset_fwd_m: float = -0.020,
        body_rest_height_m: float = BODY_REST_HEIGHT_M,
        yaw_deg: float = 0.0,
        pos_stale_s: float = 2.5,
        hb_stale_s: float = 3.5,
        vision_rx: LiveVisionReceiver | None = None,
        eval_gz_truth: bool = False,
        master: Any = None,
        clock: Callable[[], float] = time.monotonic,
        sleeper: Callable[[float], None] = time.sleep,
    ) -> None:
        self.connect_url = connect_url
        self.cruise_speed = cruise_speed
        self.landing_horiz_speed = landing_horiz_speed
        self.dt = 1.0 / rate_hz
        self.horiz_tol_m = horiz_tol_m
        self.vert_tol_m = vert_tol_m
        self.laser_dwell_s = laser_dwell_s
        self.laser_offset_fwd_m = laser_offset_fwd_m
        self.body_rest_height_m = body_rest_height_m
        self.yaw_rad = math.radians(yaw_deg)
        self.grid_yaw_rad = self.yaw_rad
        self.drift_grid_n = 0.0
        self.drift_grid_e = 0.0
        self.pos_stale_s = pos_stale_s
        self.hb_stale_s = hb_stale_s
        self.vision_rx = vision_rx
        self.eval_gz_truth = eval_gz_truth
        self.clock = clock
        self.sleeper = sleeper

        self.master: Any = master
        self.mavutil: Any = None
        if master is None:
            from pymavlink import mavutil
            self.mavutil = mavutil

        self.target_sys: int = 1
        self.target_comp: int = 1
        self.pos_ned: list[float] | None = None
        self.att_rpy: tuple[float, float, float] | None = None
        self.last_att_ts: float = -1e9
        self.last_pos_ts: float = -1e9
        self.last_hb_ts: float = -1e9
        self.last_ext_ts: float = -1e9
        self.last_gcs_hb_sent_ts: float = -1e9
        self.origin_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.boot_t0 = self.clock()
        self.custom_mode: int = 0
        self.armed: bool = False
        self.landed_state: int = 0
        self.was_airborne: bool = False
        self.last_acks: dict[int, int] = {}

    def _main_mode(self) -> int:
        return (self.custom_mode >> 16) & 0xFF

    def _is_offboard(self) -> bool:
        return self._main_mode() == PX4_CUSTOM_MAIN_MODE_OFFBOARD

    def _msg_from_target(self, msg: Any) -> bool:
        src_sys = msg.get_srcSystem() if hasattr(msg, "get_srcSystem") else self.target_sys
        src_comp = msg.get_srcComponent() if hasattr(msg, "get_srcComponent") else self.target_comp
        return src_sys == self.target_sys and src_comp == self.target_comp

    def _set_msg_interval(self, msg_id: int, rate_hz: float) -> None:
        cmd_id = 511  # MAV_CMD_SET_MESSAGE_INTERVAL
        self.master.mav.command_long_send(
            self.target_sys,
            self.target_comp,
            cmd_id,
            0,
            float(msg_id),
            float(int(1e6 / rate_hz)),
            0, 0, 0, 0, 0,
        )

    def connect(self, timeout_s: float = 30.0) -> None:
        if self.master is None:
            print(f"[PX4] Listening/connecting on {self.connect_url} ...")
            self.master = self.mavutil.mavlink_connection(self.connect_url)
        hb = self.master.wait_heartbeat(timeout=timeout_s)
        if hb is None:
            raise TimeoutError(f"No MAVLink heartbeat received on {self.connect_url} within {timeout_s}s")
        hb_sys = hb.get_srcSystem() if hasattr(hb, "get_srcSystem") else self.master.target_system
        hb_comp = hb.get_srcComponent() if hasattr(hb, "get_srcComponent") else self.master.target_component
        self.target_sys = int(hb_sys or self.master.target_system or 1)
        self.target_comp = int(hb_comp or self.master.target_component or 1)
        self.last_hb_ts = self.clock()
        self.custom_mode = int(hb.custom_mode)
        self.armed = bool(hb.base_mode & 0x80)  # MAV_MODE_FLAG_SAFETY_ARMED
        print(f"[PX4] Heartbeat pinned to autopilot (sys={self.target_sys}, comp={self.target_comp})")

        # Request high-rate local position & extended sys state
        self._set_msg_interval(MAVLINK_MSG_ID_LOCAL_POSITION_NED, 30.0)
        self._set_msg_interval(MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 10.0)

        # Wait for settled estimator on the ground (10 consecutive samples within 3cm spread)
        samples: list[tuple[float, float, float]] = []
        deadline = self.clock() + timeout_s
        last_sample_ts = -1e9
        while self.clock() < deadline:
            self.poll_telemetry()
            if self.pos_ned is not None and self.last_pos_ts > last_sample_ts:
                last_sample_ts = self.last_pos_ts
                samples.append((self.pos_ned[0], self.pos_ned[1], self.pos_ned[2]))
                if len(samples) > 10:
                    samples.pop(0)
                if len(samples) == 10:
                    spread_n = max(p[0] for p in samples) - min(p[0] for p in samples)
                    spread_e = max(p[1] for p in samples) - min(p[1] for p in samples)
                    spread_d = max(p[2] for p in samples) - min(p[2] for p in samples)
                    if max(spread_n, spread_e, spread_d) <= 0.03:
                        avg_n = sum(p[0] for p in samples) / len(samples)
                        avg_e = sum(p[1] for p in samples) / len(samples)
                        avg_d = sum(p[2] for p in samples) / len(samples)
                        self.origin_ned = (avg_n, avg_e, avg_d)
                        print(
                            f"[PX4] Settled A9B1 origin anchored at NED=({avg_n:.3f}, {avg_e:.3f}, {avg_d:.3f}) "
                            f"(yaw_cmd={math.degrees(self.yaw_rad):.1f} deg)"
                        )
                        if math.hypot(avg_n, avg_e) > 0.25:
                            print(
                                f"[WARN] Spawned local NED horizontal offset is {math.hypot(avg_n, avg_e):.2f}m; "
                                "ensure vehicle spawned centered on A9B1!"
                            )
                        return
            self.sleeper(0.02)
        raise TimeoutError("Timed out waiting for settled LOCAL_POSITION_NED from PX4")

    def _maybe_send_gcs_heartbeat(self) -> None:
        """Send 1 Hz GCS heartbeat so PX4 clears 'No connection to the GCS' preflight check."""
        now = self.clock()
        if now - self.last_gcs_hb_sent_ts >= 0.8 and hasattr(self.master.mav, "heartbeat_send"):
            self.master.mav.heartbeat_send(
                6,  # MAV_TYPE_GCS
                8,  # MAV_AUTOPILOT_INVALID
                0, 0, 0,
            )
            self.last_gcs_hb_sent_ts = now

    def poll_telemetry(self) -> None:
        self._maybe_send_gcs_heartbeat()
        now = self.clock()
        while True:
            msg = self.master.recv_match(blocking=False)
            if msg is None:
                break
            if not self._msg_from_target(msg):
                continue
            mtype = msg.get_type()
            if mtype == "LOCAL_POSITION_NED":
                self.pos_ned = [float(msg.x), float(msg.y), float(msg.z)]
                self.last_pos_ts = now
                if -(self.pos_ned[2] - self.origin_ned[2]) > 0.35:
                    self.was_airborne = True
            elif mtype == "HEARTBEAT":
                self.custom_mode = int(msg.custom_mode)
                self.armed = bool(msg.base_mode & 0x80)
                self.last_hb_ts = now
            elif mtype == "ATTITUDE":
                self.att_rpy = (float(msg.roll), float(msg.pitch), float(msg.yaw))
                self.last_att_ts = now
            elif mtype == "EXTENDED_SYS_STATE":
                self.landed_state = int(msg.landed_state)
                self.last_ext_ts = now
                if self.landed_state in (MAV_LANDED_STATE_IN_AIR, MAV_LANDED_STATE_TAKEOFF):
                    self.was_airborne = True
            elif mtype == "COMMAND_ACK":
                self.last_acks[int(msg.command)] = int(msg.result)
                if int(msg.result) != 0:
                    print(f"[PX4 ACK] cmd={msg.command} result={msg.result}")
            elif mtype == "STATUSTEXT":
                text = getattr(msg, "text", "")
                if isinstance(text, bytes):
                    text = text.decode("utf-8", errors="ignore")
                print(f"[PX4 STATUS] {text.strip()}")

    def _assert_fresh_telemetry(self) -> None:
        now = self.clock()
        if self.pos_ned is None or (now - self.last_pos_ts) > self.pos_stale_s:
            raise RuntimeError(f"Stale LOCAL_POSITION_NED telemetry (> {self.pos_stale_s}s)")
        if (now - self.last_hb_ts) > self.hb_stale_s:
            raise RuntimeError(f"Stale HEARTBEAT telemetry (> {self.hb_stale_s}s)")

    def _assert_in_flight_control(self) -> None:
        self._assert_fresh_telemetry()
        if not self._is_offboard():
            raise RuntimeError(f"Lost OFFBOARD mode during mission (main_mode={self._main_mode()})")
        if not self.armed:
            raise RuntimeError("Vehicle unexpectedly disarmed during active mission")

    def _raw_rel_local_ned(self) -> tuple[float, float, float]:
        assert self.pos_ned is not None
        return (
            self.pos_ned[0] - self.origin_ned[0],
            self.pos_ned[1] - self.origin_ned[1],
            self.pos_ned[2] - self.origin_ned[2],
        )

    def _rot_local_to_grid(self, rm_n: float, rm_e: float) -> tuple[float, float]:
        c = math.cos(self.grid_yaw_rad)
        s = math.sin(self.grid_yaw_rad)
        return (rm_n * c + rm_e * s, -rm_n * s + rm_e * c)

    def _grid_to_local_ned(self, ng: float, eg: float, d: float) -> tuple[float, float, float]:
        ng_eff = ng + self.drift_grid_n
        eg_eff = eg + self.drift_grid_e
        c = math.cos(self.grid_yaw_rad)
        s = math.sin(self.grid_yaw_rad)
        return (ng_eff * c - eg_eff * s, ng_eff * s + eg_eff * c, d)

    def rel_pos(self) -> tuple[float, float, float]:
        """Current vehicle position expressed in calibrated Map-Grid NED."""
        rm_n, rm_e, rd = self._raw_rel_local_ned()
        rn_rot, re_rot = self._rot_local_to_grid(rm_n, rm_e)
        return (rn_rot - self.drift_grid_n, re_rot - self.drift_grid_e, rd)

    def send_setpoint(self, north: float, east: float, down: float) -> None:
        t_ms = int((self.clock() - self.boot_t0) * 1000) & 0xFFFFFFFF
        lm_n, lm_e, lm_d = self._grid_to_local_ned(north, east, down)
        self.master.mav.set_position_target_local_ned_send(
            t_ms,
            self.target_sys,
            self.target_comp,
            1,  # MAV_FRAME_LOCAL_NED
            POS_YAW_TYPE_MASK,
            self.origin_ned[0] + lm_n,
            self.origin_ned[1] + lm_e,
            self.origin_ned[2] + lm_d,
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            self.grid_yaw_rad, 0.0,
        )

    def _set_offboard_then_arm(self) -> None:
        """Stream stationary ground setpoint, confirm OFFBOARD first, then ARM."""
        # 1. Pre-stream stationary setpoint at resting origin (0, 0, 0)
        for _ in range(int(1.2 / self.dt)):
            self.poll_telemetry()
            self._assert_fresh_telemetry()
            self.send_setpoint(0.0, 0.0, 0.0)
            self.sleeper(self.dt)

        # 2. Switch to OFFBOARD and wait for confirmation BEFORE arming
        deadline = self.clock() + 12.0
        last_cmd = -1e9
        while self.clock() < deadline:
            self.poll_telemetry()
            self._assert_fresh_telemetry()
            self.send_setpoint(0.0, 0.0, 0.0)
            if self._is_offboard():
                print("[PX4] OFFBOARD mode confirmed.")
                break
            now = self.clock()
            if now - last_cmd >= 0.5:
                self.master.mav.command_long_send(
                    self.target_sys,
                    self.target_comp,
                    176,  # MAV_CMD_DO_SET_MODE
                    0,
                    1.0,  # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    float(PX4_CUSTOM_MAIN_MODE_OFFBOARD),
                    0.0, 0, 0, 0, 0,
                )
                last_cmd = now
            self.sleeper(self.dt)
        else:
            raise RuntimeError("Failed to confirm OFFBOARD mode within 12s")

        # 3. Now ARM while continuing stationary setpoint stream
        deadline = self.clock() + 12.0
        last_cmd = -1e9
        while self.clock() < deadline:
            self.poll_telemetry()
            self._assert_fresh_telemetry()
            self.send_setpoint(0.0, 0.0, 0.0)
            if not self._is_offboard():
                raise RuntimeError("Dropped out of OFFBOARD while attempting to ARM")
            if self.armed:
                print("[PX4] ARMED confirmed in OFFBOARD mode!")
                return
            now = self.clock()
            if now - last_cmd >= 0.5:
                self.master.mav.command_long_send(
                    self.target_sys,
                    self.target_comp,
                    400,  # MAV_CMD_COMPONENT_ARM_DISARM
                    0,
                    1.0, 0.0, 0, 0, 0, 0, 0,
                )
                last_cmd = now
            self.sleeper(self.dt)
        raise RuntimeError("Failed to confirm ARM within 12s")

    def _vision_yaw_and_level_ok(self, max_tilt_rad: float = MAX_VISION_TILT_RAD) -> tuple[float, float, bool]:
        """Return (yaw_rel_grid_rad, yaw_measured_ned_rad, level_ok)."""
        now = self.clock()
        if self.att_rpy is not None and (now - self.last_att_ts) <= 1.0:
            r, p, y = self.att_rpy
            yaw_rel = math.atan2(math.sin(y - self.grid_yaw_rad), math.cos(y - self.grid_yaw_rad))
            return yaw_rel, y, (abs(r) <= max_tilt_rad and abs(p) <= max_tilt_rad)
        return 0.0, self.grid_yaw_rad, True

    def _calibrate_yaw_on_east_border(
        self,
        hover_pt: tuple[float, float, float],
        nfz_set: frozenset[Cell],
        stats: dict[str, Any],
        observe_s: float = 1.0,
    ) -> float | None:
        """After takeoff at A9B1, align grid yaw to the official 1.8cm East black border line."""
        assert self.vision_rx is not None
        t_end = self.clock() + observe_s
        seen_frames: set[int] = set()
        grid_yaws_deg: list[float] = []
        tilts_deg: list[float] = []

        while self.clock() < t_end:
            self.poll_telemetry()
            self._assert_in_flight_control()
            self.send_setpoint(hover_pt[0], hover_pt[1], hover_pt[2])
            _, yaw_meas, level_ok = self._vision_yaw_and_level_ok(max_tilt_rad=MAX_CALIB_TILT_RAD)
            pkt = self.vision_rx.poll(self.clock())
            if pkt is not None and level_ok:
                fid = int(pkt.get("frame", -1))
                borders = pkt.get("borders") or {}
                el = borders.get("east_line")
                if fid >= 0 and fid not in seen_frames and el is not None:
                    seen_frames.add(fid)
                    tilt = float(el["tilt_deg"])
                    if float(el.get("len", 0.0)) >= 170.0 and abs(tilt) <= 18.0:
                        tilts_deg.append(tilt)
                        grid_yaws_deg.append(math.degrees(yaw_meas) + tilt)
            self.sleeper(self.dt)

        if len(grid_yaws_deg) < 2:
            return None
        grid_yaws_deg.sort()
        tilts_deg.sort()
        if (grid_yaws_deg[-1] - grid_yaws_deg[0]) > 2.5:
            return None
        med_grid_yaw = grid_yaws_deg[len(grid_yaws_deg) // 2]
        med_tilt = tilts_deg[len(tilts_deg) // 2]
        self.grid_yaw_rad = math.radians(med_grid_yaw)
        # Hold briefly so PX4 rotates cleanly onto the calibrated Map-Grid North heading
        self._hold_at(hover_pt, 0.9, nfz_set, stats)
        return round(med_tilt, 2)

    def _fly_carrot_segment(
        self,
        start_pt: tuple[float, float, float],
        goal_pt: tuple[float, float, float],
        speed: float,
        horiz_tol: float,
        vert_tol: float,
        nfz_set: frozenset[Cell],
        stats: dict[str, Any],
        monitor_cruise_alt: bool,
        mission_t0: float,
        record_samples: list[tuple[float, float, float]] | None = None,
        settle_timeout_s: float = 5.0,
    ) -> tuple[float, float, float]:
        """Interpolate carrot along start->goal and require genuine arrival within tolerances."""
        if segment_hits_nfz_ned((start_pt[0], start_pt[1]), (goal_pt[0], goal_pt[1]), nfz_set, margin=0.0):
            stats["nfz_violations"] += 1
            raise RuntimeError(
                f"Refusing to command segment intersecting NFZ: {start_pt[:2]} -> {goal_pt[:2]}"
            )
        dn = goal_pt[0] - start_pt[0]
        de = goal_pt[1] - start_pt[1]
        dd = goal_pt[2] - start_pt[2]
        dist = math.sqrt(dn * dn + de * de + dd * dd)
        seg_time = dist / max(speed, 0.05)
        t_start = self.clock()
        last_rec_ts = -1e9

        while True:
            self.poll_telemetry()
            self._assert_in_flight_control()
            now = self.clock()

            if (now - mission_t0) > MISSION_TIME_LIMIT_S:
                stats["exceeded_300s_live"] = True

            frac = 1.0 if seg_time < 1e-4 else min(1.0, (now - t_start) / seg_time)
            cn = start_pt[0] + dn * frac
            ce = start_pt[1] + de * frac
            cd = start_pt[2] + dd * frac
            self.send_setpoint(cn, ce, cd)

            rn, re, rd = self.rel_pos()
            cur_cell = ned_to_cell(rn, re)
            if cur_cell in nfz_set:
                stats["nfz_violations"] += 1
                raise RuntimeError(f"NFZ intrusion detected at cell {format_cell(cur_cell)} NED=({rn:.2f},{re:.2f})")

            if monitor_cruise_alt:
                alt_err = abs((-rd) - stats["target_cruise_alt"])
                stats["max_cruise_alt_error_m"] = max(stats["max_cruise_alt_error_m"], alt_err)

            if record_samples is not None and self.last_pos_ts > last_rec_ts:
                last_rec_ts = self.last_pos_ts
                record_samples.append((rn, re, rd))

            h_err = math.hypot(goal_pt[0] - rn, goal_pt[1] - re)
            v_err = abs(goal_pt[2] - rd)
            if frac >= 1.0 and h_err <= horiz_tol and v_err <= vert_tol:
                return (rn, re, rd)
            if (now - t_start) > seg_time + settle_timeout_s:
                raise TimeoutError(
                    f"Waypoint timeout reaching NED={goal_pt}: actual=({rn:.3f},{re:.3f},{rd:.3f}), "
                    f"h_err={h_err:.3f}m (tol={horiz_tol}), v_err={v_err:.3f}m (tol={vert_tol})"
                )
            self.sleeper(self.dt)

    def _hold_at(
        self,
        pt: tuple[float, float, float],
        duration_s: float,
        nfz_set: frozenset[Cell],
        stats: dict[str, Any],
    ) -> None:
        t_end = self.clock() + duration_s
        while self.clock() < t_end:
            self.poll_telemetry()
            self._assert_in_flight_control()
            rn, re, rd = self.rel_pos()
            if ned_to_cell(rn, re) in nfz_set:
                stats["nfz_violations"] += 1
                raise RuntimeError(f"NFZ intrusion during hover at NED=({rn:.2f},{re:.2f})")
            stats["max_cruise_alt_error_m"] = max(
                stats["max_cruise_alt_error_m"], abs((-rd) - stats["target_cruise_alt"])
            )
            self.send_setpoint(pt[0], pt[1], pt[2])
            self.sleeper(self.dt)

    def _collect_live_cell_detections(
        self,
        cell_name: str,
        goal: tuple[float, float, float],
        nfz_set: frozenset[Cell],
        stats: dict[str, Any],
        observe_s: float = 0.80,
    ) -> list[dict[str, Any]]:
        """Hover briefly over current cell, fuse distinct level K230 frames, and zero border drift."""
        assert self.vision_rx is not None
        t_start = self.clock()
        t_end = t_start + observe_s
        seen_frames: set[int] = set()
        clusters: list[dict[str, Any]] = []
        north_drift_obs: list[float] = []
        east_drift_obs: list[float] = []
        check_north_border = cell_name.endswith("B7")
        check_east_border = cell_name.startswith("A9")

        while self.clock() < t_end:
            self.poll_telemetry()
            self._assert_in_flight_control()
            rn, re, rd = self.rel_pos()
            if ned_to_cell(rn, re) in nfz_set:
                stats["nfz_violations"] += 1
                raise RuntimeError(f"NFZ intrusion during vision hover at NED=({rn:.2f},{re:.2f})")
            stats["max_cruise_alt_error_m"] = max(
                stats["max_cruise_alt_error_m"], abs((-rd) - stats["target_cruise_alt"])
            )
            self.send_setpoint(goal[0], goal[1], goal[2])

            yaw_rel, _, level_ok = self._vision_yaw_and_level_ok()
            _, _, calib_level_ok = self._vision_yaw_and_level_ok(max_tilt_rad=MAX_CALIB_TILT_RAD)
            frame_det = self.vision_rx.poll(self.clock())
            if frame_det is not None and level_ok:
                fid = int(frame_det.get("frame", -1))
                if fid >= 0 and fid not in seen_frames:
                    seen_frames.add(fid)
                    cam_h = max((-rd) + self.body_rest_height_m - CAM_Z_OFFSET_M, 0.15)
                    rm_n, rm_e, _ = self._raw_rel_local_ned()
                    rn_rot, re_rot = self._rot_local_to_grid(rm_n, rm_e)
                    borders = frame_det.get("borders") or {}
                    if calib_level_ok and check_north_border and borders.get("north_line") is not None:
                        nl = borders["north_line"]
                        if float(nl.get("len", 0.0)) >= 200.0 and abs(float(nl["tilt_deg"])) <= 5.0:
                            dist_n = CAM_X_OFFSET_M - (float(nl["dv_px"]) / CAM_FX_DEFAULT) * cam_h
                            n_true_meas = 3.25 - dist_n
                            cand_dn = rn_rot - n_true_meas
                            if abs(cand_dn) <= 0.40:
                                north_drift_obs.append(cand_dn)
                    if calib_level_ok and check_east_border and borders.get("east_line") is not None:
                        el = borders["east_line"]
                        if float(el.get("len", 0.0)) >= 200.0 and abs(float(el["tilt_deg"])) <= 5.0:
                            dist_e = (float(el["du_px"]) / CAM_FX_DEFAULT) * cam_h
                            e_true_meas = 0.25 - dist_e
                            cand_de = re_rot - e_true_meas
                            if abs(cand_de) <= 0.40:
                                east_drift_obs.append(cand_de)

                    for det in frame_det.get("animals", []):
                        dn, de = pixel_offset_to_ned_delta(
                            float(det["du_px"]),
                            float(det["dv_px"]),
                            -rd,
                            yaw_rel,
                            body_rest_height_m=self.body_rest_height_m,
                        )
                        if abs(dn) > HALF_CELL_M + 0.03 or abs(de) > HALF_CELL_M + 0.03:
                            continue
                        tn, te = rn + dn, re + de
                        if segment_hits_nfz_ned((goal[0], goal[1]), (tn, te), nfz_set, margin=0.02):
                            continue
                        sp = str(det["species"])
                        sc = float(det.get("score", 0.0))
                        merged = False
                        for c in clusters:
                            if (
                                c["species"] == sp
                                and fid not in c["frame_ids"]
                                and math.hypot(c["n_sum"] / c["hits"] - tn, c["e_sum"] / c["hits"] - te) <= 0.12
                            ):
                                c["n_sum"] += tn
                                c["e_sum"] += te
                                c["score_max"] = max(c["score_max"], sc)
                                c["hits"] += 1
                                c["frame_ids"].add(fid)
                                merged = True
                                break
                        if not merged:
                            clusters.append({
                                "species": sp,
                                "n_sum": tn,
                                "e_sum": te,
                                "score_max": sc,
                                "hits": 1,
                                "frame_ids": {fid},
                            })
            self.sleeper(self.dt)

        # Apply smooth, slew-limited, NFZ-checked per-axis border-line XY drift updates
        applied_dn = 0.0
        applied_de = 0.0
        rm_n, rm_e, _ = self._raw_rel_local_ned()
        rn_rot, re_rot = self._rot_local_to_grid(rm_n, rm_e)

        if len(north_drift_obs) >= 2 and (max(north_drift_obs) - min(north_drift_obs)) <= 0.06:
            avg_dn = sum(north_drift_obs) / len(north_drift_obs)
            blended_dn = 0.5 * self.drift_grid_n + 0.5 * avg_dn if stats["border_n_updates"] > 0 else avg_dn
            step_dn = max(-MAX_BORDER_STEP_SLEW_M, min(MAX_BORDER_STEP_SLEW_M, blended_dn - self.drift_grid_n))
            new_dn = self.drift_grid_n + step_dn
            # Verify neither the new physical setpoint (goal + new_drift) nor current cell enters NFZ
            old_sp_rot = (goal[0] + self.drift_grid_n, goal[1] + self.drift_grid_e)
            new_sp_rot = (goal[0] + new_dn, goal[1] + self.drift_grid_e)
            if (
                ned_to_cell(rn_rot - new_dn, re_rot - self.drift_grid_e) not in nfz_set
                and not segment_hits_nfz_ned(old_sp_rot, new_sp_rot, nfz_set, margin=0.05)
            ):
                applied_dn = new_dn - self.drift_grid_n
                self.drift_grid_n = new_dn
                stats["border_n_updates"] += 1
                stats["border_xy_updates"] += 1

        if len(east_drift_obs) >= 2 and (max(east_drift_obs) - min(east_drift_obs)) <= 0.06:
            avg_de = sum(east_drift_obs) / len(east_drift_obs)
            blended_de = 0.5 * self.drift_grid_e + 0.5 * avg_de if stats["border_e_updates"] > 0 else avg_de
            step_de = max(-MAX_BORDER_STEP_SLEW_M, min(MAX_BORDER_STEP_SLEW_M, blended_de - self.drift_grid_e))
            new_de = self.drift_grid_e + step_de
            old_sp_rot = (goal[0] + self.drift_grid_n, goal[1] + self.drift_grid_e)
            new_sp_rot = (goal[0] + self.drift_grid_n, goal[1] + new_de)
            if (
                ned_to_cell(rn_rot - self.drift_grid_n, re_rot - new_de) not in nfz_set
                and not segment_hits_nfz_ned(old_sp_rot, new_sp_rot, nfz_set, margin=0.05)
            ):
                applied_de = new_de - self.drift_grid_e
                self.drift_grid_e = new_de
                stats["border_e_updates"] += 1
                stats["border_xy_updates"] += 1

        n_frames = len(seen_frames)
        min_hits = 2 if n_frames >= 2 else 1
        confirmed: list[dict[str, Any]] = []
        for c in clusters:
            if len(c["frame_ids"]) >= min_hits:
                # Rebase same-hover detections into the newly updated grid frame
                tn_reb = (c["n_sum"] / c["hits"]) - applied_dn
                te_reb = (c["e_sum"] / c["hits"]) - applied_de
                if not segment_hits_nfz_ned((goal[0], goal[1]), (tn_reb, te_reb), nfz_set, margin=0.02):
                    confirmed.append({
                        "species": c["species"],
                        "score": round(c["score_max"], 3),
                        "north_ned": tn_reb,
                        "east_ned": te_reb,
                        "frames_seen": len(c["frame_ids"]),
                    })
        return confirmed

    def _acquire_visual_a9b1_bias(
        self,
        hover_pt: tuple[float, float, float],
        nfz_set: frozenset[Cell],
        stats: dict[str, Any],
        observe_s: float = 0.75,
    ) -> tuple[tuple[float, float] | None, int]:
        """Hover over nominal A9B1 at cruise altitude and lock red circle from >=2 distinct consistent frames."""
        assert self.vision_rx is not None
        t_end = self.clock() + observe_s
        seen_frames: set[int] = set()
        obs: list[tuple[float, float]] = []

        while self.clock() < t_end:
            self.poll_telemetry()
            self._assert_in_flight_control()
            rn, re, rd = self.rel_pos()
            if ned_to_cell(rn, re) in nfz_set:
                stats["nfz_violations"] += 1
                raise RuntimeError(f"NFZ intrusion during A9B1 visual lock at NED=({rn:.2f},{re:.2f})")
            stats["max_cruise_alt_error_m"] = max(
                stats["max_cruise_alt_error_m"], abs((-rd) - stats["target_cruise_alt"])
            )
            self.send_setpoint(hover_pt[0], hover_pt[1], hover_pt[2])

            yaw_rel, _, level_ok = self._vision_yaw_and_level_ok(max_tilt_rad=MAX_CALIB_TILT_RAD)
            frame_det = self.vision_rx.poll(self.clock())
            if frame_det is not None and level_ok and frame_det.get("red_circle") is not None:
                fid = int(frame_det.get("frame", -1))
                if fid >= 0 and fid not in seen_frames:
                    seen_frames.add(fid)
                    rc = frame_det["red_circle"]
                    dn_rc, de_rc = pixel_offset_to_ned_delta(
                        float(rc["du_px"]),
                        float(rc["dv_px"]),
                        -rd,
                        yaw_rel,
                        body_rest_height_m=self.body_rest_height_m,
                    )
                    cand_n, cand_e = rn + dn_rc, re + de_rc
                    if math.hypot(cand_n, cand_e) <= MAX_VISUAL_LANDING_SHIFT_M:
                        obs.append((cand_n, cand_e))
            self.sleeper(self.dt)

        if len(obs) < 2:
            return None, len(obs)
        avg_n = sum(p[0] for p in obs) / len(obs)
        avg_e = sum(p[1] for p in obs) / len(obs)
        max_spread = max(math.hypot(p[0] - avg_n, p[1] - avg_e) for p in obs)
        if max_spread > 0.08:
            return None, len(obs)
        return (avg_n, avg_e), len(obs)

    def _confirm_touchdown_and_normal_disarm(
        self,
        timeout_s: float = 12.0,
        land_xy_ned: tuple[float, float] = (0.0, 0.0),
    ) -> tuple[float, float, float]:
        """Confirm fresh ON_GROUND contact after airborne flight, then normal disarm + heartbeat confirm."""
        if not self.was_airborne:
            raise RuntimeError("Cannot confirm landing: vehicle never registered airborne state")

        # Gentle contact push at target landing XY to settle cleanly onto the A9B1 pad
        deadline = self.clock() + timeout_s
        switched_to_land = False
        contact_start = self.clock()
        while self.clock() < deadline:
            self.poll_telemetry()
            self._assert_fresh_telemetry()
            now = self.clock()
            fresh_ext = (now - self.last_ext_ts) <= 1.5
            if fresh_ext and self.landed_state == MAV_LANDED_STATE_ON_GROUND:
                print("[PX4] Fresh EXTENDED_SYS_STATE=ON_GROUND confirmed.")
                break
            if not self.armed:
                print("[PX4] Auto-disarmed on ground.")
                break
            if not switched_to_land and (now - contact_start) > 6.0:
                print("[PX4] Requesting MAV_CMD_NAV_LAND fallback to settle contact...")
                self.master.mav.command_long_send(
                    self.target_sys, self.target_comp, 21, 0, 0, 0, 0, 0, 0, 0, 0
                )
                switched_to_land = True
            elif not switched_to_land:
                self.send_setpoint(land_xy_ned[0], land_xy_ned[1], 0.15)
            self.sleeper(self.dt)
        else:
            raise TimeoutError(
                f"Touchdown ON_GROUND not confirmed within {timeout_s}s (last landed_state={self.landed_state})"
            )

        # Normal disarm (param2 = 0.0, NEVER force-disarm 21196) + wait for disarmed heartbeat
        disarm_deadline = self.clock() + 8.0
        last_cmd = -1e9
        while self.clock() < disarm_deadline:
            self.poll_telemetry()
            self._assert_fresh_telemetry()
            if not self.armed:
                break
            now = self.clock()
            if now - last_cmd >= 0.5:
                self.master.mav.command_long_send(
                    self.target_sys,
                    self.target_comp,
                    400,  # MAV_CMD_COMPONENT_ARM_DISARM
                    0,
                    0.0, 0.0, 0, 0, 0, 0, 0,
                )
                last_cmd = now
            self.sleeper(self.dt)
        else:
            raise RuntimeError("Failed to confirm normal disarm via fresh HEARTBEAT")

        # Wait for one fresh post-disarm position sample
        sample_ts_before = self.last_pos_ts
        post_deadline = self.clock() + 2.0
        while self.clock() < post_deadline:
            self.poll_telemetry()
            if self.last_pos_ts > sample_ts_before:
                break
            self.sleeper(0.02)
        return self.rel_pos()

    def execute(
        self,
        plan: MissionPlan,
        animals_by_cell: dict[str, list[dict[str, Any]]],
    ) -> dict[str, Any]:
        gs = GroundStationLogger()
        nfz_set = frozenset(parse_cell(c) for c in plan.nfz_cells)
        first_wp = plan.waypoints_ned[0]
        target_alt = -first_wp.down
        stats: dict[str, Any] = {
            "target_cruise_alt": target_alt,
            "max_cruise_alt_error_m": 0.0,
            "nfz_violations": 0,
            "exceeded_300s_live": False,
            "border_xy_updates": 0,
            "border_n_updates": 0,
            "border_e_updates": 0,
        }

        # Sample Gazebo physical start pose BEFORE entering Offboard so setpoints are never paused
        truth_start_enu = sample_gazebo_model_pose_enu() if self.eval_gz_truth else None

        self._set_offboard_then_arm()
        mission_t0 = self.clock()
        gs.log_event("takeoff_climb", 0.0, alt_m=target_alt)

        # Single smooth vertical climb from resting origin (0, 0, 0) to (0, 0, -target_alt)
        # Allow extra settle time on takeoff for PX4 motor spool-up and takeoff ramp.
        takeoff_goal = (first_wp.north, first_wp.east, first_wp.down)
        self._fly_carrot_segment(
            (0.0, 0.0, 0.0),
            takeoff_goal,
            speed=0.6,
            horiz_tol=self.horiz_tol_m,
            vert_tol=self.vert_tol_m,
            nfz_set=nfz_set,
            stats=stats,
            monitor_cruise_alt=False,
            mission_t0=mission_t0,
            settle_timeout_s=15.0,
        )
        cur_cmd = takeoff_goal

        visual_yaw_lock_deg: float | None = None
        if self.vision_rx is not None:
            visual_yaw_lock_deg = self._calibrate_yaw_on_east_border(takeoff_goal, nfz_set, stats)
            if visual_yaw_lock_deg is not None:
                gs.log_event(
                    "visual_border_yaw_lock",
                    self.clock() - mission_t0,
                    east_line_tilt_deg=visual_yaw_lock_deg,
                    grid_yaw_deg=round(math.degrees(self.grid_yaw_rad), 2),
                )

        visited_animal_cells: set[str] = set()
        led_started = False
        landing_samples: list[tuple[float, float, float]] = []
        land_bias_n, land_bias_e = 0.0, 0.0
        visual_a9b1_locks = 0
        visual_bias_checked = False
        laser_hits_verified = 0
        laser_attempts = 0

        ap_n, ap_e, ap_d = plan.approach_point_ned

        for wp in plan.waypoints_ned[1:]:
            elapsed = self.clock() - mission_t0
            goal = (wp.north, wp.east, wp.down)

            # Before starting approach_align in live vision mode, optionally hover over A9B1
            # to acquire a multi-frame unclipped red-circle lock, then shift BOTH approach_point
            # and the entire 45-degree glide uniformly (preserving exact 45 deg & full NFZ clearance).
            if wp.phase == "approach_align" and self.vision_rx is not None and not visual_bias_checked:
                visual_bias_checked = True
                a9b1_hover = (0.0, 0.0, -target_alt)
                if not segment_hits_nfz_ned((cur_cmd[0], cur_cmd[1]), (0.0, 0.0), nfz_set, margin=0.02):
                    self._fly_carrot_segment(
                        cur_cmd,
                        a9b1_hover,
                        speed=self.cruise_speed,
                        horiz_tol=self.horiz_tol_m,
                        vert_tol=self.vert_tol_m,
                        nfz_set=nfz_set,
                        stats=stats,
                        monitor_cruise_alt=True,
                        mission_t0=mission_t0,
                        settle_timeout_s=10.0,
                    )
                    cur_cmd = a9b1_hover
                    bias_res, n_locks = self._acquire_visual_a9b1_bias(a9b1_hover, nfz_set, stats)
                    if bias_res is not None:
                        bn, be = bias_res
                        # Validate shifted landing path in BOTH current grid frame and raw rotated frame
                        # so NFZ clearance is guaranteed regardless of whether shift came from drift or sensor bias
                        total_dn = self.drift_grid_n + bn
                        total_de = self.drift_grid_e + be
                        shifted_ap = (ap_n + bn, ap_e + be)
                        shifted_td = (bn, be)
                        raw_ap = (ap_n + total_dn, ap_e + total_de)
                        raw_td = (total_dn, total_de)
                        path_clear = (
                            math.hypot(total_dn, total_de) <= MAX_VISUAL_LANDING_SHIFT_M
                            and not segment_hits_nfz_ned((cur_cmd[0], cur_cmd[1]), shifted_ap, nfz_set, margin=0.02)
                            and not segment_hits_nfz_ned(shifted_ap, shifted_td, nfz_set, margin=0.02)
                            and not segment_hits_nfz_ned((self.drift_grid_n, self.drift_grid_e), raw_ap, nfz_set, margin=0.02)
                            and not segment_hits_nfz_ned(raw_ap, raw_td, nfz_set, margin=0.02)
                        )
                        if path_clear:
                            land_bias_n, land_bias_e = bn, be
                            visual_a9b1_locks = n_locks
                            gs.log_event(
                                "visual_a9b1_red_circle_lock",
                                self.clock() - mission_t0,
                                frames=n_locks,
                                drift_corr_ned=(round(land_bias_n, 3), round(land_bias_e, 3)),
                            )

            if wp.phase == "approach_align":
                shifted_ap_goal = (wp.north + land_bias_n, wp.east + land_bias_e, wp.down)
                self._fly_carrot_segment(
                    cur_cmd,
                    shifted_ap_goal,
                    speed=self.cruise_speed,
                    horiz_tol=self.horiz_tol_m,
                    vert_tol=self.vert_tol_m,
                    nfz_set=nfz_set,
                    stats=stats,
                    monitor_cruise_alt=True,
                    mission_t0=mission_t0,
                    settle_timeout_s=10.0,
                )
                cur_cmd = shifted_ap_goal
            elif wp.phase == "landing_45":
                if not led_started:
                    led_started = True
                    landing_samples.append(self.rel_pos())
                    gs.log_event("led_blink_start_45deg_landing", elapsed, approach=plan.approach_direction)

                shifted_goal = (wp.north + land_bias_n, wp.east + land_bias_e, wp.down)
                is_terminal = wp == plan.waypoints_ned[-1]
                self._fly_carrot_segment(
                    cur_cmd,
                    shifted_goal,
                    speed=self.landing_horiz_speed * math.sqrt(2.0),
                    horiz_tol=self.horiz_tol_m,
                    vert_tol=0.14 if is_terminal else self.vert_tol_m,
                    nfz_set=nfz_set,
                    stats=stats,
                    monitor_cruise_alt=False,
                    mission_t0=mission_t0,
                    record_samples=landing_samples,
                    settle_timeout_s=8.0,
                )
                cur_cmd = shifted_goal
            else:
                self._fly_carrot_segment(
                    cur_cmd,
                    goal,
                    speed=self.cruise_speed,
                    horiz_tol=self.horiz_tol_m,
                    vert_tol=self.vert_tol_m,
                    nfz_set=nfz_set,
                    stats=stats,
                    monitor_cruise_alt=True,
                    mission_t0=mission_t0,
                    settle_timeout_s=10.0,
                )
                cur_cmd = goal

                if wp.phase == "patrol" and wp.cell and wp.cell not in visited_animal_cells:
                    recs: list[dict[str, Any]] = []
                    if self.vision_rx is not None:
                        recs = self._collect_live_cell_detections(wp.cell, goal, nfz_set, stats, observe_s=0.80)
                    elif wp.cell in animals_by_cell:
                        recs = animals_by_cell[wp.cell]

                    if recs:
                        visited_animal_cells.add(wp.cell)
                        gs.report_cell(wp.cell, [r["species"] for r in recs], self.clock() - mission_t0)
                        for r in recs:
                            # Compensate fixed laser mount offset along body +X (Map-Grid North when yaw_rel≈0)
                            yaw_rel, _, _ = self._vision_yaw_and_level_ok()
                            off_n = -self.laser_offset_fwd_m * math.cos(yaw_rel)
                            off_e = -self.laser_offset_fwd_m * math.sin(yaw_rel)
                            target_pt = (float(r["north_ned"]) + off_n, float(r["east_ned"]) + off_e, wp.down)
                            self._fly_carrot_segment(
                                cur_cmd,
                                target_pt,
                                speed=0.45,
                                horiz_tol=0.06,
                                vert_tol=self.vert_tol_m,
                                nfz_set=nfz_set,
                                stats=stats,
                                monitor_cruise_alt=True,
                                mission_t0=mission_t0,
                                settle_timeout_s=8.0,
                            )
                            cur_cmd = target_pt
                            laser_attempts += 1

                            # Verify laser spot against the SELECTED (centered) target animal on fresh dwell frames
                            pre_dwell_fid = -1
                            if self.vision_rx is not None:
                                prev_pkt = self.vision_rx.poll(self.clock())
                                if prev_pkt is not None:
                                    pre_dwell_fid = int(prev_pkt.get("frame", -1))

                            laser_info = None
                            laser_on_animal: bool | None = None
                            dwell_end = self.clock() + self.laser_dwell_s
                            while self.clock() < dwell_end:
                                self.poll_telemetry()
                                self._assert_in_flight_control()
                                rn, re, rd = self.rel_pos()
                                if ned_to_cell(rn, re) in nfz_set:
                                    stats["nfz_violations"] += 1
                                    raise RuntimeError(f"NFZ intrusion during laser dwell at NED=({rn:.2f},{re:.2f})")
                                stats["max_cruise_alt_error_m"] = max(
                                    stats["max_cruise_alt_error_m"], abs((-rd) - stats["target_cruise_alt"])
                                )
                                self.send_setpoint(target_pt[0], target_pt[1], target_pt[2])
                                if self.vision_rx is not None:
                                    f_chk = self.vision_rx.poll(self.clock())
                                    if f_chk is not None and int(f_chk.get("frame", -1)) != pre_dwell_fid:
                                        spot = f_chk.get("laser_spot")
                                        if spot is not None:
                                            laser_info = spot
                                            lx, ly = float(spot["cx"]), float(spot["cy"])
                                            # Match specifically the target animal centered under the drone
                                            candidates = [
                                                a for a in f_chk.get("animals", [])
                                                if a.get("species") == r["species"]
                                                and math.hypot(float(a["du_px"]), float(a["dv_px"])) <= 90.0
                                            ]
                                            if candidates:
                                                best_a = min(
                                                    candidates,
                                                    key=lambda a: math.hypot(float(a["du_px"]), float(a["dv_px"])),
                                                )
                                                hit = (
                                                    abs(lx - float(best_a["cx"])) <= float(best_a["w"]) * 0.50 + 4.0
                                                    and abs(ly - float(best_a["cy"])) <= float(best_a["h"]) * 0.50 + 4.0
                                                )
                                                laser_on_animal = bool(laser_on_animal or hit)
                                            elif laser_on_animal is None:
                                                laser_on_animal = False
                                self.sleeper(self.dt)

                            if laser_on_animal:
                                laser_hits_verified += 1
                            gs.log_event(
                                "laser_lock_animal",
                                self.clock() - mission_t0,
                                cell=wp.cell,
                                species=r["species"],
                                laser_spot=laser_info,
                                laser_on_animal=laser_on_animal,
                            )
                        # Re-center on cell centerline before continuing patrol
                        if math.hypot(cur_cmd[0] - goal[0], cur_cmd[1] - goal[1]) > 0.02:
                            self._fly_carrot_segment(
                                cur_cmd,
                                goal,
                                speed=0.45,
                                horiz_tol=0.08,
                                vert_tol=self.vert_tol_m,
                                nfz_set=nfz_set,
                                stats=stats,
                                monitor_cruise_alt=True,
                                mission_t0=mission_t0,
                                settle_timeout_s=8.0,
                            )
                            cur_cmd = goal

        # Confirm real ground contact + normal disarm + fresh post-contact position
        final_pos = self._confirm_touchdown_and_normal_disarm(land_xy_ned=(land_bias_n, land_bias_e))
        total_time = self.clock() - mission_t0
        gs.log_event("landed_disarmed", total_time, final_ned=tuple(round(v, 3) for v in final_pos))

        measured_glide_deg = compute_glide_angle_deg(landing_samples)
        raw_end_ned = self._raw_rel_local_ned()
        ekf_offset_raw = math.hypot(raw_end_ned[0], raw_end_ned[1])
        truth_end_enu = sample_gazebo_model_pose_enu() if self.eval_gz_truth else None
        true_offset_raw = (
            math.hypot(truth_end_enu[0], truth_end_enu[1]) if truth_end_enu is not None else None
        )
        if truth_start_enu is not None and truth_end_enu is not None:
            # Rotate raw EKF local displacement into Map-Grid North/East before comparing with Gazebo ENU truth
            ekf_rot_n, ekf_rot_e = self._rot_local_to_grid(raw_end_ned[0], raw_end_ned[1])
            true_dn = truth_end_enu[1] - truth_start_enu[1]
            true_de = truth_end_enu[0] - truth_start_enu[0]
            ekf_vs_truth_drift_m: float | None = round(math.hypot(ekf_rot_n - true_dn, ekf_rot_e - true_de), 3)
        else:
            ekf_vs_truth_drift_m = None

        if true_offset_raw is not None:
            inside_red_zone: bool | None = true_offset_raw <= TAKEOFF_RADIUS_M
        elif visual_a9b1_locks > 0 or stats["border_xy_updates"] > 0:
            inside_red_zone = None  # Visual shift applied without external ground truth
        else:
            inside_red_zone = ekf_offset_raw <= TAKEOFF_RADIUS_M

        report = {
            "mode": "px4_sitl",
            "simulation_scope": "live_k230_vision" if self.vision_rx is not None else "scenario_truth_hooks",
            "nfz": plan.nfz_cells,
            "duration_s": round(total_time, 2),
            "within_300s_limit": total_time <= MISSION_TIME_LIMIT_S and not stats["exceeded_300s_live"],
            "max_cruise_alt_error_m": round(stats["max_cruise_alt_error_m"], 3),
            "within_10cm_alt_band": stats["max_cruise_alt_error_m"] <= 0.10,
            "nfz_violations": stats["nfz_violations"],
            "measured_landing_angle_deg": measured_glide_deg,
            "within_45deg_band": (measured_glide_deg is not None and 40.0 <= measured_glide_deg <= 50.0),
            "ekf_landing_offset_from_origin_m": round(ekf_offset_raw, 3),
            "landing_offset_from_A9B1_m": round(true_offset_raw, 3) if true_offset_raw is not None else round(ekf_offset_raw, 3),
            "inside_red_takeoff_zone": inside_red_zone,
            "visual_yaw_lock_deg": visual_yaw_lock_deg,
            "border_xy_updates": stats["border_xy_updates"],
            "border_drift_corr_grid_ned": (round(self.drift_grid_n, 3), round(self.drift_grid_e, 3)),
            "visual_a9b1_locks": visual_a9b1_locks,
            "visual_landing_bias_ned": (round(land_bias_n, 3), round(land_bias_e, 3)),
            "laser_attempts": laser_attempts,
            "laser_hits_verified_in_camera": laser_hits_verified,
            "gz_truth_start_enu": tuple(round(v, 3) for v in truth_start_enu) if truth_start_enu else None,
            "gz_truth_end_enu": tuple(round(v, 3) for v in truth_end_enu) if truth_end_enu else None,
            "gz_true_landing_offset_from_A9B1_m": round(true_offset_raw, 3) if true_offset_raw is not None else None,
            "ekf_vs_gz_truth_drift_m": ekf_vs_truth_drift_m,
            "animal_totals": gs.summary(),
            "records_by_cell": gs.records,
        }
        print("\n=== PX4 SITL MISSION SUMMARY ===")
        print(json.dumps(report, indent=2, ensure_ascii=False))
        return report


def main() -> None:
    parser = argparse.ArgumentParser(description="2025 NUEDC H PX4 Offboard Mission Runner")
    parser.add_argument("--nfz", nargs=3, default=None, help="3 NFZ cell codes (must match scenario unless --allow-nfz-mismatch)")
    parser.add_argument("--scenario", type=Path, default=Path("sim/config/default_scenario.json"))
    parser.add_argument("--no-scenario", action="store_true", help="Run patrol without scenario JSON")
    parser.add_argument("--allow-nfz-mismatch", action="store_true", help="Allow --nfz to differ from scenario JSON (dry-run only recommended)")
    parser.add_argument("--connect", default="udpin:127.0.0.1:14540", help="MAVLink connection URL")
    parser.add_argument("--alt", type=float, default=CRUISE_ALT_M, help="Cruise altitude in meters (1.10..1.30)")
    parser.add_argument("--cruise-speed", type=float, default=0.75, help="Patrol speed m/s")
    parser.add_argument("--landing-speed", type=float, default=0.35, help="45-deg landing horiz/vert speed m/s")
    parser.add_argument("--laser-dwell", type=float, default=1.2, help="Laser targeting dwell time (s)")
    parser.add_argument("--yaw-deg", type=float, default=0.0, help="Constant NED yaw heading in degrees (0=North)")
    parser.add_argument("--body-rest-height", type=float, default=BODY_REST_HEIGHT_M, help="Resting base_link height above mat (m)")
    parser.add_argument("--vision-live", action="store_true", help="Use live K230 downward-camera detections over UDP instead of scenario ground truth")
    parser.add_argument("--vision-port", type=int, default=15555, help="UDP port for --vision-live detections")
    parser.add_argument("--eval-gz-truth", action="store_true", help="Sample Gazebo ground-truth pose at start/end for honest drift evaluation (never used by control)")
    parser.add_argument("--dry-run", action="store_true", help="Simulate timing without PX4")
    parser.add_argument("--report-out", type=Path, default=None, help="Optional JSON report output path")
    args = parser.parse_args()

    scenario_path = None if args.no_scenario else args.scenario
    nfz, animals = load_and_validate_scenario(
        scenario_path, nfz_override=args.nfz, allow_nfz_mismatch=args.allow_nfz_mismatch
    )
    plan = plan_mission(nfz, cruise_alt=args.alt)

    if args.dry_run:
        report = run_dry_run(plan, animals, args.cruise_speed, args.landing_speed, args.laser_dwell)
    else:
        vrx = LiveVisionReceiver(port=args.vision_port) if args.vision_live else None
        try:
            runner = PX4MissionRunner(
                connect_url=args.connect,
                cruise_speed=args.cruise_speed,
                landing_horiz_speed=args.landing_speed,
                laser_dwell_s=args.laser_dwell,
                body_rest_height_m=args.body_rest_height,
                yaw_deg=args.yaw_deg,
                vision_rx=vrx,
                eval_gz_truth=args.eval_gz_truth,
            )
            runner.connect()
            report = runner.execute(plan, {} if args.vision_live else animals)
        finally:
            if vrx is not None:
                vrx.close()

    if args.report_out:
        args.report_out.parent.mkdir(parents=True, exist_ok=True)
        args.report_out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
