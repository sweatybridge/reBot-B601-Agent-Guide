#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""The arm gateway: pose, plan, execute -- one HTTP service, no web framework.

Runs inside the Pinocchio image (see Dockerfile.pinocchio). It exists so the
viewers can turn a tap into motion without the host needing Python, OpenCV or
shell access: the phone posts a tapped frame to the capture server, the capture
server posts the target here, and this container talks to the board.

The board side is `rebot-edge serve` (see examples/edge-rust), so there is no
ssh, no scp and no key on the host:

    GET  /pose on the edge   <- the `rebot-edge dump` JSON
    POST /play on the edge   <- the trajectory JSON, played (or --check'd)

Why stdlib `http.server`: the image has pinocchio and numpy and nothing else, and
a lab arm does one plan at a time. A framework would be a dependency for four
routes.

    GET  /health              what is configured, and whether the edge answers
    GET  /pose                proxy of the edge's pose
    GET  /telemetry/{id}      the persisted playback log of one execution
    POST /plan                {targets, tip_offset_m, gripper, pose?, options?}
    POST /execute             {id, kp?, kd?} -> POST /play on the edge
    POST /move                {q, seconds?, gripper?} -> joint-space move, no IK
    POST /fk                  {q: [7 floats]} -> tool tip and joint origins, read-only

The compact planner contract is tip-space only: `targets` is a list of
`{tip: [x, y, z]}` objects (optional `pixel`/`tap`/`capture` provenance, and
optional `via`: up to 5 `[x, y, z]` tip points the trajectory passes through
without stopping on the way to that marker), `tip_offset_m` is the physical
flange-to-tip distance for the whole request, and `gripper` is `"none"` (one
target, no gripper motion) or `"alternate"` (close/open through a marker
sequence). `hover`, `hover_m` and `tip_m` are deprecated; `min_z` defaults to
the default hover height and the capture server sends its value with every
request. The old `/plan-sequence` route answers 410.

`/execute` refuses unless REBOT_EXECUTE=1. The file it sends was produced by the
same `plan()` the CLI uses, and the edge re-checks limits and steps before any
frame is sent -- this service adds convenience, not a new way to bypass the gate.
"""

from __future__ import annotations

import json
import hmac
import logging
import math
import os
import re
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import numpy as np  # noqa: E402

import rebot_ik  # noqa: E402
import sweep  # noqa: E402
import traj  # noqa: E402

_planner_mod = None


def _file_planner():
    """Lazy-import plan_to_target (Pinocchio) only in offline file mode."""
    global _planner_mod
    if _planner_mod is None:
        import plan_to_target as mod
        _planner_mod = mod
    return _planner_mod


@dataclass
class _GatewayOptions:
    """Pure-Python option schema matching plan_to_target.Options (no Pinocchio needed)."""
    hz: float = field(default_factory=lambda: traj.DEFAULT_HZ)
    approach: float = 0.06
    approach_s: float = 3.0
    slide_s: float = 1.5
    grasp_q: float = 2.0
    close_width_mm: float | None = None
    open_q: float = field(default_factory=lambda: rebot_ik.GRIPPER["motor7_open"])
    grasp_s: float = 1.2
    hold_s: float = 0.6
    lift: float = 0.10
    lift_s: float = 1.5
    return_s: float = 3.0
    hover: bool = False
    hover_m: float = field(default_factory=lambda: sweep.DEFAULT_MIN_Z)
    tip_m: float = 0.0
    tool_axis: str = "current"
    entry: str = "auto"
    yaw: float = 0.0
    payload: float = 0.0
    min_z: float = field(default_factory=lambda: sweep.DEFAULT_MIN_Z)
    max_z: float = 0.95
    max_reach: float = 0.75
    no_return: bool = False
    unpark_j2: float = 0.0
    unpark_j3: float = 8.0
    unpark_s: float = 2.0
    ik_pos_tol: float = 0.002
    ik_angle_tol: float = 0.5
    urdf: str = ""
    quiet: bool = False
    extra: dict = field(default_factory=dict)
    kp_spec: str = ""
    calib_dir: str = ""

ROOT = HERE.parent
# Flattened layout (§8): no state/. File mode (no substrate; offline selftest)
# keeps its artifacts under work/ (transient, gitignored). PG mode persists
# plans/telemetry to the substrate only, and materializes a local read-cache of
# the active rig + sag map so the pure planner paths keep their file contract.
WORK = ROOT / "work"
OUT_DIR = Path(os.environ.get("REBOT_OUT", str(WORK / "out")))
# The edge's structured playback logs, one per execution (§5.2). The capture
# server's oracle reads them back after /execute; the 4000-char stdout tail in
# the response stays for humans.
TELEMETRY_DIR = Path(os.environ.get("REBOT_TELEMETRY", str(WORK / "telemetry")))
# The learned sag residual maps (§7.3b), keyed by rig fingerprint. The capture
# server's /identify/sag fits them; /move applies the one the active rig names.
CALIB_DIR = Path(os.environ.get("REBOT_CALIB", str(WORK / "calib")))
EDGE_URL = os.environ.get("REBOT_EDGE_URL", "http://raspberrypi:8081").rstrip("/")
EDGE_TOKEN = os.environ.get("REBOT_EDGE_TOKEN", "")
TOKEN = os.environ.get("REBOT_PLANNER_TOKEN", "")
EXECUTE = os.environ.get("REBOT_EXECUTE", "0") == "1"
KP = os.environ.get("REBOT_KP", "50,2:150,3:150")
KD = os.environ.get("REBOT_KD", "3,2:10,3:10,4:5,5:4,6:4,7:4")
MAX_AGE_S = float(os.environ.get("REBOT_PLAN_MAX_AGE", "600"))
PLAY_TIMEOUT = float(os.environ.get("REBOT_PLAY_TIMEOUT", "900"))

# §8 flatten: when REBOT_PG_DSN is set, the substrate is the system of record —
# plans/telemetry are written and read there ONLY (no file fallback). The pure
# planner paths (plan_to_target/sweep) still consume rig/sag files, so PG mode
# materializes a read-cache refreshed per plan/move. The substrate seam lives in
# examples/host/substrate (mounted at /app/substrate); psycopg must be installed.
PG_DSN = os.environ.get("REBOT_PG_DSN", "")
PG_WORKSPACE = os.environ.get("REBOT_PG_WORKSPACE", "default")
PG_ARM = os.environ.get("REBOT_PG_ARM", "b601")
PG_CALIB_CACHE = WORK / "calib-cache"
_pg_mirror = None


def pg_mirror():
    global _pg_mirror
    if not PG_DSN:
        return None
    if _pg_mirror is None:
        import sys
        sub = str(ROOT / "substrate")
        if sub not in sys.path:
            sys.path.insert(0, sub)
        from store import SubstrateStore
        from pg_evidence import PgEvidenceMirror
        _pg_mirror = PgEvidenceMirror(SubstrateStore(PG_DSN), workspace_id=PG_WORKSPACE)
        # The table is the system of record for the physical-model constants: load
        # world.arm_config and apply it to rebot_ik (single Python source). The seed
        # is bit-identical to the defaults, so this is a no-op until the table changes.
        import arm_config
        arm_config.load_config(dsn=PG_DSN, arm_id=PG_ARM)
    return _pg_mirror


def _options_json(options):
    """Map the planner Options dataclass to the json the substrate cores read."""
    return {
        "hz": options.hz, "approach": options.approach, "hold_s": options.hold_s,
        "hover": options.hover, "hover_m": options.hover_m, "tip_m": options.tip_m,
        "no_return": options.no_return, "unpark_j2": options.unpark_j2,
        "unpark_j3": options.unpark_j3, "unpark_s": options.unpark_s,
        "ik_pos_tol": options.ik_pos_tol, "ik_angle_tol": options.ik_angle_tol,
        "min_z": options.min_z, "max_z": options.max_z, "max_reach": options.max_reach,
        "tool_axis": options.tool_axis, "entry": options.entry, "yaw": options.yaw, "kp_spec": options.kp_spec,
        "grasp_q": options.grasp_q, "close_width_mm": options.close_width_mm,
    }


def _check_edge_can_up():
    """Refuse to move when the edge CAN interface is down (safety gate)."""
    h_status, health = edge_request("GET", "/health", timeout=3)
    if h_status == 200 and health.get("can_up") is False:
        raise GatewayError(
            "the arm's CAN bus (can0) is down on the edge; check the interface before moving", 503)


def _is_db_outage(exc: Exception) -> bool:
    name = type(exc).__name__
    return name in ("OperationalError", "InterfaceError", "DatabaseError") and "RaiseException" not in name


_PG_INTERNAL_RE = re.compile(r"\n\s*(?:CONTEXT|DETAIL|HINT|QUERY|LINE \d+):.*$", re.S)
_CLI_HINT_OLD = (
    "The target is probably out of reach from this pose: try a smaller --yaw, "
    "a larger --approach, or start from a pose closer to the workspace."
)


def _clean_plan_error(error: Exception, options=None) -> str:
    """Strip raw PL/pgSQL CONTEXT tracebacks and replace CLI-only reach hints
    with mode-aware guidance (Issue #12 #6a), preserving verified IK advice."""
    text = _PG_INTERNAL_RE.sub("", str(error)).strip()
    if _CLI_HINT_OLD in text:
        has_verified = ("Verified alternative:" in text
                        or "Closest verified reachable tip:" in text)
        if has_verified:
            text = text.replace(_CLI_HINT_OLD, "").replace("  ", " ").strip()
        else:
            axis = str(getattr(options, "tool_axis", "") or "")
            if axis == "x+":
                replacement = (
                    "Top-down (x+) reach is limited (~0.55 m): move the target closer "
                    "or switch to horizontal (z-) entry."
                )
            else:
                replacement = (
                    "The target may be out of reach or blocked by joint limits: adjust "
                    "the target position, entry mode, or approach standoff."
                )
            text = text.replace(_CLI_HINT_OLD, replacement)
    return text

PLAN_ID = re.compile(r"^\d{8}T\d{6}Z-[0-9a-f]{6}$")

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s",
                    datefmt="%H:%M:%S")


_ADVICE_MARKER_RE = re.compile(r"\b(?:marker|above|stage)\s+(\d+)\b", re.I)
_ADVICE_TIP_RE = re.compile(
    r'Closest verified reachable tip:\s*\[\s*([-+]?\d+(?:\.\d+)?)\s*,\s*([-+]?\d+(?:\.\d+)?)\s*,\s*([-+]?\d+(?:\.\d+)?)\s*\]\s*m\s*'
    r'\(\s*([0-9]+(?:\.[0-9]+)?)\s*mm away,\s*tool_axis="([^"]+)"\s*\)',
)
_ADVICE_AXIS_RE = re.compile(
    r'Verified alternative:\s*try tool_axis="([^"]+)"',
)
_ADVICE_YAW_RE = re.compile(
    r'Verified alternative:\s*try yaw=([-+]?\d+(?:\.\d+)?)\s*deg with tool_axis="([^"]+)"',
)


def parse_ik_advice(text: str):
    """Extract a structured advice object from a verified IK refusal message."""
    if not text:
        return None
    m_idx = _ADVICE_MARKER_RE.search(text)
    marker = int(m_idx.group(1)) if m_idx else 1
    m_tip = _ADVICE_TIP_RE.search(text)
    if m_tip:
        return {
            "kind": "tip",
            "marker": marker,
            "tip": [float(m_tip.group(1)), float(m_tip.group(2)), float(m_tip.group(3))],
            "distance_mm": round(float(m_tip.group(4)), 1),
            "tool_axis": m_tip.group(5),
        }
    m_axis = _ADVICE_AXIS_RE.search(text)
    if m_axis:
        return {
            "kind": "tool_axis",
            "marker": marker,
            "tool_axis": m_axis.group(1),
        }
    m_yaw = _ADVICE_YAW_RE.search(text)
    if m_yaw:
        return {
            "kind": "yaw",
            "marker": marker,
            "yaw_deg": float(m_yaw.group(1)),
            "tool_axis": m_yaw.group(2),
        }
    return None


class GatewayError(Exception):
    """Reported to the caller with a status code."""

    def __init__(self, message, status=400, extra=None):
        super().__init__(message)
        self.status = status
        self.extra = dict(extra) if isinstance(extra, dict) else None

    def payload(self):
        body = {"ok": False, "error": str(self)}
        if self.extra:
            body.update(self.extra)
        return body


def edge_request(method, path, body=None, timeout=30):
    """One call to `rebot-edge serve`; returns (status, payload)."""
    data = None
    headers = {}
    if body is not None:
        data = json.dumps(body).encode("utf-8")
        headers["Content-Type"] = "application/json"
    if EDGE_TOKEN:
        headers["X-Rebot-Token"] = EDGE_TOKEN
    request = urllib.request.Request(EDGE_URL + path, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(request, timeout=timeout) as answer:
            return answer.status, json.loads(answer.read() or b"{}")
    except urllib.error.HTTPError as error:
        try:
            payload = json.loads(error.read() or b"{}")
        except (ValueError, OSError):
            payload = {"ok": False, "error": "the edge returned %s" % error.code}
        return error.code, payload
    except (urllib.error.URLError, TimeoutError, OSError) as error:
        raise GatewayError("cannot reach the edge at %s: %s" % (EDGE_URL, error), 502) from error


def dump_pose():
    status, payload = edge_request("GET", "/pose", timeout=20)
    if status != 200:
        raise GatewayError(payload.get("error", "the edge refused the pose dump"), 502)
    if "ids" not in payload or "q" not in payload:
        raise GatewayError("the edge's pose has no ids/q", 502)
    return payload


def new_id() -> str:
    """One id scheme for plans and moves: stamp-hex6, like the capture server."""
    return time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()) + "-" + uuid.uuid4().hex[:6]


def save_telemetry(entry_id, telemetry):
    """Persist the edge's playback log; §8.4: a storage failure never fails a move.

    The block is stored exactly as the edge sent it (samples already thinned to
    the wire budget, hold windows intact); GET /telemetry/{id} reads it back.
    PG mode: the substrate only. File mode: work/telemetry.
    """
    if not isinstance(telemetry, dict):
        return None
    raw = json.dumps(telemetry, separators=(",", ":"))
    mirror = pg_mirror()
    if mirror is not None:
        try:
            mirror.mirror_telemetry(
                entry_id, entry_id, PG_ARM, raw.encode("utf-8"),
                kp_key=sweep.format_kp_spec(telemetry.get("kp")),
                summary={"abort": telemetry.get("abort"),
                         "gripper_stall": telemetry.get("gripper_stall"),
                         "gripper_contacts": telemetry.get("gripper_contacts"),
                         "grasp_checks": telemetry.get("grasp_checks"),
                         "grasp_slips": telemetry.get("grasp_slips"),
                         "tick": telemetry.get("tick")})
            return entry_id
        except Exception as exc:  # noqa: BLE001 - never fail a move (§8.4)
            logging.warning("telemetry persist for %s failed: %s", entry_id, exc)
            return None
    try:
        TELEMETRY_DIR.mkdir(parents=True, exist_ok=True)
        path = TELEMETRY_DIR / ("%s.json" % entry_id)
        path.write_text(raw, encoding="utf-8")
        return path
    except OSError as error:
        logging.warning("cannot write telemetry for %s: %s", entry_id, error)
        return None


def read_telemetry(entry_id):
    mirror = pg_mirror()
    if mirror is not None:
        try:
            doc = mirror.store.read_telemetry_doc(entry_id)
        except Exception as exc:  # noqa: BLE001
            raise GatewayError("telemetry store unavailable: %s" % exc, 503) from exc
        if doc is None:
            raise GatewayError("no telemetry %s in the substrate" % entry_id, 404)
        return doc
    path = TELEMETRY_DIR / ("%s.json" % entry_id)
    if not path.is_file():
        raise GatewayError("no telemetry %s on disk" % entry_id, 404)
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise GatewayError("telemetry %s cannot be read: %s" % (entry_id, error), 500) from error


def fk_one(body):
    """Forward kinematics of a measured pose: the tool tip and the joint origins.

    Read-only and offline-safe: rebot_ik is pure numpy (no Pinocchio), so the
    capture server can ask for FK of telemetry joints without an arm or a
    planner image. Motor 7 is the gripper and not part of the chain; it is
    accepted and ignored, exactly as the player treats it.
    """
    q = body.get("q")
    if not isinstance(q, (list, tuple)) or len(q) != 7:
        raise GatewayError("'q' must be seven joint angles (motor 7 is the gripper)")
    try:
        values = [float(value) for value in q]
    except (TypeError, ValueError) as error:
        raise GatewayError("'q' must be numeric") from error
    if not all(math.isfinite(value) for value in values):
        raise GatewayError("'q' must be finite")
    if pg_mirror() is not None:
        # PG mode: single-call SQL fk_one (Item 5; fixes dict_row[0] KeyError).
        try:
            res = pg_mirror().store.fk_one(values[:6], PG_ARM)
            if isinstance(res, dict) and res.get("ok"):
                return res
        except Exception:  # noqa: BLE001
            pass  # substrate unavailable -> the numpy FK below
    tool, links = rebot_ik.forward(np.asarray(values[:6], dtype=float), with_links=True)
    return {
        "ok": True,
        "tip_m": [float(v) for v in tool[:3, 3]],
        # link1..link6 origins plus gripper_end: seven points, the last is the tip.
        "joint_points": [[float(v) for v in frame[:3, 3]] for frame in links],
    }


def request_tip_offset(body):
    value = body.get("tip_offset_m")
    if value is None:
        raise GatewayError("'tip_offset_m' is required (the flange-to-tip offset)")
    try:
        offset = float(value)
    except (TypeError, ValueError) as error:
        raise GatewayError("'tip_offset_m' must be a number in metres") from error
    if not math.isfinite(offset) or offset < 0:
        raise GatewayError("'tip_offset_m' must be finite and >= 0")
    return offset


def request_options(body):
    """Parse the small, tip-only option set; hover is gone."""
    raw = body.get("options") or {}
    for name in ("hover", "hover_m", "tip_m"):
        if name in raw:
            raise GatewayError(
                "%s is deprecated in the planner API; send tip points and "
                "'tip_offset_m' at the top level" % name)
    options = _GatewayOptions() if pg_mirror() is not None else _file_planner().Options()
    for name, value in raw.items():
        if not hasattr(options, name):
            raise GatewayError("unknown option %r" % name)
        # Validate against the field's own type so a wrong JSON type is a 4xx
        # here, not a TypeError deep in planning that surfaces as a 500.
        default = getattr(options, name)
        if isinstance(default, bool):
            if not isinstance(value, bool):
                raise GatewayError("option %r must be a boolean" % name)
        elif isinstance(default, float):
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise GatewayError("option %r must be a number" % name)
            value = float(value)
        elif isinstance(default, str):
            if not isinstance(value, str):
                raise GatewayError("option %r must be a string" % name)
        elif isinstance(default, dict):
            if not isinstance(value, dict):
                raise GatewayError("option %r must be an object" % name)
        elif default is None:
            # Optional numeric option (close_width_mm): a number or null.
            if value is not None and (isinstance(value, bool)
                                      or not isinstance(value, (int, float))):
                raise GatewayError("option %r must be a number or null" % name)
            value = None if value is None else float(value)
        setattr(options, name, value)
    options.hover = True
    options.hover_m = 0.0
    options.quiet = True
    return options


def compact_targets(body):
    """`targets: [{tip:[x,y,z], via?, pixel?, tap?, capture?}]` -> internal targets."""
    items = body.get("targets")
    if not isinstance(items, list) or not items:
        raise GatewayError("'targets' must be a non-empty list of tip targets")
    if len(items) > 20:
        raise GatewayError("a sequence is limited to 20 targets")
    targets = []
    for index, item in enumerate(items, start=1):
        if not isinstance(item, dict):
            raise GatewayError("target %d is not an object" % index)
        tip = item.get("tip")
        if not isinstance(tip, list) or len(tip) != 3:
            raise GatewayError("target %d has no [x, y, z] tip" % index)
        try:
            point = [float(value) for value in tip]
        except (TypeError, ValueError) as error:
            raise GatewayError("target %d has a non-numeric tip" % index) from error
        if not all(math.isfinite(value) for value in point):
            raise GatewayError("target %d has a non-finite tip" % index)
        target = {"format": "rebot-target", "version": 1,
                  "point_frame": "tip", "point": point}
        via = item.get("via")
        if via is not None:
            # Same cap as plan_to_target.MAX_VIAS; the planner re-checks the
            # height/reach gates on every via point before any motion.
            if not isinstance(via, list) or len(via) > 5:
                raise GatewayError("target %d 'via' must be a list of at most "
                                   "5 [x, y, z] points" % index)
            cleaned = []
            for via_index, via_point in enumerate(via, start=1):
                if not isinstance(via_point, list) or len(via_point) != 3:
                    raise GatewayError("target %d via %d has no [x, y, z] point"
                                       % (index, via_index))
                try:
                    values = [float(value) for value in via_point]
                except (TypeError, ValueError) as error:
                    raise GatewayError("target %d via %d has a non-numeric point"
                                       % (index, via_index)) from error
                if not all(math.isfinite(value) for value in values):
                    raise GatewayError("target %d via %d has a non-finite point"
                                       % (index, via_index))
                cleaned.append(values)
            target["via"] = cleaned
        for key in ("pixel", "tap", "capture"):
            if item.get(key) is not None:
                target[key] = item[key]
        if item.get("action") is not None:
            action = str(item["action"]).strip().lower()
            if action not in ("grasp", "release", "press", "slide_to", "hover", "keep"):
                raise GatewayError(
                    "target %d 'action' must be one of grasp, release, press, slide_to, hover, keep"
                    % index)
            target["action"] = action
        if item.get("yaw_deg") is not None:
            raw_yaw = item["yaw_deg"]
            if isinstance(raw_yaw, bool) or not isinstance(raw_yaw, (int, float)) or not math.isfinite(float(raw_yaw)):
                raise GatewayError("target %d 'yaw_deg' must be a finite number" % index)
            target["yaw_deg"] = float(raw_yaw)
        if item.get("yaw_symmetric") is not None:
            if not isinstance(item["yaw_symmetric"], bool):
                raise GatewayError("target %d 'yaw_symmetric' must be a boolean" % index)
            target["yaw_symmetric"] = item["yaw_symmetric"]
        if item.get("close_width_mm") is not None:
            raw_cw = item["close_width_mm"]
            if isinstance(raw_cw, bool) or not isinstance(raw_cw, (int, float)) or not math.isfinite(float(raw_cw)):
                raise GatewayError("target %d 'close_width_mm' must be a finite number in mm" % index)
            target["close_width_mm"] = float(raw_cw)
        targets.append(target)
    gripper = body.get("gripper")
    if gripper not in ("none", "alternate"):
        raise GatewayError("'gripper' must be \"none\" or \"alternate\"")
    if gripper == "none" and any(target.get("via") for target in targets):
        raise GatewayError("via points need gripper \"alternate\" (a marker sequence)")
    return targets, gripper


def plan_targets(body):
    """One planning route for one or many tip points."""
    targets, gripper = compact_targets(body)
    pose = body.get("pose")
    if pose is None:
        pose = dump_pose()
    elif not isinstance(pose, dict) or "ids" not in pose:
        raise GatewayError("'pose' must be a rebot-edge dump when supplied")

    options = request_options(body)
    options.tip_m = request_tip_offset(body)
    # The same sag policy as /move (§7.3b): model compensation at the gains the
    # trajectory will be played at, plus the learned residual where a keyed map
    # exists for the active rig.
    options.kp_spec = str(body.get("kp") or KP)
    options.ik_pos_tol = max(float(options.ik_pos_tol), 0.010)
    started = time.time()
    if pg_mirror() is not None:
        # PG mode: 1 SQL round trip (plan_one computes + persists; no disk cache writes).
        if gripper == "none" and len(targets) != 1:
            raise GatewayError('gripper "none" takes exactly one target')
        target_arg = targets[0] if gripper == "none" else targets
        try:
            res = pg_mirror().store.plan_one(
                PG_WORKSPACE, pose, target_arg, _options_json(options), PG_ARM)
        except Exception as error:
            status_code = 503 if _is_db_outage(error) else 422
            msg = str(error) if status_code == 503 else _clean_plan_error(error, options)
            advice = None if status_code == 503 else parse_ik_advice(msg)
            extra = {"advice": advice} if advice else None
            raise GatewayError(msg, status_code, extra=extra) from error
        plan_id = res["plan_id"]
        summary = res["summary"]
        summary["compute_s"] = round(time.time() - started, 2)
        logging.info("plan %s (substrate): %d waypoints, %.2f s, %.2f s to compute",
                     plan_id, summary["waypoints"], summary["duration_s"],
                     time.time() - started)
        return {"ok": True, "id": plan_id, "path": "pg:evidence.plan/%s" % plan_id,
                "bytes": 0, "summary": summary, "execute": EXECUTE}
    options.calib_dir = str(CALIB_DIR)
    fp = _file_planner()
    try:
        if gripper == "none":
            if len(targets) != 1:
                raise GatewayError('gripper "none" takes exactly one target')
            payload, summary = fp.plan(pose, targets[0], options)
            label = "plan"
        else:
            payload, summary = fp.plan_sequence(pose, targets, options)
            label = "sequence"
    except fp.PlanError as error:
        msg = _clean_plan_error(error, options)
        advice = parse_ik_advice(msg)
        extra = {"advice": advice} if advice else None
        raise GatewayError(msg, 422, extra=extra) from error

    plan_id = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()) + "-" + uuid.uuid4().hex[:6]
    raw = json.dumps(payload, separators=(",", ":"))
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    path = OUT_DIR / ("%s.json" % plan_id)
    path.write_text(raw, encoding="utf-8")
    location, size = str(path), path.stat().st_size

    if label == "sequence":
        tap_heights = summary.get("tap_heights_m") or []
        if tap_heights and all(value is not None for value in tap_heights):
            logging.info("sequence %s: %d markers, tap heights [%s] mm, %d waypoints, "
                         "%.2f s, %.2f s to compute",
                         plan_id, summary["markers"],
                         ", ".join("%.0f" % (float(height) * 1000) for height in tap_heights),
                         summary["waypoints"], summary["duration_s"],
                         time.time() - started)
        else:
            logging.info("sequence %s: %d markers, %d waypoints, %.2f s, %.2f s to compute",
                         plan_id, summary["markers"], summary["waypoints"],
                         summary["duration_s"], time.time() - started)
    else:
        logging.info("plan %s: tip offset %.0f mm, %d waypoints, %.2f s, "
                     "%.2f s to compute",
                     plan_id, options.tip_m * 1000, summary["waypoints"],
                     summary["duration_s"], time.time() - started)

    summary["compute_s"] = round(time.time() - started, 2)
    return {"ok": True, "id": plan_id, "path": location, "bytes": size,
            "summary": summary, "execute": EXECUTE}


def move_one(body):
    """Move the arm to a joint pose, in joint space, through the same gate.

    This exists for the automatic calibration sweep: it has to put the arm in
    eight specific poses without a human pressing a button eight times. It is
    not a general motion API -- there is no Cartesian target here, so there is
    no IK to fail, no singularity to cross, and no path that a collision check
    has not already approved against the capsule model.
    """
    if not EXECUTE:
        raise GatewayError("execution is disabled on this host (REBOT_EXECUTE=1 to allow it)", 403)
    # Moves are taped too (§5.2): the calibration sweeps are executions, and
    # their holds are the oracle's measurement points just like a plan's.
    # A caller that measures those holds afterwards needs to know the id the
    # telemetry lands under, so it may name the move itself (§7.4 coverage).
    requested_id = str(body.get("id") or "")
    if requested_id and not PLAN_ID.match(requested_id):
        raise GatewayError("'id' must look like %s, got %r" % (PLAN_ID.pattern, requested_id))
    move_id = requested_id or new_id()
    requested = body.get("targets")
    if requested is None:
        q = body.get("q")
        if not isinstance(q, (list, tuple)) or len(q) != 6:
            raise GatewayError("'q' must be six joint angles, or 'targets' a list of them")
        requested = [q]
    if not isinstance(requested, (list, tuple)) or not requested:
        raise GatewayError("'targets' must be a non-empty list")

    targets = []
    for item in requested:
        if not isinstance(item, (list, tuple)) or len(item) != 6:
            raise GatewayError("every target must be six joint angles")
        pose = np.asarray([float(v) for v in item], dtype=float)
        if not np.all(np.isfinite(pose)):
            raise GatewayError("every target must be finite")
        if not sweep.command_ok(pose):
            raise GatewayError("a target is outside the joint limits: [%s]"
                               % ", ".join("%+.3f" % v for v in pose), 422)
        if not sweep.within_limits(pose, margin=0.02):
            # The park pose sits on j2/j3's zero limit by design; commanding it is
            # fine, but a pose pressed against a limit is worth a line in the log.
            logging.info("a target is within 0.02 rad of a limit: [%s]",
                         ", ".join("%+.3f" % v for v in pose))
        targets.append(pose)

    current = dump_pose()
    if not isinstance(current.get("q"), list) or len(current["q"]) < 6:
        raise GatewayError("the edge's pose has no q", 502)
    q_from = np.asarray([float(v) for v in current["q"]], dtype=float)
    if q_from.size < 7:
        q_from = np.append(q_from, 0.0)
    # A torque-off joint can sag a few mrad past its limit at park (j2 rests just
    # below 0). Command the clamped start so every waypoint stays in the envelope;
    # the edge's align leg ramps from the measured pose to it. Only a small sag is
    # clamped -- a large excursion is a fault symptom, and validate must refuse it
    # rather than silently ramp the arm back from an abnormal pose. The task path
    # clamps its start the same way (plan_to_target).
    lower, upper = rebot_ik.LIMITS[:, 0], rebot_ik.LIMITS[:, 1]
    excursion = float(np.max(np.maximum(lower - q_from[:6], q_from[:6] - upper)))
    if 0.0 < excursion <= 0.02:
        logging.info("start pose sagged %.1f mrad past a limit: clamped to the envelope",
                     1000.0 * excursion)
        q_from[:6] = np.clip(q_from[:6], lower, upper)
    gripper = float(body["gripper"]) if "gripper" in body else float(q_from[6])

    if pg_mirror() is not None:
        # PG mode: 1 SQL call computes + persists + returns trajectory inline,
        # honoring requested_id (fixes coverage C5) and enforcing CAN bus health.
        opts = {"kp_spec": str(body.get("kp") or KP), "gripper": gripper,
                "hold": max(0.0, min(30.0, float(body.get("hold") or 0.0)))}
        if body.get("seconds") is not None:
            opts["seconds"] = body["seconds"]
        pose_arg = {"ids": current["ids"], "q": [float(v) for v in q_from]}
        tgt_arg = [[float(v) for v in t] for t in targets]
        try:
            res = pg_mirror().store.move_one(
                PG_WORKSPACE, pose_arg, tgt_arg, opts, PG_ARM, plan_id=requested_id or None)
        except Exception as error:
            status_code = 503 if _is_db_outage(error) else 422
            msg = str(error) if status_code == 503 else _clean_plan_error(error)
            raise GatewayError(msg, status_code) from error
        move_id = res["plan_id"]
        summary = res["summary"]
        trajectory = res["payload"]
        seconds = summary.get("leg_seconds") or [summary["seconds"]]
        hold = summary["hold"]
        applied = summary["sag_mrad"]
        location = "pg:evidence.plan/%s" % move_id
        if body.get("dry_run"):
            return {"ok": True, "id": move_id, "dry_run": True, "path": location,
                    "bytes": 0, "poses": summary["poses"],
                    "seconds": [round(float(v), 3) for v in seconds], "hold": hold,
                    "waypoints": len(trajectory["waypoints"]),
                    "duration_s": trajectory.get("duration_s")}
        _check_edge_can_up()
        query = urllib.parse.urlencode({"kp": str(body.get("kp") or KP),
                                        "kd": str(body.get("kd") or KD)})
        total = sum(seconds) + hold * len(targets)
        status, payload = edge_request("POST", "/play?" + query, body=trajectory,
                                       timeout=max(PLAY_TIMEOUT, 4.0 * total))
        if status != 200:
            save_telemetry(move_id, payload.get("telemetry"))
            logging.warning("edge aborted move %s: %s", move_id, payload.get("error"))
            raise GatewayError(payload.get("error", "the edge refused the move"), 502)
        logging.info("moved (substrate) through %d pose(s), %.1f s, sag %s mrad",
                     len(targets), sum(seconds), applied)
        save_telemetry(move_id, payload.get("telemetry"))
        answer = {"ok": True, "id": move_id, "seconds": round(sum(seconds), 2),
                  "hold": hold, "poses": summary["poses"], "sag_mrad": applied,
                  "pose": dump_pose()}
        if payload.get("telemetry") is not None:
            answer["telemetry"] = payload["telemetry"]
        return answer

    # Startup peel, shared with plan_to_target's unpark: the parked arm rests j4's
    # hinge on the j2 casing, and a wrist-driving first leg stalls motor 4 against
    # that contact. Always prepend the elbow lift when starting from rest so the arm
    # breaks contact before any such leg -- every /move from rest peels, exactly as
    # the task planner does. A caller already off the stops gets no extra leg.
    lift = sweep.unpark_pose(q_from[:6])
    unparked = not np.allclose(lift, q_from[:6], atol=1e-9)
    if unparked:
        targets.insert(0, lift)

    # Every leg, not just the first: a chain is only as safe as its worst
    # interpolation, and the segments between poses are new ground. It is checked
    # on the *targets*, because that is where the arm will actually be: the
    # gravity compensation below only raises the commands to get it there.
    chain = [q_from[:6]] + targets
    for index, (start, end) in enumerate(zip(chain, chain[1:]), start=1):
        if not sweep.path_safe(start, end):
            raise GatewayError(
                "leg %d of the move dips within a link radius of the worktop; move the arm "
                "clear first" % index, 422)

    _check_edge_can_up()

    # The controller has no integral term, so a joint under load rests tau_g/kp
    # away from its command. Command the offset so the arm *holds* the poses the
    # table was validated at -- it is the geometry that matters, not the number
    # in the file, and a 6 deg set-down is 60 mm at the tool.
    kp_spec = str(body.get("kp") or KP)
    kp = sweep.kp_vector(kp_spec)
    calib_dir = str(CALIB_DIR)
    commands = []
    applied = []
    for index, target in enumerate(targets):
        # The learned residual term (§7.3b), when a validated map exists for the
        # active rig and these gains; zeros otherwise. aim() clips the total.
        extra = sweep.active_sag_extra(target, kp_spec, calib_dir)
        command = sweep.aim(target, kp, extra_sag=extra)
        clipped = np.clip(command, rebot_ik.LIMITS[:, 0], rebot_ik.LIMITS[:, 1])
        if not np.allclose(clipped, command, atol=1e-9):
            logging.warning("pose %d is at a joint limit: %.0f mrad of sag cannot be "
                            "compensated", index + 1,
                            1000.0 * float(np.max(np.abs(command - clipped))))
        commands.append(clipped)
        applied.append(round(1000.0 * float(np.max(np.abs(clipped - target))), 1))

    chain = [q_from[:6]] + commands
    wanted = [sweep.seconds_for(start, end) for start, end in zip(chain, chain[1:])]
    given = body.get("seconds")
    if unparked and isinstance(given, (list, tuple)):
        # The caller's per-leg seconds describe its original targets; the peel leg
        # the gateway prepended takes the policy duration.
        given = [wanted[0]] + list(given)
    if given is None:
        seconds = list(wanted)
    elif isinstance(given, (list, tuple)):
        if len(given) != len(wanted):
            raise GatewayError("'seconds' must be one per leg (%d, got %d)"
                               % (len(wanted), len(given)))
        seconds = [max(value, float(given[index])) for index, value in enumerate(wanted)]
    else:
        seconds = [max(value, float(given)) for value in wanted]
    # A caller may ask for a slower leg, never a quicker one: the policy is the
    # floor, so even the error-path return to park cannot snap back.
    seconds = [max(sweep.MIN_SECONDS, min(sweep.MAX_SECONDS, value)) for value in seconds]
    # The board returns the arm to `q_from` when the file ends, so a hold at each
    # pose is the only window in which that pose physically exists -- the
    # calibration sweep picks its frames out of exactly those windows.
    hold = max(0.0, min(30.0, float(body.get("hold") or 0.0)))
    limits = [[float(lo), float(hi)] for lo, hi in rebot_ik.LIMITS] + [[-0.1, 5.0]]
    points = [np.append(pose, gripper) for pose in chain]
    try:
        if len(targets) == 1:
            trajectory = traj.joint_move(q_from, points[-1], seconds[0], limits=limits,
                                         hold_s=hold,
                                         label="calibration move to [%s]"
                                               % ", ".join("%+.2f" % v for v in targets[0]))
        else:
            trajectory = traj.joint_sequence(points, seconds, hold_s=hold, limits=limits,
                                             label="%d poses, one pass" % len(targets))
    except ValueError as error:
        raise GatewayError(str(error), 422) from error

    # Persist the trajectory beside the telemetry it is about to produce, exactly
    # as /plan persists a plan. The oracle reads the hold windows out of this
    # record, so a move's holds are measurable the same way a plan's are (§5.2) --
    # and a dry run lets the caller read the REAL windows before the arm moves,
    # which is what schedules the coverage session's hold grabs (§7.4).
    raw = json.dumps(trajectory, separators=(",", ":"))
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    path = OUT_DIR / ("%s.json" % move_id)
    path.write_text(raw, encoding="utf-8")
    location, size = str(path), path.stat().st_size
    if body.get("dry_run"):
        return {"ok": True, "id": move_id, "dry_run": True, "path": location,
                "bytes": size, "poses": len(targets),
                "seconds": [round(float(value), 3) for value in seconds], "hold": hold,
                "waypoints": len(trajectory["waypoints"]),
                "duration_s": trajectory.get("duration_s")}

    query = urllib.parse.urlencode({
        "kp": str(body.get("kp") or KP),
        "kd": str(body.get("kd") or KD),
    })
    total = sum(seconds) + hold * len(targets)
    status, payload = edge_request("POST", "/play?" + query, body=trajectory,
                                   timeout=max(PLAY_TIMEOUT, 4.0 * total))
    if status != 200:
        # The edge attaches the playback log even on abort (§5.1): the abort
        # timestamp and the per-sample cmd/meas pairs are exactly the evidence
        # a fault needs. Persist it before raising, or the record dies with the
        # error and the fault becomes undiagnosable.
        save_telemetry(move_id, payload.get("telemetry"))
        logging.warning("edge aborted move %s: %s", move_id, payload.get("error"))
        raise GatewayError(payload.get("error", "the edge refused the move"), 502)

    # The arm is back at q_from now: that is the board's one-shot semantics, not
    # a failure. Whether the move *happened* is the sweep's question, and it
    # answers it from the poses recorded during the holds.
    logging.info("moved through %d pose(s), %.1f s of motion, held %.1f s each, "
                 "sag compensation %s mrad", len(targets), sum(seconds), hold, applied)
    telemetry = payload.get("telemetry")
    save_telemetry(move_id, telemetry)
    answer = {"ok": True, "id": move_id, "seconds": round(sum(seconds), 2), "hold": hold,
              "poses": len(targets), "sag_mrad": applied, "pose": dump_pose()}
    if telemetry is not None:
        answer["telemetry"] = telemetry
    return answer


def stop_playback():
    """Interrupt an in-progress edge playback (controlled ramp back to park)."""
    status, payload = edge_request("POST", "/stop", timeout=10)
    if status != 200:
        raise GatewayError(payload.get("error", "the edge refused /stop"), 502)
    return {"ok": True, **payload}


def execute_one(body):
    if not EXECUTE:
        raise GatewayError("execution is disabled on this host (REBOT_EXECUTE=1 to allow it)", 403)
    plan_id = str(body.get("id") or "")
    if not PLAN_ID.match(plan_id):
        raise GatewayError("'id' must be a plan id")
    mirror = pg_mirror()
    if mirror is not None:
        # PG mode: 1 SQL round trip (plan_fetch returns verified bytes + age check).
        try:
            row = mirror.store.plan_fetch(plan_id, MAX_AGE_S)
        except Exception as exc:  # noqa: BLE001
            raise GatewayError("plan store unavailable: %s" % exc, 503) from exc
        if row is None:
            raise GatewayError("no plan %s in the substrate" % plan_id, 404)
        if row["expired"]:
            raise GatewayError("plan %s is %.0f s old (limit %.0f s): plan again"
                               % (plan_id, row["age_s"], MAX_AGE_S), 409)
        trajectory = json.loads(row["bytes"])
    else:
        path = OUT_DIR / ("%s.json" % plan_id)
        if not path.is_file():
            raise GatewayError("no plan %s on disk" % plan_id, 404)
        trajectory = json.loads(path.read_text(encoding="utf-8"))
        age = time.time() - path.stat().st_mtime
        if age > MAX_AGE_S:
            raise GatewayError("plan %s is %.0f s old (limit %.0f s): plan again" % (plan_id, age, MAX_AGE_S),
                               409)
    query = urllib.parse.urlencode({
        "kp": str(body.get("kp") or KP),
        "kd": str(body.get("kd") or KD),
    })
    status, payload = edge_request("POST", "/play?" + query, body=trajectory, timeout=PLAY_TIMEOUT)
    if status != 200:
        # Same rule as /move: an aborted playback's log is evidence, not noise.
        save_telemetry(plan_id, payload.get("telemetry"))
        logging.warning("edge aborted plan %s: %s", plan_id, payload.get("error"))
        raise GatewayError(payload.get("error", "the edge refused the trajectory"), 502)

    stopped = bool(payload.get("stopped"))
    grasp_missed = bool(payload.get("grasp_missed"))
    aborted = stopped or grasp_missed
    logging.info("edge played %s: executed=%s stopped=%s grasp_missed=%s",
                 plan_id, payload.get("executed"), stopped, grasp_missed)
    # The full log as the edge sent it goes to disk for the oracle; the same
    # (already downsampled) block rides in the response next to executed/log.
    telemetry = payload.get("telemetry")
    save_telemetry(plan_id, telemetry)
    answer = {
        "ok": not aborted,
        "id": plan_id,
        "executed": False if aborted else bool(payload.get("executed", True)),
        "stopped": stopped,
        "grasp_missed": grasp_missed,
        "log": str(payload.get("output", ""))[-4000:],
    }
    if aborted:
        answer["error"] = str(
            payload.get("error")
            or payload.get("note")
            or ("grasp missed (motor-7 proprioception)" if grasp_missed else "playback stopped early via /stop")
        )
    if telemetry is not None:
        answer["telemetry"] = telemetry
    return answer


class Handler(BaseHTTPRequestHandler):
    server_version = "rebot-arm-gateway/1"

    def log_message(self, format, *args):  # noqa: A002 - stdlib signature
        logging.info("%s %s", self.address_string(), format % args)

    def _authorised(self):
        if not TOKEN:
            return True
        # Constant-time compare: a timing side channel on the token is a real
        # risk for a server that can move the arm.
        return hmac.compare_digest(self.headers.get("X-Rebot-Token", ""), TOKEN)

    def _body(self):
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0:
            return {}
        if length > 1_000_000:
            raise GatewayError("body too large", 413)
        try:
            return json.loads(self.rfile.read(length).decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise GatewayError("body is not JSON: %s" % error) from error

    def _send(self, status, payload):
        blob = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(blob)))
        self.end_headers()
        self.wfile.write(blob)

    def do_GET(self):  # noqa: N802 - stdlib signature
        try:
            if self.path == "/health":
                edge = {"url": EDGE_URL, "ok": False}
                try:
                    status, payload = edge_request("GET", "/health", timeout=3)
                    edge["ok"] = status == 200
                    for key in ("version", "can_up", "allow_execute", "playing"):
                        edge[key] = payload.get(key)
                except GatewayError as error:
                    edge["error"] = str(error)
                mirror = pg_mirror()
                if mirror is not None:
                    try:
                        plans = mirror.store.count_plans()
                    except Exception:  # noqa: BLE001
                        plans = -1
                    stores = {"out": "pg:evidence.plan", "telemetry": "pg:evidence.telemetry"}
                else:
                    plans = len(list(OUT_DIR.glob("*.json"))) if OUT_DIR.is_dir() else 0
                    stores = {"out": str(OUT_DIR), "telemetry": str(TELEMETRY_DIR)}
                self._send(200, {
                    "ok": True,
                    "execute": EXECUTE,
                    "edge": edge,
                    "out": stores["out"],
                    "telemetry": stores["telemetry"],
                    "plans": plans,
                })
            elif self.path == "/pose":
                self._send(200, {"ok": True, "pose": dump_pose()})
            elif self.path.startswith("/telemetry/"):
                # GET is open on the other routes, but a playback log carries
                # the whole motion record: the token is checked here explicitly.
                if not self._authorised():
                    raise GatewayError("missing or wrong X-Rebot-Token", 401)
                entry_id = self.path[len("/telemetry/"):]
                if not PLAN_ID.match(entry_id):
                    raise GatewayError("not a plan or move id", 404)
                self._send(200, {"ok": True, "id": entry_id,
                                 "telemetry": read_telemetry(entry_id)})
            else:
                self._send(404, {"ok": False, "error": "no such route"})
        except GatewayError as error:
            self._send(error.status, error.payload())

    def do_POST(self):  # noqa: N802 - stdlib signature
        try:
            if not self._authorised():
                raise GatewayError("missing or wrong X-Rebot-Token", 401)
            if self.path == "/plan":
                self._send(200, plan_targets(self._body()))
            elif self.path == "/plan-sequence":
                raise GatewayError(
                    "/plan-sequence is deprecated; POST /plan with targets and gripper", 410)
            elif self.path == "/execute":
                self._send(200, execute_one(self._body()))
            elif self.path == "/stop":
                self._send(200, stop_playback())
            elif self.path == "/move":
                self._send(200, move_one(self._body()))
            elif self.path == "/fk":
                self._send(200, fk_one(self._body()))
            else:
                self._send(404, {"ok": False, "error": "no such route"})
        except GatewayError as error:
            logging.warning("%s -> %s: %s", self.path, error.status, error)
            self._send(error.status, error.payload())
        except Exception as error:  # noqa: BLE001 - never kill the server on one request
            logging.exception("unhandled error on %s", self.path)
            self._send(500, {"ok": False, "error": "%s: %s" % (type(error).__name__, error)})


def main():
    port = int(os.environ.get("REBOT_PLANNER_PORT", "8000"))
    if pg_mirror() is None:
        OUT_DIR.mkdir(parents=True, exist_ok=True)
    logging.info("arm gateway on :%d, edge=%s, execute=%s, edge_token=%s, store=%s",
                 port, EDGE_URL, "on" if EXECUTE else "off (REBOT_EXECUTE=1 to enable)",
                 "set" if EDGE_TOKEN else "none",
                 "substrate" if PG_DSN else "work/ (file mode)")
    ThreadingHTTPServer(("0.0.0.0", port), Handler).serve_forever()


if __name__ == "__main__":
    main()
