#!/usr/bin/env python3
"""
Q-FLOW :: ROLE 1 :: LIVE TRAFFIC TELEMETRY BRIDGE
===============================================================================
Pulls real traffic state from a public source and republishes it in the JSON
contract that MDPr1.py (and the standalone qflow_arduino_r4.ino firmware)
already consume on UDP :5005:

    {"intersection_id": "LONDON_A406", "timestamp_ms": 1764700000000,
     "queue_depth_cm": {"N": 183.0, "S": 199.2, "E": 66.2, "W": 300.0},
     "approach_speed_mps": {"N": 8.0, "S": 6.4, "E": 9.1, "W": 8.0}}

PROVIDERS
  tfl      Transport for London Unified API.  No API key, no registration.
           Returns the live congestion severity of a road corridor, which is
           converted to the (speed, queue distance) pair with the same
           free-flow 9.5 m/s -> crawl 0.3 m/s model MDPr1.py's own simulator
           uses, so live data and simulated data stay on one scale.
  tomtom   TomTom Flow Segment Data.  Needs TOMTOM_API_KEY in the environment.
           Returns the real currentSpeed / freeFlowSpeed of the road segment
           nearest each lat,lon point - true per-approach speeds.
  file     A JSON document already in the contract above, i.e. recorded or
           replayed real telemetry.

USAGE
  # what the live source says right now, printed, nothing sent
  python traffic_live.py --provider tfl --roads A406,A205,A40,A13 --print

  # stream it into a running engine (and through it, to the Arduino)
  python traffic_live.py --provider tfl --roads A406,A205,A40,A13 \
      --emit 127.0.0.1:5005 --cycles 0

  # true per-segment speeds
  TOMTOM_API_KEY=xxxx python traffic_live.py --provider tomtom \
      --points "51.5074,-0.1278;51.5100,-0.1100;51.5000,-0.1200;51.5200,-0.1000"

  # replay a recording
  python traffic_live.py --provider file --file recording.json --emit 127.0.0.1:5005

Only the standard library is used, so this runs on the Pi/Jetson image without
extra wheels.  The four approaches are N, S, E, W in the order the sources are
given on the command line.
===============================================================================
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import time
import urllib.error
import urllib.request
from typing import Any, Dict, List, Sequence, Tuple

__version__ = "1.0.0"

LEGS: Tuple[str, ...] = ("N", "S", "E", "W")

# Same operating envelope as SensorTelemetrySimulator in MDPr1.py: an empty
# approach reads 300 cm, a saturated one 45 cm, free flow 9.5 m/s, crawl 0.3.
FREE_FLOW_MPS = 9.5
CRAWL_MPS = 0.3
EMPTY_CM = 300.0
SATURATED_CM = 45.0

# TfL statusSeverity 1 (closed) .. 10 (no exceptional delays) -> speed factor.
TFL_SPEED_FACTOR: Dict[int, float] = {
    10: 1.00,
    9: 0.85,
    8: 0.72,
    7: 0.60,
    6: 0.50,
    5: 0.42,
    4: 0.35,
    3: 0.28,
    2: 0.20,
    1: 0.12,
}

# The Roads API returns statusSeverity as a NAME on some corridors ("Good",
# "Serious") and as a 1..10 integer on others, so both forms are accepted.
TFL_SEVERITY_FACTOR: Dict[str, float] = {
    "good": 1.00,
    "moderate": 0.62,
    "serious": 0.38,
    "severe": 0.25,
    "closed": 0.12,
}

TFL_STATUS_URL = "https://api.tfl.gov.uk/Road/{road}/Status"
TOMTOM_FLOW_URL = (
    "https://api.tomtom.com/traffic/services/4/flowSegmentData/absolute/10/json"
    "?key={key}&point={lat},{lon}"
)


# ---------------------------------------------------------------------------
# Derived quantities
# ---------------------------------------------------------------------------

def distance_for_speed(speed_mps: float) -> float:
    """Invert the project's speed <-> queue model.

    wave = 1 at a standstill, 0 at free flow; distance runs 300 cm (empty)
    down to 45 cm (saturated), which is the same curve the simulator emits and
    the same one the firmware converts back with floor((300 - d) / 45).
    """

    speed = max(CRAWL_MPS, min(FREE_FLOW_MPS, float(speed_mps)))
    wave = (FREE_FLOW_MPS - speed) / (FREE_FLOW_MPS - CRAWL_MPS)
    wave = max(0.0, min(1.0, wave))
    return round(EMPTY_CM - (EMPTY_CM - SATURATED_CM) * wave, 1)


def build_frame(
    intersection_id: str,
    speeds_mps: Sequence[float],
) -> Dict[str, Any]:
    """Assemble the contract payload from four approach speeds."""

    speeds = [max(CRAWL_MPS, min(FREE_FLOW_MPS, float(v))) for v in speeds_mps]
    return {
        "intersection_id": intersection_id,
        "timestamp_ms": int(time.time() * 1000),
        "queue_depth_cm": {
            leg: distance_for_speed(v) for leg, v in zip(LEGS, speeds)
        },
        "approach_speed_mps": {
            leg: round(v, 2) for leg, v in zip(LEGS, speeds)
        },
    }


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------

def http_json(url: str, timeout: float = 15.0) -> Any:
    request = urllib.request.Request(
        url, headers={"User-Agent": f"qflow-traffic-live/{__version__}"}
    )
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return json.loads(response.read().decode("utf-8"))


# ---------------------------------------------------------------------------
# Providers
# ---------------------------------------------------------------------------

def severity_factor(raw: Any) -> Tuple[float, str]:
    """Map a TfL statusSeverity (name or 1..10 integer) to a speed factor."""

    if isinstance(raw, bool):
        return 1.0, "unknown"
    if isinstance(raw, (int, float)):
        level = max(1, min(10, int(raw)))
        return TFL_SPEED_FACTOR.get(level, 1.0), str(level)

    text = str(raw if raw is not None else "").strip().lower()
    if text in TFL_SEVERITY_FACTOR:
        return TFL_SEVERITY_FACTOR[text], text
    if text.isdigit():
        level = max(1, min(10, int(text)))
        return TFL_SPEED_FACTOR.get(level, 1.0), text
    return 1.0, text or "unknown"


def fetch_tfl(roads: Sequence[str]) -> Dict[str, Any]:
    """Live TfL corridor severity -> contract frame.

    Each road id supplies one approach.  A road that cannot be reached keeps
    the previous free-flow assumption instead of poisoning the frame, and the
    failure is reported on stderr.
    """

    speeds: List[float] = []
    notes: List[str] = []
    for index, road in enumerate(roads):
        leg = LEGS[index % len(LEGS)]
        try:
            payload = http_json(TFL_STATUS_URL.format(road=road))
        except (urllib.error.URLError, TimeoutError, json.JSONDecodeError) as exc:
            notes.append(f"{leg}:{road} unreachable ({exc}) -> free flow")
            speeds.append(FREE_FLOW_MPS)
            continue

        if not isinstance(payload, list) or not payload:
            notes.append(f"{leg}:{road} empty response -> free flow")
            speeds.append(FREE_FLOW_MPS)
            continue

        entry = payload[0] if isinstance(payload[0], dict) else {}
        factor, severity_label = severity_factor(entry.get("statusSeverity"))
        speed = FREE_FLOW_MPS * factor
        speeds.append(speed)
        notes.append(
            f"{leg}:{road} severity={severity_label} "
            f"({entry.get('statusSeverityDescription', 'unknown')}) "
            f"factor={factor:.2f} -> {speed:.2f} m/s"
        )

    for note in notes:
        print(f"[TFL ] {note}", file=sys.stderr)

    return build_frame("LONDON_" + "_".join(r.upper() for r in roads), speeds)


def parse_points(raw: str) -> List[Tuple[float, float]]:
    points: List[Tuple[float, float]] = []
    for chunk in raw.split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        try:
            lat_s, lon_s = chunk.split(",")
            points.append((float(lat_s), float(lon_s)))
        except ValueError as exc:
            raise SystemExit(f"bad --points entry {chunk!r}: {exc}") from exc
    if not points:
        raise SystemExit("--points needs at least one lat,lon")
    return points


def fetch_tomtom(points: Sequence[Tuple[float, float]], key: str) -> Dict[str, Any]:
    """Real per-segment currentSpeed from TomTom Flow Segment Data."""

    speeds: List[float] = []
    for index, (lat, lon) in enumerate(points):
        leg = LEGS[index % len(LEGS)]
        url = TOMTOM_FLOW_URL.format(key=key, lat=lat, lon=lon)
        try:
            payload = http_json(url)
            segment = payload.get("flowSegmentData", {}) if isinstance(payload, dict) else {}
            current = float(segment.get("currentSpeed", FREE_FLOW_MPS * 3.6))
        except (urllib.error.URLError, TimeoutError, json.JSONDecodeError, TypeError, ValueError) as exc:
            print(f"[TT  ] {leg} {lat},{lon} unreachable ({exc}) -> free flow", file=sys.stderr)
            speeds.append(FREE_FLOW_MPS)
            continue

        speed = max(CRAWL_MPS, min(FREE_FLOW_MPS, current / 3.6))  # km/h -> m/s
        speeds.append(speed)
        print(
            f"[TT  ] {leg} {lat},{lon} current={current:.1f} km/h "
            f"freeFlow={segment.get('freeFlowSpeed', 'n/a')} km/h -> {speed:.2f} m/s",
            file=sys.stderr,
        )

    return build_frame("TOMTOM_LIVE", speeds)


def load_file(path: str) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as handle:
        frame = json.load(handle)

    missing = [key for key in ("queue_depth_cm", "approach_speed_mps") if key not in frame]
    if missing:
        raise SystemExit(f"{path} is not in the telemetry contract (missing {missing})")

    for key in ("queue_depth_cm", "approach_speed_mps"):
        legs = frame[key]
        if not isinstance(legs, dict) or sorted(legs) != sorted(LEGS):
            raise SystemExit(f"{path}: {key} must have exactly the legs {LEGS}")

    frame.setdefault("intersection_id", "FILE_REPLAY")
    frame["timestamp_ms"] = int(time.time() * 1000)
    return frame


LEG_NAMES: Dict[str, str] = {"N": "north", "S": "south", "E": "east", "W": "west"}


def flatten_for_firmware(frame: Dict[str, Any]) -> Dict[str, Any]:
    """Convert the nested engine contract to the flat JSON the .ino parses.

    qflow_arduino_r4.ino looks for top-level ``north_cm`` / ``v_north`` keys
    (the firmware mirror it already understands), not for nested objects, so a
    frame aimed straight at the board must be flattened first.
    """

    flat: Dict[str, Any] = {"intersection_id": frame.get("intersection_id", "")}
    for leg, name in LEG_NAMES.items():
        cm = frame["queue_depth_cm"].get(leg)
        speed = frame["approach_speed_mps"].get(leg)
        if cm is not None:
            flat[f"{name}_cm"] = cm
        if speed is not None:
            flat[f"v_{name}"] = speed
    return flat


# ---------------------------------------------------------------------------
# Egress
# ---------------------------------------------------------------------------

def emit_udp(frame: Dict[str, Any], target: str) -> None:
    host, _, port = target.rpartition(":")
    if not host:
        raise SystemExit(f"--emit wants host:port, got {target!r}")
    payload = json.dumps(frame, separators=(",", ":")).encode("utf-8")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.sendto(payload, (host, int(port)))


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Publish real traffic data in the Q-FLOW telemetry contract "
            "(UDP :5005 by default on the receiving side)."
        ),
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--provider", choices=("tfl", "tomtom", "file"), default="tfl",
                        help="where the real data comes from")
    parser.add_argument("--roads", default="A406,A205,A40,A13",
                        help="comma-separated road ids, one per approach N,S,E,W (tfl)")
    parser.add_argument("--points", default="",
                        help="semicolon-separated lat,lon points, one per approach (tomtom)")
    parser.add_argument("--file", default="", help="recorded telemetry JSON (file)")
    parser.add_argument("--emit", default="", help="host:port to publish to; empty = print only")
    parser.add_argument("--cycles", type=int, default=1,
                        help="number of frames to publish (0 = until Ctrl+C)")
    parser.add_argument("--interval", type=float, default=5.0,
                        help="seconds between frames")
    parser.add_argument("--print", action="store_true", help="print every frame to stdout")
    parser.add_argument("--flat", action="store_true",
                        help="emit the flat north_cm/v_north schema the .ino firmware parses "
                             "instead of the nested engine contract")
    parser.add_argument("--version", action="version", version=f"traffic_live.py {__version__}")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)

    if args.provider == "tfl":
        roads = [r.strip() for r in args.roads.split(",") if r.strip()]
        if len(roads) < 4:
            print("[WARN] fewer than four roads given; the missing approaches repeat "
                  "the first ones", file=sys.stderr)
            while len(roads) < 4:
                roads.append(roads[len(roads) % max(1, len(roads))])
    elif args.provider == "tomtom":
        key = os.environ.get("TOMTOM_API_KEY", "").strip()
        if not key:
            raise SystemExit("provider tomtom needs TOMTOM_API_KEY in the environment")
        points = parse_points(args.points or "51.5074,-0.1278")
    elif args.provider == "file":
        if not args.file:
            raise SystemExit("provider file needs --file")

    limit = 0 if args.cycles <= 0 else int(args.cycles)
    published = 0
    try:
        while True:
            if args.provider == "tfl":
                frame = fetch_tfl(roads)
            elif args.provider == "tomtom":
                frame = fetch_tomtom(points, key)
            else:
                frame = load_file(args.file)

            outbound = flatten_for_firmware(frame) if args.flat else frame

            if args.print or not args.emit:
                print(json.dumps(outbound, indent=2))
            if args.emit:
                emit_udp(outbound, args.emit)
                print(
                    f"[EMIT] frame {published + 1} -> {args.emit} "
                    f"{json.dumps(frame['queue_depth_cm'], separators=(',', ':'))}",
                    file=sys.stderr,
                )

            published += 1
            if limit and published >= limit:
                break
            time.sleep(max(0.0, float(args.interval)))
    except KeyboardInterrupt:
        print("\n[RUN] interrupted by user", file=sys.stderr)

    print(f"[RUN] published {published} frame(s)", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
