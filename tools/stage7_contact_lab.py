#!/usr/bin/env python3
"""Phase 8C Stage 7 Closed-Loop MuJoCo Contact Lab CLI.

Runs the unmodified compiled Stage 7 C++ controller (`umbratek-server`) coupled directly to
`umbratek-code`'s calibrated `s8c-real-arm-v1` MuJoCo rigid-body physics twin.

Usage (inside WSL2 with the MuJoCo brain venv):
    python tools/stage7_contact_lab.py --export-scenes
    python tools/stage7_contact_lab.py --benchmark all --render-dir /tmp/p8c-renders --out-json /tmp/p8c.json
    python tools/stage7_contact_lab.py --benchmark peg --render-dir /tmp/p8c-renders
    python tools/stage7_contact_lab.py --serve --scene peg_in_hole --host 127.0.0.145 --rpc-port 30098
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from brain.twin import contact_lab  # noqa: E402
from brain.twin.adra_plant import (  # noqa: E402
    DEFAULT_BUILD_DIR,
    STAGE7_DEFAULT_K_COUL,
    MujocoAdraPlant,
    Stage7ControllerHarness,
)


def _scene_for_name(name: str):
    if name == "peg_in_hole":
        return contact_lab.build_peg_in_hole_scene(), contact_lab.Q_PEG_START_DEG, [0.0, 0.0, 108.0, 0.0, 0.0, 0.0]
    if name == "pen_leaf_spring":
        return contact_lab.build_pen_leaf_spring_scene(), contact_lab.Q_PEN_START_DEG, [0.0, 0.0, 189.0, 0.0, 0.0, 0.0]
    if name == "chess_placement":
        return contact_lab.build_chess_placement_scene(), contact_lab.Q_CHESS_START_DEG, [0.0, 0.0, 84.0, 0.0, 0.0, 0.0]
    raise ValueError(f"Unknown scene {name!r}; expected peg_in_hole, pen_leaf_spring or chess_placement.")


def serve_live(args):
    """Run a live closed-loop C++ Stage 7 + MuJoCo `s8c-real-arm-v1` controller server for `scripts/jog_server.py`."""
    scene, q_deg, tcp_off = _scene_for_name(args.scene)
    step_dt = args.period_ns / 1e9
    substeps = max(2, int(round(step_dt / 0.00125)))
    plant = MujocoAdraPlant(scene, init_q=np.radians(q_deg), step_dt=step_dt, substeps=substeps, include_cogging=True)
    stop_flag = [False]

    def _on_sig(_signum, _frame):
        stop_flag[0] = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    try:
        with Stage7ControllerHarness(
            plant,
            server_dir=args.server_dir,
            build_dir=args.build_dir,
            period_ns=args.period_ns,
            bind_address=args.host,
            allowed_peers=[f"{args.host}/32", "127.0.0.1/32"],
            command_port=args.cmd_port,
            status_10hz_port=args.status_10hz_port,
            status_100hz_port=args.status_100hz_port,
            config_10hz_port=args.config_10hz_port,
            preload_sealed_payload=True,
            k_coul=STAGE7_DEFAULT_K_COUL,
            cogging_ff_scale=0.85,
            http_rpc_port=args.rpc_port,
        ) as h:
            h.set_tcp_offset_mm_rad(tcp_off)
            if args.auto_enable:
                assert h.set_motion_enable(True) == 0, "failed to arm Stage 7 controller"
                h.wait_armed_idle()
            # Release harness's own UTRC command socket so scripts/jog_server.py owns the primary slot.
            h.close_cmd_sock()
            info = {
                "ready": True,
                "scene": args.scene,
                "host": args.host,
                "tcp_bridge": h.tcp_ports,
                "native_rpc_url": h.http_bridge.url,
                "payload_path": str(h.payload_path) if h.payload_path else "",
                "payload_sha256": h.payload_sha256 or "",
                "jog_server_cmd": (
                    f"python3 scripts/jog_server.py {args.host} --port 8880 --brain off "
                    f"--native-rpc {h.http_bridge.url}"
                ),
            }
            if args.ready_file:
                Path(args.ready_file).write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
            print(json.dumps(info), flush=True)
            while not stop_flag[0]:
                h.status()
                time.sleep(0.1)
    finally:
        plant.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description="Phase 8C Closed-Loop C++ Stage 7 + MuJoCo Contact Lab")
    parser.add_argument("--server-dir", default=None, help="Read-only umbratek-server checkout (or UMBRATEK_SERVER_DIR)")
    parser.add_argument("--build-dir", default=DEFAULT_BUILD_DIR, help="Out-of-tree C++ build cache directory")
    parser.add_argument("--export-scenes", action="store_true", help="Write brain/twin/scenes/contact_*.json")
    parser.add_argument("--benchmark", choices=("all", "payload", "peg", "pen", "chess", "recovery"), default=None)
    parser.add_argument("--quad-4hold", action="store_true", help="Use full 4-hold quad sweep for Payload ID")
    parser.add_argument("--render-dir", default=None, help="Directory for MuJoCo RGB contact renders")
    parser.add_argument("--out-json", default=None, help="Write benchmark JSON results and traces to this path")
    parser.add_argument("--make-visuals", default=None,
                        help="Compose phase8c-contact-scenes.png and phase8c-telemetry-plots.png from --out-json & --render-dir into this directory")
    parser.add_argument("--serve", action="store_true", help="Serve live C++ Stage 7 + MuJoCo plant for jog_server.py")
    parser.add_argument("--scene", choices=("peg_in_hole", "pen_leaf_spring", "chess_placement"), default="peg_in_hole")
    parser.add_argument("--host", default="127.0.0.145")
    parser.add_argument("--panel-port", type=int, default=8947)
    parser.add_argument("--cmd-port", type=int, default=502)
    parser.add_argument("--status-10hz-port", type=int, default=30001)
    parser.add_argument("--status-100hz-port", type=int, default=30002)
    parser.add_argument("--config-10hz-port", type=int, default=30003)
    parser.add_argument("--rpc-port", type=int, default=30098)
    parser.add_argument("--period-ns", type=int, default=5_000_000)
    parser.add_argument("--auto-enable", action="store_true", help="Arm motors before announcing readiness")
    parser.add_argument("--ready-file", default=None, help="Write JSON endpoint info when --serve is ready")
    args = parser.parse_args(argv)

    if args.export_scenes:
        written = contact_lab.export_contact_scene_jsons()
        print(json.dumps({"exported": written}, indent=2))
        if not args.benchmark and not args.serve:
            return 0

    if args.serve:
        serve_live(args)
        return 0

    if args.make_visuals and not args.benchmark:
        if not args.out_json or not args.render_dir:
            parser.error("--make-visuals without --benchmark requires --out-json and --render-dir.")
        from brain.twin import contact_plots
        out = contact_plots.generate_visuals_from_json(args.out_json, args.render_dir, args.make_visuals)
        print(json.dumps(out, indent=2))
        return 0

    if not args.benchmark:
        parser.error("Specify --export-scenes, --benchmark <name>, --make-visuals, or --serve.")

    kw = dict(server_dir=args.server_dir, build_dir=args.build_dir)
    if args.benchmark == "all":
        result = contact_lab.run_all_benchmarks(
            **kw, render_dir=args.render_dir, diagonal_2hold=not args.quad_4hold,
            bind_host=args.host, panel_port=args.panel_port,
        )
    elif args.benchmark == "payload":
        result = contact_lab.run_payload_id_benchmark(**kw, diagonal_2hold=not args.quad_4hold)
    elif args.benchmark == "peg":
        rp = os.path.join(args.render_dir, "contact_peg_in_hole.png") if args.render_dir else None
        result = contact_lab.run_peg_in_hole_benchmark(**kw, render_path=rp)
    elif args.benchmark == "pen":
        rp = os.path.join(args.render_dir, "contact_pen_leaf_spring.png") if args.render_dir else None
        result = contact_lab.run_pen_leaf_spring_benchmark(**kw, render_path=rp)
    elif args.benchmark == "chess":
        rp = os.path.join(args.render_dir, "contact_chess_placement.png") if args.render_dir else None
        result = contact_lab.run_chess_placement_benchmark(**kw, render_path=rp)
    else:
        result = contact_lab.run_obstacle_guard_and_phase8a_recovery(
            **kw, bind_host=args.host, panel_port=args.panel_port,
        )

    if args.out_json:
        Path(args.out_json).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out_json).write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")

    # Print concise summary (omitting raw trace arrays).
    def _strip_traces(obj):
        if isinstance(obj, dict):
            return {k: _strip_traces(v) for k, v in obj.items() if k != "trace"}
        if isinstance(obj, list):
            return [_strip_traces(v) for v in obj]
        return obj

    print(json.dumps(_strip_traces(result), indent=2))
    return 0 if result.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
