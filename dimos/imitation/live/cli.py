# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Typer CLI subcommands for Live Imitation (``dimos imitation live ...``)."""

from __future__ import annotations

import json
import os
from pathlib import Path
import select
import sys
from typing import Literal, cast

import typer

from dimos.imitation.live.episode import clean_run
from dimos.imitation.live.learner import LearnerConfig, LiveLearnerServer, train_offline
from dimos.imitation.live.module import LiveImitationControlSpec, LiveImitationStatus
from dimos.inference.wire import DEFAULT_LEARNER_PORT
from dimos.porcelain.dimos import Dimos
from dimos.training.online.device import probe_local_gpu

live_app = typer.Typer(
    help="Live Imitation: online human-in-the-loop diffusion policy learner, trainer, cleaner, and controls"
)


def _resolve_token(token: str | None) -> str:
    return token if token is not None else os.environ.get("LI_TOKEN", "")


@live_app.command()
def learner(
    run: Path = typer.Option(
        ..., "--run", help="Run directory for episodes, norm.json, and checkpoint.pt"
    ),
    host: str = typer.Option("127.0.0.1", "--host", help="Bind host (0.0.0.0 for LAN/remote GPU)"),
    port: int = typer.Option(DEFAULT_LEARNER_PORT, "--port", help="TCP port to listen on"),
    token: str | None = typer.Option(None, "--token", help="Auth token (defaults to $LI_TOKEN)"),
    autonorm: int = typer.Option(
        10, "--autonorm", min=1, help="Successful demos required before training starts"
    ),
    batch: int = typer.Option(512, "--batch", min=1, help="Optimizer batch size"),
    micro: int = typer.Option(
        64, "--micro", min=1, help="Microbatch size per forward/backward pass"
    ),
    updates: int = typer.Option(5, "--updates", min=1, help="Optimizer steps per training block"),
    candidates: int = typer.Option(
        8, "--candidates", min=1, help="DDIM candidate chunks sampled per inference"
    ),
    replay_weight: int = typer.Option(
        1, "--replay-weight", min=1, help="Sampling multiplier for hands-free replays"
    ),
    drq_pad: int = typer.Option(
        0, "--drq-pad", min=0, help="Optional DrQ random-shift pixel padding (0 = off)"
    ),
    include_policy: bool = typer.Option(
        False,
        "--include-policy",
        help="Train on un-intervened policy segments too (IWR/Sirius style, masking pre-takeover drift)",
    ),
    human_weight: int = typer.Option(
        4,
        "--human-weight",
        min=1,
        help="Human/replay upweighting multiplier relative to policy steps when --include-policy is set",
    ),
    policy_mask_s: float = typer.Option(
        1.5,
        "--policy-mask-s",
        min=0.0,
        help="Seconds masked out before each human takeover when --include-policy is set",
    ),
    save_every: float = typer.Option(
        300.0, "--save-every", min=1.0, help="Seconds between periodic checkpoints"
    ),
    precision: str = typer.Option(
        "auto", "--precision", help="AMP precision: auto, bf16, fp16, or fp32"
    ),
    compile_model: bool = typer.Option(False, "--compile", help="Enable torch.compile on CUDA"),
    frozen: bool = typer.Option(
        False, "--frozen", help="Serve inference only without background training"
    ),
    init_checkpoint: Path | None = typer.Option(
        None,
        "--init-checkpoint",
        help="Optional checkpoint.pt to initialize weights for live fine-tuning",
    ),
    device: str | None = typer.Option(
        None, "--device", help="Torch device override (e.g. cuda:0, cpu)"
    ),
    infer_device: str | None = typer.Option(
        None, "--infer-device", help="Dedicated inference device for multi-GPU split (e.g. cuda:0)"
    ),
    train_device: str | None = typer.Option(
        None, "--train-device", help="Dedicated training device for multi-GPU split (e.g. cuda:1)"
    ),
    backend: str = typer.Option(
        "live_diffusion",
        "--backend",
        help="Online backend name (live_diffusion, residual) or 'package.module:factory'",
    ),
    auto_probe: bool = typer.Option(
        False, "--auto-probe", help="Run empirical local GPU capability probe at startup"
    ),
    seed: int = typer.Option(0, "--seed", help="Random seed"),
    tls_cert: Path | None = typer.Option(
        None, "--tls-cert", help="Optional PEM certificate file to enable TLS on the learner socket"
    ),
    tls_key: Path | None = typer.Option(
        None, "--tls-key", help="Optional PEM private key file matching --tls-cert"
    ),
    allow_insecure_remote: bool = typer.Option(
        False,
        "--allow-insecure-remote",
        help="Allow sending LI_TOKEN over unencrypted non-loopback TCP (trusted private LAN only)",
    ),
) -> None:
    """Start the Live Imitation TCP learner server (online training, fine-tuning, or frozen rollout)."""
    cfg = LearnerConfig(
        run_dir=run,
        host=host,
        port=port,
        token=_resolve_token(token),
        backend=backend,
        autonorm=autonorm,
        batch=batch,
        micro=micro,
        updates=updates,
        candidates=candidates,
        replay_weight=replay_weight,
        drq_pad=drq_pad,
        include_policy=include_policy,
        human_weight=human_weight,
        policy_mask_s=policy_mask_s,
        save_every_s=save_every,
        precision=cast("Literal['auto', 'bf16', 'fp16', 'fp32']", precision),
        compile=compile_model,
        frozen=frozen,
        init_checkpoint=init_checkpoint,
        device=device,
        infer_device=infer_device,
        train_device=train_device,
        auto_probe=auto_probe,
        seed=seed,
        tls_cert=tls_cert,
        tls_key=tls_key,
        allow_insecure_remote=allow_insecure_remote,
    )
    server = LiveLearnerServer(cfg)
    typer.echo(
        f"Live Imitation learner listening on {cfg.host}:{server.bind()} (run={server.run_dir})"
    )
    server.serve()


@live_app.command()
def train(
    run: Path = typer.Option(
        ..., "--run", help="Run directory containing spec.json, norm.json, and episodes.jsonl"
    ),
    steps: int = typer.Option(5000, "--steps", min=1, help="Total optimizer updates to reach"),
    batch: int = typer.Option(512, "--batch", min=1, help="Optimizer batch size"),
    micro: int = typer.Option(128, "--micro", min=1, help="Microbatch size"),
    replay_weight: int = typer.Option(
        1, "--replay-weight", min=1, help="Sampling multiplier for hands-free replays"
    ),
    drq_pad: int = typer.Option(
        0, "--drq-pad", min=0, help="Optional DrQ random-shift pixel padding (0 = off)"
    ),
    include_policy: bool = typer.Option(
        False,
        "--include-policy",
        help="Train on un-intervened policy segments too (IWR/Sirius style, masking pre-takeover drift)",
    ),
    human_weight: int = typer.Option(
        4,
        "--human-weight",
        min=1,
        help="Human/replay upweighting multiplier relative to policy steps when --include-policy is set",
    ),
    policy_mask_s: float = typer.Option(
        1.5,
        "--policy-mask-s",
        min=0.0,
        help="Seconds masked out before each human takeover when --include-policy is set",
    ),
    log_every: int = typer.Option(100, "--log-every", min=1, help="Updates between progress logs"),
    save_every: int = typer.Option(1000, "--save-every", min=1, help="Updates between checkpoints"),
    precision: str = typer.Option(
        "auto", "--precision", help="AMP precision: auto, bf16, fp16, or fp32"
    ),
    compile_model: bool = typer.Option(False, "--compile", help="Enable torch.compile on CUDA"),
    init_checkpoint: Path | None = typer.Option(
        None, "--init-checkpoint", help="Optional pretrained checkpoint.pt to fine-tune from"
    ),
    device: str | None = typer.Option(
        None, "--device", help="Torch device override (e.g. cuda:0, cpu)"
    ),
    backend: str = typer.Option(
        "live_diffusion",
        "--backend",
        help="Online backend name (live_diffusion, residual) or 'package.module:factory'",
    ),
    seed: int = typer.Option(0, "--seed", help="Random seed"),
) -> None:
    """Train from scratch or fine-tune offline on a Live Imitation run directory, then free the GPU."""
    cfg = LearnerConfig(
        run_dir=run,
        backend=backend,
        batch=batch,
        micro=micro,
        replay_weight=replay_weight,
        drq_pad=drq_pad,
        include_policy=include_policy,
        human_weight=human_weight,
        policy_mask_s=policy_mask_s,
        precision=cast("Literal['auto', 'bf16', 'fp16', 'fp32']", precision),
        compile=compile_model,
        init_checkpoint=init_checkpoint,
        device=device,
        seed=seed,
    )
    stats = train_offline(cfg, steps=steps, log_every=log_every, save_every_steps=save_every)
    typer.echo(
        f"Saved {run.expanduser().resolve() / 'checkpoint.pt'} "
        f"(updates={stats['updates']}, loss={float(stats['loss']):.4f}, rows={stats['rows']})"
    )


@live_app.command()
def probe(
    json_output: bool = typer.Option(
        False, "--json", help="Emit machine-readable JSON for agents and dashboards"
    ),
    no_benchmark: bool = typer.Option(
        False, "--no-benchmark", help="Skip the 150 ms dummy infer/microbatch timing check"
    ),
) -> None:
    """Probe local GPU memory and 20 Hz latency to classify online-learning readiness."""
    res = probe_local_gpu(run_benchmark=not no_benchmark)
    if json_output:
        typer.echo(json.dumps(res.to_dict(), indent=2))
        return
    typer.echo(
        f"tier={res.tier}  device={res.device} ({res.device_name})  hardware={res.hardware}\n"
        f"mem={res.free_mem_gb:.1f}/{res.total_mem_gb:.1f} GB (unified={res.unified_memory})  "
        f"infer_ms={res.infer_ms}  micro_ms={res.micro_ms}\n"
        f"recommended: micro={res.recommended_micro}, precision={res.recommended_precision}\n"
        f"reason: {res.reason}"
    )


@live_app.command()
def clean(
    src: Path = typer.Option(
        ..., "--src", help="Raw Live Imitation run directory (never modified)"
    ),
    dst: Path = typer.Option(..., "--dst", help="Destination directory for cleaned dataset"),
    autonorm: int = typer.Option(
        10, "--autonorm", min=1, help="Number of demos used to recompute norm.json"
    ),
) -> None:
    """Trim motionless dead pauses, split segments cleanly, drop empty/failed episodes, and recompute norm.json."""
    summary = clean_run(src.expanduser().resolve(), dst.expanduser().resolve(), autonorm=autonorm)
    trimmed = summary.rows_in - summary.rows_out
    pct = 100.0 * trimmed / max(1, summary.rows_in)
    typer.echo(
        f"Cleaned {summary.episodes_in} -> {summary.episodes_out} episodes "
        f"(demos={summary.demos}, replays={summary.replays}, interventions={summary.interventions})\n"
        f"Rows: {summary.rows_in} -> {summary.rows_out} (trimmed {trimmed} dead-pause rows, {pct:.1f}%)"
    )


_SPECIAL_KEYS: dict[str, str] = {
    "space": " ",
    "enter": "\r",
    "return": "\r",
    "tab": "\t",
    "ctrl-v": "\x16",
}


def _resolve_pedal_key(name: str) -> str:
    low = name.strip().lower()
    if low in _SPECIAL_KEYS:
        return _SPECIAL_KEYS[low]
    if len(low) == 1:
        return low
    raise typer.BadParameter(
        f"unsupported --pedal-key {name!r}; use a single character or one of {sorted(_SPECIAL_KEYS)}"
    )


def _handle_pedal_tap(
    actor: LiveImitationControlSpec, st: LiveImitationStatus, *, start_human: bool | None = None
) -> None:
    """Single-pedal state transitions: start in READY, toggle POLICY <-> HUMAN during episodes."""
    phase = st["phase"]
    ready = st["learner_ready"]
    if phase == "READY":
        use_human = (not ready) if start_human is None else start_human
        actor.start_episode("human" if use_human else "policy")
    elif phase in ("POLICY", "PRIMING"):
        actor.takeover()
    elif phase == "HUMAN":
        actor.hand_back()
    elif phase == "REPLAY":
        actor.stop_episode()


def _dispatch_key(
    actor: LiveImitationControlSpec,
    key: str,
    pedal_char: str,
    st: LiveImitationStatus,
    *,
    start_human: bool | None = None,
) -> bool:
    """Execute one single-character control command; returns False when the operator detaches."""
    if key == pedal_char:
        _handle_pedal_tap(actor, st, start_human=start_human)
        return True
    low = key.lower()
    if low in ("q", "\x03", "\x1b"):
        return False
    if low in ("\r", "\n", "\t"):
        return True
    phase = st["phase"]
    if low == "2":
        if phase in ("HUMAN", "POLICY", "PRIMING", "REPLAY", "STOPPED"):
            actor.mark_failure()
    elif low == "3":
        if phase in ("HUMAN", "POLICY", "PRIMING", "STOPPED"):
            actor.mark_success()
    elif low == "x":
        if phase == "READY":
            actor.discard_last_saved()
    elif low == "h":
        actor.start_episode("human")
    elif low == "p":
        actor.start_episode("policy")
    elif low == "t":
        actor.takeover()
    elif low == "b":
        actor.hand_back()
    elif low == "s":
        actor.mark_success()
    elif low == "f":
        actor.mark_failure()
    elif low == "r":
        actor.replay_last()
    elif low == "g":
        actor.go_reset()
    elif low == "z":
        actor.save_reset_pose()
    elif low == "c":
        actor.connect_learner()
    else:
        typer.echo(f"Unmapped key {key!r} (pass --pedal-key to bind your foot pedal)")
    return True


def _format_status(st: LiveImitationStatus) -> str:
    loss_val = st["loss"]
    lat_val = st["latency_p50_ms"]
    loss_str = f"{loss_val:.4f}" if loss_val is not None else "-"
    lat_str = f"{lat_val:.1f}ms" if lat_val is not None else "-"
    return (
        f"[{st['phase']}] {st['message']} | obs={st['observations_ready']} "
        f"ep={st['learner_episodes']} ready={st['learner_ready']} "
        f"upd={st['updates']} loss={loss_str} lat={lat_str}"
    )


def _draw_wizard_header(canvas: object, step: int, width: int) -> None:
    import cv2

    labels = ("1. Setup: Start Pose & Cameras", "2. Teach & Rollout")
    seg_w = width // 2
    for step_idx, label in enumerate(labels, start=1):
        x0 = (step_idx - 1) * seg_w
        x1 = width if step_idx == 2 else step_idx * seg_w
        bg = (
            (45, 95, 110)
            if step_idx == step
            else ((32, 62, 38) if step_idx < step else (34, 34, 38))
        )
        fg = (
            (255, 255, 255)
            if step_idx == step
            else ((150, 235, 160) if step_idx < step else (140, 140, 145))
        )
        cv2.rectangle(canvas, (x0, 0), (x1 - 2, 36), bg, -1)  # type: ignore[call-overload]
        cv2.putText(
            canvas,  # type: ignore[call-overload]
            label,
            (x0 + 16, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            fg,
            2 if step_idx == step else 1,
            cv2.LINE_AA,
        )


def _gui_buttons(
    step: int,
    st: LiveImitationStatus,
    pedal_key: str,
    start_human: bool,
    show_overlay: bool = True,
) -> list[tuple[str, str, tuple[int, int, int]]]:
    """Return clickable ``(action_key, label, bgr_bg)`` pill buttons for the current state."""
    if step == 1:
        float_lbl = f"[{pedal_key}] Hold Pose" if st["floating"] else f"[{pedal_key}] Position Arm"
        float_bg = (45, 115, 70) if st["floating"] else (120, 85, 30)
        return [
            ("float", float_lbl, float_bg),
            ("c", "[c] Switch Cam", (65, 65, 78)),
            ("enter", "[Enter] Save & Continue", (38, 105, 52)),
            ("q", "[q] Quit", (60, 48, 48)),
        ]
    phase = st["phase"]
    if phase == "READY":
        mode_lbl = "HUMAN" if start_human else "POLICY"
        btns: list[tuple[str, str, tuple[int, int, int]]] = [
            ("pedal", f"[{pedal_key}] Start {mode_lbl}", (38, 105, 52)),
            ("toggle_mode", f"[m] Mode: {mode_lbl}", (72, 72, 92)),
            ("r", "[r] Replay", (110, 88, 32) if st["has_replay"] else (45, 45, 50)),
            ("g", "[g] Reset Pose", (65, 65, 78)),
            ("tab", "[Tab] Setup", (55, 55, 62)),
        ]
        if st["has_replay"]:
            ov_lbl = "[o] Overlay: ON" if show_overlay else "[o] Overlay: OFF"
            ov_bg = (75, 95, 45) if show_overlay else (55, 55, 62)
            btns.insert(3, ("toggle_overlay", ov_lbl, ov_bg))
        if st["learner_episodes"] > 0 or st["has_replay"]:
            saved_n = st["learner_episodes"]
            undo_lbl = f"[x] Discard Saved ({saved_n})" if saved_n > 0 else "[x] Discard Saved"
            btns.append(("x", undo_lbl, (45, 45, 130)))
        return btns
    if phase == "HUMAN":
        hand_bg = (110, 85, 30) if st["learner_ready"] else (55, 55, 62)
        return [
            ("b", f"[{pedal_key}] Hand to Policy", hand_bg),
            ("s", "[3] SUCCESS", (38, 115, 52)),
            ("f", "[2] DISCARD", (45, 45, 130)),
        ]
    if phase in ("POLICY", "PRIMING"):
        return [
            ("t", f"[{pedal_key}] Takeover (0-grav)", (125, 88, 30)),
            ("s", "[3] SUCCESS", (38, 115, 52)),
            ("f", "[2] DISCARD", (45, 45, 130)),
        ]
    if phase == "REPLAY":
        return [
            ("stop", f"[{pedal_key}] Stop Replay", (110, 85, 30)),
            ("f", "[2] DISCARD", (45, 45, 130)),
        ]
    if phase == "STOPPED":
        return [
            ("s", "[3] SUCCESS", (38, 115, 52)),
            ("f", "[2] DISCARD", (45, 45, 130)),
            ("g", "[g] Reset Pose", (65, 65, 78)),
        ]
    return [("f", "[2] Stop", (45, 45, 130))]


def _draw_buttons(
    canvas: object,
    buttons: list[tuple[str, str, tuple[int, int, int]]],
    y0: int,
    max_width: int = 820,
) -> list[tuple[int, int, int, int, str]]:
    """Draw clickable pill buttons (wrapping onto a second row if needed) and return hitboxes."""
    import cv2

    hitboxes: list[tuple[int, int, int, int, str]] = []
    cursor_x = 16
    cursor_y = y0
    btn_h = 34
    for action, label, bg in buttons:
        (tw, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.50, 1)
        bw = tw + 22
        if cursor_x > 16 and cursor_x + bw + 16 > max_width:
            cursor_x = 16
            cursor_y += btn_h + 8
        cv2.rectangle(canvas, (cursor_x, cursor_y), (cursor_x + bw, cursor_y + btn_h), bg, -1)  # type: ignore[call-overload]
        cv2.rectangle(
            canvas,  # type: ignore[call-overload]
            (cursor_x, cursor_y),
            (cursor_x + bw, cursor_y + btn_h),
            (150, 150, 160),
            1,
        )
        cv2.putText(
            canvas,  # type: ignore[call-overload]
            label,
            (cursor_x + 11, cursor_y + 23),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.50,
            (245, 245, 245),
            1,
            cv2.LINE_AA,
        )
        hitboxes.append((cursor_x, cursor_y, cursor_x + bw, cursor_y + btn_h, action))
        cursor_x += bw + 10
    return hitboxes


def _toggle_gui_setup_step(
    actor: LiveImitationControlSpec, step: int, st: LiveImitationStatus
) -> int:
    """Toggle GUI between Setup (1) and Teach (2); entering Setup is only allowed in READY."""
    if step == 1:
        if st["floating"]:
            actor.set_float_preview(False)
        return 2
    if st["phase"] == "READY":
        return 1
    return step


def _run_gui_control(
    actor: LiveImitationControlSpec, pedal_key: str, pedal_char: str, *, force_setup: bool = False
) -> None:
    """Minimal 2-step OpenCV GUI: (1) pedal-driven 0-grav setup, (2) clickable 1/2/3 live teaching."""
    import cv2
    import numpy as np

    win = "Live Imitation"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    clicked_actions: list[str] = []
    hitboxes: list[tuple[int, int, int, int, str]] = []

    def _on_mouse(event: int, mx: int, my: int, _flags: int, _param: object) -> None:
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        for x0, y0, x1, y1, action in hitboxes:
            if x0 <= mx <= x1 and y0 <= my <= y1:
                clicked_actions.append(action)
                return

    cv2.setMouseCallback(win, _on_mouse)
    phase_colors: dict[str, tuple[int, int, int]] = {
        "POLICY": (80, 230, 80),
        "PRIMING": (80, 230, 180),
        "HUMAN": (60, 190, 255),
        "REPLAY": (255, 210, 80),
        "STOPPED": (90, 120, 255),
        "MOVING": (220, 180, 255),
        "READY": (210, 210, 210),
    }

    init_st = actor.get_status()
    cams = init_st["cameras"] or ["external"]
    cam_idx = 0
    step = 1 if (force_setup or not init_st["has_reset_pose"]) else 2
    start_human = not init_st["learner_ready"]
    show_overlay = True
    prev_ready = init_st["learner_ready"]
    last_err = ""

    try:
        while True:
            st = actor.get_status()
            if st["learner_ready"] and not prev_ready:
                start_human = False
            prev_ready = st["learner_ready"]

            if step == 1:
                jpg = actor.get_setup_preview_jpeg(cams[cam_idx], 384)
            else:
                jpg = actor.get_preview_jpeg(384, overlay=show_overlay)

            if jpg:
                decoded = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                img = decoded if decoded is not None else np.zeros((384, 768, 3), dtype=np.uint8)
            else:
                img = np.zeros((384, 768, 3), dtype=np.uint8)

            header_h = 38
            hud_h = 178
            height, width = img.shape[:2]
            total_w = max(width, 860)
            canvas = np.full((header_h + height + hud_h, total_w, 3), 24, dtype=np.uint8)
            _draw_wizard_header(canvas, step, total_w)
            x_off = (total_w - width) // 2
            canvas[header_h : header_h + height, x_off : x_off + width] = img
            base_y = header_h + height

            lines: list[tuple[str, tuple[int, int, int], float]] = []
            if step == 1:
                if st["floating"]:
                    lead = (
                        f"0-Grav active: move arm to start pose, then press '{pedal_key}' to hold"
                    )
                    lead_col = (60, 190, 255)
                else:
                    lead = f"Arm holding: press '{pedal_key}' to reposition, or [Enter] to continue"
                    lead_col = (120, 235, 140)
                lines = [
                    (lead, lead_col, 0.56),
                    (
                        f"Crop ({cams[cam_idx]}): [Arrows / WASD] move   [+/-] zoom   [c] switch cam",
                        (210, 210, 215),
                        0.48,
                    ),
                ]
            else:
                phase = st["phase"]
                color = phase_colors.get(phase, (220, 220, 220))
                loss_val = st["loss"]
                lat_val = st["latency_p50_ms"]
                loss_s = f"{loss_val:.4f}" if loss_val is not None else "-"
                lat_s = f"{lat_val:.1f} ms" if lat_val is not None else "-"
                conn_s = (
                    ("TRAINING" if st["learner_ready"] else "ONLINE")
                    if st["learner_connected"]
                    else "OFFLINE"
                )
                lines = [
                    (f"{phase}   |   {st['message']}", color, 0.64),
                    (
                        f"learner: {conn_s}   |   demos {st['learner_episodes']}/{st['autonorm']}   |   "
                        f"updates {st['updates']}   |   loss {loss_s}   |   infer {lat_s}",
                        (225, 225, 225),
                        0.50,
                    ),
                ]

            for idx, (text, col, scale) in enumerate(lines):
                cv2.putText(
                    canvas,
                    text,
                    (16, base_y + 26 + idx * 27),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    scale,
                    col,
                    2 if idx == 0 else 1,
                    cv2.LINE_AA,
                )

            buttons = _gui_buttons(step, st, pedal_key, start_human, show_overlay=show_overlay)
            hitboxes = _draw_buttons(canvas, buttons, base_y + 68, max_width=total_w)
            if last_err:
                cv2.putText(
                    canvas,
                    f"Error: {last_err}",
                    (16, base_y + 166),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.46,
                    (90, 90, 255),
                    1,
                    cv2.LINE_AA,
                )

            cv2.imshow(win, canvas)
            raw_code = cv2.waitKeyEx(33)
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break

            action: str | None = clicked_actions.pop(0) if clicked_actions else None
            ch = ""
            if action is None and raw_code > 0:
                # Qt5/X11 arrow keys: Left=65361 (0xFF51), Up=65362, Right=65363, Down=65364.
                # Using waitKeyEx avoids truncating 0xFF51 & 0xFF -> 81 ('Q') which would quit!
                arrow_map = {
                    65361: "a",
                    65362: "w",
                    65363: "d",
                    65364: "s",
                    2424832: "a",
                    2490368: "w",
                    2555904: "d",
                    2621440: "s",
                }
                if raw_code in arrow_map:
                    if step == 1:
                        ch = arrow_map[raw_code]
                elif raw_code < 128:
                    ch = chr(raw_code)

            if action is None and not ch:
                continue

            low = ch.lower()
            if action == "q" or low in ("q", "\x03"):
                break
            try:
                last_err = ""
                if low == "\x1b":
                    if step == 1:
                        step = _toggle_gui_setup_step(actor, step, st)
                        continue
                    break
                if action == "tab" or (ch == "\t" and pedal_char != "\t"):
                    step = _toggle_gui_setup_step(actor, step, st)
                    continue

                if step == 1:
                    cam = cams[cam_idx]
                    if action == "float" or low == "f" or ch == pedal_char:
                        actor.set_float_preview(not st["floating"])
                    elif action == "c" or low == "c":
                        cam_idx = (cam_idx + 1) % len(cams)
                    elif low == "w":
                        actor.adjust_crop(cam, dy=-12)
                    elif low == "s":
                        actor.adjust_crop(cam, dy=12)
                    elif low == "a":
                        actor.adjust_crop(cam, dx=-12)
                    elif low == "d":
                        actor.adjust_crop(cam, dx=12)
                    elif ch in ("+", "="):
                        actor.adjust_crop(cam, dsize=-24)
                    elif ch in ("-", "_"):
                        actor.adjust_crop(cam, dsize=24)
                    elif action == "enter" or ch in ("\r", "\n"):
                        if st["floating"]:
                            actor.set_float_preview(False)
                        actor.save_reset_pose()
                        step = 2
                else:
                    if action == "toggle_mode" or (st["phase"] == "READY" and low == "m"):
                        start_human = not start_human
                    elif action == "toggle_overlay" or (
                        st["phase"] == "READY" and st["has_replay"] and low == "o"
                    ):
                        show_overlay = not show_overlay
                    elif action == "pedal":
                        _handle_pedal_tap(actor, st, start_human=start_human)
                    elif action == "stop":
                        actor.stop_episode()
                    elif action is not None:
                        _dispatch_key(actor, action, pedal_char, st, start_human=start_human)
                    elif not _dispatch_key(actor, ch, pedal_char, st, start_human=start_human):
                        break
            except Exception as exc:
                last_err = str(exc)
    finally:
        if step == 1:
            try:
                actor.set_float_preview(False)
            except Exception:
                pass
        cv2.destroyAllWindows()


@live_app.command()
def control(
    pedal_key: str = typer.Option(
        "1",
        "--pedal-key",
        help="Single-key binding for USB foot pedal (e.g. 1, space, b, a, enter)",
    ),
    gui: bool = typer.Option(
        False,
        "--gui",
        help="Open the 2-step setup (0-grav start pose + camera crops) and live teaching GUI",
    ),
    setup: bool = typer.Option(
        False,
        "--setup",
        help="Start the GUI at Step 1 (0-grav start pose & camera framing) even if task.json exists",
    ),
) -> None:
    """Attach single-keypress + USB foot-pedal controls to a running LiveImitationModule stack."""
    pedal_char = _resolve_pedal_key(pedal_key)
    driver = Dimos.connect()
    try:
        actor = driver.find_module_by_spec(LiveImitationControlSpec)
        if gui:
            _run_gui_control(actor, pedal_key, pedal_char, force_setup=setup)
            return
        typer.echo(
            f"Connected to LiveImitationModule (pedal={pedal_key!r}, single-key mode — no Enter needed):\n"
            "  [pedal] start / toggle POLICY <-> HUMAN\n"
            "  [3/s] success   [2/f] discard   [x] discard last saved\n"
            "  [h] human demo  [p] policy      [t] takeover  [b] hand back\n"
            "  [r] replay      [g] go reset    [z] save reset  [c] reconnect  [q] detach"
        )
        if not sys.stdin.isatty():
            while True:
                st = actor.get_status()
                typer.echo(_format_status(st))
                try:
                    line = input("live> ").strip()
                except EOFError:
                    break
                if not line:
                    continue
                if not _dispatch_key(actor, line[0], pedal_char, st):
                    break
            return

        import termios
        import tty

        fd = sys.stdin.fileno()
        old_attrs = termios.tcgetattr(fd)
        last_line = ""
        try:
            tty.setcbreak(fd)
            while True:
                st = actor.get_status()
                line = _format_status(st)
                if line != last_line:
                    typer.echo(line)
                    last_line = line
                ready_in, _, _ = select.select([sys.stdin], [], [], 0.25)
                if not ready_in:
                    continue
                ch = sys.stdin.read(1)
                if not ch:
                    break
                try:
                    if not _dispatch_key(actor, ch, pedal_char, st):
                        break
                    last_line = ""
                except Exception as exc:
                    typer.echo(f"Error: {exc}", err=True)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_attrs)
    finally:
        driver.stop()
