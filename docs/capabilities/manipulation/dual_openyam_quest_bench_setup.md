# Dual OpenYAM bench: Quest VR collection, annotation, training, rollout

Everything a fresh Ubuntu PC needs to do what the anvil bench does with the
`mustafa/feat/openyam-release-box-demo` branch. Commands first, reasons at the end.

## 1. dimos checkout and venv

```bash
git clone -b mustafa/feat/openyam-release-box-demo git@github.com:dimensionalOS/dimos.git ~/dimos
cd ~/dimos
uv sync --frozen --python 3.12 --extra manipulation --extra learning --extra webrtc --extra leader-teleop
uv pip install --python .venv/bin/python "dimos-lcm>=0.1.6"
.venv/bin/python -c "import mcap, numpy, cv2, dimos_lcm; print('ok')"
```

Never run `uv run` or a bare `uv sync` in this checkout: `.python-version` says 3.14 and
uv will rebuild the venv on it, which kills Desktop's gateway and the Annotation app.

## 2. Hardware names

CAN adapters must come up as `follower_l` and `follower_r` at 1 Mbit. Copy
`/etc/udev/rules.d/99-canbus.rules` from anvil and change the `KERNELS==` port paths to
the new PC's USB ports (`udevadm info -a -p /sys/class/net/can0 | grep KERNELS`), then
`sudo udevadm control --reload-rules && sudo udevadm trigger`. Also copy
`99-camera.rules` (RealSense) and `99-joycon-access.rules`.

D405 serials, as the beta app and the blueprints use them:

| camera | serial |
|---|---|
| overhead | 230322272156 |
| left wrist | 260322272983 |
| right wrist | 260322276650 |

Plug the three D405s straight into USB 3 ports, no hubs. Nothing else may hold the cameras
while a blueprint runs (on anvil that was the `openyam-telemetry` user service).

Rig geometry and the overhead camera pose live in the repo:
`dimos/robot/manipulators/dual_openyam/calibration/dual_openyam_calibration_2026-10-15.json`
(bases 630 mm apart, `camera_in_rig` fitted from the table plane). Re-fit `camera_in_rig`
if the overhead mount moves. Arm joint calibration: run `dual-openyam-calibrate`, or launch
with `calibration off` as the beta app does by default.

## 3. Desktop

Install Desktop 0.2.276 (the install.sh from dimos-desktop-releases), then in
`~/.dimos/config.yaml`:

```yaml
dimos:
  dir: /home/<user>/dimos
desktop:
  host: 0.0.0.0
  tls:
    cert: /home/<user>/.dimos/tls/desktop.pem
    key: /home/<user>/.dimos/tls/desktop-key.pem
    port: 5443
```

Self-signed certificate (put every address the Quest will type as a SAN):

```bash
mkdir -p ~/.dimos/tls && cd ~/.dimos/tls
openssl req -x509 -newkey rsa:2048 -nodes -days 3650 -keyout desktop-key.pem -out desktop.pem \
  -subj "/CN=$(hostname)" -addext "subjectAltName=DNS:$(hostname),DNS:$(hostname).local,IP:<lan-ip>,IP:127.0.0.1"
systemctl --user restart dimos-desktop
```

The Quest refuses WebXR over plain HTTP; the beta page sends the headset to port 5443 itself.

## 4. Apps

```bash
dimos-desktop install https://github.com/dimensionalOS/dim-manipulation --ref mb/fix/openyam-quest-hardware --name dim-manipulation-beta
dimos-desktop install https://github.com/dimensionalOS/dimos-desktop-annotation --ref main
```

Annotation app needs three files and one service drop-in. Its decoder is pinned to dimos
commit `1e13de028c`, so keep a second plain dimos checkout at that commit with its own venv
(anvil uses `~/.dimos/dimos`):

```bash
mkdir -p ~/.config/systemd/user/dimos-desktop.service.d
cat > ~/.config/systemd/user/dimos-desktop.service.d/annotation.conf <<EOF
[Service]
Environment=ANNOTATION_DIMOS_SOURCE=/home/<user>/.dimos/dimos
Environment=ANNOTATION_DIMOS_PIN=1e13de028cd0b279858261a0103f7d194be06b58
Environment=ANNOTATION_PYTHON=/home/<user>/.dimos/dimos/.venv/bin/python
EOF
D=~/.dimos/data/apps/dimos-desktop-annotation; mkdir -p $D
echo '{"datasetRoots": ["/home/<user>/.dimos/recordings"]}' > $D/config.json
echo '{"python": "/home/<user>/lerobot-venv/bin/python"}' > $D/export-runtime.json
systemctl --user daemon-reload && systemctl --user restart dimos-desktop
```

`export-runtime.json` names a Python with lerobot 0.6.0, turbojpeg and the dataset extras
(`pip install "lerobot[dataset,training]==0.6.0" PyTurboJPEG`). Without `config.json` the
Local recordings panel is empty; without `export-runtime.json` conversion fails on turbojpeg.

## 5. Collect

Manipulation (beta) app, Dual OpenYAM row, Real hardware, blueprint
`dual-openyam-quest-collection`. Fields: CAN ports `follower_l`/`follower_r`, calibration
`off`, the three serials, a recording folder and a task label. Then the VR button on the Quest.
Buttons: B toggles an episode, Y discards, X zeroes the hand pose.

Equivalent terminal launch:

```bash
cd ~/dimos && .venv/bin/dimos run dual-openyam-quest-collection \
  --left-can-port follower_l --right-can-port follower_r \
  --dualopenyamconnection.calibration off \
  --overhead-camera.serial-number 230322272156 \
  --left-wrist-camera.serial-number 260322272983 \
  --right-wrist-camera.serial-number 260322276650 \
  --recorder.recording ~/.dimos/recordings/<name> --episodes.task <task>
```

Recordings are written in quality mode `fill`, so dropped camera frames are flagged, not
fatal to an episode.

## 6. Annotate and convert

Annotation app, Recordings, Local recordings. Review episodes, then
"Convert to LeRobot…" on a folder. One folder equals one dataset: to train on several
recordings, copy them into one directory, add it to `datasetRoots`, and convert that folder.
Episodes keep their reviews across copies (reviews are keyed by content hash).

## 7. Train

The app trains on its GPU, or move the export folder elsewhere:

```bash
rsync -aP <pc>:~/.dimos/data/apps/dimos-desktop-annotation/exports/<export>/ ~/ds/
# AV1 decode on CPU is the bottleneck; re-encode to H.264 first
FF=$(python -c "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())")
for f in ~/ds/videos/*/chunk-000/*.mp4; do $FF -y -loglevel error -i "$f" -c:v libx264 -preset veryfast -crf 20 -g 2 -pix_fmt yuv420p -threads 4 "${f%.mp4}.h.mp4" && mv "${f%.mp4}.h.mp4" "$f"; done
lerobot-train --dataset.repo_id=local/ds --dataset.root=$HOME/ds --dataset.video_backend=pyav --tolerance_s=0.005 \
  --num_workers=12 --policy.type=act --policy.device=cuda --policy.push_to_hub=false --policy.use_amp=true \
  --policy.optimizer_lr=3e-5 --batch_size=32 --steps=25000 --save_freq=5000 --output_dir=$HOME/ds_act --wandb.enable=false
```

Expect about 21 samples per second at 640x480 with three cameras on an RTX 5060 Ti or a Thor.

## 8. Roll out

```bash
cd ~/dimos && .venv/bin/dimos run dual-openyam-lerobot-rollout \
  --policy.policy-path <checkpoint>/pretrained_model --policy.task <task> --policy.action-horizon 25 \
  --left-can-port follower_l --right-can-port follower_r --dualopenyamconnection.calibration off \
  --overhead-camera.serial-number 230322272156 \
  --left-wrist-camera.serial-number 260322272983 \
  --right-wrist-camera.serial-number 260322276650
# wait for "Blueprint started", then in a second terminal
.venv/bin/dimos imitation control
```

Start policy runs preflight then the policy; Stop policy stops. Arms must start within
0.05 rad of a demonstrated start pose. `action-horizon` is how many of the 100 predicted
steps run before the policy looks again.

## Why

- `domain_id` left empty puts everything on the `dimos/` prefix Desktop's bundled gateway
  expects; a terminal `dimos run` uses a per-checkout domain instead and Desktop adopts it.
- Uploads from the beta app now carry `schema.json` in the cloud manifest, in the exact keys
  the Annotation app reads. Uploads made before this branch show "Schema: missing" in the cloud.
- The first-session recordings were strict-quality and every episode over 15 s failed
  conversion because the D405s drop about one frame in 300. `fill` mode is the fix, in
  `dimos/imitation/collection/profile.py`.
- Wifi is not enough for VR plus three camera feeds; the PC should be wired.
