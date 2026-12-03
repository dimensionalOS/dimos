# 6. Installation

This chapter replaces the installer checks of the release plan. It installs the image the way the [packaging README](../../packaging/appimage/README.md) describes and checks the installed tree. Do 6.1 first. Every other check in every chapter needs it. Do 6.8 and 6.9 last, after all other chapters.

The clone must exist and hold the image, see [Setup](README.md#setup).

## 6.1 Install on a fresh machine

Replaces release check 6.1. Time: about 5 minutes.

The image installs on a stock Ubuntu 26.04 desktop without network and without any package added.

1. Check the copy and cut the network.

   ```bash
   # vm
   sha256sum -c dimos-*.AppImage.sha256
   sh ~/ait/network.sh off
   ping -c 1 -W 2 1.1.1.1 > /dev/null 2>&1; echo "ping exit=$?"
   command -v git curl uv nix; echo "tools exit=$?"
   ```

   Wait up to 60 s.

2. Install. This takes 1 to 3 minutes. The block also turns Ubuntu's crash reporter off.

   ```bash
   # vm
   sudo sh install.sh dimos-*.AppImage; echo "install exit=$?"
   touch ~/marker
   mkdir -p ~/work
   sudo systemctl disable --now apport.service > /dev/null 2>&1; cat /proc/sys/kernel/core_pattern
   readlink /opt/dimos/current
   readlink /usr/local/bin/dimos
   sed -n 's/^X-AppImage-Version=//p' /opt/dimos/current/dimos.desktop
   df -h / | tail -1
   lsb_release -ds
   ```

   Wait up to 300 s. It took 70 to 110 s.

3. Log in to the desktop. Then wait until X programs can connect. XWayland starts a few seconds after the login, and each `vm.sh gui` call looks its access file up again, so the wait is a loop on the host.

   ```bash
   # host
   VM=release/app-image-testing/vm/vm.sh
   $VM login ait
   for i in $(seq 1 30); do $VM gui ait xset q > /dev/null 2>&1 && break; sleep 3; done
   $VM gui ait xset q > /dev/null 2>&1; echo "display exit=$?"
   $VM gui ait sh -c 'echo "$WAYLAND_DISPLAY $DISPLAY"'
   ```

   Wait up to 300 s. It took 30 to 45 s.

Pass:

- Step 1 prints `dimos-<version>-x86_64.AppImage: OK`, then `ping exit=` with a number that is not 0, then `tools exit=1` with no path before it.
- Step 2 prints `DimOS <version> is installed in /opt/dimos/<version>` and `install exit=0`.
- The `cat` line prints `core`. This means that Ubuntu's crash reporter is off. With it on, a crashed process puts an "internal error" dialog in the middle of the screen, where later checks click. [6.9](#69-nothing-crashed) looks for crashes instead.
- `readlink /opt/dimos/current` prints the version. `readlink /usr/local/bin/dimos` prints `/opt/dimos/current/AppRun`. The `sed` line prints the same version.
- The last line is the release of the VM, for the report: `Ubuntu 26.04.1 LTS` on the baseline.
- Step 3 prints `dimos-appimage-<clone name> has a Wayland session`, then `display exit=0` and `wayland-0 :0`.

Known issues: none.

## 6.2 The command line starts

Time: 1 minute.

```bash
# vm
cd ~/work
dimos --help > help.txt 2>&1; echo "help exit=$?"; grep -c "Usage: dimos" help.txt
dimos list > list.txt 2>&1; echo "list exit=$?"; grep -c "^  " list.txt
grep -x -E "  (unitree-go2|unitree-go2-agentic|go2-sim-nav|unitree-g1|xarm7-planner-coordinator|replay)" list.txt | sort
dimos status; echo "status exit=$?"
dimos bundle-exec python3 -c 'import importlib.metadata as m, dimos; print(m.version("dimos"), dimos.__file__)'
```

Wait up to 120 s. It took 5 s.

Pass:

- `help exit=0` and the count after it is `1`.
- `list exit=0` and the count after it is at least 150. The baseline image has 191 blueprints.
- All six names of the `grep` are printed.
- `No running DimOS instance` and `status exit=0`.
- The last line starts with the image version and its path starts with `/opt/dimos/<version>/opt/python/`.

Known issues: none.

## 6.3 A second install of the same version is refused

Time: 1 minute.

```bash
# vm
SECONDS=0; sudo sh install.sh dimos-*.AppImage; echo "install exit=$? after ${SECONDS}s"
ls -A /opt/dimos
```

Wait up to 60 s. It took 1 s.

Pass:

- `install.sh: /opt/dimos/<version> is already there` and `install exit=1` after at most 10 s.
- `ls` prints exactly two names: the version and `current`. No `.install.*` folder is left.

Known issues: none.

## 6.4 The libraries load on this machine

Time: 3 minutes.

The build checks this in a container. This is the same check on the real target: every native executable finds its libraries, and the Python packages with compiled parts import.

```bash
# vm
export LD_LIBRARY_PATH=/opt/dimos/current/usr/lib
for b in /opt/dimos/current/opt/native/*/bin/* /opt/dimos/current/usr/bin/deno \
    /opt/dimos/current/opt/python/bin/python3 /opt/dimos/current/opt/python/bin/dimos-viewer; do
  if [[ ! -x "$b" ]]; then
    echo "MISSING $b"
  elif output="$(ldd "$b" 2>&1)"; then
    echo "$(grep -c 'not found' <<< "$output") $b"
  else
    echo "LDD FAILED $b: $output"
  fi
done
unset LD_LIBRARY_PATH
for module in av cv2 ctranslate2 gtsam mujoco onnxruntime open3d PIL.Image pinocchio pygame \
    pydrake.all pxr.Usd scipy.linalg shapely tkinter torch torchvision rerun zenoh lcm \
    faster_whisper transformers; do
  dimos bundle-exec python3 -c "import $module" > /dev/null 2>&1 || echo "IMPORT FAILED $module"
done
NUMBA_THREADING_LAYER=tbb dimos bundle-exec python3 -c \
  'import numba; numba.get_num_threads(); print("numba", numba.threading_layer())'
```

Wait up to 300 s. It took 27 to 46 s.

Pass:

- Every `ldd` line starts with `0`. There are at least 18 lines and no `MISSING` or `LDD FAILED` lines. The baseline image has 15 native executables.
- No `IMPORT FAILED` line.
- The last line is `numba tbb`.

Known issues: none.

## 6.5 The image's environment and command links

Time: 1 minute.

```bash
# vm
cd ~/work
dimos bundle-exec env | grep -E '^(DIMOS_|HF_|DENO_DIR)' | sort
ln -sfn /opt/dimos/current/AppRun ~/work/rerun-bridge
~/work/rerun-bridge --help > link.txt 2>&1; echo "link exit=$?"; grep -c "Usage: dimos rerun-bridge" link.txt
rm ~/work/rerun-bridge
```

Wait up to 60 s. It took 2 s.

Pass:

- Six lines, with `<root>` being `/opt/dimos/<version>`:

  ```text
  DENO_DIR=<root>/opt/deno-dir
  DIMOS_DATA_DIR=<root>/opt/data
  DIMOS_NATIVE_DIR=<root>/opt/native
  DIMOS_ROBOT_ASSETS_DIR=<root>/opt/robot_assets
  HF_HOME=<root>/opt/models
  HF_HUB_OFFLINE=1
  ```

- `link exit=0` and the count after it is `1`.

Known issues: none.

## 6.6 DimOS as a service

Time: 2 minutes.

The unit of the packaging README, with a blueprint that needs no display and no robot.

```bash
# vm
sudo tee /etc/systemd/system/dimos-test.service > /dev/null <<'UNIT'
[Service]
User=tester
ExecStart=/opt/dimos/current/AppRun --viewer none run dual-xarm6-planner-coordinator
WorkingDirectory=/home/tester/work
KillSignal=SIGINT
LimitMEMLOCK=infinity
UNIT
sudo systemctl daemon-reload
SINCE="$(date '+%Y-%m-%d %H:%M:%S')"
sudo systemctl start dimos-test; echo "start exit=$?"
for i in $(seq 1 60); do sudo journalctl -u dimos-test --since "$SINCE" --no-pager | grep -q "Blueprint started" && break; sleep 3; done
sudo journalctl -u dimos-test --since "$SINCE" --no-pager | grep -c "Blueprint started"
systemctl is-active dimos-test
SECONDS=0; sudo systemctl stop dimos-test; echo "stop exit=$? after ${SECONDS}s"
systemctl show dimos-test -p Result -p ExecMainStatus -p ActiveState
echo "left: $(pgrep -f '^/opt/dimos/[0-9]' | wc -l)"
sudo rm /etc/systemd/system/dimos-test.service; sudo systemctl daemon-reload
```

Wait up to 300 s. It took 25 s.

Pass:

- `start exit=0`, then `1`, then `active`.
- `stop exit=0` after at most 30 s. The baseline is 1 s.
- `ActiveState=inactive`, `Result=success`, `ExecMainStatus=0`.
- `left: 0`.

Known issues: none.

## 6.7 Running the image file without installing it

Time: 2 minutes.

The image file runs by itself through FUSE. This is not the supported way to run DimOS, it only has to work.

```bash
# vm
SECONDS=0; ./dimos-*.AppImage --help > fuse.txt 2>&1; echo "fuse exit=$? after ${SECONDS}s"; grep -c "Usage: dimos" fuse.txt
for i in $(seq 1 15); do mount | grep -q -i appimage || break; sleep 2; done
mount | grep -c -i appimage
```

Wait up to 240 s. It took 35 to 40 s.

Pass:

- `fuse exit=0` after at most 180 s, and the count after it is `1`. The baseline is 40 s.
- The last line is `0`: the image is unmounted again. The unmount can take a few seconds after the command returns, so the block waits for it.

Known issues:

- It is slow. FUSE is about 100 times slower in a VirtualBox VM than on real hardware. Any time under 180 s is fine.

## 6.8 Nothing was written into the image

Do this last, after every other chapter. Time: 1 minute.

DimOS must not write into `/opt/dimos`. Everything that the run produced is in the home folder.

```bash
# vm
dimos stop > /dev/null 2>&1
sudo find /opt/dimos/current/ \( -newer ~/marker -o -cnewer ~/marker \) | head -20
echo "changed: $(sudo find /opt/dimos/current/ \( -newer ~/marker -o -cnewer ~/marker \) | wc -l)"
ls -A /opt/dimos
du -sh ~/.local/state/dimos ~/.cache/dimos 2> /dev/null
```

Wait up to 120 s.

Pass:

- `changed: 0`.
- `ls` prints exactly the version and `current`.

Known issues: none.

## 6.9 Nothing crashed

Do this after 6.8. Time: 1 minute. Do not retry this check: a second try reads the same log.

When a program crashes, the kernel writes a line to its log. One crash is known, see below. Any other line is new.

```bash
# vm
sudo journalctl -k --no-pager | grep -E "segfault at|general protection fault|invalid opcode|divide error" | sed 's/.*kernel: //' > ~/work/crashes.txt
cat ~/work/crashes.txt
echo "crashes: $(wc -l < ~/work/crashes.txt)"
echo "unknown: $(grep -c -v -E '^python3\[[0-9]+\]: segfault at ([0-9a-f]+) ip 0*\1 sp [0-9a-f]+ error 15|python3\[[0-9]+\] general protection fault .* in libglfw\.so' ~/work/crashes.txt)"
```

Wait up to 60 s.

Pass:

- `unknown: 0`.
- `crashes:` is at most 8.

Known issues:

- The MuJoCo process of a Go2 simulation that had a window crashes in about half of the stops. The checks with such a stop are 2.2 step 4, 5.8 steps 3 and 4 and 10.4 step 3, where two of them stop at once. The baseline is 0 to 4 lines in a run. The process is always `python3`, and the line has one of these forms:

  ```text
  python3[<pid>]: segfault at 418170 ip 0000000000418170 sp ... error 15 in python3.12[...]
  python3[<pid>]: segfault at 7647d0ad19d0 ip 00007647d0ad19d0 sp ... error 15
  traps: python3[<pid>] general protection fault ip:... sp:... error:0 in libglfw.so[...]
  ```

  In the first two the process jumped to an address that holds no code: the number after `at` and the number after `ip` are the same and the error is 15. The `unknown` count accepts exactly that, and the fault in `libglfw.so`.
- A crash of anything that is not `python3` (a native module, the viewer, Deno) is never known. The same holds for a `python3` line of another form.

## Left out

- **Update to a newer image and going back.** Needs a second image with another version.
- **Release checks 6.2 (macOS) and 6.3 (native modules built with Nix).** The image is for Ubuntu 26.04 and ships its native modules prebuilt. [8.1](08_navigation.md) runs them.
