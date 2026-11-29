# 4. Web cockpit and relay

Needs the installed image, the desktop session and the VM's Firefox. The image ships Deno, the relay's module cache and the built cockpit, so nothing is downloaded. The screen must be 1280x800, the size of a new clone. The click positions below are for that size.

## 4.1 Cockpit

From release check 4.1. Time: about 3 minutes. About 5 minutes when it is the first start after the install.

The Go2 simulation starts with the local relay. The relay serves the cockpit page and its API. Firefox shows video and maps, drives the robot with the keyboard, sends a navigation goal by a click on the map, and the robot stops when the browser goes away.

The simulation runs with `--viewer none`. With the DimOS Viewer open the robot is too slow to drive.

1. Start the simulation with the cockpit.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos --simulation --viewer none run unitree-go2-cockpit --daemon > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 400 s. It took 133 s on the first start after the install and 20 to 29 s after that.

2. Check the relay over HTTP: the page, its script and style files, `/sdk.js`, `/api/info` and `/api/stats`.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/cockpit.py page
   ```

   Wait up to 30 s. It took 2 s.

3. Open the page in Firefox, in kiosk mode and with a new profile. Then wait for the viewer and measure the channels for 20 s.

   ```bash
   # vm
   rm -rf ~/work/ff-profile && mkdir -p ~/work/ff-profile
   printf '%s\n' \
     'user_pref("datareporting.policy.dataSubmissionPolicyBypassNotification", true);' \
     'user_pref("browser.aboutwelcome.enabled", false);' \
     'user_pref("browser.shell.checkDefaultBrowser", false);' > ~/work/ff-profile/user.js
   systemd-run --user --unit ait-firefox --collect firefox --profile "$HOME/work/ff-profile" --kiosk http://127.0.0.1:7780/
   dimos bundle-exec python3 ~/ait/cockpit.py flow --wait 120
   ```

   Wait up to 180 s. It took 30 s.

4. Take a screenshot and read it.

   ```bash
   # host
   release/app-image-testing/vm/vm.sh shot ait
   ```

5. Drive forward with the keyboard. Remember the position, click the teleop panel (bottom right), hold W for 5 s, then measure. `keys ait 11` presses W and `keys ait 91` releases it.

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/cockpit.py mark
   ```

   ```bash
   # host
   VM=release/app-image-testing/vm/vm.sh
   $VM mouse ait click 1062 680; sleep 1; $VM keys ait 11; sleep 5; $VM keys ait 91; sleep 1
   ```

   ```bash
   # vm
   dimos bundle-exec python3 ~/ait/cockpit.py moved --min-m 0.1
   dimos log -n 400 | grep -c "relay bridge teleop: zero twist (release)"
   ```

6. Send a navigation goal: click the 2D map (top right), a little right of its centre. Wait 8 s.

   ```bash
   # host
   release/app-image-testing/vm/vm.sh mouse ait click 1120 300; sleep 8
   ```

   ```bash
   # vm
   dimos log -n 400 | grep -c "Got new goal"
   dimos log -n 400 | grep -c "Found path"
   ```

7. Cancel the goal: click the `cancel` button that is now at the bottom left of the 2D map. Wait 4 s.

   ```bash
   # host
   release/app-image-testing/vm/vm.sh mouse ait click 892 576; sleep 4
   ```

   ```bash
   # vm
   dimos log -n 400 | grep "Cancelling goal" | tail -1
   ```

8. Hold W and close the browser. Click the teleop panel, press W, wait 3 s, stop Firefox, release W.

   ```bash
   # host
   VM=release/app-image-testing/vm/vm.sh
   $VM mouse ait click 1062 680; sleep 1; $VM keys ait 11; sleep 3
   $VM ssh ait 'systemctl --user stop ait-firefox'
   $VM keys ait 91; sleep 3
   ```

   ```bash
   # vm
   dimos log -n 400 | grep "relay bridge teleop: zero twist (watchdog: twist silence)" | tail -1
   dimos bundle-exec python3 ~/ait/cockpit.py mark
   sleep 3
   dimos bundle-exec python3 ~/ait/cockpit.py moved --max-m 0.1
   ```

Pass:

- Step 1 prints `exit=0`.
- Step 2 ends with `PASS`. Its lines show `status=200` for `index`, for one `/assets/*.js` file, for one `/assets/*.css` file and for `/sdk.js`. The `info` line has `wtUrl` that starts with `https://127.0.0.1:`, a `certHash` and `"v":` with a number (8 on image 0.0.16). The `robots` line has one robot with `"model": "unitree_go2"`.
- Step 3 ends with `PASS`. Its line `frames in 20 s:` has a number above 0 for each of `color_image`, `odom`, `global_costmap` and `global_map`. Measured: `color_image=+47` to `+68`, `odom=+47` to `+68`, `global_costmap=+6` or `+7`, `global_map=+6` or `+7`.
- The screenshot of step 4 shows the page on the whole screen, and all of these:
  - top right: a green dot and the word `connected`, then the robot's name and `(unitree_go2)`,
  - panel `P0` (top left): the camera picture of an office (floor, wall, desks and chairs) and a badge with a number and `fps`,
  - panel `P2` (top right): a dark teal map with a red arrowhead in it,
  - panel `P1` (bottom left): a grid with a coloured point map on it,
  - panel `P3` (bottom right): `click to arm` above the keys Q W E A S D,
  - nowhere the text `waiting for data...`, `Waiting for a robot to register...` or `disconnected`.
- Step 5: `mark` prints `PASS`. `moved` ends with `PASS` and prints `moved_m=` 0.10 or more (measured 0.26 to 1.34) and `teleop_forwarded=+` a number above 0 (measured +78 to +229). Both grow with the speed of the VM. The `grep -c` prints 1 or more.
- Step 6 prints two numbers, each 1 or more: the log lines with `Got new goal` and with `Found path`. The second is 2 when the planner planned again on the way.
- Step 7 prints a line with `Cancelling goal.` that has `reason=stop_movement: external stop requested (teleop or manual stop)`.
- Step 8 prints a line with `relay bridge teleop: zero twist (watchdog: twist silence)`, and `moved` ends with `PASS` (measured `moved_m=0.00` and `0.01`).

Known issues:

- `libEGL warning: egl: failed to create dri2 screen` and `Shadowed render took ... ms of the 50 ms frame budget; disabling shadows` in the log. The VM renders on the CPU. Not a failure.
- `MovementManager: cancelling navigation via stop_movement reason=Received tele_cmd_vel` in the log after step 5 and step 8. Teleop takes the robot over. Not a failure.
- For about 10 s after Firefox is stopped, `/api/stats` still counts its viewer. The relay notices a killed browser late. The robot stops through its own watchdog, which is what step 8 checks.

Cleanup:

```bash
# vm
systemctl --user stop ait-firefox 2>/dev/null
dimos stop
```

## 4.1b Local relay on a blueprint without a cockpit

From the "Try it" section of `docs/web/index.md`. No release check of its own. Time: 2 minutes.

`--local-relay` adds the relay and a default cockpit to a blueprint that does not describe one. The default page has three panels: video, 2D map and teleop. It has no 3D map.

1. Start the plain Go2 simulation with `--local-relay` and check the relay over HTTP.

   ```bash
   # vm
   mkdir -p ~/work && cd ~/work
   dimos --simulation --viewer none run --local-relay unitree-go2 --daemon > start.log 2>&1; echo "exit=$?"
   dimos bundle-exec python3 ~/ait/cockpit.py page
   ```

   Wait up to 400 s. It took 22 s.

2. Open the page in Firefox as in check 4.1, and measure the three channels of the default page for 20 s.

   ```bash
   # vm
   rm -rf ~/work/ff-profile && mkdir -p ~/work/ff-profile
   printf '%s\n' \
     'user_pref("datareporting.policy.dataSubmissionPolicyBypassNotification", true);' \
     'user_pref("browser.aboutwelcome.enabled", false);' \
     'user_pref("browser.shell.checkDefaultBrowser", false);' > ~/work/ff-profile/user.js
   systemd-run --user --unit ait-firefox --collect firefox --profile "$HOME/work/ff-profile" --kiosk http://127.0.0.1:7780/
   dimos bundle-exec python3 ~/ait/cockpit.py flow --wait 120 --channels color_image odom global_costmap
   ```

   Wait up to 180 s. It took 28 s.

3. Take a screenshot and read it.

   ```bash
   # host
   release/app-image-testing/vm/vm.sh shot ait
   ```

Pass:

- Step 1 prints `exit=0`, and `page` ends with `PASS`.
- Step 2 ends with `PASS`. Its line `frames in 20 s:` has a number above 0 for each of `color_image`, `odom` and `global_costmap`. Measured: `color_image=+65` or `+66`, `odom=+65` or `+66`, `global_costmap=+7` or `+8`.
- The screenshot shows the page on the whole screen, and all of these:
  - top right: a green dot and the word `connected`, then the robot's name and `(unitree_go2)`,
  - panel `P0` (left, full height): the camera picture of an office and a badge with a number and `fps`,
  - panel `P1` (top right): a dark teal map with a red arrowhead in it,
  - panel `P2` (bottom right): `click to arm` above the keys Q W E A S D,
  - nowhere the text `waiting for data...`, `Waiting for a robot to register...` or `disconnected`.

Cleanup:

```bash
# vm
systemctl --user stop ait-firefox 2>/dev/null
dimos stop
```

## Left out

- 4.1, the agreement of the views with the simulated scene: needs judgement. The check asks for the panels and for frames on every channel instead.
- 4.1, strafing with Q and E and stopping with Space: same code path as W. Left out to keep the check short.
- 4.2 Agentic cockpit: needs an LLM key and a microphone.
- 4.3 WebRTC video: needs a Cloudflare Realtime app and network.
- 4.4 Hosted relay with TLS and auth: needs Docker and mkcert, which the VM does not have, and network to build the relay container.
- 4.5 Hosted teleop: needs a physical Go2, a console API key and network.
