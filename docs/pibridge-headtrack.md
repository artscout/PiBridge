# pibridge-headtrack

Inside-out tracking of the Crystal Super and the Dream Air: one process tracks the head and the
controllers and writes them to the pose file CustomHeadsetOpenVR's SLAM headset reads, the same way the original
Crystal's own inside-out reaches SteamVR (`pibridge-keepalived`, [keepalived.md](keepalived.md)). SteamVR runs as in
Lighthouse mode: CustomHeadsetOpenVR draws the picture. Sources in `tools/headtrack/`; it is the app's inside-out
session (START VR on the Dashboard; the settings are on the Tracking page, [TRACKING.md](TRACKING.md)).

## What it does

- **The headset**: owns the HID while it runs (`libpibridge-hmd` `Session`: wake, keepalive, video, IMU). It writes the
  inside-out pause marker and waits for `pibridge-keepalived` to pause; the volume buttons are relayed to it.
- **The IMU**: device time (u32 us) unwrapped and mapped to `CLOCK_MONOTONIC` with the least delayed offset; OpenXR
  axes (-x, y, -z), m/s² and rad/s. A 3DoF orientation (Mahony, gyro bias learnt at rest) covers the gaps.
- **The cameras**: frames from the camera broker (`pibridge-cam`) on the IMU timeline. A frame set or IMU sample whose
  time is not after the previous one's is not handed to the engine (Basalt aborts on a backward timestamp; a user's
  build hit it once at a camera start); the count is in the "camera:" line at the end of the log (2026-11-22). The tracking exposure goes to
  the SLAM engine (a VIT 2.0 library, `vit_host.{h,cpp}`, with the IMU gate 200 / every 10th up to 60 more); the LED
  exposure goes to Pimax's LED engine for the controllers.
- **Engines** (`--engine`):
  - `pimax` (default): Pimax Play's engine under Wine (`libpibridge_vit_winbridge.so`, [WINBRIDGE.md](WINBRIDGE.md)).
    The head pose is taken as it is (zeroed at the start); without a pose for 350 ms the 3DoF orientation at the last
    position. Controllers from the LED engine through winbridge's extension, held by their own gyro for up to 4 s.
    Their IMU samples carry the report's device timestamp on the head IMU's clock, as in Pimax Play
    (`PIBRIDGE_CTRL_IMU_TS=host`: the arrival time, as before; [WINBRIDGE.md](WINBRIDGE.md)). pibridge-ctrltrack is
    not used with this engine, except in the controller shadow mode (below).
  - `basalt`: Basalt with libpibridge-cam's output layer (`headpose::HeadTracker`, mid-exposure frame times, reset when
    the supervisor asks); controllers from `pibridge-ctrltrack`'s pose file fused with their IMU (`libpibridge-ctrl`).
- **Auto-exposure** (`PIMAX_CAM_AE`: unset/0 off, `dry` compute only, `1` send): the same controller as before
  (`libpibridge-cam` `ae.h`), its exposure push sent as HID 0x51 on the headset session; `PIMAX_CAM_AE_MODEL` and
  `PIMAX_CAM_AE_LAW` as on the Tracking page.
- **The room**: the head ring `$XDG_RUNTIME_DIR/pimax-anchor.head` and the offset file `pimax-anchor.offset`
  (`world.{h,cpp}`, the formats of `libpibridge-anchor`), so the room map and RECENTER IN HEADSET work as before.
  A long press (0.8 s) of the Pimax button recenters; the Pimax button is not passed to apps, the menu button is
  SteamVR's system button.
  The dashboards' **Recenter** (the SteamVR Desktop tab's bar) does the same: a change of
  `$XDG_RUNTIME_DIR/pibridge/recenter-request` is taken as a press (checked ~3 times a second).
- **Haptics**: CustomHeadsetOpenVR writes `$XDG_RUNTIME_DIR/pimax-haptic-request` ("SLOT AMP MS"), headtrack sends it.
- **Output**: `/dev/shm/pibridge-crystal-pose` (`libpibridge-hmd` `pose_shm.h`, source 2 = headtrack) every 1 ms with
  the sample time and velocities; SteamVR predicts to the display time. Our controllers too (2026-11-22): the
  tracker's velocity and the gyro's rate while optical, none while held; the driver passes them with the sample's age
  (it zeroed them from 2026-11-20 to 2026-11-22: a frame of lag, the saber running on at swing reversals). The file is written in one `pwrite` (since
  2026-11-21): the earlier four-step seqlock write left it torn for readers whenever headtrack's output thread was
  preempted between the steps, which under full CPU load (Beat Saber + shadow engines, load 8.5 on 8 cores) happened
  250 times in 7 minutes; CustomHeadsetOpenVR then sent SteamVR one untracked head pose for a 2 ms tick and the view
  jumped for a frame (the "slow blink", the floor dropping for a moment; vrserver.txt `hmd: tracking 2 -> 0 (fresh 0,
  state 0, flags 0)`, the overlay's `ft` lines `hmd invalid 1`). The driver now also keeps its last consistent copy for
  up to 100 ms over a torn read and counts them (`hmd: ... torn N` in its per-second line).

## Controller shadow mode

Compares our controller tracking with Pimax's LED engine on the same data and in the same session. Pimax's engine
still drives the controllers in SteamVR, and the shadow mode changes nothing in what SteamVR gets.

Turn it on with `PIBRIDGE_CTRL_SHADOW=1` in the app's extra environment (Tracking page, Advanced; `rec_env=`). It works
with the Pimax engine and its LED engine (`pimaxCtrlEngine`). Then:

- the app also starts `pibridge-ctrltrack live ... --out $XDG_RUNTIME_DIR/pibridge-ctrltrack-shadow.pose` (process
  `ctrltrack-shadow`, log `ctrltrack-shadow.log` with the session's logs; if it ends, the session goes on);
- pibridge-headtrack runs our fusers (`libpibridge-ctrl`) on that tracker's fixes and on the controller IMU, exactly as
  with Basalt. They also write the hint file, so the tracker runs its IMU-led filter. Their pose is only logged.

The log is `~/.local/share/pibridge/ctrl-shadow/ctrl-shadow-YYYYmmdd-HHMMSS.csv`: one row per hand every 20 ms, all
poses in the world and the aim frame (before the controller angle). The columns:

| Columns | Meaning |
|---|---|
| `t_ns`, `hand` | `CLOCK_MONOTONIC` time of the row, 0 left / 1 right |
| `pimax_state` | 0 no pose, 1 Pimax's LED engine, 2 held by the gyro |
| `pimax_t_ns`, `pimax_x..z`, `pimax_qx..qw` | Pimax's pose as published (extrapolated up to 25 ms, to `pimax_t_ns`) |
| `ours_state`, `ours_x..z`, `ours_qx..qw` | our fuser at `t_ns`: 0 none, 1 optical, 2 held |
| `fix_ns`, `fix_leds`, `fix_rms_px`, `fix_x..z`, `fix_qx..qw` | the shadow tracker's last optical fix (frame time, matched LEDs, RMS) |
| `head_x..z`, `head_qx..qw` | the head pose at `t_ns` (the head origin, as published) |
| `pimax_eng_ns`, `pimax_vx..vz`, `pimax_wx..wz` | the time of Pimax's engine pose before the prediction, and the published velocities |
| `imu_age_ms`, `imu_reports` | age of the controller's last report, reports since the previous row |
| `acc_x..z`, `gyro_x..z` | the last report's accelerometer (m/s²) and gyro (rad/s), the controller's raw axes |
| `fix_cams`, `fix_kind`, `blobs0..3` | cameras in the fix; bit 0 few-LED path, bit 1 the IMU filter's pose; blobs per camera in that frame |

Beside it, `ctrl-shadow-…-sys.csv` (`sysmon.{h,cpp}`), once a second:
- the CPU time, run-queue wait and timeslices of every busy thread of winbridge, wineserver, pibridge-ctrltrack, headtrack,
  the broker, vrserver and vrcompositor (`/proc/PID/task/TID/schedstat`);
- the load, CPU pressure, CPU/GPU temperatures, CPU clocks and GPU busy.

pibridge-ctrltrack's poses are relative to the calibration's body (IMU) frame; the fusers take the head pose of the
IMU (`fuse_head`: the published head minus `head_in_imu`), as the Pimax path does. Before this, our controllers sat
`head_in_imu` (~6 cm) off in Basalt and shadow mode.

### Controller output as Pimax's (2026-12-06)

Our controllers are shown as Pimax's driver shows its LED engine's output: what pibridge-ctrltrack's window tracker
publishes, carried to the query time by its velocity and the controller gyro, with none of the fuser's own gates,
smoothing, blends or arm model (`fuse.h` `Config::passthrough`). While a controller is lost, the tracker publishes its
window's IMU prediction every LED frame within the lost budget (0.5 s at most; pose file `kind` bit 2, no LEDs;
`WT_PUBLISH_LOST`), shown as tracked. 0.1 s after the tracker's last publication the position is held relative to the
head (orientation by the gyro), reported as tracked for another `PIBRIDGE_CTRL_HOLD_TRACKED_MS` (500 ms) and then as
IMU-only, until the fuser's `lost_s`. The fuser still fits the IMU calibration and writes the tracker's hint file.

On session 2026-12-06 09:34 (Contractors, the backpack reached behind the shoulder), against Pimax's engine: the
window's IMU prediction ended the blind episodes 10 cm (median, right hand, p90 26) from where Pimax had the hand, the
fuser's carry and hold 55 cm. `PIBRIDGE_CTRL_PASSTHROUGH=0` (headtrack) and `WT_PUBLISH_LOST=0` (ctrltrack) bring the
fuser back.

Live 2026-12-06 11:38 the passthrough's carry (velocity only) and its unsmoothed steps made the shown pose jump at each
new fix 8 mm / 0.8 deg (p50; p90 61 mm / 4.2 deg; the old fuser 0.6 mm / 0.1 deg): the aiming ray stuttered. Now the
carry also integrates the accelerometer (`pass_acc`, PIBRIDGE_CTRL_PASS_ACC=0 off) and a new fix's step decays over
50 ms (`pass_smooth_s`, PIBRIDGE_CTRL_PASS_SMOOTH_MS; relock steps over 10 cm / 15 deg show at once). Replayed on the
first 175 s (replay == live 0.46 / 1.52 deg, 2.4 / 20.3 mm p50 / p90): 0.19 / 0.95 deg, 0.9 / 6.6 mm.

## Head shadow mode

`--shadow-vit LIB [--shadow-slam-config FILE] [--shadow-cams 0,1]` (the app: `PIBRIDGE_HEAD_SHADOW=1` in the extra
environment with the Pimax engine) runs Basalt on the same frames and IMU beside the driving engine; it drives nothing.
The log is `~/.local/share/pibridge/head-shadow/head-shadow-YYYYmmdd-HHMMSS.csv`, columns
`t_ns,src,px,py,pz,qx,qy,qz,qw,vx,vy,vz,event`, at most one row per 5 ms per source:

- `src 0`: the driving engine's raw pose as it comes (engine world, z up, the pose's own time);
- `src 1`: the shadow engine's raw pose (z up); `event = diverged` when it ran away (3 m/s, a 0.5 m jump or 50 m off)
  and was started over;
- `src 2` (2026-11-20): PiBridge's output layer (`headpose::HeadTracker`, the one `--engine basalt` drives SteamVR
  with) run on the shadow engine's poses and the IMU, asked for the head at `t_ns` = now: y up, the world of the
  layer, `event = tracked` / `3dof`; `event = reset ...` when the layer asked for an engine reset. This is what the
  apps would see with Basalt, beside what they see with Pimax, on one timeline: the latency, the prediction on turns
  and the drift are measured on it (`~/gamedev/ext/slamrec/tools/head_shadow_cmp.py LOG`: lag by angular-speed
  cross-correlation, rotation error still / turning and its sign along the turn axis, position error by time).

Measured so far on the raw engines (src 1 vs src 0, sessions of 2026-11-20 before src 2 existed): no time lag between
the poses' own timestamps; rotation error 2.6-4.6 deg p50 after a constant alignment (Basalt's yaw wanders, the
alignment is from the first 10 s); on turns Basalt is not turned further than Pimax (+0.3 deg along the turn axis), so
an over-turn of the picture, if real, is the output layer's prediction, not the engine's; position error 11 cm in the
first 30 s growing to 23 cm by the 5th minute (lever arm between the two engines' reference points plus Basalt's drift).

### What drifts: yaw, not tilt (2026-11-21)

The 20-minute Beat Saber session of 2026-11-20 23:33 (`head-shadow-20261120-233325.csv`) was first read as a tilt
drift of Basalt (about 0.4 deg/min, "the head sank 20 cm"). That was an axis mix-up of the analysis script
(`head_drift.py` took src 0 as y-up; the raw engine rows, src 0 and 1, are **z-up**, so its "tilt" column held the
rotation about the vertical and its "height" column a horizontal axis). Split along Pimax's real vertical
(`~/gamedev/ext/slamrec/tools/head_drift2.py LOG SRC [WINDOW_S]`, which finds the up axis from the poses), Basalt against
Pimax after one alignment from the first 10 s is:

| minute | yaw error (about the vertical) | tilt error x, y (horizontal axes) | vertical position error | local error (re-aligned per window) |
|---|---|---|---|---|
| 0-2 | +0.6 deg | -0.9, -1.6 deg | +1.5 cm | 0.5 deg, 1.5 cm |
| 6-8 | +0.9 | -1.0, -2.1 | +1.5 | 0.5 deg, 2.1 cm |
| 10-12 | +2.6 | -1.2, -2.1 | -0.6 | 0.5 deg, 2.1 cm |
| 14-16 | +5.7 | -1.3, -2.0 | -3.1 | 0.7 deg, 1.6 cm |
| 18-20 | +8.1 | -1.3, -1.9 | -8.2 | 0.4 deg, 2.4 cm |

So Basalt's gravity (tilt) is stable to a few tenths of a degree over 20 minutes (the constant 1-2 deg is the alignment
offset between the two engines' body frames); what runs away is the **yaw**, 0.1 deg/min for the first 7 minutes, then
0.6 deg/min to the end, and the 25 cm "position error" is that yaw times the ~1.8 m lever arm to the alignment origin
(the horizontal error; the vertical one is 8 cm). The output layer (src 2) shows the same numbers. The yaw drift does
not correlate with the head motion within 10-s windows (correlation with the net head yaw, the summed |yaw rate| or
the path length: |r| <= 0.15): it is a slowly varying yaw-rate error of the engine, not a per-turn scale error. The
other sessions of 2026-11-20 (same configuration) drift in yaw at 0.6-1.7 deg/min with either sign (01:13: -0.8;
03:06: -0.8; 03:23: +0.75; 05:47: -0.6; 06:35: -1.7 deg/min) while their tilt stays within 1 deg: the rate and its
sign change from session to session, as a yaw gyro-bias error does (a MEMS gyro's bias moves by that much,
0.007-0.03 deg/s, while it warms up). Yaw is the one direction a VIO cannot observe from gravity: it comes from the
landmarks alone, through the gyro bias estimate. Which of the inputs lets Basalt lose it is not settled; the suspects
are, in order:

1. the IMU noise model: the live calibration has the measured (x3) densities (`accel_noise_std` 7e-4, `gyro_noise_std`
   8.5e-5 at 1000 Hz; Basalt scales them by sqrt(rate): 0.022 m/s^2 and 0.0027 rad/s per sample). A yaw-bias error of
   0.5 deg/min moves the features by 0.04 px over Basalt's ~1.5-s window (7 keyframes), far under
   `vio_obs_std_dev` 0.5 px, while the gyro-integrated rotation is weighted 0.001 deg: the window follows the gyro and
   the landmarks slide with it. Basalt's EuRoC defaults (0.016, 2.82e-4) and Pimax's Windows values (0.0817, 1.97e-3)
   weigh the gyro 3x and 23x less;
2. `gyro_bias_std` 1e-4 rad/s^2/sqrt(Hz) (EuRoC's) lets the bias estimate walk 0.006 deg/s per sqrt(s), 10-100x the
   bias instability of a MEMS gyro, so the bias follows the window's vision noise instead of its long-term mean;
3. a camera-IMU time offset or a gyro scale error (factory `kg` 0.03-0.3 %): both would give a yaw error that follows
   the turns, which the data does not show (so not the main term);
4. the accel bias and its frame: fine (the factory `aBias` brings the resting accelerometer from 10.11 to 9.77 m/s^2;
   the gravity tilt is stable);
5. `T_imu_cam`: a constant offset only (the 1-2 deg tilt offset above).

**A/B on the first two takes (2026-11-21, Beat Saber, 408 s and 380 s, replayed; `head_drift2.py LOG 1 60 60`
aligns after the settling first minute):** on take 1 `gyro_bias_std` 1e-5 looked best (yaw within +-2.2 deg against
-4.0 for the live calibration, tilt stable, height drift halved; EuRoC and Pimax noise worse, 1e-6 worse), but on take
2 the same setting is clearly worse (-9.3 deg at 360 s against -1.7 deg for 1e-4), and live with 1e-5 it reached
-5.2 deg. The base calibration therefore stays at `gyro_bias_std` 1e-4 (a trial 1e-5 was reverted the same night).
What both takes show instead: the yaw error is not a steady walk but swings by several degrees between minutes with the
same shape for every noise model (so it follows the motion or the scene, not the bias), while the tilt stays within a
degree. The camera-IMU time offset was tried on take 2 (`--imu-offset-ns` -5, -2, +2, +5 ms): the yaw is sensitive to it
(-2 ms doubles the error to 9 deg) but the optimum is at the present offset (0 and +2 ms alike, |yaw| mean 2.2 deg),
so the offset is not the lever. Next: the gyro scale (factory `kg`), and a check whether Pimax itself re-aligns its
yaw against its map (its "error" would then be Pimax's correction, not ours).
A replay is not bit-exact against the live run (threads, `deterministic=0`): the same toml differed by up to 4 deg
at the end of take 2, so compare variants on several takes, not on one window.

The two offline takes with a Basalt replay (the EuRoC recordings of 2026-10-19) carry no Pimax reference and last
55 s, so they cannot rank these; the live log cannot be replayed because it holds no frames or IMU. The next live
session can be, with the take below.

### Head shadow take and replay

`PIBRIDGE_HEAD_SHADOW_TAKE=1` in the extra environment (with `PIBRIDGE_HEAD_SHADOW=1`) records exactly what the shadow
engine is fed, next to the log (a directory instead of `1`, such as `/mnt/g/Devel/pibridge-rec`, puts the two files there
under the same names): `head-shadow-*-take.bin` (the frame sets, `shadow_take.h`: the tiles, the frame time
given to the engine and the push time; raw 15 MB/s, about 18 GB for 20 minutes; `PIBRIDGE_HEAD_SHADOW_TAKE_ZLIB=1`
compresses them roughly 2:1 on a thread of its own) and `head-shadow-*-imu.csv` (the IMU samples as pushed, body axes,
libpibridge-cam imulog `I` lines). The camera thread only copies into a bounded queue; frame sets are dropped and
counted when the disk falls behind (`head shadow take: N frame sets, M dropped` at the end).
`PIBRIDGE_HEAD_SHADOW_TAKE_SEC=300` stops the take that many seconds after its first frame set while the session (and the
shadow log) go on: five minutes is enough for a yaw-drift A/B (the drift is 0.4–1.7°/min) and costs about 2.3 GB zlib.

```
pibridge-headtrack-replay head-shadow-X-take.bin head-shadow-X-imu.csv --vit .../libbasalt.so --slam-config VARIANT.toml \
    --ref head-shadow-X.csv --out run-VARIANT.csv
python3 ~/gamedev/ext/slamrec/tools/head_drift2.py run-VARIANT.csv 1 120
```

The replay pushes the IMU and the frame sets in the live order (a frame set once the IMU has reached its time plus the
take's own median lead), waits for the engine when its poses fall more than `--max-lag-ms` behind, starts it over
when it diverges as the live mode does (`--no-reset` to keep it), and writes the poses as src 1 rows; `--ref` copies
the live log's src 0 rows (Pimax) in front, so `head_drift2.py` compares the replayed Basalt with the Pimax of that
very session, per 2-minute window: the yaw error per minute is the number to drive down. `--imu-offset-ns` /
`--cam-offset-ns` shift one clock for the time-offset experiment. Basalt runs about 4.5x real time with 4 threads
(`num-threads=4` in the toml) and, on the same take and toml, reproduces its poses to the printed precision, so one
run per variant is enough. Variants are a copy of `~/.config/pibridge/slam/pimax-basalt-calib.json` with other
`*_noise_std` / `*_bias_std` values and a toml naming it (the app rewrites the originals at every start). The ones
to run first: the live calibration as it is; `gyro_noise_std` 2.82e-4 + `accel_noise_std` 0.016 (EuRoC); 1.97e-3 +
0.0817 (Pimax); the live one with `gyro_bias_std` 1e-5. On a 55-s offline take these four already differ from each
other by 0.3-0.9 deg of yaw, i.e. the yaw is sensitive to the noise model at the rate seen live.

## CustomHeadsetOpenVR

Needs `patches/chovr/chovr-linux-headtrack.patch` on top of the other four ([INSTALL.md](INSTALL.md)): the SLAM
headset stands for the Crystal Super or the Dream Air when the pose file's source is 2, and the controllers' vibration
goes to the request file.

A Monado SteamVR driver (`driver_monado`) left over from an older setup must not be registered with SteamVR
(`external_drivers` in `~/.config/openvr/openvrpaths.vrpath`): it would also claim the headset.

## Realtime priority

Not needed: neither headtrack nor the camera broker asks for it, and the picture is SteamVR's compositor's
(`vrcompositor-launcher` has its own `cap_sys_nice` from SteamVR).

## The old session

`io_headtrack` (default on) is not in the UI; `off` selects the older session through Monado's SteamVR driver, whose
code is still in the app but which PiBridge no longer builds, ships or supports.

## Stillness check (2026-11-21)

First evening with `--engine basalt` driving SteamVR (Beat Saber, 4 min): playable; the user saw the head "sway a
little" in the SteamVR home and a slightly lagging recovery. The driver saw 0 untracked and 0 invalid head poses
(46 torn reads, all held). What the logs can and cannot say:

- A `PIBRIDGE_CTRL_DUMP` carries the head pose on every controller IMU row (`I,0,...` columns 16-22, ~220 Hz), so a
  dump doubles as a head-output log. `ext/slamrec/tools/head_wobble_dump.py` looks at quiet 2 s windows (head turning
  < 3-6 deg/s, moving < 5 cm/s): Basalt live, detrended position RMS 1.3/0.7/1.7 mm (x/y/z), orientation
  0.05-0.08 deg; the Pimax engine's dump (win4) 0.5-1.7 mm and 0.15-0.3 deg in its few quiet windows. No extra wobble
  of Basalt at 2 s scale, and no holds or steps while worn.
- The head shadow CSVs (`head_wobble_shadow.py`, `head_wobble_shadow_rot.py`, src 0 vs src 2) put Basalt's output and
  Pimax's raw pose side by side: orientation disagreement 0.02-0.03 deg RMS (nothing); position difference 0.7-1.4 mm
  RMS in 2 s windows, residuals barely correlated (each engine's own mm noise, Pimax's is not smaller); in 6 s windows
  Basalt's vertical wanders 2.4 mm RMS (p90 5 mm, ~0.3 Hz) against Pimax's 0.9 mm. That slow vertical breathing (and
  the ~1 cm/min climb seen earlier) is the only measurable candidate for the "sway"; a 2-camera shadow, 4 windows.
- Not in any log: the live session's headtrack stdout (3DoF episodes, corrections, re-snaps) and the output's age.
  Next time: `pibridge-headtrack ... 2>&1 | tee /mnt/g/Devel/pibridge-rec/headtrack-HHMM.log`, and
  `pibridge-posetap --raw --secs 90 > posetap-basalt.txt` while standing still in the SteamVR home, then the same
  minute with `--engine pimax`: the two files compare the actual 1 kHz output (steps, ages) of both engines directly.
- Recovery after a loss is slow by design (`headpose.h`): the re-acquired pose is blended in with tau 0.15 s
  (0.4 s at rest, `PIMAX_SLAM_TAU_REST_MS`), never faster than 0.1 m/s + half the head speed (`v_min`, `k_v`),
  rotation tau 0.1 s; re-snap restores the room when yaw agrees within 3 deg. Whether the lag seen was this slide or
  Basalt's own re-initialisation needs the headtrack log.

**Found the same evening (sessions 21:12 and 21:55):** the "position moves a few centimetres, several times" the user
saw with Basalt live was the room map's `--follow` (every fix's 1-3 cm / 0.3-1.1 deg scatter applied as a drift
correction every 10-16 s, 19 glides in 4 min); retired in favour of `auto --confirm 12` (`docs/pibridge-roommap.md`).
A `PIBRIDGE_ROOM_FOLLOW=0` session of 7 min felt right to the user. Headset on the desk, cameras to the room (take
`head-shadow-20261121-215517`): Pimax's engine stands to 0.2 mm / 0.001 deg/min over 6 min; raw Basalt runs away
at ~3 mm/s in one direction and -6..-12 deg/min of yaw, so the shadow's still-hold reset it 30 times in 6 min and the
held output's yaw drifted -25 deg (each re-zero carries the drifted yaw into the restarted tracker, which repeats its
init transient). Replayed without resets: a 90 s transient after the put-down (15 cm, -8 deg), then +-3 cm; IMU noise
models x10 do not change it. Done the same night (output layer, `slam.cpp` / `headpose.cpp`):
- the still freeze no longer re-latches its orientation to the live one (the 0.04 deg deadband followed the tracker's
  drift step by step); the position may still re-latch within 1 mm;
- a re-zero while still aligns the fresh tracker to the orientation the gyro held since the still period began
  (`still_fix_`), not to the drifted tracker's;
- when the freeze releases, the tracker world is turned about the head to the gyro-held yaw (`Supervisor::yaw_adjust`;
  counted in `corr.yaw_realigned`) instead of the output sliding to the tracker's yaw;
- re-zeros back off 1, 2, 4, 8, 16 s while the headset stays still (`StillParams::backoff_max` 4; each restart repeated
  the 90 s init transient). To verify live: two minutes on the desk mid-session, the room's yaw must be where it was
  when the headset is worn again.

### The still state on a worn head (2026-12-05)

Live: standing still was fine, but a small head turn or lean made the picture ride along. Two holds did it, both
keyed on the gyro alone: the exact freeze (2026-11-22) held the orientation constant until the gyro passed 1.15 deg/s,
ignoring the live orientation (meant against the desk drift, -25 deg in 6 min), and the still hold kept the position
until the IMU's 0.5-s standard deviations rose. Two changes in `libpibridge-cam/src/headpose.cpp`:

- while frozen, the output orientation is the one at the freeze turned by the bias-corrected gyro since (`Predictor::
  gyro_delta`): a desk's quiet gyro keeps it constant as before, a worn head's small turns show;
- the tracker's own motion vetoes the still state (`HeadParams::still_trk_speed` 1.5 cm/s, `still_trk_rate` 0.5 deg/s
  over `still_window_ns`; `PIMAX_SLAM_STILL_TRK`, 0 = off): the cameras say whether the head moved, and a drift (3 mm/s,
  0.1-0.2 deg/s on the desk) stays far under.

On the Beat Saber IMU log of 2026-11-21 02:15 the worn head met the freeze's entry (max rate < 0.006 rad/s) in 0 % of
0.1-s windows and its hold band in 1 % (one 3.9-s stretch); the still entry (std < 0.0035 rad/s) in 0.9 %. Live test
pending.

### A runaway tracker, and restarts at a bad moment (2026-12-06)

The "constant drift" of 2026-12-05 evening, from the session logs (`floor diag` rows of headtrack.log):

- 13:03 (headset on the desk, 45 s quiet): the second still re-zero restarted Basalt; the fresh tracker had no
  landmarks and integrated the IMU alone, 0.06 m/s^2, -0.84 -> -27 m in 30 s. The still hold should have masked it,
  but the tracker veto of the still state (above, the same day) took the runaway for head motion: the hold released
  and the output followed the tracker. Worn again, that tracker crept 1-2 cm/s for the rest of the session.
- 13:14 (session start, headset picked up): Basalt set up in the hand took the motion for gravity, ran +5 m in 5 s
  (0.4 m/s^2, smooth, so only the 4 m/s jump test caught it at ~2 m/s), the loss held 4.85 m up, the restart 3 s later
  came mid-motion again; the room map then saw a tracker inconsistent with the room (87 matching frames, none agreeing
  within 4 s; the mapping walk's loop closed 7.7 cm / 0.54 deg off in 30 s).

Four guards (`slam::GuardParams`, `HeadParams::guard`; `PIBRIDGE_SLAM_GUARD=0` turns all of them off for an A/B):

- the tracker veto of the still state holds only while the IMU has been desk-quiet for less than `still_trk_veto_s`
  (3 s; a worn head is never desk-quiet that long) and for tracker speeds under `still_trk_runaway` (0.3 m/s; no lean
  of a quiet head is faster). Past either, the headset lies on the desk and the tracker's motion is its own;
- while still, a tracker moving away from the hold faster than `still_speed_m_s` (5 cm/s over the hold so far; a
  creeping tracker does 3 mm/s) is reset at once (one per `reset_every_ns`, 1 s) instead of after the 1..16 s
  back-off, which is for creeps: "re-zeroed: the tracker ran away (no landmarks)". The hold masks it;
- a tracker pose more than `max_rise_m` (2 m; a headset set up on the floor and worn standing rises 1.7 m) above or
  below its own origin (the head where it was set up) or
  `max_range_m` (15 m) away is a runaway however smooth: "position runaway (vertical)" / "position runaway", lost
  and held where it is; never re-acquired (the bound is absolute), so the reset comes;
- a reset after a loss waits for a quiet IMU (`HeadTracker::init_quiet`: bias-corrected gyro under 0.3 rad/s and
  accelerometer std under 0.2 m/s^2 over 0.3 s), at most `reset_wait_ns` (5 s) past its due time ("tracker reset due
  (...): waits for a quiet IMU"); pibridge-headtrack holds the session's first frame set back by the same test, at
  most 5 s ("first frame set to the engine after N held back"). Basalt sets its attitude up from the accelerometer and
  starts at rest.

Tests: `pibridge_cam_slam` (`runaway_while_still_is_reset_at_once_not_after_the_backoff`,
`a_pose_far_from_its_origin_is_a_runaway_and_the_reset_waits_for_a_quiet_imu`), `pibridge_cam_headpose`
(`a_moving_tracker_on_a_long_quiet_desk_keeps_the_still_state`, `init_quiet_tells_when_a_tracker_may_be_set_up`).
Also from that evening: the room setup's interim offset after a mapping walk (y = 0, "SteamVR owns the floor")
dropped the floor on the Monado backend for the 4 s until the final write; it keeps the vertical in place there.

### The room on the Monado backend: two layers (2026-12-06)

Until now the Monado backend's offset carried everything: `room_from_slam`, the floor shift (from the tracker origin's
height, `origin-height`) and `setup_from_room`, so a drift correction had to be composed with what the start wrote
(`app_from_room`) and a recenter moved the room under the setup. Now the two layers of the SteamVR scheme, modelled on
Pimax Play on Windows (the engine relocalises into its saved map; `pi_server` writes a chaperone with the standing pose
in the map frame): the offset is `room_from_slam` alone, y included (`World` applies its vertical on this backend as
before), so the output written to the pose shm IS the room frame; the room setup's floor / centre / forward / play
area live in the stage file the pose-shm driver applies as STAGE ([pibridge-roommap.md](pibridge-roommap.md) "The
Monado backend's stage"). `Daemon::recenter_now` on this backend: with a stage in place it runs `pibridge-roommap stage
recenter --backend monado` (the head's position and heading in the room frame become the centre and forward, the floor
is kept, saved into the room setup) and leaves the live world alone -- a `World` recenter would put the head at the
room's origin, which the stage then maps elsewhere; without a stage (no room placed yet) the live-world recenter is the
whole recenter, as before. Nothing else in headtrack changed. Not run live yet.

### Drift correction from the room map (2026-12-05)

Design and offline validation: `docs/research/head-yaw-correction.md` (Basalt's yaw drifts 0.6-1.7 deg/min with either
sign, tilt is stable; the room map is the one cross-session reference PiBridge has). Live that day (session 04:52) the
`auto --confirm 12` rewrite (72 mm / 0.97 deg) was glided in by `World::step` about the world origin, 1-3x faster
while the head turned at 44 deg/s, and the user saw the picture ride along with the head; a Basalt drift later moved the
world to the right over 8 minutes with nothing to correct it. Two pieces replace that, both behind the existing
`drift 1` offset file:

- **The applier** (`tools/headtrack/src/world.{h,cpp}`, `drift_step`): a `drift 1` offset is no longer glided. Its
  yaw is applied as a rotation about the **current head position** (the head does not move; the recenter composed
  after it is rigid) at a rate of 0.05 x the head's own yaw rate, only while that exceeds 5 deg/s, capped at
  1.5 deg/s, with a deadband of 0.75 deg (the relocaliser's own sigma); its horizontal translation at 0.10 x the head's
  horizontal speed above 0.10 m/s, capped at 5 cm/s, deadband 5 cm; nothing while `HeadTracker::is_still()` or
  `is_frozen()` (the gyro hold and the applier never act together) or while the output is 3DoF. A rotation gain of
  1 +- 0.05 is four times inside the 20 % detection threshold of Steinicke et al. 2010 (redirected walking). The
  vertical keeps the earlier behaviour (a drift offset's y glides at 5 cm/s; the estimator writes y = 0). The first
  offset of a session, a new room offset (recognised or set up) and the recenter are placed / glided as before; a
  `snap 1` fifth line (a confirmed jump) is glided in at once like a room offset. The headtrack log has one
  `floor/anchor: drift step` line per second while a step is taken (remaining yaw and head error, applied this
  correction and this session, the head's rates, `STILL` if ever) and one when the correction is within its deadbands.
  `PIBRIDGE_DRIFT_GLIDE=old` restores the previous glide (`hidden` the 2026-11-20 variant) for drift offsets. The inputs
  come through `Daemon::to_world` (`HeadMotion`: |angular velocity|, its vertical component, the horizontal speed, the
  still/frozen flag taken under `ht_mu_`). Tests: `pibridge_headtrack` (`drift_*`, `world_applies_a_drift_offset_*`:
  a head turning at 30 deg/s gets 0.0015 deg of world yaw per 1 ms tick = gain x its own step, the head's world
  position unchanged to 1e-9, nothing at rest, under 5 deg/s, still, or within the deadbands; the cap at 100 deg/s).
- **The estimator** (`pibridge-roommap auto --track`, and the gated `--confirm`; `tools/roommap/src/drift_estimator.h`,
  `track_room` in `roommap_setup.cpp`): pooled 4-s fits every 5 s with quality gates, a 5-fit median with a 3-of-5
  agreement test, a drift-rate plausibility limit (0.5 deg + 3 deg/min, +5 deg for 60 s after a loss and the start),
  five implausible consensuses in a row = a confirmed jump written with `snap 1`; a write only when the filtered target
  moved by over 0.1 deg or 5 mm from the last written one. `docs/pibridge-roommap.md` has the flags and the gates.

The app passes `auto --confirm 12 --track --dry-run`: the confirm observes for up to 45 s after the 12 s and writes one
gated, agreed correction (or none); the continuous estimator logs its decisions and writes nothing until
`PIBRIDGE_ROOM_TRACK=1` is in the extra environment. **2026-12-06, the first session whose fits passed the gates** (room
"home", 25-26 frames, 2000-3000 inliers per fit): 8 writes in 75 s, the yaw estimate wandered -0.3..-1.7 deg and back to
+2.5 deg within 3 minutes (the fix's own scatter with where the head stands, not a drift), the position estimate by
+-3 cm, and the applier turned every write into the world moving while the head moved (1.15 deg in one second at a
0.58 m/s head motion): the user felt "the environment riding along with the head". Hence the dry run; the write
deadbands (0.1 deg / 5 mm) sit far below the per-fit scatter and must be redone from dry-run data before writes return.

**The first live test** (section F of the design), two sessions, nothing of it done yet:

1. Dry run, Pimax driving: `PIBRIDGE_HEAD_SHADOW=1` with a take (`PIBRIDGE_HEAD_SHADOW_TAKE=/mnt/g/Devel/pibridge-rec
   PIBRIDGE_HEAD_SHADOW_TAKE_ZLIB=1`) and `pibridge-roommap --backend steamvr auto --track --dry-run` (started by hand
   after the session is up, or the app's roommap command edited): 20 min of Beat Saber. roommap.log then has every fit
   with its window times and the estimator's decisions; `head_yawcorr_reloc.py` against the shadow log gives the
   relocaliser's noise over a full session, the CPU cost of the observer is in the session's `*-sys.csv`.
2. Basalt driving, correction on: `pibridge-roommap --backend steamvr auto --track` (gain 0.05, deadbands 0.75 deg /
   5 cm, cap 1.5 deg/s are the defaults; `PIBRIDGE_DRIFT_GLIDE` unset), headtrack's stdout through `tee`. Checks: the
   user sees no slide at rest and none while turning (ask before telling what to look for); two minutes with the
   headset on the desk mid-session, the yaw where it was when worn again and no fit accepted with a still window; the
   `drift` residual of the fit lines stays within +-1 deg over the session; `pibridge-roomsetup`'s boundary is where it
   was at the end. Failure modes to look for in the logs: any `drift step` line with `STILL`, any accepted fit with a
   still window, the count of confirmed jumps in the summary line.
