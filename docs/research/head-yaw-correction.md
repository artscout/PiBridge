# Correcting Basalt's yaw drift from the room map without touching the head

Research and design, 2026-12-05. Offline only: nothing in the live path was changed, no headset was used. Scripts are in
`~/gamedev/ext/slamrec/tools/head_yawcorr_*.py`; the intermediate dataset and run outputs were in the session's
scratch directory (`/tmp/claude-1000/.../scratchpad/reloc-021522/`, `sim-*.txt`) and can be re-made with the commands
below.

## What is established (docs/pibridge-headtrack.md "What drifts: yaw, not tilt")

Basalt against the Pimax engine on 20-min Beat Saber sessions: tilt stable to tenths of a degree, yaw drifting
0.6-1.7 deg/min with either sign and swinging by several degrees between minutes, uncorrelated with the head motion in
10-s windows. The ~25 cm "position error" is that yaw times the ~1.8 m lever arm to the alignment origin; the vertical
drifts ~8 cm in 20 min. Yaw and horizontal translation are the directions a VIO cannot observe from gravity. Pimax's
own engine keeps no cross-session room memory (memory note `pimax-slam-no-room-memory`); PiBridge's room map does, so
this is the one place PiBridge can do better than Pimax, provided the correction is never mistaken for head motion.

The principle agreed on, verified below: (1) never correct the head pose, correct the transform room <- VIO world,
which is constant in truth; a relocalisation at a frame gives T_room_from_cam, the VIO gives T_vio_from_cam at the same
time, T_room_from_vio = T_room_from_cam * inv(T_vio_from_cam): the head motion cancels, the residual holds drift and
relocaliser noise only; (2) correct only yaw and horizontal translation, never tilt; (3) filter the relocaliser with a
median over the last N fits, an agreement test and a drift-rate plausibility limit; (4) apply the correction only while
the user turns, at a small fraction of their own yaw rate, with a hard cap, nothing at rest.

## A. How the pieces fit today

**VIO poses.** `pibridge-headtrack`, process of the inside-out session. The engine's poses come out of
`vit_->poses()` (`tools/headtrack/src/headtrack.cpp:1357`, `EnginePose{ts_ns, p, q, v}`, Basalt's z-up IMU pose, one
per frame set at 25 Hz). `Daemon::basalt_head` (headtrack.cpp:1345-1397) turns them y up and feeds the output layer
(`cam::headpose::HeadTracker`, `libpibridge-cam/include/pibridge/cam/headpose.h:432`), which composes
`world_from_slam` (yaw + translation, the `Supervisor`'s `w_q_`/`w_t_`, `slam.h:367,409-410`) with the gravity tilt and
the continuity correction (`headpose.cpp:804-834 eval`, `:836-947 decay/head`). `ht_->head(now)` is asked at 1 kHz
from `output_loop` (headtrack.cpp:1637-1813, `sleep_for(1ms)` at :1813; the engine is polled every 4 ms, :1360).

**The ring the relocaliser reads.** `Daemon::to_world` (headtrack.cpp:850-859) hands that output-layer head pose to
`World::update` (`tools/headtrack/src/world.cpp:322-390`), which records it into the head ring
`$XDG_RUNTIME_DIR/pibridge/steamvr/anchor.head` at most every 3 ms (`World::record`, world.cpp:182-201; flags bit 0 =
position tracked) and applies `recenter * offset * raw`. So the ring holds the **output layer's world**, after the
supervisor's `world_from_slam`, `yaw_adjust`, tilt and blends, not the engine's raw pose, and it holds the **head
origin**, not the IMU (Monado's driver did the same: `pimax_hmd.c:771,807` pushed the head relation). The relocaliser's
rig takes the ring pose as the IMU body (`libpibridge-roommap/include/pibridge/roommap/stereo.h:59-60`, `rec.h:5-6`);
`head_in_imu` is (-0.0008, -0.0786, 0.0392) m on this headset (headtrack.log). Measured below: this 8.8 cm mismatch does
not matter (the map was built with the same convention; 0.61 vs 0.65 deg, 2.9 vs 3.0 cm either way).

**The offset.** `pibridge-roommap auto` (process of its own, `tools/roommap/src/roommap_setup.cpp:1364-1440
cmd_auto`) relocalises at the session start and writes `anchor.offset` (`room_from_slam` as `pose`, y forced to 0 for
SteamVR: the chaperone carries the floor); `auto --confirm 12` recognises once more 12 s later. `World::refresh_offset`
re-reads the file every 250 ms by mtime (world.cpp:203-262); a `drift 1` fourth line marks a drift correction that
keeps the user's recenter (`generation_` is not bumped, world.cpp:251) and glides (`World::step`,
world.cpp:270-320: 0.05 m/s and 2 deg/s, up to 3x while the head turns faster than 60 deg/s; `PIBRIDGE_DRIFT_GLIDE=hidden`
3 mm/s + 0.6 mm/s per deg/s, 0.05 deg/s + 0.01 deg/s per deg/s). The glide interpolates the offset's translation and
rotation **independently, about the world origin** (world.cpp:297-300), so a yaw glide of dpsi moves the head by
dpsi x |head - origin| (1.8 m lever: 3 cm per degree). That, plus writing every fix, is what the user saw as the world
sliding (docs/pibridge-roommap.md, the retired `--follow`).

**Relocaliser results.** `follow_room` (roommap_setup.cpp:1210-1360) calls `cmd_relocalize --source broker --seconds 6`
(roommap_main.cpp:623-763). `live::capture` (`libpibridge-roommap/src/live.cpp:18-70`) takes every tracking frame set of
the broker (tiles 0/1, 25 Hz) and the ring pose interpolated within 100 ms (live.cpp:55-66); every frame is matched
(`align::observe`, ORB + 4-DoF PnP, `align.h:56`) and the capture **stops at the first fix**: `first_fix`
(roommap_main.cpp:685-692, `align.h:93-98 AcceptParams`: 12 frames agreeing within a 4-s window, 300 inliers). Live
that is "first fix after 0.44 s" in every roommap.log of November: a fix is a joint fit over **12 frames, half a second
at one head pose**, not over the 6 s captured. The 6-s pooled fit (`align::joint_fit` over all observations,
`window_fits`, align.h:91-104) exists but is only printed, never used for the offset. A fix's `RelocResult`
(`store.h:37-50`: yaw, t, frames, inliers, rms, sigma) goes to a toml file, then `write_offset_drift`
(roommap_setup.cpp:1341). Keyframe timestamps are the frame times (`FrameObs::ts_ns`, align.h:42; the fit's `span_ns`,
align.h:80); the VIT interface exposes no engine keyframes, and none are needed: the fit is over frames, each with its
ring pose.

**Reset events.** A tracker reset or re-acquisition is known to headtrack only (`events::RESET_WANTED / ACQUIRED /
LOST`, headtrack.cpp:1368-1377; `Supervisor::rezero`, slam.cpp:700-716). The relocaliser process can see a loss in the
ring: flag bit 0 (position tracked) is clear while 3DoF (world.cpp:196), and the output layer keeps the world
continuous across a loss (held position, yaw-corrected 3DoF, `slam.h:13-15`), so a reset is **not** a large jump of the
ring world; the error it leaves is the yaw the gyro drifted while lost.

**The still gyro hold (ddf42c9).** While the IMU says desk-quiet (`HeadTracker::still_test`, headpose.cpp:719;
`still = 0.20 deg/s over 0.5 s`), the output freezes its orientation (`freeze_step`, headpose.cpp:949-995), a re-zero aligns the fresh
tracker to the gyro-held orientation (`still_fix_`, slam.cpp:705-706, :743-745), and when the freeze releases the
tracker world is turned about the head to the held yaw (`Supervisor::yaw_adjust`, slam.cpp:718-730, called from
headpose.cpp:983-989, counted in `corr.yaw_realigned`). `yaw_adjust(dyaw, head)` is exactly a yaw rotation of the world
about the head: the head stays, `w_q_` and `w_t_` change. `HeadTracker::is_still()` / `is_frozen()` (headpose.h:446,
458) are public.

**Smallest insertion point.** Two pieces, both in code that exists:

- the **estimator** replaces `follow_room`'s "write every fix" (roommap_setup.cpp:1259-1353) in `pibridge-roommap
  auto` (a new `--track` mode): continuous observation at 5-6 Hz (`--every 4`), a pooled 4-s `joint_fit` every ~5 s
  instead of `first_fix`, the gates of section C, and a `drift 1` offset written only when the filtered target
  changes. It already has the lease (`take_lease(pid, Role::Auto)`, :1337), the map, the ring and the offset format.
- the **applier** replaces the glide in `World::step` (world.cpp:270-320) for `drift_` offsets: yaw about the head,
  translation at the gain law, nothing while still. It needs two more inputs from headtrack: the head's yaw rate
  (the vertical component of `d.angular_velocity`, already in `to_world` at headtrack.cpp:853 where only its norm is
  passed) and `ht_->is_still() || ht_->is_frozen()` (available in `output_loop`, headtrack.cpp:1650). That is a
  signature change of `World::update` (world.h:43) and one call site.

The alternative, applying inside the output layer through `yaw_adjust`/`shift_world` (slam.cpp:508-512, 718-730), is
not recommended: the room offset, the lease, the recenter and the `drift` semantics live in `World`, and the
relocaliser process would then have to be told what the supervisor did. With the applier in `World`, the ring keeps
showing the uncorrected world and the start offset O stays what `auto` wrote: the fits measure the remaining drift
directly.

## B. The relocaliser's noise, measured offline

No existing data paired relocaliser fits with a truth engine, but the pieces to make it existed: the head shadow take
of 2026-11-21 02:15 (`/mnt/g/Devel/pibridge-rec/head-shadow-20261121-021522-take.bin`, 5.0 GB zlib, 10201 frame sets
of the lower pair at 25 Hz, Beat Saber, 408 s) with its shadow log (`~/.local/share/pibridge/head-shadow/head-shadow-
20261121-021522.csv`: src 0 Pimax driving = truth, src 1 Basalt shadow; every take record has a src 1 row at the very
same nanosecond), and the room map `~/.local/share/pibridge/rooms/steamvr/home` (51 keyframes, 9584 points, built
2026-11-21 16:14 in the same room; its start fixes in the session logs of that night agree with the take's session to
a degree and 10 cm).

```
head_yawcorr_take2euroc.py TAKE.bin SHADOW.csv OUT --every 2        # EuRoC layout + tracking.csv from src 1 (5101 sets, 2.2 GB)
pibridge-roommap --backend steamvr relocalize --rec OUT/euroc_take --tracking OUT/tracking.csv \
    --map ~/.local/share/pibridge/rooms/steamvr/home --every 1 --window 4 --threads 4 > reloc-w4.txt
head_yawcorr_reloc.py reloc-w4.txt SHADOW.csv                        # fits against the truth
```

4820 of 5100 frame sets matched the map (72 s on 4 threads under `nice`: 56 ms of one core per frame set). For each
window fit F_w (room_from_basalt, yaw + t) the truth alignment A_w (pimax_from_basalt over the same seconds) is taken
from the log and C_w = F_w * inv(A_w) = room_from_pimax, constant in truth, is compared across windows:

| fit window | windows | residual yaw RMS / robust sigma / p50 / p90 / max (deg) | beyond 1 deg / 2 deg | horizontal residual RMS / p90 / max (cm) | vertical RMS (cm) |
|---|---|---|---|---|---|
| 1 s (12 frames, what the live `first_fix` uses) | 361 | 1.23 / 0.77 / 0.52 / 1.89 / 10.9 | 26 % / 7.5 % | 3.2 / 4.7 / 11.4 | 1.4 |
| 4 s (~48 frames) | 100 | 0.65 / 0.57 / 0.39 / 0.95 / 2.63 | 7 % / 2 % | 3.0 / 4.7 / 8.6 | 1.3 |
| 10 s (~100 frames) | 40 | 0.61 / 0.58 / 0.39 / 0.81 / 1.69 | 7.5 % / 0 | 3.0 / 5.0 / 8.1 | 1.2 |
| 4 s, ring poses as the head origin (the live convention) | 100 | 0.61 / 0.54 / 0.36 / 0.95 / 2.06 | 6 % / 1 % | 2.9 / 4.3 / 9.5 | 1.3 |

The relocaliser tracks Basalt's drift: over the take the truth yaw swings +2.3 -> +3.0 -> -1.5 -> +1.9 deg and the
fits follow it window by window. Its own error has two parts: a white part that averages down from 1 s to 4 s windows
(0.77 -> 0.57 deg robust sigma) and a **slow part of +-0.5-1 deg that longer windows do not remove**: the residual stays
-0.4..-2.1 deg from 88 to 136 s and +0.5..+1.0 deg from 264 to 296 s, i.e. it depends on where the head is and which
part of the map it sees (map/viewpoint error). The 10-s windows gain nothing over 4 s. Horizontal error 3 cm RMS, p90
5 cm, max 9 cm, the same for every window length. The relocaliser's own `formal 1-sigma` (0.05-0.13 deg in every live
log) is 5-10x too optimistic and must not be used as the weight; the `frame spread` (per-frame hypothesis scatter,
8-130 mm / 0.3-2.8 deg live) and `rms` are the usable quality numbers. Outliers: with 1-s fits 7.5 % of the fits are
over 2 deg off and the worst is 10.9 deg; with 4-s fits 2 %, worst 2.6 deg.

The live logs agree. Session 2026-11-21 20:49 (Basalt driving, `--follow 16`): thirteen fixes 16 s apart with yaw
-48.08, -50.15, -50.30, -47.91, -46.05, -48.23, -46.01, -46.66, -47.71, -47.69, -47.05, -47.44, -49.50 deg (std 1.4 deg,
+-2 deg between consecutive fixes, too fast to be drift), every one written and glided. Session 21:12: two of ten fixes
jumped 4.3 and 10.6 deg (-75.08 and -60.57 against -69..-71) with rms 0.5 deg and 500 inliers, so a confident-looking
single fix can be grossly wrong; the "next fix must agree" rule rejected them. The `confirm` fixes of 2026-11-22
corrected the start fix by 0.4-2.8 deg and 7-17 cm at 12 s, which is the start-up noise of Basalt (settling) plus one
1-s fix's noise, not drift.

So the measured noise model for the estimator: per 4-s fit, yaw sigma 0.57 deg of which ~0.4 deg white and ~0.4 deg
correlated over 30-60 s, 2 % outliers beyond 2 deg (7 % with 1-s fits); horizontal 3 cm RMS, p90 5 cm. Against a drift
of 0.6-1.7 deg/min, one 4-s fit is worth about 20-40 s of drift.

What should still be recorded (not possible offline): a 20-min take with Pimax driving and the Basalt shadow
(`PIBRIDGE_HEAD_SHADOW=1 PIBRIDGE_HEAD_SHADOW_TAKE=/mnt/g/Devel/pibridge-rec PIBRIDGE_HEAD_SHADOW_TAKE_ZLIB=1`, no
`_TAKE_SEC`, about 7 GB) to measure the slow part of the relocaliser error over the whole play area and a session
long enough for the full 8 deg drift; the 7-min take only reaches +-3 deg.

## C. The estimator

Runs in `pibridge-roommap auto --track` on the ring and the broker frames; writes `drift 1` offsets.

**Inputs per fit.** Every ~5 s: `joint_fit` over all frames observed in the last 4 s (observe at 5-6 Hz, `--every 4`
of the 25 Hz tracking frames: 20-25 frames, ~0.3 of a core; the 1-s `first_fix` of today is replaced). A fit is used
when frames >= 15, inliers >= 300, rms <= 1.0 deg, frame spread <= 3 deg and <= 15 cm, and no ring sample in its window
had flag bit 0 clear (3DoF) or stood still (no ring motion over 0.5 s: the gyro hold's regime, see D). Its result is
F_k = room_from_world over the window, with the window's centre time t_k.

**State.** O = the start offset (room_from_world at placement, `last-reloc.toml`, as `follow_room` has it,
roommap_setup.cpp:1221-1230); the filtered drift target D_hat (yaw, horizontal t); the time of its last change; a
buffer of the last N = 5 fits (about 25 s); a counter of consecutive implausible consensuses; the time of the last
loss seen in the ring.

**Residual.** D_k = inv(O) * F_k is how far the ring world has drifted from the start (yaw_D = yaw_F - yaw_O,
t_D = R(-yaw_O) (t_F - t_O)); the head's position error at that time is D_k(head) - head, with head = the ring pose at
t_k. Because the applier works in `World` (after the ring), the fits measure the remaining drift directly; the
applier's own change since t_k (known to headtrack, not to the estimator) is at most cap x 2 s and is ignored.

**Update.** With the buffer holding >= 3 fits: m = median of the buffer's yaw_D; the fits within 0.6 deg of m agree;
fewer than 3 agreeing = no consensus, nothing happens (a lone outlier never moves anything; the 15 % outlier run in E
confirms it). With consensus, the candidate is yaw m and the median horizontal error of the agreeing fits. Plausibility:
|candidate - D_hat| <= 0.5 deg + 3 deg/min x (time since D_hat last changed) (the measured drift is 0.6-1.7 deg/min and
swings; 3 deg/min with a 0.5 deg floor passed 94 % of consensuses in the simulations). An implausible candidate is
rejected and counted; after 5 in a row (about 25 s of agreeing fits that all say the world jumped) it is accepted as a
confirmed jump. Accepted: D_hat = candidate, the offset `O * D_hat` (= the filtered fit) is written with `drift 1`,
nothing is written when the change is under 0.1 deg and 5 mm.

**Tracker loss / reset.** The ring shows a loss (flag bit 0 clear) and headtrack re-acquires with a world kept
continuous by the output layer, so the room is not lost; the error after it is the gyro's yaw drift during the loss
(small for seconds, degrees for a minute). After a loss the buffer is cleared and for 60 s the plausibility allowance
is widened by 5 deg so the first consensus after it is taken at once; a candidate further than 5 deg from the applied
offset is also marked `snap` (a fifth line, or a larger drift-glide flag) so the applier places it through the output
layer's ordinary blend instead of waiting for head turns. The same marking serves the start fix.

**Vertical.** Not estimated in this step: the chaperone carries the floor, `World` zeroes a room offset's y
(world.cpp:247), and the retired follow's y was the "lean compensation". The relocaliser's vertical residual
(1.3 cm RMS, p90 2.5 cm) against Basalt's 8 cm in 20 min says it is correctable later with the same gate plus a
posture guard; it should be logged from the start.

## D. The applier

In `World::step` (world.cpp:270-320) for `drift_` offsets, every output tick (1 kHz), with the head's world angular
velocity and the still/frozen flag passed into `World::update`.

**Yaw about the head.** The remaining yaw error e = yaw(offset_) - yaw(applied_) (wrapped). A step dpsi is taken only
while |e| > 0.75 deg (deadband: the relocaliser's own sigma; below it the correction would chase noise, measured in
E), only while |head yaw rate| >= 5 deg/s, and never while still or frozen: dpsi = sign(e) x min(|e|, g x |yaw rate| x
dt, cap x dt) with **g = 0.05** and **cap = 1.5 deg/s**. The applied offset is turned about the current head
position h = compose(applied_, raw).p: applied_.q <- qyaw(dpsi) * applied_.q, applied_.p <- h - R(applied_.q) raw.p, so
the head does not move (the recenter composed after it is rigid and keeps that). Today's `step` turns about the origin
(world.cpp:297-300), which is what moved the world by centimetres per degree.

**Horizontal translation.** The remaining head position error is the target's implied head position minus the
applied one (D_hat(h) - h, horizontal part). A step is taken only while it exceeds 5 cm, only while the head's
horizontal speed is >= 0.10 m/s, never while still: |dp| <= min(0.10 x speed, 0.05 m/s) x dt, along the error.

**Why these numbers.** Steinicke, Bruder, Jerald, Frenz and Lappe, "Estimation of Detection Thresholds for Redirected
Walking Techniques", IEEE TVCG 16(1), 2010 (https://www.uni-muenster.de/imperia/md/content/psyifp/ae_lappe/freie_dokumente/stein__bruder__jerald__frenz__lappe_2010.pdf):
in a two-alternative forced-choice experiment users could be turned physically about 49 % more or 20 % less than the
virtual rotation without noticing (rotation gains 0.67-1.24 undetected), walked 14 % less or 26 % more than the virtual
distance (translation gains 0.86-1.26), and bent onto a circle of 22 m radius while believing they walked straight. A
world turning at 5 % of the head's yaw rate is a rotation gain of 0.95 or 1.05 depending on the sign of the error, four
times inside the 20 % lower margin; 10 % (gain 0.90/1.10) is still twice inside and corrected no better in E, so 5 % is
the choice and 10 % the ceiling. The horizontal gain of 10 % of the head's speed is inside the 14 % lower translation
threshold. Rotation gains are the technique of redirected walking since Razzaque, Kohn and Whitton, "Redirected
Walking", Eurographics 2001 (short presentations), where the scene is turned while the user turns their head; the
survey Nilsson et al., "15 Years of Research on Redirected Walking in Immersive Virtual Environments", IEEE CG&A 2018
(https://www.cs.purdue.edu/cgvlab/courses/490590VR/notes/VRLocomotion/15YearsOfRedirectedWalking.pdf) collects the
threshold studies; later work (Hutton et al. 2018, Williams et al. 2025) finds thresholds vary by person and content,
which is why the gain stays well inside the group threshold and the cap bounds the absolute rate: at 1.5 deg/s a 3 deg
error takes 2 s of turning, while nothing moves faster than that whatever the head does. The deadband of 5 deg/s on the
head's yaw rate keeps the gain law away from the regime where the scene is nearly static and any scene motion is seen
(a 0.3 deg/s world turn under a 6 deg/s head turn is 5 %, under a 1 deg/s drift of the head it would be 30 %).

**Interaction with the still gyro hold (ddf42c9).** The hold acts while the IMU is desk-quiet (0.2 deg/s): the
applier is off then by its own rule (still/frozen flag and the 5 deg/s deadband), so the two never act together. When
the freeze releases, `yaw_adjust` turns the ring world by the held-vs-tracker yaw difference at once (headpose.cpp:
983-989); a fit whose window straddles that moment sees a step, which is why fits with still ring samples are dropped
(C) and the buffer is cleared after a loss. Both corrections are rotations about the head, so neither moves the head.
After a long still period the room's yaw is where the gyro held it; the map then confirms or corrects it at the gated
rate, which is the intended division of labour: the gyro over seconds and minutes at rest, the map over minutes while
worn.

**Why tilt and vertical stay untouched.** Tilt is observed by the VIO from gravity and is stable to tenths of a degree
over 20 min; the relocaliser's fit is 4-DoF (yaw about up + translation, `pnp.h`, `align.h:6-8`) so it carries no tilt
to inject, and `World` must keep it so (a 6-DoF offset interpolation would). The vertical is the chaperone's floor;
moving it under the user is what the retired follow did with every fix's 1-3 cm scatter and a crouch (section C).

## E. Validation on the head-shadow logs

`head_yawcorr_sim.py LOG [--reloc RELOC_STDOUT]`: the truth (Basalt's yaw error about Pimax's vertical and its
horizontal error after one alignment, `head_drift2.py`'s method), the Pimax head's yaw rate and speed as the user's
motion, desk-still from the Pimax motion (|w| < 0.5 deg/s and v < 1 cm/s over 0.5 s), the estimator and applier of C
and D at 20 Hz. Relocalisations either synthetic (every 5 s over 4-s windows: the truth over the window + 0.4 deg white
+ 0.4 deg bias with a 45-s time constant + 2.5 cm, 7 % outliers of 2-6 deg / 15 cm, seed 1; the start fix carries its
own noise as live) or the real window fits of section B on the 02:15 take. Defaults as in the first table; the
deadbands and gain of D (`--dead-yaw 0.75 --dead-pos 0.05 --gain 0.05`) in the second.

| log | fixes | yaw error RMS raw -> corrected (deg) | p90 | max | time over 2 deg raw -> corrected | horizontal RMS raw -> corrected (cm) | fixes accepted / no consensus / implausible |
|---|---|---|---|---|---|---|---|
| 20261120-233325 (20 min Beat Saber, drift to +8 deg) | synthetic | 4.10 -> 1.06 | 7.47 -> 1.80 | 9.09 -> 2.72 | 54 % -> 5 % | 11.9 -> 4.0 | 172 / 45 / 14 |
| 20261120-011350 (15 min, drift to -10 deg; aligned at 60 s) | synthetic | 6.78 -> 3.70 (the 55 deg start transient before the alignment is in both) | 9.36 -> 1.49 | - | 67 % -> 6 % | 7.6 -> 5.7 | 114 / 36 / 15 |
| 20261121-021522 (7 min, swings +-3 deg) | real 4-s fits | 1.70 -> 1.18 | 3.08 -> 1.82 | 3.97 -> 3.85 | 30 % -> 8 % | 7.1 -> 4.9 | 69 / 8 / 16 (2 overrides) |
| 20261121-021522 | real 10-s fits every 10 s | 1.70 -> 1.77 | 3.08 -> 3.08 | | 30 % -> 32 % | 7.1 -> 6.5 | 21 / 8 / 7 |

Per minute on the 20-min log (default run): raw yaw error p50 +0.5 to +0.9 deg in minutes 0-7, then +1.8, +2.3, +2.3,
+2.9, +3.2, +4.4, +4.9, +6.2, +7.2, +7.3, +8.1, +8.0 deg; corrected p50 between -0.1 and +1.8 deg in every minute (the
worst minute +1.78 at minute 4, where the raw error was +0.83: the estimator chased its own noise while the drift was
still small), +0.2 in the last two minutes; applied correction +8.0 deg at the end. Horizontal error p50 26 cm raw in
the last minute, 3.7 cm corrected.

With the D values (`--dead-yaw 0.75 --dead-pos 0.05`, gain 0.05): 20-min log 4.10 -> 1.01 deg RMS, p90 1.62, max 2.88,
2 deg exceeded 3 % of the time, horizontal 11.9 -> 3.8 cm, only 11.5 deg of yaw applied in total in 447 ticks; the real
fits 1.70 -> 1.05 deg, p90 1.61, max 3.20, 2 deg exceeded 6 % (raw 30 %), 4.9 deg applied in 102 ticks. Gain 0.10
instead of 0.05: 1.00 deg (no better). N = 8 instead of 5: 1.16 deg (lag). 15 % outliers, seed 2: 0.88 deg (the
consensus gate holds; 71 of 233 fixes had no consensus).

Imperceptibility, every run: the largest step per 50-ms tick 0.075 deg (= the 1.5 deg/s cap), the world's yaw rate
exactly the gain times the head's while applying (p50 and max 0.050 or 0.100), **0.0 % of the correction applied while
desk-still and 0.0 % while the head's yaw rate was under 5 deg/s**; the largest horizontal step 2.5 mm per tick
(5 cm/s) at >= 10 cm/s head speed only. The 01:13 log's "max 55 deg" is Basalt's start transient before the 60-s
alignment, present in raw and corrected alike, and its last minute's 26 cm horizontal is the Pimax reference running
out at the end of the log, not the applier.

What the simulation says about the design: the estimator's 25-s memory is the right order (10-s fits every 10 s with
N = 5 lag the +-3 deg swings of the 02:15 take and make it worse); the floor of about 1 deg RMS corrected error is the
relocaliser's slow viewpoint-dependent error plus the drift between fits, not the applier (gain 0.05 and 0.10 give the
same); the deadband of 0.75 deg stops the estimator from adding its noise to a still-small error (minutes 1-6 of the
20-min log), and the correction then only acts when it is worth 2-3x the noise. Against 8 deg and 26 cm after 20
minutes today, 1 deg and 4 cm with nothing applied while still.

Limits of the simulation: the user's motion is Pimax's, not the output layer's (same thing to within the latency);
the still test is from motion, not the IMU; the synthetic noise model is from one 7-min take; the real-fit run has
only 7 minutes and 95 fits.

## F. Open risks and the first live test

Risks, in order:

1. **The map's slow error.** The +-0.5-1 deg viewpoint-dependent part of the fits (B) bounds the result at ~1 deg RMS
   and would be a slow wobble of the room of that size with where the user stands. A better map lowers it (`--refine`,
   more loops, the upper camera pair which sees more texture, docs/libpibridge-roommap.md "Crystal Super"); a 20-min
   take with truth (B) measures it over the whole play area. If it is larger in other rooms the deadband goes up, not
   the gain.
2. **CPU.** Observing at 5-6 Hz costs ~0.3 of a core (56 ms per frame set measured under `nice`); the live sessions
   already ran at load 8.5 on 8 cores with the shadow engines. Run it at `nice 10`, one thread, and skip frames when
   the queue grows; a late fit is harmless, a starved compositor is not.
3. **Confirmed jumps that are not jumps.** Five agreeing implausible consensuses in a row (25 s) are taken as a jump
   and placed at once. A place in the room where the map is wrong by several degrees for half a minute would be taken
   as a jump and later corrected back at the gated rate. The dry run (below) shows whether such places exist.
4. **The 3-DoF frames.** Fits over windows with a loss, a still period or a `yaw_adjust` release are dropped; a loss
   longer than the buffer's memory restarts the estimator with a widened gate. If losses are frequent (dark scene) the
   estimator rarely runs and the yaw is the gyro's: no worse than today.
5. **The recenter.** A `drift 1` offset keeps the recenter (world.cpp:251). The yaw step about the head is taken
   in the applied-offset frame; the recenter composed after it is rigid, so the head stays. To be checked once in code
   review rather than assumed.
6. **Pimax as truth.** The B residual includes whatever Pimax's engine does to its own yaw; it stands to 0.001 deg/min
   on the desk (docs/pibridge-headtrack.md "Stillness check") but may re-align while worn. The sign of every number in
   E is against Pimax.

First live test, two sessions:

1. **Dry run, Pimax driving.** `PIBRIDGE_HEAD_SHADOW=1`, the take (B), and `pibridge-roommap auto --track --dry-run`
   (fits and the estimator's decisions logged to roommap.log with their window times; nothing written). 20 min of Beat
   Saber. Afterwards `head_yawcorr_reloc.py` on the logged fits against the shadow log gives the relocaliser's noise
   over a full session and the estimator's decisions can be replayed with `head_yawcorr_sim.py --reloc`; the CPU cost
   of the observer under game load is read from the session's `*-sys.csv`.
2. **Basalt driving, correction on**, 20 min, gain 0.05, deadband 0.75 deg / 5 cm, cap 1.5 deg/s, headtrack's log
   (`tee`) with every applied step and every written offset. Checks: the user sees no slide at rest and none while
   turning (ask before telling what to look for); two minutes with the headset on the desk mid-session, the yaw where
   it was when worn again (the gyro hold) and the estimator paused (no fits with still windows); the room's yaw error
   from the fits (D_k of the dry-run format) stays within +-1 deg over the session against the +-3..8 deg of today's
   logs; `pibridge-roomsetup`'s boundary is where it was at the end. Success is the user not noticing anything and the
   residual log saying it worked; failure modes to log: any step while `is_still`, any fit accepted with a still
   window, the count of confirmed jumps.
