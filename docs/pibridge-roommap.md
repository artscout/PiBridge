# pibridge-roommap, pibridge-room, pibridge-anchor

The room-map tools (`tools/roommap/`), C++ ports of omarchyvr's `omarchyvr-roommap`, `omarchyvr-room` and
`omarchyvr-anchor` (MIT OR Apache-2.0, pin `5ffbcc5`). Same subcommands, options, output and files as the Rust tools;
error lines start with the PiBridge name. Libraries: `docs/libpibridge-roommap.md`, `docs/libpibridge-anchor.md`.

```
pibridge-roommap build      (--rec DIR [--tracking CSV] | --source broker [--seconds 60]) [--name NAME | --map DIR]
                         [--every N] [--kf-dist M] [--kf-angle DEG] [--no-loops] [--refine [--keep-unrefined]]
                         [--min-keyframes N --extend S] [--append]
pibridge-roommap relocalize (--rec DIR [--tracking CSV] | --source broker [--seconds 15]) [--name NAME | --map DIR]
                         [--every N] [--window S] [--threads N] [--result FILE] [--apply [--no-floor]]
pibridge-roommap apply      [--name NAME | --map DIR] [--result FILE] [--pid N] [--dry-run] [--no-floor]
pibridge-roommap info | export [--out F.json] | view [--out F.html] [--open]   [--name NAME | --map DIR]
pibridge-roommap floor      detect|drift|touch|set|show|follow|preview ...
pibridge-roommap setup      fast|full|show [--name NAME] [--label TEXT] [--no-hud] [--map-seconds S]
pibridge-roommap auto       [--name NAME] [--wait S] [--status FILE]
pibridge-roommap light      [--source broker|FILE.pxcam] [--seconds 5] [--every N] [--no-stretch] [--darken F [--noise G]]
pibridge-roommap cycle      RESULT.toml RESULT.toml ...
pibridge-roommap eval       --map-a A --rec-a DIR --map-b B --rec-b DIR [--every N] [--window S]
pibridge-room    build DATASET TRACKING.csv OUT_DIR | reloc MAP_DIR DATASET TRACKING.csv [--save] | info | anchor | demo
pibridge-anchor  status | clear
common: --calib XML (default: the headset calibration)
```

The flow the app needs: `build --source broker` (map the room), `relocalize --source broker --apply` (Recognise room),
`auto` (detached at the session start: wait for the head ring, take the writer lease, relocalise in 15 s windows up
to `--wait`, apply floor + centre + forward, status file), `setup fast|full` and `apply`.

`auto --confirm S` (the app adds `--confirm 12` with the Basalt engine, which keeps no map of its own; 2026-11-21): the
start fix is taken within seconds of the engine's start, before Basalt has settled (live: the fix at 2.5 s stood
15 cm / 4.3 deg from the one 16 s later), so S seconds after the room is in place it is recognised once more and the
offset rewritten as a drift correction (`drift 1`, `docs/libpibridge-anchor.md`: keeps the user's recenter). Since
2026-12-05 the rewrite goes through the drift estimator below (`track_room(once)`): the room is observed for up to 45 s
(`PIBRIDGE_ROOM_CONFIRM_MAX`) until three pooled 4-s fits agree, and the correction is applied by pibridge-headtrack
only while the user turns (nothing moves at rest). Before that one 1-s fix was taken and glided in about the world
origin: on 2026-12-05 04:52 a 72 mm / 0.97 deg confirm rewrite rode along with a 44 deg/s head turn.
`PIBRIDGE_ROOM_CONFIRM=old` restores that single-fix rewrite.

`auto --track` (2026-12-05, not yet the app's default; `docs/research/head-yaw-correction.md`): the continuous drift
estimator for the whole session, what the retired `--follow` should have been. Every 4th tracking frame of the broker
(`--track-every N`, ~6 Hz, about 0.3 of a core) is matched against the map; every 5 s (`PIBRIDGE_ROOM_TRACK_EVERY`)
all frames of the last 4 s (`PIBRIDGE_ROOM_TRACK_WINDOW`) are fitted jointly (`align::joint_fit`; the 1-s `first_fix`
scattered 1.2 deg RMS with 7.5 % of fixes over 2 deg off, a 4-s pooled fit 0.65 deg with 2 %). A fit is used when it
has >= 15 frames, >= 300 inliers, rms <= 1 deg, frame spread <= 3 deg / 15 cm, and no ring sample in its window was 3DoF
or stood still (the gyro hold's regime). Its residual against the start offset O is buffered (last 5 fits, ~25 s); with
>= 3 buffered the median yaw is the candidate and the fits within 0.6 deg of it agree, fewer than 3 agreeing = nothing
happens (a lone outlier never moves anything). A consensus is plausible within 0.5 deg + 3 deg/min x the time since
the last accepted one (+5 deg for 60 s after a tracker loss and after the start); an implausible one is counted and
after five in a row (25 s of fits all saying the world jumped) taken as a confirmed jump. Accepted: the offset
`O x drift` is written as `drift 1` when it differs from the last written one by over 0.1 deg or 5 mm (a creep adds
up), with a fifth line `snap 1` for a jump (> 5 deg / 25 cm), which pibridge-headtrack glides in at once instead of
waiting for head turns. Vertical: not estimated (the chaperone carries the floor; the offset's y is 0), the fit's
vertical residual is logged (`dy`). Each fit is one line in roommap.log (window times, fit, frames, inliers, rms,
spread, residual yaw and head position error, the decision and why); `--dry-run` logs the decisions without writing.
The estimator is `tools/roommap/src/drift_estimator.h` (tested in `pibridge_roommap_drift`); the applier is
pibridge-headtrack's (`docs/pibridge-headtrack.md` "Drift correction from the room map").

`auto --follow S` (retired as the app's default, 2026-11-21): the same 1-s recognition every S seconds for the whole
session, writing every fix as a drift correction. Live it did harm: a fix scatters 1-3 cm / 0.3-1.1 deg with where
the head stands, every one was applied (19 glides in a 4 min Beat Saber session, the offset's z spread over 10 cm),
and the user saw the world slide by centimetres every 10-16 s. Still there for experiments (`PIBRIDGE_ROOM_FOLLOW=0`
turns follow, confirm and track off):
- `PIBRIDGE_ROOM_FOLLOW_TAU=20` filters the follow: a room fix every ~4 s (1 s pause, 3 s of frames:
  `PIBRIDGE_ROOM_FOLLOW_GAP`, `PIBRIDGE_ROOM_FOLLOW_WIN`), filtered with this time constant, written in 1 mm steps.
- `PIBRIDGE_DRIFT_GLIDE=old|hidden` makes pibridge-headtrack glide a drift correction the old way (about the world
  origin) instead of applying it about the head while the user turns.
- Both backends since 2026-12-06 (the offset is room_from_slam on either; the Monado backend's room setup lives in the
  stage file, below). It ends with the session or when another writer takes the lease (a room setup).

### The Monado backend's stage (2026-12-06)

The two layers of the SteamVR scheme, now on Monado too, modelled on how Pimax Play keeps the room on Windows (its SLAM
engine relocalises into a saved map and `pi_server` hands SteamVR its own chaperone file with the standing pose in the
map frame): the room map gives `room_from_slam`, which is the whole `anchor.offset` (y included, nothing composed) and
makes pibridge-headtrack's output the room frame of the map; the room setup's floor, centre, forward and play area go
into `$XDG_RUNTIME_DIR/pibridge/monado/stage` (`libpibridge-anchor/include/pibridge/anchor/stage.h`: `pibridge-stage 1`,
`room`, `floor`, `centre`, `yaw`, `size`), which Monado's pose-shm driver applies as STAGE (`drivers/pimax/pimax_stage.h`,
re-read when it changes, only while the offset exists; the ipc server answers the STAGE bounds from `size`). Without a
stage the tracker origin is lifted `PIBRIDGE_LOCAL_ABOVE_STAGE_M` above STAGE's floor as before. `write_offset` writes the
stage right before the offset (`auto`, `apply`, `setup`); a room without `floor.toml` removes it. `pibridge-roommap stage
show` prints it; `stage recenter` makes the live head (ring through the offset = room frame) the centre and forward,
keeps the floor and saves centre / yaw into the room's `room-setup.toml` (the boundary stays where the walls are; the
play area is refitted) -- pibridge-headtrack runs it for the Pimax button and the dashboards' Recenter once a stage is
in place (before that its own live-world recenter, as before). `auto --track` writes the corrected `room_from_slam`
itself (the `app_from_room` composition is gone); `floor follow` refuses while a stage is in place (the floor is the
stage's); `floor show` reports the head above the stage's floor. Tests: `pibridge_anchor_world`
(`stage_file_text_paths_and_maths`), `pibridge_anchor_monado` (`monado_pose_shm_driver_applies_our_stage`: the driver
header itself, built from the checkout, applies the file this library writes: lift without a stage, the stage once the
offset exists, the centre on the floor at STAGE's origin, a recenter picked up by mtime, the lift again when the file
goes). Not run live yet.

Not ported / different:
- PiBridge changes (2026-10-19): under SteamVR (the session pid is pibridge-headtrack, or a vrserver with Monado's
  driver) the floor and the room go into SteamVR's standing frame from `$XDG_RUNTIME_DIR/pibridge/steamvr-stage`
  (written by the app) instead of monado-service's 1.6 m origin; `floor detect --min-below M` (default 0.4 as before); the fast setup rejects a points floor less than
  1.0 m below the head and asks for the controller touch ([ROOM-SETUP.md](ROOM-SETUP.md) "The floor under SteamVR").
- PiBridge (2026-10-19): `setup fast --guide DIR` is the in-headset room setup's half: the prompts and the mapping
  feedback go to `DIR/state`, the floor (yes / touch), the boundary (keep the free area / a drawn path) and forward come
  back from `pibridge-roomsetup --map` in `DIR/answer` (`guide_ipc.h`, [ROOM-SETUP.md](ROOM-SETUP.md) "Map the room in the
  headset"); the files written are the same. Not in `setup`'s help text (the Rust text is kept).
- `setup` has no in-headset panel (the Rust tool opens an omarchyvr-hud OpenXR overlay): the steps are printed and
  the head comes from the tracker's head ring, so `setup fast` works (forward by holding still); `setup full` needs trigger
  input for the boundary, which only the app's in-headset room setup has. The panel note replaces the Rust one.
- `pibridge-anchor tag/detect/calibrate/apply` (AprilTag): not ported (needs the AprilTag library); exit 2.
- The live paths (`--source broker`, `floor touch/follow`, `auto` against a running session) are the same code paths
  as offline but were not run against a live session here (agents do not touch a running session).

## Tests

The difftests against the Rust tools (`pibridge_{anchor,room,roommap}_diff_*`: stdout, stderr and the files written,
byte for byte, on synthetic input and the lab takes) were removed with the oracle once the port was finished
(2026-10-22). The libraries are tested by `ctest -R "pibridge_(anchor|roommap)_"` (`docs/libpibridge-roommap.md`,
`docs/libpibridge-anchor.md`).

