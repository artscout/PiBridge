// SPDX-License-Identifier: MIT
// The world pibridge-headtrack hands out: the room anchor and the recenter on top of the tracker's raw head pose, as
// Monado's Pimax driver did (pimax_anchor.h, pimax_hmd.c pimax_hmd_apply_recenter). The file formats are the ones
// libpibridge-anchor reads and writes (world.h), so pibridge-roommap and the app's RECENTER IN HEADSET work as before:
//   - the head ring $XDG_RUNTIME_DIR/pibridge/steamvr/anchor.head (the SteamVR backend's; Monado has its own): 16-byte header (u32 magic 0x434E4150, u32 version 1, u32 seq
//     odd while writing, u32 writer pid), 128 slots of 40 bytes (u64 ts_ns, f32 pos[3], f32 quat xyzw, u32 flags bit 0
//     position valid), the raw head poses, at most one every 3 ms; created under a temporary name and renamed in;
//   - the offset file $XDG_RUNTIME_DIR/pibridge/steamvr/anchor.offset ("pimax-anchor-offset 1", "pid N", "pose px py pz qx qy qz
//     qw"), deleted at start (the tracker world is new every run), re-read every 250 ms, honoured only for our pid,
//     applied as offset * raw. The first offset of a session is placed at once, later room offsets glide (0.05 m/s,
//     2 deg/s, up to 3x while the head turns faster than 60 deg/s). A drift correction (fourth line `drift 1`,
//     pibridge-roommap auto --track / --confirm) is applied by the gain law of docs/research/head-yaw-correction.md D
//     (2026-12-05): its yaw as a rotation about the CURRENT HEAD POSITION (the head does not move) at 0.05 x the head's
//     own yaw rate while that exceeds 5 deg/s, capped at 1.5 deg/s, deadband 0.75 deg; its horizontal translation at
//     0.10 x the head's speed above 0.10 m/s, capped at 5 cm/s, deadband 5 cm; nothing while the head is still or the
//     output frozen. A fifth line `snap 1` (a confirmed jump) glides it in at once as a room offset would.
//     PIBRIDGE_DRIFT_GLIDE=old: the previous glide (about the world origin) for drift corrections too.
//   - the recenter (a long press of the Pimax button): the head's forward onto -Z and its position over the origin,
//     the floor kept; cleared by a new room offset.
#pragma once

#include "pibridge/cam/slam.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <utility>

namespace pibridge::headtrack {

using cam::slam::Quat;
using cam::slam::Vec3;

struct RigidPose {
    Vec3 p{};
    Quat q = cam::slam::QUAT_ID;
};

/// How the head moves at this update, for the drift applier (all in the raw tracker frame, y up).
struct HeadMotion {
    double dps = 0;     ///< |angular velocity| (deg/s): the room-offset glide is faster while the head turns
    double yaw_dps = 0; ///< |angular velocity about the vertical| (deg/s): the drift yaw is applied at a fraction of it
    double speed = 0;   ///< horizontal speed (m/s): the drift translation is applied at a fraction of it
    bool still = false; ///< the output layer holds the head still or frozen (HeadTracker::is_still / is_frozen)
};

/// The drift applier's law (docs/research/head-yaw-correction.md D; the defaults are the ones validated there).
struct DriftLaw {
    double yaw_gain = 0.05;      ///< world yaw rate = gain x head yaw rate
    double yaw_min_dps = 5.0;    ///< no yaw step under this head yaw rate
    double yaw_dead_deg = 0.75;  ///< no yaw step while the remaining yaw error is within this
    double yaw_cap_dps = 1.5;    ///< never faster than this
    double pos_gain = 0.10;      ///< world translation speed = gain x head horizontal speed
    double pos_min_m_s = 0.10;   ///< no translation step under this head speed
    double pos_dead_m = 0.05;    ///< no translation step while the head's position error is within this
    double pos_cap_m_s = 0.05;   ///< never faster than this
};

/// One tick of the drift law on `applied` (the offset in use) towards `target`, with the head at `raw` (tracker
/// frame) moving as `m`, over `dt` seconds. The yaw step turns `applied` about the head's current position so the
/// head does not move; the translation step is horizontal. Returns (yaw step deg, translation step m), both 0 while
/// the head is still, slow, or within the deadbands. Vertical untouched. Pure: testable without a session.
std::pair<double, double> drift_step(RigidPose& applied, const RigidPose& target, const RigidPose& raw,
                                     const HeadMotion& m, double dt, const DriftLaw& law = {});
/// Yaw (rad) of a pose's forward (-Z) in the horizontal plane.
double yaw_of(const Quat& q);

class World {
public:
    World();
    ~World();
    World(const World&) = delete;
    World& operator=(const World&) = delete;

    /// The raw head pose at `ts_ns` (recorded into the ring when `record`) to the transform that takes raw poses into
    /// the world handed out: recenter * offset. `m`: how the head moves (the room-offset glide is faster while it
    /// turns; a drift correction is applied only while it moves, at a fraction of its own rate).
    RigidPose update(std::int64_t ts_ns, const RigidPose& raw, bool position_valid, const HeadMotion& m,
                     std::int64_t now_ns);
    /// Recenter at the next update (any thread).
    void request_recenter() { recenter_wanted_ = true; }
    /// Where the floor-aligning diagnostics go (headtrack's log). Set once, before update() runs.
    void set_log(std::function<void(std::string_view)> f) { log_ = std::move(f); }

private:
    void say(const std::string& s) const {
        if (log_) {
            log_(s);
        }
    }

    void create_ring();
    void keep_ring(std::int64_t now_ns);
    void record(std::int64_t ts_ns, const RigidPose& raw, bool position_valid);
    void refresh_offset(std::int64_t now_ns);
    void step(std::int64_t now_ns, const RigidPose& raw, const HeadMotion& m);
    void step_drift(std::int64_t now_ns, double dt, const RigidPose& raw, const HeadMotion& m);

    std::string ring_path_, offset_path_;
    std::uint8_t* ring_ = nullptr;
    std::uint64_t ring_dev_ = 0, ring_ino_ = 0;
    std::uint32_t next_ = 0;
    std::int64_t last_ring_ns_ = 0, last_ring_check_ns_ = 0, last_check_ns_ = 0, last_step_ns_ = 0;
    std::int64_t mtime_s_ = 0, mtime_ns_ = 0;
    bool have_offset_ = false, have_applied_ = false, placed_ = false;
    RigidPose offset_, applied_;
    std::uint32_t generation_ = 0, seen_generation_ = 0;
    RigidPose recenter_;
    std::atomic<bool> recenter_wanted_{false};
    std::function<void(std::string_view)> log_;
    std::int64_t last_glide_log_ns_ = 0; // rate-limit the glide log
    std::int64_t last_floor_log_ns_ = 0; // rate-limit the floor diagnostic
    bool gliding_ = false;               // a glide is in progress (log once when it settles)
    // The anchor's vertical (floor) shift is disabled by default: the floor is SteamVR's chaperone (eye-height), not
    // the room anchor (a Monado-era mechanism that conflicts with the chaperone floor). PIBRIDGE_ANCHOR_VERTICAL=1
    // restores it. The horizontal recenter (x, z, yaw) is unchanged either way.
    bool apply_vertical_ = true;
    /// The offset in use is a drift correction (`drift 1`, pibridge-roommap auto --track / --confirm): it keeps the
    /// recenter, carries a vertical correction even when the chaperone carries the floor, and is applied by the gain
    /// law (drift_step) unless `snap_` (fifth line `snap 1`: a confirmed jump, glided in at once).
    bool drift_ = false, snap_ = false;
    DriftLaw law_;
    bool drift_log_ = false;                             // a drift correction is being applied (log once when done)
    double drift_yaw_deg_ = 0, drift_m_ = 0;             // applied by the gain law so far, this correction
    double drift_yaw_total_deg_ = 0, drift_m_total_ = 0; // ... and in this session
    std::int64_t last_drift_log_ns_ = 0;
};

/// a * b
RigidPose compose(const RigidPose& a, const RigidPose& b);

} // namespace pibridge::headtrack
