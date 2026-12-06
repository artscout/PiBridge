// SPDX-License-Identifier: MIT
//
// PiBridge: the controller tracker after Pimax's LED engine (LedObjectPoseEstimator 2.11.2, reverse-engineered
// 2026-11-20), built on the sliding-window estimator (window.h). Per LED frame, per controller:
//
// * the state predicted to the frame with the controller's IMU (RK-like midpoint integration of the hint samples);
// * the model's LEDs projected from it (visible within 100 deg, inside the image); candidate (LED, blob) pairs within
//   999 / 300 / 150 px (first 5 frames / fewer than 4 LEDs last time / else); pose hypotheses from them: the prediction,
//   P3P on rough matches, P2P and P1P with the predicted rotation (at most 30);
// * every hypothesis scored in all cameras by greedy one-to-one matches within a gate set by the nearest LED's distance
//   to the camera (60 / 10 / 5 / 3 / 1.5 px); the choice: most inliers, then the error, then nearness to the
//   prediction (with Pimax's alternative rule when the best is far from it);
// * 2 inliers suffice: they go into the window as reprojection residuals; no gate after the solve;
// * lost: a budget of 30 frames or 0.5 s (15 with few LEDs or the controllers close, 0 with an LED under 5 cm from a
//   camera, 5 right after an acquisition) during which the IMU prediction is matched every frame (a relock needs 4
//   inliers; after 6 lost frames also Constellation's box rule: the match explains the blobs where the controller would
//   be) and the search with the gyro-carried orientation retried; beyond it, or over 1.25 m from the head, the matcher
//   stops but the search goes on;
// * warm relock (PiBridge, as imutrack's known()): for 10 s after the last update a 5+ LED fit that agrees with the
//   gyro-carried orientation (or holds it when refit from it) re-anchors the window at once: near the IMU prediction,
//   or anywhere clear of the other controller with 7+ LEDs; the restart carries the velocity only while fresh;
// * acquisition (cold, nothing known for 10 s): PiBridge's quad index and hypotheses confirmed over frames by the
//   controller's IMU (imutrack's ControllerDetect port), the window restarted from the confirmed pose;
// * output: the window's newest state (pose, velocity) per frame; the fuser carries it to the display time.
//
// Kept from PiBridge beyond Pimax: the quad index (faster than Pimax's 4-blob enumeration), the gyro hand test, the
// controllers' contested blobs given to the nearer one.
#pragma once

#include "pibridge/ctrl/track/imutrack.h"
#include "pibridge/ctrl/track/window.h"

#include <array>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace pibridge::ctrl::track {

struct WinTrackCfg {
    WindowCfg window;
    /// Candidate radii (px) and the distance-gated inlier tolerance (Pimax).
    double radius_first = 999.0;
    double radius_few = 300.0;
    double radius = 150.0;
    std::size_t first_frames = 5;
    /// Pose hypotheses at most.
    std::size_t max_hyp = 30;
    /// P1P: a hypothesis' translation within this of the prediction (m).
    double p1p_max_m = 0.05;
    /// PiBridge: P3P / P2P hypotheses within these of the prediction (m, deg). The gyro's orientation over one frame
    /// is good to a degree, so a hypothesis turned far from it is a wrong LED assignment (take2: 55 deg P3P picks
    /// with 6 "inliers" poisoned the window); Pimax's roughly_match is not known in this detail.
    double p3p_max_m = 0.25;
    double p3p_max_deg = 15.0;
    double p2p_max_m = 0.15;
    /// Fewest inliers for an update, and for the first update after a loss (PiBridge: Pimax's detection minimum; a
    /// 2-3 blob relock at a drifted prediction placed the controller 10-60 cm off on the mask test).
    std::size_t min_leds = 2;
    /// 3 since 2026-11-22 (was 4): with the tentative gate checking the next frame, a 3-inlier relock near a fresh
    /// prediction costs nothing (win1-4 lost time equal or a few s less, wrong relocks the same).
    std::size_t min_leds_relock = 3;
    /// PiBridge: the matcher may relock a lost controller within this many frames of its last update; beyond it only
    /// the search (a full fit of 5+ LEDs near the prediction) may. Pimax matches the prediction on every lost frame;
    /// 2 frames (the mask test: 10-60 cm relocks after 0.5 s of IMU-only prediction, with 2-3 inliers) cost the live
    /// dump win1 a cold acquisition for every loss the search did not catch (lost time 63 / 93 s); the whole budget
    /// gave 35 / 51 s but, without the revert, 2 wrong relocks and 9 jumps on the masks; 6 frames (0.24 s) 43 / 61 s
    /// with the masks as before (WT_RELOCK_FRAMES). 30 = the whole budget since 2026-12-05 (Constellation item 3): with
    /// the box rule, the tentative gate and the blob labels guarding the relock, win1-4 lost 161.7 -> 155.7 s, wrong
    /// relocks 33 -> 34, frames over 15 cm 37.5 -> 36.7 s.
    std::uint32_t relock_frames = 30;
    /// PiBridge (after Constellation's with-prior rule, docs/constellation-reference.md): beyond relock_frames and for
    /// the rest of the lost budget, the matcher may still relock when its match explains the blobs where the
    /// controller would be: at most this fraction of the free blobs inside the hypothesis' projected LED boxes is left
    /// unmatched (0 = off, the plain 6-frame cut). A 2-3 blob match at a drifted prediction leaves most of the
    /// controller's blobs unexplained; a correct one leaves none (WT_RELOCK_BOX).
    double relock_box_frac = 0.25;
    /// PiBridge option: the 1 m rule measured from the last update's position rather than the IMU-only prediction
    /// (imutrack does). Off: on win1 it only turned far resets into budget resets (WT_FAR_LAST).
    bool far_from_last = false;
    /// PiBridge: an IMU sample whose f_aim is exactly 0 (no accelerometer reading in the hint) holds the previous
    /// sample's force instead of counting as a free fall.
    bool acc_hold = true;
    /// PiBridge: Pimax's inlier gates (60 / 10 / 5 / 3 / 1.5 px by distance) scaled: our blob centroids and camera
    /// model leave ~2 px rms where Pimax's leave less (WT_GATE_SCALE to measure).
    double gate_scale = 1.5;
    /// A lost controller's gyro-carried orientation is known for this long after its last update (s), as imutrack's
    /// CT_KNOWN_S, whether the lost budget has run out or not: the search's fits must agree with it, and one that does
    /// (a 5+ LED fit near the IMU prediction, or a `relock_strong` fit anywhere clear of the other controller)
    /// re-anchors the window at once, instead of the cold acquisition's three IMU-confirmed frames. Before 2026-11-21
    /// a budget or far reset made the controller cold, and on the live dumps the cold acquisition took 0.9 s median
    /// and up to 5 s after the search had found the controller. (Re-anchoring by the orientation alone with no LED
    /// count or other-controller guard was tried earlier: take2 fell to 80 / 62 % with 17 jumps.) 10 s until
    /// 2026-12-05: with the orientation carried exactly (carry_r) a prior poisoned by a turned acquisition blocked the
    /// true pose for the whole warm phase (win1 hand 1 frames 225-501, 4.6 s more lost than with the 10 s prior
    /// that the 3 s IMU buffer had silently randomised); 5 s hands such a controller to the cold search. Measured on
    /// win1-4 against Pimax (lost s over 8 hands / relocks over 15 cm off): 10 s no carry 225.4 / 21; 10 s + carry
    /// 228.0 / 21; 5 s no carry 224.2 / 20; 5 s + carry 222.4 / 21 (the two added "wrong" relocks are 10-13 LED fits
    /// at rms 1 px that Pimax, coasting after 4 s lost, contradicted by 40-50 cm for a second and then agreed with).
    double warm_s = 5.0;
    /// PiBridge option (WT_REVERT, px; 0 = off, Pimax's way): an update whose window rms comes out above this with 4+
    /// inliers is undone and counts as a miss. It was 8 px against wrong assignments poisoning the window; live
    /// (win1) it undid 476 of 604 updates that started a loss, during fast motion (|v| 2.7 m/s) where the IMU
    /// prediction had 0-1 inliers and the P2P hypothesis 7: a window inconsistency, not a wrong assignment. Off, the
    /// window follows the LEDs: tracked 88 / 72 % -> 92 / 88 %, the error against Pimax unchanged.
    double revert_rms_px = 0.0;
    /// LED visibility (deg from the direction to the camera).
    double visible_deg = 100.0;
    /// Lost budget (frames, s) and the default / weak / acquired thresholds.
    std::uint32_t lost_default = 30;
    std::uint32_t lost_weak = 15;
    std::uint32_t lost_acquired = 5;
    double lost_max_s = 0.5;
    /// Acquisition confirmed by Pimax's three-frame test (pimax_test) instead of hyp_err's threshold (WT_PIMAX_TEST).
    bool pimax_test = true;
    /// ... and also hyp_err's threshold (WT_PIMAX_TEST=2).
    bool pimax_test_and = false;
    /// pimax_test's moving branch: every frame's accelerometer within this of the hypothesis' up (rad; 0 = off).
    double pt_grav_rad = 0.6;
    /// twin_watch: a tracked controller whose horizontal velocity changes (over twin_span frames each way, the last
    /// twin_frames updates) disagree with what its window's orientation makes of the accelerometer is the yaw twin --
    /// over the last twin_window moving checks (rms change at least twin_motion m/s) at least twin_frac of the cosines
    /// under 0 and their mean under twin_cos: dropped to Initing, and the next acquisition must lie on the other side
    /// (acq_r turned 180 deg about the vertical). A twin does not heal: on 09:34 (win6-...093416) the left one's
    /// cosine stayed under 0 on 92 % of the checks for 80 s (caught at frame 276). A first rule (10 checks in a row
    /// under -0.1) also fired on the live 11:38 session on 30-40-check bursts of true tracks that then turned
    /// positive, and one such drop cost the right hand 4 s at the start. WT_TWIN_COS (0 = off), WT_TWIN_FRAC,
    /// WT_TWIN_WINDOW, WT_TWIN_MOTION, WT_TWIN_SPAN, WT_TWIN_FRAMES.
    double twin_cos = -0.08;
    double twin_motion = 0.2;
    double twin_frac = 0.85;
    std::size_t twin_window = 75;
    std::size_t twin_span = 3;
    std::size_t twin_frames = 50;
    /// Pimax parity (out[] filled by the IMU propagation while VisionLost): within the lost budget each LED frame
    /// publishes the window's IMU prediction as a fix with Fix::predicted set (no LEDs), so the output follows the
    /// controller out of view instead of freezing (WT_PUBLISH_LOST).
    bool publish_lost = false;
    /// The far rule (m from the head). PiBridge: 1.25 instead of Pimax's 1 m: on the live dumps a Beat Saber swing or a
    /// hanging arm reached 0.95-1.0 m from our head origin and the rule threw a tracked controller into a cold
    /// acquisition (WT_FAR_M).
    double far_m = 1.25;
    /// PiBridge: a warm relock (the gyro-carried orientation known, see warm_s) from a fit with this many LEDs is
    /// accepted anywhere, not only near the IMU prediction, when it is clear of the other controller: after a loss the
    /// prediction's position is often off by far more than the gate (the window's velocity after 2-3 LED updates), as
    /// imutrack's CT_FAR_LOOSE (WT_STRONG).
    std::size_t relock_strong = 7;
    /// PiBridge: a warm fit whose orientation disagrees with the gyro's by over 30 deg (the LED assignment on the
    /// ring's twin, or a few-LED fit of a far controller: they scatter 20-40 deg) is refit from the gyro's orientation
    /// at its place (12 / 5 / 2.5 px windows) and accepted if 5+ LEDs hold that within 30 deg (WT_REFIT=0: refuse).
    bool refit_turned = true;
    /// PiBridge (2026-11-21): a relock from fewer than this many LEDs (the matcher's in Lost, or the warm search's) is
    /// tentative: the window takes it and its blobs are claimed, but no fix is published until the next frame's matcher
    /// update holds it with tentative_min_leds inliers; a miss or a weaker update undoes it (the window and the lost
    /// state come back as they were, the search goes on). win4: a 5-LED warm fit 2.1 m off (27 deg from the gyro,
    /// 1.8 s after the loss) was accepted and held two frames by 3-LED P1P matches before the budget reset it; win5:
    /// five 4-5 LED relocks sat up to 1 m off. 0 = off (WT_TENTATIVE).
    std::size_t tentative_below = 7;
    /// ... the confirming update needs this many inliers (WT_TENTATIVE_MIN) ...
    std::size_t tentative_min_leds = 3;
    /// ... and a window rms under this (px; WT_TENTATIVE_RMS). Measured on win1-4 (relock_quality.py): 4 / 1.5 px
    /// undid 66 of 104 tentative relocks on win1, mostly right ones (the window's rms runs ~2 px), lost time +7 s;
    /// 3 / 2.5 px undoes 43, lost time within +-1 s of the plain tracker on win1/win2 and 13 / 5 s less on win3, while
    /// the wrong relocks it is for stay caught (all four 2 m one-camera ones, the 4-LED ones with 1.7-5.2 px).
    double tentative_rms_px = 2.5;
    /// ... and a relock seen by one camera only is tentative whatever its LED count: a single camera leaves the depth
    /// to the LED pattern's scale, and the four 2 m relocks on win1-4 were all one-camera 5-7 LED fits.
    bool tentative_one_cam = true;
    /// PiBridge (2026-11-21): a warm fit seen by one camera must agree with the gyro-carried orientation within
    /// warm_rot_deg + warm_rot_deg_per_s x age (deg), strong or not (the flat 30 stays for two-camera fits: their
    /// right relocks sit up to 30 deg from the gyro after long losses). The four 2 m one-camera relocks sat 22-29 deg
    /// off at ages 0.1-2.4 s; 3 of 47 right one-camera relocks fall to it (WT_WARM_ROT="base,per_s"; "0" = off).
    /// PiBridge (2026-11-22): a warm relock restarts the window with its first-frame pose prior this many times wider
    /// than an acquisition's (Window::reset init_scale; WT_RELOCK_INIT). Tried at 10 for the far hand's 25-40 cm
    /// first fixes: the window then drifted off its relock before the next fits held it, lost time 22.7 -> 39.4 s on
    /// win1 hand 0 and 33.6 -> 57.3 s on win2 hand 1. Stays 1.
    double relock_init_scale = 1.0;
    /// PiBridge (2026-11-22): the matcher's LED-blob pairs per camera by an optimal assignment (Hungarian, WT_ASSIGN=
    /// optimal) instead of the greedy nearest-first one. Off: more pairs for every hypothesis also means more pairs
    /// for the wrong ones, and the choice by inlier count then picks them (win2 hand 1 lost 33.6 -> 46.7 s, the rest
    /// within noise); the greedy match is the more conservative scorer.
    bool assign_optimal = false;
    double warm_rot_deg = 10.0;
    double warm_rot_deg_per_s = 5.0;
    /// Cold hypotheses: a new fit extends one when its orientation is within this of the gyro-carried one (rad; Pimax
    /// 0.3); a fit of fewer than 8 LEDs gets the looser gate, since on the live dumps such fits of a far controller
    /// scattered 20-40 deg frame to frame and the chains never reached 3 frames (WT_HYP_FEW_RAD).
    double hyp_gyro_rad = 0.3;
    double hyp_gyro_rad_few = 0.6;
    /// The controllers "close" when their projections are within this (px).
    double close_px = 75.0;
    /// Fast flag (Huber 2) above this mean |a| (m/s^2).
    double fast_a = 13.0;
    /// PiBridge (2026-12-05): the window's position state is the controller's IMU point, as Pimax's (its state is the
    /// IMU frame and the lever arm IMU-to-controller, 3.5-4.7 cm from the model's `ImuToDevice`, is applied at the
    /// output). The LED model is shifted by the lever arm for everything inside the tracker and the fixes are moved
    /// back to the model origin on the way out. Before, the accelerometer's specific force (measured at the IMU) was
    /// applied to the model origin, so a swing's centripetal and tangential terms (w^2 r, alpha r: several m/s^2 at
    /// 10 rad/s) had to go into the accelerometer bias (WT_LEVER=0: off, the old way).
    bool lever_arm = true;
    /// Sign test of the lever arm (WT_LEVER=-1): the IMU at -ImuToDevice.t instead of +t.
    double lever_sign = 1.0;
    /// PiBridge (2026-12-05): the IMU's axes in the model frame from the controller's `ImuToDevice` rotation, as
    /// Pimax (it gets the raw axes and applies that matrix). The hint's samples are in the gyro calibration's aim
    /// frame; the tracker maps them back to the raw axes with the rotation the hint carries (hint +148; the built-in
    /// calibration for old dumps) and on to the model with ImuToDevice. Before, aim -> model was the fixed
    /// rot_x(-52 deg) of the controller angle, 4.65 deg (left) / 1.7 deg (right) off ImuToDevice with the built-in
    /// calibration: 9.8 sin(4.65 deg) = 0.8 m/s^2 of gravity in the accelerometer bias, more in a swing (WT_AXES=0: off).
    bool imu_axes_json = true;
    /// PiBridge (2026-12-05, after Constellation's blob recovery, docs/constellation-reference.md item 1): blobs are
    /// tracked frame to frame per camera (nearest to their last place plus their last displacement, within
    /// label_gate_px) and carry the (controller, LED) label of the last fit they were an inlier of, for
    /// label_max_age frames without a new fit; in match(), 3+ labelled blobs of one camera give P3P hypotheses of
    /// their own (kind 4), gated against the prediction by label_max_m / label_max_deg only. Where the IMU
    /// prediction has run off (0-1 inliers while 7 LEDs are in view) the labels still say which blob is which
    /// (WT_LABELS=0 off).
    bool labels = true;
    double label_gate_px = 50.0;
    std::uint32_t label_max_age = 60;
    double label_max_m = 0.6;
    double label_max_deg = 60.0;
    /// PiBridge (2026-12-05, Constellation's with-prior acceptance, item 2): a warm search fit (the gyro-carried
    /// orientation known) is accepted from this many LEDs (5 = Pimax's and the cold minimum) when it also leaves at
    /// most warm_box_frac of the free blobs in its LED box unexplained and sits within the position gate; the
    /// tentative relock then checks the next frame (WT_WARM_MIN, WT_WARM_BOX).
    std::size_t warm_min_leds = 4;
    double warm_box_frac = 0.25;
    /// PiBridge (2026-12-05): the controller IMU's samples moved by this (ms) on the tracker's timeline, Pimax's
    /// -5.4 ms. With the window at the IMU point (lever_arm) the swing's rotation terms are in the specific force and
    /// their timing matters: on win1-4 the shift took the p90 error against Pimax from 2.8-5.3 to 2.4-3.8 cm (0 was
    /// best before, with the model origin as the state; without the lever arm the shift changes nothing: base+shift
    /// p90 3.7 / 5.4). -3 and -8 ms measured about the same as -5.4 on win2. WT_IMU_SHIFT_MS.
    double imu_shift_ms = -5.4;
    /// The search's tilt gate against the controller's accelerometer once its up is learnt (deg; 75 before; WT_ACQ_TILT).
    double acq_tilt_deg = 20.0;
    /// Search on every frame a controller is lost or initing (Constellation), instead of every 3rd frame when no
    /// controller has had a fix for 2 s and every 5th while the controller's gyro has been quiet for 5 s (WT_SEARCH_EVERY).
    bool search_every = false;
    /// PiBridge (2026-12-05): the orientation of a lost controller (the warm search's prior and the matcher's
    /// hypotheses) carried on by the gyro frame by frame once the loss outlasts carry_after_s. The IMU buffer holds
    /// 3 s; the window's own prediction from its last frame covered only that tail, so a controller lost for longer
    /// was searched for with an orientation missing its rotation before then: off by 58-116 deg for both hands on
    /// win4 frames 10122-10173 (the true quad found and refused by `rot` on every search), and growing from 3 to
    /// 121 deg from the third second of the loss on win1 hand 1 from frame 22940. WT_CARRY_R=0 turns it off.
    bool carry_r = true;
    double carry_after_s = 2.0;
    /// PiBridge (2026-12-06): the orientation of the last update carried by the gyro through the whole loss (frame by
    /// frame, so past the 3 s IMU buffer), and a cold acquisition that disagrees with it by more than this (deg) is
    /// refused: the LED ring's near-twin about the world vertical (a yaw of 120-180 deg) fits the blobs and passes the
    /// three-frame IMU test, since gravity does not tell it apart. win6 (2026-12-06, Contractors) hand 1: two cold
    /// acquisitions turned 107 and 145 deg against this carry (one crept back over 10 s with 7-22 LEDs), every right
    /// one within 36 deg after gaps up to 224 s. 0 turns it off (WT_ACQ_CARRY).
    double acq_carry_deg = 90.0;
    /// The carry is dropped past this age (s), on an IMU gap, and when it has refused the acquisition for this long
    /// (s): the true pose showed 0.6-0.8 s after the refusals on win6; on win5 a carry refusing a fit for good (the
    /// other controller's, most likely) cost both hands 90 % of the session.
    double acq_carry_max_s = 600.0;
    double acq_carry_patience_s = 1.5;
    /// The carry is taken only from a track this many frames long (5+ LED updates): a short track is as likely the
    /// other controller or a turned fit (win5's left: 3 % tracked, its carry refused the only controller in view).
    std::uint32_t acq_carry_min_frames = 50;
    std::uint32_t acq_carry_patience = 50;
    /// PiBridge (2026-12-05, measured with carry_r): past this age of a loss the IMU-only position prediction is not
    /// credible (metres off), so a warm search fit of 5+ LEDs of this hand's own model within far_m of the head and
    /// not over 0.5 m above it passes the position gate like a strong fit (the orientation and other-controller gates
    /// still apply). 0 keeps the position gate at any age (WT_WARM_POS_FREE, seconds).
    double warm_pos_free_s = 0.0;
    /// PiBridge (2026-12-05): a warm search fit of prior_override_leds+ LEDs, two cameras and rms under
    /// prior_override_rms_px that the gyro-carried orientation refuses as turned, seen on this many consecutive search
    /// frames agreeing with each other within 10 deg, replaces the prior: the prior was the wrong one (a cold
    /// acquisition turned about the ring's near-symmetry; on win1 hand 1 it blocked the true pose for 5 s, frames
    /// 251-376, 41 refusals). Measured on win1 with the search's rotation prior dropped after a second of empty
    /// searches (prior_override_after): one override (frame 484), hand 1 lost 38.3 -> 44.4 s, wrong relocks 16 -> 14;
    /// the 251-376 stretch did not change. Off; 3 for an A/B (WT_PRIOR_OVERRIDE).
    std::uint32_t prior_override_frames = 0;
    std::size_t prior_override_leds = 9;
    double prior_override_rms_px = 1.0;
    /// ... and the search drops its gyro rotation prior (the tilt prior stays) once this many consecutive warm searches
    /// found nothing (25 = 1 s at 25 Hz): with the prior the quad acquisition never lets a turned fit through to be
    /// counted (WT_PRIOR_OVERRIDE_AFTER).
    std::uint32_t prior_override_after = 25;
};

/// The hint's aim_from_raw quaternion (x, y, z; w >= 0 implied) as a rotation; none when all zero.
std::optional<cam::geom::Mat3> aim_from_raw_of(const std::array<double, 3>& v);

class WinTracker {
public:
    WinTracker(WinTrackCfg cfg, TrackCfg fallback);

    WinTrackCfg cfg;
    cam::geom::Mat3 device_from_aim = cam::geom::IDENTITY;
    std::array<bool, 2> wanted{true, true};

    struct Counts {
        std::uint64_t updates = 0;        // frames with a window update
        std::uint64_t misses = 0;         // predicted controllers without one
        std::uint64_t lost_frames = 0;    // frames spent in Lost
        std::uint64_t initing_frames = 0; // frames spent in Initing
        std::uint64_t acquisitions = 0;
        std::uint64_t relocks = 0;        // searches with the gyro prior that re-anchored the window
        std::uint64_t relocks_initing = 0; // of them, after the lost budget / far rule had run out (warm Initing)
        std::uint64_t relocks_strong = 0;  // of them, accepted away from the prediction by their LED count
        std::uint64_t relocks_refit = 0;   // of them, refit from the gyro's orientation (the fit's disagreed)
        std::uint64_t relocks_twin = 0;    // of those, off the ring's twin
        std::uint64_t relock_refused = 0;  // warm fits refused (orientation, position, tilt, the other controller)
        std::uint64_t relocks_tentative = 0; // relocks from under tentative_below LEDs, held back one frame
        std::uint64_t relocks_confirmed = 0; // of them, held by the next frame's update
        std::uint64_t relocks_reverted = 0;  // of them, undone (a miss or a weaker update)
        std::uint64_t far_resets = 0;
        std::uint64_t budget_resets = 0;
        std::uint64_t hyp_total = 0;      // pose hypotheses scored
        std::uint64_t hyp_p3p = 0, hyp_p2p = 0, hyp_p1p = 0;
        std::uint64_t pick_pred = 0, pick_p3p = 0, pick_p2p = 0, pick_p1p = 0, pick_alt = 0;
        std::uint64_t contested = 0;
        std::uint64_t reverted = 0;    // updates undone for a bad window rms
        std::uint64_t miss_no_pairs = 0; // no candidate pair within the radius
        std::uint64_t miss_one = 0;      // the best hypothesis matched a single LED
        std::uint64_t relock_short = 0; // relocks refused for too few inliers
        std::uint64_t relock_late = 0;  // matcher relocks beyond relock_frames, passed by the box rule
        std::uint64_t still_strict = 0, still_loose = 0, fast_stop_frames = 0;
        std::uint64_t imu_gaps = 0; // frames whose IMU did not cover the frame time (extrapolated)
        std::uint64_t imu_no_acc = 0; // IMU samples without an accelerometer reading (f_aim 0; the last one held)
        double iter_sum = 0.0;
        double match_ms = 0.0, push_ms = 0.0, search_ms = 0.0, hyp_ms = 0.0, step_ms = 0.0, step_max_ms = 0.0; // profile
        double vis_rms_sum = 0.0;
        std::uint64_t vis_rms_n = 0;
        std::uint64_t inliers_sum = 0;
        std::uint64_t fallback_frames = 0;
        // acquisition hypotheses (as imutrack)
        std::uint64_t hyp_started = 0, hyp_gyro_drops = 0, hyp_accepted = 0, hyp_motion_fail = 0, hyp_other_hand = 0, hyp_carry_refused = 0, acq_carry_dropped = 0, twin_drops = 0;
        // blob labels (cfg.labels) and the 4-LED warm relocks (cfg.warm_min_leds)
        std::uint64_t label_tracks = 0, hyp_label = 0, pick_label = 0, relocks_four = 0, relock_four_refused = 0;
        std::uint64_t prior_overrides = 0; // warm relocks that replaced a gyro prior strong fits contradicted
    };
    Counts counts;
    Stats& stats() { return fallback_.stats; }
    std::string describe_slots() const;

    void imu_push(std::size_t slot, const ImuIn& s);
    std::vector<Fix> step(const Rig& rig, const LedFrame& lf, std::uint64_t frame_ns);

private:
    enum class Mode { None, Initing, Tracking, Lost };
    struct Hand {
        Mode mode = Mode::None;
        Window win;
        std::uint64_t last_update = 0;
        /// The place of the last update with 5+ LEDs (world): the far rule of the warm relock measures from here, since
        /// a 2-3 LED update can leave the window's position metres off.
        std::optional<cam::geom::Vec3> good_p;
        std::uint64_t lost_t = 0;
        std::uint32_t lost_count = 0;
        std::uint32_t lost_threshold = 30;
        std::uint32_t frames_tracked = 0;
        std::size_t last_valid = 0;
        // fast-stop
        bool fast_stop = false;
        std::uint32_t quiet_frames = 0;
        std::uint32_t slow_frames = 0;
        int motion_cooldown = 0;
        bool fast = false;
        std::uint32_t slow_a_frames = 0;
        // the controller's up (gravity) learnt for the acquisition tilt test, as imutrack
        cam::geom::Vec3 up_w{0.0, 1.0, 0.0};
        std::uint32_t up_n = 0;
        // a tentative relock (cfg.tentative_below): the state to go back to if the next frame does not hold it
        bool tentative = false;
        std::optional<Window> tent_win;
        Mode tent_mode = Mode::Lost;
        std::uint64_t tent_lost_t = 0, tent_last_update = 0;
        std::uint32_t tent_lost_count = 0, tent_lost_threshold = 0, tent_frames_tracked = 0;
        std::optional<cam::geom::Vec3> tent_good_p;
        std::size_t tent_last_valid = 0;
        // strong warm fits refused as turned on consecutive search frames (cfg.prior_override_frames)
        std::uint32_t turned_strong = 0;
        std::uint64_t turned_frame = 0;
        cam::geom::Mat3 turned_r = cam::geom::IDENTITY;
        std::uint32_t search_empty = 0; // consecutive warm searches without a candidate for this hand
        // the gyro-carried orientation (world) and its time (cfg.carry_r): see lost_pred
        std::optional<cam::geom::Mat3> carry_r;
        std::uint64_t carry_t = 0;
        // the last update's orientation (world) carried by the gyro through a loss of any length (cfg.acq_carry_deg)
        std::optional<cam::geom::Mat3> acq_r;
        /// The twin watch (twin_watch): the window's newest state after each update (world), and the controller's
        /// gyro orientation then.
        struct TwinObs {
            std::uint64_t t = 0;
            cam::geom::Vec3 p{0.0, 0.0, 0.0};
            cam::geom::Mat3 r = cam::geom::IDENTITY;
            cam::geom::Mat3 qg = cam::geom::IDENTITY;
        };
        std::deque<TwinObs> tw;
        std::deque<double> tw_cos; // the last moving checks' cosines
        std::uint64_t acq_t = 0, acq_since = 0, acq_refused_t = 0;
        std::uint32_t acq_refused = 0;
    };
    /// The window's prediction to `t` over `st` (its IMU steps from the window's newest frame); past cfg.carry_after_s
    /// of loss the orientation is the one carried frame by frame instead (cfg.carry_r), since the IMU buffer no longer
    /// reaches back to the window. Records the carry.
    WinState lost_pred(std::size_t slot, Hand& hd, std::span<const ImuStep> st, std::uint64_t t);
    /// Remember the hand's state before a tentative relock / undo it.
    void tent_save(Hand& hd, const Window& win_before);
    void tent_revert(Hand& hd);
    std::array<Hand, 2> h_{};
    std::array<std::deque<ImuIn>, 2> imu_{};
    std::uint64_t head_seen_ = 0;
    Tracker fallback_;
    std::uint64_t frame_no_ = 0;
    std::uint64_t last_fix_ns_ = 0;
    // the LED ring's twin per model (acquisition hypotheses), found on first use
    std::array<std::optional<std::pair<cam::geom::Pose, double>>, 2> twin_{};
    bool twin_found_ = false;

    // acquisition hypotheses carried by the gyro (imutrack's ControllerDetect port)
    /// PiBridge: a tracked controller turned 180 deg about the vertical (the ring's yaw twin) has the same gyro deltas
    /// and the same gravity as the true pose; only its horizontal acceleration is reversed. Over the last second of
    /// updates: the cosine between the horizontal velocity changes the window's positions make and the ones its
    /// orientation makes of the accelerometer (nullopt: too little motion). Session 2026-12-06 09:34: the left hand
    /// acquired as that twin and tracked so for 86 s.
    std::optional<double> twin_cos(std::size_t slot, const Hand& hd, double& motion) const;
    void twin_watch(std::size_t slot, Hand& hd, std::uint64_t frame_ns);
    struct HypFrame {
        std::uint64_t t = 0;
        cam::geom::Mat3 r = cam::geom::IDENTITY; // world_from_model
        cam::geom::Vec3 p{0.0, 0.0, 0.0};
        cam::geom::Mat3 qg = cam::geom::IDENTITY;
        JointSolve j;
    };
    struct Hyp {
        std::vector<HypFrame> f;
        std::uint32_t misses = 0;
    };
    std::array<std::vector<Hyp>, 2> hyps_{};
    std::optional<std::pair<HypFrame, cam::geom::Vec3>> hyp_step(std::size_t slot, std::uint64_t frame_ns,
                                                                 const std::vector<HypFrame>& cands);
    double hyp_err(std::size_t slot, const Hyp& h, bool& still) const;
    /// Pimax's three-frame IMU test of an acquisition hypothesis (ControllerDetect, acquisition.md): static (the
    /// accelerometer about 1 g) -- every frame's gravity within 0.3 rad and the vision acceleration's specific force
    /// within 5 m/s^2 of the accelerometer; moving (else, or static failed) -- the vision velocity at the middle frame
    /// within 0.1 rad / 25 % of the IMU-propagated one, its specific force within 0.3 rad of the accelerometer, the
    /// raw vision velocity within 0.3 rad. Our hyp_err's absolute 0.5 m/s let slowly moved hands acquire turned
    /// about the vertical (twin and 50-60 deg yaw errors, session 2026-12-06 09:34).
    bool pimax_test(std::size_t slot, const Hyp& h) const;

    const ImuIn* imu_at(std::size_t slot, std::uint64_t t) const;
    bool imu_live(std::size_t slot, std::uint64_t t) const;
    /// The rig the tracker works with: `rig` with its LED models shifted to the IMU point (cfg.lever_arm), built once
    /// per rig; `lever_` holds the shift per model (the IMU's position in the model frame; zero without the option).
    const Rig& imu_rig(const Rig& rig);
    const Rig* rig_src_ = nullptr;
    std::optional<Rig> imu_rig_;
    std::array<cam::geom::Vec3, 2> lever_{};
    /// Per model: ImuToDevice's rotation and the built-in calibration's aim_from_raw (the fallback), see dfa().
    std::array<cam::geom::Mat3, 2> rjson_{cam::geom::IDENTITY, cam::geom::IDENTITY};
    bool axes_ready_ = false;

public:
    /// The gyro calibration's aim_from_raw per hand for samples that carry none (old dumps, an old hint writer):
    /// the bench sets the built-in calibration's (fuse::default_calib); unset, such samples keep device_from_aim.
    std::array<std::optional<cam::geom::Mat3>, 2> aim_from_raw_default{};

private:
    /// device_from_aim for a sample of `slot`: ImuToDevice x aim_from_raw^T (cfg.imu_axes_json), else the fixed one.
    cam::geom::Mat3 dfa(std::size_t slot, const ImuIn* im) const;
    /// A labelled blob of the last frame (cfg.labels): its place, its last displacement, its label and its age in
    /// frames since the fit that labelled it.
    struct BlobLabel {
        std::size_t slot = 0, led = 0;
        double u = 0.0, v = 0.0, du = 0.0, dv = 0.0;
        std::uint32_t age = 0;
    };
    std::vector<std::vector<BlobLabel>> labels_; // per camera
    std::vector<std::vector<std::optional<std::pair<std::size_t, std::size_t>>>> cur_labels_; // per camera, per blob: (slot, led)
    /// Carry the last frame's labels onto this frame's blobs (fills cur_labels_, drops the labels not found).
    void track_labels(const std::vector<CamObs>& obs);
    /// Re-label from this frame's fits: a fitted hand's labels are replaced by its inliers.
    void relabel(const std::vector<CamObs>& obs, const std::vector<Found>& pre);
    /// The device-frame angular rate (rad/s) of the last IMU interval at or before t.
    cam::geom::Vec3 omega_dev(std::size_t slot, std::uint64_t t) const;
    /// A fix of the IMU-point model moved to the model origin: pose and velocity (see cfg.lever_arm).
    void to_device(std::size_t slot, Fix& fx, std::uint64_t t) const;
    /// IMU steps (device frame) over (t0, t1], partial samples scaled, the tail past the last sample extrapolated.
    std::vector<ImuStep> steps(std::size_t slot, std::uint64_t t0, std::uint64_t t1, bool* gap) const;
    struct ImuStats {
        bool ok = false;
        double mean_g = 0, std_g = 0, max_g = 0, mean_a = 0, std_a = 0, max_dev = 0;
    };
    ImuStats imu_stats(std::size_t slot, std::uint64_t t, const cam::geom::Vec3& bg, const cam::geom::Vec3& ba) const;

    struct Match {
        std::vector<Matches> per_cam; // (led, blob) per camera
        std::size_t count = 0;
        double err = 0.0; // summed px error
        double dt = 0.0;  // from the prediction
        double dr = 0.0;
        int kind = 0;     // 0 prediction, 1 p3p, 2 p2p, 3 p1p
        std::size_t pred_count = 0; // the prediction's own inliers (debug)
        double pred_err = 0.0;
        cam::geom::Pose body_pose; // body_from_model of the hypothesis
        std::size_t box_blobs = 0;  // free blobs inside the hypothesis' projected LED boxes (all cameras)
        std::size_t expected = 0;   // LEDs projected visible under the hypothesis (all cameras)
    };
    /// Pimax's matcher for one controller: the best hypothesis' matches (nullopt: fewer than min_leds).
    std::optional<Match> match(const Rig& rig, std::size_t slot, const WinState& pred, const cam::geom::Pose& bfw,
                               const std::vector<CamObs>& obs, const std::vector<std::vector<bool>>& used);
};

} // namespace pibridge::ctrl::track
