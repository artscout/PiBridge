// SPDX-License-Identifier: MIT
// The drift estimator of pibridge-roommap auto --track / --confirm (drift_estimator.h): the quality gates, the
// consensus over the buffer, the plausibility limit and the confirmed jump, the write deadband, the offset written.
#include "drift_estimator.h"
#include "pibridge_test.h"

#include <cmath>

namespace dr = pibridge::roommap::drift;
using dr::Vec3;

namespace {
// a good fit of the world drifted by `yaw_deg` (about the world origin) and `t`, seen with the head at `head`
dr::Fit good(double t_s, double o_yaw, const Vec3& o_t, double yaw_deg, const Vec3& t, const Vec3& head) {
    dr::Fit f;
    f.t_s = t_s;
    // F = O * D: yaw adds, t_F = t_O + R(yaw_O) t_D
    f.yaw_deg = o_yaw + yaw_deg;
    f.t = pibridge::cam::geom::add(o_t, dr::rot_y(o_yaw, t));
    f.head = head;
    f.frames = 20;
    f.inliers = 400;
    f.rms_deg = 0.5;
    f.spread_deg = 1.5;
    f.spread_m = 0.05;
    return f;
}
const double O_YAW = -49.0;
const Vec3 O_T{0.79, -0.82, 0.15};
const Vec3 HEAD{1.8, 1.6, 0.3};
} // namespace

TEST(drift_gates_reject_poor_fits_and_still_or_lost_windows) {
    dr::Estimator e(O_YAW, O_T, 0.0);
    dr::Fit f = good(5, O_YAW, O_T, 0, {0, 0, 0}, HEAD);
    f.frames = 14;
    CHECK(e.fit(f).verdict == dr::Verdict::Gated && e.buffered() == 0);
    f = good(5, O_YAW, O_T, 0, {0, 0, 0}, HEAD);
    f.inliers = 299;
    CHECK(e.fit(f).verdict == dr::Verdict::Gated);
    f = good(5, O_YAW, O_T, 0, {0, 0, 0}, HEAD);
    f.rms_deg = 1.1;
    CHECK(e.fit(f).verdict == dr::Verdict::Gated);
    f = good(5, O_YAW, O_T, 0, {0, 0, 0}, HEAD);
    f.spread_deg = 3.5;
    CHECK(e.fit(f).verdict == dr::Verdict::Gated);
    f = good(5, O_YAW, O_T, 0, {0, 0, 0}, HEAD);
    f.spread_m = 0.16;
    CHECK(e.fit(f).verdict == dr::Verdict::Gated);
    f = good(5, O_YAW, O_T, 0, {0, 0, 0}, HEAD);
    f.loss = true;
    CHECK(e.fit(f).verdict == dr::Verdict::Gated);
    f = good(5, O_YAW, O_T, 0, {0, 0, 0}, HEAD);
    f.still = true;
    CHECK(e.fit(f).verdict == dr::Verdict::Gated);
    CHECK(e.buffered() == 0);
    // a good one is buffered, with its residual
    f = good(5, O_YAW, O_T, 1.0, {0, 0, 0}, HEAD);
    const auto d = e.fit(f);
    CHECK(d.verdict == dr::Verdict::Buffered && e.buffered() == 1);
    CHECK(std::abs(d.resid_yaw_deg - 1.0) < 1e-9);
    // 1 deg about the origin moves a head 1.8 m out by 3.2 cm
    CHECK(std::abs(d.head_err_m - 2 * std::sin(0.5 * M_PI / 180.0) * std::hypot(HEAD[0], HEAD[2])) < 1e-6);
}

TEST(drift_consensus_needs_three_agreeing_fits_and_ignores_a_lone_outlier) {
    dr::Estimator e(O_YAW, O_T, 0.0);
    // the start allowance (a "loss" at t0): 0.5 + 5 deg + 3 deg/min
    CHECK(e.fit(good(5, O_YAW, O_T, 1.0, {0, 0, 0}, HEAD)).verdict == dr::Verdict::Buffered);
    CHECK(e.fit(good(10, O_YAW, O_T, 7.0, {0, 0, 0}, HEAD)).verdict == dr::Verdict::Buffered); // an outlier
    // three fits, only two agree with the median: no consensus
    auto d = e.fit(good(15, O_YAW, O_T, 1.2, {0, 0, 0}, HEAD));
    CHECK(d.verdict == dr::Verdict::NoConsensus);
    CHECK(e.target().yaw_deg == 0.0);
    // the fourth agrees: 3 of 4 within 0.6 deg of the median -> accepted, the outlier has no say
    d = e.fit(good(20, O_YAW, O_T, 0.9, {0, 0, 0}, HEAD));
    CHECK(d.verdict == dr::Verdict::Accepted && d.write && !d.snap);
    CHECK(std::abs(e.target().yaw_deg - 1.1) < 1e-9); // the median of 0.9, 1.0, 1.2, 7.0 is (1.0 + 1.2) / 2
    // the offset to write is O * D_hat: the yaw adds, the translation is the agreeing fits' head error at the head
    CHECK(std::abs(d.offset_yaw_deg - (O_YAW + 1.1)) < 1e-9);
    CHECK(d.offset_t[1] == 0.0); // the chaperone carries the floor
    // D_hat applied to the head reproduces the median head error of the agreeing fits (the 1.0 deg fit's in both
    // components here: a yaw about the origin moves this head by 2 sin(a/2) x 1.825 m), not the lever of the median yaw
    const Vec3 dh = pibridge::cam::geom::sub(pibridge::cam::geom::add(dr::rot_y(e.target().yaw_deg, HEAD), e.target().t), HEAD);
    const double lever = 2 * std::sin(0.5 * 1.0 * M_PI / 180.0) * std::hypot(HEAD[0], HEAD[2]);
    CHECK(std::abs(std::hypot(dh[0], dh[2]) - lever) < 1e-9);
    CHECK(std::abs(d.dpos_m - lever) < 1e-9);
}

TEST(drift_small_changes_are_accepted_but_not_written) {
    dr::Estimator e(O_YAW, O_T, 0.0);
    for (int i = 0; i < 3; i++) {
        e.fit(good(5.0 * (i + 1), O_YAW, O_T, 1.0, {0, 0, 0}, HEAD));
    }
    CHECK(std::abs(e.target().yaw_deg - 1.0) < 1e-9);
    CHECK(std::abs(e.written().yaw_deg - 1.0) < 1e-9);
    // a creep under the 0.1 deg write deadband: the buffer's median follows it in 0.04 deg steps (five fits each),
    // every consensus is accepted, nothing is written until the change against the last WRITTEN target reaches 0.1 deg
    double t = 20.0;
    std::size_t writes = 0;
    for (const double yaw : {1.04, 1.08}) {
        for (int i = 0; i < 5; i++, t += 5.0) {
            const auto d = e.fit(good(t, O_YAW, O_T, yaw, {0, 0, 0}, HEAD));
            CHECK(d.verdict == dr::Verdict::Accepted && !d.write);
            writes += d.write ? 1 : 0;
        }
        CHECK(std::abs(e.target().yaw_deg - yaw) < 1e-9 && std::abs(e.written().yaw_deg - 1.0) < 1e-9);
    }
    for (int i = 0; i < 5; i++, t += 5.0) {
        const auto d = e.fit(good(t, O_YAW, O_T, 1.12, {0, 0, 0}, HEAD));
        CHECK(d.verdict == dr::Verdict::Accepted);
        if (d.write) {
            writes++;
            CHECK(std::abs(d.dyaw_deg - 0.12) < 1e-9);
        }
    }
    CHECK(writes == 1 && std::abs(e.written().yaw_deg - 1.12) < 1e-9);
}

TEST(drift_translation_only_is_estimated_horizontally) {
    dr::Estimator e(O_YAW, O_T, 0.0);
    dr::Decision d;
    for (int i = 0; i < 3; i++) {
        d = e.fit(good(5.0 * (i + 1), O_YAW, O_T, 0.0, {0.10, 0.03, -0.02}, HEAD));
    }
    CHECK(d.verdict == dr::Verdict::Accepted && d.write);
    CHECK(std::abs(d.dyaw_deg) < 1e-9 && std::abs(d.dpos_m - std::hypot(0.10, 0.02)) < 1e-9);
    CHECK(std::abs(e.target().t[0] - 0.10) < 1e-9 && std::abs(e.target().t[2] + 0.02) < 1e-9 && e.target().t[1] == 0.0);
    CHECK(std::abs(d.resid_y_m - 0.03) < 1e-9); // the vertical is logged, not corrected
    // the written offset: t_O + R(yaw_O) t_D with y = 0
    const Vec3 want = pibridge::cam::geom::add(O_T, dr::rot_y(O_YAW, {0.10, 0.0, -0.02}));
    CHECK(std::abs(d.offset_t[0] - want[0]) < 1e-9 && std::abs(d.offset_t[2] - want[2]) < 1e-9 && d.offset_t[1] == 0.0);
}

TEST(drift_implausible_consensus_is_rejected_until_five_in_a_row_then_a_snap_jump) {
    dr::Estimator e(O_YAW, O_T, 0.0);
    // settle at 0 deg after the start allowance has run out (t > 60 s since t0 and the last change)
    for (int i = 0; i < 3; i++) {
        e.fit(good(5.0 * (i + 1), O_YAW, O_T, 0.0, {0, 0, 0}, HEAD));
    }
    // the world jumps by 7 deg at t = 100 s: the first two fits are outvoted by the three old ones in the buffer
    // (the consensus stays 0, nothing changes), from the third the median is 7 deg, 0.5 deg + 3 deg/min x 5-25 s
    // allowed: implausible, four times
    dr::Decision d;
    for (int i = 0; i < 2; i++) {
        d = e.fit(good(100.0 + 5.0 * i, O_YAW, O_T, 7.0, {0, 0, 0}, HEAD));
        CHECK(d.verdict == dr::Verdict::Accepted && !d.write);
    }
    for (int i = 2; i < 6; i++) {
        d = e.fit(good(100.0 + 5.0 * i, O_YAW, O_T, 7.0, {0, 0, 0}, HEAD));
        CHECK(d.verdict == dr::Verdict::Implausible);
    }
    CHECK(e.implausible_run() == 4 && e.target().yaw_deg == 0.0);
    // the fifth in a row (25 s of agreeing fits that all say the world jumped): a confirmed jump, written with snap
    d = e.fit(good(130.0, O_YAW, O_T, 7.0, {0, 0, 0}, HEAD));
    CHECK(d.verdict == dr::Verdict::Jump && d.write && d.snap && e.jumps() == 1);
    CHECK(std::abs(e.target().yaw_deg - 7.0) < 1e-9 && e.implausible_run() == 0);
    // a drift of 0.5 deg later is taken as soon as the median moves (within 0.5 deg + 3 deg/min x 5 s = 0.75 deg)
    for (int i = 0; i < 3; i++) {
        d = e.fit(good(180.0 + 5.0 * i, O_YAW, O_T, 7.5, {0, 0, 0}, HEAD));
    }
    CHECK(d.verdict == dr::Verdict::Accepted && d.write && !d.snap && std::abs(e.target().yaw_deg - 7.5) < 1e-9);
    CHECK(std::abs(d.dyaw_deg - 0.5) < 1e-9);
}

TEST(drift_a_loss_clears_the_buffer_and_widens_the_gate) {
    dr::Estimator e(O_YAW, O_T, 0.0);
    for (int i = 0; i < 3; i++) {
        e.fit(good(5.0 * (i + 1), O_YAW, O_T, 0.0, {0, 0, 0}, HEAD));
    }
    for (int i = 0; i < 2; i++) {
        e.fit(good(100.0 + 5.0 * i, O_YAW, O_T, 0.0, {0, 0, 0}, HEAD));
    }
    CHECK(e.buffered() == 5);
    e.loss(110.0);
    CHECK(e.buffered() == 0);
    // the gyro drifted 4 deg while lost: the first consensus after the loss is taken at once (0.5 + 5 + rate)
    dr::Decision d;
    for (int i = 0; i < 3; i++) {
        d = e.fit(good(115.0 + 5.0 * i, O_YAW, O_T, 4.0, {0, 0, 0}, HEAD));
    }
    CHECK(d.verdict == dr::Verdict::Accepted && d.write && !d.snap && std::abs(e.target().yaw_deg - 4.0) < 1e-9);
}

TEST(drift_wrap_and_rotation_helpers) {
    CHECK(dr::wrap_deg(190.0) == -170.0 && dr::wrap_deg(-190.0) == 170.0 && dr::wrap_deg(180.0) == 180.0);
    const Vec3 v = dr::rot_y(90.0, {1.0, 0.0, 0.0});
    CHECK(std::abs(v[0]) < 1e-12 && std::abs(v[2] + 1.0) < 1e-12); // +X turned about +Y lands on -Z
}

PIBRIDGE_TEST_MAIN()
