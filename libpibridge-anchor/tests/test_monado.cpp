// SPDX-License-Identifier: MIT
// The other side of the files: omarchyvr's Monado hook pimax_anchor.h itself (tests/monado_side.c, built from the
// checkout) writes the head ring, which this library reads, and reads the offset file this library writes.
// Skipped (77) without the checkout.
#include "pibridge/anchor/rustx.h"
#include "pibridge/anchor/stage.h"
#include "pibridge/anchor/world.h"
#include "pibridge/cam/rustfmt.h"
#include "pibridge_test.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <filesystem>
#include <thread>

using namespace pibridge;
namespace g = cam::geom;
namespace rf = cam::rfmt;

#ifdef PIBRIDGE_HAVE_MONADO_ANCHOR
extern "C" {
void pibridge_monado_anchor_query(std::int64_t at_ns, const float p[7], std::uint32_t flags, float out[7]);
int pibridge_monado_anchor_state(float offset[7], float applied[7]);
void pibridge_monado_clock_shift(std::int64_t ns);
void pibridge_monado_stage_init(float lift_m);
int pibridge_monado_stage_query(const float p[7], float out[7], char* room, std::size_t room_len);
}

TEST(monado_ring_and_our_offset) {
    const char* t = std::getenv("TMPDIR");
    const std::string d = std::string(t != nullptr ? t : "/tmp") + "/anchor-monado-" + std::to_string(anchor::rs::process_id());
    std::filesystem::remove_all(d);
    std::filesystem::create_directories(d);
    const std::string off = d + "/pimax-anchor.offset";
    const std::string head = d + "/pimax-anchor.head";
    ::setenv("PIMAX_ANCHOR", "1", 1);
    ::setenv("PIMAX_ANCHOR_FILE", off.c_str(), 1);
    ::setenv("PIMAX_ANCHOR_HEAD_FILE", head.c_str(), 1);
    CHECK(anchor::offset_path() == off && anchor::ring_path() == head);
    // a stale offset of an earlier session: Monado deletes it at its start
    CHECK(cam::write_file(off, "pimax-anchor-offset 1\npid 1\npose 0 0 0 0 0 0 1\n").has_value());

    // Monado records 140 head queries 4 ms apart (valid orientation; every third one without a position)
    const std::uint32_t ori = 1u << 0, pos = 1u << 1;
    const std::uint64_t t0 = anchor::rs::monotonic_ns();
    float out[7];
    for (int i = 0; i < 140; i++) {
        const double a = 0.01 * i;
        const float p[7] = {static_cast<float>(0.002 * i), 1.6f, static_cast<float>(-0.001 * i), 0.0f,
                            static_cast<float>(std::sin(a / 2)), 0.0f, static_cast<float>(std::cos(a / 2))};
        pibridge_monado_anchor_query(static_cast<std::int64_t>(t0 + 4000000ull * i), p, i % 3 == 2 ? ori : ori | pos, out);
        // no offset yet: the pose passes unchanged
        CHECK(out[0] == p[0] && out[1] == p[1] && out[6] == p[6]);
    }
    CHECK(!cam::path_exists(off));
    const auto r = anchor::HeadRing::read(head);
    CHECK(r.has_value());
    if (!r) {
        return;
    }
    CHECK(r->pid == anchor::rs::process_id());
    CHECK(r->samples.size() == 128);
    // the newest 128 samples, in time order, the floats exactly as Monado stored them
    const auto& last = r->samples.back();
    CHECK(last.ts_ns == t0 + 4000000ull * 139);
    CHECK(last.pose.t[0] == static_cast<double>(static_cast<float>(0.002 * 139)));
    CHECK(last.valid == (139 % 3 != 2));
    CHECK(r->samples.front().ts_ns == t0 + 4000000ull * 12);
    // the feed: this process is not a monado-service, so it is named as another program's
    const auto f = anchor::check_feed(r, {anchor::rs::process_id()}, t0 + 4000000ull * 140, anchor::pid_alive);
    CHECK(f.kind == anchor::Feed::Kind::Live);

    // our offset for this "Monado" (pid = this process), with the lease
    CHECK(anchor::take_lease(off, anchor::rs::process_id(), anchor::Role::Apply).has_value());
    const g::Pose o{g::rodrigues({0.0, 0.7, 0.0}), {0.25, -1.4, 0.6}};
    CHECK(anchor::write_offset(off, anchor::rs::process_id(), o).has_value());
    pibridge_monado_clock_shift(300000000); // past the hook's 250 ms re-read interval
    const float p[7] = {0.1f, 1.6f, -0.2f, 0.0f, 0.0f, 0.0f, 1.0f};
    pibridge_monado_anchor_query(static_cast<std::int64_t>(t0 + 4000000ull * 141), p, ori | pos, out);
    float so[7], sa[7];
    const int st = pibridge_monado_anchor_state(so, sa);
    CHECK(st == 7); // enabled, offset parsed, applied
    const auto [tt, q] = anchor::pq(o);
    // Monado parses the text with sscanf("%f"): the 6/7-decimal text, as floats
    for (int i = 0; i < 3; i++) {
        CHECK(std::abs(so[i] - tt[i]) < 1e-6);
    }
    for (int i = 0; i < 4; i++) {
        CHECK(std::abs(so[3 + i] - q[i]) < 1e-6);
        CHECK(sa[3 + i] == so[3 + i]); // the first offset of a session is placed at once
    }
    // app_from_slam = offset * slam
    const g::Vec3 want = o.apply({0.1, 1.6, -0.2});
    for (int i = 0; i < 3; i++) {
        CHECK(std::abs(out[i] - want[i]) < 1e-5);
    }
    // an offset for another pid is ignored (the hook drops it). The hook sees a change by the file's mtime, which
    // moves in kernel clock ticks: wait one.
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    CHECK(anchor::take_lease_as(off, 12345, 99, anchor::Role::Apply, [](std::uint32_t) { return false; },
                                [](std::uint32_t) -> std::expected<void, std::string> { return {}; })
              .has_value());
    CHECK(anchor::write_offset_as(off, 12345, 99, o).has_value());
    pibridge_monado_clock_shift(300000000);
    pibridge_monado_anchor_query(static_cast<std::int64_t>(t0 + 4000000ull * 142), p, ori | pos, out);
    CHECK((pibridge_monado_anchor_state(so, sa) & 2) == 0);
    std::filesystem::remove_all(d);
}
TEST(monado_pose_shm_driver_applies_our_stage) {
    const char* t = std::getenv("TMPDIR");
    const std::string d = std::string(t != nullptr ? t : "/tmp") + "/anchor-stage-" + std::to_string(anchor::rs::process_id());
    std::filesystem::remove_all(d);
    std::filesystem::create_directories(d);
    const std::string stage = d + "/stage", off = d + "/anchor.offset";
    ::setenv("PIBRIDGE_STAGE_FILE", stage.c_str(), 1);
    ::setenv("PIMAX_ANCHOR_FILE", off.c_str(), 1);
    // a stage of an earlier session: the driver deletes it at its start
    CHECK(cam::write_file(stage, "pibridge-stage 1\nfloor 9\ncentre 9 9\nyaw 90\n").has_value());
    pibridge_monado_stage_init(1.65f);
    CHECK(!cam::path_exists(stage));
    // no stage: the lift (the tracker origin the eye height above STAGE's floor); the orientation untouched
    const float p[7] = {0.5f, 0.1f, -0.25f, 0.0f, 0.3826834f, 0.0f, 0.9238795f};
    float out[7];
    char room[64];
    CHECK(pibridge_monado_stage_query(p, out, room, sizeof room) == 0);
    CHECK(std::abs(out[0] - 0.5f) < 1e-6 && std::abs(out[1] - 1.75f) < 1e-6 && std::abs(out[2] + 0.25f) < 1e-6);
    CHECK(out[4] == p[4] && out[6] == p[6]);
    // our stage, but no offset yet: still the lift (the tracker world is raw)
    anchor::Stage st;
    st.room = "home";
    st.floor_y = -1.6425;
    st.centre = {0.3125, -0.845};
    st.yaw = rf::to_radians(37.5);
    st.size = std::array<double, 2>{2.0, 2.5};
    CHECK(anchor::write_stage(stage, st).has_value());
    pibridge_monado_clock_shift(300000000);
    CHECK(pibridge_monado_stage_query(p, out, room, sizeof room) == 0);
    CHECK(std::abs(out[1] - 1.75f) < 1e-6);
    // the offset arrives: the stage applies -- the same numbers as our stage_from_room (float rounding)
    CHECK(cam::write_file(off, "pimax-anchor-offset 1\npid 1\npose 0 0 0 0 0 0 1\n").has_value());
    pibridge_monado_clock_shift(300000000);
    CHECK(pibridge_monado_stage_query(p, out, room, sizeof room) == 1);
    CHECK(std::string(room) == "home");
    const g::Pose sfr = anchor::stage_from_room(st);
    const g::Vec3 want = sfr.apply({p[0], p[1], p[2]});
    for (int i = 0; i < 3; i++) {
        CHECK(std::abs(out[i] - want[i]) < 1e-5);
    }
    // the orientation: yaw(-37.5) * yaw(45) = yaw(7.5)
    const double half = rf::to_radians(7.5) / 2;
    CHECK(std::abs(out[4] - std::sin(half)) < 1e-5 && std::abs(out[6] - std::cos(half)) < 1e-5);
    // the centre on the floor is STAGE's origin
    const float c[7] = {0.3125f, -1.6425f, -0.845f, 0, 0, 0, 1};
    pibridge_monado_clock_shift(300000000);
    CHECK(pibridge_monado_stage_query(c, out, room, sizeof room) == 1);
    CHECK(std::abs(out[0]) < 1e-5 && std::abs(out[1]) < 1e-5 && std::abs(out[2]) < 1e-5);
    // a recenter rewrites the file: picked up by its mtime (one kernel tick later)
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    const anchor::Stage rc = anchor::recentred(st, g::Pose{g::rot_x(0.0), {2.0, 0.1, -3.0}});
    CHECK(anchor::write_stage(stage, rc).has_value());
    pibridge_monado_clock_shift(300000000);
    const float h[7] = {2.0f, 0.1f, -3.0f, 0, 0, 0, 1};
    CHECK(pibridge_monado_stage_query(h, out, room, sizeof room) == 1);
    CHECK(std::abs(out[0]) < 1e-5 && std::abs(out[2]) < 1e-5 && std::abs(out[1] - (0.1 + 1.6425)) < 1e-4);
    // the stage removed (a room without a stored floor placed): the lift again
    anchor::remove_stage(stage);
    pibridge_monado_clock_shift(300000000);
    CHECK(pibridge_monado_stage_query(p, out, room, sizeof room) == 0);
    CHECK(std::abs(out[1] - 1.75f) < 1e-6);
    ::unsetenv("PIBRIDGE_STAGE_FILE");
    ::unsetenv("PIMAX_ANCHOR_FILE");
    std::filesystem::remove_all(d);
}
#else
int main() {
    std::puts("skipped: no omarchyvr checkout (forks/monado pimax_anchor.h)");
    return 77;
}
#define PIBRIDGE_NO_MAIN
#endif

#ifndef PIBRIDGE_NO_MAIN
PIBRIDGE_TEST_MAIN()
#endif
