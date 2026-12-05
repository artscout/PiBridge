// SPDX-License-Identifier: MIT
// pibridge-headtrack's own pieces: the IMU clock mapping, the 3DoF fallback, the pose file's source, the drift applier.
#include "headtrack.h"
#include "pibridge_test.h"
#include "world.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <chrono>
#include <cstdlib>
#include <iterator>
#include <string>
#include <vector>
#include <unistd.h>

namespace ht = pibridge::headtrack;
namespace ps = pibridge::hmd::pose_shm;

TEST(imu_time_unwraps_and_follows_the_least_delayed_sample) {
    ht::ImuTime t;
    const std::int64_t base = 1'000'000'000'000;
    // device time 1 ms per sample, arriving 2 ms late, one 0.1 ms quick
    const std::int64_t a = t.map(1000, base + 2'000'000);
    const std::int64_t b = t.map(2000, base + 1'000'000 + 2'000'000);
    const std::int64_t c = t.map(3000, base + 2'000'000 + 1'900'000); // the quickest so far: the offset follows it
    CHECK(b - a == 1'000'000);
    CHECK(c - b == 900'000 || c - b == 1'000'000); // the quicker offset moves the mapping by up to 0.1 ms
    // the u32 device clock wraps: the mapped time goes on increasing by the real step
    ht::ImuTime w;
    const std::int64_t x = w.map(0xffffff00u, base);
    const std::int64_t y = w.map(0x00000100u, base + 512'000);
    CHECK(y - x == 512'000);
    const auto r = w.ref();
    CHECK(r.valid == 1 && r.dev_ts_u32 == 0x100u && r.dev_ext_us == 0x100000100ull);
}

TEST(orientation_starts_level_from_gravity_and_learns_the_gyro_bias) {
    ht::Orientation o;
    CHECK(!o.valid());
    // resting level (gravity along +y in the head's OpenXR axes), a gyro bias of 0.01 rad/s about y
    for (int i = 0; i < 1500; i++) {
        o.update(1'000'000LL * (i + 1), {0, 9.80665, 0}, {0, 0.01, 0});
    }
    CHECK(o.valid());
    const auto q = o.q();
    CHECK(std::abs(q[0]) < 0.02 && std::abs(q[2]) < 0.02); // no tilt
    CHECK(std::abs(o.gyro()[1]) < 1e-6);                     // the bias is learnt at rest
}

TEST(the_pose_file_says_who_writes_it) {
    const auto path = std::filesystem::temp_directory_path() / ("pibridge-test-headtrack-" + std::to_string(::getpid()));
    {
        auto p = ps::Publisher::create(path);
        CHECK(p.has_value());
        if (!p) {
            return;
        }
        ps::State s;
        s.source = ps::SOURCE_HEADTRACK;
        s.tracking = 3;
        s.devices[0].state = 1;
        s.devices[0].t_ns = 42;
        p->publish(s, 100);
    }
    std::ifstream in(path, std::ios::binary);
    const std::vector<std::uint8_t> f{std::istreambuf_iterator<char>(in), {}};
    const auto s = ps::decode(f);
    CHECK(s && s->source == ps::SOURCE_HEADTRACK && s->tracking == 3 && s->written_ns == 100 && s->devices[0].t_ns == 42);
    std::filesystem::remove(path);
}

// shadow_take.h: a take round-trips (both plain and zlib records), dropped sets are counted, a truncated tail is the end
TEST(head_shadow_take_round_trips) {
    for (const bool zlib : {false, true}) {
        const std::string path = "/tmp/pibridge-headtrack-test-take-" + std::to_string(::getpid()) + (zlib ? "z" : "") + ".bin";
        std::vector<std::uint8_t> a(8 * 4), b(8 * 4);
        for (std::size_t i = 0; i < a.size(); i++) {
            a[i] = static_cast<std::uint8_t>(i);
            b[i] = static_cast<std::uint8_t>(255 - i);
        }
        {
            std::string err;
            auto w = ht::ShadowTakeWriter::start(path, 2, 8, 4, zlib, &err);
            CHECK(w != nullptr);
            if (!w) {
                continue;
            }
            w->push(1'000'000, 1'020'000, {a.data(), b.data()});
            w->push(41'000'000, 41'019'000, {b.data(), a.data()});
        }
        std::string err;
        auto r = ht::ShadowTakeReader::open(path, &err);
        CHECK(r != nullptr && r->tiles == 2 && r->w == 8 && r->h == 4 && ((r->flags & ht::SHADOW_TAKE_ZLIB) != 0) == zlib);
        if (!r) {
            continue;
        }
        ht::ShadowTakeFrame f;
        CHECK(r->next(f, &err) && f.ts_ns == 1'000'000 && f.arrival_ns == 1'020'000 && f.data.size() == 64);
        CHECK(std::equal(a.begin(), a.end(), f.data.begin()) && std::equal(b.begin(), b.end(), f.data.begin() + 32));
        CHECK(r->next(f, &err) && f.ts_ns == 41'000'000 && std::equal(b.begin(), b.end(), f.data.begin()));
        CHECK(!r->next(f, &err) && !r->truncated && err.empty());
        CHECK(r->rewind() && r->next(f, &err) && f.ts_ns == 1'000'000);
        r.reset();
        // a recording killed mid-record ends at the last whole frame set
        std::filesystem::resize_file(path, std::filesystem::file_size(path) - 5);
        r = ht::ShadowTakeReader::open(path, &err);
        CHECK(r && r->next(f, &err) && !r->next(f, &err) && r->truncated);
        std::filesystem::remove(path);
    }
}


// world.h drift_step (docs/research/head-yaw-correction.md D): the yaw of a drift correction is applied about the head
// at gain x the head's own yaw rate, capped, only while the head turns, never while still; the head does not move.
namespace {
ht::Quat qy(double deg) {
    const double h = deg * M_PI / 360.0;
    return {0, std::sin(h), 0, std::cos(h)};
}
double deg(double rad) {
    return rad * 180.0 / M_PI;
}
double dist(const ht::Vec3& a, const ht::Vec3& b) {
    return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}
} // namespace

TEST(drift_yaw_is_applied_about_the_head_at_the_gain_of_the_head_turn) {
    const ht::RigidPose start{{0.79, 0.0, 0.15}, qy(-49.0)};
    ht::RigidPose target{start.p, qy(-46.0)}; // the room map says the world is 3 deg off
    ht::RigidPose applied = start;
    const ht::DriftLaw law;
    const double dt = 0.001;
    // the head 1.8 m from the origin, turning at 30 deg/s
    ht::HeadMotion turning;
    turning.yaw_dps = 30.0;
    turning.dps = 30.0;
    double head_yaw = 0.0, applied_total = 0.0;
    for (int i = 0; i < 1000; i++) {
        head_yaw += 30.0 * dt;
        const ht::RigidPose raw{{1.8, 1.6, 0.3}, qy(head_yaw)};
        const ht::Vec3 h_before = ht::compose(applied, raw).p;
        const auto [dyaw, dpos] = ht::drift_step(applied, target, raw, turning, dt, law);
        const ht::Vec3 h_after = ht::compose(applied, raw).p;
        CHECK(std::abs(dyaw - law.yaw_gain * 30.0 * dt) < 1e-9); // 0.0015 deg per tick = gain x the head's 0.03 deg
        CHECK(dpos == 0.0);
        CHECK(dist(h_before, h_after) < 1e-9); // the head did not move
        applied_total += dyaw;
    }
    CHECK(std::abs(applied_total - 1.5) < 1e-6); // 1.5 deg in 1 s at 30 deg/s
    CHECK(std::abs(deg(ht::yaw_of(applied.q)) - (-47.5)) < 1e-6);
    // the offset's origin moved: that is what keeps the head in place (3 cm per degree at 1.8 m)
    CHECK(dist(applied.p, start.p) > 0.03);
    // at rest: nothing, whatever the error
    ht::HeadMotion rest;
    const ht::RigidPose raw{{1.8, 1.6, 0.3}, qy(head_yaw)};
    const ht::RigidPose before = applied;
    CHECK(ht::drift_step(applied, target, raw, rest, dt, law).first == 0.0);
    CHECK(applied.q == before.q && applied.p == before.p);
    // under the 5 deg/s deadband: nothing
    ht::HeadMotion slow;
    slow.yaw_dps = 4.0;
    CHECK(ht::drift_step(applied, target, raw, slow, dt, law).first == 0.0);
    // still or frozen: nothing, even while the gyro says it turns
    ht::HeadMotion still = turning;
    still.still = true;
    CHECK(ht::drift_step(applied, target, raw, still, dt, law).first == 0.0);
    // the cap: 100 deg/s would be 5 deg/s of world turn, capped at 1.5 deg/s
    ht::HeadMotion fast;
    fast.yaw_dps = 100.0;
    CHECK(std::abs(ht::drift_step(applied, target, raw, fast, dt, law).first - 0.0015) < 1e-9);
    // the yaw deadband: an error of 0.5 deg is the relocaliser's noise, not chased
    applied = ht::RigidPose{start.p, qy(-46.5)};
    CHECK(ht::drift_step(applied, target, raw, turning, dt, law).first == 0.0);
    // the sign follows the error
    applied = ht::RigidPose{start.p, qy(-43.0)};
    CHECK(std::abs(ht::drift_step(applied, target, raw, turning, dt, law).first + 0.0015) < 1e-9);
}

TEST(drift_translation_is_applied_at_the_gain_of_the_head_speed) {
    const ht::RigidPose start{{0.79, 0.0, 0.15}, qy(-49.0)};
    const ht::RigidPose target{{0.89, 0.0, 0.15}, qy(-49.0)}; // 10 cm off in x
    const ht::RigidPose raw{{1.8, 1.6, 0.3}, qy(10.0)};
    const ht::DriftLaw law;
    const double dt = 0.001;
    ht::RigidPose applied = start;
    ht::HeadMotion walking;
    walking.speed = 0.5; // 0.10 x 0.5 = 5 cm/s = the cap
    auto r = ht::drift_step(applied, target, raw, walking, dt, law);
    CHECK(r.first == 0.0 && std::abs(r.second - 0.05 * dt) < 1e-12);
    CHECK(std::abs(applied.p[0] - start.p[0] - 0.05 * dt) < 1e-12 && applied.p[2] == start.p[2] && applied.p[1] == start.p[1]);
    walking.speed = 0.2; // 2 cm/s
    r = ht::drift_step(applied, target, raw, walking, dt, law);
    CHECK(std::abs(r.second - 0.02 * dt) < 1e-12);
    walking.speed = 0.05; // under the 0.10 m/s deadband
    CHECK(ht::drift_step(applied, target, raw, walking, dt, law).second == 0.0);
    walking.speed = 0.5;
    walking.still = true;
    CHECK(ht::drift_step(applied, target, raw, walking, dt, law).second == 0.0);
    // the position deadband: 3 cm of error is not chased
    applied = ht::RigidPose{{0.86, 0.0, 0.15}, qy(-49.0)};
    walking.still = false;
    CHECK(ht::drift_step(applied, target, raw, walking, dt, law).second == 0.0);
    // walking long enough closes the error to the deadband and stops there
    applied = start;
    double total = 0.0;
    for (int i = 0; i < 5000; i++) {
        total += ht::drift_step(applied, target, raw, walking, dt, law).second;
    }
    CHECK(std::abs(total - 0.05) < 1e-4 && std::abs(applied.p[0] - 0.84) < 1e-4); // to within one tick's step
}

// World end to end through the offset file: the first offset is placed at once, a `drift 1` offset is applied by the
// law (only while the head turns, about the head), PIBRIDGE_DRIFT_GLIDE unset.
TEST(world_applies_a_drift_offset_only_while_the_head_turns) {
    const std::string base = "/tmp/pibridge-headtrack-test-world-" + std::to_string(::getpid());
    const std::string offset = base + ".offset", ring = base + ".head";
    ::setenv("PIMAX_ANCHOR_FILE", offset.c_str(), 1);
    ::setenv("PIMAX_ANCHOR_HEAD_FILE", ring.c_str(), 1);
    ::unsetenv("PIBRIDGE_DRIFT_GLIDE");
    const auto write = [&](double yaw_deg, const ht::Vec3& p, bool drift, int mtime_s) {
        const ht::Quat q = qy(yaw_deg);
        std::ofstream f(offset);
        f.precision(12);
        f << "pimax-anchor-offset 1\npid " << ::getpid() << "\npose " << p[0] << " " << p[1] << " " << p[2] << " " << q[0]
          << " " << q[1] << " " << q[2] << " " << q[3] << "\n";
        if (drift) {
            f << "drift 1\n";
        }
        f.close();
        // the file is re-read by mtime: make each write's distinct (the kernel's stamps are coarse)
        std::filesystem::last_write_time(offset, std::filesystem::file_time_type(std::chrono::seconds(1'700'000'000 + mtime_s)));
    };
    {
        ht::World w;
        std::vector<std::string> log;
        w.set_log([&](std::string_view l) { log.emplace_back(l); });
        ht::HeadMotion rest;
        ht::RigidPose raw{{1.8, 1.6, 0.3}, qy(0.0)};
        std::int64_t now = 1'000'000'000;
        // the first offset of the session: placed at once
        write(-49.0, {0.79, 0.0, 0.15}, false, 1);
        ht::RigidPose out = w.update(now, raw, true, rest, now);
        CHECK(std::abs(deg(ht::yaw_of(out.q)) + 49.0) < 1e-6 && std::abs(out.p[0] - 0.79) < 1e-6);
        // a drift correction of +3 deg: nothing happens while the head rests
        write(-46.0, {0.79, 0.0, 0.15}, true, 2);
        now += 1'000'000'000;
        for (int i = 0; i < 500; i++) {
            now += 1'000'000;
            out = w.update(now, raw, true, rest, now);
        }
        CHECK(std::abs(deg(ht::yaw_of(out.q)) + 49.0) < 1e-6);
        // the head turns at 30 deg/s: the world turns at 1.5 deg/s about the head
        ht::HeadMotion turning;
        turning.yaw_dps = 30.0;
        turning.dps = 30.0;
        double head_yaw = 0.0;
        ht::Vec3 head_world = ht::compose(out, raw).p;
        double prev_yaw = deg(ht::yaw_of(out.q));
        for (int i = 0; i < 1000; i++) {
            now += 1'000'000;
            head_yaw += 0.03;
            raw.q = qy(head_yaw);
            out = w.update(now, raw, true, turning, now);
            const double y = deg(ht::yaw_of(out.q));
            CHECK(std::abs((y - prev_yaw) - 0.0015) < 1e-9); // gain x the head's step
            prev_yaw = y;
            CHECK(dist(ht::compose(out, raw).p, head_world) < 1e-9); // the head stays where it is
        }
        CHECK(std::abs(deg(ht::yaw_of(out.q)) + 47.5) < 1e-6);
        // still again (the gyro hold): nothing, although 1.5 deg remain
        turning.still = true;
        for (int i = 0; i < 100; i++) {
            now += 1'000'000;
            out = w.update(now, raw, true, turning, now);
        }
        CHECK(std::abs(deg(ht::yaw_of(out.q)) + 47.5) < 1e-6);
        bool said = false;
        for (const auto& l : log) {
            said = said || l.find("drift step") != std::string::npos;
        }
        CHECK(said);
    }
    std::filesystem::remove(offset);
    std::filesystem::remove(ring);
}

PIBRIDGE_TEST_MAIN()
