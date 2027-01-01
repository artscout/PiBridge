// SPDX-License-Identifier: MIT
// pibridge::hmd gpu.h: the GPU vendor byte of the wake and the video start, and where it comes from.
#include "common.h"
#include "pibridge_test.h"

#include "pibridge/hmd/gpu.h"
#include "pibridge/hmd/proto.h"
#include "pibridge/hmd/settings.h"

#include <cstdlib>
#include <fstream>
#include <string>

using namespace pibridge::hmd;
namespace fs = std::filesystem;
using testutil::hex;

static std::string hexn(const Report& r, std::size_t n) { return hex(std::span(r.data(), n)); }

namespace {

std::string edid(std::uint8_t v0, std::uint8_t v1) {
    std::string e(128, '\0');
    const unsigned char hdr[] = {0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0};
    for (int i = 0; i < 8; i++) {
        e[i] = static_cast<char>(hdr[i]);
    }
    e[8] = static_cast<char>(v0);
    e[9] = static_cast<char>(v1);
    return e;
}

void card(const fs::path& drm, const std::string& name, const std::string& vendor) {
    fs::create_directories(drm / name / "device");
    std::ofstream(drm / name / "device" / "vendor") << vendor << "\n";
}

void connector(const fs::path& drm, const std::string& name, const std::string& e, const std::string& status) {
    fs::create_directories(drm / name);
    std::ofstream(drm / name / "edid", std::ios::binary) << e;
    std::ofstream(drm / name / "status") << status << "\n";
}

} // namespace

TEST(bytes_per_vendor) {
    CHECK(hexn(wake(), 7) == "58 06 1a 05 01 00 00");
    CHECK(hexn(wake(Gpu::Amd), 7) == "58 06 1a 05 01 01 00");
    CHECK(hexn(video_prepare_commands(72, Gpu::Amd)[3], 7) == "58 0d 1a 05 05 01 00");
    CHECK(hexn(video_prepare_commands(72)[3], 7) == "58 0d 1a 05 05 00 00");
}

TEST(names) {
    CHECK(gpu_from_name("AMD") == Gpu::Amd);
    CHECK(gpu_from_name(" nvidia\n") == Gpu::Nvidia);
    CHECK(!gpu_from_name("auto"));
    CHECK(!gpu_from_name("intel"));
    CHECK(gpu_name(Gpu::Amd) == "AMD");
    CHECK(is_pimax_edid(edid(0x42, 0xd2)));  // PVR
    CHECK(is_pimax_edid(edid(0x5a, 0x54)));  // VRT, the Crystal Super QLED
    CHECK(!is_pimax_edid(edid(0x10, 0xac))); // DEL
    CHECK(!is_pimax_edid("short"));
}

TEST(detect_from_drm_cards) {
    const auto drm = testutil::tmpdir("gpu");
    CHECK(!detect_gpu(drm / "missing"));
    // an AMD desktop card beside an Intel iGPU
    card(drm, "card0", "0x8086");
    card(drm, "card1", "0x1002");
    connector(drm, "card1-DP-1", edid(0x10, 0xac), "connected");
    CHECK(detect_gpu(drm) == Gpu::Amd);
    // an NVIDIA card too: NVIDIA wins while no Pimax is connected
    card(drm, "card2", "0x10de");
    CHECK(detect_gpu(drm) == Gpu::Nvidia);
    // a disconnected Pimax connector changes nothing; a connected one picks its own card
    connector(drm, "card1-DP-2", edid(0x5a, 0x54), "disconnected");
    CHECK(detect_gpu(drm) == Gpu::Nvidia);
    std::ofstream(drm / "card1-DP-2" / "status") << "connected\n";
    CHECK(detect_gpu(drm) == Gpu::Amd);
    fs::remove_all(drm);
}

TEST(resolve_order) {
    ::setenv("PIBRIDGE_GPU", "amd", 1);
    std::string why;
    CHECK(resolve_gpu(Settings::parse("gpu=nvidia"), &why) == Gpu::Amd);
    CHECK(why == "PIBRIDGE_GPU=amd");
    ::setenv("PIBRIDGE_GPU", "nvidia", 1);
    CHECK(resolve_gpu(Settings::parse("gpu=amd")) == Gpu::Nvidia);
    ::unsetenv("PIBRIDGE_GPU");
    CHECK(resolve_gpu(Settings::parse("gpu=amd"), &why) == Gpu::Amd);
    CHECK(why == "gpu=amd in the settings");
    const Settings bad = Settings::parse("gpu=intel");
    CHECK(bad.gpu == "auto" && bad.warnings.size() == 1);
}

PIBRIDGE_TEST_MAIN()
