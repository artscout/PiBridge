// SPDX-License-Identifier: MIT
#include "pibridge/hmd/gpu.h"

#include "pibridge/hmd/settings.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <system_error>
#include <vector>

namespace pibridge::hmd {

namespace fs = std::filesystem;

namespace {

std::string slurp(const fs::path& p) {
    std::ifstream f(p, std::ios::binary);
    return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}

std::string lower_trim(std::string_view s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) {
        s.remove_prefix(1);
    }
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) {
        s.remove_suffix(1);
    }
    std::string out(s);
    std::ranges::transform(out, out.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

std::optional<Gpu> of_pci_vendor(std::string_view v) {
    const std::string s = lower_trim(v);
    if (s == "0x10de") {
        return Gpu::Nvidia;
    }
    if (s == "0x1002") {
        return Gpu::Amd;
    }
    return std::nullopt;
}

} // namespace

std::string_view gpu_name(Gpu g) { return g == Gpu::Amd ? "AMD" : "NVIDIA"; }

std::optional<Gpu> gpu_from_name(std::string_view s) {
    const std::string l = lower_trim(s);
    if (l == "nvidia") {
        return Gpu::Nvidia;
    }
    if (l == "amd") {
        return Gpu::Amd;
    }
    return std::nullopt;
}

bool is_pimax_edid(std::string_view e) {
    if (e.size() < 10) {
        return false;
    }
    const auto b8 = static_cast<unsigned char>(e[8]), b9 = static_cast<unsigned char>(e[9]);
    return (b8 == 0x42 && b9 == 0xd2) || (b8 == 0x5a && b9 == 0x54); // PVR, VRT
}

std::optional<Gpu> detect_gpu(const fs::path& drm_root) {
    std::error_code ec;
    bool any_nvidia = false, any_amd = false;
    std::optional<Gpu> headset;
    std::vector<fs::path> entries;
    for (const auto& de : fs::directory_iterator(drm_root, ec)) {
        entries.push_back(de.path());
    }
    std::ranges::sort(entries);
    for (const auto& p : entries) {
        const std::string name = p.filename().string();
        if (!name.starts_with("card")) {
            continue;
        }
        const auto dash = name.find('-');
        const std::string card = name.substr(0, dash);
        const auto vendor = of_pci_vendor(slurp(drm_root / card / "device" / "vendor"));
        if (dash == std::string::npos) {
            any_nvidia = any_nvidia || vendor == Gpu::Nvidia;
            any_amd = any_amd || vendor == Gpu::Amd;
            continue;
        }
        if (!headset && vendor && lower_trim(slurp(p / "status")) == "connected" && is_pimax_edid(slurp(p / "edid"))) {
            headset = vendor;
        }
    }
    if (headset) {
        return headset;
    }
    if (any_nvidia) {
        return Gpu::Nvidia;
    }
    if (any_amd) {
        return Gpu::Amd;
    }
    return std::nullopt;
}

Gpu resolve_gpu(const Settings& settings, std::string* why) {
    const auto say = [&](std::string s) {
        if (why != nullptr) {
            *why = std::move(s);
        }
    };
    if (const char* e = std::getenv("PIBRIDGE_GPU"); e != nullptr && *e != '\0') {
        if (const auto g = gpu_from_name(e)) {
            say("PIBRIDGE_GPU=" + std::string(e));
            return *g;
        }
    }
    if (const auto g = gpu_from_name(settings.gpu)) {
        say("gpu=" + settings.gpu + " in the settings");
        return *g;
    }
    if (const auto g = detect_gpu()) {
        say("detected from the DRM cards");
        return *g;
    }
    say("no NVIDIA or AMD card found, NVIDIA assumed");
    return Gpu::Nvidia;
}

} // namespace pibridge::hmd
