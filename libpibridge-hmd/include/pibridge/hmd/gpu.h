// SPDX-License-Identifier: MIT
// The GPU vendor byte of the wake (work mode, `58 06 1a 05 01 GG 00`) and of the video start (`58 0d 1a 05 05 GG`).
// Pimax Play sends NVIDIA = 0 on an NVIDIA card; AMD = 1 comes from p3cExtended / the pimax-protocol library and was
// confirmed by a Crystal Super QLED on an RX 9070 XT (GitHub report, 2026-12): with 0 the panel stayed black, with 1
// the bridge logged "video set work mode 1", "use GPU cfg: AMD" and lit the panel (for about a second: that unit had
// never been activated in Pimax Play, act_s:0). Other vendors are unknown.
#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace pibridge::hmd {

struct Settings;

enum class Gpu : std::uint8_t { Nvidia = 0, Amd = 1 };

std::string_view gpu_name(Gpu g);
/// "nvidia" or "amd" (any case); nullopt for anything else, "auto" included.
std::optional<Gpu> gpu_from_name(std::string_view s);
/// The PNP vendor of an EDID is a Pimax one: PVR (Dream Air, Crystal Super micro-OLED) or VRT (Crystal Super QLED).
bool is_pimax_edid(std::string_view edid);
/// From the DRM cards under `drm_root`: the vendor of the card a Pimax is connected to; else NVIDIA when any card is
/// NVIDIA (a laptop's dGPU beside an AMD iGPU), else AMD when any card is AMD; else nullopt.
std::optional<Gpu> detect_gpu(const std::filesystem::path& drm_root = "/sys/class/drm");
/// The vendor to announce: $PIBRIDGE_GPU (nvidia|amd), else the settings' gpu= (nvidia|amd), else detect_gpu(), else
/// NVIDIA (what Pimax Play sends on the machines we captured). `why` gets the source in plain words when not null.
Gpu resolve_gpu(const Settings& settings, std::string* why = nullptr);

} // namespace pibridge::hmd
