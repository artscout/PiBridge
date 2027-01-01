// SPDX-License-Identifier: MIT
// How PiBridge's quad views layer (quadviews/) hands its composed eye images to the Vulkan capture layer
// (tools/record-layer) in the same process: with quad views the game itself only draws a low-resolution wide image and a
// small focus image per eye; the whole picture first exists in the composed images.
//
// The capture layer answers vkGetDeviceProcAddr(device, kRecordEyesProc); without the layer that returns null. Call it
// right after the vkQueueSubmit that writes the images, with the use of the queue, before the images go to the runtime.
// It never waits, and does nothing while no recording runs.
#pragma once

#include <vulkan/vulkan.h>

namespace pibridge::reclayer {

inline constexpr char kRecordEyesProc[] = "vkPiBridgeRecordEyes";

struct RecordEye {
    VkImage image; // one layer, one mip level used
    uint32_t width, height;
};

// eyes[0] = left, eyes[1] = right, same format; `layout` is the one the images are in, and are left in.
using PFN_RecordEyes = void(VKAPI_PTR*)(VkQueue queue, const RecordEye* eyes, VkFormat format, VkImageLayout layout);

} // namespace pibridge::reclayer
