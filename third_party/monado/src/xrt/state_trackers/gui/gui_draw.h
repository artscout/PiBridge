// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Helpers for drawing common Monado types.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#pragma once

#include "xrt/xrt_defines.h"


#ifdef __cplusplus
extern "C" {
#endif

struct m_ff_vec3_f32;


/*!
 * Axis-aligned 2D rectangle in window pixels.
 *
 * @ingroup gui
 */
struct gui_draw_rect
{
	float min_x;
	float min_y;
	float max_x;
	float max_y;
};


/*!
 * Draggable vec3, editable.
 *
 * @ingroup gui
 */
void
gui_draw_vec3_f32(const char *name, struct xrt_vec3 *v);

/*!
 * Draggable vec3, editable, with a reset button before it.
 *
 * @ingroup gui
 */
void
gui_draw_vec3_f32_reset(const char *name, struct xrt_vec3 *v, const struct xrt_vec3 *reset);

/*!
 * Draggable quaternion, editable, kept a valid unit rotation.
 *
 * @ingroup gui
 */
void
gui_draw_quat(const char *name, struct xrt_quat *q);

/*!
 * Draggable quaternion, editable, kept a valid unit rotation, with a reset
 * button before it.
 *
 * @ingroup gui
 */
void
gui_draw_quat_reset(const char *name, struct xrt_quat *q, const struct xrt_quat *reset);

/*!
 * Draggable position and orientation, editable.
 *
 * @ingroup gui
 */
void
gui_draw_pose(const char *name, struct xrt_pose *pose);

/*!
 * Draggable position and orientation, editable, with reset buttons before them.
 *
 * @ingroup gui
 */
void
gui_draw_pose_reset(const char *name, struct xrt_pose *pose, const struct xrt_pose *reset);

/*!
 * Colour picker with the name as a label after it.
 *
 * @ingroup gui
 */
void
gui_draw_colour_rgb_f32(const char *name, struct xrt_colour_rgb_f32 *c);

/*!
 * Colour picker with the name as a label after it.
 *
 * @ingroup gui
 */
void
gui_draw_colour_rgb_u8(const char *name, struct xrt_colour_rgb_u8 *c);

/*!
 * Read only nanoseconds, shown both as milliseconds and nanoseconds.
 *
 * @ingroup gui
 */
void
gui_draw_ro_i64_ns(const char *name, int64_t *ns);

/*!
 * Read only latest value of the filter fifo, with a toggle that controls
 * plotting of all values relative to now.
 *
 * @param graphed Toggled by the GUI, the plot is shown if true.
 * @ingroup gui
 */
void
gui_draw_ff_vec3_f32(const char *name, struct m_ff_vec3_f32 *ff, bool *graphed);

/*!
 * Scale percentage slider, -/+ preset buttons and rotate 180 checkbox for an
 * image preview. The widget IDs are fixed, push an ID when drawing more than one
 * in the same window.
 *
 * @param scale      Percentage scale, the slider goes from 20 to 300.
 * @param rotate_180 Toggled by the rotate 180 degrees checkbox.
 * @ingroup gui
 */
void
gui_draw_image_controls(float *scale, bool *rotate_180);

/*!
 * Computes the extra width and height added around the inner content rectangle
 * by @ref gui_draw_background_tile (left/right padding, title bar and bottom
 * padding). Depends on the current ImGui font size.
 *
 * @param      has_title   If the tile is drawn with a title.
 * @param[out] out_extra_w Optional total horizontal overhead (may be NULL).
 * @param[out] out_extra_h Optional total vertical overhead (may be NULL).
 * @ingroup gui
 */
void
gui_draw_background_tile_margins(bool has_title, float *out_extra_w, float *out_extra_h);

/*!
 * Draws a padded dark tile with a title on the background draw list and returns
 * the inner content rectangle, suitable for @ref gui_ogl_draw_background_rect
 * or @ref gui_var_views_sink_to_background_rect.
 *
 * @param title Optional title drawn at the top of the tile (may be NULL, in
 *              which case no title bar height is reserved).
 * @param min_x Left edge of the outer tile in window pixels.
 * @param min_y Top edge of the outer tile in window pixels.
 * @param max_x Right edge of the outer tile in window pixels.
 * @param max_y Bottom edge of the outer tile in window pixels.
 * @return Inner content rectangle inside the tile's padding and title bar, empty
 *         and nothing drawn if the tile is too small to hold any content.
 * @ingroup gui
 */
struct gui_draw_rect
gui_draw_background_tile(const char *title, float min_x, float min_y, float max_x, float max_y);


#ifdef __cplusplus
}
#endif
