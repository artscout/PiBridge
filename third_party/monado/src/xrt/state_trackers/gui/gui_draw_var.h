// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Helpers for drawing the @ref util/u_var.h types.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#pragma once

#include "xrt/xrt_compiler.h"

#include "util/u_logging.h"


#ifdef __cplusplus
extern "C" {
#endif

struct u_var_f32_arr;
struct u_var_u16_arr;
struct u_var_timing;
struct u_var_button;
struct u_var_combo;
struct u_var_histogram_f32;
struct u_var_curve;
struct u_var_curves;
struct u_var_draggable_f32;
struct u_var_draggable_u8;
struct u_var_draggable_u16;
struct u_var_vec3_f32_reset;
struct u_var_pose_reset;


/*!
 * @addtogroup gui
 * @{
 */

void
gui_draw_var_f32_arr(const char *name, struct u_var_f32_arr *f32_arr);

void
gui_draw_var_u16_arr(const char *name, struct u_var_u16_arr *u16_arr);

void
gui_draw_var_timing(const char *name, struct u_var_timing *timing);

void
gui_draw_var_button(const char *name, struct u_var_button *btn);

void
gui_draw_var_combo(const char *name, struct u_var_combo *combo);

void
gui_draw_var_histogram_f32(const char *name, struct u_var_histogram_f32 *h);

void
gui_draw_var_curve(const char *name, struct u_var_curve *c);

void
gui_draw_var_curves(const char *name, struct u_var_curves *cs);

void
gui_draw_var_draggable_f32(const char *name, struct u_var_draggable_f32 *d);

void
gui_draw_var_draggable_u8(const char *name, struct u_var_draggable_u8 *d);

void
gui_draw_var_draggable_u16(const char *name, struct u_var_draggable_u16 *d);

void
gui_draw_var_log_level(const char *name, enum u_logging_level *level);

/*!
 * Typed vec3 input matching @ref U_VAR_KIND_VEC3_F32 with a reset arrow button
 * before it. Asserts that @p r has been initialised.
 */
void
gui_draw_var_vec3_f32_reset(const char *name, struct u_var_vec3_f32_reset *r);

/*!
 * Editable pose with reset buttons before its position and orientation.
 * Asserts that @p r has been initialised.
 */
void
gui_draw_var_pose_reset(const char *name, struct u_var_pose_reset *r);

/*!
 * @}
 */


#ifdef __cplusplus
}
#endif
