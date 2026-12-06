// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Draws variables tracked by @ref util/u_var.h.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#include "util/u_var.h"
#include "util/u_misc.h"

#include "gui_draw.h"
#include "gui_draw_var.h"
#include "gui_imgui.h"
#include "gui_var_views.h"
#include "gui_var_render.h"

#include <assert.h>


/*
 *
 * Helpers.
 *
 */

static void
on_gui_header(const char *name, struct gui_var_render_state *s)
{
	assert(s->vis_i == 0 && "Do not mix GUI_HEADER with GUI_HEADER_BEGIN/END");
	s->vis_stack[s->vis_i] = igCollapsingHeader_BoolPtr(name, NULL, 0);
}

static void
on_gui_header_begin(const char *name, struct gui_var_render_state *s)
{
	bool is_open = igCollapsingHeader_BoolPtr(name, NULL, 0);
	s->vis_stack[s->vis_i] = is_open;
	if (is_open) {
		igIndent(8.0f);
	}
}

static void
on_gui_header_end(void)
{
	igDummy((ImVec2){0, 8.0f});
	igUnindent(8.0f);
}

static void
on_sink_debug(const char *name, void *ptr, struct gui_var_render_state *s)
{
	if (s->views == NULL) {
		return;
	}

	gui_var_views_render_sink(s->views, name, (struct u_sink_debug *)ptr, s->p, !s->inhibit_sink_headers);
}

static void
on_native_images_debug(const char *name, void *ptr, struct gui_var_render_state *s)
{
	if (s->views == NULL) {
		return;
	}

	struct u_native_images_debug *unid = (struct u_native_images_debug *)ptr;

	gui_var_views_render_native_images(s->views, name, unid, s->p, !s->inhibit_sink_headers);
}

static void
reset_state(struct gui_var_render_state *s)
{
	s->vis_i = 0;
	s->vis_stack[0] = true;
}


/*
 *
 * 'Exported' functions.
 *
 */

void
gui_var_render_state_init(struct gui_var_render_state *s, struct gui_program *p, struct gui_var_views *views)
{
	U_ZERO(s);
	s->p = p;
	s->views = views;
	reset_state(s);
}

void
gui_var_render_elem(struct gui_var_render_state *s, struct u_var_info *info)
{
	const char *name = info->name;
	void *ptr = info->ptr;
	enum u_var_kind kind = info->kind;

	bool visible = s->vis_stack[s->vis_i];

	// Handle the visibility stack.
	switch (kind) {
	case U_VAR_KIND_GUI_HEADER_BEGIN: // Increment stack and copy the current visible stack.
		assert(s->vis_i + 1 < GUI_VAR_RENDER_MAX_HEADER_NESTING);
		s->vis_i++;
		s->vis_stack[s->vis_i] = visible;
		break;
	case U_VAR_KIND_GUI_HEADER_END: // Decrement the stack.
		s->vis_i--;
		break;
	case U_VAR_KIND_GUI_HEADER: // Always visible.
		on_gui_header(name, s);
		return; // Not doing anything more.
	default: break;
	}

	// Check balanced GUI_HEADER_BEGIN/END pairs
	assert(s->vis_i >= 0 && s->vis_i < GUI_VAR_RENDER_MAX_HEADER_NESTING);

	if (!visible) {
		return;
	}

	const float drag_speed = 0.2f;
	ImGuiInputTextFlags i_flags = ImGuiInputTextFlags_None;
	ImGuiInputTextFlags ro_i_flags = ImGuiInputTextFlags_ReadOnly;

	switch (kind) {
	case U_VAR_KIND_BOOL: igCheckbox(name, (bool *)ptr); break;
	case U_VAR_KIND_RGB_F32: gui_draw_colour_rgb_f32(name, (struct xrt_colour_rgb_f32 *)ptr); break;
	case U_VAR_KIND_RGB_U8: gui_draw_colour_rgb_u8(name, (struct xrt_colour_rgb_u8 *)ptr); break;
	case U_VAR_KIND_U8:
		igDragScalar(name, ImGuiDataType_U8, ptr, drag_speed, NULL, NULL, NULL, ImGuiSliderFlags_None);
		break;
	case U_VAR_KIND_U16:
		igDragScalar(name, ImGuiDataType_U16, ptr, drag_speed, NULL, NULL, NULL, ImGuiSliderFlags_None);
		break;
	case U_VAR_KIND_U16_ARR: gui_draw_var_u16_arr(name, (struct u_var_u16_arr *)ptr); break;
	case U_VAR_KIND_U32:
		igDragScalar(name, ImGuiDataType_U32, ptr, drag_speed, NULL, NULL, NULL, ImGuiSliderFlags_None);
		break;
	case U_VAR_KIND_U64:
		igDragScalar(name, ImGuiDataType_U64, ptr, drag_speed, NULL, NULL, NULL, ImGuiSliderFlags_None);
		break;
	case U_VAR_KIND_I32: igInputInt(name, (int *)ptr, 1, 10, i_flags); break;
	case U_VAR_KIND_I64: igInputScalar(name, ImGuiDataType_S64, ptr, NULL, NULL, NULL, i_flags); break;
	case U_VAR_KIND_VEC3_I32: igInputInt3(name, (int *)ptr, i_flags); break;
	case U_VAR_KIND_F32: igInputFloat(name, (float *)ptr, 1, 10, "%+f", i_flags); break;
	case U_VAR_KIND_F64: igInputDouble(name, (double *)ptr, 0.1, 1, "%+f", i_flags); break;
	case U_VAR_KIND_F32_ARR: gui_draw_var_f32_arr(name, (struct u_var_f32_arr *)ptr); break;
	case U_VAR_KIND_TIMING: gui_draw_var_timing(name, (struct u_var_timing *)ptr); break;
	case U_VAR_KIND_VEC3_F32: igInputFloat3(name, (float *)ptr, "%+f", i_flags); break;
	case U_VAR_KIND_VEC3_F32_RESET: gui_draw_var_vec3_f32_reset(name, (struct u_var_vec3_f32_reset *)ptr); break;
	case U_VAR_KIND_POSE: gui_draw_pose(name, (struct xrt_pose *)ptr); break;
	case U_VAR_KIND_POSE_RESET: gui_draw_var_pose_reset(name, (struct u_var_pose_reset *)ptr); break;
	case U_VAR_KIND_LOG_LEVEL: gui_draw_var_log_level(name, (enum u_logging_level *)ptr); break;
	case U_VAR_KIND_RO_TEXT: igText("%s: '%s'", name, (char *)ptr); break;
	case U_VAR_KIND_RO_RAW_TEXT: igText("%s", (char *)ptr); break;
	case U_VAR_KIND_RO_U8: igInputScalar(name, ImGuiDataType_U8, ptr, NULL, NULL, NULL, ro_i_flags); break;
	case U_VAR_KIND_RO_I16: igInputScalar(name, ImGuiDataType_S16, ptr, NULL, NULL, NULL, ro_i_flags); break;
	case U_VAR_KIND_RO_I32: igInputScalar(name, ImGuiDataType_S32, ptr, NULL, NULL, NULL, ro_i_flags); break;
	case U_VAR_KIND_RO_U16: igInputScalar(name, ImGuiDataType_U16, ptr, NULL, NULL, NULL, ro_i_flags); break;
	case U_VAR_KIND_RO_U32: igInputScalar(name, ImGuiDataType_U32, ptr, NULL, NULL, NULL, ro_i_flags); break;
	case U_VAR_KIND_RO_F32: igInputScalar(name, ImGuiDataType_Float, ptr, NULL, NULL, "%+f", ro_i_flags); break;
	case U_VAR_KIND_RO_I64: igInputScalar(name, ImGuiDataType_S64, ptr, NULL, NULL, NULL, ro_i_flags); break;
	case U_VAR_KIND_RO_U64: igInputScalar(name, ImGuiDataType_U64, ptr, NULL, NULL, NULL, ro_i_flags); break;
	case U_VAR_KIND_RO_F64: igInputScalar(name, ImGuiDataType_Double, ptr, NULL, NULL, "%+f", ro_i_flags); break;
	case U_VAR_KIND_RO_I64_NS: gui_draw_ro_i64_ns(name, (int64_t *)ptr); break;
	case U_VAR_KIND_RO_VEC2_F32: igInputFloat2(name, (float *)ptr, "%+f", ro_i_flags); break;
	case U_VAR_KIND_RO_VEC3_I32: igInputInt3(name, (int *)ptr, ro_i_flags); break;
	case U_VAR_KIND_RO_VEC3_F32: igInputFloat3(name, (float *)ptr, "%+f", ro_i_flags); break;
	case U_VAR_KIND_RO_VEC3_F64:
		igInputScalarN(name, ImGuiDataType_Double, (double *)ptr, 3, NULL, NULL, "%+f", ro_i_flags);
		break;
	case U_VAR_KIND_RO_QUAT_F32: igInputFloat4(name, (float *)ptr, "%+f", ro_i_flags); break;
	case U_VAR_KIND_RO_FF_VEC3_F32:
		gui_draw_ff_vec3_f32(name, (struct m_ff_vec3_f32 *)ptr, &info->gui.graphed);
		break;
	case U_VAR_KIND_GUI_HEADER: assert(false && "Should be handled before this"); break;
	case U_VAR_KIND_GUI_HEADER_BEGIN: on_gui_header_begin(name, s); break;
	case U_VAR_KIND_GUI_HEADER_END: on_gui_header_end(); break;
	case U_VAR_KIND_GUI_SAMELINE: igSameLine(0.0, 4.0f); break;
	case U_VAR_KIND_SINK_DEBUG: on_sink_debug(name, ptr, s); break;
	case U_VAR_KIND_NATIVE_IMAGES_DEBUG: on_native_images_debug(name, ptr, s); break;
	case U_VAR_KIND_DRAGGABLE_F32: gui_draw_var_draggable_f32(name, (struct u_var_draggable_f32 *)ptr); break;
	case U_VAR_KIND_BUTTON: gui_draw_var_button(name, (struct u_var_button *)ptr); break;
	case U_VAR_KIND_COMBO: gui_draw_var_combo(name, (struct u_var_combo *)ptr); break;
	case U_VAR_KIND_DRAGGABLE_U8: gui_draw_var_draggable_u8(name, (struct u_var_draggable_u8 *)ptr); break;
	case U_VAR_KIND_DRAGGABLE_U16: gui_draw_var_draggable_u16(name, (struct u_var_draggable_u16 *)ptr); break;
	case U_VAR_KIND_HISTOGRAM_F32: gui_draw_var_histogram_f32(name, (struct u_var_histogram_f32 *)ptr); break;
	case U_VAR_KIND_CURVE: gui_draw_var_curve(name, (struct u_var_curve *)ptr); break;
	case U_VAR_KIND_CURVES: gui_draw_var_curves(name, (struct u_var_curves *)ptr); break;
	default: igLabelText(name, "Unknown tag '%i'", kind); break;
	}
}

void
gui_var_render_root_begin(struct gui_var_render_state *s, struct u_var_root_info *info, bool *p_open)
{
	reset_state(s);

	igBegin(info->name, p_open, 0);
}

void
gui_var_render_root_end(struct gui_var_render_state *s, struct u_var_root_info *info)
{
	assert(s->vis_i == 0 && "Unbalanced GUI_HEADER_BEGIN/END pairs");

	// Technically not needed, but for extra safety.
	reset_state(s);

	igEnd();
}

void
gui_var_render_all_roots(struct gui_var_render_state *s)
{
	u_var_visit(gui_var_render_on_root_enter, gui_var_render_on_root_exit, gui_var_render_on_elem, s);
}


/*
 *
 * Visitor functions.
 *
 */

void
gui_var_render_on_root_enter(struct u_var_root_info *info, void *priv)
{
	gui_var_render_root_begin((struct gui_var_render_state *)priv, info, NULL);
}

void
gui_var_render_on_elem(struct u_var_info *info, void *priv)
{
	gui_var_render_elem((struct gui_var_render_state *)priv, info);
}

void
gui_var_render_on_root_exit(struct u_var_root_info *info, void *priv)
{
	gui_var_render_root_end((struct gui_var_render_state *)priv, info);
}
