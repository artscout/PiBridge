// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Helpers for drawing common Monado types.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#include "os/os_time.h"

#include "util/u_misc.h"

#include "math/m_api.h"
#include "math/m_filter_fifo.h"

#include "gui_draw.h"
#include "gui_imgui.h"

#include <inttypes.h>
#include <stdio.h>


/*
 *
 * Structs and defines.
 *
 */

//! Shared flags for color gui elements.
#define COLOR_FLAGS (ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_NoLabel | ImGuiColorEditFlags_PickerHueWheel)

//! Padding and label margins for @ref gui_draw_background_tile.
#define GUI_TILE_PAD 4.0f
#define GUI_TILE_LABEL_MARGIN_X 4.0f
#define GUI_TILE_LABEL_MARGIN_Y 3.0f
#define GUI_TILE_LABEL_MARGIN_BOTTOM 3.0f
#define GUI_TILE_BG_COLOUR 0xff202020
#define GUI_TILE_TEXT_COLOUR 0xffffffff

/*!
 * State for plotting @ref m_ff_vec3_f32, assumes it's relative to now.
 */
struct plot_state
{
	//! The filter fifo we are plotting.
	struct m_ff_vec3_f32 *ff;

	//! When now is, all entries are made relative to this.
	uint64_t now;
};


/*
 *
 * Helpers.
 *
 */

static void
conv_rgb_f32_to_u8(struct xrt_colour_rgb_f32 *from, struct xrt_colour_rgb_u8 *to)
{
	to->r = (uint8_t)(from->r * 255.0f);
	to->g = (uint8_t)(from->g * 255.0f);
	to->b = (uint8_t)(from->b * 255.0f);
}

static void
conv_rgb_u8_to_f32(struct xrt_colour_rgb_u8 *from, struct xrt_colour_rgb_f32 *to)
{
	to->r = from->r / 255.0f;
	to->g = from->g / 255.0f;
	to->b = from->b / 255.0f;
}

#define PLOT_HELPER(elm)                                                                                               \
	static void *plot_vec3_f32_##elm(void *ptr, int index, ImPlotPoint *point)                                     \
	{                                                                                                              \
		struct plot_state *state = (struct plot_state *)ptr;                                                   \
		struct xrt_vec3 value;                                                                                 \
		uint64_t timestamp;                                                                                    \
		m_ff_vec3_f32_get(state->ff, index, &value, &timestamp);                                               \
		*point = (ImPlotPoint){time_ns_to_s(state->now - timestamp), value.elm};                               \
		return NULL;                                                                                           \
	}

PLOT_HELPER(x)
PLOT_HELPER(y)
PLOT_HELPER(z)

//! Height of the tile above its content.
static float
tile_top(bool has_title)
{
	if (!has_title) {
		return GUI_TILE_PAD;
	}

	return igGetFontSize() + GUI_TILE_PAD + GUI_TILE_LABEL_MARGIN_Y + GUI_TILE_LABEL_MARGIN_BOTTOM;
}


/*
 *
 * 'Exported' functions.
 *
 */

void
gui_draw_vec3_f32(const char *name, struct xrt_vec3 *v)
{
	float min = -256.0f;
	float max = 256.0f;

	igDragFloat3(name, (float *)v, 0.005f, min, max, "%+f", ImGuiSliderFlags_None);
}

void
gui_draw_vec3_f32_reset(const char *name, struct xrt_vec3 *v, const struct xrt_vec3 *reset)
{
	char tmp[512];
	snprintf(tmp, sizeof(tmp), "%s.reset", name);

	if (igArrowButton(tmp, ImGuiDir_Left)) {
		*v = *reset;
	}

	igSameLine(0, 3);
	gui_draw_vec3_f32(name, v);
}

void
gui_draw_quat(const char *name, struct xrt_quat *q)
{
	float min = -1.0f;
	float max = 1.0f;

	igDragFloat4(name, (float *)q, 0.005f, min, max, "%+f", ImGuiSliderFlags_None);

	// Avoid invalid
	if (q->x == 0.0f && q->y == 0.0f && q->z == 0.0f && q->w == 0.0f) {
		q->w = 1.0f;
	}

	// And make sure it's a unit rotation.
	math_quat_normalize(q);
}

void
gui_draw_quat_reset(const char *name, struct xrt_quat *q, const struct xrt_quat *reset)
{
	char tmp[512];
	snprintf(tmp, sizeof(tmp), "%s.reset", name);

	if (igArrowButton(tmp, ImGuiDir_Left)) {
		*q = *reset;
	}

	igSameLine(0, 3);
	gui_draw_quat(name, q);
}

void
gui_draw_pose(const char *name, struct xrt_pose *pose)
{
	char text[512];
	snprintf(text, sizeof(text), "%s.position", name);
	gui_draw_vec3_f32(text, &pose->position);
	snprintf(text, sizeof(text), "%s.orientation", name);
	gui_draw_quat(text, &pose->orientation);
}

void
gui_draw_pose_reset(const char *name, struct xrt_pose *pose, const struct xrt_pose *reset)
{
	char text[512];
	snprintf(text, sizeof(text), "%s.position", name);
	gui_draw_vec3_f32_reset(text, &pose->position, &reset->position);
	snprintf(text, sizeof(text), "%s.orientation", name);
	gui_draw_quat_reset(text, &pose->orientation, &reset->orientation);
}

void
gui_draw_colour_rgb_f32(const char *name, struct xrt_colour_rgb_f32 *c)
{
	igColorEdit3(name, (float *)c, COLOR_FLAGS);
	igSameLine(0.0f, 4.0f);
	igText("%s", name);
}

void
gui_draw_colour_rgb_u8(const char *name, struct xrt_colour_rgb_u8 *c)
{
	struct xrt_colour_rgb_f32 tmp;
	conv_rgb_u8_to_f32(c, &tmp);
	igColorEdit3(name, (float *)&tmp, COLOR_FLAGS);
	igSameLine(0.0f, 4.0f);
	igText("%s", name);
	conv_rgb_f32_to_u8(&tmp, c);
}

void
gui_draw_ro_i64_ns(const char *name, int64_t *ns)
{
	const ImGuiInputTextFlags ro_i_flags = ImGuiInputTextFlags_ReadOnly;

	// Display in a more readable format.
	double time = time_ns_to_ms_f(*ns);

	igBeginGroup();
	igPushID_Str(name);
	igPushMultiItemsWidths(2, igCalcItemWidth());

	igPushID_Int(0);
	igInputScalar("", ImGuiDataType_Double, &time, NULL, NULL, "%+.3f ms", ro_i_flags);
	igPopItemWidth();
	igPopID();

	igSameLine(0, 4.0f);

	igPushID_Int(1);
	igInputScalar(name, ImGuiDataType_U64, ns, NULL, NULL, "%" PRIu64 " ns", ro_i_flags);
	igPopItemWidth();
	igPopID();

	igPopID();
	igEndGroup();
}

void
gui_draw_ff_vec3_f32(const char *name, struct m_ff_vec3_f32 *ff, bool *graphed)
{
	char tmp[512];
	struct xrt_vec3 value = {0};
	uint64_t timestamp;

	m_ff_vec3_f32_get(ff, 0, &value, &timestamp);
	float value_arr[3] = {value.x, value.y, value.z};

	snprintf(tmp, sizeof(tmp), "%s.toggle", name);
	igToggleButton(tmp, graphed);
	igSameLine(0, 0);
	igInputFloat3(name, value_arr, "%+f", ImGuiInputTextFlags_ReadOnly);

	if (!*graphed) {
		return;
	}


	/*
	 * Showing the plot
	 */

	struct plot_state state = {ff, os_monotonic_get_ns()};

	ImVec2 region = igGetContentRegionAvail();
	ImVec2 size = {region.x, 256};
	bool shown = ImPlot_BeginPlot(name, size, 0);
	if (!shown) {
		return;
	}

	ImPlot_SetupAxis(ImAxis_X1, "time", 0);
	ImPlot_SetupAxis(ImAxis_Y1, "value", 0);

	size_t num = m_ff_vec3_f32_get_num(ff);
	ImPlot_PlotLineG("z", plot_vec3_f32_z, &state, num, 0); // ZXY order to match RGB colors with default color map
	ImPlot_PlotLineG("x", plot_vec3_f32_x, &state, num, 0);
	ImPlot_PlotLineG("y", plot_vec3_f32_y, &state, num, 0);

	ImPlot_EndPlot();
}

void
gui_draw_image_controls(float *scale, bool *rotate_180)
{
	igSliderFloat("", scale, 20.0f, 300.0f, "Scale %f%%", ImGuiSliderFlags_None);

	const ImVec2 button_dims = {0, 0};

	igSameLine(0.0f, 4.0f);
	bool minus = igButton("-", button_dims);

	igSameLine(0.0f, 4.0f);
	bool plus = igButton("+", button_dims);

	static const float scales[] = {
	    25.0f, 50.0f, 100.0f, 200.0f, 300.0f,
	};

	if (plus) {
		for (uint32_t i = 0; i < ARRAY_SIZE(scales); i++) {
			if (*scale >= scales[i]) {
				continue;
			}
			*scale = scales[i];
			break;
		}
	} else if (minus) {
		// Initial length always greater than 0 so safe.
		for (uint32_t i = ARRAY_SIZE(scales); i-- > 0;) {
			if (*scale <= scales[i]) {
				continue;
			}
			*scale = scales[i];
			break;
		}
	}

	igSameLine(0, 30);

	igCheckbox("Rotate 180 degrees", rotate_180);
}

void
gui_draw_background_tile_margins(bool has_title, float *out_extra_w, float *out_extra_h)
{
	if (out_extra_w != NULL) {
		*out_extra_w = GUI_TILE_PAD * 2.0f;
	}
	if (out_extra_h != NULL) {
		*out_extra_h = tile_top(has_title) + GUI_TILE_PAD;
	}
}

struct gui_draw_rect
gui_draw_background_tile(const char *title, float min_x, float min_y, float max_x, float max_y)
{
	const float pad = GUI_TILE_PAD;
	const float half_pad = pad / 2.0f;

	struct gui_draw_rect content = {
	    .min_x = min_x + pad,
	    .min_y = min_y + tile_top(title != NULL),
	    .max_x = max_x - pad,
	    .max_y = max_y - pad,
	};

	// Too small to hold any content, draw nothing.
	if (content.max_x <= content.min_x || content.max_y <= content.min_y) {
		return (struct gui_draw_rect){content.min_x, content.min_y, content.min_x, content.min_y};
	}

	ImDrawList *dl = igGetBackgroundDrawList(igGetMainViewport());

	ImDrawList_AddRectFilled(dl, (ImVec2){min_x + half_pad, min_y + half_pad},
	                         (ImVec2){max_x - half_pad, max_y - half_pad}, GUI_TILE_BG_COLOUR, 0.0f, 0);

	if (title != NULL) {
		// Long titles must not spill into the neighbouring tiles.
		ImVec4 clip = {min_x + pad, min_y + pad, max_x - pad, content.min_y};

		// The default font is a pixel font, any size other than the native one makes it blurry.
		ImDrawList_AddText_FontPtr(
		    dl, igGetFont(), igGetFontSize(),
		    (ImVec2){min_x + pad + GUI_TILE_LABEL_MARGIN_X, min_y + pad + GUI_TILE_LABEL_MARGIN_Y},
		    GUI_TILE_TEXT_COLOUR, title, NULL, 0.0f, &clip);
	}

	return content;
}
