// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Helpers for drawing the @ref util/u_var.h types.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#include "util/u_var.h"

#include "gui_draw.h"
#include "gui_draw_var.h"
#include "gui_imgui.h"

#include <assert.h>
#include <float.h>
#include <stdio.h>
#include <string.h>


/*
 *
 * Plot helpers.
 *
 */

static void *
plot_curve_point(void *ptr, int i, ImPlotPoint *point)
{
	struct u_var_curve *c = (struct u_var_curve *)ptr;
	struct u_var_curve_point p = c->getter(c->data, i);
	*point = (ImPlotPoint){p.x, p.y};
	return NULL;
}

static float
plot_f32_array_value(void *ptr, int i)
{
	float *arr = ptr;
	return arr[i];
}


/*
 *
 * 'Exported' functions.
 *
 */

void
gui_draw_var_f32_arr(const char *name, struct u_var_f32_arr *f32_arr)
{
	int index = *f32_arr->index_ptr;
	int length = f32_arr->length;
	float *arr = (float *)f32_arr->data;

	ImVec2 region = igGetContentRegionAvail();
	ImVec2 graph_size = {region.x, 200};

	float stats_min = FLT_MAX;
	float stats_max = FLT_MAX;

	igPlotLines_FnFloatPtr(   //
	    name,                 //
	    plot_f32_array_value, //
	    arr,                  //
	    length,               //
	    index,                //
	    NULL,                 //
	    stats_min,            //
	    stats_max,            //
	    graph_size);          //
}

void
gui_draw_var_u16_arr(const char *name, struct u_var_u16_arr *u16_arr)
{
	igDragScalarN(              //
	    name,                   //
	    ImGuiDataType_U16,      //
	    u16_arr->data,          //
	    u16_arr->length,        //
	    0.2,                    //
	    NULL,                   //
	    NULL,                   //
	    NULL,                   //
	    ImGuiSliderFlags_None); //
}

void
gui_draw_var_timing(const char *name, struct u_var_timing *timing)
{
	const struct u_var_f32_arr *f32_arr = &timing->values;
	const int index = *f32_arr->index_ptr;
	const int length = f32_arr->length;
	float *arr = (float *)f32_arr->data;
	if (arr == NULL || length == 0) {
		return;
	}

	ImVec2 region = igGetContentRegionAvail();
	ImVec2 graph_size = {region.x, 200};

	float stats_max = 0;

	for (int f = 0; f < length; f++) {
		if (arr[f] > stats_max)
			stats_max = arr[f];
	}

	igPlotTimings(                       //
	    name,                            //
	    plot_f32_array_value,            //
	    arr,                             //
	    length,                          //
	    index,                           //
	    NULL,                            //
	    0,                               //
	    stats_max,                       //
	    graph_size,                      //
	    timing->reference_timing,        //
	    timing->center_reference_timing, //
	    timing->range,                   //
	    timing->unit,                    //
	    timing->dynamic_rescale);        //
}

void
gui_draw_var_button(const char *name, struct u_var_button *btn)
{
	ImVec2 dims = {btn->width, btn->height};
	const char *label = strlen(btn->label) == 0 ? name : btn->label;
	bool disabled = btn->disabled;

	if (disabled) {
		igPushStyleVar_Float(ImGuiStyleVar_Alpha, 0.6f);
		igPushItemFlag(ImGuiItemFlags_Disabled, true);
	}

	if (igButton(label, dims) && btn->cb) {
		btn->cb(btn->ptr);
	}

	if (disabled) {
		igPopItemFlag();
		igPopStyleVar(1);
	}

	// Checking for downed.
	if (disabled) {
		btn->downed = false;
	} else {
		btn->downed = igIsItemHovered(ImGuiHoveredFlags_RectOnly) && igIsMouseDown_Nil(ImGuiMouseButton_Left) &&
		              igIsItemActive();
	}
}

void
gui_draw_var_combo(const char *name, struct u_var_combo *combo)
{
	igCombo_Str(name, combo->value, combo->options, combo->count);
}

void
gui_draw_var_histogram_f32(const char *name, struct u_var_histogram_f32 *h)
{
	ImVec2 zero = {h->width, h->height};
	igPlotHistogram_FloatPtr(name, h->values, h->count, 0, NULL, FLT_MAX, FLT_MAX, zero, sizeof(float));
}

void
gui_draw_var_curve(const char *name, struct u_var_curve *c)
{
	ImVec2 region = igGetContentRegionAvail();
	ImVec2 size = {region.x, 256};

	bool shown = ImPlot_BeginPlot(name, size, 0);
	if (!shown) {
		return;
	}

	ImPlot_SetupAxis(ImAxis_X1, c->xlabel, 0);
	ImPlot_SetupAxis(ImAxis_Y1, c->ylabel, 0);

	ImPlot_PlotLineG(c->label, plot_curve_point, c, c->count, 0);
	ImPlot_EndPlot();
}

void
gui_draw_var_curves(const char *name, struct u_var_curves *cs)
{
	ImVec2 region = igGetContentRegionAvail();
	ImVec2 size = {region.x, 256};

	bool shown = ImPlot_BeginPlot(name, size, 0);
	if (!shown) {
		return;
	}

	ImPlot_SetupAxis(ImAxis_X1, cs->xlabel, 0);
	ImPlot_SetupAxis(ImAxis_Y1, cs->ylabel, 0);

	for (int i = 0; i < cs->curve_count; i++) {
		struct u_var_curve *c = &cs->curves[i];
		ImPlot_PlotLineG(c->label, plot_curve_point, c, c->count, 0);
	}
	ImPlot_EndPlot();
}

void
gui_draw_var_draggable_f32(const char *name, struct u_var_draggable_f32 *d)
{
	igDragFloat(name, &d->val, d->step, d->min, d->max, "%+f", ImGuiSliderFlags_None);
}

void
gui_draw_var_draggable_u8(const char *name, struct u_var_draggable_u8 *d)
{
	igDragScalar(name, ImGuiDataType_U8, d->val, d->step, &d->min, &d->max, NULL, ImGuiSliderFlags_None);
}

void
gui_draw_var_draggable_u16(const char *name, struct u_var_draggable_u16 *d)
{
	igDragScalar(name, ImGuiDataType_U16, d->val, d->step, &d->min, &d->max, NULL, ImGuiSliderFlags_None);
}

void
gui_draw_var_log_level(const char *name, enum u_logging_level *level)
{
	igCombo_Str(name, (int *)level, "Trace\0Debug\0Info\0Warn\0Error\0\0", 5);
}

void
gui_draw_var_vec3_f32_reset(const char *name, struct u_var_vec3_f32_reset *r)
{
	assert(r->vec != NULL && "u_var_vec3_f32_reset not initialised");

	char tmp[512];
	snprintf(tmp, sizeof(tmp), "%s.reset", name);

	if (igArrowButton(tmp, ImGuiDir_Left)) {
		*r->vec = r->reset;
	}

	igSameLine(0, 3);
	igInputFloat3(name, (float *)r->vec, "%+f", ImGuiInputTextFlags_None);
}

void
gui_draw_var_pose_reset(const char *name, struct u_var_pose_reset *r)
{
	assert(r->pose != NULL && "u_var_pose_reset not initialised");

	gui_draw_pose_reset(name, r->pose, &r->reset);
}
