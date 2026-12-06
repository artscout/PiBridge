// Copyright 2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  GUI scale handling for the gui program.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#include "math/m_api.h"

#include "gui_common.h"
#include "gui_imgui.h"

#include <math.h>
#include <stdio.h>


/*
 *
 * Helpers.
 *
 */

static float
or_one(float value)
{
	return value > 0.0f ? value : 1.0f;
}


/*
 *
 * 'Exported' functions.
 *
 */

void
gui_program_set_scale_mode(struct gui_program *p, enum gui_scale_mode mode, float fixed)
{
	p->scale.mode = mode;
	p->scale.fixed = fixed;
}

float
gui_program_get_scale(struct gui_program *p)
{
	switch (p->scale.mode) {
	case GUI_SCALE_MODE_DISPLAY: return or_one(p->scale.display);
	case GUI_SCALE_MODE_DISPLAY_WHOLE: return MAX(roundf(or_one(p->scale.display)), 1.0f);
	case GUI_SCALE_MODE_FIXED: return or_one(p->scale.fixed);
	default: return 1.0f;
	}
}

void
gui_program_apply_scale(struct gui_program *p)
{
	float scale = gui_program_get_scale(p);
	if (scale == p->scale.applied) {
		return;
	}

	// Scaling is not reversible, so start over from the default style.
	ImGuiStyle *style = igGetStyle();
	ImGuiStyle *def = ImGuiStyle_ImGuiStyle();
	*style = *def;
	ImGuiStyle_destroy(def);

	igStyleColorsDark(style);
	ImGuiStyle_ScaleAllSizes(style, scale);
	style->FontScaleMain = scale;

	p->scale.applied = scale;
}

void
gui_program_render_scale_controls(struct gui_program *p, struct gui_scale_controls *gsc)
{
	int mode = (int)p->scale.mode;
	if (igCombo_Str("GUI scale", &mode, "Display scale\0Display scale, whole steps\0Fixed\0\0", 3)) {
		p->scale.mode = (enum gui_scale_mode)mode;
	}

	if (p->scale.mode != GUI_SCALE_MODE_FIXED) {
		gsc->dragging = false;
		return;
	}

	static const float scales[] = {
	    0.5f, 0.75f, 1.0f, 1.25f, 1.5f, 1.75f, 2.0f, 2.5f, 3.0f, 4.0f,
	};

	float fixed = or_one(p->scale.fixed);
	int index = 0;
	float best = fabsf(fixed - scales[0]);
	for (int i = 1; i < (int)ARRAY_SIZE(scales); i++) {
		float diff = fabsf(fixed - scales[i]);
		if (diff < best) {
			best = diff;
			index = i;
		}
	}

	if (gsc->dragging) {
		index = CLAMP(gsc->pending_index, 0, (int)ARRAY_SIZE(scales) - 1);
	}

	// Double-escape '%' since igSliderInt passes the label through printf.
	char label[16];
	snprintf(label, sizeof(label), "%d%%%%", (int)roundf(scales[index] * 100.0f));

	igSliderInt("Fixed GUI scale", &index, 0, (int)ARRAY_SIZE(scales) - 1, label, ImGuiSliderFlags_NoInput);

	if (igIsItemActive()) {
		gsc->dragging = true;
		gsc->pending_index = index;
	}

	if (igIsItemDeactivated()) {
		gsc->dragging = false;
		p->scale.fixed = scales[index];
	}
}
