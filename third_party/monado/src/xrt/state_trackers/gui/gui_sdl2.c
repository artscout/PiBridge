// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  SDL2 window, OpenGL context and ImGui loop for a @ref gui_program.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#include "math/m_api.h"

#include "util/u_var.h"
#include "util/u_file.h"
#include "util/u_logging.h"
#include "util/u_trace_marker.h"

#include "ogl/ogl_api.h"

#include "gui_common.h"
#include "gui_imgui.h"
#include "gui_sdl2.h"

#include <assert.h>
#include <stdio.h>


/*
 *
 * Structs and defines.
 *
 */

/*!
 * Internal state exposed via the "GUI Control" u_var root.
 */
struct gui_imgui
{
	bool show_imgui_demo;
	bool show_implot_demo;
	struct xrt_colour_rgb_f32 clear;
};


/*
 *
 * Helpers.
 *
 */

static void
loop_events(struct gui_sdl2 *s, struct gui_program *p, const struct gui_sdl2_callbacks *cbs)
{
	XRT_TRACE_MARKER();

	SDL_Event event;

	while (SDL_PollEvent(&event)) {
		ImGui_ImplSDL2_ProcessEvent(&event);

		if (cbs != NULL && cbs->on_event != NULL) {
			cbs->on_event(p, &event, cbs->userdata);
		}

		if (event.type == SDL_QUIT) {
			p->stopped = true;
		}

		if (event.type == SDL_WINDOWEVENT && event.window.event == SDL_WINDOWEVENT_CLOSE &&
		    event.window.windowID == SDL_GetWindowID(s->win)) {
			p->stopped = true;
		}
	}
}

static void
loop_new_frame(struct gui_program *p)
{
	XRT_TRACE_MARKER();

	// Scenes may have changed the scale.
	gui_program_apply_scale(p);

	// Start the Dear ImGui frame
	ImGui_ImplOpenGL3_NewFrame();
	ImGui_ImplSDL2_NewFrame();

	// Start new frame.
	igNewFrame();
}

static void
loop_show_scene(struct gui_program *p, struct gui_imgui *gui)
{
	XRT_TRACE_MARKER();

	// Render the scene into it.
	gui_scene_manager_render(p);

	// Handle this here.
	if (gui->show_imgui_demo) {
		igShowDemoWindow(&gui->show_imgui_demo);
	}

	// Handle this here.
	if (gui->show_implot_demo) {
		ImPlot_ShowDemoWindow(&gui->show_implot_demo);
	}
}

static void
loop_render(struct gui_imgui *gui, ImGuiIO *io)
{
	XRT_TRACE_MARKER();

	// Build the DrawData (EndFrame).
	igRender();

	// Clear the background.
	glViewport(0, 0, (int)io->DisplaySize.x, (int)io->DisplaySize.y);
	glClearColor(gui->clear.r, gui->clear.g, gui->clear.b, 1.0f);
	glClear(GL_COLOR_BUFFER_BIT);

	ImGui_ImplOpenGL3_RenderDrawData(igGetDrawData());
}


/*
 *
 * 'Exported' functions.
 *
 */

int
gui_sdl2_init(struct gui_sdl2 *s, struct gui_program *p, const struct gui_sdl2_config *cfg)
{
	XRT_TRACE_MARKER();

	if (cfg->init_sdl) {
		if (SDL_Init(SDL_INIT_EVERYTHING) < 0) {
			U_LOG_E("Failed to init SDL2: %s", SDL_GetError());
			return -1;
		}
		s->quit_sdl = cfg->quit_sdl;
	}

	const char *title = cfg->window_title != NULL ? cfg->window_title : "";
	int x = SDL_WINDOWPOS_UNDEFINED;
	int y = SDL_WINDOWPOS_UNDEFINED;
	int w = cfg->width > 0 ? cfg->width : 1920;
	int h = cfg->height > 0 ? cfg->height : 1080;

	int gl_major = cfg->gl_major > 0 ? cfg->gl_major : 4;
	int gl_minor = cfg->gl_major > 0 ? cfg->gl_minor : 5;

	SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, gl_major);
	SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, gl_minor);
	SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
	SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
	SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
	SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
	SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG);

	int window_flags = 0;
	window_flags |= SDL_WINDOW_SHOWN;
	window_flags |= SDL_WINDOW_OPENGL;
	window_flags |= SDL_WINDOW_RESIZABLE;
	window_flags |= SDL_WINDOW_ALLOW_HIGHDPI;
#if 0
	window_flags |= SDL_WINDOW_MAXIMIZED;
#endif

	s->win = SDL_CreateWindow(title, x, y, w, h, window_flags);
	if (s->win == NULL) {
		U_LOG_E("Failed to create window: %s", SDL_GetError());
		return -1;
	}

	s->ctx = SDL_GL_CreateContext(s->win);
	if (s->ctx == NULL) {
		U_LOG_E("Failed to create GL context: %s", SDL_GetError());
		return -1;
	}

	SDL_GL_MakeCurrent(s->win, s->ctx);
	SDL_GL_SetSwapInterval(1); // Enable vsync

	// Setup OpenGL bindings.
	bool err = gladLoadGL((GLADloadfunc)SDL_GL_GetProcAddress) == 0;
	if (err) {
		U_LOG_E("Failed to load GL functions!");
		return -1;
	}

	// Compute the display content scale from the drawable to window size ratio, the scene picks how it's used.
	p->scale.display = 1.0f;
	int win_w = 0;
	int draw_w = 0;
	SDL_GetWindowSize(s->win, &win_w, NULL);
	SDL_GL_GetDrawableSize(s->win, &draw_w, NULL);
	if (win_w > 0) {
		p->scale.display = CLAMP((float)draw_w / (float)win_w, 1.0f, 3.0f); // up to 300%
	}

	return 0;
}

void
gui_sdl2_loop(struct gui_sdl2 *s, struct gui_program *p, const struct gui_sdl2_callbacks *cbs)
{
	assert(s->win != NULL && s->ctx != NULL);

	// Need to call this before any other Imgui call.
	igCreateContext(NULL);

	/*
	 * Unlikely to matter (only if the loop is run again with the same
	 * program), but the new context has the default style.
	 */
	p->scale.applied = 0.0f;

	// Local state
	ImGuiIO *io = igGetIO_Nil();

	// Make window layout file "imgui.ini" live in config dir
	XRT_MAYBE_UNUSED int res = u_file_get_path_in_config_dir("imgui.ini", s->layout_file, sizeof(s->layout_file));
	assert(res > 0);
	io->IniFilename = s->layout_file;

	// Ensure imgui.ini file exists in config dir
	FILE *imgui_ini = u_file_open_file_in_config_dir("imgui.ini", "a");
	if (imgui_ini != NULL) {
		fclose(imgui_ini);
	}

	// Setup Platform/Renderer bindings
	ImGui_ImplSDL2_InitForOpenGL(s->win, s->ctx);
	ImGui_ImplOpenGL3_Init(NULL);

	// Setup the plot context.
	ImPlotContext *plot_ctx = ImPlot_CreateContext();
	ImPlot_SetCurrentContext(plot_ctx);

	// Main loop
	struct gui_imgui gui = {0};
	gui.clear.r = 0.45f;
	gui.clear.g = 0.55f;
	gui.clear.b = 0.60f;
	u_var_add_root(&gui, "GUI Control", false);
	u_var_add_rgb_f32(&gui, &gui.clear, "Clear Colour");
	u_var_add_bool(&gui, &gui.show_imgui_demo, "Imgui Demo Window");
	u_var_add_bool(&gui, &gui.show_implot_demo, "Implot Demo Window");
	u_var_add_bool(&gui, &p->stopped, "Exit");

	while (!p->stopped) {
		// All this counts as work.
		XRT_TRACE_IDENT(frame);

		loop_events(s, p, cbs);

		loop_new_frame(p);

		loop_show_scene(p, &gui);

		loop_render(&gui, io);

		XRT_TRACE_BEGIN(swap);
		SDL_GL_SwapWindow(s->win);
		XRT_TRACE_END(swap);

		if (cbs != NULL && cbs->on_frame_end != NULL) {
			cbs->on_frame_end(p, cbs->userdata);
		}
	}

	// Cleanup
	u_var_remove_root(&gui);
	ImPlot_DestroyContext(plot_ctx);
	ImGui_ImplOpenGL3_Shutdown();
	ImGui_ImplSDL2_Shutdown();
	igDestroyContext(NULL);
}

void
gui_sdl2_close(struct gui_sdl2 *s)
{
	XRT_TRACE_MARKER();

	if (s->ctx != NULL) {
		SDL_GL_DeleteContext(s->ctx);
		s->ctx = NULL;
	}

	if (s->win != NULL) {
		SDL_DestroyWindow(s->win);
		s->win = NULL;
	}

	if (s->quit_sdl) {
		SDL_Quit();
		s->quit_sdl = false;
	}
}
