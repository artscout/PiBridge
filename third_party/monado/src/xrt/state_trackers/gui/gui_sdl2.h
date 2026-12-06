// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  SDL2 window, OpenGL context and ImGui loop for a @ref gui_program.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#pragma once

#include "xrt/xrt_compiler.h"

#include <SDL2/SDL.h>


#ifdef __cplusplus
extern "C" {
#endif

struct gui_program;


/*!
 * Configuration for @ref gui_sdl2_init.
 *
 * Zero-initialised fields use defaults (1920x1080, OpenGL 4.5).
 *
 * @ingroup gui
 */
struct gui_sdl2_config
{
	//! Window title.
	const char *window_title;

	//! Window width in pixels, 0 uses 1920.
	int width;

	//! Window height in pixels, 0 uses 1080.
	int height;

	//! OpenGL major version, 0 uses 4.5.
	int gl_major;

	//! OpenGL minor version, used when @ref gui_sdl2_config::gl_major is non-zero.
	int gl_minor;

	/*!
	 * Call @c SDL_Init in @ref gui_sdl2_init. Set to false if the caller
	 * already initialised SDL (for example on another thread).
	 */
	bool init_sdl;

	/*!
	 * Call @c SDL_Quit in @ref gui_sdl2_close, only done if @ref
	 * gui_sdl2_config::init_sdl is also set. Set to false when hosted
	 * inside a process that may also run SDL client applications.
	 */
	bool quit_sdl;
};

/*!
 * Optional callbacks invoked by @ref gui_sdl2_loop.
 *
 * @ingroup gui
 */
struct gui_sdl2_callbacks
{
	//! Called for each polled SDL event after ImGui has processed it.
	void (*on_event)(struct gui_program *p, const SDL_Event *event, void *userdata);

	//! Called once per frame after swapping the window buffer.
	void (*on_frame_end)(struct gui_program *p, void *userdata);

	//! Passed to callbacks.
	void *userdata;
};

/*!
 * SDL2 window and OpenGL context hosting a @ref gui_program.
 *
 * Zero-initialise before calling @ref gui_sdl2_init.
 *
 * @ingroup gui
 */
struct gui_sdl2
{
	//! The window, NULL if not created.
	SDL_Window *win;

	//! OpenGL context of the window, NULL if not created.
	SDL_GLContext ctx;

	//! SDL was initialised by @ref gui_sdl2_init and should be quit on close.
	bool quit_sdl;

	//! Path to "imgui.ini", ImGui keeps a pointer to it.
	char layout_file[1024];
};


/*!
 * Optionally initialises SDL2, creates the SDL2 window and OpenGL context,
 * loads OpenGL functions, and queries the display content scale into @p
 * p->scale.display.
 *
 * Call this before creating scenes so that @p p->scale.display is already
 * populated when scenes are initialised. On failure, call @ref gui_sdl2_close
 * to clean up any partially created resources.
 *
 * @return 0 on success, negative value on failure.
 * @public @memberof gui_sdl2
 */
int
gui_sdl2_init(struct gui_sdl2 *s, struct gui_program *p, const struct gui_sdl2_config *cfg);

/*!
 * Initialises Dear ImGui and ImPlot, registers the "GUI Control" u_var root,
 * runs the event/render/swap loop until @p p->stopped is true, and shuts down
 * ImGui and ImPlot.
 *
 * @param s   Initialised SDL2 host.
 * @param p   GUI program whose scenes are rendered.
 * @param cbs Optional callbacks, may be NULL.
 * @public @memberof gui_sdl2
 */
void
gui_sdl2_loop(struct gui_sdl2 *s, struct gui_program *p, const struct gui_sdl2_callbacks *cbs);

/*!
 * Destroys the OpenGL context and SDL2 window, and calls @c SDL_Quit if
 * @ref gui_sdl2_config::quit_sdl was set. Safe to call after a failed
 * @ref gui_sdl2_init.
 *
 * @public @memberof gui_sdl2
 */
void
gui_sdl2_close(struct gui_sdl2 *s);


#ifdef __cplusplus
}
#endif
