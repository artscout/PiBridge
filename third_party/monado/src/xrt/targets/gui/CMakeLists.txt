# Copyright 2019-2021, Collabora, Ltd.
# Copyright 2026, NVIDIA CORPORATION.
# SPDX-License-Identifier: BSL-1.0

######
# Create a small SDL2 based GUI for Monado.

add_executable(gui gui_sdl2_main.c)

set_target_properties(gui PROPERTIES OUTPUT_NAME monado-gui PREFIX "")
add_sanitizers(gui)

target_link_libraries(gui PRIVATE aux_util st_gui st_gui_sdl2 target_instance_no_comp)
if(WIN32)
	target_link_libraries(gui PRIVATE SDL2::SDL2main)
endif()

install(TARGETS gui RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
