/**************************************************************************/
/*  box3d_globals.cpp                                                     */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#include "box3d_globals.h"

#include "box3d/box3d.h"

#include "core/config/project_settings.h"
#include "core/error/error_macros.h"

#include <cstdio>

namespace {
int _box3d_assert_fcn(const char *p_condition, const char *p_file_name, int p_line_number) {
	// Returning non-zero would break into the debugger. The engine treats engine-side
	// assertions as fatal, but a physics library assertion should not take the whole editor
	// down, so report it and continue.
	fprintf(stderr, "[Box3D] Assertion failed (returning as error): %s at %s:%d\n", p_condition, p_file_name, p_line_number);
	return 0;
}

void _box3d_log_fcn(const char *p_message) {
	printf("[Box3D] %s\n", p_message);
}
} //namespace

void box3d_physics_initialize() {
	b3SetAssertFcn(_box3d_assert_fcn);
	b3SetLogFcn(_box3d_log_fcn);

	GLOBAL_DEF(PropertyInfo(Variant::INT, "physics/box3d_physics_3d/simulation/sub_step_count", PROPERTY_HINT_RANGE, U"1,16,or_greater"), 4);
	GLOBAL_DEF(PropertyInfo(Variant::INT, "physics/box3d_physics_3d/simulation/worker_threads", PROPERTY_HINT_RANGE, U"0,64,or_greater"), 0);
	GLOBAL_DEF(PropertyInfo(Variant::INT, "physics/box3d_physics_3d/motion_queries/recovery_iterations", PROPERTY_HINT_RANGE, U"1,8,or_greater"), 4);
	GLOBAL_DEF(PropertyInfo(Variant::FLOAT, "physics/box3d_physics_3d/motion_queries/recovery_amount", PROPERTY_HINT_RANGE, U"0,1,0.01"), 0.4f);
}

int Box3DPhysicsSettings::get_sub_step_count() {
	return MAX(1, (int)GLOBAL_GET("physics/box3d_physics_3d/simulation/sub_step_count"));
}

int Box3DPhysicsSettings::get_worker_threads() {
	return MAX(0, (int)GLOBAL_GET("physics/box3d_physics_3d/simulation/worker_threads"));
}

int Box3DPhysicsSettings::get_recovery_iterations() {
	return MAX(1, (int)GLOBAL_GET("physics/box3d_physics_3d/motion_queries/recovery_iterations"));
}

float Box3DPhysicsSettings::get_recovery_amount() {
	return CLAMP((float)GLOBAL_GET("physics/box3d_physics_3d/motion_queries/recovery_amount"), 0.0f, 1.0f);
}
