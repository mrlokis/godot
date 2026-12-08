/**************************************************************************/
/*  box3d_space_3d.h                                                      */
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

#pragma once

#include "box3d_area_3d.h"
#include "box3d_body_3d.h"

#include "core/templates/local_vector.h"

class Box3DPhysicsDirectSpaceState3D;
class Box3DPhysicsServer3D;

class Box3DSpace3D {
public:
	RID rid;
	Box3DPhysicsServer3D *server = nullptr;

	b3WorldId world = { 0, 0 };
	Box3DArea3D *default_area = nullptr;

	LocalVector<Box3DCollisionObject3D *> objects;
	Box3DPhysicsDirectSpaceState3D *direct_space_state = nullptr;

	bool active = false;
	bool stepping = false;
	real_t last_step = 1.0 / 60.0;

	// Godot space parameters. Box3D only maps a subset of them.
	real_t contact_recycle_radius = 0.01;
	real_t contact_max_separation = 0.05;
	real_t contact_max_allowed_penetration = 0.01;
	real_t contact_bias = 0.2;
	real_t body_linear_velocity_sleep_threshold = 0.1;
	real_t body_angular_velocity_sleep_threshold = Math::deg_to_rad(8.0);
	real_t body_time_to_sleep = 0.5;
	int solver_iterations = 16;

	int debug_contacts_max = 0;
	Vector<Vector3> debug_contacts;

	explicit Box3DSpace3D(Box3DPhysicsServer3D *p_server);
	~Box3DSpace3D();

	b3WorldId get_world() const { return world; }
	Box3DPhysicsDirectSpaceState3D *get_direct_state();
	Vector3 get_gravity() const;

	void add_object(Box3DCollisionObject3D *p_object);
	void remove_object(Box3DCollisionObject3D *p_object);

	void step(real_t p_step);
	void call_queries();

	void set_param(PS3DE::SpaceParameter p_param, real_t p_value);
	real_t get_param(PS3DE::SpaceParameter p_param) const;

	int get_body_count() const;
	int get_area_count() const;
	int get_active_body_count() const;
	int get_contact_count() const;
	int get_island_count() const;

	void collect_debug_contacts();

	static bool custom_filter_callback(b3ShapeId p_shape_a, b3ShapeId p_shape_b, void *p_context);

private:
	void _process_sensor_events();
};
