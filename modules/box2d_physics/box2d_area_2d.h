/**************************************************************************/
/*  box2d_area_2d.h                                                       */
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

#include "box2d_collision_object_2d.h"

#include "core/variant/callable.h"

class Box2DArea2D : public Box2DCollisionObject2D {
public:
	struct MonitorEvent {
		int status = 0;
		RID other;
		ObjectID other_instance;
		int other_shape = 0;
		int self_shape = 0;
		bool area_event = false;
	};

	Box2DArea2D();
	virtual ~Box2DArea2D();

	PS2DE::AreaSpaceOverrideMode gravity_override_mode = PS2DE::AREA_SPACE_OVERRIDE_DISABLED;
	real_t gravity = 980.0;
	Vector2 gravity_vector = Vector2(0, 1);
	bool gravity_is_point = false;
	real_t gravity_point_unit_distance = 1.0;
	PS2DE::AreaSpaceOverrideMode linear_damp_override_mode = PS2DE::AREA_SPACE_OVERRIDE_DISABLED;
	real_t linear_damp = 0.0;
	PS2DE::AreaSpaceOverrideMode angular_damp_override_mode = PS2DE::AREA_SPACE_OVERRIDE_DISABLED;
	real_t angular_damp = 0.0;
	int priority = 0;
	bool monitorable = true;

	Callable body_monitor_callback;
	Callable area_monitor_callback;

	LocalVector<MonitorEvent> pending_events;

	void set_param(PS2DE::AreaParameter p_param, const Variant &p_value);
	Variant get_param(PS2DE::AreaParameter p_param) const;

	void set_monitor_callback(const Callable &p_callback);
	void set_area_monitor_callback(const Callable &p_callback);
	bool is_monitoring_bodies() const { return body_monitor_callback.is_valid(); }
	bool is_monitoring_areas() const { return area_monitor_callback.is_valid(); }

	void on_shape_entered(Box2DCollisionObject2D *p_visitor, int p_visitor_shape, int p_area_shape);
	void on_shape_exited(Box2DCollisionObject2D *p_visitor, int p_visitor_shape, int p_area_shape);

	void call_queries();

	virtual b2BodyType get_body_type() const override { return b2_staticBody; }
	virtual bool is_sensor() const override { return true; }
	virtual b2SurfaceMaterial get_surface_material() const override;

	Vector2 get_gravity() const { return gravity_vector * gravity; }
};
