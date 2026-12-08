/**************************************************************************/
/*  box3d_area_3d.cpp                                                     */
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

#include "box3d_area_3d.h"

#include "core/error/error_macros.h"

Box3DArea3D::Box3DArea3D() {
	type = TYPE_AREA;
	collision_layer = 1;
	collision_mask = 1;
}

Box3DArea3D::~Box3DArea3D() = default;

b3SurfaceMaterial Box3DArea3D::get_surface_material() const {
	return b3DefaultSurfaceMaterial();
}

void Box3DArea3D::set_param(PS3DE::AreaParameter p_param, const Variant &p_value) {
	switch (p_param) {
		case PS3DE::AREA_PARAM_GRAVITY_OVERRIDE_MODE:
			gravity_override_mode = (PS3DE::AreaSpaceOverrideMode)(int)p_value;
			break;
		case PS3DE::AREA_PARAM_GRAVITY:
			gravity = p_value;
			break;
		case PS3DE::AREA_PARAM_GRAVITY_VECTOR:
			gravity_vector = p_value;
			break;
		case PS3DE::AREA_PARAM_GRAVITY_IS_POINT:
			gravity_is_point = p_value;
			break;
		case PS3DE::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE:
			gravity_point_unit_distance = p_value;
			break;
		case PS3DE::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE:
			linear_damp_override_mode = (PS3DE::AreaSpaceOverrideMode)(int)p_value;
			break;
		case PS3DE::AREA_PARAM_LINEAR_DAMP:
			linear_damp = p_value;
			break;
		case PS3DE::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE:
			angular_damp_override_mode = (PS3DE::AreaSpaceOverrideMode)(int)p_value;
			break;
		case PS3DE::AREA_PARAM_ANGULAR_DAMP:
			angular_damp = p_value;
			break;
		case PS3DE::AREA_PARAM_PRIORITY:
			priority = (int)p_value;
			break;
		case PS3DE::AREA_PARAM_WIND_FORCE_MAGNITUDE:
			wind_force_magnitude = p_value;
			break;
		case PS3DE::AREA_PARAM_WIND_SOURCE:
			wind_source = p_value;
			break;
		case PS3DE::AREA_PARAM_WIND_DIRECTION:
			wind_direction = p_value;
			break;
		case PS3DE::AREA_PARAM_WIND_ATTENUATION_FACTOR:
			wind_attenuation_factor = p_value;
			break;
		default:
			ERR_FAIL_MSG(vformat("Box3D physics: unhandled area parameter '%d'.", (int)p_param));
	}
}

Variant Box3DArea3D::get_param(PS3DE::AreaParameter p_param) const {
	switch (p_param) {
		case PS3DE::AREA_PARAM_GRAVITY_OVERRIDE_MODE:
			return (int)gravity_override_mode;
		case PS3DE::AREA_PARAM_GRAVITY:
			return gravity;
		case PS3DE::AREA_PARAM_GRAVITY_VECTOR:
			return gravity_vector;
		case PS3DE::AREA_PARAM_GRAVITY_IS_POINT:
			return gravity_is_point;
		case PS3DE::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE:
			return gravity_point_unit_distance;
		case PS3DE::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE:
			return (int)linear_damp_override_mode;
		case PS3DE::AREA_PARAM_LINEAR_DAMP:
			return linear_damp;
		case PS3DE::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE:
			return (int)angular_damp_override_mode;
		case PS3DE::AREA_PARAM_ANGULAR_DAMP:
			return angular_damp;
		case PS3DE::AREA_PARAM_PRIORITY:
			return priority;
		case PS3DE::AREA_PARAM_WIND_FORCE_MAGNITUDE:
			return wind_force_magnitude;
		case PS3DE::AREA_PARAM_WIND_SOURCE:
			return wind_source;
		case PS3DE::AREA_PARAM_WIND_DIRECTION:
			return wind_direction;
		case PS3DE::AREA_PARAM_WIND_ATTENUATION_FACTOR:
			return wind_attenuation_factor;
		default:
			ERR_FAIL_V_MSG(Variant(), vformat("Box3D physics: unhandled area parameter '%d'.", (int)p_param));
	}
}

void Box3DArea3D::set_monitor_callback(const Callable &p_callback) {
	body_monitor_callback = p_callback;
}

void Box3DArea3D::set_area_monitor_callback(const Callable &p_callback) {
	area_monitor_callback = p_callback;
}

void Box3DArea3D::on_shape_entered(Box3DCollisionObject3D *p_visitor, int p_visitor_shape, int p_area_shape) {
	ERR_FAIL_NULL(p_visitor);

	if (p_visitor->is_body()) {
		if (!is_monitoring_bodies() || (collision_mask & p_visitor->collision_layer) == 0) {
			return;
		}
	} else {
		Box3DArea3D *other_area = static_cast<Box3DArea3D *>(p_visitor);
		if (!is_monitoring_areas() || !other_area->monitorable || (collision_mask & p_visitor->collision_layer) == 0) {
			return;
		}
	}

	MonitorEvent event;
	event.status = PS3DE::AREA_BODY_ADDED;
	event.other = p_visitor->rid;
	event.other_instance = p_visitor->instance_id;
	event.other_shape = p_visitor_shape;
	event.self_shape = p_area_shape;
	event.area_event = p_visitor->is_area();
	pending_events.push_back(event);
}

void Box3DArea3D::on_shape_exited(Box3DCollisionObject3D *p_visitor, int p_visitor_shape, int p_area_shape) {
	ERR_FAIL_NULL(p_visitor);

	if (p_visitor->is_body()) {
		if (!is_monitoring_bodies()) {
			return;
		}
	} else {
		Box3DArea3D *other_area = static_cast<Box3DArea3D *>(p_visitor);
		if (!is_monitoring_areas() || !other_area->monitorable) {
			return;
		}
	}

	MonitorEvent event;
	event.status = PS3DE::AREA_BODY_REMOVED;
	event.other = p_visitor->rid;
	event.other_instance = p_visitor->instance_id;
	event.other_shape = p_visitor_shape;
	event.self_shape = p_area_shape;
	event.area_event = p_visitor->is_area();
	pending_events.push_back(event);
}

void Box3DArea3D::call_queries() {
	if (pending_events.is_empty()) {
		return;
	}

	LocalVector<MonitorEvent> events;
	events.reserve(pending_events.size());
	for (const MonitorEvent &event : pending_events) {
		events.push_back(event);
	}
	pending_events.clear();

	for (const MonitorEvent &event : events) {
		const Callable &callback = event.area_event ? area_monitor_callback : body_monitor_callback;
		if (!callback.is_valid()) {
			continue;
		}

		Variant args[5];
		args[0] = event.status;
		args[1] = event.other;
		args[2] = event.other_instance;
		args[3] = event.other_shape;
		args[4] = event.self_shape;

		const Variant *argv[5] = { &args[0], &args[1], &args[2], &args[3], &args[4] };
		Callable::CallError ce;
		Variant result;
		callback.callp(argv, 5, result, ce);
		if (ce.error != Callable::CallError::CALL_OK && ce.error != Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL) {
			ERR_PRINT_ONCE(vformat("Box3D physics: failed to call an area monitor callback: %s", Variant::get_callable_error_text(callback, argv, 5, ce)));
		}
	}
}
