/**************************************************************************/
/*  box3d_space_3d.cpp                                                    */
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

#include "box3d_space_3d.h"

#include "box3d_direct_space_state_3d.h"
#include "box3d_globals.h"
#include "box3d_physics_server_3d.h"

#include "core/error/error_macros.h"

Box3DSpace3D::Box3DSpace3D(Box3DPhysicsServer3D *p_server) :
		server(p_server) {
	b3WorldDef def = b3DefaultWorldDef();
	def.gravity = b3Vec3{ 0.0f, -9.8f, 0.0f };
	def.workerCount = (uint32_t)Box3DPhysicsSettings::get_worker_threads();
	def.enableSleep = true;
	def.enableContinuous = true;
	def.userData = this;

	world = b3CreateWorld(&def);
	ERR_FAIL_COND_MSG(world.index1 == 0, "Box3D physics: failed to create a world.");

	b3World_SetCustomFilterCallback(world, &Box3DSpace3D::custom_filter_callback, this);
}

Box3DSpace3D::~Box3DSpace3D() {
	if (direct_space_state != nullptr) {
		memdelete(direct_space_state);
		direct_space_state = nullptr;
	}
	if (world.index1 != 0) {
		b3DestroyWorld(world);
		world = b3WorldId{ 0, 0 };
	}
}

bool Box3DSpace3D::custom_filter_callback(b3ShapeId p_shape_a, b3ShapeId p_shape_b, void *p_context) {
	// Sensor overlaps are handled separately: Godot's collision exceptions must not disable
	// area monitoring.
	if (b3Shape_IsSensor(p_shape_a) || b3Shape_IsSensor(p_shape_b)) {
		return true;
	}

	Box3DShapeInstance *instance_a = (Box3DShapeInstance *)b3Shape_GetUserData(p_shape_a);
	Box3DShapeInstance *instance_b = (Box3DShapeInstance *)b3Shape_GetUserData(p_shape_b);
	if (instance_a == nullptr || instance_b == nullptr) {
		return true;
	}

	Box3DCollisionObject3D *object_a = instance_a->owner;
	Box3DCollisionObject3D *object_b = instance_b->owner;
	if (object_a == nullptr || object_b == nullptr || object_a == object_b) {
		return true;
	}

	return !object_a->has_exception(object_b) && !object_b->has_exception(object_a);
}

Box3DPhysicsDirectSpaceState3D *Box3DSpace3D::get_direct_state() {
	if (direct_space_state == nullptr) {
		direct_space_state = memnew(Box3DPhysicsDirectSpaceState3D);
		direct_space_state->set_space(this);
	}
	return direct_space_state;
}

Vector3 Box3DSpace3D::get_gravity() const {
	if (default_area != nullptr) {
		return default_area->get_gravity();
	}
	return Vector3(0, -9.8, 0);
}

void Box3DSpace3D::add_object(Box3DCollisionObject3D *p_object) {
	ERR_FAIL_NULL(p_object);
	objects.push_back(p_object);
}

void Box3DSpace3D::remove_object(Box3DCollisionObject3D *p_object) {
	const int64_t index = objects.find(p_object);
	if (index >= 0) {
		objects.remove_at(index);
	}
}

void Box3DSpace3D::step(real_t p_step) {
	if (!active || world.index1 == 0) {
		return;
	}

	last_step = p_step;
	stepping = true;

	b3World_SetGravity(world, Box3DTypes::to_vec3(get_gravity()));
	b3World_SetContactRecycleDistance(world, (float)contact_recycle_radius);

	for (Box3DCollisionObject3D *object : objects) {
		if (object->is_body()) {
			static_cast<Box3DBody3D *>(object)->pre_step(p_step);
		}
	}

	b3World_Step(world, (float)p_step, MAX(1, Box3DPhysicsSettings::get_sub_step_count()));

	_process_sensor_events();

	for (Box3DCollisionObject3D *object : objects) {
		if (object->is_body()) {
			static_cast<Box3DBody3D *>(object)->post_step();
		}
	}

	if (debug_contacts_max > 0) {
		collect_debug_contacts();
	}

	stepping = false;
}

void Box3DSpace3D::_process_sensor_events() {
	const b3SensorEvents events = b3World_GetSensorEvents(world);

	for (int i = 0; i < events.beginCount; i++) {
		const b3SensorBeginTouchEvent &event = events.beginEvents[i];
		if (!b3Shape_IsValid(event.sensorShapeId) || !b3Shape_IsValid(event.visitorShapeId)) {
			continue;
		}
		Box3DShapeInstance *sensor_instance = (Box3DShapeInstance *)b3Shape_GetUserData(event.sensorShapeId);
		Box3DShapeInstance *visitor_instance = (Box3DShapeInstance *)b3Shape_GetUserData(event.visitorShapeId);
		if (sensor_instance == nullptr || visitor_instance == nullptr) {
			continue;
		}
		if (!sensor_instance->owner->is_area()) {
			continue;
		}
		static_cast<Box3DArea3D *>(sensor_instance->owner)->on_shape_entered(visitor_instance->owner, visitor_instance->index, sensor_instance->index);
	}

	for (int i = 0; i < events.endCount; i++) {
		const b3SensorEndTouchEvent &event = events.endEvents[i];
		if (!b3Shape_IsValid(event.sensorShapeId) || !b3Shape_IsValid(event.visitorShapeId)) {
			continue;
		}
		Box3DShapeInstance *sensor_instance = (Box3DShapeInstance *)b3Shape_GetUserData(event.sensorShapeId);
		Box3DShapeInstance *visitor_instance = (Box3DShapeInstance *)b3Shape_GetUserData(event.visitorShapeId);
		if (sensor_instance == nullptr || visitor_instance == nullptr) {
			continue;
		}
		if (!sensor_instance->owner->is_area()) {
			continue;
		}
		static_cast<Box3DArea3D *>(sensor_instance->owner)->on_shape_exited(visitor_instance->owner, visitor_instance->index, sensor_instance->index);
	}
}

void Box3DSpace3D::call_queries() {
	for (Box3DCollisionObject3D *object : objects) {
		if (object->is_body()) {
			static_cast<Box3DBody3D *>(object)->call_queries();
		} else {
			static_cast<Box3DArea3D *>(object)->call_queries();
		}
	}
}

void Box3DSpace3D::set_param(PS3DE::SpaceParameter p_param, real_t p_value) {
	switch (p_param) {
		case PS3DE::SPACE_PARAM_CONTACT_RECYCLE_RADIUS:
			contact_recycle_radius = p_value;
			break;
		case PS3DE::SPACE_PARAM_CONTACT_MAX_SEPARATION:
			contact_max_separation = p_value;
			break;
		case PS3DE::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION:
			contact_max_allowed_penetration = p_value;
			break;
		case PS3DE::SPACE_PARAM_CONTACT_DEFAULT_BIAS:
			contact_bias = p_value;
			break;
		case PS3DE::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD:
			body_linear_velocity_sleep_threshold = p_value;
			break;
		case PS3DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD:
			body_angular_velocity_sleep_threshold = p_value;
			break;
		case PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP:
			body_time_to_sleep = p_value;
			break;
		case PS3DE::SPACE_PARAM_SOLVER_ITERATIONS:
			solver_iterations = MAX(1, (int)p_value);
			break;
		default:
			ERR_FAIL_MSG(vformat("Box3D physics: unhandled space parameter '%d'.", (int)p_param));
	}
}

real_t Box3DSpace3D::get_param(PS3DE::SpaceParameter p_param) const {
	switch (p_param) {
		case PS3DE::SPACE_PARAM_CONTACT_RECYCLE_RADIUS:
			return contact_recycle_radius;
		case PS3DE::SPACE_PARAM_CONTACT_MAX_SEPARATION:
			return contact_max_separation;
		case PS3DE::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION:
			return contact_max_allowed_penetration;
		case PS3DE::SPACE_PARAM_CONTACT_DEFAULT_BIAS:
			return contact_bias;
		case PS3DE::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD:
			return body_linear_velocity_sleep_threshold;
		case PS3DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD:
			return body_angular_velocity_sleep_threshold;
		case PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP:
			return body_time_to_sleep;
		case PS3DE::SPACE_PARAM_SOLVER_ITERATIONS:
			return solver_iterations;
		default:
			ERR_FAIL_V_MSG(0.0, vformat("Box3D physics: unhandled space parameter '%d'.", (int)p_param));
	}
}

int Box3DSpace3D::get_body_count() const {
	int count = 0;
	for (Box3DCollisionObject3D *object : objects) {
		count += object->is_body() ? 1 : 0;
	}
	return count;
}

int Box3DSpace3D::get_area_count() const {
	int count = 0;
	for (Box3DCollisionObject3D *object : objects) {
		count += object->is_area() ? 1 : 0;
	}
	return count;
}

int Box3DSpace3D::get_active_body_count() const {
	return world.index1 != 0 ? b3World_GetAwakeBodyCount(world) : 0;
}

int Box3DSpace3D::get_contact_count() const {
	return world.index1 != 0 ? b3World_GetCounters(world).contactCount : 0;
}

int Box3DSpace3D::get_island_count() const {
	return world.index1 != 0 ? b3World_GetCounters(world).islandCount : 0;
}

void Box3DSpace3D::collect_debug_contacts() {
	debug_contacts.clear();

	if (world.index1 == 0 || debug_contacts_max <= 0) {
		return;
	}

	const int max_pairs = debug_contacts_max / 2;

	for (Box3DCollisionObject3D *object : objects) {
		if (!object->is_body()) {
			continue;
		}
		Box3DBody3D *body = static_cast<Box3DBody3D *>(object);
		if (body->body_id.index1 <= 0) {
			continue;
		}

		const int capacity = b3Body_GetContactCapacity(body->body_id);
		if (capacity <= 0) {
			continue;
		}

		LocalVector<b3ContactData> contact_data;
		contact_data.resize(capacity);
		const int count = b3Body_GetContactData(body->body_id, contact_data.ptr(), capacity);

		for (int i = 0; i < count; i++) {
			const b3ContactData &data = contact_data[i];
			const b3BodyId body_a = b3Shape_GetBody(data.shapeIdA);
			const b3BodyId body_b = b3Shape_GetBody(data.shapeIdB);
			Box3DCollisionObject3D *object_a = (Box3DCollisionObject3D *)b3Body_GetUserData(body_a);
			Box3DCollisionObject3D *object_b = (Box3DCollisionObject3D *)b3Body_GetUserData(body_b);
			if (object_a == nullptr || object_b == nullptr) {
				continue;
			}

			const Vector3 center_a = Box3DTypes::from_pos(b3Body_GetWorldCenter(body_a));
			const Vector3 center_b = Box3DTypes::from_pos(b3Body_GetWorldCenter(body_b));

			for (int m = 0; m < data.manifoldCount; m++) {
				const b3Manifold *manifold = &data.manifolds[m];
				for (int p = 0; p < manifold->pointCount; p++) {
					debug_contacts.push_back(center_a + Box3DTypes::from_vec3(manifold->points[p].anchorA));
					debug_contacts.push_back(center_b + Box3DTypes::from_vec3(manifold->points[p].anchorB));
					if ((int)(debug_contacts.size() / 2) >= max_pairs) {
						return;
					}
				}
			}
		}
	}
}
