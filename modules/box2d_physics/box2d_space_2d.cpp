/**************************************************************************/
/*  box2d_space_2d.cpp                                                    */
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

#include "box2d_space_2d.h"

#include "box2d_direct_space_state_2d.h"
#include "box2d_globals.h"
#include "box2d_physics_server_2d.h"

#include "core/error/error_macros.h"

Box2DSpace2D::Box2DSpace2D(Box2DPhysicsServer2D *p_server) :
		server(p_server) {
	b2WorldDef def = b2DefaultWorldDef();
	def.gravity = b2Vec2{ 0.0f, 980.0f };
	int worker_count = Box2DPhysicsSettings::get_worker_threads();
	if (worker_count > 0) {
		WARN_PRINT_ONCE("Box2D physics: worker threads require an installed task scheduler; `physics/box2d_physics_2d/simulation/worker_threads` is ignored.");
		worker_count = 0;
	}
	def.workerCount = worker_count;
	def.enableSleep = true;
	def.enableContinuous = true;
	def.userData = this;

	world = b2CreateWorld(&def);
	ERR_FAIL_COND_MSG(!b2World_IsValid(world), "Box2D physics: failed to create a world.");

	b2World_SetCustomFilterCallback(world, &Box2DSpace2D::custom_filter_callback, this);
}

Box2DSpace2D::~Box2DSpace2D() {
	if (direct_space_state != nullptr) {
		memdelete(direct_space_state);
		direct_space_state = nullptr;
	}
	if (b2World_IsValid(world)) {
		b2DestroyWorld(world);
		world = b2_nullWorldId;
	}
}

bool Box2DSpace2D::custom_filter_callback(b2ShapeId p_shape_a, b2ShapeId p_shape_b, void *p_context) {
	// Sensor overlaps are handled separately: collision exceptions must not disable area
	// monitoring.
	if (b2Shape_IsSensor(p_shape_a) || b2Shape_IsSensor(p_shape_b)) {
		return true;
	}

	Box2DShapeInstance *instance_a = (Box2DShapeInstance *)b2Shape_GetUserData(p_shape_a);
	Box2DShapeInstance *instance_b = (Box2DShapeInstance *)b2Shape_GetUserData(p_shape_b);
	if (instance_a == nullptr || instance_b == nullptr) {
		return true;
	}

	Box2DCollisionObject2D *object_a = instance_a->owner;
	Box2DCollisionObject2D *object_b = instance_b->owner;
	if (object_a == nullptr || object_b == nullptr || object_a == object_b) {
		return true;
	}

	return !object_a->has_exception(object_b) && !object_b->has_exception(object_a);
}

Box2DPhysicsDirectSpaceState2D *Box2DSpace2D::get_direct_state() {
	if (direct_space_state == nullptr) {
		direct_space_state = memnew(Box2DPhysicsDirectSpaceState2D);
		direct_space_state->set_space(this);
	}
	return direct_space_state;
}

Vector2 Box2DSpace2D::get_gravity() const {
	if (default_area != nullptr) {
		return default_area->get_gravity();
	}
	return Vector2(0, 980);
}

void Box2DSpace2D::add_object(Box2DCollisionObject2D *p_object) {
	ERR_FAIL_NULL(p_object);
	objects.push_back(p_object);
}

void Box2DSpace2D::remove_object(Box2DCollisionObject2D *p_object) {
	const int64_t index = objects.find(p_object);
	if (index >= 0) {
		objects.remove_at(index);
	}
}

void Box2DSpace2D::step(real_t p_step) {
	if (!active || !b2World_IsValid(world)) {
		return;
	}

	last_step = p_step;
	stepping = true;

	b2World_SetGravity(world, Box2DTypes::to_vec2(get_gravity()));
	b2World_SetContactRecycleDistance(world, (float)contact_recycle_radius);

	for (Box2DCollisionObject2D *object : objects) {
		if (object->is_body()) {
			static_cast<Box2DBody2D *>(object)->pre_step(p_step);
		}
	}

	b2World_Step(world, (float)p_step, MAX(1, Box2DPhysicsSettings::get_sub_step_count()));

	_process_sensor_events();

	for (Box2DCollisionObject2D *object : objects) {
		if (object->is_body()) {
			static_cast<Box2DBody2D *>(object)->post_step();
		}
	}

	if (debug_contacts_max > 0) {
		collect_debug_contacts();
	}

	stepping = false;
}

void Box2DSpace2D::_process_sensor_events() {
	const b2SensorEvents events = b2World_GetSensorEvents(world);

	for (int i = 0; i < events.beginCount; i++) {
		const b2SensorBeginTouchEvent &event = events.beginEvents[i];
		if (!b2Shape_IsValid(event.sensorShapeId) || !b2Shape_IsValid(event.visitorShapeId)) {
			continue;
		}
		Box2DShapeInstance *sensor_instance = (Box2DShapeInstance *)b2Shape_GetUserData(event.sensorShapeId);
		Box2DShapeInstance *visitor_instance = (Box2DShapeInstance *)b2Shape_GetUserData(event.visitorShapeId);
		if (sensor_instance == nullptr || visitor_instance == nullptr) {
			continue;
		}
		if (!sensor_instance->owner->is_area()) {
			continue;
		}
		static_cast<Box2DArea2D *>(sensor_instance->owner)->on_shape_entered(visitor_instance->owner, visitor_instance->index, sensor_instance->index);
	}

	for (int i = 0; i < events.endCount; i++) {
		const b2SensorEndTouchEvent &event = events.endEvents[i];
		if (!b2Shape_IsValid(event.sensorShapeId) || !b2Shape_IsValid(event.visitorShapeId)) {
			continue;
		}
		Box2DShapeInstance *sensor_instance = (Box2DShapeInstance *)b2Shape_GetUserData(event.sensorShapeId);
		Box2DShapeInstance *visitor_instance = (Box2DShapeInstance *)b2Shape_GetUserData(event.visitorShapeId);
		if (sensor_instance == nullptr || visitor_instance == nullptr) {
			continue;
		}
		if (!sensor_instance->owner->is_area()) {
			continue;
		}
		static_cast<Box2DArea2D *>(sensor_instance->owner)->on_shape_exited(visitor_instance->owner, visitor_instance->index, sensor_instance->index);
	}
}

void Box2DSpace2D::call_queries() {
	for (Box2DCollisionObject2D *object : objects) {
		if (object->is_body()) {
			static_cast<Box2DBody2D *>(object)->call_queries();
		} else {
			static_cast<Box2DArea2D *>(object)->call_queries();
		}
	}
}

void Box2DSpace2D::set_param(PS2DE::SpaceParameter p_param, real_t p_value) {
	switch (p_param) {
		case PS2DE::SPACE_PARAM_CONTACT_RECYCLE_RADIUS:
			contact_recycle_radius = p_value;
			break;
		case PS2DE::SPACE_PARAM_CONTACT_MAX_SEPARATION:
			contact_max_separation = p_value;
			break;
		case PS2DE::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION:
			contact_max_allowed_penetration = p_value;
			break;
		case PS2DE::SPACE_PARAM_CONTACT_DEFAULT_BIAS:
			contact_bias = p_value;
			break;
		case PS2DE::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD:
			body_linear_velocity_sleep_threshold = p_value;
			break;
		case PS2DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD:
			body_angular_velocity_sleep_threshold = p_value;
			break;
		case PS2DE::SPACE_PARAM_BODY_TIME_TO_SLEEP:
			body_time_to_sleep = p_value;
			break;
		case PS2DE::SPACE_PARAM_CONSTRAINT_DEFAULT_BIAS:
			constraint_bias = p_value;
			break;
		case PS2DE::SPACE_PARAM_SOLVER_ITERATIONS:
			solver_iterations = MAX(1, (int)p_value);
			break;
		default:
			ERR_FAIL_MSG(vformat("Box2D physics: unhandled space parameter '%d'.", (int)p_param));
	}
}

real_t Box2DSpace2D::get_param(PS2DE::SpaceParameter p_param) const {
	switch (p_param) {
		case PS2DE::SPACE_PARAM_CONTACT_RECYCLE_RADIUS:
			return contact_recycle_radius;
		case PS2DE::SPACE_PARAM_CONTACT_MAX_SEPARATION:
			return contact_max_separation;
		case PS2DE::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION:
			return contact_max_allowed_penetration;
		case PS2DE::SPACE_PARAM_CONTACT_DEFAULT_BIAS:
			return contact_bias;
		case PS2DE::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD:
			return body_linear_velocity_sleep_threshold;
		case PS2DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD:
			return body_angular_velocity_sleep_threshold;
		case PS2DE::SPACE_PARAM_BODY_TIME_TO_SLEEP:
			return body_time_to_sleep;
		case PS2DE::SPACE_PARAM_CONSTRAINT_DEFAULT_BIAS:
			return constraint_bias;
		case PS2DE::SPACE_PARAM_SOLVER_ITERATIONS:
			return solver_iterations;
		default:
			ERR_FAIL_V_MSG(0.0, vformat("Box2D physics: unhandled space parameter '%d'.", (int)p_param));
	}
}

int Box2DSpace2D::get_body_count() const {
	int count = 0;
	for (Box2DCollisionObject2D *object : objects) {
		count += object->is_body() ? 1 : 0;
	}
	return count;
}

int Box2DSpace2D::get_area_count() const {
	int count = 0;
	for (Box2DCollisionObject2D *object : objects) {
		count += object->is_area() ? 1 : 0;
	}
	return count;
}

int Box2DSpace2D::get_active_body_count() const {
	return b2World_IsValid(world) ? b2World_GetAwakeBodyCount(world) : 0;
}

int Box2DSpace2D::get_contact_count() const {
	return b2World_IsValid(world) ? b2World_GetCounters(world).contactCount : 0;
}

int Box2DSpace2D::get_island_count() const {
	return b2World_IsValid(world) ? b2World_GetCounters(world).islandCount : 0;
}

void Box2DSpace2D::collect_debug_contacts() {
	debug_contacts.clear();

	if (!b2World_IsValid(world) || debug_contacts_max <= 0) {
		return;
	}

	const int max_pairs = debug_contacts_max / 2;

	for (Box2DCollisionObject2D *object : objects) {
		if (!object->is_body()) {
			continue;
		}
		Box2DBody2D *body = static_cast<Box2DBody2D *>(object);
		if (!b2Body_IsValid(body->body_id)) {
			continue;
		}

		const int capacity = b2Body_GetContactCapacity(body->body_id);
		if (capacity <= 0) {
			continue;
		}

		LocalVector<b2ContactData> contact_data;
		contact_data.resize(capacity);
		const int count = b2Body_GetContactData(body->body_id, contact_data.ptr(), capacity);

		for (int i = 0; i < count; i++) {
			const b2ContactData &data = contact_data[i];
			const b2BodyId body_a = b2Shape_GetBody(data.shapeIdA);
			const b2BodyId body_b = b2Shape_GetBody(data.shapeIdB);
			Box2DCollisionObject2D *object_a = (Box2DCollisionObject2D *)b2Body_GetUserData(body_a);
			Box2DCollisionObject2D *object_b = (Box2DCollisionObject2D *)b2Body_GetUserData(body_b);
			if (object_a == nullptr || object_b == nullptr) {
				continue;
			}

			const Vector2 center_a = Box2DTypes::from_pos(b2Body_GetWorldCenter(body_a));
			const Vector2 center_b = Box2DTypes::from_pos(b2Body_GetWorldCenter(body_b));

			const b2Manifold &manifold = data.manifold;
			for (int p = 0; p < manifold.pointCount; p++) {
				debug_contacts.push_back(center_a + Box2DTypes::from_vec2(manifold.points[p].anchorA));
				debug_contacts.push_back(center_b + Box2DTypes::from_vec2(manifold.points[p].anchorB));
				if ((int)(debug_contacts.size() / 2) >= max_pairs) {
					return;
				}
			}
		}
	}
}
