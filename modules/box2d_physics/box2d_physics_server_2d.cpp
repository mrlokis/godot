/**************************************************************************/
/*  box2d_physics_server_2d.cpp                                           */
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

#include "box2d_physics_server_2d.h"

#include "box2d_direct_body_state_2d.h"
#include "box2d_direct_space_state_2d.h"
#include "box2d_motion_test.h"

#include "core/error/error_macros.h"

const String Box2DPhysicsServer2D::SERVER_NAME = "Box2D";

Box2DPhysicsServer2D::Box2DPhysicsServer2D(bool p_run_on_separate_thread) {
	run_on_separate_thread = p_run_on_separate_thread;
}

Box2DPhysicsServer2D::~Box2DPhysicsServer2D() {
	for (const RID &rid : joint_owner.get_owned_list()) {
		Box2DJoint2D *joint = joint_owner.get_or_null(rid);
		if (joint != nullptr) {
			joint->destroy();
			memdelete(joint);
		}
	}
	for (const RID &rid : body_owner.get_owned_list()) {
		memdelete(body_owner.get_or_null(rid));
	}
	for (const RID &rid : area_owner.get_owned_list()) {
		memdelete(area_owner.get_or_null(rid));
	}
	for (const RID &rid : shape_owner.get_owned_list()) {
		memdelete(shape_owner.get_or_null(rid));
	}
	for (const RID &rid : space_owner.get_owned_list()) {
		memdelete(space_owner.get_or_null(rid));
	}
}

Box2DShape2D *Box2DPhysicsServer2D::get_shape(RID p_rid) const {
	return shape_owner.get_or_null(p_rid);
}

Box2DCollisionObject2D *Box2DPhysicsServer2D::get_collision_object(RID p_rid) const {
	Box2DCollisionObject2D *object = body_owner.get_or_null(p_rid);
	if (object == nullptr) {
		object = area_owner.get_or_null(p_rid);
	}
	return object;
}

Box2DBody2D *Box2DPhysicsServer2D::get_body(RID p_rid) const {
	return body_owner.get_or_null(p_rid);
}

Box2DArea2D *Box2DPhysicsServer2D::get_area(RID p_rid) const {
	return area_owner.get_or_null(p_rid);
}

Box2DArea2D *Box2DPhysicsServer2D::_get_area_or_default(RID p_rid) const {
	Box2DArea2D *area = area_owner.get_or_null(p_rid);
	if (area == nullptr) {
		// World2D passes the space RID when configuring the default area.
		Box2DSpace2D *space = space_owner.get_or_null(p_rid);
		if (space != nullptr) {
			area = space->default_area;
		}
	}
	return area;
}

Box2DSpace2D *Box2DPhysicsServer2D::get_space(RID p_rid) const {
	return space_owner.get_or_null(p_rid);
}

Box2DJoint2D *Box2DPhysicsServer2D::get_joint(RID p_rid) const {
	return joint_owner.get_or_null(p_rid);
}

Box2DShape2D *Box2DPhysicsServer2D::_create_shape(PS2DE::ShapeType p_type) {
	Box2DShape2D *shape = memnew(Box2DShape2D);
	shape->type = p_type;
	shape->rid = shape_owner.make_rid(shape);
	return shape;
}

RID Box2DPhysicsServer2D::world_boundary_shape_create() {
	return _create_shape(PS2DE::SHAPE_WORLD_BOUNDARY)->rid;
}

RID Box2DPhysicsServer2D::separation_ray_shape_create() {
	return _create_shape(PS2DE::SHAPE_SEPARATION_RAY)->rid;
}

RID Box2DPhysicsServer2D::segment_shape_create() {
	return _create_shape(PS2DE::SHAPE_SEGMENT)->rid;
}

RID Box2DPhysicsServer2D::circle_shape_create() {
	return _create_shape(PS2DE::SHAPE_CIRCLE)->rid;
}

RID Box2DPhysicsServer2D::rectangle_shape_create() {
	return _create_shape(PS2DE::SHAPE_RECTANGLE)->rid;
}

RID Box2DPhysicsServer2D::capsule_shape_create() {
	return _create_shape(PS2DE::SHAPE_CAPSULE)->rid;
}

RID Box2DPhysicsServer2D::convex_polygon_shape_create() {
	return _create_shape(PS2DE::SHAPE_CONVEX_POLYGON)->rid;
}

RID Box2DPhysicsServer2D::concave_polygon_shape_create() {
	return _create_shape(PS2DE::SHAPE_CONCAVE_POLYGON)->rid;
}

void Box2DPhysicsServer2D::shape_set_data(RID p_shape, const Variant &p_data) {
	Box2DShape2D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	shape->set_data(p_data);

	for (Box2DCollisionObject2D *object : objects) {
		object->rebuild_shape_instances(shape);
	}
}

void Box2DPhysicsServer2D::shape_set_custom_solver_bias(RID p_shape, real_t p_bias) {
	Box2DShape2D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	shape->custom_solver_bias = p_bias;
}

PS2DE::ShapeType Box2DPhysicsServer2D::shape_get_type(RID p_shape) const {
	Box2DShape2D *shape = get_shape(p_shape);
	ERR_FAIL_NULL_V(shape, PS2DE::SHAPE_CUSTOM);
	return shape->type;
}

Variant Box2DPhysicsServer2D::shape_get_data(RID p_shape) const {
	Box2DShape2D *shape = get_shape(p_shape);
	ERR_FAIL_NULL_V(shape, Variant());
	return shape->get_data();
}

real_t Box2DPhysicsServer2D::shape_get_custom_solver_bias(RID p_shape) const {
	Box2DShape2D *shape = get_shape(p_shape);
	ERR_FAIL_NULL_V(shape, 0.0);
	return shape->custom_solver_bias;
}

bool Box2DPhysicsServer2D::shape_collide(RID p_shape_A, const Transform2D &p_xform_A, const Vector2 &p_motion_A, RID p_shape_B, const Transform2D &p_xform_B, const Vector2 &p_motion_B, Vector2 *r_results, int p_result_max, int &r_result_count) {
	r_result_count = 0;

	Box2DShape2D *shape_a = get_shape(p_shape_A);
	Box2DShape2D *shape_b = get_shape(p_shape_B);
	ERR_FAIL_NULL_V(shape_a, false);
	ERR_FAIL_NULL_V(shape_b, false);

	LocalVector<b2Vec2> points_a;
	LocalVector<b2Vec2> points_b;
	float radius_a = 0.0f;
	float radius_b = 0.0f;
	if (!shape_a->build_proxy(points_a, radius_a) || !shape_b->build_proxy(points_b, radius_b)) {
		return false;
	}

	b2ShapeProxy proxy_a = b2MakeProxy(points_a.ptr(), points_a.size(), radius_a);
	b2ShapeProxy proxy_b = b2MakeProxy(points_b.ptr(), points_b.size(), radius_b);

	b2DistanceInput input;
	input.proxyA = proxy_a;
	input.proxyB = proxy_b;
	input.transform = Box2DTypes::to_transform(p_xform_A.affine_inverse() * p_xform_B);
	input.useRadii = true;

	b2SimplexCache cache = {};
	b2Simplex simplexes[8];
	const b2DistanceOutput output = b2ComputeShapeDistance(&input, &cache, simplexes, 8);

	if (output.distance > 0.0f) {
		return false;
	}

	if (r_results != nullptr && p_result_max >= 2) {
		r_results[0] = p_xform_A.xform(Box2DTypes::from_vec2(output.pointA));
		r_results[1] = p_xform_A.xform(Box2DTypes::from_vec2(output.pointB));
		r_result_count = 2;
	}

	return true;
}

RID Box2DPhysicsServer2D::space_create() {
	Box2DSpace2D *space = memnew(Box2DSpace2D(this));
	space->rid = space_owner.make_rid(space);

	Box2DArea2D *default_area = memnew(Box2DArea2D);
	default_area->rid = area_owner.make_rid(default_area);
	default_area->space = space;
	objects.push_back(default_area);
	space->default_area = default_area;

	return space->rid;
}

void Box2DPhysicsServer2D::space_set_active(RID p_space, bool p_active) {
	Box2DSpace2D *space = get_space(p_space);
	ERR_FAIL_NULL(space);

	if (space->active == p_active) {
		return;
	}

	space->active = p_active;
	if (p_active) {
		active_spaces.push_back(space);
	} else {
		active_spaces.erase(space);
	}
}

bool Box2DPhysicsServer2D::space_is_active(RID p_space) const {
	Box2DSpace2D *space = get_space(p_space);
	ERR_FAIL_NULL_V(space, false);
	return space->active;
}

void Box2DPhysicsServer2D::space_set_param(RID p_space, PS2DE::SpaceParameter p_param, real_t p_value) {
	Box2DSpace2D *space = get_space(p_space);
	ERR_FAIL_NULL(space);
	space->set_param(p_param, p_value);
}

real_t Box2DPhysicsServer2D::space_get_param(RID p_space, PS2DE::SpaceParameter p_param) const {
	Box2DSpace2D *space = get_space(p_space);
	ERR_FAIL_NULL_V(space, 0.0);
	return space->get_param(p_param);
}

PhysicsDirectSpaceState2D *Box2DPhysicsServer2D::space_get_direct_state(RID p_space) {
	Box2DSpace2D *space = get_space(p_space);
	ERR_FAIL_NULL_V(space, nullptr);
	ERR_FAIL_COND_V_MSG(space->stepping, nullptr, "Box2D physics: `space_get_direct_state()` must not be called while the space is being stepped.");
	return space->get_direct_state();
}

void Box2DPhysicsServer2D::space_set_debug_contacts(RID p_space, int p_max_contacts) {
	Box2DSpace2D *space = get_space(p_space);
	ERR_FAIL_NULL(space);
	space->debug_contacts_max = MAX(0, p_max_contacts);
	if (space->debug_contacts_max == 0) {
		space->debug_contacts.clear();
	}
}

Vector<Vector2> Box2DPhysicsServer2D::space_get_contacts(RID p_space) const {
	Box2DSpace2D *space = get_space(p_space);
	ERR_FAIL_NULL_V(space, Vector<Vector2>());
	return space->debug_contacts;
}

int Box2DPhysicsServer2D::space_get_contact_count(RID p_space) const {
	Box2DSpace2D *space = get_space(p_space);
	ERR_FAIL_NULL_V(space, 0);
	return space->debug_contacts.size() / 2;
}

RID Box2DPhysicsServer2D::area_create() {
	Box2DArea2D *area = memnew(Box2DArea2D);
	area->rid = area_owner.make_rid(area);
	objects.push_back(area);
	return area->rid;
}

void Box2DPhysicsServer2D::area_set_space(RID p_area, RID p_space) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);

	Box2DSpace2D *space = nullptr;
	if (p_space.is_valid()) {
		space = get_space(p_space);
		ERR_FAIL_NULL(space);
	}

	area->set_space(space);
}

RID Box2DPhysicsServer2D::area_get_space(RID p_area) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, RID());
	return area->get_space() != nullptr ? area->get_space()->rid : RID();
}

void Box2DPhysicsServer2D::area_add_shape(RID p_area, RID p_shape, const Transform2D &p_transform, bool p_disabled) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	Box2DShape2D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	area->add_shape(p_shape, shape, p_transform, p_disabled);
}

void Box2DPhysicsServer2D::area_set_shape(RID p_area, int p_shape_idx, RID p_shape) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	Box2DShape2D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	area->set_shape(p_shape_idx, p_shape, shape);
}

void Box2DPhysicsServer2D::area_set_shape_transform(RID p_area, int p_shape_idx, const Transform2D &p_transform) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->set_shape_transform(p_shape_idx, p_transform);
}

int Box2DPhysicsServer2D::area_get_shape_count(RID p_area) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->get_shape_count();
}

RID Box2DPhysicsServer2D::area_get_shape(RID p_area, int p_shape_idx) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, RID());
	Box2DShapeInstance *instance = area->find_shape_instance_by_index(p_shape_idx);
	ERR_FAIL_NULL_V(instance, RID());
	return instance->shape_rid;
}

Transform2D Box2DPhysicsServer2D::area_get_shape_transform(RID p_area, int p_shape_idx) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, Transform2D());
	Box2DShapeInstance *instance = area->find_shape_instance_by_index(p_shape_idx);
	ERR_FAIL_NULL_V(instance, Transform2D());
	return instance->local_transform;
}

void Box2DPhysicsServer2D::area_remove_shape(RID p_area, int p_shape_idx) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->remove_shape(p_shape_idx);
}

void Box2DPhysicsServer2D::area_clear_shapes(RID p_area) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->clear_shapes();
}

void Box2DPhysicsServer2D::area_set_shape_disabled(RID p_area, int p_shape_idx, bool p_disabled) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->set_shape_disabled(p_shape_idx, p_disabled);
}

void Box2DPhysicsServer2D::area_attach_object_instance_id(RID p_area, ObjectID p_id) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->instance_id = p_id;
}

ObjectID Box2DPhysicsServer2D::area_get_object_instance_id(RID p_area) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, ObjectID());
	return area->instance_id;
}

void Box2DPhysicsServer2D::area_attach_canvas_instance_id(RID p_area, ObjectID p_id) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->canvas_instance_id = p_id;
}

ObjectID Box2DPhysicsServer2D::area_get_canvas_instance_id(RID p_area) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, ObjectID());
	return area->canvas_instance_id;
}

void Box2DPhysicsServer2D::area_set_param(RID p_area, PS2DE::AreaParameter p_param, const Variant &p_value) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->set_param(p_param, p_value);
}

void Box2DPhysicsServer2D::area_set_transform(RID p_area, const Transform2D &p_transform) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->update_transform(p_transform);
}

Variant Box2DPhysicsServer2D::area_get_param(RID p_area, PS2DE::AreaParameter p_param) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, Variant());
	return area->get_param(p_param);
}

Transform2D Box2DPhysicsServer2D::area_get_transform(RID p_area) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, Transform2D());
	return area->get_transform();
}

void Box2DPhysicsServer2D::area_set_collision_layer(RID p_area, uint32_t p_layer) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->set_collision_layer(p_layer);
}

uint32_t Box2DPhysicsServer2D::area_get_collision_layer(RID p_area) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->collision_layer;
}

void Box2DPhysicsServer2D::area_set_collision_mask(RID p_area, uint32_t p_mask) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->set_collision_mask(p_mask);
}

uint32_t Box2DPhysicsServer2D::area_get_collision_mask(RID p_area) const {
	Box2DArea2D *area = get_area(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->collision_mask;
}

void Box2DPhysicsServer2D::area_set_monitorable(RID p_area, bool p_monitorable) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->monitorable = p_monitorable;
}

void Box2DPhysicsServer2D::area_set_pickable(RID p_area, bool p_pickable) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->pickable = p_pickable;
}

void Box2DPhysicsServer2D::area_set_monitor_callback(RID p_area, const Callable &p_callback) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->set_monitor_callback(p_callback);
}

void Box2DPhysicsServer2D::area_set_area_monitor_callback(RID p_area, const Callable &p_callback) {
	Box2DArea2D *area = _get_area_or_default(p_area);
	ERR_FAIL_NULL(area);
	area->set_area_monitor_callback(p_callback);
}

RID Box2DPhysicsServer2D::body_create() {
	Box2DBody2D *body = memnew(Box2DBody2D);
	body->rid = body_owner.make_rid(body);
	objects.push_back(body);
	return body->rid;
}

void Box2DPhysicsServer2D::body_set_space(RID p_body, RID p_space) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);

	Box2DSpace2D *space = nullptr;
	if (p_space.is_valid()) {
		space = get_space(p_space);
		ERR_FAIL_NULL(space);
	}

	body->set_space(space);
}

RID Box2DPhysicsServer2D::body_get_space(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, RID());
	return body->get_space() != nullptr ? body->get_space()->rid : RID();
}

void Box2DPhysicsServer2D::body_set_mode(RID p_body, PS2DE::BodyMode p_mode) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->set_mode(p_mode);
}

PS2DE::BodyMode Box2DPhysicsServer2D::body_get_mode(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, PS2DE::BODY_MODE_STATIC);
	return body->mode;
}

void Box2DPhysicsServer2D::body_add_shape(RID p_body, RID p_shape, const Transform2D &p_transform, bool p_disabled) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	Box2DShape2D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	body->add_shape(p_shape, shape, p_transform, p_disabled);
}

void Box2DPhysicsServer2D::body_set_shape(RID p_body, int p_shape_idx, RID p_shape) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	Box2DShape2D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	body->set_shape(p_shape_idx, p_shape, shape);
}

void Box2DPhysicsServer2D::body_set_shape_transform(RID p_body, int p_shape_idx, const Transform2D &p_transform) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->set_shape_transform(p_shape_idx, p_transform);
}

int Box2DPhysicsServer2D::body_get_shape_count(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_shape_count();
}

RID Box2DPhysicsServer2D::body_get_shape(RID p_body, int p_shape_idx) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, RID());
	Box2DShapeInstance *instance = body->find_shape_instance_by_index(p_shape_idx);
	ERR_FAIL_NULL_V(instance, RID());
	return instance->shape_rid;
}

Transform2D Box2DPhysicsServer2D::body_get_shape_transform(RID p_body, int p_shape_idx) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, Transform2D());
	Box2DShapeInstance *instance = body->find_shape_instance_by_index(p_shape_idx);
	ERR_FAIL_NULL_V(instance, Transform2D());
	return instance->local_transform;
}

void Box2DPhysicsServer2D::body_set_shape_disabled(RID p_body, int p_shape_idx, bool p_disabled) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->set_shape_disabled(p_shape_idx, p_disabled);
}

void Box2DPhysicsServer2D::body_set_shape_as_one_way_collision(RID p_body, int p_shape, bool p_enabled, real_t p_margin, const Vector2 &p_direction) {
	if (p_enabled) {
		WARN_PRINT_ONCE("Box2D physics: one-way collision is not supported yet; the setting is ignored.");
	}
}

void Box2DPhysicsServer2D::body_remove_shape(RID p_body, int p_shape_idx) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->remove_shape(p_shape_idx);
}

void Box2DPhysicsServer2D::body_clear_shapes(RID p_body) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->clear_shapes();
}

void Box2DPhysicsServer2D::body_attach_object_instance_id(RID p_body, ObjectID p_id) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->instance_id = p_id;
}

ObjectID Box2DPhysicsServer2D::body_get_object_instance_id(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, ObjectID());
	return body->instance_id;
}

void Box2DPhysicsServer2D::body_attach_canvas_instance_id(RID p_body, ObjectID p_id) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->canvas_instance_id = p_id;
}

ObjectID Box2DPhysicsServer2D::body_get_canvas_instance_id(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, ObjectID());
	return body->canvas_instance_id;
}

void Box2DPhysicsServer2D::body_set_continuous_collision_detection_mode(RID p_body, PS2DE::CCDMode p_mode) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->ccd_mode = p_mode;
	if (b2Body_IsValid(body->body_id)) {
		b2Body_SetBullet(body->body_id, p_mode != PS2DE::CCD_MODE_DISABLED);
	}
}

PS2DE::CCDMode Box2DPhysicsServer2D::body_get_continuous_collision_detection_mode(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, PS2DE::CCD_MODE_DISABLED);
	return (PS2DE::CCDMode)body->ccd_mode;
}

void Box2DPhysicsServer2D::body_set_collision_layer(RID p_body, uint32_t p_layer) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_layer(p_layer);
}

uint32_t Box2DPhysicsServer2D::body_get_collision_layer(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_layer;
}

void Box2DPhysicsServer2D::body_set_collision_mask(RID p_body, uint32_t p_mask) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_mask(p_mask);
}

uint32_t Box2DPhysicsServer2D::body_get_collision_mask(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_mask;
}

void Box2DPhysicsServer2D::body_set_collision_priority(RID p_body, real_t p_priority) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->collision_priority = p_priority;
}

real_t Box2DPhysicsServer2D::body_get_collision_priority(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, 1.0);
	return body->collision_priority;
}

void Box2DPhysicsServer2D::body_set_param(RID p_body, PS2DE::BodyParameter p_param, const Variant &p_value) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->set_param(p_param, p_value);
}

Variant Box2DPhysicsServer2D::body_get_param(RID p_body, PS2DE::BodyParameter p_param) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	return body->get_param(p_param);
}

void Box2DPhysicsServer2D::body_reset_mass_properties(RID p_body) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->reset_mass_properties();
}

void Box2DPhysicsServer2D::body_set_state(RID p_body, PS2DE::BodyState p_state, const Variant &p_variant) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->set_state(p_state, p_variant);
}

Variant Box2DPhysicsServer2D::body_get_state(RID p_body, PS2DE::BodyState p_state) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	return body->get_state(p_state);
}

void Box2DPhysicsServer2D::body_apply_central_impulse(RID p_body, const Vector2 &p_impulse) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_impulse(p_impulse);
}

void Box2DPhysicsServer2D::body_apply_torque_impulse(RID p_body, real_t p_torque) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->apply_torque_impulse(p_torque);
}

void Box2DPhysicsServer2D::body_apply_impulse(RID p_body, const Vector2 &p_impulse, const Vector2 &p_position) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->apply_impulse(p_impulse, p_position);
}

void Box2DPhysicsServer2D::body_apply_central_force(RID p_body, const Vector2 &p_force) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_force(p_force);
}

void Box2DPhysicsServer2D::body_apply_force(RID p_body, const Vector2 &p_force, const Vector2 &p_position) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->apply_force(p_force, p_position);
}

void Box2DPhysicsServer2D::body_apply_torque(RID p_body, real_t p_torque) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->apply_torque(p_torque);
}

void Box2DPhysicsServer2D::body_add_constant_central_force(RID p_body, const Vector2 &p_force) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
}

void Box2DPhysicsServer2D::body_add_constant_force(RID p_body, const Vector2 &p_force, const Vector2 &p_position) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
	body->constant_torque += p_position.cross(p_force);
}

void Box2DPhysicsServer2D::body_add_constant_torque(RID p_body, real_t p_torque) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->constant_torque += p_torque;
}

void Box2DPhysicsServer2D::body_set_constant_force(RID p_body, const Vector2 &p_force) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->constant_force = p_force;
}

Vector2 Box2DPhysicsServer2D::body_get_constant_force(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, Vector2());
	return body->constant_force;
}

void Box2DPhysicsServer2D::body_set_constant_torque(RID p_body, real_t p_torque) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->constant_torque = p_torque;
}

real_t Box2DPhysicsServer2D::body_get_constant_torque(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->constant_torque;
}

void Box2DPhysicsServer2D::body_set_axis_velocity(RID p_body, const Vector2 &p_axis_velocity) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->set_axis_velocity(p_axis_velocity);
}

void Box2DPhysicsServer2D::body_add_collision_exception(RID p_body, RID p_body_b) {
	Box2DBody2D *body = get_body(p_body);
	Box2DBody2D *other = get_body(p_body_b);
	ERR_FAIL_NULL(body);
	ERR_FAIL_NULL(other);
	body->add_exception(other->rid);
}

void Box2DPhysicsServer2D::body_remove_collision_exception(RID p_body, RID p_body_b) {
	Box2DBody2D *body = get_body(p_body);
	Box2DBody2D *other = get_body(p_body_b);
	ERR_FAIL_NULL(body);
	ERR_FAIL_NULL(other);
	body->remove_exception(other->rid);
}

void Box2DPhysicsServer2D::body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	ERR_FAIL_NULL(p_exceptions);
	for (const RID &rid : body->collision_exceptions) {
		p_exceptions->push_back(rid);
	}
}

void Box2DPhysicsServer2D::body_set_max_contacts_reported(RID p_body, int p_contacts) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->max_contacts_reported = CLAMP(p_contacts, 0, PS2DC::MAX_CONTACTS_REPORTED_2D_MAX);
	if (body->max_contacts_reported == 0) {
		body->contacts.clear();
	}
}

int Box2DPhysicsServer2D::body_get_max_contacts_reported(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->max_contacts_reported;
}

void Box2DPhysicsServer2D::body_set_contacts_reported_depth_threshold(RID p_body, real_t p_threshold) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->contacts_reported_depth_threshold = p_threshold;
}

real_t Box2DPhysicsServer2D::body_get_contacts_reported_depth_threshold(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->contacts_reported_depth_threshold;
}

void Box2DPhysicsServer2D::body_set_omit_force_integration(RID p_body, bool p_omit) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->omit_force_integration = p_omit;
}

bool Box2DPhysicsServer2D::body_is_omitting_force_integration(RID p_body) const {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->omit_force_integration;
}

void Box2DPhysicsServer2D::body_set_state_sync_callback(RID p_body, const Callable &p_callable) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->state_sync_callback = p_callable;
}

void Box2DPhysicsServer2D::body_set_force_integration_callback(RID p_body, const Callable &p_callable, const Variant &p_udata) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->force_integration_callback = p_callable;
	body->force_integration_userdata = p_udata;
}

bool Box2DPhysicsServer2D::body_collide_shape(RID p_body, int p_body_shape, RID p_shape, const Transform2D &p_shape_xform, const Vector2 &p_motion, Vector2 *r_results, int p_result_max, int &r_result_count) {
	r_result_count = 0;

	Box2DBody2D *body = get_body(p_body);
	Box2DShape2D *other_shape = get_shape(p_shape);
	ERR_FAIL_NULL_V(body, false);
	ERR_FAIL_NULL_V(other_shape, false);

	Box2DShapeInstance *instance = body->find_shape_instance_by_index(p_body_shape);
	ERR_FAIL_NULL_V(instance, false);

	Box2DShape2D *own_shape = instance->shape;
	ERR_FAIL_NULL_V(own_shape, false);

	LocalVector<b2Vec2> points_a;
	LocalVector<b2Vec2> points_b;
	float radius_a = 0.0f;
	float radius_b = 0.0f;
	if (!own_shape->build_proxy(points_a, radius_a) || !other_shape->build_proxy(points_b, radius_b)) {
		return false;
	}

	const Transform2D owner_transform = body->get_transform() * instance->local_transform;

	b2ShapeProxy proxy_a = b2MakeProxy(points_a.ptr(), points_a.size(), radius_a);
	b2ShapeProxy proxy_b = b2MakeProxy(points_b.ptr(), points_b.size(), radius_b);

	b2DistanceInput input;
	input.proxyA = proxy_a;
	input.proxyB = proxy_b;
	input.transform = Box2DTypes::to_transform(owner_transform.affine_inverse() * p_shape_xform);
	input.useRadii = true;

	b2SimplexCache cache = {};
	b2Simplex simplexes[8];
	const b2DistanceOutput output = b2ComputeShapeDistance(&input, &cache, simplexes, 8);

	if (output.distance > 0.0f) {
		return false;
	}

	if (r_results != nullptr && p_result_max >= 2) {
		r_results[0] = owner_transform.xform(Box2DTypes::from_vec2(output.pointA));
		r_results[1] = owner_transform.xform(Box2DTypes::from_vec2(output.pointB));
		r_result_count = 2;
	}

	return true;
}

void Box2DPhysicsServer2D::body_set_pickable(RID p_body, bool p_pickable) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL(body);
	body->pickable = p_pickable;
}

PhysicsDirectBodyState2D *Box2DPhysicsServer2D::body_get_direct_state(RID p_body) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, nullptr);
	if (body->get_space() == nullptr) {
		return nullptr;
	}
	ERR_FAIL_COND_V_MSG(body->get_space()->stepping, nullptr, "Box2D physics: `body_get_direct_state()` must not be called while the space is being stepped.");
	return body->get_direct_state();
}

bool Box2DPhysicsServer2D::body_test_motion(RID p_body, const PS2DT::MotionParameters &p_parameters, PS2DT::MotionResult *r_result) {
	Box2DBody2D *body = get_body(p_body);
	ERR_FAIL_NULL_V(body, false);
	return box2d_body_test_motion(this, body, p_parameters, r_result);
}

RID Box2DPhysicsServer2D::joint_create() {
	Box2DJoint2D *joint = memnew(Box2DJoint2D);
	joint->rid = joint_owner.make_rid(joint);
	joints.push_back(joint);
	return joint->rid;
}

void Box2DPhysicsServer2D::joint_clear(RID p_joint) {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL(joint);
	joint->destroy();
	joint->type = PS2DE::JOINT_TYPE_MAX;
	joint->body_a = nullptr;
	joint->body_b = nullptr;
}

void Box2DPhysicsServer2D::joint_set_param(RID p_joint, PS2DE::JointParam p_param, real_t p_value) {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL(joint);
	ERR_FAIL_INDEX((int)p_param, 3);
	joint->joint_params[p_param] = p_value;
}

real_t Box2DPhysicsServer2D::joint_get_param(RID p_joint, PS2DE::JointParam p_param) const {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_INDEX_V((int)p_param, 3, 0.0);
	return joint->joint_params[p_param];
}

void Box2DPhysicsServer2D::joint_disable_collisions_between_bodies(RID p_joint, const bool p_disable) {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL(joint);
	joint->disabled_collisions = p_disable;
	if (b2Joint_IsValid(joint->joint_id)) {
		b2Joint_SetCollideConnected(joint->joint_id, !p_disable);
	}
}

bool Box2DPhysicsServer2D::joint_is_disabled_collisions_between_bodies(RID p_joint) const {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	return joint->disabled_collisions;
}

void Box2DPhysicsServer2D::joint_make_pin(RID p_joint, const Vector2 &p_anchor, RID p_body_a, RID p_body_b) {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL(joint);

	joint->destroy();
	joint->type = PS2DE::JOINT_TYPE_PIN;
	joint->body_a = get_body(p_body_a);
	joint->body_b = get_body(p_body_b);
	joint->pin_anchor = p_anchor;
	joint->rebuild();
}

void Box2DPhysicsServer2D::joint_make_groove(RID p_joint, const Vector2 &p_a_groove1, const Vector2 &p_a_groove2, const Vector2 &p_b_anchor, RID p_body_a, RID p_body_b) {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL(joint);

	joint->destroy();
	joint->type = PS2DE::JOINT_TYPE_GROOVE;
	joint->body_a = get_body(p_body_a);
	joint->body_b = get_body(p_body_b);
	joint->groove_a1 = p_a_groove1;
	joint->groove_a2 = p_a_groove2;
	joint->groove_b_anchor = p_b_anchor;
	joint->rebuild();
}

void Box2DPhysicsServer2D::joint_make_damped_spring(RID p_joint, const Vector2 &p_anchor_a, const Vector2 &p_anchor_b, RID p_body_a, RID p_body_b) {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL(joint);

	joint->destroy();
	joint->type = PS2DE::JOINT_TYPE_DAMPED_SPRING;
	joint->body_a = get_body(p_body_a);
	joint->body_b = get_body(p_body_b);
	joint->spring_anchor_a = p_anchor_a;
	joint->spring_anchor_b = p_anchor_b;
	joint->rebuild();
}

void Box2DPhysicsServer2D::pin_joint_set_param(RID p_joint, PS2DE::PinJointParam p_param, real_t p_value) {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL(joint);
	if (joint->type != PS2DE::JOINT_TYPE_PIN) {
		return;
	}

	switch (p_param) {
		case PS2DE::PIN_JOINT_SOFTNESS:
			joint->pin_softness = p_value;
			break;
		case PS2DE::PIN_JOINT_LIMIT_UPPER:
			joint->pin_limit_upper = p_value;
			if (b2Joint_IsValid(joint->joint_id)) {
				b2RevoluteJoint_SetLimits(joint->joint_id, (float)joint->pin_limit_lower, (float)joint->pin_limit_upper);
			}
			break;
		case PS2DE::PIN_JOINT_LIMIT_LOWER:
			joint->pin_limit_lower = p_value;
			if (b2Joint_IsValid(joint->joint_id)) {
				b2RevoluteJoint_SetLimits(joint->joint_id, (float)joint->pin_limit_lower, (float)joint->pin_limit_upper);
			}
			break;
		case PS2DE::PIN_JOINT_MOTOR_TARGET_VELOCITY:
			joint->pin_motor_target_velocity = p_value;
			if (b2Joint_IsValid(joint->joint_id)) {
				b2RevoluteJoint_SetTargetMotorSpeed(joint->joint_id, (float)p_value);
			}
			break;
		default:
			break;
	}
}

real_t Box2DPhysicsServer2D::pin_joint_get_param(RID p_joint, PS2DE::PinJointParam p_param) const {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	switch (p_param) {
		case PS2DE::PIN_JOINT_SOFTNESS:
			return joint->pin_softness;
		case PS2DE::PIN_JOINT_LIMIT_UPPER:
			return joint->pin_limit_upper;
		case PS2DE::PIN_JOINT_LIMIT_LOWER:
			return joint->pin_limit_lower;
		case PS2DE::PIN_JOINT_MOTOR_TARGET_VELOCITY:
			return joint->pin_motor_target_velocity;
		default:
			return 0.0;
	}
}

void Box2DPhysicsServer2D::pin_joint_set_flag(RID p_joint, PS2DE::PinJointFlag p_flag, bool p_enabled) {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL(joint);
	if (joint->type != PS2DE::JOINT_TYPE_PIN) {
		return;
	}

	if (p_flag == PS2DE::PIN_JOINT_FLAG_ANGULAR_LIMIT_ENABLED) {
		joint->pin_angular_limit = p_enabled;
		if (b2Joint_IsValid(joint->joint_id)) {
			b2RevoluteJoint_EnableLimit(joint->joint_id, p_enabled);
		}
	} else if (p_flag == PS2DE::PIN_JOINT_FLAG_MOTOR_ENABLED) {
		joint->pin_motor = p_enabled;
		if (b2Joint_IsValid(joint->joint_id)) {
			b2RevoluteJoint_EnableMotor(joint->joint_id, p_enabled);
		}
	}
}

bool Box2DPhysicsServer2D::pin_joint_get_flag(RID p_joint, PS2DE::PinJointFlag p_flag) const {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	if (p_flag == PS2DE::PIN_JOINT_FLAG_ANGULAR_LIMIT_ENABLED) {
		return joint->pin_angular_limit;
	}
	return joint->pin_motor;
}

void Box2DPhysicsServer2D::damped_spring_joint_set_param(RID p_joint, PS2DE::DampedSpringParam p_param, real_t p_value) {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL(joint);
	if (joint->type != PS2DE::JOINT_TYPE_DAMPED_SPRING) {
		return;
	}

	switch (p_param) {
		case PS2DE::DAMPED_SPRING_REST_LENGTH:
			joint->spring_rest_length = p_value;
			if (b2Joint_IsValid(joint->joint_id)) {
				b2DistanceJoint_SetRestLength(joint->joint_id, (float)p_value);
			}
			break;
		case PS2DE::DAMPED_SPRING_STIFFNESS:
		case PS2DE::DAMPED_SPRING_DAMPING: {
			if (p_param == PS2DE::DAMPED_SPRING_STIFFNESS) {
				joint->spring_stiffness = p_value;
			} else {
				joint->spring_damping = p_value;
			}
			if (b2Joint_IsValid(joint->joint_id)) {
				const Box2DBody2D *mass_body = joint->body_a != nullptr ? joint->body_a : joint->body_b;
				const real_t effective_mass = mass_body != nullptr && b2Body_IsValid(mass_body->body_id) && b2Body_GetMass(mass_body->body_id) > 0.0f ? b2Body_GetMass(mass_body->body_id) : real_t(1.0);
				const real_t omega = Math::sqrt(MAX(joint->spring_stiffness, real_t(0.001)) / effective_mass);
				b2DistanceJoint_SetSpringHertz(joint->joint_id, (float)CLAMP(omega / (2.0 * Math::PI), real_t(0.05), real_t(30.0)));
				b2DistanceJoint_SetSpringDampingRatio(joint->joint_id, (float)CLAMP(joint->spring_damping / MAX(2.0 * omega, real_t(0.001)), real_t(0.0), real_t(1.0)));
			}
		} break;
		default:
			break;
	}
}

real_t Box2DPhysicsServer2D::damped_spring_joint_get_param(RID p_joint, PS2DE::DampedSpringParam p_param) const {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	switch (p_param) {
		case PS2DE::DAMPED_SPRING_REST_LENGTH:
			return joint->spring_rest_length;
		case PS2DE::DAMPED_SPRING_STIFFNESS:
			return joint->spring_stiffness;
		case PS2DE::DAMPED_SPRING_DAMPING:
			return joint->spring_damping;
		default:
			return 0.0;
	}
}

PS2DE::JointType Box2DPhysicsServer2D::joint_get_type(RID p_joint) const {
	Box2DJoint2D *joint = get_joint(p_joint);
	ERR_FAIL_NULL_V(joint, PS2DE::JOINT_TYPE_MAX);
	return joint->type;
}

void Box2DPhysicsServer2D::_free_shape(RID p_rid) {
	Box2DShape2D *shape = get_shape(p_rid);
	ERR_FAIL_NULL(shape);

	for (Box2DCollisionObject2D *object : objects) {
		for (int i = object->get_shape_count() - 1; i >= 0; i--) {
			if (object->shape_instances[i]->shape == shape) {
				object->remove_shape(i);
			}
		}
	}

	shape_owner.free(p_rid);
	memdelete(shape);
}

void Box2DPhysicsServer2D::_free_body(RID p_rid) {
	Box2DBody2D *body = get_body(p_rid);
	ERR_FAIL_NULL(body);

	for (Box2DJoint2D *joint : joints) {
		if (joint->body_a == body) {
			joint->destroy();
			joint->body_a = nullptr;
		}
		if (joint->body_b == body) {
			joint->destroy();
			joint->body_b = nullptr;
		}
	}

	body->set_space(nullptr);
	objects.erase(body);
	body_owner.free(p_rid);
	memdelete(body);
}

void Box2DPhysicsServer2D::_free_area(RID p_rid) {
	Box2DArea2D *area = get_area(p_rid);
	ERR_FAIL_NULL(area);

	if (area->get_space() != nullptr && area->get_space()->default_area == area) {
		area->get_space()->default_area = nullptr;
	}

	area->set_space(nullptr);
	objects.erase(area);
	area_owner.free(p_rid);
	memdelete(area);
}

void Box2DPhysicsServer2D::_free_space(RID p_rid) {
	Box2DSpace2D *space = get_space(p_rid);
	ERR_FAIL_NULL(space);

	LocalVector<Box2DCollisionObject2D *> objects_in_space;
	objects_in_space.reserve(space->objects.size());
	for (Box2DCollisionObject2D *object : space->objects) {
		objects_in_space.push_back(object);
	}
	for (Box2DCollisionObject2D *object : objects_in_space) {
		object->set_space(nullptr);
	}

	if (space->default_area != nullptr) {
		Box2DArea2D *default_area = space->default_area;
		space->default_area = nullptr;
		objects.erase(default_area);
		area_owner.free(default_area->rid);
		memdelete(default_area);
	}

	active_spaces.erase(space);
	space_owner.free(p_rid);
	memdelete(space);
}

void Box2DPhysicsServer2D::_free_joint(RID p_rid) {
	Box2DJoint2D *joint = get_joint(p_rid);
	ERR_FAIL_NULL(joint);

	joint->destroy();
	joints.erase(joint);
	joint_owner.free(p_rid);
	memdelete(joint);
}

void Box2DPhysicsServer2D::free_rid(RID p_rid) {
	Box2DShape2D *shape = get_shape(p_rid);
	if (shape != nullptr) {
		_free_shape(p_rid);
		return;
	}
	Box2DBody2D *body = get_body(p_rid);
	if (body != nullptr) {
		_free_body(p_rid);
		return;
	}
	Box2DJoint2D *joint = get_joint(p_rid);
	if (joint != nullptr) {
		_free_joint(p_rid);
		return;
	}
	Box2DArea2D *area = get_area(p_rid);
	if (area != nullptr) {
		_free_area(p_rid);
		return;
	}
	Box2DSpace2D *space = get_space(p_rid);
	if (space != nullptr) {
		_free_space(p_rid);
		return;
	}
}

void Box2DPhysicsServer2D::set_active(bool p_active) {
	active = p_active;
}

void Box2DPhysicsServer2D::init() {
}

void Box2DPhysicsServer2D::step(real_t p_step) {
	if (!active) {
		return;
	}

	LocalVector<Box2DSpace2D *> spaces;
	for (Box2DSpace2D *space : active_spaces) {
		spaces.push_back(space);
	}
	for (Box2DSpace2D *space : spaces) {
		space->step(p_step);
	}
}

void Box2DPhysicsServer2D::sync() {
}

void Box2DPhysicsServer2D::flush_queries() {
	if (!active) {
		return;
	}

	flushing_queries = true;
	LocalVector<Box2DSpace2D *> spaces;
	for (Box2DSpace2D *space : active_spaces) {
		spaces.push_back(space);
	}
	for (Box2DSpace2D *space : spaces) {
		space->call_queries();
	}
	flushing_queries = false;
}

void Box2DPhysicsServer2D::end_sync() {
}

void Box2DPhysicsServer2D::finish() {
	for (const RID &rid : joint_owner.get_owned_list()) {
		_free_joint(rid);
	}
	for (const RID &rid : body_owner.get_owned_list()) {
		_free_body(rid);
	}
	for (const RID &rid : area_owner.get_owned_list()) {
		_free_area(rid);
	}
	for (const RID &rid : shape_owner.get_owned_list()) {
		Box2DShape2D *shape = shape_owner.get_or_null(rid);
		shape_owner.free(rid);
		memdelete(shape);
	}
	for (const RID &rid : space_owner.get_owned_list()) {
		_free_space(rid);
	}
}

bool Box2DPhysicsServer2D::is_flushing_queries() const {
	return flushing_queries;
}

int Box2DPhysicsServer2D::get_process_info(PS2DE::ProcessInfo p_info) {
	int value = 0;
	switch (p_info) {
		case PS2DE::INFO_ACTIVE_OBJECTS:
			for (Box2DSpace2D *space : active_spaces) {
				value += space->get_active_body_count();
			}
			break;
		case PS2DE::INFO_COLLISION_PAIRS:
			for (Box2DSpace2D *space : active_spaces) {
				value += space->get_contact_count();
			}
			break;
		case PS2DE::INFO_ISLAND_COUNT:
			for (Box2DSpace2D *space : active_spaces) {
				value += space->get_island_count();
			}
			break;
	}
	return value;
}
