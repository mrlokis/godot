/**************************************************************************/
/*  box3d_physics_server_3d.cpp                                           */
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

#include "box3d_physics_server_3d.h"

#include "box3d_direct_body_state_3d.h"
#include "box3d_direct_space_state_3d.h"
#include "box3d_motion_test.h"

#include "core/error/error_macros.h"
#include "servers/physics_3d/physics_server_3d_constants.h"

Box3DPhysicsServer3D::Box3DPhysicsServer3D(bool p_on_separate_thread) :
		on_separate_thread(p_on_separate_thread) {
}

Box3DPhysicsServer3D::~Box3DPhysicsServer3D() {
	for (const RID &rid : joint_owner.get_owned_list()) {
		Box3DJoint3D *joint = joint_owner.get_or_null(rid);
		if (joint != nullptr) {
			joint->destroy();
			memdelete(joint);
		}
	}
	for (const RID &rid : soft_body_owner.get_owned_list()) {
		memdelete(soft_body_owner.get_or_null(rid));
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

Box3DShape3D *Box3DPhysicsServer3D::get_shape(RID p_rid) const {
	return shape_owner.get_or_null(p_rid);
}

Box3DCollisionObject3D *Box3DPhysicsServer3D::_get_object(RID p_rid) const {
	Box3DBody3D *body = body_owner.get_or_null(p_rid);
	if (body != nullptr) {
		return body;
	}
	return area_owner.get_or_null(p_rid);
}

Box3DCollisionObject3D *Box3DPhysicsServer3D::get_collision_object(RID p_rid) const {
	return _get_object(p_rid);
}

void Box3DPhysicsServer3D::_rebuild_joints_for_body(Box3DBody3D *p_body) {
	for (Box3DJoint3D *joint : joints) {
		if (joint->body_a == p_body || joint->body_b == p_body) {
			joint->rebuild();
		}
	}
}

void Box3DPhysicsServer3D::_shape_data_changed(Box3DShape3D *p_shape) {
	for (Box3DCollisionObject3D *object : objects) {
		object->rebuild_shape_instances(p_shape);
	}
}

/* SHAPE API */

#define BOX3D_SHAPE_CREATE(m_type_name, m_enum)                 \
	RID Box3DPhysicsServer3D::m_type_name() {                   \
		Box3DShape3D *shape = memnew(Box3DShape3D);             \
		shape->type = m_enum;                                   \
		shape->rid = shape_owner.make_rid(shape);               \
		return shape->rid;                                      \
	}

BOX3D_SHAPE_CREATE(world_boundary_shape_create, PS3DE::SHAPE_WORLD_BOUNDARY)
BOX3D_SHAPE_CREATE(separation_ray_shape_create, PS3DE::SHAPE_SEPARATION_RAY)
BOX3D_SHAPE_CREATE(sphere_shape_create, PS3DE::SHAPE_SPHERE)
BOX3D_SHAPE_CREATE(box_shape_create, PS3DE::SHAPE_BOX)
BOX3D_SHAPE_CREATE(capsule_shape_create, PS3DE::SHAPE_CAPSULE)
BOX3D_SHAPE_CREATE(cylinder_shape_create, PS3DE::SHAPE_CYLINDER)
BOX3D_SHAPE_CREATE(convex_polygon_shape_create, PS3DE::SHAPE_CONVEX_POLYGON)
BOX3D_SHAPE_CREATE(concave_polygon_shape_create, PS3DE::SHAPE_CONCAVE_POLYGON)
BOX3D_SHAPE_CREATE(heightmap_shape_create, PS3DE::SHAPE_HEIGHTMAP)

#undef BOX3D_SHAPE_CREATE

RID Box3DPhysicsServer3D::custom_shape_create() {
	ERR_FAIL_V_MSG(RID(), "Box3D physics: custom shapes are not supported.");
}

void Box3DPhysicsServer3D::shape_set_data(RID p_shape, const Variant &p_data) {
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	shape->set_data(p_data);
	_shape_data_changed(shape);
}

void Box3DPhysicsServer3D::shape_set_custom_solver_bias(RID p_shape, real_t p_bias) {
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	if (!Math::is_zero_approx(p_bias)) {
		WARN_PRINT_ONCE("Box3D physics: custom solver bias is not supported. Any such value will be ignored.");
	}
	shape->solver_bias = p_bias;
}

PS3DE::ShapeType Box3DPhysicsServer3D::shape_get_type(RID p_shape) const {
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL_V(shape, PS3DE::SHAPE_CUSTOM);
	return shape->type;
}

Variant Box3DPhysicsServer3D::shape_get_data(RID p_shape) const {
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL_V(shape, Variant());
	return shape->get_data();
}

void Box3DPhysicsServer3D::shape_set_margin(RID p_shape, real_t p_margin) {
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	shape->margin = p_margin;
}

real_t Box3DPhysicsServer3D::shape_get_margin(RID p_shape) const {
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL_V(shape, 0.0);
	return shape->margin;
}

real_t Box3DPhysicsServer3D::shape_get_custom_solver_bias(RID p_shape) const {
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL_V(shape, 0.0);
	return shape->solver_bias;
}

/* SPACE API */

RID Box3DPhysicsServer3D::space_create() {
	Box3DSpace3D *space = memnew(Box3DSpace3D(this));
	const RID space_rid = space_owner.make_rid(space);
	space->rid = space_rid;

	Box3DArea3D *default_area = memnew(Box3DArea3D);
	const RID area_rid = area_owner.make_rid(default_area);
	default_area->rid = area_rid;
	space->default_area = default_area;
	objects.insert(default_area);

	default_area->set_space(space);

	return space_rid;
}

void Box3DPhysicsServer3D::space_set_active(RID p_space, bool p_active) {
	Box3DSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);

	space->active = p_active;
	if (p_active) {
		active_spaces.insert(space);
	} else {
		active_spaces.erase(space);
	}
}

bool Box3DPhysicsServer3D::space_is_active(RID p_space) const {
	Box3DSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, false);
	return space->active;
}

void Box3DPhysicsServer3D::space_set_param(RID p_space, PS3DE::SpaceParameter p_param, real_t p_value) {
	Box3DSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);
	space->set_param(p_param, p_value);
}

real_t Box3DPhysicsServer3D::space_get_param(RID p_space, PS3DE::SpaceParameter p_param) const {
	Box3DSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, 0.0);
	return space->get_param(p_param);
}

PhysicsDirectSpaceState3D *Box3DPhysicsServer3D::space_get_direct_state(RID p_space) {
	Box3DSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, nullptr);

	ERR_FAIL_COND_V_MSG((on_separate_thread && !doing_sync) || space->stepping, nullptr, "Box3D physics: space state is inaccessible right now, wait for iteration or physics process notification.");
	return space->get_direct_state();
}

void Box3DPhysicsServer3D::space_set_debug_contacts(RID p_space, int p_max_contacts) {
	Box3DSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);
	space->debug_contacts_max = p_max_contacts;
	if (p_max_contacts <= 0) {
		space->debug_contacts.clear();
	}
}

Vector<Vector3> Box3DPhysicsServer3D::space_get_contacts(RID p_space) const {
	Box3DSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, Vector<Vector3>());
	return space->debug_contacts;
}

int Box3DPhysicsServer3D::space_get_contact_count(RID p_space) const {
	Box3DSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, 0);
	return space->debug_contacts.size();
}

/* AREA API */

RID Box3DPhysicsServer3D::area_create() {
	Box3DArea3D *area = memnew(Box3DArea3D);
	const RID rid = area_owner.make_rid(area);
	area->rid = rid;
	objects.insert(area);
	return rid;
}

void Box3DPhysicsServer3D::area_set_space(RID p_area, RID p_space) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	Box3DSpace3D *space = space_owner.get_or_null(p_space);
	area->set_space(space);
}

RID Box3DPhysicsServer3D::area_get_space(RID p_area) const {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, RID());
	return area->get_space() != nullptr ? area->get_space()->rid : RID();
}

void Box3DPhysicsServer3D::area_add_shape(RID p_area, RID p_shape, const Transform3D &p_transform, bool p_disabled) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	area->add_shape(p_shape, shape, p_transform, p_disabled);
}

void Box3DPhysicsServer3D::area_set_shape(RID p_area, int p_shape_idx, RID p_shape) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	area->set_shape(p_shape_idx, p_shape, shape);
}

void Box3DPhysicsServer3D::area_set_shape_transform(RID p_area, int p_shape_idx, const Transform3D &p_transform) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_shape_transform(p_shape_idx, p_transform);
}

int Box3DPhysicsServer3D::area_get_shape_count(RID p_area) const {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->get_shape_count();
}

RID Box3DPhysicsServer3D::area_get_shape(RID p_area, int p_shape_idx) const {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, RID());
	ERR_FAIL_INDEX_V(p_shape_idx, area->get_shape_count(), RID());
	return area->shape_instances[p_shape_idx]->shape_rid;
}

Transform3D Box3DPhysicsServer3D::area_get_shape_transform(RID p_area, int p_shape_idx) const {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, Transform3D());
	ERR_FAIL_INDEX_V(p_shape_idx, area->get_shape_count(), Transform3D());
	return area->shape_instances[p_shape_idx]->local_transform;
}

void Box3DPhysicsServer3D::area_remove_shape(RID p_area, int p_shape_idx) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->remove_shape(p_shape_idx);
}

void Box3DPhysicsServer3D::area_clear_shapes(RID p_area) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->clear_shapes();
}

void Box3DPhysicsServer3D::area_set_shape_disabled(RID p_area, int p_shape_idx, bool p_disabled) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_shape_disabled(p_shape_idx, p_disabled);
}

void Box3DPhysicsServer3D::area_attach_object_instance_id(RID p_area, ObjectID p_id) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	if (area == nullptr) {
		// `World3D` uses the space RID to configure its default area.
		Box3DSpace3D *space = space_owner.get_or_null(p_area);
		ERR_FAIL_NULL(space);
		ERR_FAIL_NULL(space->default_area);
		area = space->default_area;
	}
	area->instance_id = p_id;
}

ObjectID Box3DPhysicsServer3D::area_get_object_instance_id(RID p_area) const {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	if (area == nullptr) {
		Box3DSpace3D *space = space_owner.get_or_null(p_area);
		ERR_FAIL_NULL_V(space, ObjectID());
		ERR_FAIL_NULL_V(space->default_area, ObjectID());
		area = space->default_area;
	}
	return area->instance_id;
}

void Box3DPhysicsServer3D::area_set_param(RID p_area, PS3DE::AreaParameter p_param, const Variant &p_value) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	if (area == nullptr) {
		Box3DSpace3D *space = space_owner.get_or_null(p_area);
		ERR_FAIL_NULL(space);
		ERR_FAIL_NULL(space->default_area);
		area = space->default_area;
	}
	area->set_param(p_param, p_value);
}

void Box3DPhysicsServer3D::area_set_transform(RID p_area, const Transform3D &p_transform) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->update_transform(p_transform);
}

Variant Box3DPhysicsServer3D::area_get_param(RID p_area, PS3DE::AreaParameter p_param) const {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	if (area == nullptr) {
		Box3DSpace3D *space = space_owner.get_or_null(p_area);
		ERR_FAIL_NULL_V(space, Variant());
		ERR_FAIL_NULL_V(space->default_area, Variant());
		area = space->default_area;
	}
	return area->get_param(p_param);
}

Transform3D Box3DPhysicsServer3D::area_get_transform(RID p_area) const {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, Transform3D());
	return area->get_transform();
}

void Box3DPhysicsServer3D::area_set_collision_layer(RID p_area, uint32_t p_layer) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_collision_layer(p_layer);
}

uint32_t Box3DPhysicsServer3D::area_get_collision_layer(RID p_area) const {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->collision_layer;
}

void Box3DPhysicsServer3D::area_set_collision_mask(RID p_area, uint32_t p_mask) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_collision_mask(p_mask);
}

uint32_t Box3DPhysicsServer3D::area_get_collision_mask(RID p_area) const {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->collision_mask;
}

void Box3DPhysicsServer3D::area_set_monitorable(RID p_area, bool p_monitorable) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->monitorable = p_monitorable;
}

void Box3DPhysicsServer3D::area_set_monitor_callback(RID p_area, const Callable &p_callback) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_monitor_callback(p_callback);
}

void Box3DPhysicsServer3D::area_set_area_monitor_callback(RID p_area, const Callable &p_callback) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_area_monitor_callback(p_callback);
}

void Box3DPhysicsServer3D::area_set_ray_pickable(RID p_area, bool p_enable) {
	Box3DArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->ray_pickable = p_enable;
}

/* BODY API */

RID Box3DPhysicsServer3D::body_create() {
	Box3DBody3D *body = memnew(Box3DBody3D);
	const RID rid = body_owner.make_rid(body);
	body->rid = rid;
	objects.insert(body);
	return rid;
}

void Box3DPhysicsServer3D::body_set_space(RID p_body, RID p_space) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	Box3DSpace3D *space = space_owner.get_or_null(p_space);

	// Destroying the native body also destroys its native joints; make sure our joint
	// objects don't keep stale ids around.
	for (Box3DJoint3D *joint : joints) {
		if (joint->body_a == body || joint->body_b == body) {
			joint->destroy();
		}
	}

	body->set_space(space);
	_rebuild_joints_for_body(body);
}

RID Box3DPhysicsServer3D::body_get_space(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	return body->get_space() != nullptr ? body->get_space()->rid : RID();
}

void Box3DPhysicsServer3D::body_set_mode(RID p_body, PS3DE::BodyMode p_mode) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_mode(p_mode);
}

PS3DE::BodyMode Box3DPhysicsServer3D::body_get_mode(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, PS3DE::BODY_MODE_STATIC);
	return body->mode;
}

void Box3DPhysicsServer3D::body_add_shape(RID p_body, RID p_shape, const Transform3D &p_transform, bool p_disabled) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	body->add_shape(p_shape, shape, p_transform, p_disabled);
	_rebuild_joints_for_body(body);
}

void Box3DPhysicsServer3D::body_set_shape(RID p_body, int p_shape_idx, RID p_shape) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	Box3DShape3D *shape = get_shape(p_shape);
	ERR_FAIL_NULL(shape);
	body->set_shape(p_shape_idx, p_shape, shape);
	_rebuild_joints_for_body(body);
}

void Box3DPhysicsServer3D::body_set_shape_transform(RID p_body, int p_shape_idx, const Transform3D &p_transform) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_shape_transform(p_shape_idx, p_transform);
}

int Box3DPhysicsServer3D::body_get_shape_count(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_shape_count();
}

RID Box3DPhysicsServer3D::body_get_shape(RID p_body, int p_shape_idx) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	ERR_FAIL_INDEX_V(p_shape_idx, body->get_shape_count(), RID());
	return body->shape_instances[p_shape_idx]->shape_rid;
}

Transform3D Box3DPhysicsServer3D::body_get_shape_transform(RID p_body, int p_shape_idx) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Transform3D());
	ERR_FAIL_INDEX_V(p_shape_idx, body->get_shape_count(), Transform3D());
	return body->shape_instances[p_shape_idx]->local_transform;
}

void Box3DPhysicsServer3D::body_remove_shape(RID p_body, int p_shape_idx) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->remove_shape(p_shape_idx);
	_rebuild_joints_for_body(body);
}

void Box3DPhysicsServer3D::body_clear_shapes(RID p_body) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->clear_shapes();
	_rebuild_joints_for_body(body);
}

void Box3DPhysicsServer3D::body_set_shape_disabled(RID p_body, int p_shape_idx, bool p_disabled) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_shape_disabled(p_shape_idx, p_disabled);
}

void Box3DPhysicsServer3D::body_attach_object_instance_id(RID p_body, ObjectID p_id) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	if (body == nullptr) {
		body = soft_body_owner.get_or_null(p_body);
	}
	ERR_FAIL_NULL(body);
	body->instance_id = p_id;
}

ObjectID Box3DPhysicsServer3D::body_get_object_instance_id(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, ObjectID());
	return body->instance_id;
}

void Box3DPhysicsServer3D::body_set_enable_continuous_collision_detection(RID p_body, bool p_enable) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->ccd = p_enable;
	if (body->body_id.index1 > 0) {
		b3Body_SetBullet(body->body_id, p_enable);
	}
}

bool Box3DPhysicsServer3D::body_is_continuous_collision_detection_enabled(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->ccd;
}

void Box3DPhysicsServer3D::body_set_collision_layer(RID p_body, uint32_t p_layer) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_layer(p_layer);
}

uint32_t Box3DPhysicsServer3D::body_get_collision_layer(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_layer;
}

void Box3DPhysicsServer3D::body_set_collision_mask(RID p_body, uint32_t p_mask) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_mask(p_mask);
}

uint32_t Box3DPhysicsServer3D::body_get_collision_mask(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_mask;
}

void Box3DPhysicsServer3D::body_set_collision_priority(RID p_body, real_t p_priority) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->collision_priority = p_priority;
}

real_t Box3DPhysicsServer3D::body_get_collision_priority(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->collision_priority;
}

void Box3DPhysicsServer3D::body_set_user_flags(RID p_body, uint32_t p_flags) {
	ERR_FAIL_NULL(body_owner.get_or_null(p_body));
	WARN_PRINT_ONCE("Box3D physics: custom body user flags are not supported. Any such value will be ignored.");
}

uint32_t Box3DPhysicsServer3D::body_get_user_flags(RID p_body) const {
	return 0;
}

void Box3DPhysicsServer3D::body_set_param(RID p_body, PS3DE::BodyParameter p_param, const Variant &p_value) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_param(p_param, p_value);
}

Variant Box3DPhysicsServer3D::body_get_param(RID p_body, PS3DE::BodyParameter p_param) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	return body->get_param(p_param);
}

void Box3DPhysicsServer3D::body_reset_mass_properties(RID p_body) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->reset_mass_properties();
}

void Box3DPhysicsServer3D::body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_state(p_state, p_variant);
}

Variant Box3DPhysicsServer3D::body_get_state(RID p_body, PS3DE::BodyState p_state) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	return body->get_state(p_state);
}

void Box3DPhysicsServer3D::body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_impulse(p_impulse);
}

void Box3DPhysicsServer3D::body_apply_impulse(RID p_body, const Vector3 &p_impulse, const Vector3 &p_position) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_impulse(p_impulse, p_position);
}

void Box3DPhysicsServer3D::body_apply_torque_impulse(RID p_body, const Vector3 &p_impulse) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_torque_impulse(p_impulse);
}

void Box3DPhysicsServer3D::body_apply_central_force(RID p_body, const Vector3 &p_force) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_force(p_force);
}

void Box3DPhysicsServer3D::body_apply_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_force(p_force, p_position);
}

void Box3DPhysicsServer3D::body_apply_torque(RID p_body, const Vector3 &p_torque) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_torque(p_torque);
}

void Box3DPhysicsServer3D::body_add_constant_central_force(RID p_body, const Vector3 &p_force) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
}

void Box3DPhysicsServer3D::body_add_constant_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
	body->constant_torque += p_position.cross(p_force);
}

void Box3DPhysicsServer3D::body_add_constant_torque(RID p_body, const Vector3 &p_torque) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_torque += p_torque;
}

void Box3DPhysicsServer3D::body_set_constant_force(RID p_body, const Vector3 &p_force) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_force = p_force;
}

Vector3 Box3DPhysicsServer3D::body_get_constant_force(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->constant_force;
}

void Box3DPhysicsServer3D::body_set_constant_torque(RID p_body, const Vector3 &p_torque) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_torque = p_torque;
}

Vector3 Box3DPhysicsServer3D::body_get_constant_torque(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->constant_torque;
}

void Box3DPhysicsServer3D::body_set_axis_velocity(RID p_body, const Vector3 &p_axis_velocity) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_axis_velocity(p_axis_velocity);
}

void Box3DPhysicsServer3D::body_set_axis_lock(RID p_body, PS3DE::BodyAxis p_axis, bool p_lock) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_axis_lock(p_axis, p_lock);
}

bool Box3DPhysicsServer3D::body_is_axis_locked(RID p_body, PS3DE::BodyAxis p_axis) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->is_axis_locked(p_axis);
}

void Box3DPhysicsServer3D::body_add_collision_exception(RID p_body, RID p_body_b) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->add_exception(p_body_b);
}

void Box3DPhysicsServer3D::body_remove_collision_exception(RID p_body, RID p_body_b) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->remove_exception(p_body_b);
}

void Box3DPhysicsServer3D::body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	ERR_FAIL_NULL(p_exceptions);
	for (const RID &rid : body->collision_exceptions) {
		p_exceptions->push_back(rid);
	}
}

void Box3DPhysicsServer3D::body_set_max_contacts_reported(RID p_body, int p_contacts) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->max_contacts_reported = CLAMP(p_contacts, 0, PS3DC::MAX_CONTACTS_REPORTED_3D_MAX);
}

int Box3DPhysicsServer3D::body_get_max_contacts_reported(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->max_contacts_reported;
}

void Box3DPhysicsServer3D::body_set_contacts_reported_depth_threshold(RID p_body, real_t p_threshold) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->contacts_reported_depth_threshold = p_threshold;
}

real_t Box3DPhysicsServer3D::body_get_contacts_reported_depth_threshold(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->contacts_reported_depth_threshold;
}

void Box3DPhysicsServer3D::body_set_omit_force_integration(RID p_body, bool p_omit) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->omit_force_integration = p_omit;
}

bool Box3DPhysicsServer3D::body_is_omitting_force_integration(RID p_body) const {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->omit_force_integration;
}

void Box3DPhysicsServer3D::body_set_state_sync_callback(RID p_body, const Callable &p_callable) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->state_sync_callback = p_callable;
	body->query_pending = true;
}

void Box3DPhysicsServer3D::body_set_force_integration_callback(RID p_body, const Callable &p_callable, const Variant &p_udata) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->force_integration_callback = p_callable;
	body->force_integration_userdata = p_udata;
	body->query_pending = true;
}

void Box3DPhysicsServer3D::body_set_ray_pickable(RID p_body, bool p_enable) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->ray_pickable = p_enable;
}

PhysicsDirectBodyState3D *Box3DPhysicsServer3D::body_get_direct_state(RID p_body) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_COND_V_MSG((on_separate_thread && !doing_sync), nullptr, "Box3D physics: body state is inaccessible right now, wait for iteration or physics process notification.");
	if (body == nullptr || body->get_space() == nullptr) {
		return nullptr;
	}
	ERR_FAIL_COND_V_MSG(body->get_space()->stepping, nullptr, "Box3D physics: body state is inaccessible right now, wait for iteration or physics process notification.");
	return body->get_direct_state();
}

bool Box3DPhysicsServer3D::body_test_motion(RID p_body, const PS3DT::MotionParameters &p_parameters, PS3DT::MotionResult *r_result) {
	Box3DBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_COND_V_MSG(body == nullptr, false, "Box3D physics: `body_test_motion` was called with an invalid body RID.");
	ERR_FAIL_COND_V_MSG(body->get_space() == nullptr, false, "Box3D physics: `body_test_motion` was called on a body that is not in a space.");
	return box3d_body_test_motion(this, body, p_parameters, r_result);
}

/* SOFT BODY */

RID Box3DPhysicsServer3D::soft_body_create() {
	Box3DBody3D *body = memnew(Box3DBody3D);
	body->mode = PS3DE::BODY_MODE_STATIC;
	const RID rid = soft_body_owner.make_rid(body);
	body->rid = rid;
	return rid;
}

void Box3DPhysicsServer3D::soft_body_update_rendering_server(RID p_body, RequiredParam<PhysicsServer3DRenderingServerHandler> p_rendering_server_handler) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported. `SoftBody3D` will not be simulated.");
}

void Box3DPhysicsServer3D::soft_body_set_space(RID p_body, RID p_space) {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_space(space_owner.get_or_null(p_space));
}

RID Box3DPhysicsServer3D::soft_body_get_space(RID p_body) const {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	return body->get_space() != nullptr ? body->get_space()->rid : RID();
}

void Box3DPhysicsServer3D::soft_body_set_mesh(RID p_body, RID p_mesh) {
	ERR_FAIL_NULL(soft_body_owner.get_or_null(p_body));
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported. `SoftBody3D` will not be simulated.");
}

AABB Box3DPhysicsServer3D::soft_body_get_bounds(RID p_body) const {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, AABB());

	AABB bounds;
	bool found = false;
	for (const Box3DShapeInstance *instance : body->shape_instances) {
		if (instance->shape == nullptr) {
			continue;
		}
		AABB shape_bounds = instance->local_transform.xform(instance->shape->get_local_aabb());
		if (!found) {
			bounds = shape_bounds;
			found = true;
		} else {
			bounds.merge_with(shape_bounds);
		}
	}
	if (!found) {
		return AABB();
	}
	return body->get_transform().xform(bounds);
}

void Box3DPhysicsServer3D::soft_body_set_collision_layer(RID p_body, uint32_t p_layer) {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_layer(p_layer);
}

uint32_t Box3DPhysicsServer3D::soft_body_get_collision_layer(RID p_body) const {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_layer;
}

void Box3DPhysicsServer3D::soft_body_set_collision_mask(RID p_body, uint32_t p_mask) {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_mask(p_mask);
}

uint32_t Box3DPhysicsServer3D::soft_body_get_collision_mask(RID p_body) const {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_mask;
}

void Box3DPhysicsServer3D::soft_body_add_collision_exception(RID p_body, RID p_body_b) {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->add_exception(p_body_b);
}

void Box3DPhysicsServer3D::soft_body_remove_collision_exception(RID p_body, RID p_body_b) {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->remove_exception(p_body_b);
}

void Box3DPhysicsServer3D::soft_body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	ERR_FAIL_NULL(p_exceptions);
	for (const RID &rid : body->collision_exceptions) {
		p_exceptions->push_back(rid);
	}
}

void Box3DPhysicsServer3D::soft_body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_state(p_state, p_variant);
}

Variant Box3DPhysicsServer3D::soft_body_get_state(RID p_body, PS3DE::BodyState p_state) const {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	return body->get_state(p_state);
}

void Box3DPhysicsServer3D::soft_body_set_transform(RID p_body, const Transform3D &p_transform) {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_state(PS3DE::BODY_STATE_TRANSFORM, p_transform);
}

void Box3DPhysicsServer3D::soft_body_set_ray_pickable(RID p_body, bool p_enable) {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->ray_pickable = p_enable;
}

void Box3DPhysicsServer3D::soft_body_set_simulation_precision(RID p_body, int p_simulation_precision) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

int Box3DPhysicsServer3D::soft_body_get_simulation_precision(RID p_body) const {
	return 0;
}

void Box3DPhysicsServer3D::soft_body_set_total_mass(RID p_body, real_t p_total_mass) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

real_t Box3DPhysicsServer3D::soft_body_get_total_mass(RID p_body) const {
	return 0.0;
}

void Box3DPhysicsServer3D::soft_body_set_linear_stiffness(RID p_body, real_t p_stiffness) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

real_t Box3DPhysicsServer3D::soft_body_get_linear_stiffness(RID p_body) const {
	return 0.0;
}

void Box3DPhysicsServer3D::soft_body_set_shrinking_factor(RID p_body, real_t p_shrinking_factor) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

real_t Box3DPhysicsServer3D::soft_body_get_shrinking_factor(RID p_body) const {
	return 0.0;
}

void Box3DPhysicsServer3D::soft_body_set_pressure_coefficient(RID p_body, real_t p_pressure_coefficient) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

real_t Box3DPhysicsServer3D::soft_body_get_pressure_coefficient(RID p_body) const {
	return 0.0;
}

void Box3DPhysicsServer3D::soft_body_set_damping_coefficient(RID p_body, real_t p_damping_coefficient) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

real_t Box3DPhysicsServer3D::soft_body_get_damping_coefficient(RID p_body) const {
	return 0.0;
}

void Box3DPhysicsServer3D::soft_body_set_drag_coefficient(RID p_body, real_t p_drag_coefficient) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

real_t Box3DPhysicsServer3D::soft_body_get_drag_coefficient(RID p_body) const {
	return 0.0;
}

void Box3DPhysicsServer3D::soft_body_move_point(RID p_body, int p_point_index, const Vector3 &p_global_position) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

Vector3 Box3DPhysicsServer3D::soft_body_get_point_global_position(RID p_body, int p_point_index) const {
	Box3DBody3D *body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->get_transform().origin;
}

void Box3DPhysicsServer3D::soft_body_apply_point_impulse(RID p_body, int p_point_index, const Vector3 &p_impulse) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

void Box3DPhysicsServer3D::soft_body_apply_point_force(RID p_body, int p_point_index, const Vector3 &p_force) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

void Box3DPhysicsServer3D::soft_body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

void Box3DPhysicsServer3D::soft_body_apply_central_force(RID p_body, const Vector3 &p_force) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

void Box3DPhysicsServer3D::soft_body_remove_all_pinned_points(RID p_body) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

void Box3DPhysicsServer3D::soft_body_pin_point(RID p_body, int p_point_index, bool p_pin) {
	WARN_PRINT_ONCE("Box3D physics: soft bodies are not supported.");
}

bool Box3DPhysicsServer3D::soft_body_is_point_pinned(RID p_body, int p_point_index) const {
	return false;
}

/* JOINT API */

RID Box3DPhysicsServer3D::joint_create() {
	Box3DJoint3D *joint = memnew(Box3DJoint3D);
	const RID rid = joint_owner.make_rid(joint);
	joint->rid = rid;
	joints.insert(joint);
	return rid;
}

void Box3DPhysicsServer3D::joint_clear(RID p_joint) {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);

	joint->destroy();
	joint->type = PS3DE::JOINT_TYPE_MAX;
	joint->body_a = nullptr;
	joint->body_b = nullptr;
	joint->frame_a = Transform3D();
	joint->frame_b = Transform3D();
	joint->pin_a = Vector3();
	joint->pin_b = Vector3();
}

PS3DE::JointType Box3DPhysicsServer3D::joint_get_type(RID p_joint) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, PS3DE::JOINT_TYPE_MAX);
	return joint->type;
}

void Box3DPhysicsServer3D::joint_set_solver_priority(RID p_joint, int p_priority) {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->solver_priority = p_priority;
}

int Box3DPhysicsServer3D::joint_get_solver_priority(RID p_joint) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0);
	return joint->solver_priority;
}

void Box3DPhysicsServer3D::joint_disable_collisions_between_bodies(RID p_joint, bool p_disable) {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->disabled_collisions = p_disable;
	if (b3Joint_IsValid(joint->joint_id)) {
		b3Joint_SetCollideConnected(joint->joint_id, !p_disable);
	}
}

bool Box3DPhysicsServer3D::joint_is_disabled_collisions_between_bodies(RID p_joint) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	return joint->disabled_collisions;
}

#define BOX3D_JOINT_GET(m_rid)                                     \
	Box3DJoint3D *joint = joint_owner.get_or_null(m_rid);          \
	ERR_FAIL_NULL(joint)

void Box3DPhysicsServer3D::joint_make_pin(RID p_joint, RID p_body_A, const Vector3 &p_local_A, RID p_body_B, const Vector3 &p_local_B) {
	BOX3D_JOINT_GET(p_joint);
	Box3DBody3D *body_a = body_owner.get_or_null(p_body_A);
	Box3DBody3D *body_b = body_owner.get_or_null(p_body_B);
	ERR_FAIL_COND_MSG(body_a == nullptr && body_b == nullptr, "Box3D physics: a joint requires at least one valid body.");
	ERR_FAIL_COND_MSG(body_a != nullptr && body_a == body_b, "Box3D physics: a joint requires two different bodies.");

	joint->destroy();
	joint->type = PS3DE::JOINT_TYPE_PIN;
	joint->body_a = body_a;
	joint->body_b = body_b;
	joint->pin_a = p_local_A;
	joint->pin_b = p_local_B;
	joint->rebuild();
}

void Box3DPhysicsServer3D::pin_joint_set_param(RID p_joint, PS3DE::PinJointParam p_param, real_t p_value) {
	BOX3D_JOINT_GET(p_joint);
	WARN_PRINT_ONCE("Box3D physics: pin joint bias/damping/impulse clamp are not supported by Box3D.");
}

real_t Box3DPhysicsServer3D::pin_joint_get_param(RID p_joint, PS3DE::PinJointParam p_param) const {
	return 0.0;
}

void Box3DPhysicsServer3D::pin_joint_set_local_a(RID p_joint, const Vector3 &p_A) {
	BOX3D_JOINT_GET(p_joint);
	joint->pin_a = p_A;
	joint->rebuild();
}

Vector3 Box3DPhysicsServer3D::pin_joint_get_local_a(RID p_joint) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, Vector3());
	return joint->pin_a;
}

void Box3DPhysicsServer3D::pin_joint_set_local_b(RID p_joint, const Vector3 &p_B) {
	BOX3D_JOINT_GET(p_joint);
	joint->pin_b = p_B;
	joint->rebuild();
}

Vector3 Box3DPhysicsServer3D::pin_joint_get_local_b(RID p_joint) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, Vector3());
	return joint->pin_b;
}

void Box3DPhysicsServer3D::joint_make_hinge(RID p_joint, RID p_body_A, const Transform3D &p_hinge_A, RID p_body_B, const Transform3D &p_hinge_B) {
	BOX3D_JOINT_GET(p_joint);
	Box3DBody3D *body_a = body_owner.get_or_null(p_body_A);
	Box3DBody3D *body_b = body_owner.get_or_null(p_body_B);
	ERR_FAIL_COND_MSG(body_a == nullptr && body_b == nullptr, "Box3D physics: a joint requires at least one valid body.");
	ERR_FAIL_COND_MSG(body_a != nullptr && body_a == body_b, "Box3D physics: a joint requires two different bodies.");

	joint->destroy();
	joint->type = PS3DE::JOINT_TYPE_HINGE;
	joint->body_a = body_a;
	joint->body_b = body_b;
	joint->frame_a = p_hinge_A;
	joint->frame_b = p_hinge_B;
	joint->rebuild();
}

void Box3DPhysicsServer3D::joint_make_hinge_simple(RID p_joint, RID p_body_A, const Vector3 &p_pivot_A, const Vector3 &p_axis_A, RID p_body_B, const Vector3 &p_pivot_B, const Vector3 &p_axis_B) {
	const Basis basis_a = Basis(Quaternion(Vector3(0, 0, 1), p_axis_A.normalized()));
	const Basis basis_b = Basis(Quaternion(Vector3(0, 0, 1), p_axis_B.normalized()));
	joint_make_hinge(p_joint, p_body_A, Transform3D(basis_a, p_pivot_A), p_body_B, Transform3D(basis_b, p_pivot_B));
}

void Box3DPhysicsServer3D::hinge_joint_set_param(RID p_joint, PS3DE::HingeJointParam p_param, real_t p_value) {
	BOX3D_JOINT_GET(p_joint);
	ERR_FAIL_INDEX(p_param, (int)PS3DE::HINGE_JOINT_MAX);
	joint->hinge_params[p_param] = p_value;

	if (!b3Joint_IsValid(joint->joint_id)) {
		return;
	}

	switch (p_param) {
		case PS3DE::HINGE_JOINT_LIMIT_LOWER:
			b3RevoluteJoint_SetLimits(joint->joint_id, (float)p_value, (float)joint->hinge_params[PS3DE::HINGE_JOINT_LIMIT_UPPER]);
			break;
		case PS3DE::HINGE_JOINT_LIMIT_UPPER:
			b3RevoluteJoint_SetLimits(joint->joint_id, (float)joint->hinge_params[PS3DE::HINGE_JOINT_LIMIT_LOWER], (float)p_value);
			break;
		case PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY:
			b3RevoluteJoint_SetMotorSpeed(joint->joint_id, (float)p_value);
			break;
		case PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE:
			b3RevoluteJoint_SetMaxMotorTorque(joint->joint_id, (float)p_value);
			break;
		default:
			WARN_PRINT_ONCE("Box3D physics: hinge joint bias/limit softness/relaxation are not supported by Box3D.");
			break;
	}
}

real_t Box3DPhysicsServer3D::hinge_joint_get_param(RID p_joint, PS3DE::HingeJointParam p_param) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_INDEX_V(p_param, (int)PS3DE::HINGE_JOINT_MAX, 0.0);
	return joint->hinge_params[p_param];
}

void Box3DPhysicsServer3D::hinge_joint_set_flag(RID p_joint, PS3DE::HingeJointFlag p_flag, bool p_enabled) {
	BOX3D_JOINT_GET(p_joint);
	ERR_FAIL_INDEX(p_flag, (int)PS3DE::HINGE_JOINT_FLAG_MAX);
	joint->hinge_flags[p_flag] = p_enabled;

	if (!b3Joint_IsValid(joint->joint_id)) {
		return;
	}

	switch (p_flag) {
		case PS3DE::HINGE_JOINT_FLAG_USE_LIMIT:
			b3RevoluteJoint_EnableLimit(joint->joint_id, p_enabled);
			break;
		case PS3DE::HINGE_JOINT_FLAG_ENABLE_MOTOR:
			b3RevoluteJoint_EnableMotor(joint->joint_id, p_enabled);
			break;
		default:
			break;
	}
}

bool Box3DPhysicsServer3D::hinge_joint_get_flag(RID p_joint, PS3DE::HingeJointFlag p_flag) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	ERR_FAIL_INDEX_V(p_flag, (int)PS3DE::HINGE_JOINT_FLAG_MAX, false);
	return joint->hinge_flags[p_flag];
}

void Box3DPhysicsServer3D::joint_make_slider(RID p_joint, RID p_body_A, const Transform3D &p_local_frame_A, RID p_body_B, const Transform3D &p_local_frame_B) {
	BOX3D_JOINT_GET(p_joint);
	Box3DBody3D *body_a = body_owner.get_or_null(p_body_A);
	Box3DBody3D *body_b = body_owner.get_or_null(p_body_B);
	ERR_FAIL_COND_MSG(body_a == nullptr && body_b == nullptr, "Box3D physics: a joint requires at least one valid body.");
	ERR_FAIL_COND_MSG(body_a != nullptr && body_a == body_b, "Box3D physics: a joint requires two different bodies.");

	joint->destroy();
	joint->type = PS3DE::JOINT_TYPE_SLIDER;
	joint->body_a = body_a;
	joint->body_b = body_b;
	joint->frame_a = p_local_frame_A;
	joint->frame_b = p_local_frame_B;
	joint->rebuild();
}

void Box3DPhysicsServer3D::slider_joint_set_param(RID p_joint, PS3DE::SliderJointParam p_param, real_t p_value) {
	BOX3D_JOINT_GET(p_joint);
	ERR_FAIL_INDEX(p_param, (int)PS3DE::SLIDER_JOINT_MAX);
	joint->slider_params[p_param] = p_value;

	if (!b3Joint_IsValid(joint->joint_id)) {
		return;
	}

	switch (p_param) {
		case PS3DE::SLIDER_JOINT_LINEAR_LIMIT_LOWER:
			b3PrismaticJoint_SetLimits(joint->joint_id, (float)p_value, (float)joint->slider_params[PS3DE::SLIDER_JOINT_LINEAR_LIMIT_UPPER]);
			break;
		case PS3DE::SLIDER_JOINT_LINEAR_LIMIT_UPPER:
			b3PrismaticJoint_SetLimits(joint->joint_id, (float)joint->slider_params[PS3DE::SLIDER_JOINT_LINEAR_LIMIT_LOWER], (float)p_value);
			break;
		default:
			WARN_PRINT_ONCE("Box3D physics: slider joint softness/restitution/damping and angular parameters are not supported by Box3D.");
			break;
	}
}

real_t Box3DPhysicsServer3D::slider_joint_get_param(RID p_joint, PS3DE::SliderJointParam p_param) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_INDEX_V(p_param, (int)PS3DE::SLIDER_JOINT_MAX, 0.0);
	return joint->slider_params[p_param];
}

void Box3DPhysicsServer3D::joint_make_cone_twist(RID p_joint, RID p_body_A, const Transform3D &p_local_frame_A, RID p_body_B, const Transform3D &p_local_frame_B) {
	BOX3D_JOINT_GET(p_joint);
	Box3DBody3D *body_a = body_owner.get_or_null(p_body_A);
	Box3DBody3D *body_b = body_owner.get_or_null(p_body_B);
	ERR_FAIL_COND_MSG(body_a == nullptr && body_b == nullptr, "Box3D physics: a joint requires at least one valid body.");
	ERR_FAIL_COND_MSG(body_a != nullptr && body_a == body_b, "Box3D physics: a joint requires two different bodies.");

	joint->destroy();
	joint->type = PS3DE::JOINT_TYPE_CONE_TWIST;
	joint->body_a = body_a;
	joint->body_b = body_b;
	joint->frame_a = p_local_frame_A;
	joint->frame_b = p_local_frame_B;
	joint->rebuild();
}

void Box3DPhysicsServer3D::cone_twist_joint_set_param(RID p_joint, PS3DE::ConeTwistJointParam p_param, real_t p_value) {
	BOX3D_JOINT_GET(p_joint);
	ERR_FAIL_INDEX(p_param, (int)PS3DE::CONE_TWIST_MAX);
	joint->cone_twist_params[p_param] = p_value;

	if (!b3Joint_IsValid(joint->joint_id)) {
		return;
	}

	switch (p_param) {
		case PS3DE::CONE_TWIST_JOINT_SWING_SPAN:
			b3SphericalJoint_EnableConeLimit(joint->joint_id, p_value > 0.0);
			if (p_value > 0.0) {
				b3SphericalJoint_SetConeLimit(joint->joint_id, (float)p_value);
			}
			break;
		case PS3DE::CONE_TWIST_JOINT_TWIST_SPAN:
			b3SphericalJoint_EnableTwistLimit(joint->joint_id, p_value > 0.0);
			if (p_value > 0.0) {
				b3SphericalJoint_SetTwistLimits(joint->joint_id, (float)(-p_value * 0.5), (float)(p_value * 0.5));
			}
			break;
		default:
			WARN_PRINT_ONCE("Box3D physics: cone twist joint bias/softness/relaxation are not supported by Box3D.");
			break;
	}
}

real_t Box3DPhysicsServer3D::cone_twist_joint_get_param(RID p_joint, PS3DE::ConeTwistJointParam p_param) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_INDEX_V(p_param, (int)PS3DE::CONE_TWIST_MAX, 0.0);
	return joint->cone_twist_params[p_param];
}

void Box3DPhysicsServer3D::joint_make_generic_6dof(RID p_joint, RID p_body_A, const Transform3D &p_local_frame_A, RID p_body_B, const Transform3D &p_local_frame_B) {
	BOX3D_JOINT_GET(p_joint);
	Box3DBody3D *body_a = body_owner.get_or_null(p_body_A);
	Box3DBody3D *body_b = body_owner.get_or_null(p_body_B);
	ERR_FAIL_COND_MSG(body_a == nullptr && body_b == nullptr, "Box3D physics: a joint requires at least one valid body.");
	ERR_FAIL_COND_MSG(body_a != nullptr && body_a == body_b, "Box3D physics: a joint requires two different bodies.");

	WARN_PRINT_ONCE("Box3D physics: generic 6-DOF joints are approximated by a free spherical joint. Linear/angular limits and motors are ignored.");

	joint->destroy();
	joint->type = PS3DE::JOINT_TYPE_6DOF;
	joint->body_a = body_a;
	joint->body_b = body_b;
	joint->frame_a = p_local_frame_A;
	joint->frame_b = p_local_frame_B;
	joint->rebuild();
}

void Box3DPhysicsServer3D::generic_6dof_joint_set_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param, real_t p_value) {
	BOX3D_JOINT_GET(p_joint);
	ERR_FAIL_INDEX(p_axis, 3);
	ERR_FAIL_INDEX(p_param, (int)PS3DE::G6DOF_JOINT_MAX);
	joint->generic_6dof_params[p_axis][p_param] = p_value;
}

real_t Box3DPhysicsServer3D::generic_6dof_joint_get_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	ERR_FAIL_INDEX_V(p_axis, 3, 0.0);
	ERR_FAIL_INDEX_V(p_param, (int)PS3DE::G6DOF_JOINT_MAX, 0.0);
	return joint->generic_6dof_params[p_axis][p_param];
}

void Box3DPhysicsServer3D::generic_6dof_joint_set_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag, bool p_enable) {
	BOX3D_JOINT_GET(p_joint);
	ERR_FAIL_INDEX(p_axis, 3);
	ERR_FAIL_INDEX(p_flag, (int)PS3DE::G6DOF_JOINT_FLAG_MAX);
	joint->generic_6dof_flags[p_axis][p_flag] = p_enable;
}

bool Box3DPhysicsServer3D::generic_6dof_joint_get_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	ERR_FAIL_INDEX_V(p_axis, 3, false);
	ERR_FAIL_INDEX_V(p_flag, (int)PS3DE::G6DOF_JOINT_FLAG_MAX, false);
	return joint->generic_6dof_flags[p_axis][p_flag];
}

void Box3DPhysicsServer3D::generic_6dof_joint_set_angular_target_rotation(RID p_joint, const Quaternion &p_target_rotation) {
	BOX3D_JOINT_GET(p_joint);
	joint->generic_6dof_target = p_target_rotation;
}

Quaternion Box3DPhysicsServer3D::generic_6dof_joint_get_angular_target_rotation(RID p_joint) const {
	Box3DJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, Quaternion());
	return joint->generic_6dof_target;
}

#undef BOX3D_JOINT_GET

/* MISC */

void Box3DPhysicsServer3D::_free_space(Box3DSpace3D *p_space) {
	ERR_FAIL_NULL(p_space);

	LocalVector<Box3DCollisionObject3D *> objects_in_space;
	objects_in_space.reserve(p_space->objects.size());
	for (Box3DCollisionObject3D *object : p_space->objects) {
		objects_in_space.push_back(object);
	}
	for (Box3DCollisionObject3D *object : objects_in_space) {
		object->set_space(nullptr);
	}

	if (p_space->default_area != nullptr) {
		_free_area(p_space->default_area);
		p_space->default_area = nullptr;
	}
	active_spaces.erase(p_space);
	space_owner.free(p_space->rid);
	memdelete(p_space);
}

void Box3DPhysicsServer3D::_free_area(Box3DArea3D *p_area) {
	ERR_FAIL_NULL(p_area);
	p_area->set_space(nullptr);
	objects.erase(p_area);
	area_owner.free(p_area->rid);
	memdelete(p_area);
}

void Box3DPhysicsServer3D::_free_body(Box3DBody3D *p_body) {
	ERR_FAIL_NULL(p_body);

	for (Box3DJoint3D *joint : joints) {
		if (joint->body_a == p_body) {
			joint->destroy();
			joint->body_a = nullptr;
		}
		if (joint->body_b == p_body) {
			joint->destroy();
			joint->body_b = nullptr;
		}
	}

	p_body->set_space(nullptr);
	objects.erase(p_body);
	body_owner.free(p_body->rid);
	memdelete(p_body);
}

void Box3DPhysicsServer3D::_free_soft_body(Box3DBody3D *p_soft_body) {
	ERR_FAIL_NULL(p_soft_body);
	p_soft_body->set_space(nullptr);
	soft_body_owner.free(p_soft_body->rid);
	memdelete(p_soft_body);
}

void Box3DPhysicsServer3D::_free_shape(Box3DShape3D *p_shape) {
	ERR_FAIL_NULL(p_shape);
	const RID shape_rid = p_shape->rid;
	for (Box3DCollisionObject3D *object : objects) {
		for (int i = object->get_shape_count() - 1; i >= 0; i--) {
			if (object->shape_instances[i]->shape == p_shape) {
				object->remove_shape(i);
			}
		}
	}
	shape_owner.free(shape_rid);
	memdelete(p_shape);
}

void Box3DPhysicsServer3D::_free_joint(Box3DJoint3D *p_joint) {
	ERR_FAIL_NULL(p_joint);
	p_joint->destroy();
	joints.erase(p_joint);
	joint_owner.free(p_joint->rid);
	memdelete(p_joint);
}

void Box3DPhysicsServer3D::free_rid(RID p_rid) {
	Box3DShape3D *shape = shape_owner.get_or_null(p_rid);
	if (shape != nullptr) {
		_free_shape(shape);
		return;
	}

	Box3DBody3D *body = body_owner.get_or_null(p_rid);
	if (body != nullptr) {
		_free_body(body);
		return;
	}

	Box3DJoint3D *joint = joint_owner.get_or_null(p_rid);
	if (joint != nullptr) {
		_free_joint(joint);
		return;
	}

	Box3DArea3D *area = area_owner.get_or_null(p_rid);
	if (area != nullptr) {
		_free_area(area);
		return;
	}

	Box3DBody3D *soft_body = soft_body_owner.get_or_null(p_rid);
	if (soft_body != nullptr) {
		_free_soft_body(soft_body);
		return;
	}

	Box3DSpace3D *space = space_owner.get_or_null(p_rid);
	if (space != nullptr) {
		_free_space(space);
		return;
	}

	ERR_FAIL_MSG("Box3D physics: failed to free RID. The specified RID has no owner.");
}

void Box3DPhysicsServer3D::set_active(bool p_active) {
	active = p_active;
}

void Box3DPhysicsServer3D::init() {
}

void Box3DPhysicsServer3D::step(real_t p_step) {
	if (!active) {
		return;
	}

	LocalVector<Box3DSpace3D *> spaces;
	for (Box3DSpace3D *space : active_spaces) {
		spaces.push_back(space);
	}
	for (Box3DSpace3D *space : spaces) {
		space->step(p_step);
	}
}

void Box3DPhysicsServer3D::sync() {
	doing_sync = true;
}

void Box3DPhysicsServer3D::flush_queries() {
	if (!active) {
		return;
	}

	flushing_queries = true;
	LocalVector<Box3DSpace3D *> spaces;
	for (Box3DSpace3D *space : active_spaces) {
		spaces.push_back(space);
	}
	for (Box3DSpace3D *space : spaces) {
		space->call_queries();
	}
	flushing_queries = false;
}

void Box3DPhysicsServer3D::end_sync() {
	doing_sync = false;
}

void Box3DPhysicsServer3D::finish() {
	for (const RID &rid : joint_owner.get_owned_list()) {
		_free_joint(joint_owner.get_or_null(rid));
	}
	for (const RID &rid : soft_body_owner.get_owned_list()) {
		_free_soft_body(soft_body_owner.get_or_null(rid));
	}
	for (const RID &rid : body_owner.get_owned_list()) {
		_free_body(body_owner.get_or_null(rid));
	}
	for (const RID &rid : area_owner.get_owned_list()) {
		_free_area(area_owner.get_or_null(rid));
	}
	for (const RID &rid : shape_owner.get_owned_list()) {
		Box3DShape3D *shape = shape_owner.get_or_null(rid);
		shape_owner.free(rid);
		memdelete(shape);
	}
	for (const RID &rid : space_owner.get_owned_list()) {
		_free_space(space_owner.get_or_null(rid));
	}
}

bool Box3DPhysicsServer3D::is_flushing_queries() const {
	return flushing_queries;
}

int Box3DPhysicsServer3D::get_process_info(PS3DE::ProcessInfo p_info) {
	int value = 0;
	switch (p_info) {
		case PS3DE::INFO_ACTIVE_OBJECTS:
			for (Box3DSpace3D *space : active_spaces) {
				value += space->get_active_body_count();
			}
			break;
		case PS3DE::INFO_COLLISION_PAIRS:
			for (Box3DSpace3D *space : active_spaces) {
				value += space->get_contact_count();
			}
			break;
		case PS3DE::INFO_ISLAND_COUNT:
			for (Box3DSpace3D *space : active_spaces) {
				value += space->get_island_count();
			}
			break;
	}
	return value;
}
