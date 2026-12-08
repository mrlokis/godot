/**************************************************************************/
/*  box2d_collision_object_2d.cpp                                         */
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

#include "box2d_collision_object_2d.h"

#include "box2d_space_2d.h"

#include "core/error/error_macros.h"

Box2DCollisionObject2D::~Box2DCollisionObject2D() {
	set_space(nullptr);
}

void Box2DCollisionObject2D::set_space(Box2DSpace2D *p_space) {
	if (space == p_space) {
		return;
	}

	if (space != nullptr) {
		space->remove_object(this);
	}

	_destroy_native_shapes();
	_destroy_native_body();

	space = p_space;

	if (space != nullptr) {
		space->add_object(this);
	}

	_update_native_body();
	_on_shapes_changed();
}

bool Box2DCollisionObject2D::_is_shape_supported(const Box2DShapeInstance *p_instance) const {
	if (p_instance == nullptr || p_instance->shape == nullptr || p_instance->disabled) {
		return false;
	}
	return p_instance->shape->has_collision_geometry();
}

bool Box2DCollisionObject2D::_has_collision_shapes() const {
	for (const Box2DShapeInstance *instance : shape_instances) {
		if (_is_shape_supported(instance)) {
			return true;
		}
	}
	return false;
}

void Box2DCollisionObject2D::_update_native_body() {
	if (space == nullptr || !_has_collision_shapes()) {
		_destroy_native_body();
		return;
	}

	if (b2Body_IsValid(body_id)) {
		_create_native_shapes();
	} else {
		_create_native_body();
	}
}

void Box2DCollisionObject2D::update_transform(const Transform2D &p_transform) {
	transform = p_transform;

	if (b2Body_IsValid(body_id)) {
		b2Body_SetTransform(body_id, Box2DTypes::to_pos(transform.get_origin()), Box2DTypes::to_rot(transform.get_rotation()));
	}
}

void Box2DCollisionObject2D::_create_native_body() {
	ERR_FAIL_NULL(space);

	b2BodyDef def = b2DefaultBodyDef();
	def.type = get_body_type();
	def.position = Box2DTypes::to_pos(transform.get_origin());
	def.rotation = Box2DTypes::to_rot(transform.get_rotation());
	def.userData = this;

	_configure_body_def(def);

	body_id = b2CreateBody(space->get_world(), &def);
	ERR_FAIL_COND_MSG(!b2Body_IsValid(body_id), "Box2D physics: failed to create a body.");

	_create_native_shapes();
	_on_body_created();
}

void Box2DCollisionObject2D::_destroy_native_body() {
	if (b2Body_IsValid(body_id)) {
		_destroy_native_shapes();
		b2DestroyBody(body_id);
		body_id = b2_nullBodyId;
		_on_body_destroyed();
	}
}

Box2DShapeInstance *Box2DCollisionObject2D::_make_instance(RID p_shape_rid, Box2DShape2D *p_shape, const Transform2D &p_local_transform, bool p_disabled) {
	Box2DShapeInstance *instance = memnew(Box2DShapeInstance);
	instance->owner = this;
	instance->shape = p_shape;
	instance->shape_rid = p_shape_rid;
	instance->local_transform = p_local_transform;
	instance->disabled = p_disabled;
	instance->index = shape_instances.size();
	return instance;
}

void Box2DCollisionObject2D::_delete_instance(Box2DShapeInstance *p_instance) {
	if (b2Body_IsValid(body_id)) {
		for (const b2ShapeId &shape_id : p_instance->native_ids) {
			if (b2Shape_IsValid(shape_id)) {
				b2DestroyShape(shape_id, false);
			}
		}
	}
	p_instance->native_ids.clear();
	memdelete(p_instance);
}

void Box2DCollisionObject2D::add_shape(RID p_shape_rid, Box2DShape2D *p_shape, const Transform2D &p_local_transform, bool p_disabled) {
	Box2DShapeInstance *instance = _make_instance(p_shape_rid, p_shape, p_local_transform, p_disabled);
	shape_instances.push_back(instance);
	rebuild_native_shapes();
}

void Box2DCollisionObject2D::set_shape(int p_index, RID p_shape_rid, Box2DShape2D *p_shape) {
	ERR_FAIL_INDEX(p_index, (int)shape_instances.size());
	Box2DShapeInstance *instance = shape_instances[p_index];
	instance->shape_rid = p_shape_rid;
	instance->shape = p_shape;
	rebuild_native_shapes();
}

void Box2DCollisionObject2D::remove_shape(int p_index) {
	ERR_FAIL_INDEX(p_index, (int)shape_instances.size());
	Box2DShapeInstance *instance = shape_instances[p_index];
	shape_instances.remove_at(p_index);
	_delete_instance(instance);
	for (int i = 0; i < (int)shape_instances.size(); i++) {
		shape_instances[i]->index = i;
	}
	rebuild_native_shapes();
}

void Box2DCollisionObject2D::clear_shapes() {
	for (Box2DShapeInstance *instance : shape_instances) {
		_delete_instance(instance);
	}
	shape_instances.clear();
	rebuild_native_shapes();
}

void Box2DCollisionObject2D::set_shape_transform(int p_index, const Transform2D &p_local_transform) {
	ERR_FAIL_INDEX(p_index, (int)shape_instances.size());
	shape_instances[p_index]->local_transform = p_local_transform;
	rebuild_native_shapes();
}

void Box2DCollisionObject2D::set_shape_disabled(int p_index, bool p_disabled) {
	ERR_FAIL_INDEX(p_index, (int)shape_instances.size());
	if (shape_instances[p_index]->disabled == p_disabled) {
		return;
	}
	shape_instances[p_index]->disabled = p_disabled;
	rebuild_native_shapes();
}

void Box2DCollisionObject2D::set_collision_layer(uint32_t p_layer) {
	collision_layer = p_layer;
	update_filter();
}

void Box2DCollisionObject2D::set_collision_mask(uint32_t p_mask) {
	collision_mask = p_mask;
	update_filter();
}

void Box2DCollisionObject2D::add_exception(RID p_rid) {
	if (!collision_exceptions.has(p_rid)) {
		collision_exceptions.push_back(p_rid);
	}
}

void Box2DCollisionObject2D::remove_exception(RID p_rid) {
	const int64_t index = collision_exceptions.find(p_rid);
	if (index >= 0) {
		collision_exceptions.remove_at(index);
	}
}

bool Box2DCollisionObject2D::has_exception(const Box2DCollisionObject2D *p_other) const {
	return p_other != nullptr && collision_exceptions.has(p_other->rid);
}

void Box2DCollisionObject2D::update_filter() {
	if (!b2Body_IsValid(body_id)) {
		return;
	}
	const b2Filter filter = Box2DTypes::to_filter(collision_layer, collision_mask);
	for (Box2DShapeInstance *instance : shape_instances) {
		for (const b2ShapeId &shape_id : instance->native_ids) {
			if (b2Shape_IsValid(shape_id)) {
				b2Shape_SetFilter(shape_id, filter);
			}
		}
	}
}

void Box2DCollisionObject2D::rebuild_native_shapes() {
	_destroy_native_shapes();
	_update_native_body();
	_on_shapes_changed();
}

void Box2DCollisionObject2D::rebuild_shape_instances(Box2DShape2D *p_shape) {
	bool found = false;
	for (Box2DShapeInstance *instance : shape_instances) {
		if (instance->shape == p_shape) {
			found = true;
			break;
		}
	}
	if (!found) {
		return;
	}
	rebuild_native_shapes();
}

Box2DShapeInstance *Box2DCollisionObject2D::find_shape_instance(b2ShapeId p_native_id) const {
	for (Box2DShapeInstance *instance : shape_instances) {
		for (const b2ShapeId &shape_id : instance->native_ids) {
			if (shape_id.index1 == p_native_id.index1 && shape_id.world0 == p_native_id.world0 && shape_id.generation == p_native_id.generation) {
				return instance;
			}
		}
	}
	return nullptr;
}

Box2DShapeInstance *Box2DCollisionObject2D::find_shape_instance_by_index(int p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int)shape_instances.size(), nullptr);
	return shape_instances[p_index];
}

int Box2DCollisionObject2D::find_shape_index(RID p_shape_rid) const {
	for (int i = 0; i < (int)shape_instances.size(); i++) {
		if (shape_instances[i]->shape_rid == p_shape_rid) {
			return i;
		}
	}
	return -1;
}

void Box2DCollisionObject2D::_destroy_native_shapes() {
	for (Box2DShapeInstance *instance : shape_instances) {
		instance->native_ids.clear();
	}
}

void Box2DCollisionObject2D::_create_native_shapes() {
	if (!b2Body_IsValid(body_id)) {
		return;
	}

	for (Box2DShapeInstance *instance : shape_instances) {
		instance->native_ids.clear();
		if (!_is_shape_supported(instance)) {
			continue;
		}

		const b2Filter filter = Box2DTypes::to_filter(collision_layer, collision_mask);
		instance->shape->create_native_shapes(body_id, instance->local_transform, get_surface_material(), filter, is_sensor(), instance->native_ids);
		for (const b2ShapeId &shape_id : instance->native_ids) {
			if (b2Shape_IsValid(shape_id)) {
				b2Shape_SetUserData(shape_id, instance);
			}
		}
	}
}
