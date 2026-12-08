/**************************************************************************/
/*  box3d_collision_object_3d.cpp                                         */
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

#include "box3d_collision_object_3d.h"

#include "box3d_space_3d.h"

#include "core/error/error_macros.h"

Box3DCollisionObject3D::~Box3DCollisionObject3D() {
	set_space(nullptr);
}

void Box3DCollisionObject3D::set_space(Box3DSpace3D *p_space) {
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

bool Box3DCollisionObject3D::_is_shape_supported(const Box3DShapeInstance *p_instance) const {
	if (p_instance == nullptr || p_instance->shape == nullptr || p_instance->disabled) {
		return false;
	}
	if (!p_instance->shape->has_collision_geometry()) {
		return false;
	}
	// Box3D only generates contacts for mesh and height-field shapes on static bodies.
	if (p_instance->shape->type == PS3DE::SHAPE_CONCAVE_POLYGON || p_instance->shape->type == PS3DE::SHAPE_HEIGHTMAP) {
		return get_body_type() == b3_staticBody;
	}
	return true;
}

bool Box3DCollisionObject3D::_has_collision_shapes() const {
	for (const Box3DShapeInstance *instance : shape_instances) {
		if (_is_shape_supported(instance)) {
			return true;
		}
	}
	return false;
}

void Box3DCollisionObject3D::_update_native_body() {
	if (space == nullptr || !_has_collision_shapes()) {
		_destroy_native_body();
		return;
	}

	if (body_id.index1 > 0) {
		_create_native_shapes();
	} else {
		_create_native_body();
	}
}

void Box3DCollisionObject3D::update_transform(const Transform3D &p_transform) {
	transform = p_transform;

	if (body_id.index1 > 0) {
		b3Body_SetTransform(body_id, Box3DTypes::to_pos(transform.origin), Box3DTypes::to_quat(transform.basis.get_rotation_quaternion()));
	}
}

void Box3DCollisionObject3D::_create_native_body() {
	ERR_FAIL_NULL(space);

	b3BodyDef def = b3DefaultBodyDef();
	def.type = get_body_type();
	def.position = Box3DTypes::to_pos(transform.origin);
	def.rotation = Box3DTypes::to_quat(transform.basis.get_rotation_quaternion());
	def.userData = this;

	_configure_body_def(def);

	body_id = b3CreateBody(space->get_world(), &def);
	ERR_FAIL_COND_MSG(body_id.index1 <= 0, "Box3D physics: failed to create a body.");

	_create_native_shapes();
	_on_body_created();
}

void Box3DCollisionObject3D::_destroy_native_body() {
	if (body_id.index1 > 0) {
		_destroy_native_shapes();
		b3DestroyBody(body_id);
		body_id = b3BodyId{ -1, 0, 0 };
		_on_body_destroyed();
	}
}

Box3DShapeInstance *Box3DCollisionObject3D::_make_instance(RID p_shape_rid, Box3DShape3D *p_shape, const Transform3D &p_local_transform, bool p_disabled) {
	Box3DShapeInstance *instance = memnew(Box3DShapeInstance);
	instance->owner = this;
	instance->shape = p_shape;
	instance->shape_rid = p_shape_rid;
	instance->local_transform = p_local_transform;
	instance->disabled = p_disabled;
	instance->index = shape_instances.size();
	return instance;
}

void Box3DCollisionObject3D::_delete_instance(Box3DShapeInstance *p_instance) {
	if (p_instance->has_native_shape()) {
		b3DestroyShape(p_instance->native_id, false);
		p_instance->native_id = b3ShapeId{ -1, 0, 0 };
	}
	if (p_instance->baked_mesh != nullptr) {
		b3DestroyMesh(p_instance->baked_mesh);
		p_instance->baked_mesh = nullptr;
	}
	memdelete(p_instance);
}

void Box3DCollisionObject3D::add_shape(RID p_shape_rid, Box3DShape3D *p_shape, const Transform3D &p_local_transform, bool p_disabled) {
	Box3DShapeInstance *instance = _make_instance(p_shape_rid, p_shape, p_local_transform, p_disabled);
	shape_instances.push_back(instance);
	rebuild_native_shapes();
}

void Box3DCollisionObject3D::set_shape(int p_index, RID p_shape_rid, Box3DShape3D *p_shape) {
	ERR_FAIL_INDEX(p_index, (int)shape_instances.size());
	Box3DShapeInstance *instance = shape_instances[p_index];
	instance->shape_rid = p_shape_rid;
	instance->shape = p_shape;
	rebuild_native_shapes();
}

void Box3DCollisionObject3D::remove_shape(int p_index) {
	ERR_FAIL_INDEX(p_index, (int)shape_instances.size());
	Box3DShapeInstance *instance = shape_instances[p_index];
	shape_instances.remove_at(p_index);
	_delete_instance(instance);
	for (int i = 0; i < (int)shape_instances.size(); i++) {
		shape_instances[i]->index = i;
	}
	rebuild_native_shapes();
}

void Box3DCollisionObject3D::clear_shapes() {
	for (Box3DShapeInstance *instance : shape_instances) {
		_delete_instance(instance);
	}
	shape_instances.clear();
	rebuild_native_shapes();
}

void Box3DCollisionObject3D::set_shape_transform(int p_index, const Transform3D &p_local_transform) {
	ERR_FAIL_INDEX(p_index, (int)shape_instances.size());
	shape_instances[p_index]->local_transform = p_local_transform;
	rebuild_native_shapes();
}

void Box3DCollisionObject3D::set_shape_disabled(int p_index, bool p_disabled) {
	ERR_FAIL_INDEX(p_index, (int)shape_instances.size());
	if (shape_instances[p_index]->disabled == p_disabled) {
		return;
	}
	shape_instances[p_index]->disabled = p_disabled;
	rebuild_native_shapes();
}

void Box3DCollisionObject3D::set_collision_layer(uint32_t p_layer) {
	collision_layer = p_layer;
	update_filter();
}

void Box3DCollisionObject3D::set_collision_mask(uint32_t p_mask) {
	collision_mask = p_mask;
	update_filter();
}

void Box3DCollisionObject3D::add_exception(RID p_rid) {
	if (!collision_exceptions.has(p_rid)) {
		collision_exceptions.push_back(p_rid);
	}
}

void Box3DCollisionObject3D::remove_exception(RID p_rid) {
	const int64_t index = collision_exceptions.find(p_rid);
	if (index >= 0) {
		collision_exceptions.remove_at(index);
	}
}

bool Box3DCollisionObject3D::has_exception(const Box3DCollisionObject3D *p_other) const {
	return p_other != nullptr && collision_exceptions.has(p_other->rid);
}

void Box3DCollisionObject3D::update_filter() {
	if (body_id.index1 <= 0) {
		return;
	}
	const b3Filter filter = Box3DTypes::to_filter(collision_layer, collision_mask);
	for (Box3DShapeInstance *instance : shape_instances) {
		if (instance->has_native_shape()) {
			b3Shape_SetFilter(instance->native_id, filter, true);
		}
	}
}

void Box3DCollisionObject3D::rebuild_native_shapes() {
	_destroy_native_shapes();
	_update_native_body();
	_on_shapes_changed();
}

void Box3DCollisionObject3D::rebuild_shape_instances(Box3DShape3D *p_shape) {
	bool found = false;
	for (Box3DShapeInstance *instance : shape_instances) {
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

Box3DShapeInstance *Box3DCollisionObject3D::find_shape_instance(b3ShapeId p_native_id) const {
	for (Box3DShapeInstance *instance : shape_instances) {
		if (instance->has_native_shape() && instance->native_id.index1 == p_native_id.index1 && instance->native_id.generation == p_native_id.generation) {
			return instance;
		}
	}
	return nullptr;
}

Box3DShapeInstance *Box3DCollisionObject3D::find_shape_instance_by_index(int p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int)shape_instances.size(), nullptr);
	return shape_instances[p_index];
}

int Box3DCollisionObject3D::find_shape_index(RID p_shape_rid) const {
	for (int i = 0; i < (int)shape_instances.size(); i++) {
		if (shape_instances[i]->shape_rid == p_shape_rid) {
			return i;
		}
	}
	return -1;
}

void Box3DCollisionObject3D::_destroy_native_shapes() {
	for (Box3DShapeInstance *instance : shape_instances) {
		if (instance->has_native_shape()) {
			b3DestroyShape(instance->native_id, false);
			instance->native_id = b3ShapeId{ -1, 0, 0 };
		}
		if (instance->baked_mesh != nullptr) {
			b3DestroyMesh(instance->baked_mesh);
			instance->baked_mesh = nullptr;
		}
	}
}

b3MeshData *Box3DCollisionObject3D::_bake_mesh(const Box3DShape3D *p_shape, const Transform3D &p_transform) {
	ERR_FAIL_COND_V(p_shape->faces.is_empty(), nullptr);

	LocalVector<b3Vec3> vertices;
	LocalVector<int32_t> indices;
	vertices.resize(p_shape->faces.size());
	indices.resize(p_shape->faces.size());

	for (int i = 0; i < p_shape->faces.size(); i++) {
		vertices[i] = Box3DTypes::to_vec3(p_transform.xform(p_shape->faces[i]));
		indices[i] = i;
	}

	b3MeshDef def = {};
	def.vertices = vertices.ptr();
	def.stride = sizeof(b3Vec3);
	def.indices = indices.ptr();
	def.vertexCount = vertices.size();
	def.triangleCount = vertices.size() / 3;
	def.weldVertices = false;
	def.useMedianSplit = true;
	def.identifyEdges = true;
	def.clockWiseWinding = false;

	return b3CreateMesh(&def, nullptr, 0);
}

void Box3DCollisionObject3D::_create_native_shapes() {
	if (body_id.index1 <= 0) {
		return;
	}

	for (Box3DShapeInstance *instance : shape_instances) {
		if (!_is_shape_supported(instance)) {
			continue;
		}
		instance->native_id = _create_native_shape(instance);
	}
}

b3ShapeId Box3DCollisionObject3D::_create_native_shape(Box3DShapeInstance *p_instance) {
	const b3ShapeId invalid_id = { -1, 0, 0 };
	ERR_FAIL_NULL_V(p_instance->shape, invalid_id);

	const Box3DShape3D *shape = p_instance->shape;
	if (!shape->has_collision_geometry()) {
		return invalid_id;
	}

	b3ShapeDef def = b3DefaultShapeDef();
	def.baseMaterial = get_surface_material();
	def.filter = Box3DTypes::to_filter(collision_layer, collision_mask);
	def.density = 1.0f;
	def.isSensor = is_sensor();
	def.enableSensorEvents = true;
	def.enableContactEvents = false;
	def.enableHitEvents = false;
	def.enableCustomFiltering = true;
	def.updateBodyMass = false;
	def.userData = p_instance;

	const Transform3D &local = p_instance->local_transform;

	switch (shape->type) {
		case PS3DE::SHAPE_SPHERE: {
			b3Sphere sphere;
			sphere.center = Box3DTypes::to_vec3(local.origin);
			sphere.radius = (float)shape->radius;
			return b3CreateSphereShape(body_id, &def, &sphere);
		}
		case PS3DE::SHAPE_CAPSULE: {
			const real_t half_segment = MAX(real_t(0.0), shape->height * 0.5 - shape->radius);
			b3Capsule capsule;
			capsule.center1 = Box3DTypes::to_vec3(local.xform(Vector3(0, -half_segment, 0)));
			capsule.center2 = Box3DTypes::to_vec3(local.xform(Vector3(0, half_segment, 0)));
			capsule.radius = (float)shape->radius;
			return b3CreateCapsuleShape(body_id, &def, &capsule);
		}
		case PS3DE::SHAPE_BOX:
		case PS3DE::SHAPE_CYLINDER:
		case PS3DE::SHAPE_CONVEX_POLYGON:
		case PS3DE::SHAPE_WORLD_BOUNDARY: {
			ERR_FAIL_NULL_V(shape->hull, invalid_id);
			return b3CreateTransformedHullShape(body_id, &def, shape->hull, Box3DTypes::to_transform(local), b3Vec3{ 1.0f, 1.0f, 1.0f });
		}
		case PS3DE::SHAPE_CONCAVE_POLYGON: {
			ERR_FAIL_NULL_V(shape->mesh, invalid_id);

			b3MeshData *mesh = shape->mesh;
			if (!local.is_equal_approx(Transform3D())) {
				p_instance->baked_mesh = _bake_mesh(shape, local);
				ERR_FAIL_NULL_V(p_instance->baked_mesh, invalid_id);
				mesh = p_instance->baked_mesh;
			}
			if (get_body_type() != b3_staticBody) {
				WARN_PRINT_ONCE("Box3D physics: mesh (concave) shapes only generate contacts on static bodies. The shape is ignored otherwise.");
				return invalid_id;
			}
			return b3CreateMeshShape(body_id, &def, mesh, b3Vec3{ 1.0f, 1.0f, 1.0f });
		}
		case PS3DE::SHAPE_HEIGHTMAP: {
			// Height maps are converted to (static-only) triangle meshes by
			// `Box3DShape3D::set_data()`, so they follow the same path as concave shapes.
			ERR_FAIL_NULL_V(shape->mesh, invalid_id);
			if (get_body_type() != b3_staticBody) {
				WARN_PRINT_ONCE("Box3D physics: mesh and heightmap shapes are only supported on static bodies. The shape is ignored.");
				return invalid_id;
			}

			b3MeshData *mesh = shape->mesh;
			if (!local.is_equal_approx(Transform3D())) {
				p_instance->baked_mesh = _bake_mesh(shape, local);
				ERR_FAIL_NULL_V(p_instance->baked_mesh, invalid_id);
				mesh = p_instance->baked_mesh;
			}
			return b3CreateMeshShape(body_id, &def, mesh, b3Vec3{ 1.0f, 1.0f, 1.0f });
		}
		default:
			return invalid_id;
	}
}
