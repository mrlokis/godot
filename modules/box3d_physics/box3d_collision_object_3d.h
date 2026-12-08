/**************************************************************************/
/*  box3d_collision_object_3d.h                                           */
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

#include "box3d_shape_3d.h"

#include "core/templates/local_vector.h"

class Box3DCollisionObject3D;
class Box3DSpace3D;

struct Box3DShapeInstance {
	Box3DCollisionObject3D *owner = nullptr;
	Box3DShape3D *shape = nullptr;
	RID shape_rid;
	int index = -1;
	Transform3D local_transform;
	bool disabled = false;
	b3ShapeId native_id = { -1, 0, 0 };
	b3MeshData *baked_mesh = nullptr;

	bool has_native_shape() const { return native_id.index1 >= 0; }
};

class Box3DCollisionObject3D {
public:
	enum Type {
		TYPE_BODY,
		TYPE_AREA,
	};

	RID rid;
	Type type = TYPE_BODY;
	Box3DSpace3D *space = nullptr;

	ObjectID instance_id;
	Transform3D transform;

	uint32_t collision_layer = 0;
	uint32_t collision_mask = 0;
	bool ray_pickable = true;

	LocalVector<Box3DShapeInstance *> shape_instances;
	LocalVector<RID> collision_exceptions;

	b3BodyId body_id = { -1, 0, 0 };

	virtual ~Box3DCollisionObject3D();

	_FORCE_INLINE_ bool is_body() const { return type == TYPE_BODY; }
	_FORCE_INLINE_ bool is_area() const { return type == TYPE_AREA; }
	_FORCE_INLINE_ bool in_space() const { return space != nullptr; }

	void set_space(Box3DSpace3D *p_space);
	Box3DSpace3D *get_space() const { return space; }

	virtual b3BodyType get_body_type() const = 0;
	virtual bool is_sensor() const = 0;
	virtual b3SurfaceMaterial get_surface_material() const = 0;

	void update_transform(const Transform3D &p_transform);
	const Transform3D &get_transform() const { return transform; }

	// Shape management.
	void add_shape(RID p_shape_rid, Box3DShape3D *p_shape, const Transform3D &p_local_transform, bool p_disabled);
	void set_shape(int p_index, RID p_shape_rid, Box3DShape3D *p_shape);
	void remove_shape(int p_index);
	void clear_shapes();
	void set_shape_transform(int p_index, const Transform3D &p_local_transform);
	void set_shape_disabled(int p_index, bool p_disabled);
	int get_shape_count() const { return shape_instances.size(); }

	void set_collision_layer(uint32_t p_layer);
	void set_collision_mask(uint32_t p_mask);

	void add_exception(RID p_rid);
	void remove_exception(RID p_rid);
	bool has_exception(const Box3DCollisionObject3D *p_other) const;

	Box3DShapeInstance *find_shape_instance(b3ShapeId p_native_id) const;
	Box3DShapeInstance *find_shape_instance_by_index(int p_index) const;
	int find_shape_index(RID p_shape_rid) const;

	// Recreates every native Box3D shape, e.g. after the shape RIDs changed.
	void rebuild_native_shapes();
	// Rebuilds only the instances that use `p_shape`.
	void rebuild_shape_instances(Box3DShape3D *p_shape);

	void update_filter();

protected:
	void _create_native_body();
	void _destroy_native_body();
	void _create_native_shapes();
	void _destroy_native_shapes();
	b3MeshData *_bake_mesh(const Box3DShape3D *p_shape, const Transform3D &p_transform);
	b3ShapeId _create_native_shape(Box3DShapeInstance *p_instance);

	bool _has_collision_shapes() const;
	bool _is_shape_supported(const Box3DShapeInstance *p_instance) const;
	// Creates or destroys the native body so that a shape-less object never has one.
	virtual void _update_native_body();

	virtual void _configure_body_def(b3BodyDef &p_def) {}
	virtual void _on_body_created() {}
	virtual void _on_body_destroyed() {}
	virtual void _on_shapes_changed() {}

	Box3DShapeInstance *_make_instance(RID p_shape_rid, Box3DShape3D *p_shape, const Transform3D &p_local_transform, bool p_disabled);
	void _delete_instance(Box3DShapeInstance *p_instance);
};
