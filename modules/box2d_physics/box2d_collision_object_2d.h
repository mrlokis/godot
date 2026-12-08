/**************************************************************************/
/*  box2d_collision_object_2d.h                                           */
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

#include "box2d_shape_2d.h"

#include "core/templates/local_vector.h"

class Box2DCollisionObject2D;
class Box2DSpace2D;

struct Box2DShapeInstance {
	Box2DCollisionObject2D *owner = nullptr;
	Box2DShape2D *shape = nullptr;
	RID shape_rid;
	int index = -1;
	Transform2D local_transform;
	bool disabled = false;
	LocalVector<b2ShapeId> native_ids;

	bool has_native_shapes() const { return !native_ids.is_empty(); }
};

class Box2DCollisionObject2D {
public:
	enum Type {
		TYPE_BODY,
		TYPE_AREA,
	};

	RID rid;
	Type type = TYPE_BODY;
	Box2DSpace2D *space = nullptr;

	ObjectID instance_id;
	ObjectID canvas_instance_id;
	Transform2D transform;

	uint32_t collision_layer = 0;
	uint32_t collision_mask = 0;
	bool pickable = true;

	LocalVector<Box2DShapeInstance *> shape_instances;
	LocalVector<RID> collision_exceptions;

	b2BodyId body_id = b2_nullBodyId;

	virtual ~Box2DCollisionObject2D();

	_FORCE_INLINE_ bool is_body() const { return type == TYPE_BODY; }
	_FORCE_INLINE_ bool is_area() const { return type == TYPE_AREA; }
	_FORCE_INLINE_ bool in_space() const { return space != nullptr; }

	void set_space(Box2DSpace2D *p_space);
	Box2DSpace2D *get_space() const { return space; }

	virtual b2BodyType get_body_type() const = 0;
	virtual bool is_sensor() const = 0;
	virtual b2SurfaceMaterial get_surface_material() const = 0;

	void update_transform(const Transform2D &p_transform);
	const Transform2D &get_transform() const { return transform; }

	void add_shape(RID p_shape_rid, Box2DShape2D *p_shape, const Transform2D &p_local_transform, bool p_disabled);
	void set_shape(int p_index, RID p_shape_rid, Box2DShape2D *p_shape);
	void remove_shape(int p_index);
	void clear_shapes();
	void set_shape_transform(int p_index, const Transform2D &p_local_transform);
	void set_shape_disabled(int p_index, bool p_disabled);
	int get_shape_count() const { return shape_instances.size(); }

	void set_collision_layer(uint32_t p_layer);
	void set_collision_mask(uint32_t p_mask);

	void add_exception(RID p_rid);
	void remove_exception(RID p_rid);
	bool has_exception(const Box2DCollisionObject2D *p_other) const;

	Box2DShapeInstance *find_shape_instance(b2ShapeId p_native_id) const;
	Box2DShapeInstance *find_shape_instance_by_index(int p_index) const;
	int find_shape_index(RID p_shape_rid) const;

	void rebuild_native_shapes();
	void rebuild_shape_instances(Box2DShape2D *p_shape);
	void update_filter();

protected:
	void _create_native_body();
	void _destroy_native_body();
	void _create_native_shapes();
	void _destroy_native_shapes();
	bool _has_collision_shapes() const;
	bool _is_shape_supported(const Box2DShapeInstance *p_instance) const;
	virtual void _update_native_body();

	virtual void _configure_body_def(b2BodyDef &p_def) {}
	virtual void _on_body_created() {}
	virtual void _on_body_destroyed() {}
	virtual void _on_shapes_changed() {}

	Box2DShapeInstance *_make_instance(RID p_shape_rid, Box2DShape2D *p_shape, const Transform2D &p_local_transform, bool p_disabled);
	void _delete_instance(Box2DShapeInstance *p_instance);
};
