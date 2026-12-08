/**************************************************************************/
/*  box2d_types.h                                                         */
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

#include "box2d/box2d.h"

#include "core/math/math_funcs.h"
#include "core/math/transform_2d.h"
#include "core/math/vector2.h"

namespace Box2DTypes {

inline b2Vec2 to_vec2(const Vector2 &p_vec) {
	b2Vec2 vec;
	vec.x = (float)p_vec.x;
	vec.y = (float)p_vec.y;
	return vec;
}

inline Vector2 from_vec2(const b2Vec2 &p_vec) {
	return Vector2((real_t)p_vec.x, (real_t)p_vec.y);
}

// `b2Pos` is either `b2Vec2` (single precision build) or a double vector (large world
// builds), so keep the conversions in dedicated helpers instead of overloading.
inline b2Pos to_pos(const Vector2 &p_vec) {
	b2Pos pos;
	pos.x = (decltype(pos.x))p_vec.x;
	pos.y = (decltype(pos.y))p_vec.y;
	return pos;
}

inline Vector2 from_pos(const b2Pos &p_pos) {
	return Vector2((real_t)p_pos.x, (real_t)p_pos.y);
}

inline b2Rot to_rot(real_t p_angle) {
	if (!Math::is_finite((double)p_angle)) {
		return b2MakeRot(0.0f);
	}
	return b2MakeRot((float)p_angle);
}

inline real_t from_rot(const b2Rot &p_rot) {
	return (real_t)b2Rot_GetAngle(p_rot);
}

inline b2Transform to_transform(const Transform2D &p_transform) {
	b2Transform transform;
	transform.p = to_vec2(p_transform.get_origin());
	transform.q = to_rot(p_transform.get_rotation());
	return transform;
}

inline Transform2D from_transform(const b2Transform &p_transform) {
	return Transform2D(from_rot(p_transform.q), from_vec2(p_transform.p));
}

inline b2WorldTransform to_world_transform(const Transform2D &p_transform) {
	b2WorldTransform transform;
	transform.p = to_pos(p_transform.get_origin());
	transform.q = to_rot(p_transform.get_rotation());
	return transform;
}

inline Transform2D from_world_transform(const b2WorldTransform &p_transform) {
	return Transform2D(from_rot(p_transform.q), from_pos(p_transform.p));
}

inline b2AABB to_aabb(const Rect2 &p_rect) {
	b2AABB aabb;
	aabb.lowerBound = to_vec2(p_rect.position);
	aabb.upperBound = to_vec2(p_rect.get_end());
	return aabb;
}

inline Rect2 from_aabb(const b2AABB &p_aabb) {
	return Rect2(from_vec2(p_aabb.lowerBound), from_vec2(p_aabb.upperBound) - from_vec2(p_aabb.lowerBound));
}

inline b2Filter to_filter(uint32_t p_layer, uint32_t p_mask, int p_group = 0) {
	b2Filter filter;
	filter.categoryBits = p_layer;
	filter.maskBits = p_mask;
	filter.groupIndex = p_group;
	return filter;
}

} //namespace Box2DTypes
