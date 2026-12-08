/**************************************************************************/
/*  box3d_types.h                                                         */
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

#include "box3d/box3d.h"

#include "core/math/basis.h"
#include "core/math/quaternion.h"
#include "core/math/transform_3d.h"
#include "core/math/vector3.h"

namespace Box3DTypes {

inline b3Vec3 to_vec3(const Vector3 &p_vec) {
	b3Vec3 vec;
	vec.x = (float)p_vec.x;
	vec.y = (float)p_vec.y;
	vec.z = (float)p_vec.z;
	return vec;
}

inline Vector3 from_vec3(const b3Vec3 &p_vec) {
	return Vector3((real_t)p_vec.x, (real_t)p_vec.y, (real_t)p_vec.z);
}

// `b3Pos` is either `b3Vec3` (single precision build) or a double vector (large world
// builds), so keep the conversions in dedicated helpers instead of overloading.
inline b3Pos to_pos(const Vector3 &p_vec) {
	b3Pos pos;
	pos.x = (decltype(pos.x))p_vec.x;
	pos.y = (decltype(pos.y))p_vec.y;
	pos.z = (decltype(pos.z))p_vec.z;
	return pos;
}

inline Vector3 from_pos(const b3Pos &p_pos) {
	return Vector3((real_t)p_pos.x, (real_t)p_pos.y, (real_t)p_pos.z);
}

inline b3Quat to_quat(const Quaternion &p_quat) {
	b3Quat quat;
	quat.v.x = (float)p_quat.x;
	quat.v.y = (float)p_quat.y;
	quat.v.z = (float)p_quat.z;
	quat.s = (float)p_quat.w;
	return quat;
}

inline Quaternion from_quat(const b3Quat &p_quat) {
	return Quaternion((real_t)p_quat.v.x, (real_t)p_quat.v.y, (real_t)p_quat.v.z, (real_t)p_quat.s);
}

inline b3Transform to_transform(const Transform3D &p_transform) {
	b3Transform transform;
	transform.p = to_vec3(p_transform.origin);
	transform.q = to_quat(p_transform.basis.get_rotation_quaternion());
	return transform;
}

inline Transform3D from_transform(const b3Transform &p_transform) {
	return Transform3D(Basis(from_quat(p_transform.q)), from_vec3(p_transform.p));
}

inline b3WorldTransform to_world_transform(const Transform3D &p_transform) {
	b3WorldTransform transform;
	transform.p = to_pos(p_transform.origin);
	transform.q = to_quat(p_transform.basis.get_rotation_quaternion());
	return transform;
}

inline Transform3D from_world_transform(const b3WorldTransform &p_transform) {
	return Transform3D(Basis(from_quat(p_transform.q)), from_pos(p_transform.p));
}

inline b3AABB to_aabb(const AABB &p_aabb) {
	b3AABB aabb;
	aabb.lowerBound = to_vec3(p_aabb.position);
	aabb.upperBound = to_vec3(p_aabb.get_end());
	return aabb;
}

inline AABB from_aabb(const b3AABB &p_aabb) {
	return AABB(from_vec3(p_aabb.lowerBound), from_vec3(p_aabb.upperBound) - from_vec3(p_aabb.lowerBound));
}

inline b3Filter to_filter(uint32_t p_layer, uint32_t p_mask, int p_group = 0) {
	b3Filter filter;
	filter.categoryBits = p_layer;
	filter.maskBits = p_mask;
	filter.groupIndex = p_group;
	return filter;
}

inline b3Matrix3 to_matrix3(const Basis &p_basis) {
	b3Matrix3 matrix;
	matrix.cx = to_vec3(p_basis.get_column(0));
	matrix.cy = to_vec3(p_basis.get_column(1));
	matrix.cz = to_vec3(p_basis.get_column(2));
	return matrix;
}

inline Basis from_matrix3(const b3Matrix3 &p_matrix) {
	Basis basis;
	basis.set_column(0, from_vec3(p_matrix.cx));
	basis.set_column(1, from_vec3(p_matrix.cy));
	basis.set_column(2, from_vec3(p_matrix.cz));
	return basis;
}

} //namespace Box3DTypes
