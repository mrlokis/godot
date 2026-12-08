/**************************************************************************/
/*  box3d_shape_3d.cpp                                                    */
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

#include "box3d_shape_3d.h"

#include "core/error/error_macros.h"
#include "core/math/math_funcs.h"

namespace {
constexpr float WORLD_BOUNDARY_HALF_SIZE = 2000.0f;
constexpr int CYLINDER_SIDES = 24;
constexpr int MAX_PROXY_POINTS = 64;
} //namespace

Box3DShape3D::~Box3DShape3D() {
	if (hull != nullptr) {
		b3DestroyHull(hull);
		hull = nullptr;
	}
	if (mesh != nullptr) {
		b3DestroyMesh(mesh);
		mesh = nullptr;
	}
	if (height_field != nullptr) {
		b3DestroyHeightField(height_field);
		height_field = nullptr;
	}
}

void Box3DShape3D::set_data(const Variant &p_data) {
	data = p_data;

	switch (type) {
		case PS3DE::SHAPE_WORLD_BOUNDARY: {
			boundary_plane = p_data;
		} break;
		case PS3DE::SHAPE_SEPARATION_RAY: {
			const Dictionary d = p_data;
			ERR_FAIL_COND(!d.has("length"));
			ray_length = d["length"];
			ray_slide_on_slope = d.has("slide_on_slope") ? bool(d["slide_on_slope"]) : true;
		} break;
		case PS3DE::SHAPE_SPHERE: {
			radius = p_data;
		} break;
		case PS3DE::SHAPE_BOX: {
			half_extents = ((Vector3)p_data).abs();
		} break;
		case PS3DE::SHAPE_CAPSULE:
		case PS3DE::SHAPE_CYLINDER: {
			const Dictionary d = p_data;
			ERR_FAIL_COND(!d.has("radius"));
			ERR_FAIL_COND(!d.has("height"));
			radius = d["radius"];
			height = d["height"];
		} break;
		case PS3DE::SHAPE_CONVEX_POLYGON: {
			points = p_data;
			ERR_FAIL_COND(points.size() < 4);
		} break;
		case PS3DE::SHAPE_CONCAVE_POLYGON: {
			const Dictionary d = p_data;
			ERR_FAIL_COND(!d.has("faces"));
			faces = d["faces"];
			backface_collision = d.has("backface_collision") ? bool(d["backface_collision"]) : false;
			ERR_FAIL_COND(faces.size() % 3 != 0);
		} break;
		case PS3DE::SHAPE_HEIGHTMAP: {
			const Dictionary d = p_data;
			ERR_FAIL_COND(!d.has("width"));
			ERR_FAIL_COND(!d.has("depth"));
			ERR_FAIL_COND(!d.has("heights"));

			const int width = d["width"];
			const int depth = d["depth"];
			const Vector<real_t> heights = d["heights"];

			ERR_FAIL_COND(width < 2 || depth < 2);
			ERR_FAIL_COND(heights.size() != width * depth);

			heightmap_width = width;
			heightmap_depth = depth;
			heightmap_heights = heights;
		} break;
		default: {
			ERR_FAIL_MSG("Box3D physics: unhandled shape type in `set_data()`.");
		} break;
	}

	rebuild();
}

Variant Box3DShape3D::get_data() const {
	return data;
}

void Box3DShape3D::rebuild() {
	if (hull != nullptr) {
		b3DestroyHull(hull);
		hull = nullptr;
	}
	if (mesh != nullptr) {
		b3DestroyMesh(mesh);
		mesh = nullptr;
	}
	// Height fields are built eagerly in `set_data()` because the source data is only
	// available there.

	switch (type) {
		case PS3DE::SHAPE_WORLD_BOUNDARY: {
			const Vector3 normal = boundary_plane.normal;
			if (normal.is_zero_approx()) {
				break;
			}
			const Quaternion rotation = Quaternion(Vector3(0, 1, 0), normal.normalized());
			b3Transform transform;
			transform.q = Box3DTypes::to_quat(rotation);
			const Vector3 center = normal.normalized() * (boundary_plane.d - WORLD_BOUNDARY_HALF_SIZE);
			transform.p = Box3DTypes::to_vec3(center);
			const b3BoxHull box = b3MakeTransformedBoxHull(WORLD_BOUNDARY_HALF_SIZE, WORLD_BOUNDARY_HALF_SIZE, WORLD_BOUNDARY_HALF_SIZE, transform);
			hull = b3CloneHull(&box.base);
		} break;
		case PS3DE::SHAPE_BOX: {
			const b3BoxHull box = b3MakeBoxHull((float)half_extents.x, (float)half_extents.y, (float)half_extents.z);
			hull = b3CloneHull(&box.base);
		} break;
		case PS3DE::SHAPE_CYLINDER: {
			hull = b3CreateCylinder((float)height, (float)radius, (float)-height * 0.5f, CYLINDER_SIDES);
		} break;
		case PS3DE::SHAPE_HEIGHTMAP: {
			const int width = heightmap_width;
			const int depth = heightmap_depth;
			if (width < 2 || depth < 2 || heightmap_heights.size() != width * depth) {
				break;
			}

			const real_t offset_x = -0.5 * (width - 1);
			const real_t offset_z = -0.5 * (depth - 1);

			LocalVector<b3Vec3> vertices;
			LocalVector<int32_t> indices;

			// Box3D height fields are corner-anchored and cannot be transformed, while
			// Godot's height maps are centered on the origin. Build an equivalent
			// triangle mesh instead so the placement stays correct.
			for (int z = 0; z < depth; z++) {
				for (int x = 0; x < width; x++) {
					const Vector3 point(x + offset_x, heightmap_heights[z * width + x], z + offset_z);
					vertices.push_back(Box3DTypes::to_vec3(point));
				}
			}

			faces.clear();
			for (int z = 0; z < depth - 1; z++) {
				for (int x = 0; x < width - 1; x++) {
					const int32_t v00 = z * width + x;
					const int32_t v10 = z * width + x + 1;
					const int32_t v01 = (z + 1) * width + x;
					const int32_t v11 = (z + 1) * width + x + 1;
					indices.push_back(v00);
					indices.push_back(v01);
					indices.push_back(v11);
					indices.push_back(v00);
					indices.push_back(v11);
					indices.push_back(v10);

					faces.push_back(Box3DTypes::from_vec3(vertices[v00]));
					faces.push_back(Box3DTypes::from_vec3(vertices[v01]));
					faces.push_back(Box3DTypes::from_vec3(vertices[v11]));
					faces.push_back(Box3DTypes::from_vec3(vertices[v00]));
					faces.push_back(Box3DTypes::from_vec3(vertices[v11]));
					faces.push_back(Box3DTypes::from_vec3(vertices[v10]));
				}
			}

			b3MeshDef mesh_def = {};
			mesh_def.vertices = vertices.ptr();
			mesh_def.stride = sizeof(b3Vec3);
			mesh_def.indices = indices.ptr();
			mesh_def.vertexCount = vertices.size();
			mesh_def.triangleCount = indices.size() / 3;
			mesh_def.weldVertices = false;
			mesh_def.useMedianSplit = true;
			mesh_def.identifyEdges = true;
			mesh_def.clockWiseWinding = false;

			mesh = b3CreateMesh(&mesh_def, nullptr, 0);
		} break;
		case PS3DE::SHAPE_CONVEX_POLYGON: {
			LocalVector<b3Vec3> native_points;
			native_points.resize(points.size());
			for (int i = 0; i < points.size(); i++) {
				native_points[i] = Box3DTypes::to_vec3(points[i]);
			}
			hull = b3CreateHull(native_points.ptr(), native_points.size(), native_points.size());
		} break;
		case PS3DE::SHAPE_CONCAVE_POLYGON: {
			if (faces.is_empty()) {
				break;
			}
			LocalVector<b3Vec3> vertices;
			LocalVector<int32_t> indices;
			vertices.resize(faces.size());
			indices.resize(faces.size());
			for (int i = 0; i < faces.size(); i++) {
				vertices[i] = Box3DTypes::to_vec3(faces[i]);
				indices[i] = i;
			}

			b3MeshDef def = {};
			def.vertices = vertices.ptr();
			def.stride = sizeof(b3Vec3);
			def.indices = indices.ptr();
			def.vertexCount = vertices.size();
			def.triangleCount = faces.size() / 3;
			def.weldVertices = false;
			def.useMedianSplit = true;
			def.identifyEdges = true;
			def.clockWiseWinding = false;

			mesh = b3CreateMesh(&def, nullptr, 0);
		} break;
		default:
			break;
	}
}

bool Box3DShape3D::is_convex() const {
	switch (type) {
		case PS3DE::SHAPE_SPHERE:
		case PS3DE::SHAPE_CAPSULE:
		case PS3DE::SHAPE_BOX:
		case PS3DE::SHAPE_CYLINDER:
		case PS3DE::SHAPE_CONVEX_POLYGON:
			return true;
		default:
			return false;
	}
}

bool Box3DShape3D::has_collision_geometry() const {
	switch (type) {
		case PS3DE::SHAPE_SEPARATION_RAY:
		case PS3DE::SHAPE_CUSTOM:
			return false;
		default:
			return true;
	}
}

bool Box3DShape3D::build_proxy(LocalVector<b3Vec3> &r_points, float &r_radius) const {
	r_points.clear();
	r_radius = 0.0f;

	switch (type) {
		case PS3DE::SHAPE_SPHERE: {
			r_points.push_back(b3Vec3{ 0.0f, 0.0f, 0.0f });
			r_radius = (float)radius;
		} break;
		case PS3DE::SHAPE_CAPSULE: {
			const float half_segment = (float)MAX(real_t(0.0), height * 0.5 - radius);
			r_points.push_back(b3Vec3{ 0.0f, -half_segment, 0.0f });
			r_points.push_back(b3Vec3{ 0.0f, half_segment, 0.0f });
			r_radius = (float)radius;
		} break;
		case PS3DE::SHAPE_BOX: {
			for (int i = 0; i < 8; i++) {
				r_points.push_back(b3Vec3{
						(i & 1) ? (float)half_extents.x : -(float)half_extents.x,
						(i & 2) ? (float)half_extents.y : -(float)half_extents.y,
						(i & 4) ? (float)half_extents.z : -(float)half_extents.z });
			}
		} break;
		case PS3DE::SHAPE_CONVEX_POLYGON: {
			const int count = MIN(points.size(), MAX_PROXY_POINTS);
			for (int i = 0; i < count; i++) {
				r_points.push_back(Box3DTypes::to_vec3(points[i]));
			}
		} break;
		case PS3DE::SHAPE_CYLINDER: {
			const int sides = CYLINDER_SIDES;
			for (int i = 0; i < sides; i++) {
				const float alpha = (float)(2.0 * Math::PI * i / sides);
				const float x = (float)radius * Math::cos(alpha);
				const float z = (float)radius * Math::sin(alpha);
				r_points.push_back(b3Vec3{ x, (float)-height * 0.5f, z });
				r_points.push_back(b3Vec3{ x, (float)height * 0.5f, z });
			}
		} break;
		default:
			return false;
	}

	return r_points.size() > 0;
}

AABB Box3DShape3D::get_local_aabb() const {
	switch (type) {
		case PS3DE::SHAPE_SPHERE: {
			return AABB(Vector3(-radius, -radius, -radius), Vector3(radius, radius, radius) * 2.0f);
		}
		case PS3DE::SHAPE_CAPSULE: {
			return AABB(Vector3(-radius, -height * 0.5, -radius), Vector3(radius * 2.0, height, radius * 2.0));
		}
		case PS3DE::SHAPE_CYLINDER: {
			return AABB(Vector3(-radius, -height * 0.5, -radius), Vector3(radius * 2.0, height, radius * 2.0));
		}
		case PS3DE::SHAPE_BOX: {
			return AABB(-half_extents, half_extents * 2.0f);
		}
		case PS3DE::SHAPE_SEPARATION_RAY: {
			return AABB(Vector3(0, 0, 0), Vector3(0.1, 0.1, ray_length));
		}
		case PS3DE::SHAPE_CONVEX_POLYGON: {
			if (points.is_empty()) {
				return AABB();
			}
			AABB aabb(points[0], Vector3());
			for (int i = 1; i < points.size(); i++) {
				aabb.expand_to(points[i]);
			}
			return aabb;
		}
		case PS3DE::SHAPE_CONCAVE_POLYGON: {
			if (faces.is_empty()) {
				return AABB();
			}
			AABB aabb(faces[0], Vector3());
			for (int i = 1; i < faces.size(); i++) {
				aabb.expand_to(faces[i]);
			}
			return aabb;
		}
		case PS3DE::SHAPE_HEIGHTMAP: {
			if (mesh == nullptr) {
				return AABB();
			}
			return Box3DTypes::from_aabb(b3ComputeMeshAABB(mesh, b3Transform{ b3Vec3{ 0, 0, 0 }, b3Quat{ b3Vec3{ 0, 0, 0 }, 1.0f } }, b3Vec3{ 1.0f, 1.0f, 1.0f }));
		}
		case PS3DE::SHAPE_WORLD_BOUNDARY: {
			return AABB(Vector3(-WORLD_BOUNDARY_HALF_SIZE, -WORLD_BOUNDARY_HALF_SIZE, -WORLD_BOUNDARY_HALF_SIZE), Vector3(WORLD_BOUNDARY_HALF_SIZE * 2.0f, WORLD_BOUNDARY_HALF_SIZE * 2.0f, WORLD_BOUNDARY_HALF_SIZE * 2.0f));
		}
		default:
			return AABB();
	}
}
