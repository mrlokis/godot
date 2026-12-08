/**************************************************************************/
/*  box3d_direct_space_state_3d.h                                         */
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

#include "box3d_space_3d.h"

#include "servers/physics_3d/physics_server_3d.h"

class Box3DPhysicsDirectSpaceState3D : public PhysicsDirectSpaceState3D {
	GDCLASS(Box3DPhysicsDirectSpaceState3D, PhysicsDirectSpaceState3D);

	Box3DSpace3D *space = nullptr;

protected:
	static void _bind_methods() {}

public:
	void set_space(Box3DSpace3D *p_space) { space = p_space; }
	Box3DSpace3D *get_space() const { return space; }

	bool build_proxy(RID p_shape, const Transform3D &p_transform, LocalVector<b3Vec3> &r_points, float &r_radius) const;
	bool accepts(const PS3DT::RayParameters &p_parameters, const Box3DCollisionObject3D *p_object) const;
	bool accepts(const PS3DT::ShapeParameters &p_parameters, const Box3DCollisionObject3D *p_object) const;
	Box3DCollisionObject3D *_object_from_shape(b3ShapeId p_shape_id) const;

	virtual bool intersect_ray(const PS3DT::RayParameters &p_parameters, PS3DT::RayResult &r_result) override;
	virtual int intersect_point(const PS3DT::PointParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) override;
	virtual int intersect_shape(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) override;
	virtual bool cast_motion(const PS3DT::ShapeParameters &p_parameters, real_t &p_closest_safe, real_t &p_closest_unsafe, PS3DT::ShapeRestInfo *r_info = nullptr) override;
	virtual bool collide_shape(const PS3DT::ShapeParameters &p_parameters, Vector3 *r_results, int p_result_max, int &r_result_count) override;
	virtual bool rest_info(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeRestInfo *r_info) override;

	virtual Vector3 get_closest_point_to_object_volume(RID p_object, const Vector3 p_point) const override;

private:
	bool _check_stepping(const char *p_method) const;
};
