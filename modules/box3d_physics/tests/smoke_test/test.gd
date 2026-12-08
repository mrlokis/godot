extends Node3D

var frames := 0
var body: RigidBody3D
var area: Area3D
var area_entered := false
var area_area_entered := false
var failures: Array[String] = []

func _make_box_body(size: Vector3 = Vector3(1, 1, 1)) -> RigidBody3D:
	var rigid := RigidBody3D.new()
	rigid.mass = 1.0
	rigid.contact_monitor = true
	rigid.max_contacts_reported = 8
	var collision := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	shape.size = size
	collision.shape = shape
	rigid.add_child(collision)
	rigid.body_entered.connect(func(other): print("BODY_ENTER ", other.name))
	rigid.body_exited.connect(func(other): print("BODY_EXIT ", other.name))
	return rigid

func _check(condition: bool, message: String) -> void:
	if condition:
		print("PASS ", message)
	else:
		print("FAIL ", message)
		failures.append(message)

func _ready() -> void:
	var floor_body := StaticBody3D.new()
	floor_body.name = "Floor"
	floor_body.position = Vector3(0, -0.5, 0)
	var floor_collision := CollisionShape3D.new()
	var floor_shape := BoxShape3D.new()
	floor_shape.size = Vector3(20, 1, 20)
	floor_collision.shape = floor_shape
	floor_body.add_child(floor_collision)
	add_child(floor_body)

	body = _make_box_body()
	body.name = "FallingBox"
	body.position = Vector3(0, 4, 0)
	add_child(body)

	area = Area3D.new()
	area.name = "TestArea"
	area.position = Vector3(0, 0.5, 0)
	var area_collision := CollisionShape3D.new()
	var area_shape := SphereShape3D.new()
	area_shape.radius = 2.0
	area_collision.shape = area_shape
	area.add_child(area_collision)
	area.body_entered.connect(func(other): area_entered = true; print("AREA_ENTER ", other.name))
	area.body_exited.connect(func(other): print("AREA_EXIT ", other.name))
	add_child(area)

	print("ENGINE ", ProjectSettings.get_setting("physics/3d/physics_engine"))

func _physics_process(_delta: float) -> void:
	frames += 1

	if frames == 1:
		print("START ", body.global_position)

	if frames == 120:
		print("END ", body.global_position, " sleeping=", body.sleeping, " area_entered=", area_entered)
		_check(absf(body.global_position.y - 0.5) < 0.1, "box rests on the floor")
		_check(area_entered, "area detected the body")

		var space := get_world_3d().direct_space_state
		var query := PhysicsRayQueryParameters3D.create(Vector3(0, 10, 0), Vector3(0, -10, 0))
		var hit := space.intersect_ray(query)
		print("RAY ", hit)
		_check(not hit.is_empty(), "ray hit the floor")
		if not hit.is_empty():
			_check(absf(hit["normal"].y - 1.0) < 0.1, "ray normal points up")

		var character := CharacterBody3D.new()
		character.name = "Character"
		character.position = Vector3(3, 2, 0)
		var character_collision := CollisionShape3D.new()
		var capsule := CapsuleShape3D.new()
		capsule.height = 1.8
		capsule.radius = 0.35
		character_collision.shape = capsule
		character.add_child(character_collision)
		add_child(character)
		character.velocity = Vector3(0, -5, 0)
		for i in 120:
			character.move_and_slide()
			if character.is_on_floor():
				break
		print("CHAR ", character.global_position, " on_floor=", character.is_on_floor())
		_check(character.global_position.y > 0.8, "character did not fall through the floor")
		_check(character.is_on_floor(), "character detected the floor")

		var query_shape := SphereShape3D.new()
		query_shape.radius = 1.0
		var shape_query := PhysicsShapeQueryParameters3D.new()
		shape_query.shape = query_shape
		shape_query.transform = Transform3D(Basis(), Vector3(0, 0.5, 0))
		var overlaps := space.intersect_shape(shape_query, 8)
		print("SHAPE_QUERY ", overlaps.size())
		_check(overlaps.size() > 0, "intersect_shape found the box")

		var anchor := StaticBody3D.new()
		anchor.name = "Anchor"
		anchor.position = Vector3(-5, 4, 0)
		var anchor_collision := CollisionShape3D.new()
		var anchor_shape := BoxShape3D.new()
		anchor_shape.size = Vector3(0.5, 0.5, 0.5)
		anchor_collision.shape = anchor_shape
		anchor.add_child(anchor_collision)
		add_child(anchor)

		var hanging := _make_box_body()
		hanging.name = "Hanging"
		hanging.position = Vector3(-5, 3, 0)
		hanging.gravity_scale = 1.0
		add_child(hanging)

		var pin := PinJoint3D.new()
		pin.name = "Pin"
		pin.position = Vector3(-5, 3.5, 0)
		add_child(pin)
		pin.set_node_a(pin.get_path_to(anchor))
		pin.set_node_b(pin.get_path_to(hanging))
		print("JOINT_OK")

		await get_tree().physics_frame
		await get_tree().physics_frame
		print("HANGING ", hanging.global_position)
		_check(hanging.global_position.y > 2.0, "pin joint keeps the box attached")

		# Hinge joint.
		var hinge_anchor := StaticBody3D.new()
		hinge_anchor.name = "HingeAnchor"
		hinge_anchor.position = Vector3(2, 3, 5)
		var hinge_anchor_collision := CollisionShape3D.new()
		var hinge_anchor_shape := BoxShape3D.new()
		hinge_anchor_shape.size = Vector3(0.3, 0.3, 0.3)
		hinge_anchor_collision.shape = hinge_anchor_shape
		hinge_anchor.add_child(hinge_anchor_collision)
		add_child(hinge_anchor)

		var hinge_swing := _make_box_body()
		hinge_swing.name = "HingeSwing"
		hinge_swing.position = Vector3(2, 2, 5)
		add_child(hinge_swing)

		var hinge := HingeJoint3D.new()
		hinge.name = "Hinge"
		hinge.position = Vector3(2, 2.5, 5)
		add_child(hinge)
		hinge.set_node_a(hinge.get_path_to(hinge_anchor))
		hinge.set_node_b(hinge.get_path_to(hinge_swing))
		for i in 60:
			await get_tree().physics_frame
		print("HINGE_SWING ", hinge_swing.global_position)
		_check(hinge_swing.global_position.distance_to(Vector3(2, 2.5, 5)) < 2.0, "hinge joint keeps the box close")

		# Area-to-area monitoring.
		var other_area := Area3D.new()
		other_area.name = "OtherArea"
		other_area.position = Vector3(0, 0.5, 0)
		var other_area_collision := CollisionShape3D.new()
		var other_area_shape := SphereShape3D.new()
		other_area_shape.radius = 2.0
		other_area_collision.shape = other_area_shape
		other_area.add_child(other_area_collision)
		other_area.area_entered.connect(func(other): area_area_entered = true; print("AREA_AREA ", other.name))
		add_child(other_area)
		for i in 5:
			await get_tree().physics_frame
		print("AREA_AREA_ENTERED ", area_area_entered)
		_check(area_area_entered, "area-to-area monitoring works")

		# Triangle mesh floor (concave shape).
		var mesh_body := StaticBody3D.new()
		mesh_body.position = Vector3(0, 2, 8)
		var mesh_shape := ConcavePolygonShape3D.new()
		mesh_shape.set_faces(PackedVector3Array([
			Vector3(-5, 0, -5), Vector3(-5, 0, 5), Vector3(5, 0, 5),
			Vector3(-5, 0, -5), Vector3(5, 0, 5), Vector3(5, 0, -5),
		]))
		var mesh_collision := CollisionShape3D.new()
		mesh_collision.shape = mesh_shape
		mesh_body.add_child(mesh_collision)
		add_child(mesh_body)

		var mesh_box := _make_box_body()
		mesh_box.name = "MeshBox"
		mesh_box.position = Vector3(0, 5, 8)
		add_child(mesh_box)
		for i in 180:
			await get_tree().physics_frame
			if mesh_box.sleeping:
				break
		print("MESH_BOX ", mesh_box.global_position)
		_check(absf(mesh_box.global_position.y - 2.5) < 0.15, "box rests on the triangle mesh")

		# Height map floor.
		var height_body := StaticBody3D.new()
		height_body.position = Vector3(0, 0, 20)
		var height_shape := HeightMapShape3D.new()
		height_shape.map_width = 10
		height_shape.map_depth = 10
		var heights := PackedFloat32Array()
		heights.resize(100)
		heights.fill(0.0)
		height_shape.map_data = heights
		var height_collision := CollisionShape3D.new()
		height_collision.shape = height_shape
		height_body.add_child(height_collision)
		add_child(height_body)

		var height_box := _make_box_body()
		height_box.name = "HeightBox"
		height_box.position = Vector3(0, 3, 20)
		add_child(height_box)
		for i in 180:
			await get_tree().physics_frame
			if height_box.sleeping:
				break
		print("HEIGHT_BOX ", height_box.global_position)
		_check(absf(height_box.global_position.y - 0.5) < 0.15, "box rests on the height map")

		print("FAILURES ", failures.size())
		get_tree().quit(0 if failures.is_empty() else 1)
