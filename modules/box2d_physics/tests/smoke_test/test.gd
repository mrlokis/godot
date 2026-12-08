extends Node2D

var failures := 0
var checks := 0

func _check(condition: bool, label: String) -> void:
	checks += 1
	if condition:
		print("PASS ", label)
	else:
		failures += 1
		print("FAIL ", label)


func _add_rect_body(parent: Node2D, pos: Vector2, size: Vector2, mode: int, body_name: String) -> PhysicsBody2D:
	var body: PhysicsBody2D
	if mode == 0:
		body = StaticBody2D.new()
	elif mode == 1:
		body = CharacterBody2D.new()
	else:
		body = RigidBody2D.new()
		body.freeze = false
	body.name = body_name
	body.position = pos
	var col := CollisionShape2D.new()
	var shape := RectangleShape2D.new()
	shape.size = size
	col.shape = shape
	body.add_child(col)
	parent.add_child(body)
	return body


func _add_box(parent: Node2D, pos: Vector2, size: Vector2) -> RigidBody2D:
	var body := RigidBody2D.new()
	body.position = pos
	var col := CollisionShape2D.new()
	var shape := RectangleShape2D.new()
	shape.size = size
	col.shape = shape
	body.add_child(col)
	parent.add_child(body)
	return body


func _ready() -> void:
	var engine: String = ProjectSettings.get_setting("physics/2d/physics_engine")
	print("ENGINE 2D=", engine)
	_check(engine == "Box2D", "Box2D is the active 2D physics engine")

	# Floor.
	var floor_body := _add_rect_body(self, Vector2(0, 500), Vector2(800, 40), 0, "Floor")

	# Falling box.
	var box := _add_box(self, Vector2(200, 300), Vector2(40, 40))
	PhysicsServer2D.body_set_max_contacts_reported(box.get_rid(), 8)

	# Area monitor around the box path.
	var area := Area2D.new()
	area.position = Vector2(200, 420)
	var area_col := CollisionShape2D.new()
	var area_shape := RectangleShape2D.new()
	area_shape.size = Vector2(120, 120)
	area_col.shape = area_shape
	area.add_child(area_col)
	add_child(area)

	var area_entered := [0]
	area.body_entered.connect(func(_body): area_entered[0] += 1)

	# Concave (segment soup) floor for a second box.
	var concave_body := StaticBody2D.new()
	concave_body.position = Vector2(600, 480)
	var concave_col := CollisionShape2D.new()
	var concave_shape := ConcavePolygonShape2D.new()
	concave_shape.segments = PackedVector2Array([Vector2(-100, 0), Vector2(100, 0)])
	concave_col.shape = concave_shape
	concave_body.add_child(concave_col)
	add_child(concave_body)
	var concave_box := _add_box(self, Vector2(600, 300), Vector2(40, 40))

	# CharacterBody2D on the left.
	var character := CharacterBody2D.new()
	character.position = Vector2(-300, 100)
	var character_col := CollisionShape2D.new()
	var capsule := CapsuleShape2D.new()
	capsule.radius = 12
	capsule.height = 40
	character_col.shape = capsule
	character.add_child(character_col)
	add_child(character)

	# Pin joint: static anchor and a hanging dynamic body.
	var anchor_body := _add_rect_body(self, Vector2(0, 250), Vector2(40, 40), 0, "Anchor")
	var pendulum := _add_box(self, Vector2(0, 350), Vector2(30, 30))
	var pin := PinJoint2D.new()
	pin.position = Vector2(0, 250)
	add_child(pin)
	pin.node_a = pin.get_path_to(anchor_body)
	pin.node_b = pin.get_path_to(pendulum)

	# Groove joint: slider constrained to a vertical groove.
	var groove_anchor := _add_rect_body(self, Vector2(400, 600), Vector2(30, 30), 0, "GrooveAnchor")
	var groove_slider := _add_box(self, Vector2(400, 650), Vector2(30, 30))
	var groove := GrooveJoint2D.new()
	groove.position = Vector2(400, 600)
	groove.length = 100
	groove.initial_offset = 50
	add_child(groove)
	groove.node_a = groove.get_path_to(groove_anchor)
	groove.node_b = groove.get_path_to(groove_slider)

	# Damped spring joint.
	var spring_anchor := _add_rect_body(self, Vector2(0, 550), Vector2(30, 30), 0, "SpringAnchor")
	var spring_body := _add_box(self, Vector2(0, 650), Vector2(30, 30))
	var spring := DampedSpringJoint2D.new()
	spring.position = Vector2(0, 550)
	spring.length = 100
	spring.stiffness = 2000
	spring.damping = 1
	add_child(spring)
	spring.node_a = spring.get_path_to(spring_anchor)
	spring.node_b = spring.get_path_to(spring_body)

	# World boundary shape.
	var boundary_body := StaticBody2D.new()
	var boundary_col := CollisionShape2D.new()
	var boundary_shape := WorldBoundaryShape2D.new()
	boundary_shape.normal = Vector2(0, -1)
	boundary_shape.distance = -700
	boundary_col.shape = boundary_shape
	boundary_body.add_child(boundary_col)
	add_child(boundary_body)
	var boundary_box := _add_box(self, Vector2(100, 600), Vector2(40, 40))

	# Let the simulation run for a while.
	var elapsed := 0.0
	var character_grounded := false
	while elapsed < 2.0:
		await get_tree().physics_frame
		elapsed += get_physics_process_delta_time()
		if character.is_on_floor():
			character_grounded = true
		if not character_grounded:
			character.velocity.y += 980.0 * get_physics_process_delta_time()
		character.move_and_slide()

	print("FLOOR box pos=", box.position, " awake=", not box.sleeping)
	print("AREA entered=", area_entered[0], " overlaps=", area.get_overlapping_bodies().size())
	print("CHARACTER pos=", character.position, " grounded=", character.is_on_floor())
	print("PENDULUM pos=", pendulum.position)
	print("CONCAVE box pos=", concave_box.position)

	print("GROOVE slider pos=", groove_slider.position)
	print("SPRING body pos=", spring_body.position)
	print("BOUNDARY box pos=", boundary_box.position)

	_check(box.position.y < 470 and box.position.y > 430, "rigid box rests on the floor")
	_check(box.position.distance_to(Vector2(200, 300)) > 100, "rigid box fell")
	_check(area_entered[0] > 0, "area detected the falling box")
	_check(character_grounded, "character detected the floor")
	_check(character.position.y < 480, "character did not fall through the floor")
	_check(pendulum.position.distance_to(Vector2(0, 250)) < 130, "pin joint keeps the pendulum attached")
	_check(concave_box.position.y < 470 and concave_box.position.y > 420, "box rests on the concave segment floor")
	_check(absf(groove_slider.position.x - 400.0) < 3.0, "groove joint keeps the slider on the groove axis")
	_check(groove_slider.position.y > 600.0 and groove_slider.position.y < 730.0, "groove joint keeps the slider in range")
	_check(spring_body.position.distance_to(spring_anchor.position) > 80.0 and spring_body.position.distance_to(spring_anchor.position) < 130.0, "damped spring holds the body at its rest length")
	_check(boundary_box.position.y < 690.0 and boundary_box.position.y > 640.0, "box rests on the world boundary plane")

	# Contact report from the direct body state.
	var contact_count := 0
	var contact_state := PhysicsServer2D.body_get_direct_state(box.get_rid())
	if contact_state != null:
		contact_count = contact_state.get_contact_count()
	print("CONTACTS ", contact_count)
	_check(contact_count > 0, "contacts are reported for the resting box")

	# Ray query.
	var space := get_world_2d().direct_space_state
	var ray := PhysicsRayQueryParameters2D.create(Vector2(-200, 0), Vector2(-200, 700))
	var hit := space.intersect_ray(ray)
	print("RAY ", hit)
	_check(not hit.is_empty(), "ray hit the floor")
	_check(hit.get("collider") == floor_body, "ray hit the expected floor body")

	# Shape query.
	var shape_query := PhysicsShapeQueryParameters2D.new()
	var query_shape := RectangleShape2D.new()
	query_shape.size = Vector2(80, 80)
	shape_query.shape = query_shape
	shape_query.transform = Transform2D(0.0, Vector2(600, 450))
	var overlaps := space.intersect_shape(shape_query, 8)
	print("SHAPE OVERLAPS ", overlaps.size())
	_check(overlaps.size() > 0, "shape query found the concave floor box")

	print("FAILURES ", failures)
	get_tree().quit(0 if failures == 0 else 1)
