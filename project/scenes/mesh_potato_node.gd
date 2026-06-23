extends MeshPotatoNode

@onready var mesh_instance = MeshInstance2D
var array_mesh = ArrayMesh.new()

var grid_columns = 3
var grid_rows = 3
var cell_width = 100.0
var cell_height = 100.0
var grid_offset = Vector2(0, 0)

var time_passed = 0.0
var editing_mode = "vertex"
var selected_vertex_index = -1
var selected_warp_handle = null
var drag_active = false
const VERTEX_RADIUS = 8.0
const HANDLE_RADIUS = 8.0

func _ready():
	# Safely find the node
	mesh_instance = get_node_or_null("MeshInstance2D")
	if not mesh_instance:
		push_error("MeshInstance2D not found! Make sure it is a direct child of this node.")
		return # Stop execution so we don't crash later
		
	mesh_instance.texture = preload("res://c++.png")
	var points = PackedVector2Array([
		Vector2(0, 0),
		Vector2(200, 0),
		Vector2(100, 100),
		Vector2(0, 200),
		Vector2(200, 200)
	])

	generate_topology(points)
	var indices = get_triangles()

	var arrays = []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = points
	arrays[Mesh.ARRAY_INDEX] = indices

	var uvs = PackedVector2Array()
	for p in points:
		uvs.append(Vector2(p.x / 200.0, p.y / 200.0))
	arrays[Mesh.ARRAY_TEX_UV] = uvs

	array_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	mesh_instance.mesh = array_mesh

	set_render_mesh(array_mesh)
	initialize_deformation_state()
	initialize_warp_grid(grid_columns, grid_rows, cell_width, cell_height, grid_offset)
	set_edit_mode("vertex")
	queue_redraw()

func set_edit_mode(mode: String):
	editing_mode = mode
	selected_vertex_index = -1
	selected_warp_handle = null
	drag_active = false
	queue_redraw()

func toggle_edit_mode():
	if editing_mode == "vertex":
		set_edit_mode("warp")
	else:
		set_edit_mode("vertex")

func _process(delta):
	time_passed += delta
	if editing_mode == "warp" and selected_warp_handle == null:
		var wave_x = sin(time_passed * 5.0) * 50.0
		var target_pos = Vector2(100 + wave_x, 100)
		move_warp_handle(1, 1, target_pos)
	queue_redraw()

func _input(event):
	if event is InputEventKey and event.pressed and event.keycode == KEY_T:
		toggle_edit_mode()
		get_viewport().set_input_as_handled()
		return

	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_LEFT:
		var mouse_pos = get_local_mouse_position()
		if event.pressed:
			if editing_mode == "vertex":
				var hit_vertex = _find_vertex_at(mouse_pos)
				if hit_vertex != -1:
					selected_vertex_index = hit_vertex
					select_vertex(hit_vertex)
					drag_active = true
					move_vertex(hit_vertex, mouse_pos)
					get_viewport().set_input_as_handled()
				else:
					selected_vertex_index = -1
					select_vertex(-1)
					drag_active = false
			else:
				var hit_handle = _find_warp_handle_at(mouse_pos)
				if hit_handle != null:
					selected_warp_handle = hit_handle
					select_warp_handle(hit_handle.x, hit_handle.y)
					drag_active = true
					move_warp_handle(hit_handle.x, hit_handle.y, mouse_pos)
					get_viewport().set_input_as_handled()
				else:
					selected_warp_handle = null
					select_warp_handle(-1, -1)
					drag_active = false
			queue_redraw()
		elif drag_active:
			if editing_mode == "vertex" and selected_vertex_index != -1:
				move_vertex(selected_vertex_index, mouse_pos)
			elif editing_mode == "warp" and selected_warp_handle != null:
				move_warp_handle(selected_warp_handle.x, selected_warp_handle.y, mouse_pos)
			drag_active = false
			get_viewport().set_input_as_handled()
			queue_redraw()
	elif event is InputEventMouseMotion and drag_active:
		var mouse_pos = get_local_mouse_position()
		if editing_mode == "vertex" and selected_vertex_index != -1:
			move_vertex(selected_vertex_index, mouse_pos)
		elif editing_mode == "warp" and selected_warp_handle != null:
			move_warp_handle(selected_warp_handle.x, selected_warp_handle.y, mouse_pos)
		queue_redraw()

func _find_vertex_at(pos: Vector2) -> int:
	if array_mesh.get_surface_count() == 0:
		return -1
	var arrays = array_mesh.surface_get_arrays(0)
	var vertices = arrays[Mesh.ARRAY_VERTEX]
	for i in range(vertices.size()):
		if pos.distance_to(vertices[i]) <= VERTEX_RADIUS:
			return i
	return -1

func _find_warp_handle_at(pos: Vector2):
	for r in range(grid_rows):
		for c in range(grid_columns):
			var handle_pos = Vector2(grid_offset.x + (c * cell_width), grid_offset.y + (r * cell_height))
			if c == 1 and r == 1:
				handle_pos.x += sin(time_passed * 5.0) * 50.0
			if pos.distance_to(handle_pos) <= HANDLE_RADIUS:
				return Vector2i(c, r)
	return null

func _draw():
	if array_mesh.get_surface_count() > 0:
		var arrays = array_mesh.surface_get_arrays(0)
		var live_vertices = arrays[Mesh.ARRAY_VERTEX]
		var indices = arrays[Mesh.ARRAY_INDEX]

		for i in range(0, indices.size(), 3):
			var p1 = live_vertices[indices[i]]
			var p2 = live_vertices[indices[i+1]]
			var p3 = live_vertices[indices[i+2]]
			draw_line(p1, p2, Color.BLACK, 1.0)
			draw_line(p2, p3, Color.BLACK, 1.0)
			draw_line(p3, p1, Color.BLACK, 1.0)

		for i in range(live_vertices.size()):
			var color = Color(0.2, 0.3, 0.8)
			if i == selected_vertex_index:
				color = Color(1.0, 0.3, 0.2)
			draw_circle(live_vertices[i], VERTEX_RADIUS, color)

	for r in range(grid_rows):
		for c in range(grid_columns):
			var base_x = grid_offset.x + (c * cell_width)
			var base_y = grid_offset.y + (r * cell_height)
			var pos = Vector2(base_x, base_y)
			if c == 1 and r == 1:
				pos.x += sin(time_passed * 5.0) * 50.0
			var color = Color(0.1, 0.8, 0.2)
			if selected_warp_handle != null and selected_warp_handle.x == c and selected_warp_handle.y == r:
				color = Color(1.0, 0.7, 0.1)
			draw_circle(pos, HANDLE_RADIUS, color)

	var mode_label = "Vertex Edit" if editing_mode == "vertex" else "Warp Edit"
	var font: Font = ThemeDB.fallback_font
	draw_string(font, Vector2(8, 18), mode_label, HORIZONTAL_ALIGNMENT_LEFT, -1, 16, Color.WHITE)
