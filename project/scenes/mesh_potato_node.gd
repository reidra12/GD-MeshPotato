extends MeshPotatoNode

@onready var mesh_instance: MeshInstance2D
var array_mesh: ArrayMesh = ArrayMesh.new()

var grid_columns: int = 3
var grid_rows: int = 3
var cell_width: float = 100.0
var cell_height: float = 100.0
var grid_offset: Vector2 = Vector2(0, 0)
var points: PackedVector2Array = PackedVector2Array([
		Vector2(0, 0),
		Vector2(200, 0),
		Vector2(100, 100),
		Vector2(0, 200),
		Vector2(200, 200)
	])
var time_passed: float = 0.0
var editing_mode: String = "vertex"
var selected_vertex_index: int = -1
var selected_warp_handle: Vector2i = Vector2i(-1, -1)
var drag_active: bool = false
var drag_start_position: Vector2 = Vector2()
var undo_redo: UndoRedo = UndoRedo.new()
var bone_id: int = -1
@export var editor_mode: String = "vertex"
@export var editor_points: PackedVector2Array = PackedVector2Array()
const VERTEX_RADIUS: float = 8.0
const HANDLE_RADIUS: float = 8.0

func _ready():
	find_mesh_instance()
	mesh_instance.texture = preload("res://c++.png")

	if editor_points.size() > 0:
		points = editor_points.duplicate()

	create_tool_panel()
	array_mesh = ArrayMesh.new()
	mesh_instance.mesh = array_mesh
	set_render_mesh(array_mesh)
	set_topology_points(points)
	initialize_morph_state()
	call("initialize_bone_rig")
	bone_id = int(call("add_bone", -1, Vector2(100, 100), 0.0, 1.0))
	call("set_bone_transform", bone_id, Vector2(100, 100), 0.0, 1.0)
	for i in range(points.size()):
		call("set_vertex_bone_weight", i, bone_id, 1.0)
	initialize_warp_grid(
		grid_columns,
		grid_rows, 
		cell_width, 
		cell_height, 
		grid_offset,
	)
	set_edit_mode(editor_mode if editor_mode != "" else "vertex")
	queue_redraw()

func find_mesh_instance():
	mesh_instance = get_node_or_null("MeshInstance2D") as MeshInstance2D
	if not mesh_instance:
		push_error("MeshInstance2D not found! Make sure it is a direct child of this node.")
		return

func create_tool_panel():
	var canvas_layer = CanvasLayer.new()
	canvas_layer.name = "ToolLayer"
	add_child(canvas_layer)

	var panel = MarginContainer.new()
	panel.name = "ToolPanel"
	panel.anchor_left = 0.0
	panel.anchor_top = 0.0
	panel.anchor_right = 0.0
	panel.anchor_bottom = 0.0
	panel.offset_left = 16
	panel.offset_top = 16
	panel.offset_right = -16
	panel.offset_bottom = -16
	canvas_layer.add_child(panel)

	var vbox = VBoxContainer.new()
	vbox.size_flags_horizontal = Control.SIZE_SHRINK_BEGIN
	panel.add_child(vbox)

	for tool_name in ["select", "vertex", "warp", "morph", "topology"]:
		var button = Button.new()
		button.text = tool_name.capitalize()
		button.pressed.connect(_on_tool_pressed.bind(tool_name))
		vbox.add_child(button)

	var undo_button = Button.new()
	undo_button.text = "Undo"
	undo_button.pressed.connect(func(): undo_redo.undo())
	vbox.add_child(undo_button)

	var redo_button = Button.new()
	redo_button.text = "Redo"
	redo_button.pressed.connect(func(): undo_redo.redo())
	vbox.add_child(redo_button)

func set_edit_mode(mode: String):
	editing_mode = mode
	editor_mode = mode
	selected_vertex_index = -1
	selected_warp_handle = Vector2i(-1, -1)
	drag_active = false
	queue_redraw()

func _on_tool_pressed(tool_name: String):
	match tool_name:
		"select":
			set_edit_mode("select")
		"vertex":
			set_edit_mode("vertex")
		"warp":
			set_edit_mode("warp")
		"morph":
			set_edit_mode("morph")
		"topology":
			set_edit_mode("topology")

func toggle_edit_mode():
	if editing_mode == "vertex":
		set_edit_mode("warp")
	else:
		set_edit_mode("vertex")

func _process(delta):
	time_passed += delta
	if editing_mode == "warp" and selected_warp_handle == Vector2i(-1, -1):
		var wave_x = sin(time_passed * 5.0) * 50.0
		var target_pos = Vector2(100 + wave_x, 100)
		move_warp_handle(1, 1, target_pos)
	elif editing_mode == "vertex":
		if bone_id != -1:
			var bone_pos = Vector2(100 + sin(time_passed * 1.8) * 30.0, 100 + cos(time_passed * 1.2) * 20.0)
			call("set_bone_transform", bone_id, bone_pos, sin(time_passed * 0.8) * 0.35, 1.0)
			call("apply_bone_skinning")
		var morph_value = 0.5 + 0.5 * sin(time_passed * 1.5)
		update_morph_deformation(morph_value)
	queue_redraw()

func _input(event):
	if event is InputEventKey and event.pressed:
		match event.keycode:
			KEY_T:
				toggle_edit_mode()
				get_viewport().set_input_as_handled()
				return
			KEY_I:
				_insert_vertex_at_cursor()
				get_viewport().set_input_as_handled()
				return
			KEY_DELETE, KEY_BACKSPACE:
				_remove_selected_vertex()
				get_viewport().set_input_as_handled()
				return
			KEY_R:
				_resize_warp_grid()
				get_viewport().set_input_as_handled()
				return

	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_LEFT:
		var mouse_pos = get_local_mouse_position()
		if event.pressed:
			if editing_mode == "select":
				var hit_vertex = _find_vertex_at(mouse_pos)
				if hit_vertex != -1:
					selected_vertex_index = hit_vertex
					select_vertex(hit_vertex)
					get_viewport().set_input_as_handled()
				else:
					selected_vertex_index = -1
					select_vertex(-1)
				queue_redraw()
			elif editing_mode == "topology":
				_insert_vertex_at_cursor()
				get_viewport().set_input_as_handled()
			elif editing_mode == "vertex" or editing_mode == "morph":
				var hit_vertex = _find_vertex_at(mouse_pos)
				if hit_vertex != -1:
					selected_vertex_index = hit_vertex
					select_vertex(hit_vertex)
					drag_active = true
					drag_start_position = mouse_pos
					move_vertex(hit_vertex, mouse_pos)
					set_keyframe_vertex_delta(0, hit_vertex, Vector2(mouse_pos.x - points[hit_vertex].x, mouse_pos.y - points[hit_vertex].y))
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
					selected_warp_handle = Vector2i(-1, -1)
					select_warp_handle(-1, -1)
					drag_active = false
			queue_redraw()
		elif drag_active:
			if (editing_mode == "vertex" or editing_mode == "morph") and selected_vertex_index != -1:
				move_vertex(selected_vertex_index, mouse_pos)
				set_keyframe_vertex_delta(0, selected_vertex_index, Vector2(mouse_pos.x - points[selected_vertex_index].x, mouse_pos.y - points[selected_vertex_index].y))
				_record_vertex_move(selected_vertex_index, drag_start_position, mouse_pos)
			elif editing_mode == "warp" and selected_warp_handle != Vector2i(-1, -1):
				move_warp_handle(selected_warp_handle.x, selected_warp_handle.y, mouse_pos)
			drag_active = false
			get_viewport().set_input_as_handled()
			queue_redraw()
	elif event is InputEventMouseMotion and drag_active:
		var mouse_pos = get_local_mouse_position()
		if (editing_mode == "vertex" or editing_mode == "morph") and selected_vertex_index != -1:
			move_vertex(selected_vertex_index, mouse_pos)
			set_keyframe_vertex_delta(0, selected_vertex_index, Vector2(mouse_pos.x - points[selected_vertex_index].x, mouse_pos.y - points[selected_vertex_index].y))
		elif editing_mode == "warp" and selected_warp_handle != Vector2i(-1, -1):
			move_warp_handle(selected_warp_handle.x, selected_warp_handle.y, mouse_pos)
		queue_redraw()

func _record_vertex_move(index: int, old_pos: Vector2, new_pos: Vector2):
	if index < 0 or index >= points.size():
		return
	if old_pos.is_equal_approx(new_pos):
		return
	undo_redo.create_action("Move Vertex", UndoRedo.MERGE_ALL)
	undo_redo.add_do_method(self._apply_vertex_move.bind(index, new_pos))
	undo_redo.add_undo_method(self._apply_vertex_move.bind(index, old_pos))
	undo_redo.commit_action()

func _apply_vertex_move(index: int, target_pos: Vector2):
	if index < 0 or index >= points.size():
		return
	move_vertex(index, target_pos)
	set_keyframe_vertex_delta(0, index, Vector2(target_pos.x - points[index].x, target_pos.y - points[index].y))
	queue_redraw()

func _record_topology_change(old_points: PackedVector2Array, new_points: PackedVector2Array):
	undo_redo.create_action("Topology Edit", UndoRedo.MERGE_ALL)
	undo_redo.add_do_method(self._apply_point_list.bind(new_points))
	undo_redo.add_undo_method(self._apply_point_list.bind(old_points))
	undo_redo.commit_action()

func _apply_point_list(new_points: PackedVector2Array):
	points = new_points.duplicate()
	editor_points = points.duplicate()
	set_topology_points(points)
	selected_vertex_index = -1
	queue_redraw()

func _insert_vertex_at_cursor():
	var mouse_pos = get_local_mouse_position()
	var insert_index = selected_vertex_index + 1 if selected_vertex_index != -1 else -1
	var old_points = points.duplicate()
	var new_points = points.duplicate()
	if insert_index == -1 or insert_index >= new_points.size():
		new_points.append(mouse_pos)
		insert_index = new_points.size() - 1
	else:
		new_points.insert(insert_index, mouse_pos)
	_record_topology_change(old_points, new_points)
	_apply_point_list(new_points)
	selected_vertex_index = insert_index
	queue_redraw()

func _remove_selected_vertex():
	if selected_vertex_index == -1:
		return
	var old_points = points.duplicate()
	var new_points = points.duplicate()
	new_points.remove_at(selected_vertex_index)
	_record_topology_change(old_points, new_points)
	_apply_point_list(new_points)
	selected_vertex_index = -1
	queue_redraw()

func _resize_warp_grid():
	grid_columns = min(grid_columns + 1, 6)
	grid_rows = min(grid_rows + 1, 6)
	mesh_instance.mesh = array_mesh
	initialize_warp_grid(grid_columns, grid_rows, cell_width, cell_height, grid_offset)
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
			if selected_warp_handle != Vector2i(-1, -1) and selected_warp_handle.x == c and selected_warp_handle.y == r:
				color = Color(1.0, 0.7, 0.1)
			draw_circle(pos, HANDLE_RADIUS, color)

	var mode_label = "Vertex Edit"
	match editing_mode:
		"warp":
			mode_label = "Warp Edit"
		"morph":
			mode_label = "Morph Edit"
		"topology":
			mode_label = "Topology Edit"
		"select":
			mode_label = "Select"
	var font: Font = ThemeDB.fallback_font
	draw_string(font, Vector2(8, 18), mode_label + " | buttons / keys ready", HORIZONTAL_ALIGNMENT_LEFT, -1, 16, Color.WHITE)
