class_name Export2 extends Node

@export_group("Target Settings")
@export var animation_player: AnimationPlayer
@export var animations_to_export: Array[String]
@export var fps: int = 30
@export var export_resolution := Vector2i(1920, 1080)

@export_group("Output Settings")
@export_global_dir var base_path := "/home/reidra/Documents/project file/pepoproject/animation-tools/animations/"
@export var use_transparency: bool = true
@export var ui_group_name: String = "UI"

@export_group("Integration Settings")
@export_global_dir var input_txt_path := "/home/reidra/Documents/project_file/pepoproject/GD-MeshPotato/project/resources/input.txt"
@export var enable_render := false 
@export_global_file("*.py") var python_script_path: String

var exported_folders: Array[String] = []

func _ready():
	
	#render control
	if not enable_render:
		print("--- NORMAL MODE: Render disabled ---")
		return
	
	if not animation_player:
		push_error("Exporter Error: No AnimationPlayer assigned!")
		return

	# 1. Setup Viewport & UI
	get_viewport().size = export_resolution
	if use_transparency:
		get_viewport().transparent_bg = true
	
	_toggle_ui(false) # hides UI nodes in the specified group
	exported_folders.clear()

	# 2. Render Process
	for anim_name in animations_to_export:
		if animation_player.has_animation(anim_name):
			await capture_animation(anim_name)

	# 3. Trigger Conversion
	if exported_folders.size() > 0:
		await _trigger_python_conversion()
	
	# 4. Finalize
	_toggle_ui(true)
	print("--- SYSTEM: All processes finished. Quitting in seconds....---")
	await get_tree().create_timer(1.0).timeout
	get_tree().quit()

func capture_animation(anim_name: String):
	print("--- Rendering Animation: ", anim_name, " ---")
	var current_dir = base_path.path_join(anim_name)
	
	if not DirAccess.dir_exists_absolute(current_dir):
		DirAccess.make_dir_recursive_absolute(current_dir)
	else:
		var old_video = current_dir.path_join(anim_name + ".mov")
		if FileAccess.file_exists(old_video):
			DirAccess.remove_absolute(old_video)

	animation_player.play(anim_name)
	animation_player.seek(0.0, true)
	var frame_count = int(animation_player.get_animation(anim_name).length * fps)

	#render logic
	for i in range(frame_count + 1):
		animation_player.seek(float(i) / fps, true)
		await RenderingServer.frame_post_draw
		var img = get_viewport().get_texture().get_image()
		img.save_png(current_dir.path_join("frame_%05d.png" % i))
		if i % 15 == 0: print("  > Frame: ", i, "/", frame_count)
	
	exported_folders.append(current_dir)

func _trigger_python_conversion():
	print("--- SYSTEM: Updating input.txt ---")
	var file = FileAccess.open(input_txt_path, FileAccess.WRITE)
	if file:
		for folder in exported_folders:
			file.store_line(folder)
		file.close()
	
	print("--- SYSTEM: Starting Python Pipeline ---")
	var output = []
	var exit_code = OS.execute("python3", [python_script_path, input_txt_path], output, true)
	
	for line in output:
		print(line)
	
	if exit_code != 0:
		push_error("Python Pipeline Failed!")

func _toggle_ui(is_visible: bool):
	var ui_nodes = get_tree().get_nodes_in_group(ui_group_name)
	for node in ui_nodes:
		if node is CanvasItem:
			node.visible = is_visible
	print("UI Visibility Toggled: ", is_visible)
