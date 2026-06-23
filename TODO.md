Optimized tool selection 

## TODO for turning this prototype into a mesh editor

### 1. Stabilize the current Godot integration
- [x] Store warp grid metadata in `MeshPotatoNode` (`columns`, `rows`, `cell_width`, `cell_height`, `offset`)
- [x] Make `initialize_warp_grid()` fully safe:
  - allocate / free all warp arrays
  - initialize `vertex_bindings`
  - set `total_bound_vertices`
- [x] Fix `set_warp_control_point()` to use stored grid dimensions instead of hard-coded `2`
- [x] Harden `update_warp_deformation()` with null / binding checks
- [x] Add safe destructor cleanup for all native allocations

### 2. Complete the mesh deformation path
- [x] Ensure `generate_topology()` + `initialize_deformation_state()` works for arbitrary point sets
- [x] Ensure `set_render_mesh()` and `update_deformation()` correctly update the `ArrayMesh`
- [x] Verify `resolve_warp_grid_hierarchy()` + `evaluate_warp_grid_forward()` are actually used
- [x] Add a small fallback path if warp bindings are missing so Godot does not crash

### 3. Add runtime editing in Godot
- [x] Extend `MeshPotatoNode` with editor-friendly methods:
  - `select_vertex(index)`
  - `move_vertex(index, Vector2)`
  - `select_warp_handle(col, row)`
  - `move_warp_handle(col, row, Vector2)`
- [x] Improve mesh_potato_node.gd to draw:
  - mesh vertices
  - warp control handles
  - selection/highlight state
- [x] Add drag interaction in `_input` / `_unhandled_input`
- [x] Support switching modes: vertex edit vs warp edit

### 4. Add mesh editing features
- [ ] Support non-hard-coded point input, not just the 5-point demo
- [ ] Add tools to:
  - insert/remove vertices
  - rebuild triangulation
  - change grid resolution
- [ ] Add ability to rebind mesh vertices into the warp grid after topology changes

### 5. Add morph / keyframe editing
- [ ] Wire `ParameterMatrixSolver` and `KeyframeDeltaPool` into Godot
- [ ] Expose morph keyframe editing APIs
- [ ] Use `solve_1d_parameters()` + `apply_morph_deltas()` before warp evaluation
- [ ] Add UI for selecting keyframes and editing vertex deltas

### 6. Build editor UI / plugin layer
- [ ] Create a Godot `EditorPlugin` or tool panel
- [ ] Add UI buttons for:
  - select
  - vertex edit
  - warp edit
  - morph edit
  - topology edit
- [ ] Use `UndoRedo` for all edit operations
- [ ] Save editor state into the scene/resource

### 7. Add persistence and export
- [ ] Add save/load support for:
  - topology
  - warp grid state
  - morph deltas
- [ ] Add export pipeline for edited meshes
- [ ] Add support for importing external meshes or point clouds later

### 8. Polish and document
- [ ] Add sample scenes for each editing mode
- [ ] Document the Godot API / usage flow
- [ ] Add debugging/logging for invalid warp or mesh state
- [ ] Add small tests or validation scenes

---

## Priority order
1. Stabilize native node + warp binding
2. Add safe Godot runtime editing
3. Add morph/keyframe support
4. Build editor UI / undo
5. Add persistence/export

This is the concrete roadmap from your current codebase toward a usable multi-function mesh editor.


## Progress toward a Godot frontend

### What you already have
- A real GDExtension backend in mesh_potato_node.cpp / mesh_potato_node.h
- A Godot script frontend example in mesh_potato_node.gd
  - builds topology
  - creates an `ArrayMesh`
  - initializes C++ deformation memory
  - initializes warp-grid deformation
  - updates the C++ warp grid at runtime
- A Godot scene bundle under scenes
- A functioning connection from Godot to C++ via register_types.cpp

### What this means
- You are already on the right track for a Godot-based frontend.
- The core GDExtension integration is present and working as a runtime demo.
- You have a working runtime front-end prototype, not just a pure C++ library.

### What is still missing
- A full editor-style frontend:
  - `EditorPlugin` / tool script integration
  - UI panels for parameters, controls, rigging, asset import/export
  - scene editor handles and node inspector tooling
  - character creation workflow / project asset management
- A complete `inochi2d`-style creator UI
- Higher-level frontend logic beyond the current runtime demo

## Summary
- For a Godot runtime prototype: you are already partway there.
- For a full Godot frontend/editor app: you are still early and mostly have the low-level runtime foundation.
- In other words: good progress on the Godot extension hookup and runtime demo, but the actual Godot frontend/editor layer still needs significant work.