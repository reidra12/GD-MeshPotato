# MeshPotato Core API Reference

## Purpose

`src/core/` is the engine-agnostic runtime for MeshPotato deformation. It provides:

- core mesh and warp grid data structures
- parameter solver weight generation
- morph target blending
- free-form warp grid deformation
- pipeline execution
- GPU output marshalling

The core is intentionally independent of any renderer. Raylib integration is optional and isolated from the default core API.

## Build model

- `MeshPotatoCore` builds by default without Raylib.
- The Raylib editor app is optional and enabled only with `-DBUILD_RAYLIB_APP=ON`.
- Core consumers can link against the static library without requiring `external/raylib`.

## Core Data Structures

### `MeshVertexPool`

A mesh pool using Structure-of-Arrays storage.

Fields:
- `vertex_count`: number of vertices.
- `base_x`, `base_y`: bind-pose mesh positions.
- `texture_u`, `texture_v`: per-vertex UV coordinates.
- `curr_x`, `curr_y`: runtime deformed positions.
- `gpu_output`: interleaved GPU vertex buffer.
- `gpu_output_storage`: owned storage backing `gpu_output`.

Usage:
- set `base_*` and `texture_*` once during load.
- `curr_*` is written by the deformation pipeline each frame.
- `gpu_output` is filled by `marshal_gpu_output()` and passed to renderers.

### `ParameterConfig`

Defines a single animation parameter and its keyframe layout.

Fields:
- `min_value`, `max_value`: valid input range.
- `keyframe_count`: number of keyframes along the primary axis.
- `secondary_keyframe_count`: secondary axis count for 2D parameters.
- `global_weight_offset`: offset into the solver weight buffer.
- `coordinate_values_offset`: offset into the global X coordinate array.
- `coordinate_values_offset_y`: offset into the global Y coordinate array for 2D parameters.
- `input_values_offset`: offset into `input_values` for this parameter.
- `parameter_dim`: `1` for 1D, `2` for 2D.

### `ParameterMatrixSolver`

Contains global solver buffers and state.

Fields:
- `total_parameters`: total parameter count.
- `total_keyframes`: flattened number of keyframe entries.
- `global_keyframe_coordinates`: contiguous keyframe coordinates.
- `global_keyframe_weights`: active weights for the current frame.
- `is_edit_mode`: `0` for playback, `1` for edit mode.
- `active_edit_keyframe`: currently edited keyframe index, or `-1`.

### `KeyframeDeltaPool`

Stores morph deltas for the entire animation.

Fields:
- `total_keyframes`: number of keyframes.
- `vertex_count`: mesh vertex count.
- `delta_x`, `delta_y`: flattened delta arrays indexed by `[keyframe_index * vertex_count + vertex_index]`.

### `WarpGridVertexBinding`

Maps a mesh vertex into a warp cell.

Fields:
- `control_indices[4]`: quad corner indices.
- `u_weight`, `v_weight`: bilinear weights.

### `WarpGridControlBinding`

Maps a child control handle to parent controls.

Fields:
- `control_indices[4]`: parent control indices.
- `u_weight`, `v_weight`: bilinear interpolation weights.

### `WarpGridPool`

Represents a free-form warp grid deformer.

Fields:
- `total_grid_points`: number of grid controls.
- `total_bound_vertices`: number of vertices bound to this grid.
- `control_x_base`, `control_y_base`: untransformed control positions.
- `control_x`, `control_y`: active control positions after parent resolve.
- `transformed_control_x`, `transformed_control_y`: optional scratch buffers.
- `transformed_control_storage_x`, `transformed_control_storage_y`: owned scratch storage.
- `parent_warp_index`: parent index or `-1` for root.
- `control_point_bindings`: child-to-parent control mapping.
- `vertex_bindings`: per-vertex warp cell binding data.

### `DeformationPipelineContext`

Binds meshes, warp grids, and deformer relationships.

Fields:
- `mesh_count`: number of meshes.
- `warp_count`: number of warp grids.
- `meshes`: pointer to `MeshVertexPool` array.
- `warps`: pointer to `WarpGridPool` array.
- `mesh_deformer_map`: maps mesh index to controlling warp index.

## API Reference

### `src/core/interpolator.h`

```cpp
void solve_1d_parameters(ParameterMatrixSolver* solver, const ParameterConfig* configs, const float* input_values)
```
Purpose:
- generate active keyframe weights for 1D parameters.

Parameters:
- `solver`: solver state containing global weight and coordinate buffers.
- `configs`: parameter definitions.
- `input_values`: current runtime parameter values.

Behavior:
- computes weights for every configured keyframe.
- populates `solver->global_keyframe_weights`.

### `src/core/morph.h`

```cpp
void reset_mesh_to_base(MeshVertexPool* mesh)
```
Purpose:
- restore a mesh to its bind pose.

Parameters:
- `mesh`: mesh pool to reset.

Behavior:
- copies `base_x/base_y` into `curr_x/curr_y`.
- does not modify UV or GPU output data.

```cpp
void apply_morph_deltas(MeshVertexPool* mesh, const ParameterMatrixSolver* solver, const KeyframeDeltaPool* delta_pool)
```
Purpose:
- apply weighted morph deltas and update runtime vertex positions.

Parameters:
- `mesh`: target mesh pool.
- `solver`: current solver weights.
- `delta_pool`: keyframe deltas.

Behavior:
- reads base positions and delta arrays.
- writes final deformed positions to `mesh->curr_x` / `mesh->curr_y`.

```cpp
void update_keyframe_delta_from_editor(KeyframeDeltaPool* delta_pool, const MeshVertexPool* mesh, const ParameterMatrixSolver* solver, uint32_t keyframe_index, uint32_t vertex_index, float editor_x, float editor_y)
```
Purpose:
- update a keyframe delta from editor-driven vertex movement.

Parameters:
- `delta_pool`: delta storage to modify.
- `mesh`: current mesh state for reference.
- `solver`: solver context.
- `keyframe_index`: edited keyframe.
- `vertex_index`: edited vertex.
- `editor_x`, `editor_y`: desired new vertex position.

Behavior:
- calculates and stores the delta relative to the original base pose.

### `src/core/deformers/warp_grid.h`

```cpp
void resolve_warp_grid_hierarchy(WarpGridPool* warps, uint32_t warp_count)
```
Purpose:
- resolve hierarchical warp grid transforms.

Parameters:
- `warps`: array of warp grids.
- `warp_count`: number of grids.

Behavior:
- computes active child control positions from parent grids.
- updates `control_x/control_y` for every grid.

```cpp
void evaluate_warp_grid_forward(MeshVertexPool* mesh, const WarpGridPool* warp)
```
Purpose:
- deform mesh vertices using a warp grid.

Parameters:
- `mesh`: mesh to deform.
- `warp`: active warp grid.

Behavior:
- evaluates bilinear warp for every bound vertex.
- writes results into `mesh->curr_x` / `mesh->curr_y`.

```cpp
void propagate_inverse_to_parent(WarpGridPool* warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y)
```
Purpose:
- propagate child control edits back into the parent grid.

Parameters:
- `warps`: warp grids collection.
- `warp_count`: number of grids.
- `src_warp_index`: child grid index.
- `child_control_index`: index of edited child control.
- `target_x`, `target_y`: desired target position.

Behavior:
- updates parent control handles to move the child toward the target.

```cpp
void free_warp_transformed_buffers(WarpGridPool* warps, uint32_t warp_count)
```
Purpose:
- release temporary warped control scratch memory.

Parameters:
- `warps`: warp grids collection.
- `warp_count`: number of grids.

Behavior:
- frees any lazily allocated transformed control arrays.

```cpp
void inverse_solve_child_control(WarpGridPool* warps, uint32_t warp_count, uint32_t src_warp_index, uint32_t child_control_index, float target_x, float target_y, uint32_t iterations)
```
Purpose:
- iteratively refine inverse warp edits.

Parameters:
- `warps`: warp grids collection.
- `warp_count`: number of grids.
- `src_warp_index`: child grid index.
- `child_control_index`: edited control index.
- `target_x`, `target_y`: desired position.
- `iterations`: max refinement passes.

Behavior:
- repeatedly propagates edits and recomputes hierarchy until convergence.

### `src/core/pipeline.h`

```cpp
void evaluate_deformation_pipeline(DeformationPipelineContext* ctx, const ParameterMatrixSolver* solver, const KeyframeDeltaPool* delta_pool)
```
Purpose:
- execute the full deformation pipeline for all meshes.

Parameters:
- `ctx`: pipeline context linking meshes and warp grids.
- `solver`: solver state with current weights.
- `delta_pool`: morph delta data.

Behavior:
- resets meshes to bind pose.
- applies morph deltas.
- resolves warp hierarchy.
- evaluates warp deformation.
- leaves data ready for GPU marshalling.

```cpp
void evaluate_deformation_pipeline_no_resolve(DeformationPipelineContext* ctx, const ParameterMatrixSolver* solver, const KeyframeDeltaPool* delta_pool)
```
Purpose:
- pipeline execution when warp hierarchy is already resolved.

Parameters:
- same as `evaluate_deformation_pipeline`.

Behavior:
- skips repeated warp hierarchy resolution.
- useful for static grid topology with incremental parameter updates.

### `src/core/gpu_output.h`

```cpp
float* allocate_gpu_output_buffer(MeshVertexPool* mesh)
```
Purpose:
- reserve an interleaved GPU output buffer.

Parameters:
- `mesh`: mesh pool receiving the buffer.

Return:
- pointer to allocated float array, or `nullptr`.

Behavior:
- sets `mesh->gpu_output`.
- reserves owned storage in `gpu_output_storage`.

```cpp
void free_gpu_output_buffer(MeshVertexPool* mesh)
```
Purpose:
- free the mesh GPU output buffer.

Parameters:
- `mesh`: mesh pool whose buffer should be freed.

Behavior:
- clears `mesh->gpu_output` and storage.

```cpp
void marshal_gpu_output(MeshVertexPool* mesh)
```
Purpose:
- write deformed vertex data into interleaved GPU format.

Parameters:
- `mesh`: mesh pool with valid `curr_x/curr_y` and UVs.

Behavior:
- writes `[X, Y, U, V]` for every vertex.
- total size is `vertex_count * 4` floats.

## Renderer Integration

The core exposes render-friendly data, but not rendering itself.

Recommended boundaries:
- use `MeshVertexPool` and `WarpGridPool` in the core layer.
- marshal output with `marshal_gpu_output()`.
- implement engine-specific upload/render logic separately.

### Optional Raylib adapter

Raylib adapter code is separate from the core API:
- `src/core/mesh_adapter.cpp`
- `src/core/mesh_adapter.h`

It is not required by `MeshPotatoCore` and should remain a renderer-specific integration layer.

## Example flow

1. initialize `MeshVertexPool` and fill `base_*` and UV arrays.
2. allocate `gpu_output` via `allocate_gpu_output_buffer()`.
3. create `KeyframeDeltaPool` and fill deltas.
4. configure `ParameterConfig` and `ParameterMatrixSolver`.
5. initialize `WarpGridPool` and `DeformationPipelineContext`.
6. each frame:
   - call `solve_1d_parameters()`
   - call `evaluate_deformation_pipeline()`
   - call `marshal_gpu_output()`
   - push `gpu_output` to renderer.

## GDExtension guidance

- expose pure core APIs through a separate C wrapper.
- keep renderer-specific code outside `src/core/`.
- marshal Godot arrays into `MeshVertexPool` and `KeyframeDeltaPool`.

## Summary

The core API is a pure deformation backend. It provides explicit function-level entry points for solver, morph, warp, pipeline, and GPU output operations. `src/core/` is now suitable as the engine-agnostic backend for Godot GDExtension integration.

---

If you want, I can also generate a second document showing a proposed `GDExtension` wrapper API and sample Godot usage patterns.