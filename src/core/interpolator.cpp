#include "interpolator.h"

/** @brief Clamps a value between a minimum and maximum range.
 *  Used to ensure input slider values stay within valid parameter bounds. */
inline float clamp_value(float value, float min_val, float max_val)
{
	if (value < min_val)
		return min_val;
	if (value > max_val)
		return max_val;
	return value;
}

/** @brief Finds the index of the interval (bucket) containing the given value within a sorted coordinate array. */
static inline uint32_t find_bucket_index(const float *coords, uint32_t count, float value)
{
	uint32_t index = 0;
	for (uint32_t i = 1; i < count; ++i)
	{
		if (value >= coords[i])
		{
			index = i;
		}
		else
		{
			break;
		}
	}
	return index;
}

/** @brief Calculates the linear interpolation factor (0.0 to 1.0) for a value between two points. */
static inline float interpolate_weight(float value, float left_value, float right_value)
{
	float range = right_value - left_value;
	if (range <= 0.0f)
	{
		return 0.0f;
	}

	float t = (value - left_value) / range;
	if (t < 0.0f)
		return 0.0f;
	if (t > 1.0f)
		return 1.0f;
	return t;
}

// ==========================================================
// SOLVER CORE: Calculates keyframe weights based on input slider values
// ==========================================================
void solve_1d_parameters(
		ParameterMatrixSolver *solver,
		const ParameterConfig *configs,
		const float *input_values)
{
	// STEP 1: Reset all global keyframe weights to 0 at the start of the frame.
	for (uint32_t i = 0; i < solver->total_keyframes; ++i)
	{
		solver->global_keyframe_weights[i] = 0.0f;
	}

	// STEP 2: Evaluate each parameter defined in the solver
	for (uint32_t p = 0; p < solver->total_parameters; ++p)
	{
		const ParameterConfig &config = configs[p];
		uint32_t weight_offset = config.global_weight_offset;
		uint32_t coord_offset = config.coordinate_values_offset;
		uint32_t input_offset = config.input_values_offset;

		// Get the primary input value (e.g., X-axis of a controller)
		float x_in = clamp_value(input_values[input_offset], config.min_value, config.max_value);

		// Handle 2D Parameters (Bilinear Interpolation)
		if (config.parameter_dim == 2)
		{
			// Get the secondary input value (e.g., Y-axis of a controller)
			float y_in = clamp_value(input_values[input_offset + 1], config.min_value, config.max_value);
			uint32_t x_count = config.keyframe_count;
			uint32_t y_count = config.secondary_keyframe_count;
			uint32_t y_coord_offset = config.coordinate_values_offset_y;

			if (x_count == 0 || y_count == 0)
			{
				continue;
			}

			if (x_count == 1 && y_count == 1)
			{
				solver->global_keyframe_weights[weight_offset] = 1.0f;
				continue;
			}

			// Find the surrounding keyframe indices for both axes
			uint32_t x_left = find_bucket_index(&solver->global_keyframe_coordinates[coord_offset], x_count, x_in);
			uint32_t x_right = (x_left + 1 < x_count) ? x_left + 1 : x_left;
			uint32_t y_left = find_bucket_index(&solver->global_keyframe_coordinates[y_coord_offset], y_count, y_in);
			uint32_t y_right = (y_left + 1 < y_count) ? y_left + 1 : y_left;

			// Retrieve the actual coordinate values for the bounding box
			float x0 = solver->global_keyframe_coordinates[coord_offset + x_left];
			float x1 = solver->global_keyframe_coordinates[coord_offset + x_right];
			float y0 = solver->global_keyframe_coordinates[y_coord_offset + y_left];
			float y1 = solver->global_keyframe_coordinates[y_coord_offset + y_right];

			float tx = interpolate_weight(x_in, x0, x1);
			float ty = interpolate_weight(y_in, y0, y1);

			// Calculate the 4 weights for the corners of the 2D grid cell
			float w00 = (1.0f - tx) * (1.0f - ty);
			float w10 = tx * (1.0f - ty);
			float w01 = (1.0f - tx) * ty;
			float w11 = tx * ty;

			// Store weights in the global array
			solver->global_keyframe_weights[weight_offset + 0] = w00;
			solver->global_keyframe_weights[weight_offset + 1] = w10;
			solver->global_keyframe_weights[weight_offset + 2] = w01;
			solver->global_keyframe_weights[weight_offset + 3] = w11;
		}
		else
		{
			// Handle 1D Parameters (Linear Interpolation)
			uint32_t count = config.keyframe_count;
			if (count == 0U)
			{
				continue;
			}

			if (count == 1U)
			{
				solver->global_keyframe_weights[weight_offset] = 1.0f;
				continue;
			}

			// Find the two keyframes the input value falls between
			uint32_t left_idx = find_bucket_index(&solver->global_keyframe_coordinates[coord_offset], count, x_in);
			uint32_t right_idx = (left_idx + 1 < count) ? left_idx + 1 : left_idx;

			if (right_idx == left_idx)
			{
				solver->global_keyframe_weights[weight_offset + left_idx] = 1.0f;
				continue;
			}

			float k0 = solver->global_keyframe_coordinates[coord_offset + left_idx];
			float k1 = solver->global_keyframe_coordinates[coord_offset + right_idx];
			float t = interpolate_weight(x_in, k0, k1);

			// Distribute weight between the two keyframes
			solver->global_keyframe_weights[weight_offset + left_idx] = 1.0f - t;
			solver->global_keyframe_weights[weight_offset + right_idx] = t;
		}
	}
}
