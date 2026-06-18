/** @file interpolator.h - Core logic for calculating keyframe influence weights. */
#pragma once
#include "types.h"

/**
 * @brief Solves the parameter matrix to determine how much each keyframe affects the current frame.
 *
 * This function iterates through all defined parameters (like "Eye Open" or "Body Turn"),
 * takes the current input values (slider positions), and calculates weights.
 *
 * It supports:
 * 1. 1D Parameters: Linear interpolation between two adjacent keyframes.
 * 2. 2D Parameters: Bilinear interpolation within a 4-keyframe grid cell.
 *
 * @param solver The solver state containing global keyframe weights and coordinates.
 * @param configs Array of configuration data defining the structure of each parameter.
 * @param input_values Array of raw float inputs (e.g., from UI sliders or tracking data).
 */
void solve_1d_parameters(
		ParameterMatrixSolver *solver,
		const ParameterConfig *configs,
		const float *input_values);
