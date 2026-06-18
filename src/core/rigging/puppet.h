#pragma once

#include "rigging_system.h"
#include <memory>
#include <string>
#include <vector>

namespace rigging
{

/**
 * @brief Represents a single logical component of a puppet (e.g., an arm, an eye).
 * It bundles the visual mesh, the deformation logic, and the parameter control.
 */
struct PuppetPart
{
	std::string name; // Unique identifier for the part
	std::unique_ptr<RiggedPart> mesh; // The geometric data and GPU buffers
	std::unique_ptr<LatticeDeformer> deformer; // The grid-based deformation logic
	std::unique_ptr<ParameterBinding> params; // Maps external inputs to deformer movements
};

/**
 * @brief The Puppet class manages a collection of parts and handles the update/render loop.
 */
class Puppet
{
private:
	std::vector<PuppetPart> parts; // Container for all puppet components

public:
	/**
	 * @brief Creates and initializes a new puppet part.
	 * Sets up the mesh, a default 3x3 lattice, and binds them together.
	 */
	void addPart(
			std::string name,
			const std::vector<topology::Point2D> &points,
			const std::vector<topology::Triangle> &tris,
			int w,
			int h)

	{
		auto part = std::make_unique<RiggedPart>(points, tris, w, h); // Create mesh
		auto deformer = std::make_unique<LatticeDeformer>(3, 3); // Create 3x3 grid
		auto params = std::make_unique<ParameterBinding>(deformer.get()); // Create controller

		deformer->bind(part.get()); // Link the grid to the mesh vertices

		parts.push_back({ std::move(name), std::move(part), std::move(deformer), std::move(params) });
	}

	/**
	 * @brief Updates the puppet's state based on an input parameter (e.g., time or slider).
	 */
	void update(float param_value)
	{
		for (auto &part : parts)
		{
			part.params->apply(param_value); // 1. Move lattice points based on parameter
			part.deformer->apply(); // 2. Deform mesh vertices based on lattice
			part.mesh->applyGPUUpdate(); // 3. Upload new vertex positions to GPU
		}
	}

	/**
	 * @brief Renders all parts of the puppet.
	 */
	void draw()
	{
		for (auto &part : parts)
		{
			part.mesh->draw(); // Execute draw calls for the mesh
		}
	}

	/**
	 * @brief Provides access to the internal parts list for inspection or modification.
	 */
	std::vector<PuppetPart> &getParts() { return parts; }
};

} // namespace rigging
