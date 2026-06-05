#pragma once
#include "types.h"

// ==========================================================
// GEOMETRY EVALUATION PIPELINE
// ==========================================================

/**
 * @brief Mengevaluasi seluruh rantai deformasi dari posisi dasar ke posisi per-frame.
 * Fase ini mengimplementasikan Linear Morpher (Vertex Blend Core).
 * * @param ctx Konteks utama pipeline yang berisi susunan mesh dan pemetaan deformer.
 * @param solver Solver yang menyediakan buffer bobot global terkini.
 * @param delta_pool Pool data yang menampung seluruh delta modifikasi keyframe artis.
 */
void evaluate_deformation_pipeline(
    DeformationPipelineContext* ctx,
    const ParameterMatrixSolver* solver,
    const KeyframeDeltaPool* delta_pool
);

// Fast path: evaluate pipeline without resolving warp hierarchy (caller must resolve once)
void evaluate_deformation_pipeline_no_resolve(
    DeformationPipelineContext* ctx,
    const ParameterMatrixSolver* solver,
    const KeyframeDeltaPool* delta_pool
);