#pragma once

#include <vector>
#include <memory>
#include <string>
#include "rigging_system.h"

namespace rigging {

struct PuppetPart {
    std::string name;
    std::unique_ptr<RiggedPart> mesh;
    std::unique_ptr<LatticeDeformer> deformer;
    std::unique_ptr<ParameterBinding> params;
};

class Puppet {
private:
    std::vector<PuppetPart> parts;

public:
    void addPart(std::string name, const std::vector<topology::Point2D>& points,
                 const std::vector<topology::Triangle>& tris, int w, int h) {
        auto part = std::make_unique<RiggedPart>(points, tris, w, h);
        auto deformer = std::make_unique<LatticeDeformer>(3, 3);
        auto params = std::make_unique<ParameterBinding>(deformer.get());

        deformer->bind(part.get());

        parts.push_back({ std::move(name), std::move(part), std::move(deformer), std::move(params) });
    }

    void update(float param_value) {
        for (auto& part : parts) {
            part.params->apply(param_value);
            part.deformer->apply();
            part.mesh->applyGPUUpdate();
        }
    }

    void draw() {
        for (auto& part : parts) {
            part.mesh->draw();
        }
    }

    std::vector<PuppetPart>& getParts() { return parts; }
};

} // namespace rigging
