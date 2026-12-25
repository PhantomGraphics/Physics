#include "MeshClothBody.h"
#include "BendConstraint.h"
#include "../Common/DistanceConstraint.h"
#include "../Common/PinConstraint.h"

#include <algorithm>
#include <cstdint>
#include <map>

namespace Phantom {
namespace Physics {

MeshClothBody::MeshClothBody(const MeshClothParams& p) : params_(p) {
    const size_t n = p.positions.size();
    for (const auto& position : p.positions) {
        SoftParticle particle;
        particle.position = particle.predicted = position;
        mesh_.particles.push_back(particle);
    }
    mesh_.faces = p.triangles;

    std::vector<float> area(n, 0.f);
    // edge (low, high) -> the vertex opposite to it in each triangle that uses it
    std::map<std::pair<int, int>, std::vector<int>> edges;
    for (const auto& f : p.triangles) {
        const float a = 0.5f * glm::length(glm::cross(p.positions[f.b] - p.positions[f.a], p.positions[f.c] - p.positions[f.a]));
        const int v[3] = { f.a, f.b, f.c };
        for (int k = 0; k < 3; ++k) {
            area[v[k]] += a / 3.f;
            const int i = v[k], j = v[(k + 1) % 3];
            edges[std::minmax(i, j)].push_back(v[(k + 2) % 3]);
        }
    }

    float total = 0.f;
    int used = 0;
    for (float a : area)
        if (a > 0.f) { total += a; ++used; }
    const float mean = used > 0 ? total / used : 0.f;
    for (size_t i = 0; i < n; ++i)
        // A vertex without area (unused, or only on degenerate triangles) keeps the average mass;
        // very small areas are limited so one sliver cannot make a particle weightless.
        mesh_.particles.inverseMasses[i] = (mean > 0.f && area[i] > 0.f) ? std::min(mean / area[i], 100.f) : 1.f;

    for (const auto& [edge, opposite] : edges) {
        mesh_.edges.push_back({ edge.first, edge.second, glm::length(p.positions[edge.first] - p.positions[edge.second]) });
        for (size_t k = 1; k < opposite.size(); ++k)
            if (opposite[k] != opposite[0])
                hinges_.push_back({ edge.first, edge.second, opposite[0], opposite[k] });
    }
    mesh_.numStructuralEdges = static_cast<int>(mesh_.edges.size());
}

void MeshClothBody::build(XPBDSolver& solver) {
    PinConstraint pins;
    pins.indices = params_.pins;
    pins.apply(mesh_.particles);

    for (const auto& e : mesh_.edges) {
        auto c = std::make_unique<DistanceConstraint>();
        c->alpha      = params_.distAlpha;
        c->a          = e.a;
        c->b          = e.b;
        c->restLength = e.restLength;
        solver.addConstraint(std::move(c));
    }

    const auto& x = params_.positions;
    for (const auto& h : hinges_) {
        const auto edge = x[h.i1] - x[h.i0];
        const auto n0 = glm::cross(edge, x[h.i2] - x[h.i0]);
        const auto n1 = glm::cross(edge, x[h.i3] - x[h.i0]);
        const float l0 = glm::length(n0), l1 = glm::length(n1);
        if (l0 < 1e-8f || l1 < 1e-8f) continue;
        auto c = std::make_unique<BendConstraint>();
        c->alpha   = params_.bendAlpha;
        c->i0 = h.i0; c->i1 = h.i1; c->i2 = h.i2; c->i3 = h.i3;
        c->restCos = glm::clamp(glm::dot(n0 / l0, n1 / l1), -1.f, 1.f);
        solver.addConstraint(std::move(c));
    }
}

} // namespace Physics
} // namespace Phantom
