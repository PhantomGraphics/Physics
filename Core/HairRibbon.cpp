#include "HairRibbon.h"
#include <algorithm>
#include <cmath>

namespace Phantom::Physics {
namespace {
using Math::Vector3df;
bool finite(const Vector3df& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
// Scale before normalization to avoid overflow for finite large coordinates.
Vector3df unit(const Vector3df& v, const Vector3df& fallback) {
    float scale = std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
    if (!(scale > 1.e-20f)) return fallback;
    return glm::normalize(v / scale);
}
Vector3df perpendicular(const Vector3df& tangent) {
    const Vector3df axis = std::abs(tangent.x) < 0.8f ? Vector3df(1,0,0) : Vector3df(0,1,0);
    return unit(glm::cross(tangent, axis), Vector3df(0,0,1));
}
}
bool generateHairRibbon(HairRibbonMesh& output, std::span<const Vector3df> particles,
                        std::span<const size_t> offsets, const HairRibbonView& view,
                        const HairRibbonParams& params) {
    if (particles.size() > 1000000 || offsets.empty() || offsets.front() != 0 || offsets.back() != particles.size() ||
        !finite(view.position) || !finite(view.direction) ||
        (view.orthographic && glm::dot(view.direction, view.direction) < 1.e-20f) ||
        !std::isfinite(params.width) || params.width <= 0.f ||
        !std::isfinite(params.tipWidthRatio) || params.tipWidthRatio < 0.f || params.tipWidthRatio > 1.f) return false;
    for (const auto& p : particles) if (!finite(p)) return false;
    for (size_t s = 1; s < offsets.size(); ++s)
        if (offsets[s] > particles.size() || offsets[s] <= offsets[s-1] || offsets[s]-offsets[s-1] < 2) return false;
    if (!particles.empty() && offsets.size() < 2) return false;
    HairRibbonMesh next;
    const size_t sides = params.doubleSided ? 2 : 1;
    next.vertices.reserve(particles.size()*2*sides);
    next.indices.reserve((particles.size() - (offsets.size()-1))*6*sides);
    const Vector3df defaultView = unit(view.direction, Vector3df(0,0,1));
    for (size_t s = 1; s < offsets.size(); ++s) {
        size_t start = offsets[s-1], count = offsets[s]-start;
        std::vector<float> lengths(count, 0.f);
        for (size_t j = 1; j < count; ++j) {
            float segment = glm::length(particles[start+j]-particles[start+j-1]);
            lengths[j] = lengths[j-1]+segment;
            if (!std::isfinite(lengths[j])) return false;
        }
        uint32_t base = static_cast<uint32_t>(next.vertices.size());
        Vector3df previousTangent(0,1,0), previousSide(0.f);
        for (size_t j = 0; j < count; ++j) {
            size_t i = start+j;
            const auto& center = particles[i];
            auto delta = particles[start+std::min(j+1,count-1)] - particles[start+(j ? j-1 : 0)];
            if (!finite(delta)) return false;
            Vector3df tangent = unit(delta, previousTangent);
            previousTangent = tangent;
            Vector3df toward = view.orthographic ? defaultView : unit(view.position-center, defaultView);
            if (!finite(toward)) return false;
            Vector3df side = glm::cross(tangent, toward);
            if (glm::dot(side,side) < 1.e-10f)
                side = previousSide-tangent*glm::dot(previousSide,tangent);
            side = unit(side, perpendicular(tangent));
            // Avoid a twisted quad when the view crosses a strand tangent.
            if (glm::dot(side, previousSide) < 0.f) side = -side;
            previousSide = side;
            Vector3df normal = unit(glm::cross(side,tangent), toward);
            float t = lengths.back() > 1.e-20f ? lengths[j]/lengths.back() : static_cast<float>(j)/static_cast<float>(count-1);
            float half = params.width*0.5f*(1.f+(params.tipWidthRatio-1.f)*t);
            Vector3df left = center-side*half, right = center+side*half;
            if (!finite(left) || !finite(right)) return false;
            next.vertices.push_back({left,normal,0.f,t});
            next.vertices.push_back({right,normal,1.f,t});
        }
        auto triangles = [&](uint32_t first, bool back) {
            for (size_t j = 0; j+1 < count; ++j) {
                uint32_t a = first+static_cast<uint32_t>(2*j), b = a+2;
                if (back) next.indices.insert(next.indices.end(), {a,b+1,a+1,a,b,b+1});
                else next.indices.insert(next.indices.end(), {a,a+1,b+1,a,b+1,b});
            }
        };
        triangles(base,false);
        if (params.doubleSided) {
            uint32_t back = static_cast<uint32_t>(next.vertices.size());
            for (size_t j = 0; j < count*2; ++j) {
                auto v = next.vertices[base+j]; v.normal = -v.normal;
                next.vertices.push_back(v);
            }
            triangles(back,true);
        }
    }
    output = std::move(next);
    return true;
}
} // namespace Phantom::Physics
