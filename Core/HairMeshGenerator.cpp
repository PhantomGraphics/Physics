#include "HairMeshGenerator.h"
#include <algorithm>
#include <cmath>

namespace Phantom::Physics {
namespace {
using Math::Vector3df;

// Same integer hashing as HairGenerator.cpp: every sample is independent of earlier calls.
float sample(uint32_t seed, uint32_t strand, uint32_t channel) {
    uint32_t x = seed ^ (strand*0x9e3779b9u) ^ (channel*0x85ebca6bu);
    x ^= x >> 16; x *= 0x7feb352du;
    x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return static_cast<float>(x >> 8)*(2.f/16777216.f)-1.f; // [-1, 1)
}
float unit(uint32_t seed, uint32_t strand, uint32_t channel) { return 0.5f*(sample(seed,strand,channel)+1.f); }

bool finite(const Vector3df& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

// Shortest arc taking +Y to n (unit).
Math::Quaternion arcFromY(const Vector3df& n) {
    const float d = n.y;
    if (d < -0.9999f) return Math::Quaternion(0.f, 1.f, 0.f, 0.f); // half turn about X (w, x, y, z)
    const Vector3df axis = glm::cross(Vector3df(0.f,1.f,0.f), n);
    return glm::normalize(Math::Quaternion(1.f + d, axis.x, axis.y, axis.z));
}
}

bool generateHairFromMesh(std::vector<HairStrandInput>& output, const std::vector<Vector3df>& positions,
                          const std::vector<uint32_t>& triangles, const HairMeshParams& p,
                          std::vector<uint32_t>* sourceTriangles) {
    if (p.strands < 1 || p.strands > 10000 || p.particlesPerStrand < 2 || p.particlesPerStrand > 4096 ||
        p.strands > 1000000 / p.particlesPerStrand ||
        !std::isfinite(p.length) || p.length < 1.e-4f || p.length > 100.f ||
        !std::isfinite(p.droop) || p.droop < 0.f || p.droop > 1.f ||
        !finite(p.down) || glm::length(p.down) < 1.e-6f ||
        !validateHairVariation(p.variation) ||
        positions.size() < 3 || positions.size() > 4000000 || triangles.size() < 3 || triangles.size() % 3 != 0) return false;
    for (const auto& v : positions) if (!finite(v)) return false;

    // Usable triangles, area-weighted vertex normals and the cumulative area.
    std::vector<uint32_t> usable;
    std::vector<float> cumulative;
    std::vector<Vector3df> normals(positions.size(), Vector3df(0.f));
    double total = 0.0;
    for (size_t t = 0; t + 2 < triangles.size(); t += 3) {
        const uint32_t a = triangles[t], b = triangles[t+1], c = triangles[t+2];
        if (a >= positions.size() || b >= positions.size() || c >= positions.size()) continue;
        const Vector3df n = glm::cross(positions[b]-positions[a], positions[c]-positions[a]);
        const float area2 = glm::length(n);
        if (!(area2 > 1.e-12f) || !std::isfinite(area2)) continue;
        normals[a] += n; normals[b] += n; normals[c] += n; // length of n is twice the area: area weighting
        total += 0.5*area2;
        usable.push_back(static_cast<uint32_t>(t/3));
        cumulative.push_back(static_cast<float>(total));
    }
    if (usable.empty() || !(total > 0.0)) return false;
    const Vector3df down = glm::normalize(p.down);

    std::vector<HairStrandInput> result;
    std::vector<uint32_t> sources;
    result.reserve(p.strands);
    const auto& v = p.variation;
    for (int s = 0; s < p.strands; ++s) {
        // Triangle by area, then a uniform point inside it.
        const float pick = unit(v.seed, s, 10) * cumulative.back();
        size_t k = static_cast<size_t>(std::upper_bound(cumulative.begin(), cumulative.end(), pick) - cumulative.begin());
        k = std::min(k, usable.size()-1);
        const uint32_t tri = usable[k];
        const uint32_t ia = triangles[3*tri], ib = triangles[3*tri+1], ic = triangles[3*tri+2];
        float u = unit(v.seed, s, 11), w = unit(v.seed, s, 12);
        if (u + w > 1.f) { u = 1.f - u; w = 1.f - w; }
        const float a = 1.f - u - w;
        const Vector3df root = positions[ia]*a + positions[ib]*u + positions[ic]*w;
        Vector3df normal = normals[ia]*a + normals[ib]*u + normals[ic]*w;
        if (!(glm::length(normal) > 1.e-9f))
            normal = glm::cross(positions[ib]-positions[ia], positions[ic]-positions[ia]);
        normal = glm::normalize(normal);

        const float length = p.length*(1.f + v.lengthVariation*sample(v.seed,s,1));
        const float segment = length/static_cast<float>(p.particlesPerStrand-1);
        const Vector3df lateral(v.shapeVariation*length*sample(v.seed,s,2), 0.f, v.shapeVariation*length*sample(v.seed,s,3));
        // Rest shape in the mesh frame first, then into the root frame.
        std::vector<Vector3df> world(p.particlesPerStrand);
        world[0] = Vector3df(0.f);
        for (int j = 1; j < p.particlesPerStrand; ++j) {
            const float t = static_cast<float>(j-1)/static_cast<float>(p.particlesPerStrand-1);
            Vector3df dir = normal*(1.f - p.droop*t) + down*(p.droop*t);
            if (!(glm::length(dir) > 1.e-6f)) dir = down; // normal and down cancel exactly
            world[j] = world[j-1] + glm::normalize(dir)*segment;
        }
        for (int j = 1; j < p.particlesPerStrand; ++j) {
            const float t = static_cast<float>(j)/static_cast<float>(p.particlesPerStrand-1);
            world[j] += lateral*t*t;
        }
        HairStrandInput in;
        in.root.position = root;
        in.root.rotation = arcFromY(normal);
        const auto inverse = glm::inverse(in.root.rotation);
        in.restPositions.reserve(world.size());
        for (const auto& q : world) in.restPositions.push_back(inverse*q);
        in.restPositions[0] = Vector3df(0.f);
        result.push_back(std::move(in));
        sources.push_back(tri);
    }
    output = std::move(result);
    if (sourceTriangles) *sourceTriangles = std::move(sources);
    return true;
}

} // namespace Phantom::Physics
