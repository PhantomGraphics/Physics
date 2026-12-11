#include "DistanceConstraint.h"
#include <cmath>

namespace Phantom {
namespace Physics {

void DistanceConstraint::project(SoftParticleSoA& particles, float alphaHat) {
    // Keep the hot projection in scalar arithmetic: unoptimised GLM operators
    // otherwise add many out-of-line calls for every edge and solver iteration.
    auto& pa = particles.predicted[a];
    auto& pb = particles.predicted[b];
    float nx = pa.x - pb.x, ny = pa.y - pb.y, nz = pa.z - pb.z;
    float d = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (d < 1e-8f) return;

    float wa = particles.inverseMasses[a];
    float wb = particles.inverseMasses[b];

    float C = d - restLength;
    float w = wa + wb;
    if (w < 1e-10f) return;

    float dLambda = -(C + alphaHat * lambda) / (w + alphaHat);
    lambda += dLambda;

    nx /= d; ny /= d; nz /= d;
    const float sa = wa * dLambda, sb = -wb * dLambda;
    pa.x += sa * nx; pa.y += sa * ny; pa.z += sa * nz;
    pb.x += sb * nx; pb.y += sb * ny; pb.z += sb * nz;
}

} // namespace Physics
} // namespace Phantom
