#include "VolumeConstraint.h"

namespace Phantom {
namespace Physics {

// 四面体体積のグラジェント:
//   V = dot(p_b - p_a, cross(p_c - p_a, p_d - p_a)) / 6
//   ∂V/∂p_b = cross(p_c-p_a, p_d-p_a) / 6
//   ∂V/∂p_c = cross(p_d-p_a, p_b-p_a) / 6
//   ∂V/∂p_d = cross(p_b-p_a, p_c-p_a) / 6
//   ∂V/∂p_a = -(∂V/∂p_b + ∂V/∂p_c + ∂V/∂p_d)  (並進不変)
void VolumeConstraint::project(SoftParticleSoA& particles, float alphaHat) {
    // Scalar components avoid out-of-line GLM calls in Debug's innermost loop.
    auto& predA = particles.predicted[a];
    auto& predB = particles.predicted[b];
    auto& predC = particles.predicted[c];
    auto& predD = particles.predicted[d];
    const float abx = predB.x - predA.x, aby = predB.y - predA.y, abz = predB.z - predA.z;
    const float acx = predC.x - predA.x, acy = predC.y - predA.y, acz = predC.z - predA.z;
    const float adx = predD.x - predA.x, ady = predD.y - predA.y, adz = predD.z - predA.z;
    const float bcx = acy * adz - ady * acz;
    const float bcy = acz * adx - adz * acx;
    const float bcz = acx * ady - adx * acy;

    float V = (abx * bcx + aby * bcy + abz * bcz) / 6.f;
    float C = V - restVolume;
    if (std::abs(C) < 1e-10f) return;

    const float gbx = bcx / 6.f, gby = bcy / 6.f, gbz = bcz / 6.f;
    const float gcx = (ady * abz - aby * adz) / 6.f;
    const float gcy = (adz * abx - abz * adx) / 6.f;
    const float gcz = (adx * aby - abx * ady) / 6.f;
    const float gdx = (aby * acz - acy * abz) / 6.f;
    const float gdy = (abz * acx - acz * abx) / 6.f;
    const float gdz = (abx * acy - acx * aby) / 6.f;
    const float gax = -(gbx + gcx + gdx), gay = -(gby + gcy + gdy), gaz = -(gbz + gcz + gdz);

    float wa = particles.inverseMasses[a];
    float wb = particles.inverseMasses[b];
    float wc = particles.inverseMasses[c];
    float wd = particles.inverseMasses[d];

    float w = wa * (gax * gax + gay * gay + gaz * gaz)
            + wb * (gbx * gbx + gby * gby + gbz * gbz)
            + wc * (gcx * gcx + gcy * gcy + gcz * gcz)
            + wd * (gdx * gdx + gdy * gdy + gdz * gdz);
    if (w < 1e-10f) return;

    float dLambda = -(C + alphaHat * lambda) / (w + alphaHat);
    lambda += dLambda;

    const float sa = wa * dLambda, sb = wb * dLambda, sc = wc * dLambda, sd = wd * dLambda;
    predA.x += sa * gax; predA.y += sa * gay; predA.z += sa * gaz;
    predB.x += sb * gbx; predB.y += sb * gby; predB.z += sb * gbz;
    predC.x += sc * gcx; predC.y += sc * gcy; predC.z += sc * gcz;
    predD.x += sd * gdx; predD.y += sd * gdy; predD.z += sd * gdz;
}

} // namespace Physics
} // namespace Phantom
