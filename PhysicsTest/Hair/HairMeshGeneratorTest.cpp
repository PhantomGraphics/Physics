#include "../pch.h"
#include "../../Core/Hair/HairMeshGenerator.h"
#include "../../Core/Hair/HairSolver.h"

using namespace Phantom::Physics;
using Phantom::Math::Vector3df;

namespace {
// A 2 x 2 m square in the XZ plane at y = 1, facing +Y, split into two triangles.
void square(std::vector<Vector3df>& p, std::vector<uint32_t>& t) {
    p = {{-1.f,1.f,-1.f},{1.f,1.f,-1.f},{1.f,1.f,1.f},{-1.f,1.f,1.f}};
    t = {0,2,1, 0,3,2}; // counter-clockwise seen from +Y
}
}

TEST(HairMeshGeneratorTest, RootsLieOnTheSurfaceAndFaceTheNormal) {
    std::vector<Vector3df> p; std::vector<uint32_t> t; square(p, t);
    HairMeshParams params; params.strands = 64; params.particlesPerStrand = 6;
    std::vector<HairStrandInput> out; std::vector<uint32_t> src;
    ASSERT_TRUE(generateHairFromMesh(out, p, t, params, &src));
    ASSERT_EQ(out.size(), 64u);
    ASSERT_EQ(src.size(), 64u);
    for (size_t i = 0; i < out.size(); ++i) {
        const auto& in = out[i];
        EXPECT_NEAR(in.root.position.y, 1.f, 1.e-5f);
        EXPECT_LE(std::abs(in.root.position.x), 1.f + 1.e-5f);
        EXPECT_LE(std::abs(in.root.position.z), 1.f + 1.e-5f);
        EXPECT_LT(glm::length(in.root.rotation*Vector3df(0.f,1.f,0.f) - Vector3df(0.f,1.f,0.f)), 1.e-4f);
        EXPECT_EQ(in.restPositions.size(), 6u);
        EXPECT_LT(glm::length(in.restPositions[0]), 1.e-6f);
        EXPECT_LT(src[i], 2u);
        float arc = 0.f;
        for (size_t j = 1; j < in.restPositions.size(); ++j) arc += glm::length(in.restPositions[j]-in.restPositions[j-1]);
        EXPECT_NEAR(arc, params.length, 1.e-4f);
    }
}

TEST(HairMeshGeneratorTest, DroopBendsTheTipTowardDown) {
    std::vector<Vector3df> p; std::vector<uint32_t> t; square(p, t);
    HairMeshParams straight, drooping;
    straight.droop = 0.f; drooping.droop = 1.f;
    std::vector<HairStrandInput> a, b;
    ASSERT_TRUE(generateHairFromMesh(a, p, t, straight));
    ASSERT_TRUE(generateHairFromMesh(b, p, t, drooping));
    const auto tipA = a[0].root.rotation*a[0].restPositions.back();
    const auto tipB = b[0].root.rotation*b[0].restPositions.back();
    EXPECT_NEAR(tipA.y, straight.length, 1.e-4f);
    EXPECT_LT(tipB.y, tipA.y);
}

TEST(HairMeshGeneratorTest, IsDeterministicAndSeedChangesTheRoots) {
    std::vector<Vector3df> p; std::vector<uint32_t> t; square(p, t);
    HairMeshParams params; params.variation.lengthVariation = 0.2f; params.variation.shapeVariation = 0.1f;
    std::vector<HairStrandInput> a, b, c;
    ASSERT_TRUE(generateHairFromMesh(a, p, t, params));
    ASSERT_TRUE(generateHairFromMesh(b, p, t, params));
    params.variation.seed = 7;
    ASSERT_TRUE(generateHairFromMesh(c, p, t, params));
    bool differs = false;
    for (size_t i = 0; i < a.size(); ++i) {
        EXPECT_EQ(a[i].root.position, b[i].root.position);
        EXPECT_EQ(a[i].restPositions, b[i].restPositions);
        differs = differs || a[i].root.position != c[i].root.position;
    }
    EXPECT_TRUE(differs);
}

TEST(HairMeshGeneratorTest, RejectsBadInputAndPreservesTheOutput) {
    std::vector<Vector3df> p; std::vector<uint32_t> t; square(p, t);
    std::vector<HairStrandInput> out(3);
    HairMeshParams bad; bad.strands = 0;
    EXPECT_FALSE(generateHairFromMesh(out, p, t, bad));
    bad = {}; bad.droop = 2.f;
    EXPECT_FALSE(generateHairFromMesh(out, p, t, bad));
    EXPECT_FALSE(generateHairFromMesh(out, p, {0,1}, HairMeshParams{}));
    EXPECT_FALSE(generateHairFromMesh(out, p, {0,1,9}, HairMeshParams{})); // out of range: nothing usable
    auto nan = p; nan[0].x = std::nanf("");
    EXPECT_FALSE(generateHairFromMesh(out, nan, t, HairMeshParams{}));
    EXPECT_EQ(out.size(), 3u);
}

TEST(HairMeshGeneratorTest, GuidesInitializeAndSimulateWithoutBlowingUp) {
    std::vector<Vector3df> p; std::vector<uint32_t> t; square(p, t);
    HairMeshParams params; params.strands = 20;
    std::vector<HairStrandInput> in;
    ASSERT_TRUE(generateHairFromMesh(in, p, t, params));
    HairStrands strands; ASSERT_TRUE(strands.initialize(in));
    HairSolver solver; ASSERT_TRUE(solver.setStrands(&strands));
    for (int i = 0; i < 120; ++i) ASSERT_TRUE(solver.step());
    EXPECT_EQ(solver.stats().nonFiniteCount, 0u);
    EXPECT_LT(solver.stats().maxRelativeLengthError, 0.05f);
}
