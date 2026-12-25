#include "../pch.h"
#include "../../Core/Hair/HairRibbon.h"
#include "../../Core/Hair/HairFollowers.h"
#include <limits>

using namespace Phantom::Physics;
using Phantom::Math::Vector3df;

TEST(HairRibbonTest, FacesPerspectiveCameraAndTapersByArcLength) {
    std::vector<Vector3df> points{{0,0,0},{0,1,0},{0,3,0}};
    std::vector<size_t> offsets{0,3};
    HairRibbonParams p; p.width = 0.2f; p.tipWidthRatio = 0.25f; p.doubleSided = false;
    for (auto eye : {Vector3df(0,0,5),Vector3df(5,0,0),Vector3df(-3,1,4)}) {
        HairRibbonView view; view.position = eye;
        HairRibbonMesh mesh;
        ASSERT_TRUE(generateHairRibbon(mesh,points,offsets,view,p));
        ASSERT_EQ(mesh.vertices.size(),6u); ASSERT_EQ(mesh.indices.size(),12u);
        for (size_t j = 0; j < points.size(); ++j) {
            auto left = mesh.vertices[2*j], right = mesh.vertices[2*j+1];
            EXPECT_LT(glm::length((left.position+right.position)*0.5f-points[j]),1.e-6f);
            EXPECT_NEAR(glm::length(right.position-left.position),p.width*(1.f-0.75f*points[j].y/3.f),1.e-6f);
            EXPECT_NEAR(glm::dot(glm::normalize(right.position-left.position),glm::normalize(eye-points[j])),0.f,1.e-5f);
            EXPECT_NEAR(left.v,points[j].y/3.f,1.e-6f);
            EXPECT_EQ(left.u,0.f); EXPECT_EQ(right.u,1.f);
        }
    }
}

TEST(HairRibbonTest, OrthographicWidthIsIndependentOfCameraPosition) {
    std::vector<Vector3df> points{{0,0,0},{0,1,0}};
    std::vector<size_t> offsets{0,2};
    HairRibbonView view; view.orthographic = true; view.direction = {1,0,0};
    HairRibbonMesh a,b;
    ASSERT_TRUE(generateHairRibbon(a,points,offsets,view));
    view.position = {10,20,30};
    ASSERT_TRUE(generateHairRibbon(b,points,offsets,view));
    for (size_t i = 0; i < a.vertices.size(); ++i) {
        EXPECT_EQ(a.vertices[i].position,b.vertices[i].position);
        EXPECT_NEAR(a.vertices[i].position.x,0.f,1.e-6f);
    }
}

TEST(HairRibbonTest, BackFacesHaveOppositeNormalsAndWinding) {
    std::vector<Vector3df> points{{0,0,0},{0,1,0},{2,0,0},{2,1,0},{2,2,0}};
    std::vector<size_t> offsets{0,2,5};
    HairRibbonMesh mesh;
    ASSERT_TRUE(generateHairRibbon(mesh,points,offsets,{}));
    ASSERT_EQ(mesh.vertices.size(),20u); ASSERT_EQ(mesh.indices.size(),36u);
    for (auto [base,count] : {std::pair<size_t,size_t>{0,4},{8,6}})
        for (size_t i = 0; i < count; ++i) {
            EXPECT_EQ(mesh.vertices[base+i].position,mesh.vertices[base+count+i].position);
            EXPECT_EQ(mesh.vertices[base+i].normal,-mesh.vertices[base+count+i].normal);
        }
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        ASSERT_LT(mesh.indices[i+2],mesh.vertices.size());
        const auto& a = mesh.vertices[mesh.indices[i]];
        const auto& b = mesh.vertices[mesh.indices[i+1]];
        const auto& c = mesh.vertices[mesh.indices[i+2]];
        EXPECT_GT(glm::dot(glm::cross(b.position-a.position,c.position-a.position),a.normal),0.f);
    }
}

TEST(HairRibbonTest, ParallelViewsRepeatedPointsAndCollapsedStrandsStayFinite) {
    for (auto points : {std::vector<Vector3df>{{0,0,0},{0,0,0},{0,1,0},{0,2,0}},
                        std::vector<Vector3df>(4,Vector3df(0.f))}) {
        HairRibbonView view; view.position = {0,0,0}; view.direction = {0,1,0};
        std::vector<size_t> offsets{0,points.size()};
        HairRibbonMesh mesh;
        ASSERT_TRUE(generateHairRibbon(mesh,points,offsets,view));
        for (const auto& v : mesh.vertices) {
            EXPECT_TRUE(std::isfinite(v.position.x+v.position.y+v.position.z));
            EXPECT_NEAR(glm::length(v.normal),1.f,1.e-6f);
        }
        for (size_t i = 0; i < points.size(); ++i)
            EXPECT_GT(glm::length(mesh.vertices[2*i+1].position-mesh.vertices[2*i].position),0.f);
    }
}

TEST(HairRibbonTest, InvalidInputPreservesOutputAndEmptyInputClearsIt) {
    HairRibbonMesh mesh; mesh.indices = {123};
    std::vector<Vector3df> points{{0,0,0},{0,1,0}};
    for (auto offsets : {std::vector<size_t>{}, {1,2}, {0,1,2}, {0,3,2}, {0}})
        EXPECT_FALSE(generateHairRibbon(mesh,points,offsets,{}));
    std::vector<size_t> offsets{0,2};
    HairRibbonParams params; params.width = -1.f;
    EXPECT_FALSE(generateHairRibbon(mesh,points,offsets,{},params));
    params = {}; params.tipWidthRatio = 2.f;
    EXPECT_FALSE(generateHairRibbon(mesh,points,offsets,{},params));
    HairRibbonView view; view.orthographic = true; view.direction = Vector3df(0.f);
    EXPECT_FALSE(generateHairRibbon(mesh,points,offsets,view));
    points[0].x = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(generateHairRibbon(mesh,points,offsets,{}));
    EXPECT_EQ(mesh.indices,std::vector<uint32_t>{123});
    ASSERT_TRUE(generateHairRibbon(mesh,{},std::vector<size_t>{0},{}));
    EXPECT_TRUE(mesh.vertices.empty()); EXPECT_TRUE(mesh.indices.empty());
}

TEST(HairRibbonTest, FollowerDensityDoesNotChangeGuideState) {
    HairStrandInput in; in.restPositions = {{0,0,0},{0,1,0}};
    HairStrands guides; ASSERT_TRUE(guides.initialize({in}));
    const auto original = guides.particles().positions;
    HairFollowers followers;
    ASSERT_TRUE(followers.initialize(guides,{{{1,0,0}},{{2,0,0}},{{3,0,0}}},4));
    ASSERT_TRUE(followers.update(guides));
    std::vector<size_t> offsets{0,4,8,12};
    HairRibbonMesh mesh;
    ASSERT_TRUE(generateHairRibbon(mesh,followers.positions(),offsets,{}));
    EXPECT_EQ(mesh.vertices.size(),48u);
    EXPECT_EQ(guides.strandCount(),1u); EXPECT_EQ(guides.particles().positions,original);
}
