#pragma once
#include "RigidBody.h"
#include "../Collision/TriangleMeshShape.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace Phantom::Physics {
struct RigidRayHit { float distance; Math::Vector3df position, normal; };
// Unit direction, positive maximum distance. Inside rays return their exit surface.
inline bool raycastRigid(const RigidBody& body, const Math::Vector3df& origin,
                         const Math::Vector3df& direction, float length, RigidRayHit& hit)
{
    using V = Math::Vector3df;
    const auto inverse=glm::conjugate(body.orientation);
    const V o=inverse*(origin-body.position), d=inverse*direction;
    float best=std::numeric_limits<float>::infinity(); V normal(0.f);
    auto accept=[&](float t,V n){if(t>=0.f && t<=length && t<best){best=t;normal=n;}};
    auto sphere=[&](V center,float radius, int cap, float height){
        V q=o-center;float b=glm::dot(q,d), c=glm::dot(q,q)-radius*radius, disc=b*b-c;
        if(disc<0.f)return;
        for(float t : {-b-std::sqrt(disc),-b+std::sqrt(disc)}) {
            V p=o+d*t;
            if(cap>0 && p.y<height)continue;
            if(cap<0 && p.y>-height)continue;
            accept(t,glm::normalize(p-center));
        }
    };
    switch(body.shape->getType()) {
    case ShapeType::Sphere: sphere(V(0.f),static_cast<const SphereShape*>(body.shape)->radius,0,0);break;
    case ShapeType::Box: {
        V h=static_cast<const BoxShape*>(body.shape)->halfExtents,enter(0.f),exit(0.f);
        float near=-std::numeric_limits<float>::infinity(),far=std::numeric_limits<float>::infinity();
        for(int axis=0;axis<3;axis++) {
            if(std::abs(d[axis])<1e-8f){if(std::abs(o[axis])>h[axis])return false;continue;}
            float a=(-h[axis]-o[axis])/d[axis],b=(h[axis]-o[axis])/d[axis];
            V n(0.f);n[axis]=d[axis]>0?-1.f:1.f;if(a>b)std::swap(a,b);
            if(a>near){near=a;enter=n;}if(b<far){far=b;exit=-n;}if(near>far)return false;
        }
        accept(near,enter);accept(far,exit);break;
    }
    case ShapeType::Plane: {
        const auto& plane=*static_cast<const PlaneShape*>(body.shape);
        float denom=glm::dot(plane.normal,direction);
        if(std::abs(denom)<1e-8f)return false;
        float t=(plane.offset-glm::dot(plane.normal,origin))/denom;
        if(t<0.f||t>length)return false;
        hit={t,origin+direction*t,plane.normal};return true;
    }
    case ShapeType::Capsule: {
        const auto& capsule=*static_cast<const CapsuleShape*>(body.shape);
        float a=d.x*d.x+d.z*d.z,b=o.x*d.x+o.z*d.z,c=o.x*o.x+o.z*o.z-capsule.radius*capsule.radius;
        float disc=b*b-a*c;
        if(a>1e-12f&&disc>=0.f)for(float t:{(-b-std::sqrt(disc))/a,(-b+std::sqrt(disc))/a}){
            V p=o+d*t;if(std::abs(p.y)<=capsule.halfHeight)accept(t,glm::normalize(V(p.x,0,p.z)));
        }
        sphere(V(0,capsule.halfHeight,0),capsule.radius,1,capsule.halfHeight);
        sphere(V(0,-capsule.halfHeight,0),capsule.radius,-1,capsule.halfHeight);break;
    }
    case ShapeType::TriangleMesh: {
        const auto& mesh=*static_cast<const TriangleMeshShape*>(body.shape);
        const auto& vertices=mesh.getVertices();
        std::vector<int> candidates;
        V end=o+d*length;mesh.queryTriangles(Math::Box3df(glm::min(o,end)-V(1e-5f),glm::max(o,end)+V(1e-5f)),candidates);
        for(int index:candidates){
            const auto& tri=mesh.getTriangle(index);V a=vertices[tri[0]],e1=vertices[tri[1]]-a,e2=vertices[tri[2]]-a;
            V p=glm::cross(d,e2);float det=glm::dot(e1,p);if(std::abs(det)<1e-8f)continue;
            V q=o-a;float u=glm::dot(q,p)/det;if(u<0||u>1)continue;
            V r=glm::cross(q,e1);float v=glm::dot(d,r)/det;if(v<0||u+v>1)continue;
            V n=glm::normalize(glm::cross(e1,e2));if(glm::dot(n,d)>0)n=-n;
            accept(glm::dot(e2,r)/det,n);
        }break;
    }
    default:return false;
    }
    if(!std::isfinite(best))return false;
    hit={best,origin+direction*best,body.orientation*normal};return true;
}
}
