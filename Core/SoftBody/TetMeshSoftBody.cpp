#include "TetMeshSoftBody.h"
#include "../Common/DistanceConstraint.h"
#include "../Common/PinConstraint.h"
#include "PressureConstraint.h"
#include "ShapeMatchingConstraint.h"
#include "VolumeConstraint.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <set>

namespace Phantom {
namespace Physics {

namespace {

using Vec3 = Math::Vector3df;

float tetVolume(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    return glm::dot(b - a, glm::cross(c - a, d - a)) / 6.f;
}

} // namespace

TetMeshSoftBody::TetMeshSoftBody(const TetMeshSoftBodyParams& p) : params_(p) {
    const auto& x   = p.positions;
    const int   nv  = static_cast<int>(x.size());
    if (nv < 4 || p.triangles.empty()) return;
    for (const auto& t : p.triangles)
        if (t.a < 0 || t.b < 0 || t.c < 0 || t.a >= nv || t.b >= nv || t.c >= nv) return;

    // 閉じているか: すべての辺がちょうど 2 面で共有される
    {
        std::map<std::pair<int, int>, int> uses;
        for (const auto& t : p.triangles) {
            const int v[3] = { t.a, t.b, t.c };
            for (int k = 0; k < 3; ++k)
                ++uses[std::minmax(v[k], v[(k + 1) % 3])];
        }
        closed_ = true;
        for (const auto& e : uses)
            if (e.second != 2) { closed_ = false; break; }
    }

    // --- 格子 ---
    Vec3 lo = x[0], hi = x[0];
    for (const auto& v : x) { lo = glm::min(lo, v); hi = glm::max(hi, v); }
    const Vec3  extent  = hi - lo;
    const float longest = std::max({ extent.x, extent.y, extent.z });
    if (!(longest > 1e-9f)) return;

    const int   res    = std::clamp(p.resolution, 2, 128);
    const float h      = longest / static_cast<float>(res);
    spacing_ = h;
    const Vec3  origin = lo - Vec3(0.5f * h);
    const int   nx = static_cast<int>(std::ceil(extent.x / h)) + 1;
    const int   ny = static_cast<int>(std::ceil(extent.y / h)) + 1;
    const int   nz = static_cast<int>(std::ceil(extent.z / h)) + 1;
    auto cellId = [&](int i, int j, int k) { return (i * ny + j) * nz + k; };
    std::vector<char> active(static_cast<size_t>(nx) * ny * nz, 0);

    auto cellOf = [&](const Vec3& q, int& i, int& j, int& k) {
        i = std::clamp(static_cast<int>(std::floor((q.x - origin.x) / h)), 0, nx - 1);
        j = std::clamp(static_cast<int>(std::floor((q.y - origin.y) / h)), 0, ny - 1);
        k = std::clamp(static_cast<int>(std::floor((q.z - origin.z) / h)), 0, nz - 1);
    };

    // (1) 内部: +x 方向の列ごとに表面との交点を集め、奇偶で塗る
    {
        const float e1 = 0.000731f * h, e2 = 0.000457f * h;   // 辺・頂点との完全な一致を避ける
        std::vector<std::vector<float>> crossings(static_cast<size_t>(ny) * nz);
        for (const auto& t : p.triangles) {
            const Vec3 &A = x[t.a], &B = x[t.b], &C = x[t.c];
            const float det = (B.y - A.y) * (C.z - A.z) - (C.y - A.y) * (B.z - A.z);
            if (std::abs(det) < 1e-20f) continue;
            const float miny = std::min({ A.y, B.y, C.y }), maxy = std::max({ A.y, B.y, C.y });
            const float minz = std::min({ A.z, B.z, C.z }), maxz = std::max({ A.z, B.z, C.z });
            const int j0 = std::max(0,      static_cast<int>(std::ceil((miny - e1 - origin.y) / h - 0.5f)));
            const int j1 = std::min(ny - 1, static_cast<int>(std::floor((maxy - e1 - origin.y) / h - 0.5f)));
            const int k0 = std::max(0,      static_cast<int>(std::ceil((minz - e2 - origin.z) / h - 0.5f)));
            const int k1 = std::min(nz - 1, static_cast<int>(std::floor((maxz - e2 - origin.z) / h - 0.5f)));
            for (int j = j0; j <= j1; ++j) {
                const float y = origin.y + (j + 0.5f) * h + e1;
                for (int k = k0; k <= k1; ++k) {
                    const float z = origin.z + (k + 0.5f) * h + e2;
                    const float u = ((y - A.y) * (C.z - A.z) - (C.y - A.y) * (z - A.z)) / det;
                    const float v = ((B.y - A.y) * (z - A.z) - (y - A.y) * (B.z - A.z)) / det;
                    if (u < 0.f || v < 0.f || u + v > 1.f) continue;
                    crossings[static_cast<size_t>(j) * nz + k].push_back(A.x + u * (B.x - A.x) + v * (C.x - A.x));
                }
            }
        }
        for (int j = 0; j < ny; ++j)
            for (int k = 0; k < nz; ++k) {
                auto& c = crossings[static_cast<size_t>(j) * nz + k];
                std::sort(c.begin(), c.end());
                for (size_t n = 0; n + 1 < c.size(); n += 2) {
                    const int i0 = std::max(0,      static_cast<int>(std::ceil((c[n]     - origin.x) / h - 0.5f)));
                    const int i1 = std::min(nx - 1, static_cast<int>(std::floor((c[n + 1] - origin.x) / h - 0.5f)));
                    for (int i = i0; i <= i1; ++i) active[cellId(i, j, k)] = 1;
                }
            }
    }

    // (2) 表面: 三角形を 0.5h 間隔でサンプルし、触れたセルを有効にする（薄い部分・頂点が必ずセルに入る）
    for (const auto& t : p.triangles) {
        const Vec3 &A = x[t.a], &B = x[t.b], &C = x[t.c];
        const float maxEdge = std::max({ glm::length(B - A), glm::length(C - B), glm::length(A - C) });
        const int   n = std::max(1, static_cast<int>(std::ceil(maxEdge / (0.5f * h))));
        for (int a = 0; a <= n; ++a)
            for (int b = 0; b <= n - a; ++b) {
                const Vec3 q = A + (B - A) * (static_cast<float>(a) / n) + (C - A) * (static_cast<float>(b) / n);
                int i, j, k;
                cellOf(q, i, j, k);
                active[cellId(i, j, k)] = 1;
            }
    }

    // --- 四面体化: 有効セルごとに Kuhn 分割（6 四面体、隣のセルと面が一致する）---
    std::vector<int> nodeOfGrid(static_cast<size_t>(nx + 1) * (ny + 1) * (nz + 1), -1);
    std::vector<int> cellTetStart(active.size(), -1);
    auto nodeAt = [&](int i, int j, int k) {
        int& id = nodeOfGrid[(static_cast<size_t>(i) * (ny + 1) + j) * (nz + 1) + k];
        if (id < 0) {
            SoftParticle sp;
            sp.position = sp.predicted = origin + Vec3(static_cast<float>(i), static_cast<float>(j), static_cast<float>(k)) * h;
            id = static_cast<int>(mesh_.particles.size());
            mesh_.particles.push_back(sp);
        }
        return id;
    };

    static const int perms[6][3] = { {0,1,2}, {0,2,1}, {1,0,2}, {1,2,0}, {2,0,1}, {2,1,0} };
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j)
            for (int k = 0; k < nz; ++k) {
                if (!active[cellId(i, j, k)]) continue;
                cellTetStart[cellId(i, j, k)] = static_cast<int>(mesh_.tetrahedra.size());
                for (const auto& perm : perms) {
                    int off[4][3] = { {0,0,0}, {0,0,0}, {0,0,0}, {1,1,1} };
                    off[1][perm[0]] = 1;
                    off[2][perm[0]] = 1; off[2][perm[1]] = 1;
                    int n[4];
                    for (int m = 0; m < 4; ++m) n[m] = nodeAt(i + off[m][0], j + off[m][1], k + off[m][2]);
                    float vol = tetVolume(mesh_.particles.positions[n[0]], mesh_.particles.positions[n[1]],
                                          mesh_.particles.positions[n[2]], mesh_.particles.positions[n[3]]);
                    if (vol < 0.f) { std::swap(n[1], n[2]); vol = -vol; }
                    mesh_.tetrahedra.push_back({ n[0], n[1], n[2], n[3], vol });
                }
            }
    if (mesh_.tetrahedra.empty()) return;

    // 質量: 節点が受け持つ体積に比例（平均 1 に正規化）
    {
        std::vector<float> mass(mesh_.particles.size(), 0.f);
        for (const auto& t : mesh_.tetrahedra) {
            const float m = t.restVolume * 0.25f;
            mass[t.a] += m; mass[t.b] += m; mass[t.c] += m; mass[t.d] += m;
            restVolume_ += t.restVolume;
        }
        float mean = 0.f;
        for (float m : mass) mean += m;
        mean /= static_cast<float>(mass.size());
        for (size_t n = 0; n < mass.size(); ++n)
            mesh_.particles.inverseMasses[n] = mass[n] > 0.f ? mean / mass[n] : 1.f;
    }

    // 辺（重複なし）
    {
        std::set<std::pair<int, int>> edgeSet;
        for (const auto& t : mesh_.tetrahedra) {
            const int v[4] = { t.a, t.b, t.c, t.d };
            for (int m = 0; m < 4; ++m)
                for (int n = m + 1; n < 4; ++n) edgeSet.insert(std::minmax(v[m], v[n]));
        }
        for (const auto& e : edgeSet)
            mesh_.edges.push_back({ e.first, e.second,
                glm::length(mesh_.particles.positions[e.second] - mesh_.particles.positions[e.first]) });
        mesh_.numStructuralEdges = static_cast<int>(mesh_.edges.size());
    }

    // 境界面（1 つの四面体にしか属さない面）。体積が正の四面体では (b,c,d)(a,d,c)(a,b,d)(a,c,b) が外向き
    {
        std::map<std::array<int, 3>, std::pair<int, SoftFace>> faces;
        for (const auto& t : mesh_.tetrahedra) {
            const SoftFace f[4] = { { t.b, t.c, t.d }, { t.a, t.d, t.c }, { t.a, t.b, t.d }, { t.a, t.c, t.b } };
            for (const auto& face : f) {
                std::array<int, 3> key = { face.a, face.b, face.c };
                std::sort(key.begin(), key.end());
                auto& entry = faces[key];
                ++entry.first;
                entry.second = face;
            }
        }
        for (const auto& e : faces)
            if (e.second.first == 1) mesh_.faces.push_back(e.second.second);
    }

    // 表面頂点を含む四面体を探して重心座標を求める（最も内側に近い四面体を採る）
    embedding_.resize(x.size());
    for (int v = 0; v < nv; ++v) {
        int i, j, k;
        cellOf(x[v], i, j, k);
        const int start = cellTetStart[cellId(i, j, k)];
        if (start < 0) return;
        float bestScore = -1e30f;
        for (int m = 0; m < 6; ++m) {
            const auto& t = mesh_.tetrahedra[start + m];
            const Vec3& a = mesh_.particles.positions[t.a];
            const Math::Matrix3df M(mesh_.particles.positions[t.b] - a,
                                    mesh_.particles.positions[t.c] - a,
                                    mesh_.particles.positions[t.d] - a);
            if (std::abs(glm::determinant(M)) < 1e-20f) continue;
            const Vec3  l = glm::inverse(M) * (x[v] - a);
            const float w[4] = { 1.f - l.x - l.y - l.z, l.x, l.y, l.z };
            const float score = std::min({ w[0], w[1], w[2], w[3] });
            if (score > bestScore) {
                bestScore = score;
                embedding_[v].tet = start + m;
                for (int n = 0; n < 4; ++n) embedding_[v].w[n] = w[n];
            }
        }
        if (embedding_[v].tet < 0) return;
    }

    // ピン: 頂点の重みが最大の節点を固定する
    for (int v : p.pins) {
        if (v < 0 || v >= nv) continue;
        const auto& e = embedding_[v];
        const auto& t = mesh_.tetrahedra[e.tet];
        const int nodes[4] = { t.a, t.b, t.c, t.d };
        int best = 0;
        for (int n = 1; n < 4; ++n)
            if (e.w[n] > e.w[best]) best = n;
        pinNodes_.push_back(nodes[best]);
    }

    valid_ = true;
}

void TetMeshSoftBody::build(XPBDSolver& solver) {
    if (!valid_) return;

    PinConstraint pins;
    pins.indices = pinNodes_;
    pins.apply(mesh_.particles);

    for (const auto& e : mesh_.edges) {
        auto c = std::make_unique<DistanceConstraint>();
        c->alpha      = params_.distAlpha;
        c->a          = e.a;
        c->b          = e.b;
        c->restLength = e.restLength;
        solver.addConstraint(std::move(c));
    }
    for (const auto& t : mesh_.tetrahedra) {
        auto c = std::make_unique<VolumeConstraint>();
        c->alpha      = params_.volumeAlpha;
        c->a = t.a; c->b = t.b; c->c = t.c; c->d = t.d;
        c->restVolume = t.restVolume;
        solver.addConstraint(std::move(c));
    }

    if (params_.pressure > 0.f && closed_) {
        auto c = std::make_unique<PressureConstraint>();
        c->alpha        = params_.pressureAlpha;
        c->faces        = mesh_.faces;
        c->targetVolume = restVolume_ * params_.pressure;
        c->build(mesh_.particles.size());
        solver.addConstraint(std::move(c));
    }

    if (params_.shapeMatchingAlpha >= 0.f) {
        std::vector<int> all(mesh_.particles.size());
        for (size_t i = 0; i < all.size(); ++i) all[i] = static_cast<int>(i);
        auto c = std::make_unique<ShapeMatchingConstraint>();
        c->alpha = params_.shapeMatchingAlpha;
        c->build(all, mesh_.particles);
        solver.addConstraint(std::move(c));
    }
}

float TetMeshSoftBody::getTotalVolume() const {
    float total = 0.f;
    for (const auto& t : mesh_.tetrahedra)
        total += tetVolume(mesh_.particles.positions[t.a], mesh_.particles.positions[t.b],
                           mesh_.particles.positions[t.c], mesh_.particles.positions[t.d]);
    return total;
}

float TetMeshSoftBody::getSurfaceVolume() const {
    double v = 0.0;
    for (const auto& f : mesh_.faces)
        v += glm::dot(mesh_.particles.positions[f.a],
                      glm::cross(mesh_.particles.positions[f.b], mesh_.particles.positions[f.c]));
    return static_cast<float>(v / 6.0);
}

void TetMeshSoftBody::getSurfacePositions(std::vector<Math::Vector3df>& out) const {
    if (!valid_) { out.clear(); return; }
    out.resize(embedding_.size());
    for (size_t v = 0; v < embedding_.size(); ++v) {
        const auto& e = embedding_[v];
        const auto& t = mesh_.tetrahedra[e.tet];
        const int nodes[4] = { t.a, t.b, t.c, t.d };
        Math::Vector3df q(0.f);
        for (int n = 0; n < 4; ++n) q += e.w[n] * mesh_.particles.positions[nodes[n]];
        out[v] = q;
    }
}

} // namespace Physics
} // namespace Phantom
