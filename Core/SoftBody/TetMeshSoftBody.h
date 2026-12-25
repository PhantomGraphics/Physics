#pragma once

#include <vector>
#include "ISoftBody.h"
#include "CGLib/Math/Core/Vector3d.h"

namespace Phantom {
namespace Physics {

struct TetMeshSoftBodyParams {
    // 表面メッシュ（ワールド座標）。頂点は溶接済み、三角形は外向き（反時計回りが外側）で閉じていること。
    std::vector<Math::Vector3df> positions;
    std::vector<SoftFace>        triangles;

    int   resolution = 12;            // 最長軸を分割するセル数（2..128 に丸める）

    std::vector<int> pins;            // 固定する表面頂点。その頂点を内包する四面体の最寄り節点を固定する

    float distAlpha   = 1e-5f;        // 辺（伸縮）のコンプライアンス
    float volumeAlpha = 1e-4f;        // 四面体体積のコンプライアンス

    // 内圧: 閉じた表面の体積を「静止体積 × pressure」へ寄せる。0 以下で無効。
    float pressure      = 0.f;
    float pressureAlpha = 1e-5f;

    // 形状保持（shape matching）。0 以上で有効（値が小さいほど強く元の形へ戻す）。負で無効。
    float shapeMatchingAlpha = -1.f;
};

// 任意の閉じた三角メッシュを、格子ベースの四面体メッシュ（立方体セルを 6 四面体に分割）で
// 弾性体にする。描画用の表面頂点は四面体の重心座標で埋め込み（getSurfacePositions()）、
// 四面体の節点が XPBD で動く。getMesh().faces は四面体メッシュの境界面（節点を参照する）。
// 不正な入力（空、添字が範囲外、四面体が 1 つもできない等）では isValid() が false で、build() は何もしない。
class TetMeshSoftBody : public ISoftBody {
public:
    explicit TetMeshSoftBody(const TetMeshSoftBodyParams& p);

    void            build(XPBDSolver& solver) override;
    SoftMesh&       getMesh()                 override { return mesh_; }
    const SoftMesh& getMesh()           const override { return mesh_; }

    bool isValid()  const { return valid_; }
    // 入力メッシュのどの辺もちょうど 2 面で共有されていたか（false のとき内圧は使えない）
    bool isClosed() const { return closed_; }

    // 格子のセル幅（節点間隔の目安。軟体間衝突の thickness はこれ以上にする。節点どうしの衝突なので、節点間隔より小さいと互いの隙間をすり抜ける）
    float getNodeSpacing() const { return spacing_; }

    // 全四面体の符号付き体積の総和（現在位置ベース）
    float getTotalVolume() const;
    // 静止状態の全四面体の体積
    float getRestVolume() const { return restVolume_; }
    // 四面体メッシュ境界面が囲む体積（現在位置ベース。内圧の測定用）
    float getSurfaceVolume() const;

    // 埋め込んだ表面頂点の現在位置（入力 positions と同じ並び）
    void getSurfacePositions(std::vector<Math::Vector3df>& out) const;
    const std::vector<SoftFace>& getSurfaceTriangles() const { return params_.triangles; }

private:
    struct Embedding {
        int   tet = -1;
        float w[4] = { 0.f, 0.f, 0.f, 0.f };
    };

    TetMeshSoftBodyParams  params_;
    SoftMesh               mesh_;
    std::vector<Embedding> embedding_;
    std::vector<int>       pinNodes_;
    float                  restVolume_ = 0.f;
    float                  spacing_    = 0.f;
    bool                   valid_  = false;
    bool                   closed_ = false;
};

} // namespace Physics
} // namespace Phantom
