#pragma once

#include <algorithm>
#include <array>
#include <optional>

#include "btBulletDynamicsCommon.h"

namespace water_ring {

inline constexpr int ringCount = 6;
inline constexpr int rimSegments = 12;
inline constexpr int colliderSegments = 8;
inline constexpr float rimRadius = 0.66f;
inline constexpr float tubeRadius = 0.10f;
inline constexpr float pegRadius = 0.18f;
inline constexpr float pegTip = 2.7f;
inline constexpr std::array pegPositions{-1.65f, 1.65f};
inline constexpr float tankWidth = 8.0f;
inline constexpr float tankDepth = 6.6f;
inline constexpr float tankHeight = 8.0f;
inline constexpr std::array nozzlePositions{-tankWidth / 2, tankWidth / 2};
inline constexpr float nozzleHeight = 0.25f;
inline constexpr float jetSlope = 0.74f;
inline constexpr float jetPeak = 31.0f;
inline constexpr float jetDecay = 0.30f;

// Each side jet angles inward until it reaches the post.
constexpr float jetAxis(std::size_t side, float height)
{
    const float direction = side == 0 ? 1.0f : -1.0f;
    const float x = nozzlePositions[side] + direction * jetSlope * std::max(0.0f, height - nozzleHeight);
    return side == 0 ? std::min(x, pegPositions[side]) : std::max(x, pegPositions[side]);
}

class Capture {
public:
    void step(const btTransform& before, const btTransform& after,
              const btVector3& velocity, const btVector3& spin, float dt);
    bool settled() const { return stillTime_ >= 0.35f; }

private:
    float stillTime_ = 0;
    std::optional<float> threadedPeg_;
};

struct TankSnapshot {
    std::array<btTransform, ringCount> rings;
    std::array<float, nozzlePositions.size()> jets;
    int caught;
    bool won;
};

// The finite wall bounds keep Bullet from testing opposite walls, while
// plane contacts use the inward face directly.
class TankWall : public btStaticPlaneShape {
public:
    TankWall(const btVector3& inward, const btVector3& halfExtents)
        : btStaticPlaneShape(inward, 0), halfExtents_(halfExtents) {}

    void getAabb(const btTransform& pose, btVector3& min, btVector3& max) const override
    {
        btTransformAabb(halfExtents_, 0.04f, pose, min, max);
    }

private:
    btVector3 halfExtents_;
};

class Tank {
public:
    Tank();
    ~Tank();

    void pump(std::size_t side);
    void step(float dt);
    void restart();
    TankSnapshot snapshot() const;
    int count() const;
    bool won() const { return won_; }
    int manifoldCount();
    int algorithmCount();

private:
    void resetRings();
    void applyWater(btRigidBody& ring);

    btDefaultCollisionConfiguration collision_;
    btCollisionDispatcher dispatcher_{&collision_};
    btDbvtBroadphase broadphase_;
    btSequentialImpulseConstraintSolver solver_;
    btDiscreteDynamicsWorld world_{&dispatcher_, &broadphase_, &solver_, &collision_};
    std::array<TankWall, 6> wallsShapes_{{
        {{0, 1, 0}, {tankWidth / 2, 0.25f, tankDepth / 2}},
        {{0, -1, 0}, {tankWidth / 2, 0.25f, tankDepth / 2}},
        {{1, 0, 0}, {0.25f, tankHeight / 2, tankDepth / 2}},
        {{-1, 0, 0}, {0.25f, tankHeight / 2, tankDepth / 2}},
        {{0, 0, 1}, {tankWidth / 2, tankHeight / 2, 0.25f}},
        {{0, 0, -1}, {tankWidth / 2, tankHeight / 2, 0.25f}},
    }};
    btCapsuleShape peg_{pegRadius, pegTip - 2 * pegRadius};
    btCapsuleShape segment_{tubeRadius, 2 * rimRadius * btSin(SIMD_PI / colliderSegments)};
    btCompoundShape ring_;
    std::array<btVector3, rimSegments> samples_;
    std::array<std::optional<btRigidBody>, 6 + pegPositions.size()> walls_;
    std::array<std::optional<btRigidBody>, ringCount> rings_;
    std::array<Capture, ringCount> captures_;
    std::array<float, nozzlePositions.size()> jets_{};
    bool won_ = false;
};

}
