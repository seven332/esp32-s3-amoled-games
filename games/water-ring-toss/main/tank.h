#pragma once

#include <array>
#include <optional>

#include "btBulletDynamicsCommon.h"

namespace water_ring {

inline constexpr int ringCount = 6;
inline constexpr int rimSegments = 12;
inline constexpr int colliderSegments = 8;
inline constexpr float rimRadius = 1.0f;
inline constexpr float tubeRadius = 0.14f;
inline constexpr float pegRadius = 0.18f;
inline constexpr float pegTip = 4.0f;
inline constexpr float tankWidth = 8.0f;
inline constexpr float tankDepth = 6.6f;
inline constexpr float tankHeight = 8.0f;
inline constexpr float nozzleX = -2.35f;
inline constexpr float jetSlope = 0.49f;
inline constexpr float jetPeak = 40.0f;

inline constexpr float jetAxis(float height)
{
    const float x = nozzleX + jetSlope * height;
    return x < 0.0f ? x : 0.0f;
}

class Capture {
public:
    void step(const btTransform& before, const btTransform& after,
              const btVector3& velocity, const btVector3& spin, float dt);
    bool settled() const { return stillTime_ >= 0.35f; }

private:
    float stillTime_ = 0;
    bool threaded_ = false;
};

struct TankSnapshot {
    std::array<btTransform, ringCount> rings;
    float jet;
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

    void pump();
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
    std::array<std::optional<btRigidBody>, 7> walls_;
    std::array<std::optional<btRigidBody>, ringCount> rings_;
    std::array<Capture, ringCount> captures_;
    float jet_ = 0;
    bool won_ = false;
};

}
