#include "tank.h"

#include <algorithm>

#include "LinearMath/btPoolAllocator.h"

namespace water_ring {
namespace {

const btVector3 tip(0, pegTip, 0);
const float holeRadius = rimRadius * btCos(SIMD_PI / colliderSegments) - tubeRadius;

bool moving(const btVector3& velocity, const btVector3& spin)
{
    return velocity.length2() >= 0.14f * 0.14f || spin.length2() >= 0.22f * 0.22f;
}

btDefaultCollisionConstructionInfo collisionConfig()
{
    btDefaultCollisionConstructionInfo info;
    info.m_defaultMaxPersistentManifoldPoolSize = 384;
    info.m_defaultMaxCollisionAlgorithmPoolSize = 384;
    return info;
}

bool shaftThrough(const btTransform& pose)
{
    const auto center = pose.getOrigin();
    const auto normal = pose.getBasis().getColumn(1);
    if (btFabs(normal.y()) < 0.03f) {
        return false;
    }
    const float height = normal.dot(center) / normal.y();
    return height >= 0 && height < pegTip &&
           btVector3(0, height, 0).distance2(center) < holeRadius * holeRadius;
}

void place(std::optional<btRigidBody>& body, btDiscreteDynamicsWorld& world,
           btCollisionShape& shape, const btVector3& center, bool mobile)
{
    const float axial = rimRadius * rimRadius + 0.75f * tubeRadius * tubeRadius;
    const float transverse = 0.5f * rimRadius * rimRadius + 0.625f * tubeRadius * tubeRadius;
    btRigidBody::btRigidBodyConstructionInfo info(mobile ? 1.0f : 0.0f, nullptr, &shape,
        mobile ? btVector3(transverse, axial, transverse) : btVector3(0, 0, 0));
    info.m_startWorldTransform = btTransform(btQuaternion::getIdentity(), center);
    info.m_friction = 0.45f;
    body.emplace(info);
    if (mobile) {
        body->setSleepingThresholds(0.045f, 0.075f);
    }
    world.addRigidBody(&*body);
}

btVector3 rimPoint(int index, int segments)
{
    const float angle = SIMD_2_PI * index / segments;
    return {rimRadius * btCos(angle), 0, rimRadius * btSin(angle)};
}

}

void Capture::step(const btTransform& before, const btTransform& after,
                   const btVector3& velocity, const btVector3& spin, float dt)
{
    if (!shaftThrough(after)) {
        threaded_ = false;
    } else if (!threaded_) {
        const float oldSide = before.getBasis().getColumn(1).dot(tip - before.getOrigin());
        const float newSide = after.getBasis().getColumn(1).dot(tip - after.getOrigin());
        if ((oldSide <= 0 && newSide > 0) || (oldSide >= 0 && newSide < 0)) {
            const auto centerAtCrossing = before.getOrigin().lerp(after.getOrigin(), oldSide / (oldSide - newSide));
            const float clearance = holeRadius - pegRadius;
            threaded_ = centerAtCrossing.distance2(tip) < clearance * clearance;
        }
    }

    // Keep credit while a threaded ring moves and clear it if the ring comes off.
    if (!threaded_) {
        stillTime_ = 0;
    } else if (!settled()) {
        if (!moving(velocity, spin)) {
            stillTime_ += dt;
        } else {
            stillTime_ = 0;
        }
    }
}

Tank::Tank() : collision_(collisionConfig())
{
    for (int i = 0; i < rimSegments; ++i) {
        samples_[i] = rimPoint(i, rimSegments);
    }
    for (int i = 0; i < colliderSegments; ++i) {
        const auto a = rimPoint(i, colliderSegments);
        const auto b = rimPoint((i + 1) % colliderSegments, colliderSegments);
        const auto rotation = shortestArcQuat(btVector3(0, 1, 0), (b - a).normalized());
        ring_.addChildShape(btTransform(rotation, (a + b) / 2), &segment_);
    }

    world_.setGravity(btVector3(0, -2, 0)); // Net weight of a fully submerged ring.
    const std::array<btVector3, 6> centers{{
        {0, 0, 0}, {0, tankHeight, 0},
        {-tankWidth / 2, tankHeight / 2, 0}, {tankWidth / 2, tankHeight / 2, 0},
        {0, tankHeight / 2, -tankDepth / 2}, {0, tankHeight / 2, tankDepth / 2},
    }};
    for (std::size_t i = 0; i < centers.size(); ++i) {
        place(walls_[i], world_, wallsShapes_[i], centers[i], false);
    }
    place(walls_.back(), world_, peg_, {0, pegTip / 2, 0}, false);
    resetRings();
}

Tank::~Tank()
{
    for (auto& ring : rings_) {
        world_.removeRigidBody(&*ring);
    }
    for (auto& wall : walls_) {
        world_.removeRigidBody(&*wall);
    }
}

void Tank::resetRings()
{
    constexpr std::array<std::array<float, 3>, ringCount> initial{{
        {{-2.35f, 0.14f, 0.00f}}, {{-2.68f, 0.48f, -0.65f}},
        {{-1.96f, 0.48f, 0.62f}}, {{-2.72f, 0.83f, 0.65f}},
        {{-1.90f, 0.83f, -0.60f}}, {{-2.38f, 1.17f, 0.10f}},
    }};
    for (std::size_t i = 0; i < rings_.size(); ++i) {
        if (rings_[i]) {
            world_.removeRigidBody(&*rings_[i]);
            rings_[i].reset();
        }
        const auto& start = initial[i];
        place(rings_[i], world_, ring_, {start[0], start[1], start[2]}, true);
        captures_[i] = {};
    }
}

void Tank::restart()
{
    resetRings();
    jet_ = 0;
    won_ = false;
}

void Tank::pump()
{
    jet_ = jetPeak;
    for (auto& ring : rings_) {
        ring->activate();
    }
}

void Tank::applyWater(btRigidBody& ring)
{
    const auto& pose = ring.getWorldTransform();
    const auto center = pose.getOrigin();
    for (const auto& sample : samples_) {
        const auto arm = pose.getBasis() * sample;
        const auto point = center + arm;
        const float height = btMax(0.0f, point.y());
        const float spread = 0.62f + 0.10f * height;
        const float axis = jetAxis(height);
        const float dx = point.x() - axis;
        const float z = point.z();
        // The jet stays under the left side of the chamber until it clears
        // the lip of the nozzle well.
        const float clearOfWell = btClamped((height - 1.35f) / 0.9f, 0.0f, 1.0f);
        const float insideWell = btClamped((-1.40f - point.x()) / 0.35f, 0.0f, 1.0f);
        const float lift = btMax(insideWell, clearOfWell);
        const float up = jet_ > 0 ? jet_ * lift * btExp(-(dx * dx + z * z) / (2 * spread * spread)) : 0;
        // The upper flow converges toward the middle of the shallow chamber.
        const float upper = btClamped((height - 2.9f) * 0.85f, 0.0f, 1.0f);
        const float horizontal = axis < 0.0f ? jetSlope * up : 0.0f;
        const auto water = btVector3(horizontal - upper * point.x() * 1.8f, up, -upper * z * 1.8f);
        const auto relative = water - ring.getVelocityInLocalPoint(arm);
        ring.applyForce((0.45f / rimSegments) * (0.25f + relative.length()) * relative, arm);
    }

    // The tank return brings loose rings within reach of the nozzle near the floor.
    // Its path lies outside the peg base.
    const float nearFloor = btClamped(1.0f - (center.y() - tubeRadius) / 0.65f, 0.0f, 1.0f);
    const float outsidePeg = btClamped((center.length2() - 0.82f * 0.82f) * 2.0f, 0.0f, 1.0f);
    const float flow = 3.3f * nearFloor * outsidePeg;
    const float sideFlow = btFabs(center.z()) > 1.45f || center.x() < -0.95f
        ? -center.z() : (center.z() < 0 ? -1.0f : 1.0f);
    ring.applyCentralForce(btVector3(
        flow * btClamped(nozzleX - center.x(), -1.0f, 1.0f), 0,
        flow * btClamped(sideFlow, -1.0f, 1.0f)));

    // A broadside sinking ring presents more area to the water.
    const auto normal = pose.getBasis().getColumn(1);
    const float sinking = btClamped(-ring.getLinearVelocity().y(), 0.0f, 2.0f);
    ring.applyTorque(normal.cross(btVector3(0, normal.y(), 0)) * (0.65f * sinking));
}

void Tank::step(float dt)
{
    if (won_) {
        return;
    }
    std::array<btTransform, ringCount> before;
    for (std::size_t i = 0; i < rings_.size(); ++i) {
        auto& ring = *rings_[i];
        before[i] = ring.getWorldTransform();
        if (ring.isActive()) {
            applyWater(ring);
        }
    }
    world_.stepSimulation(dt, 0);
    jet_ = jet_ > 0.025f ? jet_ * btExp(-dt / 0.32f) : 0;

    bool allResting = true;
    for (std::size_t i = 0; i < rings_.size(); ++i) {
        const auto& ring = *rings_[i];
        const auto velocity = ring.getLinearVelocity();
        const auto spin = ring.getAngularVelocity();
        captures_[i].step(before[i], ring.getWorldTransform(), velocity, spin, dt);
        allResting = allResting && captures_[i].settled() && !moving(velocity, spin);
    }
    won_ = allResting;
    if (won_) {
        jet_ = 0;
    }
}

int Tank::count() const
{
    return std::count_if(captures_.begin(), captures_.end(), [](const Capture& c) { return c.settled(); });
}

TankSnapshot Tank::snapshot() const
{
    TankSnapshot frame;
    for (std::size_t i = 0; i < rings_.size(); ++i) {
        frame.rings[i] = rings_[i]->getWorldTransform();
    }
    frame.jet = jet_;
    frame.caught = count();
    frame.won = won_;
    return frame;
}

int Tank::manifoldCount()
{
    return collision_.getPersistentManifoldPool()->getUsedCount();
}

int Tank::algorithmCount()
{
    return collision_.getCollisionAlgorithmPool()->getUsedCount();
}

}
