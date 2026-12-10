#include "physics/PhysicsWorld.h"

#include <btBulletDynamicsCommon.h>
#include <BulletCollision/CollisionShapes/btHeightfieldTerrainShape.h>
#include <algorithm>
#include <cstdlib>

#include "physics/MuscleJoint.h"
#include "physics/Water.h"

namespace loco {

namespace {

btVector3    B(const glm::vec3& v) { return btVector3(v.x, v.y, v.z); }
glm::vec3    G(const btVector3& v) { return glm::vec3(v.x(), v.y(), v.z()); }
btQuaternion B(const glm::quat& q) { return btQuaternion(q.x, q.y, q.z, q.w); }
glm::quat    G(const btQuaternion& q) { return glm::quat(q.w(), q.x(), q.y(), q.z()); }
btTransform  B(const Xform& x) { return btTransform(B(x.rot), B(x.pos)); }
Xform        G(const btTransform& t) { return {G(t.getOrigin()), glm::normalize(G(t.getRotation()))}; }

struct BodyRec {
    btRigidBody*                   body          = nullptr;
    btCollisionShape*              shape         = nullptr;
    btDefaultMotionState*          motion        = nullptr;
    btTriangleIndexVertexArray*    meshInterface = nullptr;
    std::vector<btCollisionShape*> childShapes;
    ShapeDesc                      desc;
    BodyTag                        tag;
    int                            layer = 0, mask = 0;
    float                          mass = 0.0f;
    bool                           kinematic = false;
    uint32_t                       serial = 0;  // new for each body and each new shape of it
};

void DestroyBodyRec(btDiscreteDynamicsWorld& world, BodyRec& r) {
    if (!r.body) return;
    world.removeRigidBody(r.body);
    delete r.body;
    delete r.motion;
    delete r.shape;
    delete r.meshInterface;
    for (btCollisionShape* child : r.childShapes) delete child;
    r = BodyRec{};
}

uint32_t gSerial = 0;

struct RayCb : btCollisionWorld::ClosestRayResultCallback {
    const btCollisionObject* ignore = nullptr;
    RayCb(const btVector3& a, const btVector3& b) : ClosestRayResultCallback(a, b) {}
    bool needsCollision(btBroadphaseProxy* proxy) const override {
        if (proxy->m_clientObject == ignore) return false;
        return (proxy->m_collisionFilterGroup & m_collisionFilterMask) != 0;
    }
};

struct SweepCb : btCollisionWorld::ClosestConvexResultCallback {
    const btCollisionObject* ignore = nullptr;
    SweepCb(const btVector3& a, const btVector3& b) : ClosestConvexResultCallback(a, b) {}
    bool needsCollision(btBroadphaseProxy* proxy) const override {
        if (proxy->m_clientObject == ignore) return false;
        // Nor what that body was told not to collide with (IgnorePair): a character's sweep goes
        // through the object it has just let go of, as its body does.
        // The pair is kept on one of the two bodies, so both are asked (as the dispatcher does).
        if (const auto* other = static_cast<const btCollisionObject*>(proxy->m_clientObject); ignore && other && (!ignore->checkCollideWith(other) || !other->checkCollideWith(ignore))) return false;
        return (proxy->m_collisionFilterGroup & m_collisionFilterMask) != 0;
    }
};

}  // namespace

struct PhysicsWorld::Impl {
    btDefaultCollisionConfiguration     config;
    btCollisionDispatcher               dispatcher{&config};
    btDbvtBroadphase                    broadphase;
    WarmJointSolver                     solver;
    btDiscreteDynamicsWorld             world{&dispatcher, &broadphase, &solver, &config};
    std::vector<BodyRec>                bodies;
    std::vector<int>                    freeIds;
    std::vector<btTypedConstraint*>     constraints;

    BodyRec*       Rec(int id) { return id >= 0 && id < static_cast<int>(bodies.size()) && bodies[id].body ? &bodies[id] : nullptr; }
    const BodyRec* Rec(int id) const { return id >= 0 && id < static_cast<int>(bodies.size()) && bodies[id].body ? &bodies[id] : nullptr; }
};

// How much of the speed two things meet at comes back. Bullet's own rule multiplies the two
// bodies' shares, and with a floor at 0.05 everything lands dead: a head that met the floor at
// 2.4 m/s came back up at 1% of it. For a part of a body (marked: user index 2 = 1) the share is
// that part's own, whatever it lands on (it stands for the flesh and bone of that part: a floor
// is hard next to it); two parts of bodies meeting take the lesser. Anything else: as it was.
static btScalar BodyRestitution(const btCollisionObject* a, const btCollisionObject* b) {
    const bool pa = a->getUserIndex2() == 1, pb = b->getUserIndex2() == 1;
    if (pa && pb) return btMin(a->getRestitution(), b->getRestitution());
    if (pa) return a->getRestitution();
    if (pb) return b->getRestitution();
    return a->getRestitution() * b->getRestitution();
}

static void PreTick(btDynamicsWorld* world, btScalar dt) { static_cast<PhysicsWorld*>(world->getWorldUserInfo())->RunPreTick(static_cast<float>(dt)); }
static void PostTick(btDynamicsWorld* world, btScalar) { static_cast<PhysicsWorld*>(world->getWorldUserInfo())->CollectImpacts(); }

PhysicsWorld::PhysicsWorld() : impl_(std::make_unique<Impl>()) {
    impl_->world.setGravity(btVector3(0, gravity_, 0));
    // 24 iterations: a standing body passes its weight down a chain of seven joints to the feet,
    // and with 12 the chain gave a little every substep (the soft muscle rows need the extra).
    impl_->world.getSolverInfo().m_numIterations = 24;
    // Friction in both directions across every contact (Bullet's default is one, along the way the
    // point slides: a foot or a crate under a sideways load then creeps across the other one).
    // The two directions are fixed axes across the normal, not the way the point slides this
    // substep: the impulses carried from one substep to the next then push the way they did (new
    // directions every substep make a resting contact jitter).
    impl_->world.getSolverInfo().m_solverMode |= SOLVER_USE_2_FRICTION_DIRECTIONS | SOLVER_DISABLE_VELOCITY_DEPENDENT_FRICTION_DIRECTION;
    gCalculateCombinedRestitutionCallback = BodyRestitution;
    // Below this closing speed nothing comes back: a body lying on the floor does not tremble on it.
    impl_->world.getSolverInfo().m_restitutionVelocityThreshold = 0.5f;
    impl_->world.setInternalTickCallback(PreTick, this, true);
    impl_->world.setInternalTickCallback(PostTick, this, false);
}

void PhysicsWorld::SetPreTick(std::function<void(float)> fn) { preTick_ = std::move(fn); }

void PhysicsWorld::RunPreTick(float dt) {
    if (water_) water_->Tick(dt);
    if (preTick_) preTick_(dt);
}

void PhysicsWorld::Mover(int id, bool on) {
    auto it = std::find(movers_.begin(), movers_.end(), id);
    if (on && it == movers_.end()) movers_.push_back(id);
    if (!on && it != movers_.end()) *it = movers_.back(), movers_.pop_back();
}

uint32_t PhysicsWorld::Serial(int id) const {
    const BodyRec* r = impl_->Rec(id);
    return r ? r->serial : 0u;
}

bool PhysicsWorld::Aabb(int id, glm::vec3& lo, glm::vec3& hi) const {
    const BodyRec* r = impl_->Rec(id);
    if (!r) return false;
    btVector3 a, b;
    r->body->getAabb(a, b);
    lo = G(a), hi = G(b);
    return true;
}

void PhysicsWorld::ApplyImpulses(int id, const glm::vec3& linear, const glm::vec3& angular, bool wake) {
    BodyRec* r = impl_->Rec(id);
    if (!r || r->kinematic || r->mass <= 0.0f) return;
    if (wake) r->body->activate(true);
    r->body->applyCentralImpulse(B(linear));
    r->body->applyTorqueImpulse(B(angular));
}

void PhysicsWorld::CollectImpacts() {
    int n = impl_->dispatcher.getNumManifolds();
    for (int i = 0; i < n; ++i) {
        const btPersistentManifold* m = impl_->dispatcher.getManifoldByIndexInternal(i);
        float                       impulse = 0.0f;
        const btManifoldPoint*      strongest = nullptr;
        for (int k = 0; k < m->getNumContacts(); ++k) {
            const btManifoldPoint& p = m->getContactPoint(k);
            impulse += p.getAppliedImpulse();
            if (!strongest || p.getAppliedImpulse() > strongest->getAppliedImpulse()) strongest = &p;
        }
        if (!strongest || impulse <= 0.0f) continue;
        int          a = m->getBody0()->getUserIndex(), b = m->getBody1()->getUserIndex();
        ImpactEvent* e = nullptr;
        for (auto& it : impacts_) {
            if (it.bodyA == a && it.bodyB == b) e = &it;
        }
        if (!e) {
            impacts_.push_back({});
            e         = &impacts_.back();
            e->bodyA  = a;
            e->bodyB  = b;
            e->point  = G(strongest->getPositionWorldOnB());
            e->normal = G(strongest->m_normalWorldOnB);
        } else if (impulse > e->impulse * 0.5f) {
            e->point  = G(strongest->getPositionWorldOnB());
            e->normal = G(strongest->m_normalWorldOnB);
        }
        // Keep up to four distinct places, merging the ones that are close together.
        for (int k = 0; k < m->getNumContacts(); ++k) {
            const btManifoldPoint& p = m->getContactPoint(k);
            if (p.getAppliedImpulse() <= 0.0f) continue;
            glm::vec3 at   = G(p.getPositionWorldOnB());
            int       slot = -1;
            for (int j = 0; j < e->count; ++j) {
                if (glm::distance(e->points[j], at) < 0.25f) slot = j;
            }
            if (slot < 0 && e->count < 4) {
                slot            = e->count++;
                e->points[slot] = at;
                e->share[slot]  = 0.0f;
            }
            if (slot < 0) {
                // Full: give it to the nearest one.
                slot = 0;
                for (int j = 1; j < 4; ++j) {
                    if (glm::distance(e->points[j], at) < glm::distance(e->points[slot], at)) slot = j;
                }
            }
            e->share[slot] += p.getAppliedImpulse();
        }
        e->impulse += impulse;
        // The solver has already taken the closing speed out; the impulse over the reduced mass
        // gives it back.
        const btRigidBody* ra  = btRigidBody::upcast(m->getBody0());
        const btRigidBody* rb  = btRigidBody::upcast(m->getBody1());
        float              inv = (ra ? ra->getInvMass() : 0.0f) + (rb ? rb->getInvMass() : 0.0f);
        e->velocity            = e->impulse * inv;
    }
}

PhysicsWorld::~PhysicsWorld() {
    for (auto* c : impl_->constraints) {
        if (c) {
            impl_->world.removeConstraint(c);
            delete c;
        }
    }
    for (auto& r : impl_->bodies) DestroyBodyRec(impl_->world, r);
}

void PhysicsWorld::Step(float dt) {
    contacts_.clear();
    impacts_.clear();
    // 240 Hz substeps, as many as the time asks for: a frame is 50 ms at most (GameLayer), 12 of
    // them. (Up to 8, a frame of 50 ms lost 17 ms of itself: what the physics moves went in slow
    // motion meanwhile, and the camera behind a car did not.)
    const int steps = impl_->world.stepSimulation(dt, 12, 1.0f / 240.0f);
    stepped_        = static_cast<float>(std::min(steps, 12)) / 240.0f;
    int n = impl_->dispatcher.getNumManifolds();
    for (int i = 0; i < n; ++i) {
        const btPersistentManifold* m = impl_->dispatcher.getManifoldByIndexInternal(i);
        float                       impulse = 0.0f;
        const btManifoldPoint*      deepest = nullptr;
        for (int k = 0; k < m->getNumContacts(); ++k) {
            const btManifoldPoint& p = m->getContactPoint(k);
            impulse += p.getAppliedImpulse();
            if (!deepest || p.getDistance() < deepest->getDistance()) deepest = &p;
        }
        if (!deepest || impulse <= 0.0f) continue;
        ContactEvent e;
        e.bodyA   = m->getBody0()->getUserIndex();
        e.bodyB   = m->getBody1()->getUserIndex();
        e.point   = G(deepest->getPositionWorldOnB());
        e.normal  = G(deepest->m_normalWorldOnB);
        e.impulse = impulse;
        contacts_.push_back(e);
    }
}

// The Bullet shape for `shape` into r (r.shape, and the buffers and children it keeps alive):
// nothing for a heightfield (AddBody makes it, where it needs the pose) or for one that is empty.
static void MakeShape(const ShapeDesc& shape, BodyRec& r) {
    switch (shape.type) {
        case ShapeDesc::Box: r.shape = new btBoxShape(B(shape.half)); break;
        case ShapeDesc::Sphere: r.shape = new btSphereShape(shape.radius); break;
        case ShapeDesc::Capsule: r.shape = new btCapsuleShape(shape.radius, shape.height); break;
        case ShapeDesc::Cylinder: r.shape = new btCylinderShape(B(shape.half)); break;
        case ShapeDesc::Hull: {
            auto* hull = new btConvexHullShape();
            for (const auto& p : shape.points) hull->addPoint(B(p), false);
            hull->recalcLocalAabb();
            hull->setMargin(shape.margin);
            r.shape = hull;
            break;
        }
        case ShapeDesc::Heightfield: break;
        case ShapeDesc::TriangleMesh: {
            if (!shape.meshVertices || !shape.meshIndices || shape.meshVertices->empty() || shape.meshIndices->size() < 3 || shape.meshIndices->size() % 3 != 0) {
                return;
            }
            btIndexedMesh part;
            part.m_numTriangles        = static_cast<int>(shape.meshIndices->size() / 3);
            part.m_triangleIndexBase   = reinterpret_cast<const unsigned char*>(shape.meshIndices->data());
            part.m_triangleIndexStride = static_cast<int>(3 * sizeof(uint32_t));
            part.m_numVertices         = static_cast<int>(shape.meshVertices->size());
            part.m_vertexBase          = reinterpret_cast<const unsigned char*>(shape.meshVertices->data());
            part.m_vertexStride        = static_cast<int>(sizeof(glm::vec3));
            part.m_indexType           = PHY_INTEGER;
            part.m_vertexType          = PHY_FLOAT;
            r.meshInterface            = new btTriangleIndexVertexArray();
            r.meshInterface->addIndexedMesh(part, PHY_INTEGER);
            auto* bvh = new btBvhTriangleMeshShape(r.meshInterface, true, true);
            const glm::vec3 sc = glm::max(glm::abs(shape.meshScale), glm::vec3(1e-4f));
            bvh->setLocalScaling(B(sc));
            r.shape = bvh;
            break;
        }
        case ShapeDesc::Compound: {
            if (shape.children.empty()) return;
            auto* comp = new btCompoundShape(true, static_cast<int>(shape.children.size()));
            for (const auto& ch : shape.children) {
                btCollisionShape* cs = nullptr;
                switch (ch.kind) {
                    case ShapeDesc::CompoundChild::Box: cs = new btBoxShape(B(glm::max(ch.half, glm::vec3(1e-4f)))); break;
                    case ShapeDesc::CompoundChild::Sphere: cs = new btSphereShape(std::max(ch.radius, 1e-4f)); break;
                    case ShapeDesc::CompoundChild::Capsule: cs = new btCapsuleShape(std::max(ch.radius, 1e-4f), std::max(ch.height, 1e-4f)); break;
                    case ShapeDesc::CompoundChild::Cylinder: cs = new btCylinderShape(B(glm::max(ch.half, glm::vec3(1e-4f)))); break;
                    case ShapeDesc::CompoundChild::Hull: {
                        if (ch.points.empty()) continue;
                        auto* hull = new btConvexHullShape();
                        for (const auto& p : ch.points) hull->addPoint(B(p), false);
                        hull->recalcLocalAabb();
                        hull->setMargin(ch.margin);
                        cs = hull;
                        break;
                    }
                }
                if (cs) {
                    comp->addChildShape(B(ch.local), cs);
                    r.childShapes.push_back(cs);
                }
            }
            if (r.childShapes.empty()) {
                delete comp;
                return;
            }
            const glm::vec3 sc = glm::max(glm::abs(shape.meshScale), glm::vec3(1e-4f));
            comp->setLocalScaling(B(sc));
            r.shape = comp;
            break;
        }
    }
}

int PhysicsWorld::AddBody(const ShapeDesc& shape, const Xform& pose, float mass, int layer, int mask, const BodyTag& tag, float friction,
                          float restitution) {
    BodyRec r;
    r.desc = shape;
    MakeShape(shape, r);
    if (!r.shape && shape.type != ShapeDesc::Heightfield) return -1;
    Xform placed = pose;
    if (shape.type == ShapeDesc::Heightfield) {
        // Bullet puts a heightfield's middle (in x and z, and half way between its lowest and
        // highest points) at the body's origin: the pose given is its first sample's corner.
        float lo = 1e9f, hi = -1e9f;
        for (float h : *shape.heights) lo = std::min(lo, h), hi = std::max(hi, h);
        if (hi - lo < 0.01f) hi = lo + 0.01f;
        auto* field = new btHeightfieldTerrainShape(shape.columns, shape.rows, shape.heights->data(), lo, hi, 1, false);
        field->setLocalScaling(btVector3(shape.spacing, 1.0f, shape.spacing));
        r.shape    = field;
        placed.pos = pose.pos + glm::vec3(0.5f * shape.spacing * static_cast<float>(shape.columns - 1), 0.5f * (lo + hi),
                                          0.5f * shape.spacing * static_cast<float>(shape.rows - 1));
    }
    const float effectiveMass = (shape.type == ShapeDesc::TriangleMesh || shape.type == ShapeDesc::Heightfield) ? 0.0f : mass;
    btVector3   inertia(0, 0, 0);
    if (effectiveMass > 0.0f) r.shape->calculateLocalInertia(effectiveMass, inertia);
    r.motion = new btDefaultMotionState(B(placed));
    btRigidBody::btRigidBodyConstructionInfo info(effectiveMass, r.motion, r.shape, inertia);
    info.m_friction    = friction;
    info.m_restitution = restitution;
    r.body             = new btRigidBody(info);
    r.tag              = tag;
    r.layer            = layer;
    r.mask             = mask;
    r.mass             = effectiveMass;
    r.serial           = ++gSerial;
    if (effectiveMass > 0.0f) {
        r.body->setCcdMotionThreshold(0.05f);
        r.body->setCcdSweptSphereRadius(0.04f);
        r.body->setDamping(0.03f, 0.25f);
    }
    int id;
    if (!impl_->freeIds.empty()) {
        id = impl_->freeIds.back();
        impl_->freeIds.pop_back();
        impl_->bodies[id] = r;
    } else {
        id = static_cast<int>(impl_->bodies.size());
        impl_->bodies.push_back(r);
    }
    r.body->setUserIndex(id);
    r.body->setUserIndex2(tag.kind == BodyKind::RagdollBone ? 1 : 0);  // (BodyRestitution)
    impl_->world.addRigidBody(r.body, layer, mask);
    if (effectiveMass > 0.0f) Mover(id, true);
    return id;
}

void PhysicsWorld::RemoveBody(int id) {
    BodyRec* r = impl_->Rec(id);
    if (!r) return;
    // Constraints on this body go first.
    for (auto*& c : impl_->constraints) {
        if (c && (&c->getRigidBodyA() == r->body || &c->getRigidBodyB() == r->body)) {
            impl_->world.removeConstraint(c);
            delete c;
            c = nullptr;
        }
    }
    DestroyBodyRec(impl_->world, *r);
    impl_->freeIds.push_back(id);
    Mover(id, false);
}

bool PhysicsWorld::Valid(int id) const { return impl_->Rec(id) != nullptr; }

Xform PhysicsWorld::GetPose(int id) const {
    const BodyRec* r = impl_->Rec(id);
    if (!r) return {};
    btTransform t;
    if (r->kinematic) r->motion->getWorldTransform(t);
    else t = r->body->getWorldTransform();
    return G(t);
}

void PhysicsWorld::SetPose(int id, const Xform& pose) {
    BodyRec* r = impl_->Rec(id);
    if (!r) return;
    btTransform t = B(pose);
    r->body->setWorldTransform(t);
    r->body->setInterpolationWorldTransform(t);
    r->motion->setWorldTransform(t);
    if (r->mass <= 0.0f) impl_->world.updateSingleAabb(r->body);
    r->body->activate(true);
}

void PhysicsWorld::SetScale(int id, const glm::vec3& scale) {
    BodyRec* r = impl_->Rec(id);
    if (!r || !r->shape) return;
    const glm::vec3 sc = glm::max(glm::abs(scale), glm::vec3(1e-4f));
    r->shape->setLocalScaling(B(sc));
    r->desc.meshScale = sc;
    r->serial         = ++gSerial;
    impl_->world.updateSingleAabb(r->body);
    r->body->activate(true);
}

void PhysicsWorld::MoveKinematic(int id, const Xform& pose) {
    BodyRec* r = impl_->Rec(id);
    if (!r) return;
    r->motion->setWorldTransform(B(pose));
}

glm::vec3 PhysicsWorld::LinearVelocity(int id) const {
    const BodyRec* r = impl_->Rec(id);
    return r ? G(r->body->getLinearVelocity()) : glm::vec3(0.0f);
}
glm::vec3 PhysicsWorld::AngularVelocity(int id) const {
    const BodyRec* r = impl_->Rec(id);
    return r ? G(r->body->getAngularVelocity()) : glm::vec3(0.0f);
}
void PhysicsWorld::SetVelocity(int id, const glm::vec3& linear, const glm::vec3& angular) {
    if (BodyRec* r = impl_->Rec(id)) {
        r->body->setLinearVelocity(B(linear));
        r->body->setAngularVelocity(B(angular));
        r->body->activate(true);
    }
}
void PhysicsWorld::ApplyImpulse(int id, const glm::vec3& impulse, const glm::vec3& worldPoint) {
    if (BodyRec* r = impl_->Rec(id)) {
        r->body->activate(true);
        r->body->applyImpulse(B(impulse), B(worldPoint) - r->body->getCenterOfMassPosition());
    }
}
void PhysicsWorld::ApplyTorque(int id, const glm::vec3& torque) {
    if (BodyRec* r = impl_->Rec(id)) {
        r->body->activate(true);
        r->body->applyTorque(B(torque));  // btDiscreteDynamicsWorld clears forces once after all substeps
    }
}
void PhysicsWorld::ApplyCentralImpulse(int id, const glm::vec3& impulse) {
    if (BodyRec* r = impl_->Rec(id)) {
        r->body->activate(true);
        r->body->applyCentralImpulse(B(impulse));
    }
}

void PhysicsWorld::SetKinematic(int id, bool kinematic, float massWhenDynamic) {
    BodyRec* r = impl_->Rec(id);
    if (!r || r->kinematic == kinematic) return;
    impl_->world.removeRigidBody(r->body);
    if (kinematic) {
        r->body->setMassProps(0.0f, btVector3(0, 0, 0));
        r->body->setCollisionFlags(r->body->getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
        r->body->setActivationState(DISABLE_DEACTIVATION);
        r->body->setLinearVelocity(btVector3(0, 0, 0));
        r->body->setAngularVelocity(btVector3(0, 0, 0));
        r->motion->setWorldTransform(r->body->getWorldTransform());
    } else {
        btVector3 inertia(0, 0, 0);
        r->mass = massWhenDynamic;
        r->shape->calculateLocalInertia(r->mass, inertia);
        r->body->setMassProps(r->mass, inertia);
        r->body->updateInertiaTensor();
        r->body->setCollisionFlags(r->body->getCollisionFlags() & ~btCollisionObject::CF_KINEMATIC_OBJECT);
        btTransform t;
        r->motion->getWorldTransform(t);
        r->body->setWorldTransform(t);
        r->body->forceActivationState(ACTIVE_TAG);
        r->body->setDeactivationTime(0.0f);
        r->body->setCcdMotionThreshold(0.05f);
        r->body->setCcdSweptSphereRadius(0.04f);
    }
    r->kinematic = kinematic;
    impl_->world.addRigidBody(r->body, r->layer, r->mask);
    if (!kinematic) Mover(id, true);
}

void PhysicsWorld::SetLayer(int id, int layer, int mask) {
    BodyRec* r = impl_->Rec(id);
    if (!r || (r->layer == layer && r->mask == mask)) return;
    r->layer = layer;
    r->mask  = mask;
    impl_->world.removeRigidBody(r->body);
    impl_->world.addRigidBody(r->body, layer, mask);
}

void PhysicsWorld::IgnorePair(int a, int b, bool ignore) {
    BodyRec *ra = impl_->Rec(a), *rb = impl_->Rec(b);
    if (!ra || !rb) return;
    ra->body->setIgnoreCollisionCheck(rb->body, ignore);
}

void PhysicsWorld::SetDamping(int id, float linear, float angular) {
    if (BodyRec* r = impl_->Rec(id)) r->body->setDamping(linear, angular);
}
void PhysicsWorld::SetGravityScale(int id, float scale) {
    if (BodyRec* r = impl_->Rec(id)) r->body->setGravity(btVector3(0, gravity_ * scale, 0));
}
float PhysicsWorld::Mass(int id) const {
    const BodyRec* r = impl_->Rec(id);
    return r ? r->mass : 0.0f;
}
BodyTag PhysicsWorld::Tag(int id) const {
    const BodyRec* r = impl_->Rec(id);
    return r ? r->tag : BodyTag{};
}
void PhysicsWorld::SetTag(int id, const BodyTag& tag) {
    if (BodyRec* r = impl_->Rec(id)) r->tag = tag;
}
void PhysicsWorld::Activate(int id) {
    if (BodyRec* r = impl_->Rec(id)) r->body->activate(true);
}
bool PhysicsWorld::IsKinematic(int id) const {
    const BodyRec* r = impl_->Rec(id);
    return r && r->kinematic;
}
const ShapeDesc& PhysicsWorld::Shape(int id) const {
    static const ShapeDesc none;
    const BodyRec*         r = impl_->Rec(id);
    return r ? r->desc : none;
}

void PhysicsWorld::SetHullPoints(int id, const std::vector<glm::vec3>& points) {
    BodyRec* r = impl_->Rec(id);
    if (!r || r->desc.type != ShapeDesc::Hull) return;
    auto* hull = new btConvexHullShape();
    for (const auto& p : points) hull->addPoint(B(p), false);
    hull->recalcLocalAabb();
    hull->setMargin(0.02f);
    btCollisionShape* old = r->shape;
    r->body->setCollisionShape(hull);
    r->shape       = hull;
    r->desc.points = points;
    r->serial      = ++gSerial;
    // Cached contacts and the broadphase box belong to the old shape.
    impl_->world.getBroadphase()->getOverlappingPairCache()->cleanProxyFromPairs(r->body->getBroadphaseHandle(), impl_->world.getDispatcher());
    impl_->world.updateSingleAabb(r->body);
    delete old;
    r->body->activate(true);
}

bool PhysicsWorld::SetShape(int id, const ShapeDesc& shape) {
    BodyRec* r = impl_->Rec(id);
    if (!r || !r->body || shape.type == ShapeDesc::Heightfield || r->desc.type == ShapeDesc::Heightfield) return false;
    BodyRec fresh;
    MakeShape(shape, fresh);
    if (!fresh.shape) return false;
    r->body->setCollisionShape(fresh.shape);
    // Cached contacts and the broadphase box belong to the old shape.
    impl_->world.getBroadphase()->getOverlappingPairCache()->cleanProxyFromPairs(r->body->getBroadphaseHandle(), impl_->world.getDispatcher());
    impl_->world.updateSingleAabb(r->body);
    delete r->shape;
    delete r->meshInterface;
    for (btCollisionShape* child : r->childShapes) delete child;
    r->shape         = fresh.shape;
    r->meshInterface = fresh.meshInterface;
    r->childShapes   = std::move(fresh.childShapes);
    r->desc          = shape;
    r->serial        = ++gSerial;
    r->body->activate(true);
    return true;
}

void PhysicsWorld::SetInertia(int id, const glm::vec3& diagonal) {
    BodyRec* r = impl_->Rec(id);
    if (!r || r->mass <= 0.0f) return;
    r->body->setMassProps(r->mass, B(diagonal));
    r->body->updateInertiaTensor();
}

glm::vec3 PhysicsWorld::LocalInertia(int id) const {
    const BodyRec* r = impl_->Rec(id);
    return r && r->mass > 0.0f && !r->kinematic ? G(r->body->getLocalInertia()) : glm::vec3(0.0f);
}

glm::vec3 PhysicsWorld::PointVelocity(int id, const glm::vec3& worldPoint) const {
    const BodyRec* r = impl_->Rec(id);
    if (!r) return glm::vec3(0.0f);
    return G(r->body->getVelocityInLocalPoint(B(worldPoint) - r->body->getCenterOfMassPosition()));
}

float PhysicsWorld::Friction(int id) const {
    const BodyRec* r = impl_->Rec(id);
    return r ? static_cast<float>(r->body->getFriction()) : 1.0f;
}
void PhysicsWorld::SetFriction(int id, float friction) {
    if (BodyRec* r = impl_->Rec(id)) r->body->setFriction(friction);
}
void PhysicsWorld::SetTorsionFriction(int id, float radius) {
    if (BodyRec* r = impl_->Rec(id)) {
        // Bullet only adds the torsion row where there is rolling friction too: a trace of it
        // (its torque is capped at 1e-4 m times the push, nothing a rolling foot would feel).
        r->body->setRollingFriction(radius > 0.0f ? 1e-4f : 0.0f);
        r->body->setSpinningFriction(radius);
    }
}
void PhysicsWorld::SetRestitution(int id, float restitution) {
    if (BodyRec* r = impl_->Rec(id)) r->body->setRestitution(restitution);
}
void PhysicsWorld::KeepAwake(int id, bool awake) {
    if (BodyRec* r = impl_->Rec(id)) r->body->setActivationState(awake ? DISABLE_DEACTIVATION : ACTIVE_TAG);
}
void PhysicsWorld::Sleep(int id) {
    BodyRec* r = impl_->Rec(id);
    if (!r || r->kinematic || r->mass <= 0.0f) return;
    r->body->setLinearVelocity(btVector3(0, 0, 0));
    r->body->setAngularVelocity(btVector3(0, 0, 0));
    r->body->clearForces();
    r->body->forceActivationState(ISLAND_SLEEPING);
}
bool PhysicsWorld::Asleep(int id) const {
    const BodyRec* r = impl_->Rec(id);
    return r && r->body->getActivationState() == ISLAND_SLEEPING;
}

int PhysicsWorld::AddConeTwist(int a, int b, const Xform& frameA, const Xform& frameB, float swing1, float swing2, float twist) {
    BodyRec *ra = impl_->Rec(a), *rb = impl_->Rec(b);
    if (!ra || !rb) return -1;
    auto* c = new btConeTwistConstraint(*ra->body, *rb->body, B(frameA), B(frameB));
    c->setLimit(swing1, swing2, twist, 0.9f, 0.3f, 1.0f);
    impl_->world.addConstraint(c, true);
    impl_->constraints.push_back(c);
    return static_cast<int>(impl_->constraints.size()) - 1;
}

int PhysicsWorld::AddHinge(int a, int b, const Xform& frameA, const Xform& frameB, float low, float high) {
    BodyRec *ra = impl_->Rec(a), *rb = impl_->Rec(b);
    if (!ra || !rb) return -1;
    auto* c = new btHingeConstraint(*ra->body, *rb->body, B(frameA), B(frameB));
    c->setLimit(low, high, 0.9f, 0.3f, 1.0f);
    impl_->world.addConstraint(c, true);
    impl_->constraints.push_back(c);
    return static_cast<int>(impl_->constraints.size()) - 1;
}

namespace {
MuscleConstraint* AsMuscle(btTypedConstraint* c) {
    return c && c->getConstraintType() == MuscleConstraint::kType ? static_cast<MuscleConstraint*>(c) : nullptr;
}
}  // namespace

int PhysicsWorld::AddJoint(int a, int b, const Xform& frameA, const Xform& frameB, const JointDesc& desc) {
    BodyRec *ra = a >= 0 ? impl_->Rec(a) : nullptr, *rb = impl_->Rec(b);
    if ((a >= 0 && !ra) || !rb) return -1;
    btRigidBody& bodyA = ra ? *ra->body : btTypedConstraint::getFixedBody();
    auto*        c     = new MuscleConstraint(bodyA, *rb->body, B(frameA), B(frameB), desc);
    impl_->world.addConstraint(c, true);
    impl_->constraints.push_back(c);
    return static_cast<int>(impl_->constraints.size()) - 1;
}

void PhysicsWorld::SetJointDrive(int joint, const JointDrive& drive) {
    if (joint < 0 || joint >= static_cast<int>(impl_->constraints.size())) return;
    if (MuscleConstraint* m = AsMuscle(impl_->constraints[joint])) m->drive = drive;
}

void PhysicsWorld::SetJointEnabled(int joint, bool enabled) {
    if (joint < 0 || joint >= static_cast<int>(impl_->constraints.size())) return;
    if (MuscleConstraint* m = AsMuscle(impl_->constraints[joint])) m->enabled = enabled;
}

void PhysicsWorld::SetJointLimits(int joint, const JointDesc& desc) {
    if (joint < 0 || joint >= static_cast<int>(impl_->constraints.size())) return;
    if (MuscleConstraint* m = AsMuscle(impl_->constraints[joint])) {
        m->desc = desc;
        m->setOverrideNumSolverIterations(desc.iterations);
    }
}

JointState PhysicsWorld::GetJointState(int joint) const {
    if (joint < 0 || joint >= static_cast<int>(impl_->constraints.size())) return {};
    const MuscleConstraint* m = AsMuscle(impl_->constraints[joint]);
    return m ? m->State() : JointState{};
}

float PhysicsWorld::Overlap(int a, int b, float margin) const {
    const BodyRec *ra = impl_->Rec(a), *rb = impl_->Rec(b);
    if (!ra || !rb) return -margin;
    struct Cb : btCollisionWorld::ContactResultCallback {
        float    deepest = 1e9f;
        btScalar addSingleResult(btManifoldPoint& cp, const btCollisionObjectWrapper*, int, int, const btCollisionObjectWrapper*, int, int) override {
            deepest = std::min(deepest, static_cast<float>(cp.getDistance()));
            return 0;
        }
    } cb;
    cb.m_closestDistanceThreshold = margin;
    impl_->world.contactPairTest(ra->body, rb->body, cb);
    return cb.deepest > 1e8f ? -margin : -cb.deepest;
}

void PhysicsWorld::RemoveConstraint(int id) {
    if (id < 0 || id >= static_cast<int>(impl_->constraints.size()) || !impl_->constraints[id]) return;
    impl_->world.removeConstraint(impl_->constraints[id]);
    delete impl_->constraints[id];
    impl_->constraints[id] = nullptr;
}

bool PhysicsWorld::Raycast(const glm::vec3& from, const glm::vec3& to, RayHit& out, int mask, int ignoreBody) const {
    out = RayHit{};
    RayCb cb(B(from), B(to));
    cb.m_collisionFilterGroup = Layer::All;
    cb.m_collisionFilterMask  = mask;
    if (const BodyRec* r = impl_->Rec(ignoreBody)) cb.ignore = r->body;
    impl_->world.rayTest(B(from), B(to), cb);
    if (!cb.hasHit()) return false;
    out.hit      = true;
    out.point    = G(cb.m_hitPointWorld);
    out.normal   = glm::normalize(G(cb.m_hitNormalWorld));
    out.fraction = cb.m_closestHitFraction;
    out.body     = cb.m_collisionObject->getUserIndex();
    out.tag      = Tag(out.body);
    return true;
}

static bool Sweep(btDiscreteDynamicsWorld& world, const btConvexShape& shape, const glm::vec3& from, const glm::vec3& to, RayHit& out, int mask,
                  const btCollisionObject* ignore, const btQuaternion& rot = btQuaternion::getIdentity()) {
    out = RayHit{};
    if (glm::distance(from, to) < 1e-6f) return false;
    btTransform a(rot, B(from)), b(rot, B(to));
    SweepCb     cb(B(from), B(to));
    cb.m_collisionFilterGroup = Layer::All;
    cb.m_collisionFilterMask  = mask;
    cb.ignore                 = ignore;
    world.convexSweepTest(&shape, a, b, cb, 0.0f);
    if (!cb.hasHit()) return false;
    out.hit      = true;
    out.point    = G(cb.m_hitPointWorld);
    out.normal   = glm::normalize(G(cb.m_hitNormalWorld));
    out.fraction = cb.m_closestHitFraction;
    out.body     = cb.m_hitCollisionObject->getUserIndex();
    return true;
}

bool PhysicsWorld::SweepSphere(const glm::vec3& from, const glm::vec3& to, float radius, RayHit& out, int mask, int ignoreBody) const {
    btSphereShape  shape(radius);
    const BodyRec* r  = impl_->Rec(ignoreBody);
    bool           ok = Sweep(impl_->world, shape, from, to, out, mask, r ? r->body : nullptr);
    if (ok) out.tag = Tag(out.body);
    return ok;
}

std::vector<RayHit> PhysicsWorld::SweepSphereAll(const glm::vec3& from, const glm::vec3& to, float radius, int mask, int ignoreBody) const {
    // (Bullet asks the callback about each body met; the closest fraction is left at 1, so that
    // none is passed over for one nearer.)
    struct Cb : btCollisionWorld::ConvexResultCallback {
        const btCollisionObject* ignore = nullptr;
        std::vector<std::pair<const btCollisionObject*, RayHit>> met;
        bool needsCollision(btBroadphaseProxy* proxy) const override {
            if (proxy->m_clientObject == ignore) return false;
            if (const auto* other = static_cast<const btCollisionObject*>(proxy->m_clientObject); ignore && other && (!ignore->checkCollideWith(other) || !other->checkCollideWith(ignore))) return false;
            return (proxy->m_collisionFilterGroup & m_collisionFilterMask) != 0;
        }
        btScalar addSingleResult(btCollisionWorld::LocalConvexResult& r, bool normalInWorldSpace) override {
            RayHit h;
            h.hit      = true;
            h.fraction = r.m_hitFraction;
            h.point    = G(r.m_hitPointLocal);  // (in the world for a sweep)
            h.normal   = G(normalInWorldSpace ? r.m_hitNormalLocal : r.m_hitCollisionObject->getWorldTransform().getBasis() * r.m_hitNormalLocal);
            h.body     = r.m_hitCollisionObject->getUserIndex();
            for (auto& m : met)
                if (m.first == r.m_hitCollisionObject) {
                    if (h.fraction < m.second.fraction) m.second = h;
                    return m_closestHitFraction;
                }
            met.emplace_back(r.m_hitCollisionObject, h);
            return m_closestHitFraction;
        }
    } cb;
    std::vector<RayHit> out;
    if (glm::distance(from, to) < 1e-6f) return out;
    btSphereShape shape(radius);
    cb.m_collisionFilterGroup = Layer::All;
    cb.m_collisionFilterMask  = mask;
    if (const BodyRec* r = impl_->Rec(ignoreBody)) cb.ignore = r->body;
    impl_->world.convexSweepTest(&shape, btTransform(btQuaternion::getIdentity(), B(from)), btTransform(btQuaternion::getIdentity(), B(to)), cb, 0.0f);
    out.reserve(cb.met.size());
    for (auto& m : cb.met) {
        if (glm::length(m.second.normal) > 1e-6f) m.second.normal = glm::normalize(m.second.normal);
        m.second.tag = Tag(m.second.body);
        out.push_back(m.second);
    }
    std::sort(out.begin(), out.end(), [](const RayHit& a, const RayHit& b) { return a.fraction < b.fraction; });
    return out;
}

bool PhysicsWorld::SweepCylinder(const glm::vec3& from, const glm::vec3& to, const glm::quat& rot, float radius, float halfWidth, RayHit& out, int mask,
                                 int ignoreBody) const {
    btCylinderShapeX shape(btVector3(halfWidth, radius, radius));
    shape.setMargin(0.005f);
    const BodyRec* r  = impl_->Rec(ignoreBody);
    bool           ok = Sweep(impl_->world, shape, from, to, out, mask, r ? r->body : nullptr, B(rot));
    if (ok) out.tag = Tag(out.body);
    return ok;
}

bool PhysicsWorld::SweepCapsule(const glm::vec3& from, const glm::vec3& to, float radius, float height, RayHit& out, int mask,
                                int ignoreBody) const {
    btCapsuleShape shape(radius, height);
    const BodyRec* r  = impl_->Rec(ignoreBody);
    bool           ok = Sweep(impl_->world, shape, from, to, out, mask, r ? r->body : nullptr);
    if (ok) out.tag = Tag(out.body);
    return ok;
}

float PhysicsWorld::CapsulePenetration(const glm::vec3& centre, float radius, float height, int mask, int ignoreBody) const {
    btCapsuleShape     shape(radius, height);
    btCollisionObject  probe;
    probe.setCollisionShape(&shape);
    probe.setWorldTransform(btTransform(btQuaternion::getIdentity(), btVector3(centre.x, centre.y, centre.z)));
    struct Cb : btCollisionWorld::ContactResultCallback {
        const btCollisionObject* ignore  = nullptr;
        float                    deepest = 0.0f;
        bool needsCollision(btBroadphaseProxy* proxy) const override {
            return proxy->m_clientObject != ignore && (proxy->m_collisionFilterGroup & m_collisionFilterMask) != 0;
        }
        btScalar addSingleResult(btManifoldPoint& cp, const btCollisionObjectWrapper*, int, int, const btCollisionObjectWrapper*, int, int) override {
            deepest = std::max(deepest, static_cast<float>(-cp.getDistance()));
            return 0;
        }
    } cb;
    cb.m_collisionFilterGroup = Layer::All;
    cb.m_collisionFilterMask  = mask;
    if (const BodyRec* r = impl_->Rec(ignoreBody)) cb.ignore = r->body;
    impl_->world.contactTest(&probe, cb);
    return cb.deepest;
}

int PhysicsWorld::BodyCount() const {
    int n = 0;
    for (const auto& r : impl_->bodies) n += r.body ? 1 : 0;
    return n;
}

void PhysicsWorld::ForEachBody(const std::function<void(int id)>& fn) const {
    for (int i = 0; i < static_cast<int>(impl_->bodies.size()); ++i) {
        if (impl_->bodies[i].body) fn(i);
    }
}

}  // namespace loco
