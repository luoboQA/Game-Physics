#include "PhysicsWorld.h"
#include "GJK.h"
#include "EPA.h"
#include <cstdio>
#include <algorithm>

PhysicsWorld::PhysicsWorld(const Vec3& gravity)
    : m_gravity(gravity) {
    m_broadphase = new NSquaredBroadphase();
    printf("[PhysicsWorld] Created with gravity (%.2f,%.2f,%.2f)\n", 
           gravity.x, gravity.y, gravity.z);
}

PhysicsWorld::~PhysicsWorld() {
    delete m_broadphase;
    for (RigidBody* body : m_bodies) {
        delete body;
    }
}

void PhysicsWorld::AddRigidBody(RigidBody* body) {
    if (body) {
        m_bodies.push_back(body);
        for (Collider* collider : body->m_colliders) {
            m_broadphase->AddCollider(collider);
        }
        printf("[PhysicsWorld] Added rigid body, total: %zu\n", m_bodies.size());
    }
}

void PhysicsWorld::RemoveRigidBody(RigidBody* body) {
    auto it = std::find(m_bodies.begin(), m_bodies.end(), body);
    if (it != m_bodies.end()) {
        for (Collider* collider : body->m_colliders) {
            m_broadphase->RemoveCollider(collider);
        }
        m_bodies.erase(it);
        printf("[PhysicsWorld] Removed rigid body\n");
    }
}

void PhysicsWorld::Step(float dt) {
    // 1. 应用重力
    for (RigidBody* body : m_bodies) {
        if (!body->m_isStatic) {
            Vec3 gravityForce = m_gravity * body->m_mass;
            body->ApplyForce(gravityForce, body->m_globalCentroid);
        }
    }
    
    // 2. 积分更新
    for (RigidBody* body : m_bodies) {
        body->Integrate(dt);
    }
    
    // 3. 更新宽阶段
    m_broadphase->Update();
    
    // 4. 精确碰撞检测。Stage 3 only produces manifolds; impulse response
    // belongs to Stage 4 and must not be hidden here.
    m_contactManifolds.clear();
    const auto& pairs = m_broadphase->GetPotentialCollisions();
    
    for (const auto& pair : pairs) {
        Collider* colliderA = pair.first;
        Collider* colliderB = pair.second;
        
        if (colliderA->body->m_isStatic && colliderB->body->m_isStatic) continue;
        
        GJKResult gjkResult;
        if (GJK(colliderA, colliderB, &gjkResult) && gjkResult.isColliding) {
            ContactManifold manifold;
            if (EPA(colliderA, colliderB, gjkResult.simplex, &manifold)) {
                m_contactManifolds.push_back(manifold);
                
                printf("[PhysicsWorld] COLLISION! Depth: %.4f\n", manifold.penetrationDepth);
            }
        }
    }
    
}
