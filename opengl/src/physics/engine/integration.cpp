#include "pch.h"

#include "physics/public/engine.h"
#include "physics/collider/aabb.h"
#include "physics/collider/body_collider_utils.h"

namespace physics {

using namespace internal;

//==============================================================
// Integrate Forces / Velocities
//==============================================================
void Engine::integrateForcesAndVelocities(
   const std::vector<BodyHandle>& awakeBodies,
   float dt)
{
   for (BodyHandle bodyHandle : awakeBodies) {
      RigidBody& body = physicsStorage.getBody(bodyHandle);

      if (body.colliderRef.isNone())
         continue;

      if (body.type != BodyType::Dynamic)
         continue;

      SleepState& sleepState =
         physicsStorage.getSleepState(body.sleepStateHandle);

      ColliderHandle singleCollider{};

      if (body.colliderRef.isSingle()) {
         singleCollider = body.colliderRef.single;
      }
      else if (body.colliderRef.isCompound()) {
         const Compound& compound =
            physicsStorage.getCompound(body.colliderRef.compound);

         if (compound.colliders.size() == 1)
            singleCollider = compound.colliders.front();
      }

      if (singleCollider.isSet()) {
         const Collider& collider =
            physicsStorage.getCollider(singleCollider);

         body.applyRollingFriction(
            collider.type, dt, sleepState
         );
      }

      body.applyVelocityDamping(dt, sleepState);
      body.applyGravity(dt);
   }
}

//==============================================================
// Integrate Positions and Update Colliders
//==============================================================
void Engine::integratePositionsAndColliders(
   const std::vector<BodyHandle>& awakeBodies,
   float dt)
{
   for (BodyHandle bodyHandle : awakeBodies) {
      RigidBody& body = physicsStorage.getBody(bodyHandle);

      body.integratePose(dt);
      body.updateInertiaWorld();

      updateBodyColliders(body, physicsStorage);
   }
}

}