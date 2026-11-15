#include "pch.h"
#include "narrowphase_manager.h"

#include "physics/broadphase/broadphase_manager.h"

#include "physics/collider/body_collider_utils.h"

namespace physics::internal {

namespace {
std::optional<ShapePairKind> classifyShapePair(
   const Collider& colliderA,
   const Collider& colliderB)
{
   if (colliderA.type == ShapeType::BOX &&
      colliderB.type == ShapeType::BOX) {
      return ShapePairKind::BoxBox;
   }

   if ((colliderA.type == ShapeType::BOX &&
      colliderB.type == ShapeType::SPHERE) ||
      (colliderA.type == ShapeType::SPHERE &&
      colliderB.type == ShapeType::BOX)) {
      return ShapePairKind::BoxSphere;
   }

   if ((colliderA.type == ShapeType::BOX &&
      colliderB.type == ShapeType::HULL) ||
      (colliderA.type == ShapeType::HULL &&
      colliderB.type == ShapeType::BOX)) {
      return ShapePairKind::BoxHull;
   }

   if ((colliderA.type == ShapeType::BOX &&
      colliderB.type == ShapeType::MESH) ||
      (colliderA.type == ShapeType::MESH &&
      colliderB.type == ShapeType::BOX)) {
      return ShapePairKind::BoxMesh;
   }

   if (colliderA.type == ShapeType::SPHERE &&
      colliderB.type == ShapeType::SPHERE) {
      return ShapePairKind::SphereSphere;
   }

   if ((colliderA.type == ShapeType::SPHERE &&
      colliderB.type == ShapeType::HULL) ||
      (colliderA.type == ShapeType::HULL &&
      colliderB.type == ShapeType::SPHERE)) {
      return ShapePairKind::SphereHull;
   }

   if ((colliderA.type == ShapeType::SPHERE &&
      colliderB.type == ShapeType::MESH) ||
      (colliderA.type == ShapeType::MESH &&
      colliderB.type == ShapeType::SPHERE)) {
      return ShapePairKind::SphereMesh; 
   }

   if (colliderA.type == ShapeType::HULL &&
      colliderB.type == ShapeType::MESH) {
      return ShapePairKind::HullMesh;
   }

   if (colliderA.type == ShapeType::HULL &&
      colliderB.type == ShapeType::HULL) {
      return ShapePairKind::HullHull;
   }

   if (colliderA.type == ShapeType::MESH &&
      colliderB.type == ShapeType::MESH) {
      return ShapePairKind::MeshMesh;
   }

   return std::nullopt;
}
}

//=======================================================
//              Initialization
//=======================================================
void NarrowphaseManager::init(
   PhysicsStorage* storage,
   CollisionManifold* collisionManifold,
   std::vector<DebugSpeculativeContact>* debugSpeculativeContacts,
   std::unordered_map<size_t, Contact>* contactCache)
{
   this->storage = storage;
   this->collisionManifold = collisionManifold;
   this->debugSpeculativeContacts = debugSpeculativeContacts;
   this->contactCache = contactCache;
}

void NarrowphaseManager::clear() {
   externalContacts.clear();
   terrainTriCandidates.clear();
   SAT_resultsList.clear();
}

//=======================================================
//    Narrow phase
//=======================================================
void NarrowphaseManager::narrowPhase(
   const PairBatch& pairs,
   ContactBatch& batch,
   const SweepFrame& sweepFrame,
   float dt)
{
   externalContacts.clear();
   normalHitPairs.clear();
   pendingSweepHits.clear();

   // Terrain
   for (const TerrainPair& pair : pairs.terrainPairs) {
      processTerrainPair(pair, batch);
   }

   // Speculative terrain
   for (const SpeculativeTerrainPair& pair : pairs.speculativeTerrainPairs) {
      processSpeculativeTerrainPair(pair, sweepFrame, dt);
   }

   // Dynamic
   double start = glfwGetTime();
   for (const DynamicPair& pair : pairs.dynamicPairs) {
      processDynamicPair(pair, batch);
   }

   // Speculative dynamic
   start = glfwGetTime();
   for (const SpeculativeDynamicPair& pair : pairs.speculativeDynamicPairs) {
      processSpeculativePair(pair, sweepFrame, dt);
   }

   flushPendingSweepHits(batch);
}

//=======================================================
//    Dynamic Pair     
//=======================================================
void NarrowphaseManager::processDynamicPair(
   const DynamicPair& pair,
   ContactBatch& batch)
{
   RigidBody& bodyA = storage->getBody(pair.bodyA);
   RigidBody& bodyB = storage->getBody(pair.bodyB);

   forEachBodyCollider(
      *storage,
      bodyA.colliderRef,
      [&](ColliderHandle colA)
      {
         Collider& colliderA = storage->getCollider(colA);

         if (!colliderA.enabled)
            return;

         forEachBodyCollider(
            *storage,
            bodyB.colliderRef,
            [&](ColliderHandle colB)
            {
               Collider& colliderB = storage->getCollider(colB);

               if (!colliderB.enabled)
                  return;

               // Broadphase filtering per collider if of them are Compounds
               if (bodyA.colliderRef.isCompound() || 
                  bodyB.colliderRef.isCompound()) 
               {
                  if (!colliderA.getAABB().intersects(colliderB.getAABB()))
                     return;
               }

               const auto shapePair =
                  classifyShapePair(colliderA, colliderB);

               if (!shapePair)
                  return;

               ResolvedColliderPair resolved{
                  ColliderEndpointRef{ pair.bodyA, colA, &bodyA, &colliderA },
                  ColliderEndpointRef{ pair.bodyB, colB, &bodyB, &colliderB },
                  *shapePair
               };

               std::optional<OverlapHit> hit;

               switch (*shapePair) {
               case ShapePairKind::BoxBox:
                  hit = tryBoxBox(std::move(resolved)); break;
               case ShapePairKind::BoxSphere:
                  hit = tryBoxSphere(std::move(resolved)); break;
               case ShapePairKind::BoxHull:
                  hit = tryBoxHull(std::move(resolved)); break;
               case ShapePairKind::BoxMesh:
                  hit = tryBoxMesh(std::move(resolved)); break;
               case ShapePairKind::SphereSphere:
                  hit = trySphereSphere(std::move(resolved)); break;
               case ShapePairKind::SphereHull:
                  hit = trySphereHull(std::move(resolved)); break;
               case ShapePairKind::SphereMesh:
                  hit = trySphereMesh(std::move(resolved)); break;
               case ShapePairKind::HullHull:
                  hit = tryHullHull(std::move(resolved)); break;
               case ShapePairKind::HullMesh:
                  hit = tryHullMesh(std::move(resolved)); break;
               case ShapePairKind::MeshMesh:
                  hit = tryMeshMesh(std::move(resolved)); break;
               }
               if (!hit)
                  return;

               PairKey key = makeColliderPairKey(
                  hit->pair.a.colliderHandle,
                  hit->pair.b.colliderHandle
               );

               normalHitPairs.insert(key);
               emitRigidContact(batch, *hit);
            }
         );
      }
   );
}

//=======================================================
//    Speculative pair
//=======================================================
void NarrowphaseManager::processSpeculativePair(
   const SpeculativeDynamicPair& pair,
   const SweepFrame& sweepFrame,
   float dt)
{
   RigidBody& bodyA = storage->getBody(pair.bodyA);
   RigidBody& bodyB = storage->getBody(pair.bodyB);

   if (bodyA.type == BodyType::Kinematic &&
      bodyB.type == BodyType::Kinematic)
      return;

   // Get speculative metadata
   auto getSweepInfo = [&](BodyHandle handle) -> const BodySweepInfo* {
      const BodySweepInfo& info = sweepFrame.infoByBodySlot[handle.slot];

      return info.bodyAABBIdx != -1 ? &info : nullptr;
      };

   const BodySweepInfo* infoA = getSweepInfo(pair.bodyA);
   const BodySweepInfo* infoB = getSweepInfo(pair.bodyB);

   // Step forward to next child even if AABB-test failed
   int childIdxA = 0;

   // #TODO: Narrowphase: Om childSweptAABBs innehåller en AABB per collider, 
   // även för inaktiva colliders, blir indexeringen fel när en collider är disabled.

   forEachBodyCollider(
      *storage,
      bodyA.colliderRef,
      [&](ColliderHandle colA)
      {
         Collider& colliderA = storage->getCollider(colA);

         if (!colliderA.enabled)
            return;

         // Swept AABB if speculative, otherwise tight AABB
         const AABB& aabbA = infoA
            ? sweepFrame.childSweptAABBs[infoA->childStart + childIdxA]
            : colliderA.getAABB();

         ++childIdxA;

         // Step forward to next child even if AABB-test failed
         int childIdxB = 0;

         forEachBodyCollider(
            *storage,
            bodyB.colliderRef,
            [&](ColliderHandle colB)
            {
               Collider& colliderB = storage->getCollider(colB);

               if (!colliderB.enabled)
                  return;

               const AABB& aabbB = infoB
                  ? sweepFrame.childSweptAABBs[infoB->childStart + childIdxB]
                  : colliderB.getAABB();

               ++childIdxB;

               // Midphase: reject before expensive SAT
               // if of them are Compounds 
               if (bodyA.colliderRef.isCompound() ||
                  bodyB.colliderRef.isCompound())
               {
                  if (!aabbA.intersects(aabbB))
                     return;
               }

               PairKey key = makeColliderPairKey(colA, colB);

               if (normalHitPairs.contains(key))
                  return;

               const auto shapePair =classifyShapePair(colliderA, colliderB);

               if (!shapePair)
                  return;

               ResolvedColliderPair resolved{
                  ColliderEndpointRef{ pair.bodyA, colA, &bodyA, &colliderA },
                  ColliderEndpointRef{ pair.bodyB, colB, &bodyB, &colliderB },
                  *shapePair
               };

               std::optional<SweepHit> hit;

               switch (*shapePair) {
               case ShapePairKind::BoxBox:
                  hit = trySpeculativeBoxBox(std::move(resolved), dt, pair.sweepOwner);
                  break;
               case ShapePairKind::BoxSphere:
                  hit = trySpeculativeBoxSphere(std::move(resolved), dt, pair.sweepOwner);
                  break;
               case ShapePairKind::SphereSphere:
                  hit = trySpeculativeSphereSphere(std::move(resolved), dt, pair.sweepOwner);
                  break;
               }
               if (hit)
                  pendingSweepHits.emplace_back(std::move(*hit));
            }
         );
      }
   );
}

//=======================================================
//     Normal Terrain pair processing
//=======================================================
void NarrowphaseManager::processTerrainPair(
   const TerrainPair& pair,
   ContactBatch& batch)
{
   RigidBody& body = storage->getBody(pair.body);

   if (body.type == BodyType::Kinematic && !body.reportContacts)
      return;

   if (body.type == BodyType::Dynamic) {
      SleepState& sleepState =
         storage->getSleepState(body.sleepStateHandle);

      if (sleepState.isAsleep())
         return;
   }

   const bool isCompound = body.colliderRef.isCompound();

   forEachBodyCollider(
      *storage,
      body.colliderRef,
      [&](ColliderHandle colliderH)
      {
         Collider& collider =
            storage->getCollider(colliderH);

         if (!collider.enabled)
            return;

         const std::vector<Tri*>* candidates = &pair.tris;

         // Midphase filtering for compounds
         if (isCompound) {
            terrainTriCandidates.clear();

            collectTerrainTriCandidates(
               collider,
               pair.tris,
               terrainTriCandidates
            );

            if (terrainTriCandidates.empty())
               return;

            candidates = &terrainTriCandidates;
         }

         SAT_resultsList.clear();
         SAT_resultsList.reserve(candidates->size());

         switch (collider.type) {
         case ShapeType::BOX:
            processTerrainTriBox(
               batch, pair.body, &collider, &body, *candidates
            );
            break;

         case ShapeType::SPHERE:
            processTerrainTriSphere(
               batch, pair.body, &collider, &body, *candidates
            );
            break;
         }
      }
   );
}

//=======================================================
//     Speculative Terrain pair processing
//=======================================================
void NarrowphaseManager::processSpeculativeTerrainPair(
   const SpeculativeTerrainPair& pair,
   const SweepFrame& sweepFrame,
   float dt)
{
   RigidBody& body = storage->getBody(pair.body);

   if (body.type == BodyType::Kinematic)
      return;

   const BodySweepInfo& info = sweepFrame.infoByBodySlot[pair.body.slot];

   // Step forward to next child even if AABB-test failed
   int childIdx = 0;

   // #TODO: Narrowphase: Om childSweptAABBs innehåller en AABB per collider, 
   // även för inaktiva colliders, blir indexeringen fel när en collider är disabled.

   forEachBodyCollider(
      *storage,
      body.colliderRef,
      [&](ColliderHandle colliderH)
      {
         Collider& collider =
            storage->getCollider(colliderH);

         if (!collider.enabled)
            return;

         const AABB& sweptAABB =
            sweepFrame.childSweptAABBs[info.childStart + childIdx];

         ++childIdx;

         ColliderEndpointRef colliderRef{
            pair.body,
            colliderH,
            &body,
            &collider
         };

         for (Tri* tri : pair.tris) 
         {
            // Midphase filtering
            if (!sweptAABB.intersects(tri->getAABB()))
               continue;

            std::optional<TerrainSweepHit> hit;

            switch (collider.type) {
            case ShapeType::BOX:
               hit = trySpeculativeBoxTriangle(
                  colliderRef, tri, dt, pair.body
               );
               break;

            case ShapeType::SPHERE:
               hit = trySpeculativeSphereTriangle(
                  colliderRef, tri, dt, pair.body
               );
               break;
            }

            if (hit)
               pendingSweepHits.emplace_back(std::move(*hit));
         }
      }
   );
}

//=======================================================
//     Collider and body handle packing for pair keys
//=======================================================
uint64_t NarrowphaseManager::packColliderHandle(ColliderHandle h) {
   return (uint64_t(h.slot) << 32) | uint64_t(h.gen);
}
uint64_t NarrowphaseManager::packBodyHandle(BodyHandle h) {
   return (uint64_t(h.slot) << 32) | uint64_t(h.gen);
}
PairKey NarrowphaseManager::makeColliderPairKey(ColliderHandle a, ColliderHandle b) {
   uint64_t pa = packColliderHandle(a);
   uint64_t pb = packColliderHandle(b);

   if (pa > pb) {
      std::swap(pa, pb);
   }

   return { pa, pb };
}

//=======================================================
//     Runtime data generation
//=======================================================
ContactRuntime NarrowphaseManager::makeRuntimeData(
   RigidBody* bodyA, RigidBody* bodyB,
   Collider* colliderA, Collider* colliderB) const
{
   ContactRuntime rt;
   rt.bodyA = bodyA;
   rt.bodyB = bodyB;
   rt.colliderA = colliderA;
   rt.colliderB = colliderB;
   return rt;
}

ContactRuntime NarrowphaseManager::makeRuntimeData(
   RigidBody* bodyA,
   Collider* colliderA) const
{
   ContactRuntime rt;
   rt.bodyA = bodyA;
   rt.colliderA = colliderA;
   return rt;
}

//=======================================================
//     Terrain tri candidate collection
//=======================================================
void NarrowphaseManager::collectTerrainTriCandidates(
   Collider& collider,
   const std::vector<Tri*>& inputTris,
   std::vector<Tri*>& outCandidates)
{
   outCandidates.clear();

   const AABB& colAABB = collider.getAABB();
   for (Tri* tri : inputTris) {
      if (tri->getAABB().intersects(colAABB)) {
         outCandidates.push_back(tri);
      }
   }
}


}
