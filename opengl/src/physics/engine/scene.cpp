#include "pch.h"

#include "physics/public/engine.h"

namespace physics {

using namespace internal;

//====================================
// Internal scene setup
//====================================
void Engine::activateScene(
   const std::vector<Triangle>& terrainInput)
{
   terrainTriangles.clear();
   terrainTriangles.reserve(terrainInput.size());

   for (const Triangle& triangle : terrainInput) {
      terrainTriangles.emplace_back(
         triangle.id,
         triangle.vertices[0],
         triangle.vertices[1],
         triangle.vertices[2]
      );
   }

   uint32_t colliderSlotCapacity =
      physicsStorage.colliderStorage().slot_capacity();

   broadphaseManager.init(
      &physicsStorage,
      &terrainTriangles
   );

   narrowphaseManager.init(
      &physicsStorage,
      &collisionManifold,
      &debugSpeculativeContacts,
      &contactCache
   );

   collisionManifold.init(&physicsStorage);

   pgsSolver.init(physicsStorage);

   processPendingCommands();
}

//====================================
// Scene cleanup
//====================================
void Engine::clear() {
   commandBuffer.clear(physicsStorage);

   contactCache.clear();
   debugSpeculativeContacts.clear();

   broadphaseManager.clear();
   narrowphaseManager.clear();
   pgsSolver.clear();

   physicsStorage.clear();
   terrainTriangles.clear();
}

//====================================
// Scene-wide command submission
//====================================
void Engine::sleepAllObjects() {
   commandBuffer.recordSleepAllObjects();
}

void Engine::awakenAllObjects() {
   commandBuffer.recordAwakenAllObjects();
}

}
