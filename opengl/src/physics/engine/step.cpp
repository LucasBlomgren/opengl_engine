#include "pch.h"

#include <algorithm>
#include "physics/public/engine.h"
#include "engine/engine_state.h"

namespace physics {

using namespace internal;

//==============================
// Initialization
//==============================
void Engine::init(FrameTimers* frameTimers) {
   this->frameTimers = frameTimers;
   commandBuffer.reserve(1024, 4096, 4096);
}

//==============================
// Solver configuration
//==============================
int Engine::getPgsIterations() const {
   return pgsIterations;
}

void Engine::setPgsIterations(
   int iterations) {
   pgsIterations = (std::max)(1, iterations);
}

//==============================
// Simulation
//==============================
void Engine::step(float dt, EngineState& engine) {
   if (engine.isPaused() && !engine.getAdvanceStep()) {
      return;
   }

   double physicsStart = FrameTimers::now();
   const std::vector<BodyHandle>& awake = broadphaseManager.getAwakeList();

   // Step initialization
   double start = FrameTimers::now();
   beginPhysicsStep(dt);
   frameTimers->submitElapsed("Physics/Pre step", start);

   // Force and velocity integration
   start = FrameTimers::now();
   integrateForcesAndVelocities(awake, dt);
   frameTimers->submitElapsed("Physics/Velocity integration", start);

   // Broadphase
   start = FrameTimers::now();
   pairBatch.clear();
   broadphaseManager.buildPairs(pairBatch);
   broadphaseManager.buildSpeculativePairs(dt, pairBatch);
   frameTimers->submitElapsed("Physics/Broadphase", start);

   // Narrowphase
   start = FrameTimers::now();
   contactBatch.clear();
   contactBatch.contacts.reserve(
      pairBatch.dynamicPairs.size() +
      pairBatch.terrainPairs.size()
   );
   contactBatch.speculativeContacts.reserve(
      pairBatch.dynamicPairs.size() +
      pairBatch.terrainPairs.size()
   );
   narrowphaseManager.narrowPhase(
      pairBatch,
      contactBatch,
      broadphaseManager.getSweepFrame(),
      dt
   );
   contactsThisFrame += static_cast<uint32_t>(contactBatch.contacts.size());
   speculativeContactsThisFrame += static_cast<uint32_t>(contactBatch.speculativeContacts.size());
   frameTimers->submitElapsed("Physics/Narrowphase", start);

   // Contact sort & sleep processing 
   start = FrameTimers::now();
   contactBatch.sortByMinY();
   sleepManager.processContactWakeUps(contactBatch);
   frameTimers->submitElapsed("Physics/Contact processing", start);

   // Solver
   start = FrameTimers::now();
   pgsSolver.solve(contactBatch, pgsIterations, dt);
   frameTimers->submitElapsed("Physics/Collision resolution", start);

   // Position integration
   start = FrameTimers::now();
   integratePositionsAndColliders(awake, dt);
   frameTimers->submitElapsed("Physics/Position integration", start);

   // BVH update
   start = FrameTimers::now();
   broadphaseManager.updateBVHs();
   frameTimers->submitElapsed("Physics/BVH update", start);

   // Step finalization
   start = FrameTimers::now();
   endPhysicsStep(dt);
   frameTimers->submitElapsed("Physics/Post step", start);

   frameTimers->submitElapsed("Physics", physicsStart);
}

//==============================
// Step initialization
//==============================
void Engine::processPendingCommands() {
   internal::cmd::Buffer::Batch batch = commandBuffer.take();

   if (batch.empty()) {
      return;
   }

   commandProcessor.process(batch, dt);
}

void Engine::beginPhysicsStep(float outerDt) {
   dt = outerDt;
   processPendingCommands();

   uint32_t bodySlotCapacity =
      physicsStorage.bodyStorage().slot_capacity();

   debugSpeculativeContacts.clear();

   contactsThisFrame = 0;
   speculativeContactsThisFrame = 0;

   for (auto& [key, contact] : contactCache) {
      contact.wasUsedThisFrame = false;

      for (size_t i = 0; i < contact.points.size(); ++i) {
         ContactPoint& contactPoint = contact.points[i];
         contactPoint.wasUsedThisFrame = false;
         contactPoint.wasWarmStarted = false;
      }
   }

}

//==============================
// Step finalization
//==============================
void Engine::endPhysicsStep(float outerDt) {
   sleepManager.applySleepDamping(broadphaseManager.getAwakeList(), dt);
   sleepManager.processSleepCandidates(broadphaseManager.getAwakeList(), dt);
   updateContactCache();
}

}
