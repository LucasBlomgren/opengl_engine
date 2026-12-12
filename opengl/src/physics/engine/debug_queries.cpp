#include "pch.h"

#include "physics/public/engine.h"

#include "graphics/debug/draw_line.h"

namespace physics {

using namespace internal;

namespace {
physics::AABB toPublicBounds(const internal::AABB& bounds) {
   physics::AABB result;
   result.min = bounds.min;
   result.max = bounds.max;
   return result;
}

glm::vec3 getColliderCenter(const Collider* collider) {
   if (!collider) {
      return glm::vec3(0.0f);
   }

   if (collider->type == ShapeType::BOX) {
      return std::get<Box>(collider->shape).worldCenter;
   }
   else if (collider->type == ShapeType::SPHERE) {
      return std::get<Sphere>(collider->shape).centerWorld;
   }
   else if (collider->type == ShapeType::HULL) {
      const physics::internal::AABB& aabb = collider->getAABB();
      glm::vec3 center{ 0.0f };
      center.x = glm::abs(aabb.max.x - aabb.min.x);
      center.y = glm::abs(aabb.max.y - aabb.min.x);
      center.z = glm::abs(aabb.max.z - aabb.min.z);
      return center;
   }
}

physics::debug::Bvh copyBvh(const BVHTree& tree) {
   physics::debug::Bvh result;
   result.nodes.reserve(tree.nodes.size());

   for (const BVHTree::Node& node : tree.nodes) {
      if (!node.alive) {
         continue;
      }

      result.nodes.push_back({
          node.isLeaf,
          toPublicBounds(node.isLeaf ? node.tightBox : node.fatBox)
         });
   }

   return result;
}
}

void Engine::renderDebugImmediate() {
   //const glm::vec3 lineStart;
   //const glm::vec3 lineEnd;
   //uint32_t colorIndex;
   //drawLine(lineStart, lineEnd, colorIndex);
}

const std::vector<BodyHandle>&
Engine::getAwakeList() const {
   return broadphaseManager.getAwakeList();
}

physics::debug::Data Engine::getDebugData() const {
   physics::debug::Data debugData;
   debugData.awake = broadphaseManager.getAwakeList().size();
   debugData.asleep = broadphaseManager.getAsleepList().size();
   debugData.staticBodies = broadphaseManager.getStaticList().size();
   debugData.colliders = physicsStorage.colliderStorage().dense().size();
   debugData.terrainTris = terrainTriangles.size();
   debugData.contacts = contactsThisFrame;
   debugData.speculativeContacts = speculativeContactsThisFrame;
   return debugData;
}

std::vector<physics::AABB>
Engine::getDebugSweeps() const {
   const std::vector<internal::AABB>& aabbs = broadphaseManager.getBodySweptAABBs();

   static std::vector<physics::AABB> result;
   result.clear();
   result.reserve(static_cast<int>(aabbs.size()));

   for (const internal::AABB& bounds : broadphaseManager.getBodySweptAABBs()) {
      result.push_back(toPublicBounds(bounds));
   }

   return result;
}

//============================================
//   Contacts
//============================================
std::vector<physics::debug::SpeculativeContact>
Engine::getDebugSpeculativeContacts() const {
   std::vector<physics::debug::SpeculativeContact> result;
   result.reserve(debugSpeculativeContacts.size());

   for (const DebugSpeculativeContact& contact :
      debugSpeculativeContacts) {
      result.push_back({
          contact.bodyA,
          contact.bodyB,
          contact.worldPos
         });
   }

   return result;
}

std::vector<physics::debug::Contact>
Engine::getDebugContacts() const
{
   std::vector<physics::debug::Contact> result;
   result.reserve(contactCache.size());

   for (const auto& [key, contact] : contactCache) {
      (void)key;

      if (!contact.wasUsedThisFrame) {
         continue;
      }

      physics::debug::Contact debugContact;
      debugContact.normal = contact.normal;

      // Compute the representative point and contact points
      for (size_t index = 0; index < contact.points.size(); ++index) {
         const ContactPoint& point = contact.points[index];

         if (!point.wasUsedThisFrame) {
            continue;
         }

         // Add the contact point to the debug contact
         debugContact.points[debugContact.pointCount] = {
             point.worldPos,
             point.wasWarmStarted
         };

         // Update the representative point by averaging the contact points
         debugContact.representativePoint += point.worldPos;
         ++debugContact.pointCount;
      }

      // If there are no contact points, use the average of the 
      // contact points as the representative point
      if (debugContact.pointCount > 0) {
         debugContact.representativePoint /=
            static_cast<float>(debugContact.pointCount);
      }
      // If there are contact points, use the center of one 
      // of the colliders as the representative point
      else if (contact.runtimeData.colliderA) {
         debugContact.representativePoint =
            getColliderCenter(contact.runtimeData.colliderA);
      }
      else {
         debugContact.representativePoint =
            getColliderCenter(contact.runtimeData.colliderB);
      }

      result.push_back(debugContact);
   }

   return result;
}

//============================================
//   BVH
//============================================
void Engine::updateBVHRenderData(
   const physics::debug::BvhType& type,
   bool update) {
   broadphaseManager.updateBVHRenderData(type, update);
}

physics::debug::Bvh Engine::getDebugBvh(
   physics::debug::BvhType type) const
{
   switch (type) {
   case physics::debug::BvhType::Awake:
      return copyBvh(broadphaseManager.getAwakeBVH());
   case physics::debug::BvhType::Asleep:
      return copyBvh(broadphaseManager.getAsleepBVH());
   case physics::debug::BvhType::Static:
      return copyBvh(broadphaseManager.getStaticBVH());
   }

   return {};
}

physics::debug::Bvh
Engine::getTerrainDebugBvh() const
{
   physics::debug::Bvh result;
   const TerrainBVH& tree = broadphaseManager.getTerrainBVH();
   result.nodes.reserve(tree.nodes.size());

   for (const TerrainBVH::Node& node : tree.nodes) {
      if (!node.alive || !node.isLeaf) {
         continue;
      }

      result.nodes.push_back({
          true,
          toPublicBounds(node.fatBox)
         });
   }

   return result;
}

}
