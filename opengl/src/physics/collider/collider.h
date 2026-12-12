#pragma once

#include <cstdint>
#include <variant>

#include "aabb.h"
#include "shapes/box.h"
#include "shapes/sphere.h"
#include "shapes/hull.h"
#include "collider_transform_cache.h"
#include "physics/public/handles.h"
#include "physics/public/physics_types.h"

namespace physics::internal {

class PhysicsStorage;

using ColliderShape = std::variant<
   Box,
   Sphere,
   Hull,
   MeshHandle
>;

class Collider {
public:
   int id = -1;
   BodyHandle bodyHandle;

   ShapeType type = ShapeType::BOX;
   ColliderShape shape;

   glm::vec3 localScale{ 1.0f };
   Pose localPose;
   Pose worldPose;

   // #TODO: should NOT be here later because sphere doesnt need it
   ColliderTransformCache transformCache;

   bool enabled = true;
   bool isTrigger = false;

   uint32_t userTag = 0;

   void update(const Pose& bodyPose,PhysicsStorage& storage);
   AABB& getAABB();
   const AABB& getAABB() const;

private:
   AABB aabb; // world AABB

   void updateWorldPose(const Pose& bodyPose);
   void updateShapeAndAABB(PhysicsStorage& storage);

   void updateShape();
   void rebuildAABB();
   void transformLocalAABB(const AABB& localAABB);
};
}