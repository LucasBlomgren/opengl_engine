#include "pch.h"
#include "collider.h"

#include "physics/storage/physics_storage.h"

#include "shapes/hull.h"
#include "shapes/mesh_shape.h"

namespace physics::internal {


AABB& Collider::getAABB() {
   return aabb;
}

const AABB& Collider::getAABB() const {
   return aabb;
}

void Collider::update(
   const Pose& bodyPose,
   PhysicsStorage& storage)
{
   updateWorldPose(bodyPose);
   updateShapeAndAABB(storage);
}

void Collider::updateShapeAndAABB(PhysicsStorage& storage) {
   std::visit([&](auto& s) {
      using T = std::decay_t<decltype(s)>;

      if constexpr (std::is_same_v<T, Box>) {
         s.update(worldPose, transformCache.getRotationMatrix(worldPose));
         aabb = s.computeWorldAABB();
      }
      else if constexpr (std::is_same_v<T, Sphere>) {
         s.update(worldPose);
         aabb = s.computeWorldAABB();
      }
      else if constexpr (std::is_same_v<T, Hull>) {
         const HullGeometry& geometry = storage.getHull(s.geometry);

         s.worldCache.markDirty();
         transformLocalAABB(geometry.localAABB);
      }
      else if constexpr (std::is_same_v<T, MeshHandle>) {
         const MeshShape& mesh = storage.getMesh(s);

         if (mesh.space == GeometrySpace::Local) {
            transformLocalAABB(mesh.rootAABB);
         }
         else {
            aabb = mesh.rootAABB;
         }
      }
      }, shape);
}

void Collider::updateWorldPose(const Pose& bodyPose) {
   glm::mat3 bodyRotation = glm::mat3_cast(bodyPose.orientation);

   worldPose.position = bodyPose.position + bodyRotation * localPose.position;
   worldPose.orientation = glm::normalize(bodyPose.orientation * localPose.orientation);

   transformCache.markDirty();
}

void Collider::transformLocalAABB(const AABB& localAABB) {
   const glm::mat3 R = glm::mat3_cast(worldPose.orientation);

   const glm::vec3 center =
      worldPose.position + R * localAABB.center();

   const glm::vec3 half = localAABB.halfExtents();

   const glm::vec3 extents =
      glm::abs(R[0]) * half.x +
      glm::abs(R[1]) * half.y +
      glm::abs(R[2]) * half.z;

   aabb.min = center - extents;
   aabb.max = center + extents;
}

}
