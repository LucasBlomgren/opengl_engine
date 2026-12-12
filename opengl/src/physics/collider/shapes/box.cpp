#include "pch.h"
#include "box.h"

#include <glm/common.hpp>
#include <glm/gtc/quaternion.hpp>


namespace physics::internal {

Box::Box(const std::vector<glm::vec3>& vertices) {
   init(vertices);
}

Box::Box(const glm::vec3& halfExtents, const glm::vec3& center) {
   setLocalBounds(center, halfExtents);
}

void Box::init(const std::vector<glm::vec3>& vertices) {
   if (vertices.empty()) {
      setLocalBounds(glm::vec3(0.0f), glm::vec3(0.5f));
      return;
   }

   glm::vec3 minimum = vertices.front();
   glm::vec3 maximum = vertices.front();

   for (const glm::vec3& vertex : vertices) {
      minimum = glm::min(minimum, vertex);
      maximum = glm::max(maximum, vertex);
   }

   glm::vec3 center = (minimum + maximum) * 0.5f;
   glm::vec3 halfExtents = (maximum - minimum) * 0.5f;

   setLocalBounds(center, halfExtents);
}

void Box::setLocalBounds(const glm::vec3& center, const glm::vec3& halfExtents) {
   localCenter = center;
   localHalfExtents = glm::abs(halfExtents);
   rebuildLocalVertices();
}

void Box::rebuildLocalVertices() {
   const glm::vec3& center = localCenter;
   const glm::vec3& half = localHalfExtents;

   localVertices[0] = center + glm::vec3(-half.x, -half.y, -half.z);
   localVertices[1] = center + glm::vec3(half.x, -half.y, -half.z);
   localVertices[2] = center + glm::vec3(half.x, half.y, -half.z);
   localVertices[3] = center + glm::vec3(-half.x, half.y, -half.z);
   localVertices[4] = center + glm::vec3(-half.x, -half.y, half.z);
   localVertices[5] = center + glm::vec3(half.x, -half.y, half.z);
   localVertices[6] = center + glm::vec3(half.x, half.y, half.z);
   localVertices[7] = center + glm::vec3(-half.x, half.y, half.z);
}

void Box::update(const Pose& worldPose, const glm::mat3& rotation) {
   worldAxes[0] = rotation * LOCAL_AXES[0];
   worldAxes[1] = rotation * LOCAL_AXES[1];
   worldAxes[2] = rotation * LOCAL_AXES[2];

   worldCenter = worldPose.position + rotation * localCenter;

   for (size_t i = 0; i < localVertices.size(); ++i) {
      worldVertices[i] = worldPose.position + rotation * localVertices[i];
   }
}

AABB Box::computeWorldAABB() const {
   AABB bounds;

   bounds.min = worldVertices[0];
   bounds.max = worldVertices[0];

   for (size_t i = 1; i < worldVertices.size(); ++i) {
      bounds.min = glm::min(bounds.min, worldVertices[i]);
      bounds.max = glm::max(bounds.max, worldVertices[i]);
   }

   return bounds;
}

std::array<glm::vec3, 4> Box::getLocalFace(FaceId face) const {
   const std::array<int, 4>& indices = FACE_INDICES[static_cast<size_t>(face)];

   return {
       localVertices[indices[0]],
       localVertices[indices[1]],
       localVertices[indices[2]],
       localVertices[indices[3]]
   };
}

}
