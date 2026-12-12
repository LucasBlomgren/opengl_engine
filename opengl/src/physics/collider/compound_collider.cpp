#include "pch.h"
#include "physics/collider/compound_collider.h"

namespace physics::internal {

void Compound::resetAABB() {
   hasBounds = false;
   aabb = AABB{};
}

void Compound::includeAABB(const AABB& bounds) {
   if (!hasBounds) {
      aabb = bounds;
      hasBounds = true;
   }
   else {
      aabb.min = glm::min(aabb.min, bounds.min);
      aabb.max = glm::max(aabb.max, bounds.max);
   }
}

}