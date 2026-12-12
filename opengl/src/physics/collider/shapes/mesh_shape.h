#pragma once

#include "physics/collider/geometry/mesh_geometry.h"
#include "physics/collider/aabb.h"
#include "physics/bvh/bvh_mesh.h"

#include <cstdint>
#include <vector>
#include <glm/vec3.hpp>

namespace physics::internal {

struct MeshShape : MeshGeometry {
   AABB rootAABB;
   MeshBVH bvh;

   MeshShape(
      const GeometrySpace space,
      const std::vector<glm::vec3>& vertices,
      const std::vector<MeshFace>& faces,
      const std::vector<uint32_t>& faceIndices)
      : MeshGeometry(space, vertices, faces, faceIndices)
   {
      deduplicateVertices();
      computeFaceNormals();
      rootAABB = initBVH();
   }

   AABB initBVH();

   AABB& getAABB() {
      return rootAABB;
   }
};

}