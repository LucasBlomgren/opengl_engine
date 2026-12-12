#pragma once

#include "physics/collider/geometry/mesh_geometry.h"
#include "physics/collider/aabb.h"
#include "physics/public/handles.h"

#include <cstdint>
#include <vector>
#include <glm/vec3.hpp>

namespace physics::internal {

struct Edge {
   uint16_t vertexA;
   uint16_t vertexB;
   uint16_t faceA;
   uint16_t faceB;
};

struct HullGeometry : MeshGeometry {
   std::vector<Edge> edges;
   AABB localAABB;

   HullGeometry(
      const GeometrySpace space,
      const std::vector<glm::vec3>& vertices,
      const std::vector<MeshFace>& faces,
      const std::vector<uint32_t>& faceIndices)
      : MeshGeometry(space, vertices, faces, faceIndices)
   {
      MeshGeometry::deduplicateVertices();
      MeshGeometry::computeFaceNormals();
      computeEdges();
      localAABB = MeshGeometry::computeAABB();
   }

   void computeEdges();
};

class HullWorldCache {
private:
   mutable std::vector<glm::vec3> vertices;
   mutable std::vector<glm::vec3> normals;
   mutable std::vector<glm::vec3> edgeDirs;

   mutable bool verticesDirty = true;
   mutable bool normalsDirty = true;
   mutable bool edgeDirsDirty = true;

public:
   void markDirty() {
      verticesDirty = true;
      normalsDirty = true;
      edgeDirsDirty = true;
   }

   const std::vector<glm::vec3>& getVertices(
      const HullGeometry& geometry,
      const Pose& pose) const;

   const std::vector<glm::vec3>& getNormals(
      const HullGeometry& geometry,
      const Pose& pose) const;

   const std::vector<glm::vec3>& getEdgeDirs(
      const HullGeometry& geometry,
      const Pose& pose) const;

};

struct Hull {
   HullGeometryHandle geometry;
   HullWorldCache worldCache;

   Hull(const HullGeometryHandle handle) 
      : geometry(handle) 
   {}

   const std::vector<glm::vec3>& getVertices(
      const HullGeometry& geo,
      const Pose& pose) const 
   {
      return worldCache.getVertices(geo, pose);
   }

   const std::vector<glm::vec3>& getNormals(
      const HullGeometry& geo,
      const Pose& pose) const 
   {
      return worldCache.getNormals(geo, pose);
   }

   const std::vector<glm::vec3>& getEdgeDirs(
      const HullGeometry& geo,
      const Pose& pose) const 
   {
      return worldCache.getEdgeDirs(geo, pose);
   }
};

}