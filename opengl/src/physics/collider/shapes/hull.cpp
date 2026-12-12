#include "physics/collider/shapes/hull.h"

namespace physics::internal {


void HullGeometry::computeEdges() {

}

const std::vector<glm::vec3>& HullWorldCache::getVertices(
   const HullGeometry& geometry,
   const Pose& pose) const
{
   if (verticesDirty) {
      vertices.resize(geometry.vertices.size());

      for (size_t i = 0; i < geometry.vertices.size(); i++) {
         vertices[i] = (pose.orientation * geometry.vertices[i]) + pose.position;
      }
      verticesDirty = false;
   }

   return vertices;
}

const std::vector<glm::vec3>& HullWorldCache::getNormals(
   const HullGeometry& geometry,
   const Pose& pose) const
{
   if (normalsDirty) {
      normals.resize(geometry.faces.size());

      for (size_t i = 0; i < geometry.faces.size(); i++) {
         normals[i] = (pose.orientation * geometry.faces[i].normal);
      }
      normalsDirty = false;
   }

   return normals;
}

const std::vector<glm::vec3>& HullWorldCache::getEdgeDirs(
   const HullGeometry& geometry,
   const Pose& pose) const
{
   if (edgeDirsDirty) {
      edgeDirs.resize(geometry.edges.size());

      // ensure updated vertices
      getVertices(geometry, pose);

      for (size_t i = 0; i < geometry.edges.size(); i++) {
         const Edge& edge = geometry.edges[i];

         const glm::vec3& vA = vertices[edge.vertexA];
         const glm::vec3& vB = vertices[edge.vertexB];

         edgeDirs[i] = vB - vA;
      }
      edgeDirsDirty = false;
   }

   return edgeDirs;
}

}