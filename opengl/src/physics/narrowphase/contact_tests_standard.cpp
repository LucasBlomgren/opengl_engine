#pragma once
#include "narrowphase_manager.h"

#include "pch.h"

namespace physics::internal {

//=======================================================
//     Box-Box
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::tryBoxBox(
   ResolvedColliderPair pair)
{
   if (pair.a.collider->id > pair.b.collider->id) {
      pair.swapAB();
   }

   SAT::Result geometry{};
   if (!SAT::boxBox(*pair.a.collider, *pair.b.collider, geometry)) {
      return std::nullopt;
   }

   glm::vec3 centerA = std::get<Box>(pair.a.collider->shape).worldCenter;
   glm::vec3 centerB = std::get<Box>(pair.b.collider->shape).worldCenter;
   SAT::reverseNormal(centerA, centerB, geometry.normal);

   return OverlapHit{ std::move(pair), std::move(geometry) };
}

//=======================================================
//     Box-Sphere
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::tryBoxSphere(
   ResolvedColliderPair pair)
{
   if (pair.a.collider->type != ShapeType::BOX) {
      pair.swapAB();
   }

   SAT::Result geometry{};
   if (!SAT::boxSphere(
      *pair.a.collider,
      *pair.b.collider,
      pair.a.collider->transformCache,
      geometry))
   {
      return std::nullopt;
   }

   return OverlapHit{ std::move(pair), std::move(geometry) };
}

//=======================================================
//     Box-Hull
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::tryBoxHull(
ResolvedColliderPair pair)
{
   if (pair.a.collider->type != ShapeType::BOX) {
      pair.swapAB();
   }

   Box& box = std::get<Box>(pair.a.collider->shape);

   Hull& hull = std::get<Hull>(pair.b.collider->shape);
   HullGeometry& hullGeometry = storage->getHull(hull.geometry);

   SAT::Result SATgeometry{};
   if (!SAT::intersectPolygons(
      box.worldVertices,
      hull.getVertices(hullGeometry, pair.b.collider->worldPose),
      box.worldAxes,
      hull.getNormals(hullGeometry, pair.b.collider->worldPose),
      box.worldAxes,
      hull.getEdgeDirs(hullGeometry, pair.b.collider->worldPose),
      SATgeometry)) 
   {
      return std::nullopt;
   }

   glm::vec3 centerA = std::get<Box>(pair.a.collider->shape).worldCenter;
   glm::vec3 centerB =
      pair.b.collider->worldPose.orientation *
      hullGeometry.localAABB.center() +
      pair.b.collider->worldPose.position;

   SAT::reverseNormal(centerA, centerB, SATgeometry.normal);

   return OverlapHit{ std::move(pair), std::move(SATgeometry) };
}

//=======================================================
//     Box-Mesh
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::tryBoxMesh(
   ResolvedColliderPair pair)
{
   // 1. first mesh BVH midphase



   //// 2. narrow phase
   //std::vector<SAT::Result> results;
   ////results.reserve(hits_from_mesh_midphase);

   //// SAT for each tri
   //for (Tri* tri : candidates) {
   //   SAT::Result result;

   //   // First: only use boxTri as "does this box overlap this triangle at all?"
   //   if (!SAT::intersectPolygons(
   //      box.worldVertices,
   //      tri->vertices,
   //      box.worldAxes,
   //      std::span<const glm::vec3>{&tri->normal, 1},
   //      box.worldAxes,
   //      tri->edgeDirs,
   //      result))
   //   {
   //      continue;
   //   }

   //   results.push_back(result);
   //}

   //if (results.empty()) {
   //   return std::nullopt;
   //}

   //return OverlapHit{ std::move(pair), std::move(results) };

   return std::nullopt;
}

//=======================================================
//     Sphere-Sphere
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::trySphereSphere(
   ResolvedColliderPair pair)
{
   SAT::Result geometry{};
   if (!SAT::sphereSphere(
      *pair.a.collider,
      *pair.b.collider,
      geometry))
   {
      return std::nullopt;
   }

   return OverlapHit{ std::move(pair), std::move(geometry) };
}

//=======================================================
//     Sphere-Hull
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::trySphereHull(
   ResolvedColliderPair pair)
{
   //SAT::Result geometry{};
   //if (!SAT::sphereSphere(
   //   *pair.a.collider,
   //   *pair.b.collider,
   //   geometry))
   //{
   //   return std::nullopt;
   //}

   //return OverlapHit{ std::move(pair), std::move(geometry) };

   return std::nullopt;
}

//=======================================================
//     Sphere-Mesh
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::trySphereMesh(
   ResolvedColliderPair pair)
{
   //SAT::Result geometry{};
   //if (!SAT::sphereSphere(
   //   *pair.a.collider,
   //   *pair.b.collider,
   //   geometry))
   //{
   //   return std::nullopt;
   //}

   //return OverlapHit{ std::move(pair), std::move(geometry) };

   return std::nullopt;
}

//=======================================================
//     Hull-Hull
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::tryHullHull(
   ResolvedColliderPair pair)
{
   Hull& A = std::get<Hull>(pair.a.collider->shape);
   HullGeometry& geometryA = storage->getHull(A.geometry);

   Hull& B = std::get<Hull>(pair.b.collider->shape);
   HullGeometry& geometryB = storage->getHull(B.geometry);

   SAT::Result SATgeometry{};
   if (!SAT::intersectPolygons(
      A.getVertices(geometryA, pair.a.collider->worldPose),
      B.getVertices(geometryB, pair.b.collider->worldPose),
      A.getNormals(geometryA, pair.a.collider->worldPose),
      B.getNormals(geometryB, pair.b.collider->worldPose),
      A.getEdgeDirs(geometryA, pair.a.collider->worldPose),
      B.getEdgeDirs(geometryB, pair.b.collider->worldPose),
      SATgeometry))
   {
      return std::nullopt;
   }

   glm::vec3 centerA =
      pair.a.collider->worldPose.orientation *
      geometryA.localAABB.center() +
      pair.a.collider->worldPose.position;

   glm::vec3 centerB =
      pair.b.collider->worldPose.orientation *
      geometryB.localAABB.center() +
      pair.b.collider->worldPose.position;

   SAT::reverseNormal(centerA, centerB, SATgeometry.normal);

   return OverlapHit{ std::move(pair), std::move(SATgeometry) };
}

//=======================================================
//     Hull-Mesh
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::tryHullMesh(
   ResolvedColliderPair pair)
{
   //SAT::Result geometry{};
   //if (!SAT::sphereSphere(
   //   *pair.a.collider,
   //   *pair.b.collider,
   //   geometry))
   //{
   //   return std::nullopt;
   //}

   //return OverlapHit{ std::move(pair), std::move(geometry) };

   return std::nullopt;
}

//=======================================================
//     Mesh-Mesh
//=======================================================
std::optional<OverlapHit> NarrowphaseManager::tryMeshMesh(
   ResolvedColliderPair pair)
{
   //SAT::Result geometry{};
   //if (!SAT::sphereSphere(
   //   *pair.a.collider,
   //   *pair.b.collider,
   //   geometry))
   //{
   //   return std::nullopt;
   //}

   //return OverlapHit{ std::move(pair), std::move(geometry) };

   return std::nullopt;
}

}
