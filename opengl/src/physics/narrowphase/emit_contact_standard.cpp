#include "pch.h"

#include "narrowphase_manager.h"

namespace physics::internal {

//=======================================================
//     Emit rigid contact and wake up bodies if needed
//=======================================================
void NarrowphaseManager::emitRigidContact(
   ContactBatch& batch,
   OverlapHit& hit)
{
   ColliderEndpointRef& a = hit.pair.a;
   ColliderEndpointRef& b = hit.pair.b;

   // Primitive shapes only
   if (SAT::Result* geometry = std::get_if<SAT::Result>(&hit.geometry)) 
   {
      tryExportExternalContact(hit.pair, *geometry);

      if (a.body->type == BodyType::Kinematic &&
         b.body->type == BodyType::Kinematic) {
         return;
      }

      ContactRuntime runtimeData = makeRuntimeData(
         a.body,
         b.body,
         a.collider,
         b.collider
      );

      Contact contact(
         a.bodyHandle,
         b.bodyHandle,
         runtimeData,
         geometry->normal
      );

      Contact* contactPtr = createManifold(contact, hit);
      batch.contacts.push_back(contactPtr);
   }
   // Mesh shapes involved
   else if (std::vector<SAT::Result>* geometry = 
      std::get_if<std::vector<SAT::Result>>(&hit.geometry)) 
   {
      SAT::findBestTriangles(*geometry);

      glm::vec3 avgNormal = getAvgNormal(*geometry);
      // temporary fallback for degenerate cases where all SAT normals cancel 
      // each other out, resulting in zero avg normal.
      if (glm::length2(avgNormal) < 1e-8f) {
         avgNormal = SAT_resultsList[0].normal;
      }
   }
}

//=======================================================
//     Create contact manifold
//=======================================================
Contact* NarrowphaseManager::createManifold(
   Contact& contact,
   OverlapHit& hit)
{
   // Primitive shapes only
   if (SAT::Result* geometry = 
      std::get_if<SAT::Result>(&hit.geometry)) 
   {
      switch (hit.pair.shapePair) {
      case ShapePairKind::BoxBox:
         return collisionManifold->boxBox(
            contact, *contactCache, *geometry);

      case ShapePairKind::BoxSphere:
         return collisionManifold->boxSphere(
            contact, *contactCache, *geometry);

      case ShapePairKind::BoxHull:
         return collisionManifold->boxHull(
            contact, *contactCache, *geometry);

      case ShapePairKind::SphereSphere:
         return collisionManifold->sphereSphere(
            contact, *contactCache, *geometry);

      //case ShapePairKind::SphereHull:
         //return collisionManifold->sphereHull(
         //   contact, *contactCache, *geometry);

      case ShapePairKind::HullHull:
         return collisionManifold->hullHull(
            contact, *contactCache, *geometry);
      }

   }
   // Mesh shapes involved
   else if (std::vector<SAT::Result>* geometry = 
      std::get_if<std::vector<SAT::Result>>(&hit.geometry)) 
   {
      //switch (hit.pair.shapePair) {
      //case ShapePairKind::BoxMesh:
         //return collisionManifold->boxMesh(
         //   contact, *contactCache, *geometry);

      //case ShapePairKind::SphereMesh:
         //return collisionManifold->sphereMesh (
         //   contact, *contactCache, *geometry);

      //case ShapePairKind::HullMesh:
         //return collisionManifold->hullMesh (
         //   contact, *contactCache, *geometry);

      //case ShapePairKind::MeshMesh:
         //return collisionManifold->meshMesh(
         //   contact, *contactCache, *geometry);
      //}
   }

   return nullptr;
}

//=======================================================
//     Export external motion contacts for character controllers
//=======================================================
bool NarrowphaseManager::tryExportExternalContact(
   const ResolvedColliderPair& pair,
   const SAT::Result& sat)
{
   if (sat.hitType == SAT::HitType::Speculative) {
      return false;
   }

   if (!pair.a.body->reportContacts &&
      !pair.b.body->reportContacts) {
      return false;
   }

   externalContacts.emplace_back(
      pair.a.collider->bodyHandle,
      pair.b.collider->bodyHandle,
      sat.normal,
      sat.depth
   );

   return true;
}


}