#include "pch.h"
#include "collision_manifold.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace physics::internal {

namespace {
glm::vec3 worldToBodyLocalPoint(
   const RigidBody& body,
   const glm::vec3& worldPoint)
{
   return glm::conjugate(glm::normalize(body.pose.orientation)) *
      (worldPoint - body.pose.position);
}

glm::vec3 bodyLocalToWorldPoint(
   const RigidBody& body,
   const glm::vec3& localPoint)
{
   return body.pose.position +
      glm::normalize(body.pose.orientation) * localPoint;
}

RigidBody* getReferenceBody(Contact& contact) {
   if (contact.objBisReference &&
      contact.partnerTypeB == ContactPartnerType::RigidBody)
   {
      return contact.runtimeData.bodyB;
   }

   return contact.runtimeData.bodyA;
}
}

// #TODO: Manifold: implementera recycled contacts för att genom heuristik 
// kunna återanvända gamla contacts 
// istället för att skapa nya varje frame, för att förbättra 
// solver stabilitet och prestanda.
// Recycling kan ske redan innan SAT, genom att jämföra 
// transforms och collider IDs
// Se Box3D.

// 1. key = generateKey(a, b), slå upp i cachen.
// 
// 2. Finns den + relativeTransformValid + recycling på : 
// beräkna rörelse - bounden(vinkeländring + translation + 
// rotationsbåge·maxExtent) 
//    mot en tolerans.Ingen normal - jämförelse.
// 
// 3. Under toleransen : rotera cachade ankare med delta - rotation, 
// räkna ny separation per punkt via baseSeparation + dot(dp, normal), 
//    behåll impulserna(warm start), kör solverns 
// active - check som vanligt.Hoppa över SAT + face - select + clipping + 
// reduction + integrateContact - matchningen.
// 
// 4. Över toleransen(eller ingen cache) : full väg — SAT, 
// contact generation — och cacha(qA, qB, relativ pose, 
// baseSeparation per punkt) för nästa frame.


//=============================================
// Box-Box collision
//=============================================
Contact* CollisionManifold::boxBox(
   Contact& contact,
   std::unordered_map<size_t, Contact>& cache,
   SAT::Result& satResult)
{
   ContactRuntime& rt = contact.runtimeData;
   Collider* colliderA = rt.colliderA;
   Collider* colliderB = rt.colliderB;

   const float linearSlop = 0.001f;
   const float k_tol = 0.1f * linearSlop;

   contact.points.clear();
   contact.objBisReference =
      (satResult.separationB > satResult.separationA + k_tol);

   if (contact.objBisReference) {
      selectOOBBCollisionRefFaceAndNormal(
         colliderB,
         colliderB->worldPose,
         colliderB->transformCache,
         -satResult.normal,
         contact.referenceFace,
         contact.referenceFaceNormal
      );

      selectOOBBCollisionIncidentFace(
         colliderA,
         colliderA->worldPose,
         colliderA->transformCache,
         satResult.normal,
         contact.incidentFace
      );
   }
   else {
      selectOOBBCollisionRefFaceAndNormal(
         colliderA,
         colliderA->worldPose,
         colliderA->transformCache,
         satResult.normal,
         contact.referenceFace,
         contact.referenceFaceNormal
      );

      selectOOBBCollisionIncidentFace(
         colliderB,
         colliderB->worldPose,
         colliderB->transformCache,
         -satResult.normal,
         contact.incidentFace
      );
   }

   clipPoints(
      contact.referenceFace,
      contact.incidentFace,
      static_cast<int>(contact.incidentFace.size()),
      contact.referenceFaceNormal
   );

   RigidBody* referenceBody = getReferenceBody(contact);

   std::vector<ContactPoint> candidates;
   candidates.reserve(clippedPoints.size());

   for (const glm::vec3& point : clippedPoints) {
      ContactPoint cp{};
      cp.worldPos = point;
      cp.depth = computePenetrationDepth(
         point, contact.referenceFace, contact.referenceFaceNormal
      );
      cp.localPos = worldToBodyLocalPoint(*referenceBody, cp.worldPos);
      candidates.push_back(cp);
   }

   contact.normal = satResult.normal;

   if (candidates.size() <= MaxContactPoints) {
      contact.points.insert(
         contact.points.end(), candidates.begin(), candidates.end()
      );
   }
   else {
      // TODO: Prefer stable contact points across frames when possible.
      contactPointReduction(contact, candidates);
   }

   contact.hashKey = generateKey(colliderA->id, colliderB->id);
   return integrateContact(cache, contact);
}

//==================================================
// Box-Sphere collision
//==================================================
Contact* CollisionManifold::boxSphere(
   Contact& contact,
   std::unordered_map<size_t, Contact>& cache,
   SAT::Result& satResult)
{
   contact.points.clear();
   contact.normal = satResult.normal;

   RigidBody* referenceBody = getReferenceBody(contact);

   ContactPoint cp{};
   cp.worldPos = satResult.point;
   cp.depth = satResult.depth;
   cp.localPos = worldToBodyLocalPoint(*referenceBody, cp.worldPos);

   contact.points.push_back(cp);

   contact.hashKey = generateKey(
      contact.runtimeData.colliderA->id,
      contact.runtimeData.colliderB->id
   );

   return integrateContact(cache, contact);
}

//==================================================
// Box-Hull collision
//==================================================
Contact* CollisionManifold::boxHull(
   Contact& contact,
   std::unordered_map<size_t, Contact>& cache,
   SAT::Result& satResult)
{
   contact.points.clear();
   contact.normal = satResult.normal;
   contact.objBisReference = false;

   // Box always A, Hull always B
   ContactRuntime& rt = contact.runtimeData;
   Collider* colliderA = rt.colliderA;
   Collider* colliderB = rt.colliderB;

   // Box is reference face
   selectOOBBCollisionRefFaceAndNormal(
      colliderA,
      colliderA->worldPose,
      colliderA->transformCache,
      satResult.normal,
      contact.referenceFace,
      contact.referenceFaceNormal
   );

   // Hull is incident face
   Hull& hull = std::get<Hull>(colliderB->shape);
   glm::vec3 outNormal{ 0.0f };
   selectFace(
      -contact.normal,
      colliderB->transformCache,
      colliderB->worldPose,
      storage->getHull(hull.geometry),
      contact.incidentFace,
      outNormal // not used
   );

   clipPoints(
      contact.referenceFace,
      contact.incidentFace,
      static_cast<int>(contact.incidentFace.size()),
      contact.referenceFaceNormal
   );

   RigidBody* referenceBody = rt.bodyA;

   std::vector<ContactPoint> candidates;
   candidates.reserve(clippedPoints.size());

   for (const glm::vec3& point : clippedPoints) {
      ContactPoint cp{};
      cp.worldPos = point;
      cp.depth = computePenetrationDepth(
         point, contact.referenceFace, contact.referenceFaceNormal
      );
      cp.localPos = worldToBodyLocalPoint(*referenceBody, cp.worldPos);
      candidates.push_back(cp);
   }

   contact.normal = satResult.normal;

   if (candidates.size() <= MaxContactPoints) {
      contact.points.insert(
         contact.points.end(), candidates.begin(), candidates.end()
      );
   }
   else {
      // TODO: Prefer stable contact points across frames when possible.
      contactPointReduction(contact, candidates);
   }

   contact.hashKey = generateKey(colliderA->id, colliderB->id);
   return integrateContact(cache, contact);
}

//===================================================
// Box-Mesh collision
//===================================================
Contact* CollisionManifold::boxMesh(
   Contact& contact,
   std::unordered_map<size_t, Contact>& cache,
   std::vector<SAT::Result>& allResults)
{
   if (allResults.empty())
      return nullptr;

   ContactRuntime& rt = contact.runtimeData;
   Collider* colliderA = rt.colliderA;

   contact.points.clear();
   meshCandidates.clear();
   meshCandidates.reserve(MaxMeshContactCandidates);
   contact.normal = allResults.front().normal;

   for (size_t resultIndex = 0; resultIndex < allResults.size(); ++resultIndex) {
      const SAT::Result& satResult = allResults[resultIndex];

      selectOOBBCollisionRefFaceAndNormal(
         colliderA,
         colliderA->worldPose,
         colliderA->transformCache,
         satResult.normal,
         contact.referenceFace,
         contact.referenceFaceNormal
      );

      contact.incidentFace = {
         satResult.tri_ptr->vertices[0],
         satResult.tri_ptr->vertices[1],
         satResult.tri_ptr->vertices[2]
      };

      clipPoints(
         contact.referenceFace,
         contact.incidentFace,
         static_cast<int>(contact.incidentFace.size()),
         contact.referenceFaceNormal
      );

      for (const glm::vec3& point : clippedPoints) {
         if (meshCandidates.size() >= MaxMeshContactCandidates)
            break;

         MeshContactCandidate candidate{};
         candidate.worldPos = point;
         candidate.depth = computePenetrationDepth(
            point, contact.referenceFace, contact.referenceFaceNormal
         );
         candidate.sourceIndex = static_cast<int>(resultIndex);
         meshCandidates.push_back(candidate);
      }

      if (meshCandidates.size() >= MaxMeshContactCandidates)
         break;
   }

   if (meshCandidates.empty())
      return nullptr;

   pickFourFurthestPoints();

   RigidBody* referenceBody = contact.runtimeData.bodyA;
   for (const MeshContactCandidate& candidate : furthestCandidates) {
      ContactPoint cp{};
      cp.worldPos = candidate.worldPos;
      cp.depth = candidate.depth;
      cp.localPos = worldToBodyLocalPoint(*referenceBody, cp.worldPos);
      contact.points.push_back(cp);
   }

   contact.hashKey = generateKey(colliderA->id, allResults.front().tri_ptr->id);
   return integrateContact(cache, contact);
}

//===================================================
// Sphere-Sphere collision
//===================================================
Contact* CollisionManifold::sphereSphere(
   Contact& contact,
   std::unordered_map<size_t, Contact>& cache,
   SAT::Result& satResult)
{
   ContactRuntime& rt = contact.runtimeData;
   Collider* colliderA = rt.colliderA;
   Collider* colliderB = rt.colliderB;

   contact.points.clear();
   contact.normal = satResult.normal;

   RigidBody* referenceBody = getReferenceBody(contact);

   ContactPoint cp{};
   cp.worldPos = satResult.point;
   cp.depth = satResult.depth;
   cp.localPos = worldToBodyLocalPoint(*referenceBody, cp.worldPos);

   cp.speculative = (satResult.hitType == SAT::HitType::Speculative);
   cp.separation = satResult.separation;
   cp.toi = satResult.toi;
   contact.points.push_back(cp);

   contact.hashKey = generateKey(colliderA->id, colliderB->id);
   return integrateContact(cache, contact);
}

//===================================================
// Sphere-Mesh collision
//===================================================
Contact* CollisionManifold::sphereMesh(
   Contact& contact,
   std::unordered_map<size_t, Contact>& cache,
   std::vector<SAT::Result>& allResults)
{
   if (allResults.empty())
      return nullptr;

   ContactRuntime& rt = contact.runtimeData;
   Collider* colliderA = rt.colliderA;

   contact.points.clear();
   meshCandidates.clear();
   meshCandidates.reserve(MaxMeshContactCandidates);
   contact.normal = allResults.front().normal;

   for (size_t i = 0; i < allResults.size(); ++i) {
      if (meshCandidates.size() >= MaxMeshContactCandidates)
         break;

      MeshContactCandidate candidate{};
      candidate.worldPos = allResults[i].point;
      candidate.depth = allResults[i].depth;
      candidate.sourceIndex = static_cast<int>(i);
      meshCandidates.push_back(candidate);
   }

   if (meshCandidates.empty())
      return nullptr;

   pickFourFurthestPoints();

   RigidBody* referenceBody = contact.runtimeData.bodyA;
   for (const MeshContactCandidate& candidate : furthestCandidates) {
      ContactPoint cp{};
      cp.worldPos = candidate.worldPos;
      cp.depth = candidate.depth;
      cp.localPos = worldToBodyLocalPoint(*referenceBody, cp.worldPos);
      contact.points.push_back(cp);
   }

   contact.hashKey = generateKey(colliderA->id, allResults.front().tri_ptr->id);
   return integrateContact(cache, contact);
}

//==================================================
// Box-Hull collision
//==================================================
Contact* CollisionManifold::hullHull(
   Contact& contact,
   std::unordered_map<size_t, Contact>& cache,
   SAT::Result& satResult)
{
   contact.points.clear();
   contact.normal = satResult.normal;
   contact.objBisReference = false;

   ContactRuntime& rt = contact.runtimeData;
   Collider* colliderA = rt.colliderA;
   Collider* colliderB = rt.colliderB;

   // reference face
   Hull& A = std::get<Hull>(colliderA->shape);
   selectFace(
      contact.normal,
      colliderA->transformCache,
      colliderA->worldPose,
      storage->getHull(A.geometry),
      contact.referenceFace,
      contact.referenceFaceNormal
   );

   // incident face
   Hull& B = std::get<Hull>(colliderB->shape);
   glm::vec3 outNormal{ 0.0f };
   selectFace(
      -contact.normal,
      colliderB->transformCache,
      colliderB->worldPose,
      storage->getHull(B.geometry),
      contact.incidentFace,
      outNormal // not used
   );

   clipPoints(
      contact.referenceFace,
      contact.incidentFace,
      static_cast<int>(contact.incidentFace.size()),
      contact.referenceFaceNormal
   );

   RigidBody* referenceBody = rt.bodyA;

   std::vector<ContactPoint> candidates;
   candidates.reserve(clippedPoints.size());

   for (const glm::vec3& point : clippedPoints) {
      ContactPoint cp{};
      cp.worldPos = point;
      cp.depth = computePenetrationDepth(
         point, contact.referenceFace, contact.referenceFaceNormal
      );
      cp.localPos = worldToBodyLocalPoint(*referenceBody, cp.worldPos);
      candidates.push_back(cp);
   }

   contact.normal = satResult.normal;

   if (candidates.size() <= MaxContactPoints) {
      contact.points.insert(
         contact.points.end(), candidates.begin(), candidates.end()
      );
   }
   else {
      // TODO: Prefer stable contact points across frames when possible.
      contactPointReduction(contact, candidates);
   }

   contact.hashKey = generateKey(colliderA->id, colliderB->id);
   return integrateContact(cache, contact);
}

//===================================================
// Helper function for contact generation
//===================================================
void CollisionManifold::pickFourFurthestPoints()
{
   furthestCandidates.clear();
   selectedCandidateIndices.clear();

   if (meshCandidates.empty())
      return;

   if (meshCandidates.size() <= MaxContactPoints) {
      furthestCandidates = meshCandidates;
      return;
   }

   // Start deterministically with the first candidate.
   selectedCandidateIndices.push_back(0);

   for (uint32_t i = 1; i < MaxContactPoints; ++i)
      addFurthestPoint();

   for (int idx : selectedCandidateIndices)
      furthestCandidates.push_back(meshCandidates[idx]);
}

void CollisionManifold::addFurthestPoint()
{
   int bestIdx = -1;
   float bestDist = std::numeric_limits<float>::lowest();

   for (uint32_t i = 0; i < meshCandidates.size(); ++i) {
      bool alreadyAdded = false;

      for (int selectedIdx : selectedCandidateIndices) {
         if (static_cast<int>(i) == selectedIdx) {
            alreadyAdded = true;
            break;
         }
      }

      if (alreadyAdded)
         continue;

      float shortestDist = std::numeric_limits<float>::max();

      for (int selectedIdx : selectedCandidateIndices) {
         glm::vec3 diff =
            meshCandidates[i].worldPos -
            meshCandidates[selectedIdx].worldPos;

         float dist2 = glm::dot(diff, diff);
         shortestDist = std::min(shortestDist, dist2);
      }

      if (shortestDist > bestDist) {
         bestDist = shortestDist;
         bestIdx = static_cast<int>(i);
      }
   }

   if (bestIdx >= 0) {
      selectedCandidateIndices.push_back(bestIdx);
   }
}

//============================================================================
//  Select Face for MeshGeometry (Hull/Mesh)
//============================================================================
void CollisionManifold::selectFace(
   const glm::vec3& normal,
   ColliderTransformCache& transformCache,
   const Pose& pose,
   MeshGeometry& geometry,
   std::vector<glm::vec3>& outFace,
   glm::vec3& outNormal) 
{
   // Select the most aligned box face in local space.
   const glm::vec3 rotatedNormal = glm::vec3(
      transformCache.getInvModelMatrix(pose) * glm::vec4(normal, 0.0f)
   );

   float mostAligned = -FLT_MAX;
   uint32_t chosenFaceIdx = 0;
   for (size_t i = 0; i < geometry.faces.size(); i++) {
      glm::vec3& faceNormal = geometry.faces[i].normal;
      
      float amountAligned = glm::dot(rotatedNormal, faceNormal);
      if (amountAligned > mostAligned) {
         mostAligned = amountAligned;
         chosenFaceIdx = i;
      }
   }

   const MeshFace& face = geometry.faces[chosenFaceIdx];

   // Rotate selected face normal to world space.
   outNormal = pose.orientation * face.normal;

   // Transform selected face vertices to world space.
   outFace.clear();
   outFace.reserve(face.count);

   for (size_t i = 0; i < face.count; i++) {
      uint32_t vertexIdx = geometry.faceIndices[face.start + i];

      const glm::vec3& localVertex = geometry.vertices[vertexIdx];

      outFace.push_back(
         pose.orientation * localVertex + pose.position
      );
   }
}

//============================================================================
//  Select Box Reference face & normal for clipping based on contact normal
//============================================================================
void CollisionManifold::selectOOBBCollisionRefFaceAndNormal(
   const Collider* collider,
   const Pose& pose,
   ColliderTransformCache& transformCache,
   const glm::vec3& normal,
   std::vector<glm::vec3>& outFace,
   glm::vec3& outNormal)
{
   const Box& box = std::get<Box>(collider->shape);

   // Select the most aligned box face in local space.
   const glm::vec3 rotated = glm::vec3(
      transformCache.getInvModelMatrix(pose) * glm::vec4(normal, 0.0f)
   );
   const glm::vec3 absN = glm::abs(rotated);

   FaceId faceId;
   if (absN.x >= absN.y && absN.x >= absN.z) {
      faceId = (rotated.x > 0) ? FaceId::MaxX : FaceId::MinX;
   }
   else if (absN.y >= absN.x && absN.y >= absN.z) {
      faceId = (rotated.y > 0) ? FaceId::MaxY : FaceId::MinY;
   }
   else {
      faceId = (rotated.z > 0) ? FaceId::MaxZ : FaceId::MinZ;
   }

   // getLocalFace() may return an array internally, but all our storage is vector.
   const auto localFace = box.getLocalFace(faceId);
   const glm::mat4 model = transformCache.getModelMatrix(pose);
   const glm::mat3 M3(model);
   const glm::vec3 T3(model[3]);

   outFace.clear();
   outFace.reserve(localFace.size());
   for (const glm::vec3& v : localFace)
      outFace.push_back(M3 * v + T3);

   const glm::vec3 e0 = outFace[1] - outFace[0];
   const glm::vec3 e1 = outFace[2] - outFace[0];
   outNormal = glm::normalize(glm::cross(e0, e1));
}

//=================================================================
// Select Box Incident face for clipping based on contact normal
//=================================================================
void CollisionManifold::selectOOBBCollisionIncidentFace(
   const Collider* collider,
   const Pose& pose,
   ColliderTransformCache& transformCache,
   const glm::vec3& normal,
   std::vector<glm::vec3>& outFace)
{
   const Box& box = std::get<Box>(collider->shape);

   const glm::vec3 rotated =
      transformCache.getInvRotationMatrix(pose) * normal;
   const glm::vec3 absN = glm::abs(rotated);

   FaceId faceId;
   if (absN.x >= absN.y && absN.x >= absN.z) {
      faceId = (rotated.x > 0) ? FaceId::MaxX : FaceId::MinX;
   }
   else if (absN.y >= absN.x && absN.y >= absN.z) {
      faceId = (rotated.y > 0) ? FaceId::MaxY : FaceId::MinY;
   }
   else {
      faceId = (rotated.z > 0) ? FaceId::MaxZ : FaceId::MinZ;
   }

   const auto localFace = box.getLocalFace(faceId);
   const glm::mat4 model = transformCache.getModelMatrix(pose);
   const glm::mat3 M3(model);
   const glm::vec3 T3(model[3]);

   outFace.clear();
   outFace.reserve(localFace.size());
   for (const glm::vec3& v : localFace)
      outFace.push_back(M3 * v + T3);
}

//===================================================================
// Sutherland-Hodgman clipping of incident face against reference 
// face's side planes
//===================================================================
void CollisionManifold::clipPoints(
   const std::vector<glm::vec3>& referenceFace,
   const std::vector<glm::vec3>& incidentFace,
   int incidentCount,
   const glm::vec3& referenceFaceNormal)
{
   clippedPoints.clear();
   clippedPointCount = 0;
   contactPoints.clear();
   nextContactPoints.clear();
   clippingStatus.clear();

   if (referenceFace.size() < 3 || incidentCount < 3 ||
      static_cast<size_t>(incidentCount) > incidentFace.size())
      return;

   createClippingPlanes(referenceFace, referenceFaceNormal);

   // Reserve only: push_back below increases size; no indexing into empty vectors.
   contactPoints.reserve(MaxClippedPoints);
   nextContactPoints.reserve(MaxClippedPoints);
   clippedPoints.reserve(MaxClippedPoints);
   clippingStatus.reserve(MaxClippedPoints);

   contactPoints.insert(
      contactPoints.end(), incidentFace.begin(),
      incidentFace.begin() + incidentCount
   );

   for (const Plane& plane : clippingPlanes) {
      if (contactPoints.empty())
         break;

      clippingStatus.clear();
      for (const glm::vec3& point : contactPoints) {
         clippingStatus.push_back(isPointInsidePlane(
            point, plane.normal, plane.point, 1e-2f
         ));
      }

      nextContactPoints.clear();

      for (size_t i = 0; i < contactPoints.size(); ++i) {
         const size_t nextIndex = (i + 1) % contactPoints.size();

         bool validClip = true;
         glm::vec3 clippedPoint{};

         if (!clippingStatus[i] && clippingStatus[nextIndex]) {
            getIntersectionPoint(
               contactPoints[i], contactPoints[nextIndex],
               plane, clippedPoint, validClip
            );
            if (validClip)
               nextContactPoints.push_back(clippedPoint);

            nextContactPoints.push_back(contactPoints[nextIndex]);
         }
         else if (clippingStatus[i] && clippingStatus[nextIndex]) {
            nextContactPoints.push_back(contactPoints[nextIndex]);
         }
         else if (clippingStatus[i] && !clippingStatus[nextIndex]) {
            getIntersectionPoint(
               contactPoints[i], contactPoints[nextIndex],
               plane, clippedPoint, validClip
            );
            if (validClip)
               nextContactPoints.push_back(clippedPoint);
         }
      }

      contactPoints.swap(nextContactPoints);
   }

   for (const glm::vec3& point : contactPoints) {
      if (isPointInsidePlane(
         point, referenceFaceNormal, referenceFace[0], 1e-2f))
      {
         clippedPoints.push_back(point);
      }
   }

   clippedPointCount = static_cast<uint32_t>(clippedPoints.size());
}

//============================================================================
// Sutherland-Hodgman clipping helper functions
//============================================================================
void CollisionManifold::createClippingPlanes(
   const std::vector<glm::vec3>& face,
   const glm::vec3& faceNormal)
{
   // TODO: Consider the face center as plane point for numerical stability.
   clippingPlanes.clear();
   clippingPlanes.reserve(face.size());

   for (size_t i = 0; i < face.size(); ++i) {
      const glm::vec3 edge = face[i] - face[(i + 1) % face.size()];
      const glm::vec3 planeNormal = glm::cross(faceNormal, edge);
      clippingPlanes.push_back(Plane{ planeNormal, face[i] });
   }
}

void CollisionManifold::getIntersectionPoint(
   const glm::vec3& v1,
   const glm::vec3& v2,
   const Plane& plane,
   glm::vec3& outPoint,
   bool& outBool)
{
   glm::vec3 lineDir = v2 - v1;
   float denominator = glm::dot(plane.normal, lineDir);

   if (std::abs(denominator) < 1e-6f) {
      // the line is parallel to the plane, so we consider it 
      // as no valid intersection for clipping purposes
      outBool = false;
      return;
   }

   float t = glm::dot(plane.normal, plane.point - v1) / denominator;

   float epsilon = 1e-6f;
   if (t < -epsilon || t > 1.0f + epsilon) {
      outBool = false;
      return;
   }

   outPoint = v1 + t * lineDir;
   outBool = true;
}

bool CollisionManifold::isPointInsidePlane(
   const glm::vec3& point,
   const glm::vec3& planeNormal,
   const glm::vec3& planePoint,
   const float tolerance)
{
   return glm::dot(planeNormal, point - planePoint) <= tolerance;
}

//=================================================================
// Contact point reduction to max 4 points for box-box collisions 
// with many clipped points
//=================================================================
void CollisionManifold::contactPointReduction(
   Contact& contact,
   const std::vector<ContactPoint>& candidates)
{
   contact.points.clear();
   if (candidates.empty())
      return;

   const glm::vec3 normal = contact.referenceFaceNormal;

   std::vector<int> chosen;
   chosen.reserve(MaxContactPoints);

   auto alreadyChosen = [&](int idx) {
      for (int selected : chosen) {
         if (selected == idx)
            return true;
      }
      return false;
      };

   auto addChosen = [&](int idx) {
      if (idx >= 0 && !alreadyChosen(idx))
         chosen.push_back(idx);
      };

   auto pickFarthestUnusedFrom = [&](const glm::vec3& fromPoint) {
      int bestIdx = -1;
      float bestDist = std::numeric_limits<float>::lowest();

      for (size_t i = 0; i < candidates.size(); ++i) {
         if (alreadyChosen(static_cast<int>(i)))
            continue;

         const float dist2 = glm::distance2(fromPoint, candidates[i].localPos);
         if (dist2 > bestDist) {
            bestDist = dist2;
            bestIdx = static_cast<int>(i);
         }
      }
      return bestIdx;
      };

   // 1. Deterministic support point along local X.
   const glm::vec3 direction(1.0f, 0.0f, 0.0f);
   int supportPointIndex = 0;
   float maxDot = std::numeric_limits<float>::lowest();
   for (size_t i = 0; i < candidates.size(); ++i) {
      const float dotValue = glm::dot(candidates[i].localPos, direction);
      if (dotValue > maxDot) {
         maxDot = dotValue;
         supportPointIndex = static_cast<int>(i);
      }
   }
   addChosen(supportPointIndex);

   const glm::vec3 supportLocal = candidates[supportPointIndex].localPos;
   const glm::vec3 supportWorld = candidates[supportPointIndex].worldPos;

   // 2. Farthest point from support point.
   const int farthestPointIndex = pickFarthestUnusedFrom(supportLocal);
   addChosen(farthestPointIndex);

   if (farthestPointIndex >= 0) {
      const glm::vec3 farthestWorld = candidates[farthestPointIndex].worldPos;

      // Use world-space positions with the world-space face normal.
      auto signedArea = [&](const glm::vec3& worldPoint) {
         return 0.5f * glm::dot(
            glm::cross(supportWorld - farthestWorld,
               supportWorld - worldPoint), normal
         );
         };

      // 3. Largest positive signed area.
      int positiveAreaIndex = -1;
      float maxArea = std::numeric_limits<float>::lowest();
      for (size_t i = 0; i < candidates.size(); ++i) {
         if (alreadyChosen(static_cast<int>(i)))
            continue;

         const float area = signedArea(candidates[i].worldPos);
         if (area > maxArea) {
            maxArea = area;
            positiveAreaIndex = static_cast<int>(i);
         }
      }
      addChosen(positiveAreaIndex);

      // 4. Largest negative signed area.
      int negativeAreaIndex = -1;
      float minArea = std::numeric_limits<float>::max();
      for (size_t i = 0; i < candidates.size(); ++i) {
         if (alreadyChosen(static_cast<int>(i)))
            continue;

         const float area = signedArea(candidates[i].worldPos);
         if (area < minArea) {
            minArea = area;
            negativeAreaIndex = static_cast<int>(i);
         }
      }
      addChosen(negativeAreaIndex);
   }

   // Fallback for degenerate geometry.
   while (chosen.size() < MaxContactPoints) {
      const int fallbackIdx = pickFarthestUnusedFrom(supportLocal);
      if (fallbackIdx < 0)
         break;
      addChosen(fallbackIdx);
   }

   for (int idx : chosen)
      contact.points.push_back(candidates[idx]);
}

float CollisionManifold::computePenetrationDepth(
   const glm::vec3& point,
   const std::vector<glm::vec3>& refFace,
   const glm::vec3& refFaceNormal)
{
   return -glm::dot(point - refFace[0], refFaceNormal);
}

// #TODO: Manifold: FaceCenter kan användas för att sortera contact points om:
// 1. nya kontaktpunkter skapades
// 2. antal ändrades
// 3. cache-matchning var osäker
// Ordningen av kontaktpunkter ska vara stabil mellan frames 
// för att undvika jitter.
//=========================================================
// Integration of new contact with cached contact for 
// warm starting and temporal coherence
//=========================================================
Contact* CollisionManifold::integrateContact(
   std::unordered_map<size_t, Contact>& contactCache,
   Contact& contact)
{
   contact.minY = std::numeric_limits<float>::max();
   for (const ContactPoint& cp : contact.points)
      contact.minY = std::min(contact.minY, cp.worldPos.y);

   auto it = contactCache.find(contact.hashKey);

   contact.wasUsedThisFrame = true;
   contact.framesSinceUsed = 0;

   const glm::vec3 n = contact.normal;
   glm::vec3 t1{};

   if (it != contactCache.end()) {
      t1 = it->second.t1 - n * glm::dot(it->second.t1, n);
      if (glm::length2(t1) > 1e-8f)
         t1 = glm::normalize(t1);
   }

   if (it == contactCache.end() || glm::length2(t1) < 1e-8f) {
      const uint64_t h = contact.hashKey * 0x9E3779B97F4A7C15ull;

      const float theta =
         float((h >> 33) & 0x7fffffff) *
         (2.0f * 3.1415926535f) /
         float(0x80000000);

      const glm::vec3 seed =
         (std::abs(n.y) < 0.9f)
         ? glm::vec3(0, 1, 0)
         : glm::vec3(1, 0, 0);

      const glm::vec3 b = glm::normalize(glm::cross(seed, n));
      const glm::vec3 c = glm::normalize(glm::cross(n, b));

      t1 = glm::normalize(std::cos(theta) * b + std::sin(theta) * c);
   }

   glm::vec3 t2 = glm::normalize(glm::cross(n, t1));
   if (it != contactCache.end() && glm::dot(t1, it->second.t1) < 0.0f) {
      t1 = -t1;
      t2 = -t2;
   }

   contact.t1 = t1;
   contact.t2 = t2;

   if (it == contactCache.end()) {
      for (ContactPoint& cp : contact.points)
         cp.wasUsedThisFrame = true;

      const size_t key = contact.hashKey;
      auto [insertedIt, inserted] =
         contactCache.emplace(key, std::move(contact));

      return &insertedIt->second;
   }

   Contact& cachedContact = it->second;
   cachedContact.wasUsedThisFrame = true;

   std::vector<bool> matchedFinalPoints(contact.points.size(), false);
   std::vector<bool> matchedCachedPoints(cachedContact.points.size(), false);

   ContactRuntime& rt = contact.runtimeData;
   RigidBody* referenceBody =
      cachedContact.objBisReference &&
      contact.partnerTypeB == ContactPartnerType::RigidBody
      ? rt.bodyB
      : rt.bodyA;

   std::vector<glm::vec3> cachedWorld;
   cachedWorld.reserve(cachedContact.points.size());
   for (const ContactPoint& cp : cachedContact.points) {
      cachedWorld.push_back(bodyLocalToWorldPoint(
         *referenceBody, cp.localPos
      ));
   }

   struct MatchPair {
      int newIdx = -1;
      int cachedIdx = -1;
      float dist2 = 0.0f;
   };

   std::vector<MatchPair> pairs;
   pairs.reserve(contact.points.size() * cachedContact.points.size());
   const float thresholdSq = 0.05f * 0.05f;

   for (size_t i = 0; i < contact.points.size(); ++i) {
      for (size_t j = 0; j < cachedContact.points.size(); ++j) {
         const float dist2 = glm::distance2(
            contact.points[i].worldPos, cachedWorld[j]
         );

         if (dist2 < thresholdSq) {
            pairs.push_back(MatchPair{
               static_cast<int>(i), static_cast<int>(j), dist2
               });
         }
      }
   }

   std::sort(pairs.begin(), pairs.end(),
      [](const MatchPair& a, const MatchPair& b) {
         return a.dist2 < b.dist2;
      }
   );

   for (const MatchPair& pair : pairs) {
      const int i = pair.newIdx;
      const int j = pair.cachedIdx;

      if (matchedFinalPoints[i] || matchedCachedPoints[j])
         continue;

      ContactPoint& newPoint = contact.points[i];
      const ContactPoint& cachedPoint = cachedContact.points[j];

      const glm::vec3 oldImpulseWorld =
         cachedPoint.accumulatedNormalImpulse * cachedContact.normal +
         cachedPoint.accumulatedFrictionImpulse1 * cachedContact.t1 +
         cachedPoint.accumulatedFrictionImpulse2 * cachedContact.t2;

      newPoint.accumulatedNormalImpulse =
         glm::max(glm::dot(oldImpulseWorld, contact.normal), 0.0f);

      newPoint.accumulatedFrictionImpulse1 =
         glm::dot(oldImpulseWorld, contact.t1);
      newPoint.accumulatedFrictionImpulse2 =
         glm::dot(oldImpulseWorld, contact.t2);

      const float maxFriction = 0.6f * newPoint.accumulatedNormalImpulse;
      const float f1 = newPoint.accumulatedFrictionImpulse1;
      const float f2 = newPoint.accumulatedFrictionImpulse2;
      const float len2 = f1 * f1 + f2 * f2;
      const float max2 = maxFriction * maxFriction;

      if (len2 > max2) {
         const float len = std::sqrt(len2);
         if (len > 1e-6f) {
            const float s = maxFriction / len;
            newPoint.accumulatedFrictionImpulse1 *= s;
            newPoint.accumulatedFrictionImpulse2 *= s;
         }
      }

      newPoint.wasWarmStarted = true;
      matchedFinalPoints[i] = true;
      matchedCachedPoints[j] = true;
   }

   for (ContactPoint& cp : contact.points) {
      cp.wasUsedThisFrame = true;
      if (!cp.wasWarmStarted) {
         cp.accumulatedNormalImpulse = 0.0f;
         cp.accumulatedFrictionImpulse1 = 0.0f;
         cp.accumulatedFrictionImpulse2 = 0.0f;
      }
   }

   it->second = std::move(contact);
   return &it->second;
}

//========================================
// Contact caching key generation
//========================================
size_t CollisionManifold::generateKey(int idA, int idB) {
   return (uint64_t)std::min(idA, idB) << 32 | std::max(idA, idB);

   // #TODO: Manifold: en terrain-kontakt ovanifrån kan i värsta fall:
   // 1. hitta "fel" cached manifold
   // 2. skriva över en box-box manifold
   // 3. warm-starta med fel impulser
   // 4. eller bara byta kontakt-cache-innehåll mellan 
   // körningar beroende på vilken kontakt som råkade gå in sist

   // #TODO: Manifold: Nytt objekt med samma slot(id) i SlotMap som ett 
   // gammalt objekt i contact cache kan orsaka hash-kollision.
   // Varar endast i 5 frames men behöver fixas. Kan orsaka 
   // jitter och/eller felaktiga kontaktpunkter.
}

}
