#pragma once

#include <unordered_map>

#include "physics/storage/physics_storage.h"

#include "SAT/sat.h"
#include "narrowphase_types.h"

#include "physics/bodies/rigidbody.h"
#include "physics/collider/collider_transform_cache.h"

namespace physics::internal {

// for Sutherland-Hodgman clipping in box-box 
// and box-mesh contact point generation
struct Plane {
   glm::vec3 normal{ 0.0f };
   glm::vec3 point{ 0.0f };
};

struct ContactPoint {
   glm::vec3 worldPos{ 0.0f };
   glm::vec3 localPos{ 0.0f };
   float depth = 0.0f;

   bool active = false;

   // speculative contact point
   bool speculative = false;
   float separation = 0.0f;
   float toi = 0.0f;

   // solver state
   float accumulatedNormalImpulse = 0.0f;
   float accumulatedFrictionImpulse1 = 0.0f;
   float accumulatedFrictionImpulse2 = 0.0f;
   float accumulatedBiasImpulse = 0.0f;

   // recomputed before solver
   float m_eff = 0.0f;
   glm::vec3 rA{ 0.0f };
   glm::vec3 rB{ 0.0f };
   float targetBounceVelocity = 0.0f;
   float biasVelocity = 0.0f;
   float invMassT1{ 0.0f };
   float invMassT2{ 0.0f };

   bool wasUsedThisFrame = true;
   bool wasWarmStarted = false;
};

// runtime data for contact point generation and impulse 
// solving, not stored in contact cache
struct ContactRuntime {
   RigidBody* bodyA = nullptr;
   RigidBody* bodyB = nullptr;
   Collider* colliderA = nullptr;
   Collider* colliderB = nullptr;
};

static constexpr uint32_t MaxContactPoints = 4;
struct Contact {
   size_t hashKey = -1; // generated from collider IDs, used for caching

   // for solver sorting by minY of contact points to improve stability 
   // of resting contacts, updated during contact point generation
   float minY = std::numeric_limits<float>::infinity();

   // contact normal, precomputed from SAT result for warm starting and impulse solving
   glm::vec3 normal{ 0.0f };

   std::vector<ContactPoint> points;

   // tangential basis vectors, precomputed from 
   // the contact normal for warm starting and impulse solving
   glm::vec3 t1{ 0.0f };
   glm::vec3 t2{ 0.0f };
   float accumulatedTwistImpulse = 0.0f;

   // runtime data for contact point generation and 
   // impulse solving, not stored in contact cache
   ContactRuntime runtimeData;

   // to distinguish between body vs body and body vs terrain contacts, 
   // since they have different response and contact point generation logic
   ContactPartnerType partnerTypeA = ContactPartnerType::RigidBody;
   ContactPartnerType partnerTypeB = ContactPartnerType::RigidBody;
   BodyHandle bodyA;
   BodyHandle bodyB;

   // for contact caching
   bool wasUsedThisFrame = true;
   int framesSinceUsed = 0;

   // for box-box and box-mesh collisions, to avoid redundant 
   // computations in contact point generation and warm starting
   bool objBisReference = true;
   std::vector<glm::vec3> referenceFace;
   std::vector<glm::vec3> incidentFace;
   glm::vec3 referenceFaceNormal{ 0.0f };

   // body vs body
   Contact(
      BodyHandle handleA,
      BodyHandle handleB,
      ContactRuntime& data,
      glm::vec3& normal) :
      partnerTypeA(ContactPartnerType::RigidBody),
      partnerTypeB(ContactPartnerType::RigidBody),
      bodyA(handleA),
      bodyB(handleB),
      runtimeData(data),
      normal(normal)
   {}

   // body vs terrain
   Contact(
      BodyHandle handleA,
      ContactRuntime& data,
      glm::vec3& normal) :
      partnerTypeA(ContactPartnerType::RigidBody),
      partnerTypeB(ContactPartnerType::Terrain),
      bodyA(handleA),
      runtimeData(data),
      normal(normal)
   {}

   Contact() = default;
};

class CollisionManifold {
public:
   static constexpr uint32_t MaxContactPoints = 4;
   static constexpr uint32_t MaxClippedPoints = 16;
   static constexpr uint32_t MaxMeshContactCandidates = 256;

   void init(PhysicsStorage* storage) {
      this->storage = storage;
   }

   size_t generateKey(int idA, int idB);

   Contact* boxBox(
      Contact& outContact,
      std::unordered_map<size_t, Contact>& cache,
      SAT::Result& satResult);

   Contact* boxSphere(
      Contact& outContact,
      std::unordered_map<size_t, Contact>& cache,
      SAT::Result& satResult);

   Contact* boxHull(
      Contact& contact,
      std::unordered_map<size_t, Contact>& cache,
      SAT::Result& satResult);

   Contact* boxMesh(
      Contact& outContact,
      std::unordered_map<size_t, Contact>& cache,
      std::vector<SAT::Result>& allResults);

   Contact* sphereSphere(
      Contact& outContact,
      std::unordered_map<size_t, Contact>& cache,
      SAT::Result& satResult);

   Contact* sphereMesh(
      Contact& outContact,
      std::unordered_map<size_t, Contact>& cache,
      std::vector<SAT::Result>& allResults);

   Contact* hullHull(
      Contact& outContact,
      std::unordered_map<size_t, Contact>& cache,
      SAT::Result& satResult);

private:
   PhysicsStorage* storage = nullptr;

   // reference face selection for box-box and box-mesh collisions
   void selectOOBBCollisionRefFaceAndNormal(
      const Collider* collider,
      const Pose& pose,
      ColliderTransformCache& cache,
      const glm::vec3& normal,
      std::vector<glm::vec3>& outFace,
      glm::vec3& outNormal);

   void selectOOBBCollisionIncidentFace(
      const Collider* collider,
      const Pose& pose,
      ColliderTransformCache& cache,
      const glm::vec3& normal,
      std::vector<glm::vec3>& outFace);

   void selectFace(
      const glm::vec3& normal,
      ColliderTransformCache& cache,
      const Pose& pose,
      MeshGeometry& geometry,
      std::vector<glm::vec3>& outFace,
      glm::vec3& outNormal);

   // furthest point selection for terrain collisions
   void pickFourFurthestPoints();
   void addFurthestPoint();

   // Sutherland-Hodgman clipping
   std::vector<Plane> clippingPlanes;
   void createClippingPlanes(
      const std::vector<glm::vec3>& face,
      const glm::vec3& faceNormal);

   void getIntersectionPoint(
      const glm::vec3& v1,
      const glm::vec3& v2,
      const Plane& plane,
      glm::vec3& outPoint,
      bool& outBool);

   bool isPointInsidePlane(
      const glm::vec3& point,
      const glm::vec3& planeNormal,
      const glm::vec3& planePoint,
      const float tolerance);

   void clipPoints(
      const std::vector<glm::vec3>& referenceFace,
      const std::vector<glm::vec3>& incidentFace,
      int incidentCount,
      const glm::vec3& referenceFaceNormal);

   // contact point reduction and penetration depth computation
   void contactPointReduction(Contact& contact,
      const std::vector<ContactPoint>& candidates);

   float computePenetrationDepth(const glm::vec3& point,
      const std::vector<glm::vec3>& refFace,
      const glm::vec3& refFaceNormal);

   // contact cache integration
   Contact* integrateContact(
      std::unordered_map<size_t, Contact>& contactCache,
      Contact& contact);

   struct MeshContactCandidate {
      glm::vec3 worldPos{};
      float depth = 0.0f;
      int sourceIndex = -1;
   };

   // clipping scratch
   std::vector<glm::vec3> clippedPoints;
   uint32_t clippedPointCount = 0;

   std::vector<glm::vec3> contactPoints;
   std::vector<glm::vec3> nextContactPoints;
   std::vector<bool> clippingStatus;

   // mesh candidate scratch
   std::vector<MeshContactCandidate> meshCandidates;
   std::vector<MeshContactCandidate> furthestCandidates;
   std::vector<int> selectedCandidateIndices;
};
}