#pragma once
#include "physics/collider/aabb.h"
#include "physics/collider/geometry/mesh_geometry.h"

namespace physics::internal {

class MeshBVH {
public:
   using Element = uint32_t;
   int rootIdx = -1;

   // public for debug rendering
   struct Node {
      bool alive = true;
      bool isLeaf = false;

      int selfIdx = -1;
      int parentIdx = -1;
      int childAIdx = -1;
      int childBIdx = -1;

      int   start = -1;
      int   count = -1;
      bool  dirty = false;
      AABB  fatBox;
   };
   std::vector<Node> nodes;

   // tree vs tree query
   static constexpr int MaxStackSize = 256;
   static constexpr int MaxCollisionBuf = 25000;

   void build(const std::vector<AABB>& boxes);
   void singleQuery(const AABB& qBox, std::vector<uint32_t>& out) const;
   bool queryAny(const AABB& qBox) const;

   template<class Func>
   void forEachLeafElement(const Node& leaf, Func&& fn) const
   {
      const int begin = leaf.start;
      const int end = leaf.start + leaf.count;

      for (int i = begin; i < end; ++i) {
         const BVHPrimitive& prim = prims[i];
         fn(prim.element, prim.box);
      }
   }

private:
   // settings
   static constexpr int leafThreshold = 32;
   inline static const glm::vec3 fatBoxMargin{ 0.2f };

   struct BVHPrimitive {
      AABB box;
      Element element;
   };
   std::vector<BVHPrimitive> prims;

   void initChild(int parentIdx, int nodeIdx, bool isLeft, int start, int end);
   void createPrimitives(const std::vector<AABB>& boxes);
   void finalizeLeaf(int leafIdx);
   void splitNode(int parentIdx, int depth);
   void updateLeaves();
   void refitDirtySubtree(int nodeIdx);
};

}
