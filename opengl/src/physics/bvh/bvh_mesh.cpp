#include "pch.h"
#include "bvh_mesh.h"

namespace physics::internal {

//======================================
//        Single Query
//======================================
void MeshBVH::singleQuery(const AABB& qBox, std::vector<uint32_t>& out) const {
   if (nodes.empty()) return;

   out.clear();
   out.reserve(MaxCollisionBuf);

   constexpr int MaxStackSize = MeshBVH::MaxStackSize;
   const Node* stack[MaxStackSize];
   int sp = 0;

   stack[sp++] = &nodes[rootIdx];

   while (sp) {
      const Node* n = stack[--sp];

      if (!qBox.intersects(n->fatBox)) {
         continue;
      }

      if (!n->isLeaf) {
         if (n->childAIdx != -1 && sp < MaxStackSize) stack[sp++] = &nodes[n->childAIdx];
         if (n->childBIdx != -1 && sp < MaxStackSize) stack[sp++] = &nodes[n->childBIdx];
         continue;
      }

      // Leaf contains prims[start ... start + count)
      const int begin = n->start;
      const int end = n->start + n->count;

      for (int i = begin; i < end; ++i) {
         const BVHPrimitive& prim = prims[i];

         if (qBox.intersects(prim.box)) {
            out.push_back(prim.element);
         }
      }
   }
}

//======================================
//        Query Any
//======================================
bool MeshBVH::queryAny(const AABB& qBox) const {
   if (nodes.empty()) return false;

   constexpr int MaxDepth = MeshBVH::MaxStackSize;
   const Node* stack[MaxDepth];
   int sp = 0;
   stack[sp++] = &nodes[rootIdx];

   while (sp) {
      const Node* n = stack[--sp];

      if (!qBox.intersects(n->fatBox)) {
         continue;
      }

      if (!n->isLeaf) {
         if (n->childAIdx != -1 && sp < MaxStackSize)
            stack[sp++] = &nodes[n->childAIdx];

         if (n->childBIdx != -1 && sp < MaxStackSize)
            stack[sp++] = &nodes[n->childBIdx];

         continue;
      }

      // Leaf contains prims[start ... start + count)
      const int begin = n->start;
      const int end = n->start + n->count;

      for (int i = begin; i < end; ++i) {
         const BVHPrimitive& prim = prims[i];

         if (qBox.intersects(prim.box)) {
            return true;
         }
      }
   }

   return false;
}

//======================================
//         Build 
//======================================
void MeshBVH::build(const std::vector<AABB>& boxes) {
   nodes.clear();

   // Fyll primitives
   createPrimitives(boxes);

   if (prims.empty()) return;

   // Förallokera nod-poolen
   nodes.reserve(prims.size() * 2);

   // Skapa root-nod
   rootIdx = 0;
   nodes.emplace_back();
   Node& root = nodes[rootIdx];
   root.start = 0;
   root.count = prims.size();

   // Calculate root AABB as union of all primitives
   root.fatBox.min = prims[0].box.min;
   root.fatBox.max = prims[0].box.max;
   for (int i = 1; i < prims.size(); i++) {
      root.fatBox.growToInclude(prims[i].box.min);
      root.fatBox.growToInclude(prims[i].box.max);
   }

   // split into children
   int depth = 0;
   splitNode(rootIdx, depth);

   for (auto& n : nodes) {
      if (n.isLeaf) {
         n.fatBox.grow(fatBoxMargin);
      }
      else {
         n.dirty = true;
      }
   }
   if (rootIdx != -1) refitDirtySubtree(rootIdx);
}

//======================================
//      Create Primitives
//======================================
void MeshBVH::createPrimitives(const std::vector<AABB>& boxes) {
   prims.clear();
   prims.reserve(boxes.size());

   for (uint32_t i = 0; i < boxes.size(); i++) {
      const AABB& box = boxes[i];
      prims.emplace_back(box, i);
   }
}

//======================================
//            Split
//======================================
void MeshBVH::splitNode(int parentIdx, int depth) {
   Node& parent = nodes[parentIdx];
   int start = parent.start;
   int count = parent.count;

   // create leaf node
   if (count <= leafThreshold) {
      finalizeLeaf(parentIdx);
      return;
   }

   int mid = start + (count / 2);
   int end = start + count;

   // choose by largest extent axis to split
   int axis;
   glm::vec3 extent = parent.fatBox.max - parent.fatBox.min;
   axis = (extent.x > extent.y
      ? (extent.x > extent.z ? 0 : 2)
      : (extent.y > extent.z ? 1 : 2));

   // median‐partition of primitives
   std::nth_element(
      prims.begin() + start, prims.begin() + mid, prims.begin() + start + count,
      [&](auto const& a, auto const& b) {
         return a.box.center()[axis] < b.box.center()[axis];
      });

   // create child nodes and init them
   Node* A = &nodes.emplace_back();
   A->selfIdx = nodes.size() - 1;
   Node* B = &nodes.emplace_back();
   B->selfIdx = nodes.size() - 1;

   initChild(parentIdx, A->selfIdx, true, start, mid);
   initChild(parentIdx, B->selfIdx, false, mid, end);

   // recursive split
   splitNode(A->selfIdx, depth + 1);
   splitNode(B->selfIdx, depth + 1);
}

//======================================
//          Init Child
//======================================
void MeshBVH::initChild(int parentIdx, int childIdx, bool isLeft, int start, int end) {

   Node& parent = nodes[parentIdx];
   Node& child = nodes[childIdx];

   child.parentIdx = parentIdx;
   child.start = start;
   child.count = end - start;

   if (isLeft) parent.childAIdx = childIdx;
   else        parent.childBIdx = childIdx;

   // calculate both child's fatBox
   child.fatBox.min = prims[start].box.min;
   child.fatBox.max = prims[start].box.max;

   for (int i = start + 1; i < end; ++i) {
      child.fatBox.growToInclude(prims[i].box.min);
      child.fatBox.growToInclude(prims[i].box.max);
   }
}

//======================================
//          Make Leaf
//======================================
void MeshBVH::finalizeLeaf(int nodeIdx) {
   Node& leaf = nodes[nodeIdx];

   leaf.selfIdx = nodeIdx;
   leaf.isLeaf = true;
}

//======================================
//          Refit Node
//======================================
void MeshBVH::refitDirtySubtree(int nodeIdx) {
   Node& node = nodes[nodeIdx];

   if (!node.dirty)
      return;

   if (node.isLeaf) {
      // blad: fatBox är redan expanderad vid containment‐kontrollen
      return;
   }

   Node* childA = &nodes[node.childAIdx];
   Node* childB = &nodes[node.childBIdx];

   // först barnen
   refitDirtySubtree(node.childAIdx);
   refitDirtySubtree(node.childBIdx);

   // när barnen är klara, unionera dem
   if (childA and childB) {
      node.fatBox.min = glm::min(childA->fatBox.min, childB->fatBox.min);
      node.fatBox.max = glm::max(childA->fatBox.max, childB->fatBox.max);
   }

   node.dirty = false;
}
}
