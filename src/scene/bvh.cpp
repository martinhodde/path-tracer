#include "bvh.h"

#include "CGL/CGL.h"
#include "triangle.h"

#include <iostream>
#include <stack>

using namespace std;

namespace CGL {
namespace SceneObjects {

BVHAccel::BVHAccel(const std::vector<Primitive *> &_primitives,
                   size_t max_leaf_size) {

  primitives = std::vector<Primitive *>(_primitives);
  root = construct_bvh(primitives.begin(), primitives.end(), max_leaf_size);
}

BVHAccel::~BVHAccel() {
  if (root)
    delete root;
  primitives.clear();
}

BBox BVHAccel::get_bbox() const { return root->bb; }

void BVHAccel::draw(BVHNode *node, const Color &c, float alpha) const {
  if (node->isLeaf()) {
    for (auto p = node->start; p != node->end; p++) {
      (*p)->draw(c, alpha);
    }
  } else {
    draw(node->l, c, alpha);
    draw(node->r, c, alpha);
  }
}

void BVHAccel::drawOutline(BVHNode *node, const Color &c, float alpha) const {
  if (node->isLeaf()) {
    for (auto p = node->start; p != node->end; p++) {
      (*p)->drawOutline(c, alpha);
    }
  } else {
    drawOutline(node->l, c, alpha);
    drawOutline(node->r, c, alpha);
  }
}

BVHNode *BVHAccel::construct_bvh(std::vector<Primitive *>::iterator start,
                                 std::vector<Primitive *>::iterator end,
                                 size_t max_leaf_size) {
  // If there are no primitives remaining, the BVH node is null.
  if (start == end) return NULL;

  // Compute bounding box and average centroid.
  BBox bbox;
  auto centroid = Vector3D(0.);
  int num_prims = 0;
  for (auto p = start; p != end; p++) {
    BBox bb = (*p)->get_bbox();
    bbox.expand(bb);
    centroid += bb.centroid();
    num_prims++;
  }
  centroid /= num_prims;

  auto *node = new BVHNode(bbox);
  if (num_prims <= max_leaf_size) {
    // Create leaf node if number of primitives is small enough.
    node->start = start;
    node->end = end;
  } else {
    // Determine the largest axis to split across by computing argmax of dimension extents.
    vector<double> extents{bbox.extent.x, bbox.extent.y, bbox.extent.z};
    int axis = (int) distance(extents.begin(), max_element(extents.begin(), extents.end()));

    // Split primitives across centroid on appropriate axis, reordering primitives accordingly.
    auto split = std::partition(start, end, [&axis, &centroid](Primitive *p) -> bool {
      return p->get_bbox().centroid()[axis] < centroid[axis];
    });

    // Recursively construct child nodes.
    node->l = construct_bvh(start, split, max_leaf_size);
    node->r = construct_bvh(split, end, max_leaf_size);
  }

  return node;
}

bool BVHAccel::has_intersection(const Ray &ray, BVHNode *node) const {
  double t0 = ray.min_t, t1 = ray.max_t;
  if (!node->bb.intersect(ray, t0, t1)) {
    // No bounding box intersection.
    return false;
  }
  if (t0 < ray.min_t || t1 > ray.max_t) {
    // Intersection in invalid range.
    return false;
  }
  if (node->isLeaf()) {
    // Return true after first primitive intersection in leaf node, false if no intersections.
    return std::any_of(node->start, node->end, [this, &ray](Primitive *p) -> bool {
      total_isects++;
      return p->has_intersection(ray);
    });
  }

  // Recursively check intersections with child nodes.
  bool left_intersect = has_intersection(ray, node->l), right_intersect = has_intersection(ray, node->r);

  return left_intersect || right_intersect;
}

bool BVHAccel::intersect(const Ray &ray, Intersection *i, BVHNode *node) const {
  double t0 = ray.min_t, t1 = ray.max_t;
  if (!node->bb.intersect(ray, t0, t1)) {
    // No bounding box intersection.
    return false;
  }
  if (t0 < ray.min_t || t1 > ray.max_t) {
    // Intersection in invalid range.
    return false;
  }
  if (node->isLeaf()) {
    // Check all potential primitive intersections at leaf node, return true if any intersections occur.
    bool hit = false;
    for (auto p = node->start; p != node->end; p++) {
      total_isects++;
      hit = (*p)->intersect(ray, i) || hit;
    }
    return hit;
  }

  // Recursively check intersections with child nodes.
  bool left_intersect = intersect(ray, i, node->l), right_intersect = intersect(ray, i, node->r);

  return left_intersect || right_intersect;
}

} // namespace SceneObjects
} // namespace CGL
