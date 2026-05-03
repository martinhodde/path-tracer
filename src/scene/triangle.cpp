#include "triangle.h"

#include "CGL/CGL.h"
#include "GL/glew.h"

namespace CGL {
namespace SceneObjects {

  Triangle::Triangle(const Mesh *mesh, size_t v1, size_t v2, size_t v3) {
    p1 = mesh->positions[v1];
    p2 = mesh->positions[v2];
    p3 = mesh->positions[v3];
    n1 = mesh->normals[v1];
    n2 = mesh->normals[v2];
    n3 = mesh->normals[v3];
    bbox = BBox(p1);
    bbox.expand(p2);
    bbox.expand(p3);

    bsdf = mesh->get_bsdf();
  }

  BBox Triangle::get_bbox() const { return bbox; }

  bool Triangle::test(const Ray &r, double &b0, double &b1, double &b2, double &t) const {
    // Perform the Möller Trumbore algorithm for ray-triangle intersection.
    Vector3D e1 = p2 - p1;
    Vector3D e2 = p3 - p1;
    Vector3D s = r.o - p1;
    Vector3D s1 = cross(r.d, e2);
    Vector3D s2 = cross(s, e1);

    double inv = 1 / dot(s1, e1);
    t = inv * dot(s2, e2);
    b1 = inv * dot(s1, s);
    b2 = inv * dot(s2, r.d);
    b0 = 1 - b1 - b2;

    // Return true if barycentric coordinates indicate an intersection
    // and if the intersection time is within valid range.
    return min({b0, b1, b2}) >= 0 && t >= r.min_t && t <= r.max_t;
  }

  bool Triangle::has_intersection(const Ray &r) const {
    double b0, b1, b2, t;
    bool is_intersect = test(r, b0, b1, b2, t);

    if (is_intersect) {
      r.max_t = t;
    }

    return is_intersect;
  }

  bool Triangle::intersect(const Ray &r, Intersection *isect) const {
    double b0, b1, b2, t;
    bool is_intersect = test(r, b0, b1, b2, t);

    if (is_intersect) {
      isect->t = r.max_t = t;
      isect->n = b0 * n1 + b1 * n2 + b2 * n3;
      isect->primitive = this;
      isect->bsdf = get_bsdf();
    }

    return is_intersect;
  }

  void Triangle::draw(const Color &c, float alpha) const {
    glColor4f(c.r, c.g, c.b, alpha);
    glBegin(GL_TRIANGLES);
    glVertex3d(p1.x, p1.y, p1.z);
    glVertex3d(p2.x, p2.y, p2.z);
    glVertex3d(p3.x, p3.y, p3.z);
    glEnd();
  }

  void Triangle::drawOutline(const Color &c, float alpha) const {
    glColor4f(c.r, c.g, c.b, alpha);
    glBegin(GL_LINE_LOOP);
    glVertex3d(p1.x, p1.y, p1.z);
    glVertex3d(p2.x, p2.y, p2.z);
    glVertex3d(p3.x, p3.y, p3.z);
    glEnd();
  }

} // namespace SceneObjects
} // namespace CGL