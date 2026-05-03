#include "sphere.h"

#include <cmath>

#include "pathtracer/bsdf.h"
#include "util/sphere_drawing.h"

namespace CGL {
namespace SceneObjects {

  bool Sphere::test(const Ray &r, double &t1, double &t2) const {
    // Return true if there are intersections and write the
    // smaller of the two intersection times in t1 and the larger in t2.
    double a = dot(r.d, r.d);
    double b = dot(2 * (r.o - o), r.d);
    double c = dot(r.o - o, r.o - o) - r2;
    double disc = pow(b, 2) - 4 * a * c;

    if (disc < 0) {
      // No intersection if discriminant is negative.
      return false;
    }

    double sqrtDisc = sqrt(disc);
    t1 = (-b - sqrtDisc) / (2 * a), t2 = (-b + sqrtDisc) / (2 * a);

    // Return true if closer intersection is within valid range.
    return t1 >= r.min_t && t1 <= r.max_t;
  }

  bool Sphere::has_intersection(const Ray &r) const {
    double t1, t2;
    bool is_intersect = test(r, t1, t2);

    if (is_intersect) {
      r.max_t = t1;
    }

    return is_intersect;
  }

  bool Sphere::intersect(const Ray &r, Intersection *i) const {
    double t1, t2;
    bool is_intersect = test(r, t1, t2);

    if (is_intersect) {
      i->t = r.max_t = t1;
      i->n = normal(r.at_time(t1));
      i->primitive = this;
      i->bsdf = get_bsdf();
    }

    return is_intersect;
  }

  void Sphere::draw(const Color &c, float alpha) const {
    Misc::draw_sphere_opengl(o, r, c);
  }

  void Sphere::drawOutline(const Color &c, float alpha) const {
    // Misc::draw_sphere_opengl(o, r, c);
  }

} // namespace SceneObjects
} // namespace CGL