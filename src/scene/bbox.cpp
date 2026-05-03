#include "bbox.h"

#include "GL/glew.h"

#include <algorithm>
#include <iostream>

namespace CGL {

bool BBox::intersect(const Ray& r, double& t0, double& t1) const {
  double t_min_x = std::min((min.x - r.o.x) / r.d.x, (max.x - r.o.x) / r.d.x),
         t_max_x = std::max((min.x - r.o.x) / r.d.x, (max.x - r.o.x) / r.d.x),
         t_min_y = std::min((min.y - r.o.y) / r.d.y, (max.y - r.o.y) / r.d.y),
         t_max_y = std::max((min.y - r.o.y) / r.d.y, (max.y - r.o.y) / r.d.y),
         t_min_z = std::min((min.z - r.o.z) / r.d.z, (max.z - r.o.z) / r.d.z),
         t_max_z = std::max((min.z - r.o.z) / r.d.z, (max.z - r.o.z) / r.d.z);

  double t_min = std::max({t_min_x, t_min_y, t_min_z}),
         t_max = std::min({t_max_x, t_max_y, t_max_z});

  if (t_min <= t_max) {
    // Ray intersection detected.
    // Update t0 and t1 with new intersection times if necessary.
    t0 = std::max(t0, t_min);
    t1 = std::min(t1, t_max);
    return true;
  }

  return false;
}

void BBox::draw(Color c, float alpha) const {

  glColor4f(c.r, c.g, c.b, alpha);

  // top
  glBegin(GL_LINE_STRIP);
  glVertex3d(max.x, max.y, max.z);
  glVertex3d(max.x, max.y, min.z);
  glVertex3d(min.x, max.y, min.z);
  glVertex3d(min.x, max.y, max.z);
  glVertex3d(max.x, max.y, max.z);
  glEnd();

  // bottom
  glBegin(GL_LINE_STRIP);
  glVertex3d(min.x, min.y, min.z);
  glVertex3d(min.x, min.y, max.z);
  glVertex3d(max.x, min.y, max.z);
  glVertex3d(max.x, min.y, min.z);
  glVertex3d(min.x, min.y, min.z);
  glEnd();

  // side
  glBegin(GL_LINES);
  glVertex3d(max.x, max.y, max.z);
  glVertex3d(max.x, min.y, max.z);
  glVertex3d(max.x, max.y, min.z);
  glVertex3d(max.x, min.y, min.z);
  glVertex3d(min.x, max.y, min.z);
  glVertex3d(min.x, min.y, min.z);
  glVertex3d(min.x, max.y, max.z);
  glVertex3d(min.x, min.y, max.z);
  glEnd();

}

std::ostream& operator<<(std::ostream& os, const BBox& b) {
  return os << "BBOX(" << b.min << ", " << b.max << ")";
}

} // namespace CGL
