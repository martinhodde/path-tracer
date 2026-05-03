#ifndef CGL_SCENE_H
#define CGL_SCENE_H

#include "CGL/CGL.h"
#include "primitive.h"

#include <vector>

namespace CGL { namespace SceneObjects {

/**
 * Interface for objects in the scene.
 */
class SceneObject {
 public:

  /**
   * Get all the primitives in the scene object.
   * \return a vector of all the primitives in the scene object
   */
  virtual std::vector<Primitive*> get_primitives() const = 0;

  /**
   * Get the surface BSDF of the object's surface.
   * \return the BSDF of the objects's surface
   */
  virtual BSDF* get_bsdf() const = 0;

};


/**
 * Interface for lights in the scene.
 */
class SceneLight : public SceneObject {
 public:
  virtual Vector3D sample_L(const Vector3D p, Vector3D* wi,
                            double* distToLight, double* pdf) const = 0;
  virtual bool is_delta_light() const = 0;

  // Provide default implementation of SceneObject member functions
  virtual std::vector<Primitive*> get_primitives() const {
    return {};
  }
  virtual BSDF* get_bsdf() const { return nullptr; };

};


/**
 * Represents a scene in a raytracer-friendly format. To speed up raytracing,
 * all data is already transformed to world space.
 */
struct Scene {
  Scene(const std::vector<SceneObject *>& objects,
        const std::vector<SceneLight *>& lights)
    : objects(objects), lights(lights) { }

  // Owned by the Scene; primitives (e.g. mesh triangles) may reference these.
  std::vector<SceneObject*> objects;
  std::vector<SceneLight*> lights;
};

} // namespace SceneObjects
} // namespace CGL

#endif //CGL_STATICSCENE_SCENE_H
