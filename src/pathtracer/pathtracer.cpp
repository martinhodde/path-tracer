#include "pathtracer.h"

#include "scene/light.h"
#include "scene/sphere.h"
#include "scene/triangle.h"

#define CONTINUE_PROB 0.7
#define CONFIDENCE_COEFF 1.96

using namespace CGL::SceneObjects;

namespace CGL {

PathTracer::PathTracer() {
  gridSampler = new UniformGridSampler2D();
  hemisphereSampler = new UniformHemisphereSampler3D();

  tm_gamma = 2.2f;
  tm_level = 1.0f;
  tm_key = 0.18;
  tm_wht = 5.0f;
}

PathTracer::~PathTracer() {
  delete gridSampler;
  delete hemisphereSampler;
}

void PathTracer::set_frame_size(size_t width, size_t height) {
  sampleBuffer.resize(width, height);
  sampleCountBuffer.resize(width * height);
}

void PathTracer::clear() {
  bvh = NULL;
  scene = NULL;
  camera = NULL;
  sampleBuffer.clear();
  sampleCountBuffer.clear();
  sampleBuffer.resize(0, 0);
  sampleCountBuffer.resize(0, 0);
}

void PathTracer::write_to_framebuffer(ImageBuffer &framebuffer, size_t x0,
                                      size_t y0, size_t x1, size_t y1) {
  sampleBuffer.toColor(framebuffer, x0, y0, x1, y1);
}

Vector3D
PathTracer::estimate_direct_lighting_hemisphere(const Ray &r,
                                                const Intersection &isect) {
  // Estimate the lighting from this intersection coming directly from a light.

  // Make a coordinate system for a hit point with N aligned with the Z direction.
  Matrix3x3 o2w;
  make_coord_space(o2w, isect.n);
  Matrix3x3 w2o = o2w.T();

  // w_out points towards the source of the ray (e.g., toward the camera if this is a primary ray)
  const Vector3D hit_p = r.o + r.d * isect.t;
  const Vector3D w_out = w2o * (-r.d);

  // This is the same number of total samples as
  // estimate_direct_lighting_importance (outside of delta lights). We keep the
  // same number of samples for clarity of comparison.
  size_t num_samples = scene->lights.size() * ns_area_light;

  Vector3D L_out;
  for (size_t i = 0; i < num_samples; ++i) {
    // Sample incident vector uniformly from hemisphere.
    Vector3D w_in = hemisphereSampler->get_sample();
    auto ray = Ray(hit_p, o2w * w_in);
    ray.min_t = EPS_F;
    Intersection in;
    if (bvh->intersect(ray, &in)) {
      // Reflectance for uniform hemisphere sample.
      L_out += 2 * PI * isect.bsdf->f(w_out, w_in) * in.bsdf->get_emission(-ray.d) * cos_theta(w_in);
    }
  }

  return L_out / (double) num_samples;
}

Vector3D
PathTracer::estimate_direct_lighting_importance(const Ray &r,
                                                const Intersection &isect) {
  // Estimate the lighting from this intersection coming directly from a light.

  // Make a coordinate system for a hit point with N aligned with the Z direction.
  Matrix3x3 o2w;
  make_coord_space(o2w, isect.n);
  Matrix3x3 w2o = o2w.T();

  // w_out points towards the source of the ray (e.g., toward the camera if this is a primary ray)
  const Vector3D hit_p = r.o + r.d * isect.t;
  const Vector3D w_out = w2o * (-r.d);

  Vector3D L_out;
  for (auto l : scene->lights) {
    if (l->is_delta_light()) {
      // Sample point light source only once since all estimates are equivalent.
      L_out += reflect_L(l, isect.bsdf, w_out, hit_p, w2o);
    } else {
      // Sample area light source multiple times to decrease noise.
      Vector3D L_tot;
      for (size_t i = 0; i < ns_area_light; ++i) {
        L_tot += reflect_L(l, isect.bsdf, w_out, hit_p, w2o);
      }
      // Average light reflections.
      L_out += L_tot / (double) ns_area_light;
    }
  }

  return L_out;
}

Vector3D
PathTracer::reflect_L(SceneLight *l, BSDF *bsdf, const Vector3D &w_out, const Vector3D &hit_p, const Matrix3x3 &w2o) const {
  // Estimate reflected light in direction w_out from sampled light source.
  Vector3D dir;
  double distToLight, pdf;

  // Sample emitted light originating from given light source.
  Vector3D emission = l->sample_L(hit_p, &dir, &distToLight, &pdf);
  Vector3D w_in = w2o * dir;

  // Produce incident ray and set initial thresholds.
  auto ray = Ray(hit_p, dir);
  ray.min_t = EPS_F;
  ray.max_t = distToLight - EPS_F;

  // If there is an intersection then return estimated reflection, otherwise black.
  Intersection isect;
  return cos_theta(w_in) >= 0 && !bvh->intersect(ray, &isect) ?
         bsdf->f(w_out, w_in) * emission * cos_theta(w_in) / pdf : Vector3D(0.);
}

Vector3D PathTracer::zero_bounce_radiance(const Ray &r,
                                          const Intersection &isect) {
  return isect.bsdf->get_emission(-r.d);
}

Vector3D PathTracer::one_bounce_radiance(const Ray &r,
                                         const Intersection &isect) {
  return direct_hemisphere_sample ? estimate_direct_lighting_hemisphere(r, isect) :
         estimate_direct_lighting_importance(r, isect);
}

Vector3D PathTracer::at_least_one_bounce_radiance(const Ray &r,
                                                  const Intersection &isect) {
  // Zero-bounce
  if (max_ray_depth == 0) return {};

  // One-bounce
  Vector3D L_out = one_bounce_radiance(r, isect);
  if (max_ray_depth == 1) return L_out;

  Matrix3x3 o2w;
  make_coord_space(o2w, isect.n);
  Matrix3x3 w2o = o2w.T();
  Vector3D hit_p = r.o + r.d * isect.t;
  Vector3D w_out = w2o * (-r.d);

  Vector3D w_in;
  double pdf;
  Vector3D bsdf = isect.bsdf->sample_f(w_out, &w_in, &pdf);

  if (r.depth <= max_ray_depth && coin_flip(CONTINUE_PROB)) {
    // Bounce the light ray again.
    Vector3D bounce_dir = o2w * w_in;
    auto ray = Ray(hit_p + EPS_D * bounce_dir, bounce_dir, (int) r.depth + 1);
    Intersection in;
    if (bvh->intersect(ray, &in)) {
      // Recursively reflect light.
      L_out += at_least_one_bounce_radiance(ray, in) * bsdf * cos_theta(w_in) / (pdf * CONTINUE_PROB);
    }
  }

  return L_out;
}

Vector3D PathTracer::est_radiance_global_illumination(const Ray &r) {
  // You will extend this in assignment 3-2.
  // If no intersection occurs, we simply return black.
  Intersection isect;
  return bvh->intersect(r, &isect) ? zero_bounce_radiance(r, isect) + at_least_one_bounce_radiance(r, isect) : Vector3D(0.);
}

void PathTracer::raytrace_pixel(size_t x, size_t y) {
  // Make a loop that generates num_samples camera rays and traces them
  // through the scene. Return the average Vector3D. Include adaptive sampling.
  int num_samples = 0;
  double s1 = 0, s2 = 0;
  Vector3D total;
  while (num_samples <= ns_aa) {
    num_samples++;
    Vector2D sample = gridSampler->get_sample();
    Ray ray = camera->generate_ray(((double) x + sample.x) / (double) sampleBuffer.w,
                                   ((double) y + sample.y) / (double) sampleBuffer.h);
    Vector3D radiance = est_radiance_global_illumination(ray);
    total += radiance;
    s1 += radiance.illum();
    s2 += pow(radiance.illum(), 2);
    if (num_samples % samplesPerBatch == 0) {
      // Stop sampling if pixel has converged.
      double mu = s1 / num_samples, sigma = sqrt((s2 - pow(s1, 2) / num_samples) / (num_samples - 1));
      if (CONFIDENCE_COEFF * sigma / sqrt(num_samples) <= maxTolerance * mu) {
        break;
      }
    }
  }

  sampleBuffer.update_pixel(total / num_samples, x, y);
  sampleCountBuffer[x + y * sampleBuffer.w] = num_samples;
}

void PathTracer::autofocus(Vector2D loc) {
  Ray r = camera->generate_ray(loc.x / sampleBuffer.w, loc.y / sampleBuffer.h);
  Intersection isect;

  bvh->intersect(r, &isect);

  camera->focalDistance = isect.t;
}

} // namespace CGL
