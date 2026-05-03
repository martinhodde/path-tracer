# Path Tracer

A [physically-based renderer](https://en.wikipedia.org/wiki/Physically_based_rendering)
that estimates [global illumination](https://en.wikipedia.org/wiki/Global_illumination)
with [Monte Carlo path tracing](https://en.wikipedia.org/wiki/Path_tracing).
Uses a [BVH](https://en.wikipedia.org/wiki/Bounding_volume_hierarchy) to
accelerate intersection tests,
[importance sampling](https://en.wikipedia.org/wiki/Importance_sampling) for
direct lighting, and Russian roulette for unbiased termination. Materials
include diffuse, mirror, glass, and microfacet
[BSDFs](https://en.wikipedia.org/wiki/Bidirectional_scattering_distribution_function).
Lights include area, point, directional, and HDR
[environment maps](https://en.wikipedia.org/wiki/Reflection_mapping).

Full writeup: [martinhodde.com/projects/path-tracer](https://martinhodde.com/projects/path-tracer/)

## Build

Third-party dependencies (CGL, GLEW, GLFW, Dear ImGui) are vendored under
`CGL/` and `src/imgui/`. System dependencies vary by platform:

- **Debian/Ubuntu:**
  `sudo apt install cmake build-essential xorg-dev libgl-dev libglu1-mesa-dev libfreetype-dev`
- **macOS:** Xcode Command Line Tools (`xcode-select --install`) plus
  `brew install cmake freetype`. Cocoa replaces X11, so no `xorg-dev`
  equivalent is needed.
- **Windows:** Visual Studio with the *Desktop development with C++*
  workload provides the compiler and CMake. Install freetype via
  `vcpkg install freetype`. Build steps below were only verified on Linux.

Then:

```
cmake -B build && cmake --build build
```

## Run

```
./build/pathtracer [options] <dae-file>
```

Flags:

- `-s <int>` camera rays per pixel
- `-l <int>` samples per area light
- `-m <int>` max ray depth
- `-t <int>` render threads
- `-H` use uniform hemisphere sampling for direct lighting instead of the
  default importance sampling, covering the comparison in
  *Direct Illumination*
- `-a <samples-per-batch> <tolerance>` enables *Adaptive Sampling*
- `-e <exr>` environment map for image-based lighting
- `-b <float>` / `-d <float>` thin-lens aperture / focal distance
- `-f <png>` and `-r <width> <height>` render headlessly straight to a PNG

Scenes in `dae/sky/` cover the materials sections of the writeup:

- `CBspheres_lambertian.dae`: pure diffuse, the baseline for
  *Direct Illumination* and *Global Illumination*
- `CBbunny.dae`, `CBlucy.dae`, `CBdragon.dae`: additional diffuse meshes
- `CBspheres.dae`: *Mirror and Glass Materials*
- `CBspheres_microfacet_al_ag.dae`,
  `CBdragon_microfacet_au.dae`,
  `CBbunny_microfacet_cu.dae`: *Microfacet Material*

Example:

```
./build/pathtracer -t 8 -s 256 -l 4 -m 5 dae/sky/CBspheres_lambertian.dae
```
