# C++ Ray Tracer

A multithreaded CPU-based raytracer developed in C++, featuring Phong illumination, supersampling anti-aliasing, and Bounding Volume Hierarchy (BVH) acceleration.

Originally developed for a computer graphics course at the University of Southern California, the project has since been expanded and optimized to improve rendering quality, computational performance, and code organization.

## Rendered Scenes

### Toy Scene
![Toy Scene](screenshots/toy.jpg)

### Snowman Scene
![Snowman Scene](screenshots/snow.jpg)

### Spheres Scene
![SIGGRAPH Scene](screenshots/spheres.jpg)


## Supersampling Anti-Aliasing

The renderer was upgraded from one primary ray per pixel to supersampling anti-aliasing using a 2×2 sampling grid (4 samples per pixel).

<table>
  <tr>
    <th>Before (1 spp)</th>
    <th>After (4 spp)</th>
  </tr>
  <tr>
    <td><img src="screenshots/toy.jpg" alt="Toy scene before anti-aliasing"></td>
    <td><img src="screenshots/toyBHV-Auto.jpg" alt="Toy scene after anti-aliasing"></td>
  </tr>
    <tr>
    <td><img src="screenshots/siggraph.jpg" alt="Toy scene before anti-aliasing"></td>
    <td><img src="screenshots/siggraph-4ssp.jpg" alt="Toy scene after anti-aliasing"></td>
  </tr>
</table>

The 4-sample render reduces visible stair-stepping along silhouettes and geometry edges while preserving the same scene, lighting, and shading model.

## Features

**Raytracing and Lighting**
- Analytical ray–sphere and ray–triangle intersections
- Phong illumination with diffuse and specular shading
- Multiple light sources and shadow rays
- Barycentric interpolation of triangle normals and material properties
- Numerical safeguards for intersections and degenerate geometry

**Image Quality**
- Supersampling anti-aliasing using multiple rays per pixel
- Configurable rendering resolution
- JPEG image export and OpenGL display

**Performance**
- Multithreaded CPU rendering using `std::thread`
- Dynamic row scheduling using atomic operations
- Bounding Volume Hierarchy acceleration for spheres and triangles
- BVH traversal for primary and shadow rays
- Brute-force intersection mode for performance comparisons

**Architecture**
- Separate modules for scene management, intersection mathematics, BVH acceleration, and rendering
- Custom scene-file parser
- Shared read-only scene data during parallel rendering

## Performance Benchmarks

The optimized renderer was benchmarked on the Toy scene using brute-force intersection testing, BVH acceleration, and multithreaded rendering.

![Benchmark chart](screenshots/toy-benchmark-chart.png)

### Toy Scene Benchmark Results

| Configuration | Render Time |
|---|---:|
| Brute-force, 1 thread | 7.41349 s |
| BVH, 1 thread | 1.22440 s |
| Brute-force, automatic threads | 0.62268 s |
| BVH, automatic threads | 0.126411 s |

**Measured improvements**
- BVH acceleration with one thread: **6.05× speedup**
- BVH acceleration with automatic threading: **4.93× speedup**
- Combined BVH and multithreading versus single-threaded brute force: **58.65× speedup**

These measurements represent the raytracing phase and exclude BVH construction, OpenGL display, and JPEG encoding. Results depend on the scene, rendering settings, hardware, and system load.

Single-threaded and multithreaded rendering were also verified to produce identical JPEG hashes in a separate Snow scene test.

## Project Structure

The source code is divided into modules with distinct responsibilities:

| Module | Responsibility |
|---|---|
| `main.cpp` | Command-line arguments and application initialization |
| `Scene.h / Scene.cpp` | Scene geometry, materials, and file parsing |
| `Intersection.h / Intersection.cpp` | Ray intersection calculations and barycentric mathematics |
| `BVH.h / BVH.cpp` | Bounding box construction and BVH traversal |
| `Renderer.h / Renderer.cpp` | Lighting, supersampling, multithreaded rendering, and image output |

## Technologies

- C++
- C++ Standard Library (`std::thread`, `std::atomic`, `std::vector`)
- OpenGL / FreeGLUT
- GLM (OpenGL Mathematics)
- GLEW
- libjpeg / ImageIO
- Visual Studio 2022

## Building and Running

### Requirements

- Windows
- Visual Studio 2022 with Desktop development with C++
- The project dependencies included in `external/`

### Build Instructions

1. Clone the repository.
2. Open `RayTracer/RayTracer.sln` in Visual Studio 2022.
3. Select the **Release** configuration and **Win32** platform.
4. Build the solution.
5. Under **Project Properties → Debugging**, configure the working directory as `$(ProjectDir)` and provide your scene-file arguments.

### Usage

The application accepts an input scene, an optional JPEG output filename, and optional custom dimensions.

Default rendering:

`RayTracer.exe snow.scene`

Render and save a JPEG:

`RayTracer.exe snow.scene output.jpg`

Render at a custom resolution:

`RayTracer.exe snow.scene output.jpg 1280 960`

The application displays the resulting image through OpenGL and optionally exports it as a JPEG.

## Project Background and Attribution

This project originated as a computer graphics assignment at the University of Southern California and used university-provided starter code and supporting libraries.

The ray-intersection and shading implementation was developed for the original assignment. Subsequent improvements included intersection robustness, shadow precision, configurable resolution, anti-aliasing, multithreaded rendering, BVH acceleration, and modular code organization.

Third-party components, including FreeGLUT, GLEW, GLM, and libjpeg, remain subject to their respective licenses and attribution requirements.
