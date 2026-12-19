#pragma once

#include "Intersection.h"

/// <summary>
/// Controls whether scene intersections use BVH acceleration
/// or the original brute-force implementation.
/// </summary>
extern bool use_bvh;

/// <summary>
/// Builds the bounding volume hierarchy from the loaded
/// scene's spheres and triangles.
/// Must be called after loading the scene and before rendering.
/// </summary>
void BuildBVH();

/// <summary>
/// Finds the closest intersection between a ray and the scene
/// using the currently selected intersection method.
/// </summary>
/// <param name="ray">
/// Ray whose intersection information will be updated.
/// </param>
void IntersectScene(Ray& ray);
