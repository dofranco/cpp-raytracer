#pragma once

#include "Scene.h"
#include <glm/glm.hpp>

// Represents a ray and its closest intersection.
struct Ray
{
    glm::dvec3 ray_origin{ 0.0 };
    glm::dvec3 ray_direction{ 0.0 };
    glm::dvec3 intersect_point{ -1.0 };
    glm::dvec3 ray_color{ 0.0 };

    Triangle* tri_intersect = nullptr;
    Sphere* sph_intersect = nullptr;

    double t_val = 0.0;

    Ray() = default;

    Ray(glm::dvec3 in_orig, glm::dvec3 in_dir)
        : ray_origin(in_orig),
        ray_direction(glm::normalize(in_dir))
    {
    }

    void Set_Ray(glm::dvec3 origin_set,
        glm::dvec3 dir_set)
    {
        ray_origin = origin_set;
        ray_direction = glm::normalize(dir_set);
    }
};

// Triangle containment using barycentric coordinates.
bool DoesRayIntersectTriangle(
    const Triangle* tri_check,
    glm::dvec3 point_to_check
);

// Calculate barycentric interpolation weights.
bool GetBarycentricVal(
    const Triangle& triangle,
    const glm::dvec3 curr_point,
    glm::dvec3& bary_c_val
);

// Find the nearest triangle intersection.
void RayIntersectTriangle(
    const Triangle* in_triangle,
    Ray& curr_ray
);

// Find the nearest sphere intersection.
void RayIntersectSphere(
    const Sphere* in_sphere,
    Ray& curr_ray
);
