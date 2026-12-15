#pragma once

#include <glm/glm.hpp>

// Scene capacity limits.
constexpr int MAX_TRIANGLES = 20000;
constexpr int MAX_SPHERES = 100;
constexpr int MAX_LIGHTS = 100;

struct Vertex
{
    double position[3]{};
    double color_diffuse[3]{};
    double color_specular[3]{};
    double normal[3]{};
    double shininess = 0.0;
};

struct Triangle
{
    Vertex v[3]{};
    glm::dvec3 tri_normal{ 0.0 };
};

struct Sphere
{
    double position[3]{};
    double color_diffuse[3]{};
    double color_specular[3]{};
    double shininess = 0.0;
    double radius = 0.0;

    glm::dvec3 GetNormal(
        const glm::dvec3& intersect_point)
    {
        return glm::dvec3(
            intersect_point.x - position[0],
            intersect_point.y - position[1],
            intersect_point.z - position[2]
        ) / radius;
    }
};

struct Light
{
    double position[3]{};
    double color[3]{};
};

// Scene data, defined in Scene.cpp.
extern Triangle triangles[MAX_TRIANGLES];
extern Sphere spheres[MAX_SPHERES];
extern Light lights[MAX_LIGHTS];

extern double ambient_light[3];

extern int num_triangles;
extern int num_spheres;
extern int num_lights;

// Shared utility.
void Arr2Vec(
    const double double_arr[],
    glm::dvec3& vec
);

// Scene loading.
int loadScene(char* path);
