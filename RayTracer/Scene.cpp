
#include "Scene.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>

#ifdef _WIN32
#define strcasecmp _stricmp
#else
#include <strings.h>
#endif

// Scene storage.
Triangle triangles[MAX_TRIANGLES];
Sphere spheres[MAX_SPHERES];
Light lights[MAX_LIGHTS];

double ambient_light[3]{};

int num_triangles = 0;
int num_spheres = 0;
int num_lights = 0;

// Shared utility.
void Arr2Vec(
    const double double_arr[],
    glm::dvec3& vec)
{
    vec = glm::dvec3(
        double_arr[0],
        double_arr[1],
        double_arr[2]
    );
}

// Move your existing scene-parsing functions
// below this point, preserving their implementations.
[[noreturn]] void scene_parse_error(const char* message)
{
    fprintf(stderr, "Scene parsing error: %s\n", message);
    exit(EXIT_FAILURE);
}

void parse_check(const char* expected, const char* found)
{
    if (strcasecmp(expected, found) != 0)
    {
        fprintf(stderr,
            "Expected '%s', found '%s'\n",
            expected, found);

        scene_parse_error("Unexpected property label.");
    }
}

void parse_label(FILE* file, const char* expected)
{
    char label[100]{};

    if (fscanf(file, " %99s", label) != 1)
    {
        scene_parse_error("Failed to read property label.");
    }

    parse_check(expected, label);
}

void parse_doubles(FILE* file, const char* check, double p[3])
{
    parse_label(file, check);

    if (fscanf(file, "%lf %lf %lf",
        &p[0], &p[1], &p[2]) != 3)
    {
        scene_parse_error("Expected three double values.");
    }

    printf("%s %lf %lf %lf\n",
        check, p[0], p[1], p[2]);
}

void parse_rad(FILE* file, double* r)
{
    parse_label(file, "rad:");

    if (fscanf(file, "%lf", r) != 1)
    {
        scene_parse_error("Invalid sphere radius.");
    }

    printf("rad: %f\n", *r);
}

void parse_shi(FILE* file, double* shi)
{
    parse_label(file, "shi:");

    if (fscanf(file, "%lf", shi) != 1)
    {
        scene_parse_error("Invalid shininess value.");
    }

    printf("shi: %f\n", *shi);
}



int loadScene(char* argv)
{
    FILE* file = fopen(argv, "r");

    if (file == nullptr)
    {
        perror(argv);
        exit(EXIT_FAILURE);
    }

    int number_of_objects = 0;
    char type[50]{};

    Triangle t{};
    Sphere s{};
    Light l{};

    if (fscanf(file, "%d", &number_of_objects) != 1 ||
        number_of_objects < 0)
    {
        scene_parse_error("Invalid number of scene objects.");
    }

    printf("number of objects: %d\n", number_of_objects);

    parse_doubles(file, "amb:", ambient_light);

    for (int i = 0; i < number_of_objects; i++)
    {

        if (fscanf(file, " %49s", type) != 1)
        {
            scene_parse_error("Failed to read object type.");
        }


        printf("%s\n", type);

        if (strcasecmp(type, "triangle") == 0)
        {
            printf("found triangle\n");
            for (int j = 0; j < 3; j++)
            {
                parse_doubles(file, "pos:", t.v[j].position);
                parse_doubles(file, "nor:", t.v[j].normal);
                parse_doubles(file, "dif:", t.v[j].color_diffuse);
                parse_doubles(file, "spe:", t.v[j].color_specular);
                parse_shi(file, &t.v[j].shininess);
            }

            //get the three vertices of the triangle
            glm::dvec3 a_vertex, b_vertex, c_vertex;

            Arr2Vec(t.v[0].position, a_vertex);
            Arr2Vec(t.v[1].position, b_vertex);
            Arr2Vec(t.v[2].position, c_vertex);

            //get the trinagle's normal
            glm::dvec3 edge1 = b_vertex - a_vertex;
            glm::dvec3 edge2 = c_vertex - a_vertex;

            glm::dvec3 normal = glm::cross(edge1, edge2);

            double normal_length_squared = glm::dot(normal, normal);
            double edge_scale =
                glm::dot(edge1, edge1) * glm::dot(edge2, edge2);

            // Reject triangles with insufficient area for stable calculations.
            if (!std::isfinite(normal_length_squared) ||
                !std::isfinite(edge_scale) ||
                edge_scale <= 0.0 ||
                normal_length_squared <= 1e-12 * edge_scale)
            {
                fprintf(stderr,
                    "Scene error: Degenerate triangle encountered.\n");

                exit(EXIT_FAILURE);
            }

            t.tri_normal = normal / std::sqrt(normal_length_squared);

            if (num_triangles == MAX_TRIANGLES)
            {
                printf("too many triangles, you should increase MAX_TRIANGLES!\n");
                exit(0);
            }
            triangles[num_triangles++] = t;
        }
        else if (strcasecmp(type, "sphere") == 0)
        {
            printf("found sphere\n");

            parse_doubles(file, "pos:", s.position);
            parse_rad(file, &s.radius);
            parse_doubles(file, "dif:", s.color_diffuse);
            parse_doubles(file, "spe:", s.color_specular);
            parse_shi(file, &s.shininess);

            if (num_spheres == MAX_SPHERES)
            {
                printf("too many spheres, you should increase MAX_SPHERES!\n");
                exit(0);
            }
            spheres[num_spheres++] = s;
        }
        else if (strcasecmp(type, "light") == 0)
        {
            printf("found light\n");
            parse_doubles(file, "pos:", l.position);
            parse_doubles(file, "col:", l.color);

            if (num_lights == MAX_LIGHTS)
            {
                printf("too many lights, you should increase MAX_LIGHTS!\n");
                exit(0);
            }
            lights[num_lights++] = l;
        }
        else
        {
            printf("unknown type in scene description:\n%s\n", type);
            exit(0);
        }
    }

    if (fclose(file) != 0)
    {
        scene_parse_error("Failed to close scene file.");
    }

    return 0;
}