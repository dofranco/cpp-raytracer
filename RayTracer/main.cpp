/* **************************
 * Raytracer
 * Name: Daniel Franco danielofranco84@gmail.com
 * *************************
*/

#ifdef WIN32
  #include <windows.h>
#endif

#if defined(WIN32) || defined(linux)
  #include <GL/gl.h>
  #include <GL/glut.h>
#elif defined(__APPLE__)
  #include <OpenGL/gl.h>
  #include <GLUT/glut.h>
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef WIN32
  #define strcasecmp _stricmp
#endif

#include <imageIO.h>

#include <math.h>
#include <glm/glm.hpp>
#include <cmath>
#include <iostream>
#include <vector>
#include <cstdlib>

#include <thread>
#include <atomic>
#include <chrono>
#include <algorithm>

#include <limits>
#include <numeric>
#include <array>

#include "Scene.h"
#include "Intersection.h"
#include "BVH.h"
#include "Renderer.h"

//using namespace glm;
#define M_PI std::acos(-1.0)

char* filename = nullptr;

int mode = MODE_DISPLAY;

//you may want to make these smaller for debugging purposes
//#define render_width 640
//#define render_height 480

int render_width = 640;
int render_height = 480;

/*
Value	Behavior
0	    Automatically detect available CPU threads
1	    Force single - threaded rendering
2	    Use two rendering threads
4	    Use four rendering threads
*/
unsigned int render_thread_count = 0;


//the field of view of the camera
#define fov 60.0

//glm::dvec3 zero_vector = { 0.0, 0.0, 0.0 };
glm::dvec3 zero_vector{ 0.0 };

/// <summary>
/// Initalizes the ray data structure and fills in all arrays with correct direction
/// </summary>
void InitRays()
{
    const double aspect_ratio =
        static_cast<double>(render_width) / render_height;

    //initialize the rays
    //all_rays.resize(render_width);

    for (int i = 0; i < render_width; i++)
    {
        //all_rays[i].resize(render_height);
    }

    double x_inc, y_inc, x_shift, y_shift;

    //screen calculations
    double tan_val = tan((fov / 2.0) * (M_PI / 180.0));
    double max_x_val = tan_val * aspect_ratio;
    double max_y_val = tan_val;
    double min_x_val = tan_val * -aspect_ratio;
    double min_y_val = -tan_val;

    //set up increment values
    x_inc = (max_x_val - min_x_val) / static_cast<float>(render_width);
    y_inc = (max_y_val - min_y_val) / static_cast<float>(render_height);

    x_shift = min_x_val;
    y_shift = min_y_val;

    // fill in all rays with appropriate direction vectors
    for (int x = 0; x < render_width; ++x) {
        for (int y = 0; y < render_height; ++y) {
            //all_rays[x][y].Set_Ray(zero_vector, glm::dvec3((x * x_inc) + min_x_val, (y * y_inc) + min_y_val, -1.0f));
            y_shift = y_shift + y_inc;
        }
        y_shift = min_y_val;
        x_shift = x_shift + x_inc;
    }
}

int ParseDimension(const char* text)
{
    char* end = nullptr;
    const long value = std::strtol(text, &end, 10);

    if (text == end || *end != '\0' ||
        value <= 0 || value > 4096)
    {
        fprintf(stderr,
            "Invalid dimension: %s (must be 1-4096)\n",
            text);
        exit(EXIT_FAILURE);
    }

    return static_cast<int>(value);
}

int main(int argc, char** argv)
{
    if (argc != 2 && argc != 3 &&
        argc != 4 && argc != 5)
    {
        fprintf(stderr,
            "Usage: %s <scene> [output.jpg] [width height]\n",
            argv[0]);
        return EXIT_FAILURE;
    }

    // Optional JPEG output.
    if (argc == 3 || argc == 5)
    {
        mode = MODE_JPEG;
        filename = argv[2];
    }

    // Optional custom resolution.
    if (argc == 4 || argc == 5)
    {
        const int first_dimension = (argc == 4) ? 2 : 3;

        render_width = ParseDimension(argv[first_dimension]);
        render_height = ParseDimension(argv[first_dimension + 1]);
    }

    // Keep memory usage within reasonable limits.
    constexpr long long MAX_PIXELS = 4000000;

    if (static_cast<long long>(render_width) *
        render_height > MAX_PIXELS)
    {
        fprintf(stderr,
            "Resolution exceeds the 4-million-pixel limit.\n");
        return EXIT_FAILURE;
    }

    // Allocate the renderer's output buffer.
    PrepareRenderBuffer();

    // Give GLUT only the executable argument.
    int glut_argc = 1;
    glutInit(&glut_argc, argv);

    loadScene(argv[1]);

    BuildBVH();

    glutInitDisplayMode(GLUT_RGBA | GLUT_SINGLE);
    glutInitWindowPosition(0, 0);
    glutInitWindowSize(render_width, render_height);

    glutCreateWindow("Ray Tracer");

#ifdef __APPLE__
    glutReshapeWindow(render_width - 1, render_height - 1);
#endif

    glutDisplayFunc(display);
    glutIdleFunc(idle);

    init();
    glutMainLoop();

    return EXIT_SUCCESS;
}