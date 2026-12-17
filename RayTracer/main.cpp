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

//using namespace glm;

#define M_PI acos(-1.0)

char * filename = NULL;

//different display modes
#define MODE_DISPLAY 1
#define MODE_JPEG 2

int mode = MODE_DISPLAY;


//you may want to make these smaller for debugging purposes
//#define render_width 640
//#define render_height 480

int render_width = 640;
int render_height = 480;

constexpr int SAMPLES_PER_AXIS = 2;
constexpr int SAMPLES_PER_PIXEL =
SAMPLES_PER_AXIS * SAMPLES_PER_AXIS;

constexpr int BVH_LEAF_SIZE = 4;
constexpr double BVH_EPSILON = 1e-6;

// Toggle for benchmarking.
bool use_bvh = true;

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


void plot_pixel_display(int x, int y, unsigned char r, unsigned char g, unsigned char b);
void plot_pixel_jpeg(int x, int y, unsigned char r, unsigned char g, unsigned char b);
void plot_pixel(int x, int y, unsigned char r, unsigned char g, unsigned char b);

struct CameraSampling
{
    double min_x;
    double min_y;
    double x_step;
    double y_step;
};

struct Bounds3
{
    glm::dvec3 min{
        std::numeric_limits<double>::infinity()
    };
    glm::dvec3 max{
        -std::numeric_limits<double>::infinity()
    };
};

struct BVHPrimitive
{
    bool is_sphere = false;
    int index = 0;
    Bounds3 bounds;
    glm::dvec3 centroid{ 0.0 };
};

struct BVHNode
{
    Bounds3 bounds;
    int left = -1;
    int right = -1;

    int start = 0;
    int count = 0;
};

std::vector<BVHPrimitive> bvh_primitives;
std::vector<BVHNode> bvh_nodes;

void ExpandBounds(Bounds3& target, const Bounds3& other)
{
    target.min = glm::min(target.min, other.min);
    target.max = glm::max(target.max, other.max);
}

void ExpandBounds(Bounds3& target, const glm::dvec3& point)
{
    target.min = glm::min(target.min, point);
    target.max = glm::max(target.max, point);
}

int BuildBVHNode(int start, int end)
{
    const int node_index =
        static_cast<int>(bvh_nodes.size());

    bvh_nodes.emplace_back();

    Bounds3 bounds;
    Bounds3 centroid_bounds;

    for (int i = start; i < end; ++i)
    {
        ExpandBounds(bounds, bvh_primitives[i].bounds);
        ExpandBounds(
            centroid_bounds,
            bvh_primitives[i].centroid
        );
    }

    bvh_nodes[node_index].bounds = bounds;

    const int count = end - start;
    const glm::dvec3 extent =
        centroid_bounds.max - centroid_bounds.min;

    int axis = 0;

    if (extent.y > extent.x)
        axis = 1;

    if (extent.z > extent[axis])
        axis = 2;

    // Stop splitting at small leaves or when
    // all centroids coincide.
    if (count <= BVH_LEAF_SIZE ||
        extent[axis] <= 1e-12)
    {
        bvh_nodes[node_index].start = start;
        bvh_nodes[node_index].count = count;
        return node_index;
    }

    const int middle = start + count / 2;

    std::nth_element(
        bvh_primitives.begin() + start,
        bvh_primitives.begin() + middle,
        bvh_primitives.begin() + end,
        [axis](const BVHPrimitive& a,
            const BVHPrimitive& b)
        {
            return a.centroid[axis] < b.centroid[axis];
        }
    );

    const int left = BuildBVHNode(start, middle);
    const int right = BuildBVHNode(middle, end);

    // Use the index rather than retaining a
    // reference that vector reallocation could invalidate.
    bvh_nodes[node_index].left = left;
    bvh_nodes[node_index].right = right;

    return node_index;
}

void BuildBVH()
{
    bvh_primitives.clear();
    bvh_nodes.clear();

    bvh_primitives.reserve(
        static_cast<std::size_t>(num_triangles) +
        num_spheres
    );

    // Add spheres.
    for (int i = 0; i < num_spheres; ++i)
    {
        glm::dvec3 center;
        Arr2Vec(spheres[i].position, center);

        const glm::dvec3 radius(spheres[i].radius);

        BVHPrimitive primitive;
        primitive.is_sphere = true;
        primitive.index = i;
        primitive.bounds.min = center - radius;
        primitive.bounds.max = center + radius;
        primitive.centroid = center;

        bvh_primitives.push_back(primitive);
    }

    // Add triangles.
    for (int i = 0; i < num_triangles; ++i)
    {
        glm::dvec3 a, b, c;

        Arr2Vec(triangles[i].v[0].position, a);
        Arr2Vec(triangles[i].v[1].position, b);
        Arr2Vec(triangles[i].v[2].position, c);

        BVHPrimitive primitive;
        primitive.is_sphere = false;
        primitive.index = i;

        primitive.bounds.min =
            glm::min(a, glm::min(b, c));

        primitive.bounds.max =
            glm::max(a, glm::max(b, c));

        primitive.centroid = (a + b + c) / 3.0;

        bvh_primitives.push_back(primitive);
    }

    if (!bvh_primitives.empty())
    {
        BuildBVHNode(
            0,
            static_cast<int>(bvh_primitives.size())
        );
    }

    std::cout << "BVH built with "
        << bvh_primitives.size()
        << " primitives and "
        << bvh_nodes.size()
        << " nodes.\n";
}


bool IntersectBounds(
    const Bounds3& bounds,
    const Ray& ray,
    double max_distance)
{
    double t_min = BVH_EPSILON;
    double t_max = max_distance;

    for (int axis = 0; axis < 3; ++axis)
    {
        const double origin = ray.ray_origin[axis];
        const double direction = ray.ray_direction[axis];

        if (std::abs(direction) < 1e-12)
        {
            if (origin < bounds.min[axis] ||
                origin > bounds.max[axis])
            {
                return false;
            }

            continue;
        }

        double t1 =
            (bounds.min[axis] - origin) / direction;

        double t2 =
            (bounds.max[axis] - origin) / direction;

        if (t1 > t2)
            std::swap(t1, t2);

        t_min = std::max(t_min, t1);
        t_max = std::min(t_max, t2);

        if (t_min > t_max)
            return false;
    }

    return true;
}


void IntersectBVHPrimitive(
    const BVHPrimitive& primitive,
    Ray& ray)
{
    if (primitive.is_sphere)
    {
        Sphere* sphere = &spheres[primitive.index];

        glm::dvec3 center;
        Arr2Vec(sphere->position, center);

        const glm::dvec3 oc = ray.ray_origin - center;

        // Ray directions are normalized.
        const double half_b =
            glm::dot(oc, ray.ray_direction);

        const double c =
            glm::dot(oc, oc) -
            sphere->radius * sphere->radius;

        const double discriminant =
            half_b * half_b - c;

        if (discriminant < 0.0)
            return;

        const double root = std::sqrt(discriminant);

        double t = -half_b - root;

        if (t <= BVH_EPSILON)
            t = -half_b + root;

        if (t <= BVH_EPSILON)
            return;

        if (ray.t_val > 0.0 && t >= ray.t_val)
            return;

        ray.t_val = t;
        ray.sph_intersect = sphere;
        ray.tri_intersect = nullptr;
    }
    else
    {
        Triangle* triangle =
            &triangles[primitive.index];

        glm::dvec3 a;
        Arr2Vec(triangle->v[0].position, a);

        const double denominator =
            glm::dot(
                triangle->tri_normal,
                ray.ray_direction
            );

        if (std::abs(denominator) <= 1e-12)
            return;

        const double t =
            glm::dot(
                triangle->tri_normal,
                a - ray.ray_origin
            ) / denominator;

        if (t <= BVH_EPSILON)
            return;

        if (ray.t_val > 0.0 && t >= ray.t_val)
            return;

        const glm::dvec3 point =
            ray.ray_origin + t * ray.ray_direction;

        if (!DoesRayIntersectTriangle(
            triangle, point - a))
        {
            return;
        }

        ray.t_val = t;
        ray.tri_intersect = triangle;
        ray.sph_intersect = nullptr;
    }

    ray.intersect_point =
        ray.ray_origin +
        ray.t_val * ray.ray_direction;
}

void IntersectBVH(Ray& ray)
{
    if (bvh_nodes.empty())
        return;

    // Median splitting keeps this tree shallow
    // for our current scene limits.
    std::array<int, 64> stack{};
    int stack_size = 0;

    stack[stack_size++] = 0;

    while (stack_size > 0)
    {
        const int node_index = stack[--stack_size];
        const BVHNode& node = bvh_nodes[node_index];

        const double max_distance =
            ray.t_val > 0.0
            ? ray.t_val
            : std::numeric_limits<double>::infinity();

        if (!IntersectBounds(
            node.bounds, ray, max_distance))
        {
            continue;
        }

        // Leaf: test its actual primitives.
        if (node.left == -1 && node.right == -1)
        {
            for (int i = 0; i < node.count; ++i)
            {
                IntersectBVHPrimitive(
                    bvh_primitives[node.start + i],
                    ray
                );
            }
        }
        else
        {
            // Process children using the same stack.
            if (node.left != -1)
                stack[stack_size++] = node.left;

            if (node.right != -1)
                stack[stack_size++] = node.right;
        }
    }
}

void IntersectScene(Ray& ray)
{
    if (use_bvh)
    {
        IntersectBVH(ray);
    }
    else
    {
        RayIntersectTriangle(nullptr, ray);
        RayIntersectSphere(nullptr, ray);
    }
}


//ray data structure
//std::vector<std::vector<Ray>> all_rays;

//const float aspect_ratio = static_cast<float>(render_width) / render_height;

//unsigned char buffer[render_height][render_width][3];
std::vector<unsigned char> buffer;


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




/// <summary>
/// Iterate through all light sources, firing shadow rays from points of intersection on
/// the ray
/// </summary>
/// <param name="curr_ray"></param>
void GetShadowRay(Ray& curr_ray) 
{
    for (int i = 0; i < num_lights; i++) 
    {
        Light* curr_light = &lights[i];

        // shadow ray will only be cast when intersection took place
        if (curr_ray.sph_intersect != nullptr || curr_ray.tri_intersect != nullptr) {

            constexpr double SHADOW_EPSILON = 1e-4;

            glm::dvec3 light_pos;
            Arr2Vec(curr_light->position, light_pos);

            // Calculate the vector from the surface to the light.
            glm::dvec3 to_light = light_pos - curr_ray.intersect_point;
            double light_distance = glm::length(to_light);

            // Avoid normalizing a zero-length vector.
            if (light_distance <= SHADOW_EPSILON)
            {
                continue;
            }

            glm::dvec3 light_direction = to_light / light_distance;

            // Move the shadow ray origin slightly toward the light.
            glm::dvec3 shadow_origin =
                curr_ray.intersect_point + light_direction * SHADOW_EPSILON;

            Ray curr_shadow(shadow_origin, light_direction);

            // Test all objects, including the original intersected object.
            //RayIntersectSwphere(nullptr, curr_shadow);
            //RayIntersectTriangle(nullptr, curr_shadow);
            IntersectScene(curr_shadow);

            // An object only casts a shadow if it lies between
            // the surface and the light source.
            bool is_occluded =
                (curr_shadow.sph_intersect != nullptr ||
                    curr_shadow.tri_intersect != nullptr) &&
                curr_shadow.t_val < light_distance - SHADOW_EPSILON;

            //else there is no intersection and thus 
            // there must be phong lighting
            if (!is_occluded)
            {
                glm::dvec3 k_dif, k_spec, norm, reflect, image_plane, light_color, light_vec(curr_shadow.ray_direction);

                double alpha = 0.0f;

                Arr2Vec(curr_light->color, light_color);

                image_plane = -1.0 * curr_ray.ray_direction;

                //sphere
                if (curr_ray.sph_intersect != nullptr) 
                {
                    Arr2Vec(curr_ray.sph_intersect->color_diffuse, k_dif);
                    Arr2Vec(curr_ray.sph_intersect->color_specular, k_spec);

                    alpha = curr_ray.sph_intersect->shininess;

                    norm = curr_ray.sph_intersect->GetNormal(curr_ray.intersect_point);
                }

                //triangle
                else if (curr_ray.tri_intersect != nullptr) 
                {
                    Triangle* triangle = curr_ray.tri_intersect;

                    Vertex vertices[3] = {triangle->v[0], triangle->v[1], triangle->v[2]};

                    glm::dvec3 a_norm, b_norm, c_norm, a_diff, b_diff, c_diff, a_spec, b_spec, c_spec, bary_c_val;;

                    Arr2Vec(vertices[0].normal, a_norm);
                    Arr2Vec(vertices[1].normal, b_norm);
                    Arr2Vec(vertices[2].normal, c_norm);
                    Arr2Vec(vertices[0].color_diffuse, a_diff);
                    Arr2Vec(vertices[1].color_diffuse, b_diff);
                    Arr2Vec(vertices[2].color_diffuse, c_diff);
                    Arr2Vec(vertices[0].color_specular, a_spec);
                    Arr2Vec(vertices[1].color_specular, b_spec);
                    Arr2Vec(vertices[2].color_specular, c_spec);
                        
                    if (!GetBarycentricVal(
                        *triangle,
                        curr_ray.intersect_point,
                        bary_c_val))
                    {
                        continue;
                    }

                    alpha = vertices[0].shininess * bary_c_val.x + 
                            vertices[1].shininess * bary_c_val.y + 
                            vertices[2].shininess * bary_c_val.z;

                    norm = normalize(a_norm * bary_c_val.x + b_norm * bary_c_val.y + c_norm * bary_c_val.z);

                    k_dif = a_diff * bary_c_val.x + b_diff * bary_c_val.y + c_diff * bary_c_val.z;
                    k_spec = a_spec * bary_c_val.x + b_spec * bary_c_val.y + c_spec * bary_c_val.z;
                }

                double light_d_norm = dot(light_vec, norm);

                reflect = -1.0 * glm::reflect(light_vec, norm);

                double reflect_d_image = dot(reflect, image_plane);

                //clamping section
                if (reflect_d_image < 0)
                {
                    reflect_d_image = 0;
                }

                if (light_d_norm < 0)
                {
                    light_d_norm = 0;
                }

                //color calculation section
                curr_ray.ray_color.r += light_color.x * (k_dif.x * (light_d_norm) + k_spec.x * pow(reflect_d_image, alpha)) * 255.0;
                curr_ray.ray_color.g += light_color.y * (k_dif.y * (light_d_norm) + k_spec.y * pow(reflect_d_image, alpha)) * 255.0;
                curr_ray.ray_color.b += light_color.z * (k_dif.z * (light_d_norm) + k_spec.z * pow(reflect_d_image, alpha)) * 255.0;
            }
        }
    }
}



glm::dvec3 RenderPixel(
    int x,
    int y,
    const CameraSampling& camera)
{
    glm::dvec3 accumulated_color(0.0);

    const glm::dvec3 ambient_color(
        255.0 * ambient_light[0],
        255.0 * ambient_light[1],
        255.0 * ambient_light[2]
    );

    for (int sx = 0; sx < SAMPLES_PER_AXIS; ++sx)
    {
        for (int sy = 0; sy < SAMPLES_PER_AXIS; ++sy)
        {
            const double offset_x =
                (sx + 0.5) / SAMPLES_PER_AXIS;

            const double offset_y =
                (sy + 0.5) / SAMPLES_PER_AXIS;

            const double sample_x =
                camera.min_x +
                (x + offset_x) * camera.x_step;

            const double sample_y =
                camera.min_y +
                (y + offset_y) * camera.y_step;

            const glm::dvec3 direction(
                sample_x, sample_y, -1.0
            );

            Ray sample_ray(zero_vector, direction);

            //RayIntersectTriangle(nullptr, sample_ray);
            //RayIntersectSwphere(nullptr, sample_ray);

            IntersectScene(sample_ray);

            glm::dvec3 sample_color(255.0);

            if (sample_ray.tri_intersect != nullptr ||
                sample_ray.sph_intersect != nullptr)
            {
                GetShadowRay(sample_ray);

                sample_color =
                    sample_ray.ray_color + ambient_color;
            }

            accumulated_color += sample_color;
        }
    }

    glm::dvec3 final_color =
        accumulated_color /
        static_cast<double>(SAMPLES_PER_PIXEL);

    return glm::clamp(
        final_color,
        glm::dvec3(0.0),
        glm::dvec3(255.0)
    );
}


//MODIFY THIS FUNCTION

void draw_scene()
{
    const auto start_time =
        std::chrono::steady_clock::now();

    // Camera settings.
    const double pi = std::acos(-1.0);

    const double tan_half_fov =
        std::tan((fov / 2.0) * (pi / 180.0));

    const double aspect_ratio =
        static_cast<double>(render_width) / render_height;

    const CameraSampling camera{
        -tan_half_fov * aspect_ratio,
        -tan_half_fov,
        (2.0 * tan_half_fov * aspect_ratio) / render_width,
        (2.0 * tan_half_fov) / render_height
    };

    // Select the number of rendering threads.
    unsigned int available_threads =
        std::thread::hardware_concurrency();

    if (available_threads == 0)
    {
        available_threads = 4;
    }

    const unsigned int requested_threads =
        (render_thread_count == 0)
        ? available_threads
        : render_thread_count;

    const unsigned int thread_count =
        std::min(
            requested_threads,
            static_cast<unsigned int>(render_height)
        );

    // Workers dynamically claim the next unrendered row.
    std::atomic<int> next_row{ 0 };

    auto render_worker = [&]()
        {
            while (true)
            {
                const int y =
                    next_row.fetch_add(
                        1, std::memory_order_relaxed
                    );

                if (y >= render_height)
                {
                    break;
                }

                for (int x = 0; x < render_width; ++x)
                {
                    const glm::dvec3 color =
                        RenderPixel(x, y, camera);

                    const std::size_t index =
                        (static_cast<std::size_t>(y) *
                            render_width + x) * 3;

                    buffer[index] =
                        static_cast<unsigned char>(color.r);

                    buffer[index + 1] =
                        static_cast<unsigned char>(color.g);

                    buffer[index + 2] =
                        static_cast<unsigned char>(color.b);
                }
            }
        };

    // Launch worker threads.
    std::vector<std::thread> workers;
    workers.reserve(thread_count);

    for (unsigned int i = 0; i < thread_count; ++i)
    {
        workers.emplace_back(render_worker);
    }

    // Wait for every worker to finish.
    for (std::thread& worker : workers)
    {
        worker.join();
    }

    const auto end_time =
        std::chrono::steady_clock::now();

    const std::chrono::duration<double> elapsed =
        end_time - start_time;

    std::cout
        << "Raytracing completed in "
        << elapsed.count()
        << " seconds using "
        << thread_count
        << " threads.\n";

    // Display the finished image on the main thread.
    glPointSize(1.0f);
    glBegin(GL_POINTS);

    for (int y = 0; y < render_height; ++y)
    {
        for (int x = 0; x < render_width; ++x)
        {
            const std::size_t index =
                (static_cast<std::size_t>(y) *
                    render_width + x) * 3;

            plot_pixel_display(
                x, y,
                buffer[index],
                buffer[index + 1],
                buffer[index + 2]
            );
        }
    }

    glEnd();
    glFlush();

    std::cout << "Image displayed successfully.\n";
}


void plot_pixel_display(int x, int y, unsigned char r, unsigned char g, unsigned char b)
{
  glColor3f(((float)r) / 255.0f, ((float)g) / 255.0f, ((float)b) / 255.0f);
  glVertex2i(x,y);
}

void plot_pixel_jpeg(
    int x, int y,
    unsigned char r,
    unsigned char g,
    unsigned char b)
{
    const std::size_t index =
        (static_cast<std::size_t>(y) * render_width + x) * 3;

    buffer[index] = r;
    buffer[index + 1] = g;
    buffer[index + 2] = b;
}

void plot_pixel(int x, int y, unsigned char r, unsigned char g, unsigned char b)
{
  plot_pixel_display(x,y,r,g,b);
  if(mode == MODE_JPEG)
    plot_pixel_jpeg(x,y,r,g,b);
}

void save_jpg()
{
  printf("Saving JPEG file: %s\n", filename);

  //ImageIO img(render_width, render_height, 3, &buffer[0][0][0]);
  ImageIO img(render_width, render_height, 3, buffer.data());
  if (img.save(filename, ImageIO::FORMAT_JPEG) != ImageIO::OK)
    printf("Error in Saving\n");
  else 
    printf("File saved Successfully\n");
}

//void parse_check(const char *expected, char *found)
//{
//  if(strcasecmp(expected,found))
//  {
//    printf("Expected '%s ' found '%s '\n", expected, found);
//    printf("Parse error, abnormal abortion\n");
//    exit(0);
//  }
//}
//
//void parse_doubles(FILE* file, const char *check, double p[3])
//{
//  char str[100];
//
//  if (fscanf(file, "%s", str) != 1)
//  {
//      fprintf(stderr, "Error: Expected one number.\n");
//      exit(EXIT_FAILURE);
//  }
//
//  parse_check(check,str);
//
//  if (fscanf(file, "%lf %lf %lf", &p[0], &p[1], &p[2]) != 3)
//  {
//      fprintf(stderr, "Error: Expected three numbers.\n");
//      exit(EXIT_FAILURE);
//  }
//
//  if (fscanf(file, "%s", str) != 1)
//  {
//      fprintf(stderr, "Error: Expected one number.\n");
//      exit(EXIT_FAILURE);
//  }
//  
//  printf("%s %lf %lf %lf\n",check,p[0],p[1],p[2]);
//}
//
//void parse_rad(FILE *file, double *r)
//{
//  char str[100];
//  fscanf(file,"%s",str);
//  parse_check("rad:",str);
//  fscanf(file,"%lf",r);
//  printf("rad: %f\n",*r);
//}
//
//void parse_shi(FILE *file, double *shi)
//{
//  char s[100];
//  fscanf(file,"%s",s);
//  parse_check("shi:",s);
//  fscanf(file,"%lf",shi);
//  printf("shi: %f\n",*shi);
//}



void display()
{
}

void init()
{
  glMatrixMode(GL_PROJECTION);
  glOrtho(0,render_width,0,render_height,1,-1);
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();

  glClearColor(0,0,0,0);
  glClear(GL_COLOR_BUFFER_BIT);

  //InitRays();

}

void idle()
{
  //hack to make it only draw once
  static int once=0;
  if(!once)
  {
    draw_scene();
    if(mode == MODE_JPEG)
      save_jpg();
  }
  once=1;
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

    buffer.resize(
        static_cast<std::size_t>(render_width) *
        render_height * 3
    );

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