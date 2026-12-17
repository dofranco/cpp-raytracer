
#include "Intersection.h"

#include <cmath>
#include <algorithm>


/// <summary>
/// Determines whether a point lies within or on the boundary of a triangle
/// using barycentric coordinates.
/// </summary>
/// <param name="tri_check">The triangle to test.</param>
/// <param name="point_to_check">
/// The point expressed relative to the triangle's first vertex.
/// </param>
/// <returns>
/// True if the point lies within the triangle or on its boundary;
/// otherwise, false. Degenerate triangles are rejected.
/// </returns>
bool DoesRayIntersectTriangle(const Triangle* tri_check, glm::dvec3 point_to_check)
{
    constexpr double DEGENERATE_EPSILON = 1e-12;
    constexpr double EDGE_EPSILON = 1e-10;

    glm::dvec3 a_vertex, b_vertex, c_vertex;

    Arr2Vec(tri_check->v[0].position, a_vertex);
    Arr2Vec(tri_check->v[1].position, b_vertex);
    Arr2Vec(tri_check->v[2].position, c_vertex);

    // Construct two edges originating from the first vertex.
    glm::dvec3 first_vector = c_vertex - a_vertex;
    glm::dvec3 second_vector = b_vertex - a_vertex;

    // Compute the dot products for the barycentric calculation.
    double first_d_point = dot(first_vector, point_to_check);
    double second_d_point = dot(second_vector, point_to_check);
    double first_d_first = dot(first_vector, first_vector);
    double first_d_second = dot(first_vector, second_vector);
    double second_d_second = dot(second_vector, second_vector);

    double denominator =
        first_d_first * second_d_second -
        first_d_second * first_d_second;

    // Reject degenerate or nearly degenerate triangles.
    // The relative tolerance accounts for the lengths of the edges.
    double scale = first_d_first * second_d_second;

    if (!std::isfinite(denominator) ||
        scale <= 0.0 ||
        denominator <= DEGENERATE_EPSILON * scale)
    {
        return false;
    }

    // Calculate the barycentric coordinates.
    double a_val =
        (second_d_second * first_d_point -
            first_d_second * second_d_point) / denominator;

    double b_val =
        (first_d_first * second_d_point -
            first_d_second * first_d_point) / denominator;

    // Include points on triangle boundaries, allowing a small
    // tolerance for floating-point rounding errors.
    return a_val >= -EDGE_EPSILON &&
        b_val >= -EDGE_EPSILON &&
        a_val + b_val <= 1.0 + EDGE_EPSILON;
}


/// <summary>
/// Calculates the barycentric coordinates of a point relative to a triangle.
/// These weights are used to interpolate vertex normals, colors, and
/// material properties.
/// </summary>
/// <param name="triangle">The triangle containing the point.</param>
/// <param name="curr_point">The point in world coordinates.</param>
/// <param name="bary_c_val">
/// Receives the barycentric weights corresponding to the three vertices.
/// </param>
/// <returns>
/// True if the coordinates were calculated successfully;
/// false if the triangle is degenerate.
/// </returns>
bool GetBarycentricVal(
    const Triangle& triangle,
    const glm::dvec3 curr_point,
    glm::dvec3& bary_c_val)
{
    constexpr double DEGENERATE_EPSILON = 1e-12;

    bary_c_val = glm::dvec3(0.0);

    glm::dvec3 a_vert, b_vert, c_vert;

    Arr2Vec(triangle.v[0].position, a_vert);
    Arr2Vec(triangle.v[1].position, b_vert);
    Arr2Vec(triangle.v[2].position, c_vert);

    // Express the point relative to the triangle's first vertex.
    glm::dvec3 first_side = b_vert - a_vert;
    glm::dvec3 second_side = c_vert - a_vert;
    glm::dvec3 vec_to_point = curr_point - a_vert;

    // Compute the dot products required for barycentric interpolation.
    double point_d_first = dot(vec_to_point, first_side);
    double point_d_second = dot(vec_to_point, second_side);
    double first_d_first = dot(first_side, first_side);
    double first_d_sec = dot(first_side, second_side);
    double second_d_second = dot(second_side, second_side);

    double denominator =
        first_d_first * second_d_second -
        first_d_sec * first_d_sec;

    // Avoid division by zero or unstable interpolation.
    double scale = first_d_first * second_d_second;

    if (!std::isfinite(denominator) ||
        scale <= 0.0 ||
        denominator <= DEGENERATE_EPSILON * scale)
    {
        return false;
    }

    // Calculate the weights for vertices B and C.
    bary_c_val.y =
        (second_d_second * point_d_first -
            first_d_sec * point_d_second) / denominator;

    bary_c_val.z =
        (first_d_first * point_d_second -
            first_d_sec * point_d_first) / denominator;

    // The three barycentric weights must sum to one.
    bary_c_val.x = 1.0 - bary_c_val.y - bary_c_val.z;

    return true;
}

/// <summary>
/// Finds the closest valid ray-triangle intersection in the scene.
/// If a closer triangle is found, updates the ray's intersection distance,
/// position, and intersected object pointers.
/// </summary>
/// <param name="in_triangle">
/// Triangle to exclude from testing, or nullptr to test all triangles.
/// </param>
/// <param name="curr_ray">
/// Ray whose closest intersection information is updated.
/// </param>
void RayIntersectTriangle(const Triangle* in_triangle, Ray& curr_ray)
{
    //loop through all thriangles...
    for (int i = 0; i < num_triangles; i++)
    {
        Triangle* this_triangle = &triangles[i];

        //...ensuring not to check the trinagle the ray already intersected with
        // if no intersection, [triangle] will be nullptr
        if (this_triangle != in_triangle)
        {
            //get any arbitrary vertex of a triangle
            glm::dvec3 arb;

            Arr2Vec(this_triangle->v[0].position, arb);

            //ensuring that there is no orthogonallity
            if (dot(this_triangle->tri_normal, curr_ray.ray_direction) != 0)
            {
                //getting a potential t value by dotting the triangles normal with a vector from an arbitrary point on the triangle
                //and the origin of the ray, dividing it by the angle between the normal and the direction of the ray.
                double new_t_val = dot(this_triangle->tri_normal, arb - curr_ray.ray_origin) /
                    (dot(this_triangle->tri_normal, curr_ray.ray_direction));

                //if the t is in "front" of the ray and 
                //if there is no current intersection or if this current t value is closer to the ray's origin
                if (new_t_val > 0.0 &&
                    (curr_ray.t_val == 0.0 || new_t_val < curr_ray.t_val))
                {
                    if (DoesRayIntersectTriangle(this_triangle, curr_ray.ray_origin + new_t_val * curr_ray.ray_direction - arb))
                    {
                        curr_ray.tri_intersect = this_triangle;
                        curr_ray.sph_intersect = nullptr;

                        curr_ray.t_val = new_t_val;
                        curr_ray.intersect_point = curr_ray.ray_origin + (curr_ray.t_val * curr_ray.ray_direction);
                    }
                }
            }
        }
    }
}


/// <summary>
/// Finds the closest valid ray-sphere intersection in the scene using
/// the quadratic formula.
/// If a closer sphere is found, updates the ray's intersection distance,
/// position, and intersected object pointers.
/// </summary>
/// <param name="in_sphere">
/// Sphere to exclude from testing, or nullptr to test all spheres.
/// </param>
/// <param name="curr_ray">
/// Ray whose closest intersection information is updated.
/// The ray direction is assumed to be normalized.
/// </param>
void RayIntersectSphere(const Sphere* in_sphere, Ray& curr_ray)
{
    for (int i = 0; i < num_spheres; i++)
    {
        Sphere* this_sphere = &spheres[i];

        if (this_sphere != in_sphere)
        {
            glm::dvec3 sphere_pos;
            //double new_t_val;

            Arr2Vec(this_sphere->position, sphere_pos);

            double b_calc = 2 * (curr_ray.ray_direction.x * (curr_ray.ray_origin.x - sphere_pos.x) +
                curr_ray.ray_direction.y * (curr_ray.ray_origin.y - sphere_pos.y) +
                curr_ray.ray_direction.z * (curr_ray.ray_origin.z - sphere_pos.z));

            double c_calc = pow((curr_ray.ray_origin.x - sphere_pos.x), 2) +
                pow((curr_ray.ray_origin.y - sphere_pos.y), 2) +
                pow((curr_ray.ray_origin.z - sphere_pos.z), 2) -
                pow(this_sphere->radius, 2);

            //double b_plus = (-b_calc + sqrt(pow(b_calc, 2) - 4 * c_calc)) / 2.0;
            //double b_minus = (-b_calc - sqrt(pow(b_calc, 2) - 4 * c_calc)) / 2.0;

            //if (b_plus > b_minus)
            //{
            //    if (b_minus > 0) new_t_val = b_minus;
            //    else if (b_plus > 0) new_t_val = b_plus;
            //    else new_t_val = -100.0;
            //}
            //else
            //{
            //    if (b_plus > 0) new_t_val = b_plus;
            //    else if (b_minus > 0) new_t_val = b_minus;
            //    else new_t_val = -100.0;
            //}


            /*Correct handling of missed spheres: We skip intersections when the discriminant is negative.
            - Simpler selection: Since t_near is always less than or equal to t_far, we don't need the original nested comparisons.
            - Proper handling of rays starting inside spheres: If the near intersection is behind the ray origin,
                we use the farther intersection.*/
            double discriminant = b_calc * b_calc - 4.0 * c_calc;

            // A negative discriminant means the ray misses the sphere.
            if (discriminant < 0.0)
            {
                continue;
            }

            // Calculate the two intersection distances.
            double sqrt_discriminant = std::sqrt(discriminant);

            double t_near = (-b_calc - sqrt_discriminant) / 2.0;
            double t_far = (-b_calc + sqrt_discriminant) / 2.0;

            // Select the nearest intersection in front of the ray.
            double new_t_val = t_near > 0.0 ? t_near : t_far;

            if (new_t_val > 0.0 &&
                (curr_ray.t_val == 0.0 || new_t_val < curr_ray.t_val))
            {
                curr_ray.sph_intersect = this_sphere;
                curr_ray.tri_intersect = nullptr;

                curr_ray.t_val = new_t_val;
                curr_ray.intersect_point = curr_ray.ray_origin + (curr_ray.t_val * curr_ray.ray_direction);
            }
        }
    }
}