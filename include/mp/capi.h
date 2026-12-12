/* C interface used by the Python bindings (ctypes). Functions return a count >= 0 on
   success, -1 when no path or trajectory was found and -2 on error (see mp_last_error).
   Arrays are row-major; points are packed x, y(, z). */
#ifndef MP_CAPI_H
#define MP_CAPI_H

#include <stdint.h>

#if defined(_WIN32)
#define MP_API __declspec(dllexport)
#else
#define MP_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

MP_API const char* mp_last_error(void);

/* 2D grids. Search algorithms: 0 Dijkstra, 1 A*, 2 weighted A*, 3 JPS, 4 Theta*, 5 Lazy Theta*.
   stats: cost, expanded, pushed, time_ms, line-of-sight checks. */
MP_API void* mp_grid_new(int width, int height, const uint8_t* blocked);
MP_API void* mp_grid_load(const char* path);
MP_API void mp_grid_delete(void* grid);
MP_API void mp_grid_shape(void* grid, int* width, int* height);
MP_API void mp_grid_blocked(void* grid, uint8_t* out);
MP_API int mp_grid_search(void* grid, int algo, double weight, int sx, int sy, int gx, int gy, int* xy, int max_pts,
                          double* stats);

/* Sampling planners on the grid's continuous plane: 0 RRT, 1 RRT-Connect, 2 RRT*, 3 Informed RRT*.
   trace rows: time_ms, iteration, cost. stats: cost, first_time_ms, first_cost, iterations, nodes,
   time_ms, trace rows written. */
MP_API int mp_grid_sample(void* grid, int algo, const double* start, const double* goal, double step,
                          double time_ms, long max_iterations, unsigned seed, double* pts, int max_pts,
                          double* trace, int max_trace, double* stats);

/* Greedy shortcutting of a 2D path (n points) on the grid's plane; returns the new count. */
MP_API int mp_grid_shortcut(void* grid, int n, const double* pts, double* out, double* time_ms);

/* 3D box worlds. boxes: n x 6 (lo xyz, hi xyz). Planners: 0 voxel A* (param = resolution),
   1 RRT, 2 RRT-Connect, 3 RRT*, 4 Informed RRT* (param = step). Sampling stats as above; voxel
   stats: cost, expanded, build_ms, search_ms, voxels. */
MP_API void* mp_world_new(const double* lo, const double* hi, int n_boxes, const double* boxes, double radius);
MP_API void mp_world_delete(void* world);
MP_API void mp_world_query(void* world, int n, const double* pts, uint8_t* free_out, double* clearance_out);
MP_API int mp_world_segment_free(void* world, const double* a, const double* b);
MP_API int mp_world_plan(void* world, int algo, double param, double time_ms, long max_iterations, unsigned seed,
                         const double* start,
                         const double* goal, double* pts, int max_pts, double* trace, int max_trace, double* stats);
MP_API int mp_world_shortcut(void* world, int n, const double* pts, double* out);

/* Trajectories. coeffs: segments x 3 x 2k, in normalised time tau = t / T. */
MP_API int mp_min_derivative(int n_wp, const double* wp, const double* durations, int k, double* coeffs);
MP_API int mp_plan_trajectory(void* world, int n_wp, const double* wp, int k, double v_max, double a_max,
                              int max_insertions, double* wp_out, int max_wp, double* durations, double* coeffs,
                              int* insertions);

#ifdef __cplusplus
}
#endif
#endif
