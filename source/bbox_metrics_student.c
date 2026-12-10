/* Mandatory Mission 4: small bounding-box geometry kernel.
   No drone, camera, file or network access belongs in this C module.

   boxes holds count * 4 floats: [x1, y1, x2, y2] repeated count times.
   aspect_out and area_out each hold count floats (allocated by the caller).

   Return codes:
     0  success
    -1  NULL input or output pointer
    -2  count == 0, or count * 4 floats would overflow size_t
    -3  invalid geometry: non-finite input, width or height <= 0,
        or non-finite / non-positive area or aspect ratio
   On any error, neither output buffer is modified. */
#include <stddef.h>
#include <stdint.h>
#include <math.h>
#if defined(_WIN32)
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

/* Validate one box and compute its results. Writes only to the two local
   variables passed in, never to the caller's buffers. */
static int box_metrics(const float *b, float *aspect, float *area) {
    float x1 = b[0], y1 = b[1], x2 = b[2], y2 = b[3];
    if (!isfinite(x1) || !isfinite(y1) || !isfinite(x2) || !isfinite(y2)) {
        return -3;
    }
    float width = x2 - x1;
    float height = y2 - y1;
    if (!isfinite(width) || !isfinite(height) || width <= 0.0f || height <= 0.0f) {
        return -3;
    }
    float a = width * height;
    float r = width / height;
    if (!isfinite(a) || !isfinite(r) || a <= 0.0f || r <= 0.0f) {
        return -3;
    }
    *aspect = r;
    *area = a;
    return 0;
}

API int bbox_metrics(const float *boxes, size_t count,
                     float *aspect_out, float *area_out) {
    if (!boxes || !aspect_out || !area_out) return -1;
    if (count == 0 || count > SIZE_MAX / (4 * sizeof(float))) return -2;

    /* Pass 1: validate every box without writing anything. */
    for (size_t i = 0; i < count; i++) {
        float aspect, area;
        int status = box_metrics(&boxes[i * 4], &aspect, &area);
        if (status != 0) return status;
    }

    /* Pass 2: all boxes are valid, so it is now safe to write the outputs. */
    for (size_t i = 0; i < count; i++) {
        float aspect, area;
        box_metrics(&boxes[i * 4], &aspect, &area);
        aspect_out[i] = aspect;
        area_out[i] = area;
    }
    return 0;
}