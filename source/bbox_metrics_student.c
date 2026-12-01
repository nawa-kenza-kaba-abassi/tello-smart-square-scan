/* Mandatory Mission 4 starter: small bounding-box geometry kernel.
   No drone, camera, file or network access belongs in this C module. */
#include <stddef.h>
#if defined(_WIN32)
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

/* boxes is [x1,y1,x2,y2] repeated count times.
   aspect_out and area_out each have count elements. */
API int bbox_metrics(const float *boxes, size_t count,
                     float *aspect_out, float *area_out) {
    if (!boxes || !aspect_out || !area_out || count == 0) return -1;
    /* TODO: validate each box and calculate width/height and area. */
    return 0;
}
