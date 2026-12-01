/* Mandatory Mission 4 starter: small bounding-box geometry kernel.
   No drone, camera, file or network access belongs in this C module. */
#include <stddef.h>
#include <math.h>
#if defined(_WIN32)
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

/* boxes is [x1,y1,x2,y2] repeated count times.
   aspect_out and area_out each have count elements. 
   Returns: 0 success, -1 null pointer or count == 0,
   -2 non-finite coordinate, -3 width or height <= 0,
   -4 non-finite aspect ratio or area.
   If the return value is not 0, ignore both output arrays.*/
   
API int bbox_metrics(const float *boxes, size_t count,
                     float *aspect_out, float *area_out) {
    if (!boxes || !aspect_out || !area_out || count == 0) return -1;
    /* TODO: validate each box and calculate width/height and area. */
    for (size_t i = 0; i < count; i++) {
      float x1 = boxes[i * 4];
      float y1 = boxes[i * 4 + 1];
      float x2 = boxes[i * 4 + 2];
      float y2 = boxes[i * 4 + 3];
      if (!isfinite(x1) || !isfinite(y1) || !isfinite(x2) || !isfinite(y2)) {
         return -2; // Non-finite box coordinates
      }
      float width = x2 - x1;
      float height = y2 - y1;
      if (width <= 0 || height <= 0) {
         return -3; // Width or height is zero or negative
      }
      aspect_out[i] = width / height;
      area_out[i] = width * height;
      if (!isfinite(aspect_out[i]) || !isfinite(area_out[i])) {
         return -4; // Non-finite aspect ratio or area
      }
    }
    return 0;
}
