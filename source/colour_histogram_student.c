/* Advanced Mission 7: 10 CATEGORY output, not 10 equal Hue bins.
   hsv: packed uint8 triplets [H, S, V], H in 0..179 (OpenCV convention).
   counts: ten uint64 values allocated by the caller.
   Return codes: 0 ok, -1 NULL pointer, -2 bytes == 0 or not a multiple of 3,
   -3 bins != 10, -4 a pixel has H > 179.
   On any error, counts is not modified. */
#include <stdint.h>
#include <stddef.h>
#if defined(_WIN32)
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

API int colour_api_version(void) { return 1; }

/* Return the category index 0..9 for one valid pixel. */
static int classify(uint8_t h, uint8_t s, uint8_t v) {
    int h2 = 2 * (int)h;   /* 0..358, does not fit in 8 bits */
    if (v < 60) return 0; /* black */
    if (s < 40){
        return (v > 180)? 1 : 2; /* white or grey */
    }
    if (h2 < 15 || h2 >= 320) return 3; /* red */
    if (h2 < 45) return 4; /* orange */
    if (h2 < 70) return 5; /* yellow */
    if (h2 < 170) return 6; /* green */
    if (h2 < 200) return 7; /* cyan */
    if (h2 < 260) return 8; /* blue */
    return 9; /* violet */
}

API int colour_histogram(const uint8_t *hsv, size_t bytes,
                         uint64_t *counts, size_t bins) {
    if (!hsv || !counts) return -1;
    if (bytes == 0 || bytes % 3 != 0) return -2;
    if (bins != 10) return -3;

    uint64_t local[10] = {0};
    /* Pass 1: validate H and count into the local array only. */
    for (size_t i = 0; i < bytes; i += 3) {
        if (hsv[i] > 179) return -4;
        int cat = classify(hsv[i], hsv[i + 1], hsv[i + 2]);
        local[cat]++;
    }
    /* Pass 2: input is valid, so it is now safe to write the caller's buffer. */
    for (size_t k = 0; k < 10; k++) counts[k] = local[k];
    return 0;
}