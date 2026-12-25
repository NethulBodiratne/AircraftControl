/* Minimal math.h for the WebAssembly build: transcendental functions come
   from JavaScript's Math (imported), the rest are compiler built-ins. */
#ifndef WASM_MATH_H
#define WASM_MATH_H
#ifdef __cplusplus
extern "C" {
#endif
float sinf(float); float cosf(float); float tanf(float);
float asinf(float); float acosf(float); float atanf(float); float atan2f(float, float);
float powf(float, float); float expf(float); float logf(float); float fmodf(float, float);
double sin(double); double cos(double); double atan2(double, double); double pow(double, double);
static inline float sqrtf(float x) { return __builtin_sqrtf(x); }
static inline float log10f(float x) { return logf(x) * 0.4342944819f; }
static inline double sqrt(double x) { return __builtin_sqrt(x); }
static inline float fabsf(float x) { return __builtin_fabsf(x); }
static inline double fabs(double x) { return __builtin_fabs(x); }
static inline float floorf(float x) { return __builtin_floorf(x); }
static inline float ceilf(float x) { return __builtin_ceilf(x); }
static inline float fminf(float a, float b) { return __builtin_fminf(a, b); }
static inline float fmaxf(float a, float b) { return __builtin_fmaxf(a, b); }
#ifdef __cplusplus
}
#endif
#define isfinite(x) __builtin_isfinite(x)
#define isnan(x) __builtin_isnan(x)
#define NAN __builtin_nanf("")
#define INFINITY __builtin_inff()
#define M_PI 3.14159265358979323846
#endif
