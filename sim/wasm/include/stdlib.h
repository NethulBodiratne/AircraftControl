#ifndef WASM_STDLIB_H
#define WASM_STDLIB_H
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
double strtod(const char*, char**); double atof(const char*); int atoi(const char*);
#ifdef __cplusplus
}
#endif
#endif
