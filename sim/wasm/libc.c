/* The few C library functions the flight core needs, for the WebAssembly
   build (no system C library there). */
#include <stddef.h>

void* memcpy(void* d, const void* s, size_t n) {
  unsigned char* a = d; const unsigned char* b = s;
  while (n--) *a++ = *b++;
  return d;
}
void* memmove(void* d, const void* s, size_t n) {
  unsigned char* a = d; const unsigned char* b = s;
  if (a < b) { while (n--) *a++ = *b++; }
  else { a += n; b += n; while (n--) *--a = *--b; }
  return d;
}
void* memset(void* d, int c, size_t n) {
  unsigned char* a = d;
  while (n--) *a++ = (unsigned char)c;
  return d;
}
int memcmp(const void* x, const void* y, size_t n) {
  const unsigned char *a = x, *b = y;
  for (; n; --n, ++a, ++b) if (*a != *b) return *a - *b;
  return 0;
}
size_t strlen(const char* s) { size_t n = 0; while (s[n]) ++n; return n; }
int strcmp(const char* a, const char* b) {
  while (*a && *a == *b) { ++a; ++b; }
  return (unsigned char)*a - (unsigned char)*b;
}
int strncmp(const char* a, const char* b, size_t n) {
  for (; n; --n, ++a, ++b) {
    if (*a != *b || !*a) return (unsigned char)*a - (unsigned char)*b;
  }
  return 0;
}
char* strncpy(char* d, const char* s, size_t n) {
  size_t i = 0;
  for (; i < n && s[i]; ++i) d[i] = s[i];
  for (; i < n; ++i) d[i] = 0;
  return d;
}
char* strcpy(char* d, const char* s) { char* r = d; while ((*d++ = *s++)) {} return r; }
char* strchr(const char* s, int c) {
  for (;; ++s) { if (*s == (char)c) return (char*)s; if (!*s) return 0; }
}
double strtod(const char* s, char** end) {
  const char* p = s;
  double sign = 1, v = 0, scale = 1;
  int any = 0;
  while (*p == ' ') ++p;
  if (*p == '-') { sign = -1; ++p; } else if (*p == '+') ++p;
  while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); ++p; any = 1; }
  if (*p == '.') {
    ++p;
    while (*p >= '0' && *p <= '9') { scale *= 0.1; v += (*p - '0') * scale; ++p; any = 1; }
  }
  if (any && (*p == 'e' || *p == 'E')) {
    int es = 1, e = 0; ++p;
    if (*p == '-') { es = -1; ++p; } else if (*p == '+') ++p;
    while (*p >= '0' && *p <= '9') { e = e * 10 + (*p - '0'); ++p; }
    while (e--) v = es > 0 ? v * 10 : v / 10;
  }
  if (end) *end = (char*)(any ? p : s);
  return sign * v;
}
double atof(const char* s) { return strtod(s, 0); }
int atoi(const char* s) { return (int)strtod(s, 0); }
