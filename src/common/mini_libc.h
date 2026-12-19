#ifndef MINI_LIBC_H
#define MINI_LIBC_H

#include <stddef.h>
#include <stdint.h>
#include <stdarg.h>

void *memcpy(void *dst, const void *src, size_t n);
void *memmove(void *dst, const void *src, size_t n);
void *memset(void *dst, int c, size_t n);
int   memcmp(const void *a, const void *b, size_t n);
size_t strlen(const char *s);
int   mini_snprintf(char *buf, size_t sz, const char *fmt, ...);

#endif
