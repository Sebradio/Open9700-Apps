#include "mini_libc.h"

void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n--) *d++ = *s++;
    return dst;
}

void *memmove(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    if (d < s) {
        while (n--) *d++ = *s++;
    } else if (d > s) {
        d += n; s += n;
        while (n--) *--d = *--s;
    }
    return dst;
}

void *memset(void *dst, int c, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    uint8_t v = (uint8_t)c;
    while (n--) *d++ = v;
    return dst;
}

int memcmp(const void *a, const void *b, size_t n) {
    const uint8_t *pa = (const uint8_t *)a;
    const uint8_t *pb = (const uint8_t *)b;
    while (n--) {
        if (*pa != *pb) return (int)*pa - (int)*pb;
        pa++; pb++;
    }
    return 0;
}

size_t strlen(const char *s) {
    size_t n = 0;
    while (s[n]) n++;
    return n;
}

static void put_ch(char *buf, size_t sz, size_t *pos, char c) {
    if (*pos + 1 < sz) buf[*pos] = c;
    (*pos)++;
}

static void put_uint(char *buf, size_t sz, size_t *pos, uint32_t v, int base, int width, char pad) {
    char tmp[16];
    int n = 0;
    static const char hex[] = "0123456789abcdef";
    if (v == 0) {
        tmp[n++] = '0';
    } else {
        while (v && n < 16) {
            tmp[n++] = hex[v % (uint32_t)base];
            v /= (uint32_t)base;
        }
    }
    while (n < width) tmp[n++] = pad;
    while (n--) put_ch(buf, sz, pos, tmp[n]);
}

int mini_snprintf(char *buf, size_t sz, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    size_t pos = 0;
    for (; *fmt; fmt++) {
        if (*fmt != '%') {
            put_ch(buf, sz, &pos, *fmt);
            continue;
        }
        fmt++;
        char pad = ' ';
        int width = 0;
        if (*fmt == '0') { pad = '0'; fmt++; }
        while (*fmt >= '0' && *fmt <= '9') {
            width = width * 10 + (*fmt - '0');
            fmt++;
        }
        if (*fmt == 'l') fmt++;
        switch (*fmt) {
        case 'd': {
            int32_t v = va_arg(ap, int32_t);
            if (v < 0) {
                put_ch(buf, sz, &pos, '-');
                put_uint(buf, sz, &pos, (uint32_t)(-(int64_t)v), 10, width > 0 ? width - 1 : 0, pad);
            } else {
                put_uint(buf, sz, &pos, (uint32_t)v, 10, width, pad);
            }
            break;
        }
        case 'u': {
            uint32_t v = va_arg(ap, uint32_t);
            put_uint(buf, sz, &pos, v, 10, width, pad);
            break;
        }
        case 'x': {
            uint32_t v = va_arg(ap, uint32_t);
            put_uint(buf, sz, &pos, v, 16, width, pad);
            break;
        }
        case 's': {
            const char *s = va_arg(ap, const char *);
            if (!s) s = "(null)";
            while (*s) put_ch(buf, sz, &pos, *s++);
            break;
        }
        case 'c': {
            char c = (char)va_arg(ap, int);
            put_ch(buf, sz, &pos, c);
            break;
        }
        case '%':
            put_ch(buf, sz, &pos, '%');
            break;
        default:
            put_ch(buf, sz, &pos, *fmt);
            break;
        }
    }
    va_end(ap);
    if (sz > 0) buf[pos < sz ? pos : sz - 1] = '\0';
    return (int)pos;
}
