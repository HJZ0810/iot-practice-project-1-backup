#pragma once
#include <stdint.h>
#include <string.h>

// Versioned little-endian words, without pointers, padding or struct ABI.
// Strings are NUL terminated. Binary records are length framed by the caller.
typedef struct { char *buf; size_t used,cap; } wire_t;
static inline void wire_put(wire_t *w,const void *p,size_t n)
{
    if (w->used>w->cap || n>w->cap-w->used) {w->used=w->cap+1;return;}
    memcpy(w->buf+w->used,p,n);
    w->used+=n;
}
static inline void wire_text(wire_t *w,const char *p)
{
    if (!p) p="";
    wire_put(w,p,strlen(p)+1);
}
static inline size_t wire_size(wire_t w){return w.used>w.cap ? 0:w.used;}
