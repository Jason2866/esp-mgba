// One heap for everything. SIM_INTERNAL is the largest free block of internal
// RAM the core is told about; it decides how much the JIT takes for hot code.
#pragma once
#ifndef __APPLE__
#include <malloc.h>
#endif
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifdef __APPLE__ // rom_cache_threads.c
static inline void* memalign(size_t align, size_t size) {
	void* p;
	return posix_memalign(&p, align, size) ? NULL : p;
}
#endif

#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
#define MALLOC_CAP_INTERNAL 4
#define MALLOC_CAP_DMA 8
#define MALLOC_CAP_32BIT 16
#define MALLOC_CAP_DEFAULT 32

#ifndef SIM_INTERNAL
#define SIM_INTERNAL 46000
#endif

#define heap_caps_malloc(size, caps) malloc(size)
#define heap_caps_calloc(n, size, caps) calloc(n, size)
#define heap_caps_realloc(p, size, caps) realloc(p, size)
#define heap_caps_malloc_prefer(size, ...) malloc(size)
#define heap_caps_calloc_prefer(n, size, ...) calloc(n, size)
#define heap_caps_aligned_alloc(align, size, caps) memalign(align, size)
#define heap_caps_free(p) free(p)
#define heap_caps_aligned_free(p) free(p)
#define heap_caps_get_largest_free_block(caps) ((size_t)SIM_INTERNAL)
#define heap_caps_get_free_size(caps) ((size_t)1 << 24)

static inline void* heap_caps_aligned_calloc(size_t align, size_t n, size_t size, uint32_t caps) {
	(void)caps;
	void* p = memalign(align, n * size);
	if (p) memset(p, 0, n * size);
	return p;
}
