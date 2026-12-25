/* Copyright (c) 2013-2020 Jeffrey Pfau
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#include <stdlib.h>

#include "esp_heap_caps.h"

#include <mgba-util/memory.h>

void* anonymousMemoryMap(size_t size) {
	// Align to cache line (64 bytes on ESP32-S31) so frequent emulator memory
	// access doesn't cross cache lines for hot regions like IWRAM / EWRAM.
	const size_t alignment = 64;
	void* memory = NULL;
	// Leave some internal RAM for others (SD card, audio, menu). Without this,
	// save data took what the GBA translator had left.
	const size_t spare = 16 * 1024;
	if (size <= 1024 * 1024 &&
	    heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT) >= size + spare) {
		memory = heap_caps_aligned_calloc(alignment, 1, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	}
	if (!memory) {
		memory = heap_caps_aligned_calloc(alignment, 1, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	}
	if (!memory) {
		memory = heap_caps_aligned_calloc(alignment, 1, size, MALLOC_CAP_8BIT);
	}
	if (!memory) {
		memory = calloc(1, size);
	}
	return memory;
}

void mappedMemoryFree(void* memory, size_t size) {
	UNUSED(size);
	free(memory);
}
