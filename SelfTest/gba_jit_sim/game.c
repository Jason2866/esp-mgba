// Plays a game with random buttons and prints checksums, for run.py to compare.
// Arguments: rom translate frames seed every [frame file]
//   translate  0: interpreter only, 1: with the JIT and the native mixer
//   every      print checksums every so many frames
//   frame file write the state after that frame to the file, and end
#include <mgba-util/audio-buffer.h>
#include <mgba-util/vfs.h>
#include <mgba/core/core.h>
#include <mgba/core/interface.h>
#include <mgba/gba/core.h>
#include <mgba/internal/gba/gba.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "arm/arm_jit.h"
#include "arm/arm_mixer.h"
#include "rom_cache.h"

#ifndef ROM_CACHE_BYTES
#define ROM_CACHE_BYTES (12u << 20)
#endif

static uint16_t s_picture[GBA_VIDEO_HORIZONTAL_PIXELS * GBA_VIDEO_VERTICAL_PIXELS];
static uint32_t s_sound = 1;

static uint32_t hash(uint32_t h, const void* data, size_t bytes) {
	const uint32_t* p = data;
	for (size_t i = 0; i < bytes / 4; i++) {
		h = (h ^ p[i]) * 16777619u;
		h ^= h >> 15;
	}
	return h;
}

static void on_sound(struct mAVStream* stream, struct mAudioBuffer* buffer) {
	int16_t samples[1024];
	size_t n;
	while ((n = mAudioBufferRead(buffer, samples, 512)) > 0) s_sound = hash(s_sound, samples, n * 4);
}

static time_t clock_time(struct mRTCSource* source) {
	return 1700000000;
}
static void clock_sample(struct mRTCSource* source) {}

int main(int argc, char** argv) {
	if (argc < 5) {
		puts("arguments: rom translate frames seed every [frame file]");
		return 2;
	}
	bool translate = atoi(argv[1]);
	int frames = atoi(argv[2]), every = atoi(argv[4]), dump = argc > 6 ? atoi(argv[5]) : -1;
	uint32_t seed = (uint32_t)atoi(argv[3]) | 1;
	setvbuf(stdout, NULL, _IOLBF, 1024);

	// In the firmware's order: the JIT takes its memory first
#ifdef MGBA_JIT
	g_arm_mixer_native = translate;
	if (translate && !ARMJitInit()) {
		puts("no memory for the JIT");
		return 2;
	}
#endif
	if (!rom_cache_init(argv[0], ROM_CACHE_BYTES)) {
		puts("can't load the game");
		return 2;
	}
	struct VFile* rom = VFileFromMemory((void*)rom_cache_buffer_base(), rom_cache_padded_size());
	struct mCore* core = GBACoreCreate();
	mCoreConfigSetDefaultValue(&core->config, "idleOptimization", "detect");
	core->init(core);
	core->opts.volume = 0x100;
	core->reloadConfigOption(core, NULL, NULL);
	core->setVideoBuffer(core, s_picture, GBA_VIDEO_HORIZONTAL_PIXELS);
	static struct mAVStream stream = {.postAudioBuffer = on_sound};
	core->setAudioBufferSize(core, 512);
	core->setAVStream(core, &stream);
	if (!core->loadROM(core, rom)) {
		puts("not a GBA game");
		return 2;
	}
	static struct mRTCSource clock = {.sample = clock_sample, .unixTime = clock_time};
	mCoreSetRTC(core, &clock);
	core->reset(core);

	size_t size = core->stateSize(core);
	void* state = malloc(size);
	void* kept[2] = {malloc(size), malloc(size)}; // early in the game, and later
	for (int f = 0; f < frames; f++) {
		if (f % 7 == 0) {
			seed = seed * 1103515245u + 12345;
			uint32_t keys = seed >> 16 & 0x3FF;
			if (seed >> 28 < 6) keys = f / 7 & 1 ? 8 : 1; // Start or A, to get into the game
			core->setKeys(core, keys);
		}
		// Blocks stay when a state is loaded, except where it changes the code in RAM
		if (f == 40) core->saveState(core, kept[0]);
		if (f == 140) core->saveState(core, kept[1]);
		if (f == 170 || f == 230) core->loadState(core, kept[0]);
		if (f == 200 || f == 260) core->loadState(core, kept[1]);
		if (f == 280) core->reset(core);
		core->runFrame(core);
		if (f == dump) {
			core->saveState(core, state);
			FILE* out = fopen(argv[6], "wb");
			if (!out || fwrite(state, 1, size, out) != size) return 2;
			fclose(out);
			return 0;
		}
		if (f % every == every - 1) {
			core->saveState(core, state);
			printf("frame %d state %08lx picture %08lx sound %08lx\n", f, (unsigned long)hash(1, state, size),
			       (unsigned long)hash(1, s_picture, sizeof(s_picture)), (unsigned long)s_sound);
		}
	}
#ifdef MGBA_JIT
	if (translate) {
		const struct ARMJitStats* j = &g_arm_jit_stats;
		printf("jit: %lu blocks of %lu bytes, %lu in internal RAM, which was emptied %lu times\n",
		       (unsigned long)j->slowBlocks, (unsigned long)(j->slowBlocks ? j->slowBytes / j->slowBlocks : 0),
		       (unsigned long)j->fastBlocks, (unsigned long)j->fastFlushes);
	}
#endif
	return 0;
}
