/* Retro_Metro: runs a GBA renderer on the other CPU core. See
 * <mgba/internal/gba/renderers/thread-renderer.h>.
 *
 * From Adafruit Retro Metro. Both cores share the L1 data cache on the
 * ESP32-P4 and the ESP32-S31 (only the instruction caches are per core), so
 * the ring needs no cache maintenance, only ordered loads and stores.
 */
#include <mgba/internal/gba/renderers/thread-renderer.h>

// The ESP32 build only (MGBA_THREAD_RENDER in core.c).
#ifdef MGBA_STANDALONE

#include <mgba/internal/gba/io.h>

#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"  // xTaskCreatePinnedToCore: this target has no ESP_PLATFORM

#define RING_WORDS (1u << 16)  // 256 KiB
#define RING_MASK (RING_WORDS - 1)
#define CHUNK_SHIFT 8  // VRAM goes over in 256-byte pieces
#define CHUNK_WORDS ((1u << CHUNK_SHIFT) / 4)
#define CHUNKS (GBA_SIZE_VRAM >> CHUNK_SHIFT)
#define FRAME_PIXELS (GBA_VIDEO_HORIZONTAL_PIXELS * GBA_VIDEO_VERTICAL_PIXELS)

enum {
	CMD_REGISTER = 1,  // address; value
	CMD_PALETTE,       // address; value
	CMD_OAM,           // index; value
	CMD_VRAM,          // piece; CHUNK_WORDS words
	CMD_SCANLINE,      // y
	CMD_FINISH,
};

#define CMD(TYPE, ARG) (((uint32_t)(TYPE) << 24) | (ARG))

uint64_t g_gba_thread_busy_us, g_gba_thread_wait_us;

// One renderer runs at a time; the worker serves it.
static struct GBAVideoThreadRenderer* s_active;
static TaskHandle_t s_worker;
static int s_released;  // the worker has seen s_active cleared and holds no renderer

static inline uint32_t _loadAcquire(const uint32_t* p) {
	return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}

static inline void _storeRelease(uint32_t* p, uint32_t v) {
	__atomic_store_n(p, v, __ATOMIC_RELEASE);
}

// ---- The worker, on the other core ------------------------------------------

// The finished frame into a buffer the emulator's side doesn't hold.
static void _keepFrame(struct GBAVideoThreadRenderer* r) {
	size_t stride;
	const void* pixels;
	r->backend->getPixels(r->backend, &stride, &pixels);
	int latest = r->latest;
	int handed = __atomic_load_n(&r->handed, __ATOMIC_SEQ_CST);
	int i = 0;
	while (i == latest || i == handed) {
		++i;
	}
	const mColor* src = pixels;
	mColor* dst = r->frames[i];
	int y;
	for (y = 0; y < GBA_VIDEO_VERTICAL_PIXELS; ++y) {
		memcpy(&dst[y * GBA_VIDEO_HORIZONTAL_PIXELS], &src[y * stride], GBA_VIDEO_HORIZONTAL_PIXELS * sizeof(mColor));
	}
	__atomic_store_n(&r->latest, i, __ATOMIC_SEQ_CST);
}

static void _replay(struct GBAVideoThreadRenderer* r) {
	struct GBAVideoRenderer* b = r->backend;
	uint32_t* ring = r->ring;
	uint32_t t = r->tail;
	uint32_t h = _loadAcquire(&r->published);
	int64_t t0 = esp_timer_get_time();
	while (t != h) {
		uint32_t cmd = ring[t & RING_MASK];
		uint32_t arg = cmd & 0xFFFFFF;
		switch (cmd >> 24) {
			case CMD_REGISTER:
				b->writeVideoRegister(b, arg, ring[(t + 1) & RING_MASK]);
				t += 2;
				break;
			case CMD_PALETTE: {
				uint16_t value = ring[(t + 1) & RING_MASK];
				r->palette[arg >> 1] = value;
				b->writePalette(b, arg, value);
				t += 2;
				break;
			}
			case CMD_OAM:
				r->oam.raw[arg] = ring[(t + 1) & RING_MASK];
				b->writeOAM(b, arg);
				t += 2;
				break;
			case CMD_VRAM: {
				uint32_t* dst = (uint32_t*)&r->vram[(arg << CHUNK_SHIFT) >> 1];
				uint32_t i;
				++t;
				for (i = 0; i < CHUNK_WORDS; ++i, ++t) {
					dst[i] = ring[t & RING_MASK];
				}
				b->writeVRAM(b, arg << CHUNK_SHIFT);
				break;
			}
			case CMD_SCANLINE:
				b->drawScanline(b, arg);
				++t;
				break;
			case CMD_FINISH:
				b->finishFrame(b);
				_keepFrame(r);
				++t;
				_storeRelease(&r->framesDone, r->framesDone + 1);
				break;
			default: abort();
		}
		_storeRelease(&r->tail, t);
		h = _loadAcquire(&r->published);
	}
	g_gba_thread_busy_us += esp_timer_get_time() - t0;
}

static void _worker(void* arg) {
	UNUSED(arg);
	for (;;) {
		// Read anew after every wake-up: the renderer may have gone meanwhile.
		struct GBAVideoThreadRenderer* r = __atomic_load_n(&s_active, __ATOMIC_SEQ_CST);
		if (!r) {
			__atomic_store_n(&s_released, 1, __ATOMIC_SEQ_CST);
		} else if (r->ring) {
			__atomic_store_n(&r->sleeping, 0, __ATOMIC_SEQ_CST);
			_replay(r);
			// Published after this store, the emulator sees it and wakes us;
			// published before, the check below sees it.
			__atomic_store_n(&r->sleeping, 1, __ATOMIC_SEQ_CST);
			if (__atomic_load_n(&r->published, __ATOMIC_SEQ_CST) != r->tail) {
				continue;
			}
		}
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	}
}

// ---- The emulator's side ----------------------------------------------------

static void _publish(struct GBAVideoThreadRenderer* r) {
	__atomic_store_n(&r->published, r->head, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&r->sleeping, __ATOMIC_SEQ_CST)) {
		xTaskNotifyGive(s_worker);
	}
}

// Room for n more words: waits for the worker when the ring is full.
static inline void _reserve(struct GBAVideoThreadRenderer* r, uint32_t n) {
	if (UNLIKELY(RING_WORDS - (r->head - _loadAcquire(&r->tail)) < n)) {
		_publish(r);
		int64_t t0 = esp_timer_get_time();
		while (RING_WORDS - (r->head - _loadAcquire(&r->tail)) < n) {
		}
		g_gba_thread_wait_us += esp_timer_get_time() - t0;
	}
}

static inline void _push2(struct GBAVideoThreadRenderer* r, uint32_t cmd, uint32_t value) {
	_reserve(r, 2);
	r->ring[r->head & RING_MASK] = cmd;
	r->ring[(r->head + 1) & RING_MASK] = value;
	r->head += 2;
}

// Until the worker has done everything queued; the backend is then idle.
static void _sync(struct GBAVideoThreadRenderer* r) {
	if (!r->ring) {
		return;
	}
	_publish(r);
	int64_t t0 = esp_timer_get_time();
	while (_loadAcquire(&r->tail) != r->head) {
	}
	g_gba_thread_wait_us += esp_timer_get_time() - t0;
}

static void _flushVRAM(struct GBAVideoThreadRenderer* r) {
	r->anyDirty = false;
	unsigned w;
	for (w = 0; w < sizeof(r->dirty) / sizeof(r->dirty[0]); ++w) {
		uint32_t bits = r->dirty[w];
		r->dirty[w] = 0;
		while (bits) {
			unsigned chunk = w * 32 + __builtin_ctz(bits);
			bits &= bits - 1;
			_reserve(r, 1 + CHUNK_WORDS);
			const uint32_t* src = (const uint32_t*)&r->d.vram[(chunk << CHUNK_SHIFT) >> 1];
			uint32_t h = r->head;
			r->ring[h & RING_MASK] = CMD(CMD_VRAM, chunk);
			++h;
			unsigned i;
			for (i = 0; i < CHUNK_WORDS; ++i, ++h) {
				r->ring[h & RING_MASK] = src[i];
			}
			r->head = h;
		}
	}
}

// The backend's copies take everything from the emulator's memory.
static void _copyAll(struct GBAVideoThreadRenderer* r) {
	memcpy(r->vram, r->d.vram, GBA_SIZE_VRAM);
	memcpy(r->oam.raw, r->d.oam->raw, GBA_SIZE_OAM);
	memcpy(r->palette, r->d.palette, GBA_SIZE_PALETTE_RAM);
	memset(r->dirty, 0, sizeof(r->dirty));
	r->anyDirty = false;
	r->backend->vram = r->vram;
	r->backend->oam = &r->oam;
	r->backend->palette = r->palette;
	r->backend->cache = NULL;
}

static void _freeBuffers(struct GBAVideoThreadRenderer* r) {
	heap_caps_free(r->ring);
	heap_caps_free(r->vram);
	r->ring = NULL;
	r->vram = NULL;
	int i;
	for (i = 0; i < GBA_THREAD_RENDERER_FRAMES; ++i) {
		heap_caps_free(r->frames[i]);
		r->frames[i] = NULL;
	}
}

static bool _allocBuffers(struct GBAVideoThreadRenderer* r) {
	r->ring = heap_caps_aligned_alloc(64, RING_WORDS * 4, MALLOC_CAP_SPIRAM);
	r->vram = heap_caps_aligned_calloc(64, 1, GBA_SIZE_VRAM, MALLOC_CAP_SPIRAM);
	bool ok = r->ring && r->vram;
	int i;
	for (i = 0; i < GBA_THREAD_RENDERER_FRAMES; ++i) {
		r->frames[i] = heap_caps_aligned_calloc(64, 1, FRAME_PIXELS * sizeof(mColor), MALLOC_CAP_SPIRAM);
		ok = ok && r->frames[i];
	}
	if (!ok) {
		_freeBuffers(r);
		return false;
	}
	r->head = r->published = r->tail = 0;
	r->framesQueued = r->framesDone = 0;
	// The worker isn't serving this renderer yet: the first publish must wake it.
	r->sleeping = 1;
	return true;
}

static bool _startWorker(void) {
	if (!s_worker) {
		xTaskCreatePinnedToCore(_worker, "gba_render", 4096, NULL, GBA_THREAD_RENDERER_PRIORITY, &s_worker,
		                        GBA_THREAD_RENDERER_CORE);
	}
	return s_worker != NULL;
}

static void GBAVideoThreadRendererInit(struct GBAVideoRenderer* renderer) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	// Create got the buffers and the worker; only a re-init after deinit allocates here.
	if (!r->ring && !_allocBuffers(r)) {
		abort();
	}
	r->latest = -1;
	r->handed = -1;
	_copyAll(r);
	r->backend->init(r->backend);
	__atomic_store_n(&s_active, r, __ATOMIC_SEQ_CST);
	if (!_startWorker()) {
		abort();
	}
}

static void GBAVideoThreadRendererReset(struct GBAVideoRenderer* renderer) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	_sync(r);
	_copyAll(r);
	r->backend->reset(r->backend);
}

static void GBAVideoThreadRendererDeinit(struct GBAVideoRenderer* renderer) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	_sync(r);
	r->backend->deinit(r->backend);
	if (s_active == r) {
		// Until the worker is past its last use of r: the core may be freed next.
		__atomic_store_n(&s_released, 0, __ATOMIC_SEQ_CST);
		__atomic_store_n(&s_active, NULL, __ATOMIC_SEQ_CST);
		xTaskNotifyGive(s_worker);
		while (!__atomic_load_n(&s_released, __ATOMIC_SEQ_CST)) {
		}
	}
	_freeBuffers(r);
}

static uint32_t GBAVideoThreadRendererId(const struct GBAVideoRenderer* renderer) {
	const struct GBAVideoThreadRenderer* r = (const struct GBAVideoThreadRenderer*)renderer;
	return r->backend->rendererId(r->backend);
}

static bool GBAVideoThreadRendererLoadState(struct GBAVideoRenderer* renderer, const void* state, size_t size) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	_sync(r);
	return r->backend->loadState(r->backend, state, size);
}

static void GBAVideoThreadRendererSaveState(struct GBAVideoRenderer* renderer, void** state, size_t* size) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	_sync(r);
	r->backend->saveState(r->backend, state, size);
}

// The value the software renderer keeps (see its WriteVideoRegister), worked
// out here because the emulator needs it at once.
static uint16_t _maskRegister(uint32_t address, uint16_t value) {
	switch (address) {
		case GBA_REG_DISPCNT: return value & 0xFFF7;
		case GBA_REG_BG0CNT:
		case GBA_REG_BG1CNT: return value & 0xDFFF;
		case GBA_REG_BG0HOFS:
		case GBA_REG_BG0VOFS:
		case GBA_REG_BG1HOFS:
		case GBA_REG_BG1VOFS:
		case GBA_REG_BG2HOFS:
		case GBA_REG_BG2VOFS:
		case GBA_REG_BG3HOFS:
		case GBA_REG_BG3VOFS: return value & 0x01FF;
		case GBA_REG_BLDCNT: return value & 0x3FFF;
		case GBA_REG_BLDALPHA: return value & 0x1F1F;
		case GBA_REG_BLDY: value &= 0x1F; return value > 0x10 ? 0x10 : value;
		case GBA_REG_WININ:
		case GBA_REG_WINOUT: return value & 0x3F3F;
		default: return value;
	}
}

IRAM_ATTR static uint16_t GBAVideoThreadRendererWriteVideoRegister(struct GBAVideoRenderer* renderer, uint32_t address,
                                                         uint16_t value) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	value = _maskRegister(address, value);
	_push2(r, CMD(CMD_REGISTER, address), value);
	return value;
}

IRAM_ATTR static void GBAVideoThreadRendererWriteVRAM(struct GBAVideoRenderer* renderer, uint32_t address) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	unsigned chunk = (address & 0x1FFFF) >> CHUNK_SHIFT;
	if (chunk < CHUNKS) {
		r->dirty[chunk >> 5] |= 1u << (chunk & 31);
		r->anyDirty = true;
	}
}

IRAM_ATTR static void GBAVideoThreadRendererWritePalette(struct GBAVideoRenderer* renderer, uint32_t address, uint16_t value) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	_push2(r, CMD(CMD_PALETTE, address), value);
}

IRAM_ATTR static void GBAVideoThreadRendererWriteOAM(struct GBAVideoRenderer* renderer, uint32_t oam) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	_push2(r, CMD(CMD_OAM, oam), r->d.oam->raw[oam]);
}

IRAM_ATTR static void GBAVideoThreadRendererDrawScanline(struct GBAVideoRenderer* renderer, int y) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	if (r->anyDirty) {
		_flushVRAM(r);
	}
	_reserve(r, 1);
	r->ring[r->head & RING_MASK] = CMD(CMD_SCANLINE, y);
	++r->head;
	_publish(r);
}

static void GBAVideoThreadRendererFinishFrame(struct GBAVideoRenderer* renderer) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	_reserve(r, 1);
	r->ring[r->head & RING_MASK] = CMD(CMD_FINISH, 0);
	++r->head;
	++r->framesQueued;
	_publish(r);
	// One frame in flight at most: the worker stays at most a frame behind,
	// and LatestFrame's buffer can't be reused while it's being read.
	if (r->framesQueued - _loadAcquire(&r->framesDone) > 1) {
		int64_t t0 = esp_timer_get_time();
		while (r->framesQueued - _loadAcquire(&r->framesDone) > 1) {
		}
		g_gba_thread_wait_us += esp_timer_get_time() - t0;
	}
}

static void GBAVideoThreadRendererGetPixels(struct GBAVideoRenderer* renderer, size_t* stride, const void** pixels) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	_sync(r);
	r->backend->getPixels(r->backend, stride, pixels);
}

static void GBAVideoThreadRendererPutPixels(struct GBAVideoRenderer* renderer, size_t stride, const void* pixels) {
	struct GBAVideoThreadRenderer* r = (struct GBAVideoThreadRenderer*)renderer;
	_sync(r);
	r->backend->putPixels(r->backend, stride, pixels);
}

void GBAVideoThreadRendererWait(struct GBAVideoThreadRenderer* r) {
	_sync(r);
}

const mColor* GBAVideoThreadRendererLatestFrame(struct GBAVideoThreadRenderer* r) {
	int latest = __atomic_load_n(&r->latest, __ATOMIC_SEQ_CST);
	if (latest < 0 || !r->ring) {
		return NULL;
	}
	__atomic_store_n(&r->handed, latest, __ATOMIC_SEQ_CST);
	return r->frames[latest];
}

bool GBAVideoThreadRendererCreate(struct GBAVideoThreadRenderer* renderer, struct GBAVideoRenderer* backend) {
	if (renderer->backend) {  // already set up, maybe running
		renderer->backend = backend;
		return true;
	}
	memset(renderer, 0, sizeof(*renderer));
	renderer->backend = backend;
	renderer->latest = -1;
	renderer->handed = -1;
	renderer->d.init = GBAVideoThreadRendererInit;
	renderer->d.reset = GBAVideoThreadRendererReset;
	renderer->d.deinit = GBAVideoThreadRendererDeinit;
	renderer->d.rendererId = GBAVideoThreadRendererId;
	renderer->d.loadState = GBAVideoThreadRendererLoadState;
	renderer->d.saveState = GBAVideoThreadRendererSaveState;
	renderer->d.writeVideoRegister = GBAVideoThreadRendererWriteVideoRegister;
	renderer->d.writeVRAM = GBAVideoThreadRendererWriteVRAM;
	renderer->d.writePalette = GBAVideoThreadRendererWritePalette;
	renderer->d.writeOAM = GBAVideoThreadRendererWriteOAM;
	renderer->d.drawScanline = GBAVideoThreadRendererDrawScanline;
	renderer->d.finishFrame = GBAVideoThreadRendererFinishFrame;
	renderer->d.getPixels = GBAVideoThreadRendererGetPixels;
	renderer->d.putPixels = GBAVideoThreadRendererPutPixels;
	renderer->d.highlightColor = M_COLOR_WHITE;
	// Out of PSRAM or task memory: the caller keeps drawing with the backend itself.
	if (!_allocBuffers(renderer) || !_startWorker()) {
		_freeBuffers(renderer);
		renderer->backend = NULL;
		return false;
	}
	return true;
}

#endif  // MGBA_STANDALONE
