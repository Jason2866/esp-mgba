/* From Adafruit Retro Metro: runs a GBA renderer on the other CPU core.
 *
 * The emulator calls this renderer as usual. It queues register, palette and
 * OAM writes and the scanlines to draw, and copies the parts of VRAM that
 * changed before each scanline. A task on the other core replays that queue
 * into the real renderer, which reads its own copies of VRAM, OAM and palette,
 * so the picture is the same.
 *
 * Games draw their visible lines in a burst at the end of a frame, after their
 * logic. So the emulator doesn't wait for the picture: it runs the next frame
 * while the other core finishes this one, and takes the newest finished frame
 * with GBAVideoThreadRendererLatestFrame(). At most one frame is in flight.
 */
#ifndef GBA_THREAD_RENDERER_H
#define GBA_THREAD_RENDERER_H

#include <mgba-util/common.h>

CXX_GUARD_START

#include <mgba/core/core.h>
#include <mgba/internal/gba/memory.h>
#include <mgba/internal/gba/video.h>

#define GBA_THREAD_RENDERER_FRAMES 3

struct GBAVideoThreadRenderer {
	struct GBAVideoRenderer d;
	struct GBAVideoRenderer* backend;

	uint16_t* vram;  // the backend's copies
	union GBAOAM oam;
	uint16_t palette[GBA_SIZE_PALETTE_RAM / 2];

	uint32_t* ring;
	uint32_t head;       // the next word written; only the emulator's core
	uint32_t published;  // head as the worker may see it
	uint32_t tail;       // the next word read; only the worker
	int sleeping;        // the worker waits for a wake-up
	uint32_t dirty[GBA_SIZE_VRAM / 256 / 32];  // a bit per 256 bytes of VRAM
	bool anyDirty;

	// Finished frames: the worker copies each into one that is neither the
	// newest nor the one the emulator's side holds.
	mColor* frames[GBA_THREAD_RENDERER_FRAMES];
	int latest;  // -1: none yet
	int handed;
	uint32_t framesQueued;  // only the emulator's core
	uint32_t framesDone;    // only the worker
};

// backend: the renderer that draws (a software renderer). Can be called again
// with the same renderer; it then only changes the backend.
bool GBAVideoThreadRendererCreate(struct GBAVideoThreadRenderer* renderer, struct GBAVideoRenderer* backend);

// The newest finished frame (GBA_VIDEO_HORIZONTAL_PIXELS wide), or NULL. Stays
// unchanged until the next call. Doesn't wait.
const mColor* GBAVideoThreadRendererLatestFrame(struct GBAVideoThreadRenderer* renderer);

// For measuring: the worker's time replaying, and the emulator's time waiting.
extern uint64_t g_gba_thread_busy_us, g_gba_thread_wait_us;

void GBAVideoThreadRendererWait(struct GBAVideoThreadRenderer* renderer);

// Whether the frontend should take frames from GBACoreLatestFrame().
bool GBACoreUsesThreadRenderer(struct mCore* core);
// The newest finished frame of a core drawing on the other core, else NULL.
const void* GBACoreLatestFrame(struct mCore* core);
// Between two runFrame() calls: whether the next frame is drawn at all, instead
// of what the frameskip option says. Counts for that one frame.
void GBACoreDrawNextFrame(struct mCore* core, bool draw);
// Until everything that was given to the other core is drawn.
void GBACoreWaitForDrawing(struct mCore* core);

// The core the worker runs on: the other one (esp-mgba emulates on core 0).
#ifndef GBA_THREAD_RENDERER_CORE
#define GBA_THREAD_RENDERER_CORE 1
#endif
#ifndef GBA_THREAD_RENDERER_PRIORITY
// Below the display (4) and the touch panel (5) of main.c, which share the
// core: drawing can take all of it when the emulator isn't held to 60 fps.
#define GBA_THREAD_RENDERER_PRIORITY 3
#endif

CXX_GUARD_END

#endif
