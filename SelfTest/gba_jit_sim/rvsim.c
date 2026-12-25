// Runs a RV32IMAC program on the computer: rvsim program.elf arguments...
// Flat memory, no caches, no interrupts, and the system calls of sys.c.
// The computer has to be little-endian. With RVLIMIT=n in the environment it
// stops after n instructions and prints the last addresses, to find endless loops.
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define BASE 0x0F000000u
#define SIZE 0x08000000u

static uint8_t* mem;
static uint32_t x[32], pc, heap_end;
static uint64_t count;
static uint32_t jumps[64]; // where the last ones went
static unsigned n_jumps;

static void die(const char* why, uint32_t value) {
	fprintf(stderr, "rvsim: %s %08x at pc %08x after %llu instructions\n", why, value, pc, (unsigned long long)count);
	for (int i = 0; i < 32; i++) fprintf(stderr, "x%d=%08x%c", i, x[i], i % 8 == 7 ? '\n' : ' ');
	fprintf(stderr, "last jumps:");
	for (int i = 0; i < 64; i++) fprintf(stderr, " %x", jumps[(n_jumps + i) & 63]);
	fprintf(stderr, "\n");
	exit(99);
}

static inline uint8_t* at(uint32_t address) {
	if (__builtin_expect(address - BASE >= SIZE, 0)) die("access to", address);
	return mem + (address - BASE);
}
static inline uint32_t load32(uint32_t address) {
	uint32_t v;
	memcpy(&v, at(address), 4);
	return v;
}
static inline int32_t sext(uint32_t v, int bits) {
	return (int32_t)(v << (32 - bits)) >> (32 - bits);
}

// ---- 16-bit instructions, as their 32-bit forms ----

static uint32_t enc_i(uint32_t op, uint32_t f3, uint32_t rd, uint32_t rs, uint32_t imm) {
	return imm << 20 | rs << 15 | f3 << 12 | rd << 7 | op;
}
static uint32_t enc_s(uint32_t src, uint32_t base, uint32_t imm) { // sw
	return (imm >> 5 & 127) << 25 | src << 20 | base << 15 | 2 << 12 | (imm & 31) << 7 | 0x23;
}
static uint32_t enc_r(uint32_t f7, uint32_t f3, uint32_t rd, uint32_t a, uint32_t b) {
	return f7 << 25 | b << 20 | a << 15 | f3 << 12 | rd << 7 | 0x33;
}
static uint32_t enc_jal(uint32_t rd, uint32_t o) {
	return (o >> 20 & 1) << 31 | (o >> 1 & 1023) << 21 | (o >> 11 & 1) << 20 | (o >> 12 & 255) << 12 | rd << 7 | 0x6F;
}
static uint32_t enc_branch(uint32_t f3, uint32_t a, uint32_t o) { // against x0
	return (o >> 12 & 1) << 31 | (o >> 5 & 63) << 25 | a << 15 | f3 << 12 | (o >> 1 & 15) << 8 | (o >> 11 & 1) << 7 |
	       0x63;
}

static uint32_t expand(uint32_t c) { // 0: not an instruction
	uint32_t f3 = c >> 13, rd = c >> 7 & 31, rs2 = c >> 2 & 31, rdl = 8 + (c >> 2 & 7), rsl = 8 + (c >> 7 & 7);
	if ((c & 3) == 0) {
		uint32_t off = (c >> 10 & 7) << 3 | (c >> 6 & 1) << 2 | (c >> 5 & 1) << 6;
		uint32_t up = (c >> 7 & 15) << 6 | (c >> 11 & 3) << 4 | (c >> 5 & 1) << 3 | (c >> 6 & 1) << 2;
		if (f3 == 0) return up ? enc_i(0x13, 0, rdl, 2, up) : 0;
		if (f3 == 2) return enc_i(3, 2, rdl, rsl, off);
		if (f3 == 6) return enc_s(rdl, rsl, off);
		return 0;
	}
	if ((c & 3) == 1) {
		int32_t imm = sext((c >> 12 & 1) << 5 | rs2, 6);
		switch (f3) {
			case 0: return enc_i(0x13, 0, rd, rd, imm & 4095);
			case 2: return enc_i(0x13, 0, rd, 0, imm & 4095);
			case 1:
			case 5:
				return enc_jal(f3 == 1,
				               sext((c >> 12 & 1) << 11 | (c >> 11 & 1) << 4 | (c >> 9 & 3) << 8 | (c >> 8 & 1) << 10 |
				                        (c >> 7 & 1) << 6 | (c >> 6 & 1) << 7 | (c >> 3 & 7) << 1 | (c >> 2 & 1) << 5,
				                    12));
			case 3:
				if (rd == 2) {
					return enc_i(0x13, 0, 2, 2,
					             sext((c >> 12 & 1) << 9 | (c >> 6 & 1) << 4 | (c >> 5 & 1) << 6 | (c >> 3 & 3) << 7 |
					                      (c >> 2 & 1) << 5,
					                  10) &
					                 4095);
				}
				return (uint32_t)imm << 12 | rd << 7 | 0x37;
			case 4:
				switch (c >> 10 & 3) {
					case 0: return enc_i(0x13, 5, rsl, rsl, imm & 31);
					case 1: return enc_i(0x13, 5, rsl, rsl, (imm & 31) | 0x400);
					case 2: return enc_i(0x13, 7, rsl, rsl, imm & 4095);
					default: {
						static const uint8_t op[4] = {0, 4, 6, 7};
						uint32_t which = c >> 5 & 3;
						return enc_r(which ? 0 : 32, op[which], rsl, rsl, rdl);
					}
				}
			default:
				return enc_branch(f3 == 7, rsl,
				                  sext((c >> 12 & 1) << 8 | (c >> 10 & 3) << 3 | (c >> 5 & 3) << 6 | (c >> 3 & 3) << 1 |
				                           (c >> 2 & 1) << 5,
				                       9));
		}
	}
	switch (f3) {
		case 0: return enc_i(0x13, 1, rd, rd, rs2);
		case 2: return enc_i(3, 2, rd, 2, (c >> 12 & 1) << 5 | (c >> 4 & 7) << 2 | (c >> 2 & 3) << 6);
		case 4:
			if (!(c >> 12 & 1)) return rs2 ? enc_r(0, 0, rd, 0, rs2) : enc_i(0x67, 0, 0, rd, 0);
			return rs2 ? enc_r(0, 0, rd, rd, rs2) : rd ? enc_i(0x67, 0, 1, rd, 0) : 0x100073;
		case 6: return enc_s(rs2, 2, (c >> 9 & 15) << 2 | (c >> 7 & 3) << 6);
		default: return 0;
	}
}

// ---- system calls ----

static void syscall_(void) {
	uint32_t a = x[10], b = x[11], c = x[12];
	int32_t result = -1;
	switch (x[17]) {
		case 93: exit((int)a);
		case 64: result = write((int)a, at(b), c); break;
		case 63: result = read((int)a, at(b), c); break;
		case 62: result = (int32_t)lseek((int)a, (int32_t)b, (int)c); break;
		case 57: result = close((int)a); break;
		case 1024: result = open((char*)at(a), b ? O_RDWR | O_CREAT | O_TRUNC : O_RDONLY, 0644); break;
		case 214:
			if (heap_end + a <= BASE + SIZE - 0x100000) {
				result = (int32_t)heap_end;
				heap_end += a;
			}
			break;
		default: die("unknown system call", x[17]);
	}
	x[10] = (uint32_t)result;
}

static void load(const char* path) {
	FILE* f = fopen(path, "rb");
	if (!f) {
		perror(path);
		exit(99);
	}
	static uint32_t file[1 << 24];
	size_t size = fread(file, 1, sizeof(file), f);
	fclose(f);
	const uint8_t* elf = (const uint8_t*)file;
	if (size < 52 || memcmp(elf, "\177ELF\1\1", 6)) {
		fprintf(stderr, "%s: not a 32-bit ELF\n", path);
		exit(99);
	}
	unsigned segments = *(const uint16_t*)(elf + 44);
	for (unsigned i = 0; i < segments; i++) {
		const uint32_t* ph = (const uint32_t*)(elf + file[7] + 32 * i);
		if (ph[0] != 1) continue;
		at(ph[2] + ph[5]);
		memcpy(at(ph[2]), elf + ph[1], ph[4]);
		if (ph[2] + ph[5] > heap_end) heap_end = ph[2] + ph[5];
	}
	heap_end = (heap_end + 15) & ~15u;
	pc = file[6];
}

static uint32_t divide(uint32_t f3, uint32_t a, uint32_t b) {
	int overflow = a == 0x80000000u && b == ~0u;
	switch (f3) {
		case 4: return !b ? ~0u : overflow ? a : (uint32_t)((int32_t)a / (int32_t)b);
		case 5: return !b ? ~0u : a / b;
		case 6: return !b ? a : overflow ? 0 : (uint32_t)((int32_t)a % (int32_t)b);
		default: return !b ? a : a % b;
	}
}

int main(int argc, char** argv) {
	if (argc < 2) {
		fprintf(stderr, "usage: rvsim program.elf arguments...\n");
		return 99;
	}
	mem = calloc(1, SIZE);
	load(argv[1]);
	static uint32_t expanded[65536];
	for (uint32_t c = 0; c < 65536; c++) {
		if ((c & 3) != 3) expanded[c] = expand(c);
	}

	// The program's argv starts with its own arguments, without its name
	uint32_t vector = BASE + SIZE - 0x1000, text = vector + 256;
	for (int i = 2; i < argc; i++) {
		uint32_t length = (uint32_t)strlen(argv[i]) + 1;
		if (i > 60 || text + length > BASE + SIZE) die("too many arguments", 0);
		memcpy(at(text), argv[i], length);
		memcpy(at(vector + 4 * (uint32_t)(i - 2)), &text, 4);
		text += length;
	}
	x[2] = vector - 16;
	x[10] = (uint32_t)(argc - 2);
	x[11] = vector;

	uint64_t limit = getenv("RVLIMIT") ? strtoull(getenv("RVLIMIT"), NULL, 0) : ~0ull;
	for (;;) {
		if (__builtin_expect(count >= limit, 0)) die("limit reached", 0);
		uint16_t low;
		memcpy(&low, at(pc), 2);
		uint32_t w, next;
		if ((low & 3) == 3) {
			w = load32(pc);
			next = pc + 4;
		} else {
			w = expanded[low];
			next = pc + 2;
			if (!w) die("illegal instruction", low);
		}
		++count;
		uint32_t rd = w >> 7 & 31, f3 = w >> 12 & 7, a = x[w >> 15 & 31], b = x[w >> 20 & 31], v = 0;
		int32_t imm = (int32_t)w >> 20;
		int writes = 1;
		switch (w & 127) {
			case 0x37: v = w & ~4095u; break;
			case 0x17: v = pc + (w & ~4095u); break;
			case 0x6F:
				v = next;
				next = pc +
				       sext((w >> 31) << 20 | (w >> 12 & 255) << 12 | (w >> 20 & 1) << 11 | (w >> 21 & 1023) << 1, 21);
				jumps[n_jumps++ & 63] = next;
				break;
			case 0x67:
				v = next;
				next = (a + imm) & ~1u;
				jumps[n_jumps++ & 63] = next;
				break;
			case 0x63: {
				int taken;
				switch (f3) {
					case 0: taken = a == b; break;
					case 1: taken = a != b; break;
					case 4: taken = (int32_t)a < (int32_t)b; break;
					case 5: taken = (int32_t)a >= (int32_t)b; break;
					case 6: taken = a < b; break;
					case 7: taken = a >= b; break;
					default: die("illegal instruction", w); return 99;
				}
				if (taken) {
					next =
						pc + sext((w >> 31) << 12 | (w >> 7 & 1) << 11 | (w >> 25 & 63) << 5 | (w >> 8 & 15) << 1, 13);
				}
				writes = 0;
				break;
			}
			case 0x03: {
				uint32_t from = a + imm;
				uint16_t half;
				switch (f3) {
					case 0: v = (uint32_t)(int8_t)*at(from); break;
					case 1:
						memcpy(&half, at(from), 2);
						v = (uint32_t)(int16_t)half;
						break;
					case 2: v = load32(from); break;
					case 4: v = *at(from); break;
					case 5:
						memcpy(&half, at(from), 2);
						v = half;
						break;
					default: die("illegal instruction", w);
				}
				break;
			}
			case 0x23:
				if (f3 > 2) die("illegal instruction", w);
				memcpy(at(a + (((int32_t)w >> 25) * 32 | (int32_t)(w >> 7 & 31))), &b, 1u << f3);
				writes = 0;
				break;
			case 0x13:
				switch (f3) {
					case 0: v = a + imm; break;
					case 1: v = a << (imm & 31); break;
					case 2: v = (int32_t)a < imm; break;
					case 3: v = a < (uint32_t)imm; break;
					case 4: v = a ^ imm; break;
					case 5: v = w >> 30 & 1 ? (uint32_t)((int32_t)a >> (imm & 31)) : a >> (imm & 31); break;
					case 6: v = a | imm; break;
					default: v = a & imm; break;
				}
				break;
			case 0x33:
				if (w >> 25 == 1) {
					switch (f3) {
						case 0: v = a * b; break;
						case 1: v = (uint32_t)((uint64_t)((int64_t)(int32_t)a * (int32_t)b) >> 32); break;
						case 2: v = (uint32_t)((uint64_t)((int64_t)(int32_t)a * (int64_t)b) >> 32); break;
						case 3: v = (uint32_t)((uint64_t)a * b >> 32); break;
						default: v = divide(f3, a, b); break;
					}
					break;
				}
				if (w >> 25 & ~32u) die("illegal instruction", w);
				switch (f3) {
					case 0: v = w >> 30 & 1 ? a - b : a + b; break;
					case 1: v = a << (b & 31); break;
					case 2: v = (int32_t)a < (int32_t)b; break;
					case 3: v = a < b; break;
					case 4: v = a ^ b; break;
					case 5: v = w >> 30 & 1 ? (uint32_t)((int32_t)a >> (b & 31)) : a >> (b & 31); break;
					case 6: v = a | b; break;
					default: v = a & b; break;
				}
				break;
			case 0x0F: writes = 0; break; // fences: nothing is cached
			case 0x2F: {
				uint32_t old = load32(a), to;
				v = old;
				switch (w >> 27) {
					case 0: to = old + b; break;
					case 1: to = b; break;
					case 2: to = old; break; // lr
					case 3:                  // sc always works
						to = b;
						v = 0;
						break;
					case 4: to = old ^ b; break;
					case 8: to = old | b; break;
					case 12: to = old & b; break;
					default: die("illegal instruction", w); return 99;
				}
				memcpy(at(a), &to, 4);
				break;
			}
			case 0x73:
				if (w == 0x73) {
					syscall_();
					writes = 0;
				} else if (w >> 20 == 0xC02 || w >> 20 == 0xB02) { // instret
					v = (uint32_t)count;
				} else {
					die("illegal instruction", w);
				}
				break;
			default: die("illegal instruction", w);
		}
		if (writes && rd) x[rd] = v;
		pc = next;
	}
}
