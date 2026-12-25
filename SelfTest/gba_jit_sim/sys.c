// What newlib needs from the system, as system calls to rvsim.c.
#include <reent.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <sys/types.h>

static long call(long number, long a, long b, long c) {
	register long a7 asm("a7") = number;
	register long a0 asm("a0") = a;
	register long a1 asm("a1") = b;
	register long a2 asm("a2") = c;
	asm volatile("ecall" : "+r"(a0) : "r"(a7), "r"(a1), "r"(a2) : "memory");
	return a0;
}

void _exit(int code) {
	call(93, code, 0, 0);
	for (;;) {
	}
}
int _write(int fd, const void* p, int n) {
	return call(64, fd, (long)p, n);
}
int _read(int fd, void* p, int n) {
	return call(63, fd, (long)p, n);
}
off_t _lseek(int fd, off_t offset, int whence) {
	return call(62, fd, (long)offset, whence);
}
int _close(int fd) {
	return call(57, fd, 0, 0);
}
int _open(const char* path, int flags, ...) {
	return call(1024, (long)path, flags & 3, 0);
}
void* _sbrk(int n) {
	return (void*)call(214, n, 0, 0);
}
int _fstat(int fd, struct stat* st) {
	st->st_mode = fd < 3 ? S_IFCHR : S_IFREG;
	st->st_blksize = 4096;
	if (fd > 2) {
		off_t at = _lseek(fd, 0, 1);
		st->st_size = _lseek(fd, 0, 2);
		_lseek(fd, at, 0);
	}
	return 0;
}
int _stat(const char* path, struct stat* st) {
	return -1;
}
int _isatty(int fd) {
	return fd < 3;
}
int _getpid(void) {
	return 1;
}
int _kill(int pid, int signal) {
	_exit(98);
}
int _unlink(const char* path) {
	return -1;
}
int _link(const char* from, const char* to) {
	return -1;
}
int _gettimeofday(void* tv, void* tz) { // always the same: runs must not differ
	long* t = tv;
	t[0] = 1700000000;
	t[1] = t[2] = 0;
	return 0;
}
struct _reent* __getreent(void) {
	return _GLOBAL_REENT;
}
void _init(void) {}
void _fini(void) {}

int main(int, char**);
void start_c(int argc, char** argv) {
	exit(main(argc, argv));
}
asm(".globl _start\n_start:\n.option push\n.option norelax\nla gp, __global_pointer$\n.option pop\nj start_c\n");

// There is only one thread
int sched_yield(void) {
	return 0;
}

// From mGBA's version.c, which the build generates
const char* const binaryName = "mgba";
const char* const projectName = "mGBA";
const char* const projectVersion = "test";
