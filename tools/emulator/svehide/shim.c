// Test-only: hides the SVE hwcaps that the Android emulator's kernel wrongly reports on Apple M4
// hosts (SME without SVE), so OpenCV's TBB doesn't execute rdvl and die with SIGILL.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <sys/auxv.h>
#include <android/log.h>

unsigned long getauxval(unsigned long type) {
    static unsigned long (*real)(unsigned long) = 0;
    if (!real) real = (unsigned long (*)(unsigned long)) dlsym(RTLD_NEXT, "getauxval");
    unsigned long v = real(type);
    if (type == AT_HWCAP2) {
        unsigned long sve = (1UL << 1) | (1UL << 2) | (1UL << 3) | (1UL << 4) | (1UL << 5) | (1UL << 6) |
                            (1UL << 9) | (1UL << 10) | (1UL << 11) | (1UL << 12);
        v &= ~sve;
    }
    return v;
}
