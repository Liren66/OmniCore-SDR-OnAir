// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/abort_guard.h"
#include <csetjmp>
#include <csignal>
#include <mutex>

namespace dect2 {
namespace {

#ifdef _WIN32
using Jump = jmp_buf;
#if defined(__x86_64__) || defined(_M_X64)
#define ONAIR_SETJMP(b) _setjmp((b), nullptr)   // no frame: longjmp then goes straight back instead of unwinding through the library
#else
#define ONAIR_SETJMP(b) setjmp(b)
#endif
#define ONAIR_LONGJMP(b) longjmp((b), 1)
#else
using Jump = sigjmp_buf;
#define ONAIR_SETJMP(b) sigsetjmp((b), 1)       // with the signal mask: abort() changes it on some systems
#define ONAIR_LONGJMP(b) siglongjmp((b), 1)
#endif

std::mutex gOne;                      // one piece of guarded work at a time: two threads inside abort() at once still end the program on macOS
thread_local Jump* tJump = nullptr;   // where this thread goes back to when guarded work calls abort()

// The crash reporter's handler (or none) was there before: an abort() outside guarded work goes to it as if this one did not exist
#ifdef _WIN32
void (*gBefore)(int) = SIG_DFL;
void onAbort(int sig) {
    if (Jump* j = tJump) {
        tJump = nullptr;
        signal(SIGABRT, onAbort);   // Windows takes a handler away when it calls it
        ONAIR_LONGJMP(*j);
    }
    signal(SIGABRT, gBefore);
    if (gBefore != SIG_DFL && gBefore != SIG_IGN) gBefore(sig);
}
void install() { gBefore = signal(SIGABRT, onAbort); if (gBefore == SIG_ERR) gBefore = SIG_DFL; }
#else
struct sigaction gBefore;
void onAbort(int sig) {
    if (Jump* j = tJump) { tJump = nullptr; ONAIR_LONGJMP(*j); }
    sigaction(SIGABRT, &gBefore, nullptr);
    raise(sig);   // comes in when this handler returns, to the handler before this one
}
void install() {
    struct sigaction sa {};
    sa.sa_handler = onAbort;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGABRT, &sa, &gBefore);
}
#endif

}  // namespace

bool runGuarded(void (*work)(void*), void* arg) {
    static std::once_flag once;
    std::call_once(once, install);
    gOne.lock();                       // not a lock_guard: nothing with a destructor may live across the jump
    Jump here;
    if (ONAIR_SETJMP(here) != 0) {     // came back from abort(); onAbort() cleared tJump
        gOne.unlock();
        return false;
    }
    tJump = &here;
    work(arg);
    tJump = nullptr;
    gOne.unlock();
    return true;
}

}  // namespace dect2
