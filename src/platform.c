#include "platform.h"

#ifdef ULLLAS_TEST_BACKEND
#include "test_report.h"
#endif
#ifdef ULLLAS_TEST_VIRTUAL_TIME
double test_virtual_seconds(void); /* tests/stream_tests.c */
#endif

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

static volatile LONG g_running  = 1;
static volatile LONG g_finished = 0;

static BOOL WINAPI ctrl_handler(DWORD type) {
    InterlockedExchange(&g_running, 0);
    if (type != CTRL_C_EVENT && type != CTRL_BREAK_EVENT) {
        /* Closing the console, logoff, shutdown: Windows kills the process as
         * soon as this handler returns.  Give main() time to stop the ASIO
         * driver first (the system itself allows about 5 s). */
        for (int i = 0; i < 90 && !InterlockedExchangeAdd(&g_finished, 0); i++) Sleep(50);
    }
    return TRUE;
}

static int running(void) {
    return (int)InterlockedExchangeAdd(&g_running, 0);
}

void app_catch_signals(void) {
    SetConsoleCtrlHandler(ctrl_handler, TRUE);
}

void app_finished(void) {
    InterlockedExchange(&g_finished, 1);
}

void sleep_ms(unsigned ms) {
    Sleep(ms);
}

/* The main thread owns the window the ASIO backend hands to the driver, so it
 * has to process messages: otherwise the driver's own messages are never
 * delivered and every program that broadcasts one hangs. */
void main_sleep_ms(unsigned ms) {
    DWORD start = GetTickCount(), waited = 0;
    while (waited < ms) {
        MSG msg;
        MsgWaitForMultipleObjects(0, NULL, FALSE, ms - waited, QS_ALLINPUT);
        while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) DispatchMessageA(&msg);
        waited = GetTickCount() - start;
    }
}
#else
#include <signal.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_running = 1;

static void sig_handler(int sig) {
    (void)sig;
    g_running = 0;
}

static int running(void) {
    return (int)g_running;
}

void app_catch_signals(void) {
    signal(SIGINT, sig_handler);
    signal(SIGTERM, sig_handler);
}

void app_finished(void) {
}

void sleep_ms(unsigned ms) {
    usleep(ms * 1000);
}

void main_sleep_ms(unsigned ms) {
    sleep_ms(ms);
}
#endif

int app_should_run(void) {
#ifdef ULLLAS_TEST_BACKEND
    if (test_backend_should_stop()) return 0;
#endif
    return running();
}

double mono_seconds(void) {
#ifdef ULLLAS_TEST_VIRTUAL_TIME
    return test_virtual_seconds();
#elif defined(_WIN32)
    static LARGE_INTEGER freq;
    LARGE_INTEGER        c;
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)freq.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}
