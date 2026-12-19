#include "rt_thread.h"

#include <stdio.h>
#include <string.h>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <avrt.h>
#elif defined(__APPLE__)
#include <time.h>
#include <pthread.h>
#include <pthread/qos.h>
#include <mach/mach.h>
#include <mach/thread_policy.h>
#include <mach/mach_time.h>
#include <sys/mman.h>
#else
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <errno.h>
#include <time.h>
#endif

void rt_log_warn_once(const char *msg) {
    fprintf(stderr, "%s\n", msg);
}

double rt_monotonic_seconds(void) {
#ifdef _WIN32
    static LARGE_INTEGER freq;
    static int have_freq = 0;
    if (!have_freq) {
        QueryPerformanceFrequency(&freq);
        have_freq = 1;
    }
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    return freq.QuadPart > 0 ? (double)c.QuadPart / (double)freq.QuadPart : 0.0;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}

int rt_raise_thread_priority(void) {
#ifdef _WIN32
    /* Register with MMCSS Pro Audio like njbridge's Pxthread.  This keeps the
     * receiver network thread scheduled promptly without the harsher
     * TIME_CRITICAL class that can starve software ASIO engines.  Fall back to
     * ABOVE_NORMAL when MMCSS is unavailable. */
    DWORD task_index = 0;
    HANDLE avrt = AvSetMmThreadCharacteristicsA("Pro Audio", &task_index);
    if (avrt) {
        if (!AvSetMmThreadPriority(avrt, AVRT_PRIORITY_HIGH)) {
            AvRevertMmThreadCharacteristics(avrt);
            if (!SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL)) {
                rt_log_warn_once("rt: SetThreadPriority(ABOVE_NORMAL) failed (continuing at default)");
                return -1;
            }
        }
        return 0;
    }
    if (!SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL)) {
        rt_log_warn_once("rt: SetThreadPriority(ABOVE_NORMAL) failed (continuing at default)");
        return -1;
    }
    return 0;
#elif defined(__APPLE__)
    /* QoS works without privileges and remains in effect even when the
     * kernel accepts the real-time policy but a virtualized runner cannot
     * honour it. */
    int qos_ok = pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0) == 0;
    /* THREAD_TIME_CONSTRAINT_POLICY is the real-time class. We size the
     * period for a typical 128-sample buffer at 48 kHz (~2.67 ms) - it
     * just needs to be in the right ballpark, the kernel scales. */
    struct thread_time_constraint_policy policy;
    mach_timebase_info_data_t            tb;
    if (mach_timebase_info(&tb) != KERN_SUCCESS) {
        if (!qos_ok) rt_log_warn_once("rt: mach_timebase_info failed");
        return qos_ok ? 0 : -1;
    }
    /* ns -> abs */
    double ns_to_abs   = (double)tb.denom / (double)tb.numer;
    policy.period      = (uint32_t)(2700000.0 * ns_to_abs); /* 2.7ms */
    policy.computation = (uint32_t)(500000.0 * ns_to_abs);  /* 500us */
    policy.constraint  = (uint32_t)(2700000.0 * ns_to_abs);
    policy.preemptible = 1;
    if (thread_policy_set(mach_thread_self(), THREAD_TIME_CONSTRAINT_POLICY, (thread_policy_t)&policy,
                          THREAD_TIME_CONSTRAINT_POLICY_COUNT) != KERN_SUCCESS) {
        if (!qos_ok) {
            rt_log_warn_once("rt: thread_policy_set failed (continuing at default)");
            return -1;
        }
    }
    return 0;
#else
    /* Try SCHED_FIFO at moderate priority. Without CAP_SYS_NICE / rtprio
     * rlimit this returns EPERM - we just warn and continue. */
    struct sched_param param;
    memset(&param, 0, sizeof(param));
    int policy   = SCHED_FIFO;
    int max_prio = sched_get_priority_max(policy);
    int min_prio = sched_get_priority_min(policy);
    int target   = min_prio + (max_prio - min_prio) * 3 / 4;
    param.sched_priority = target;
    if (pthread_setschedparam(pthread_self(), policy, &param) != 0) {
        rt_log_warn_once("rt: pthread_setschedparam(SCHED_FIFO) failed (try `ulimit -r 95` or run as root)");
        return -1;
    }
    return 0;
#endif
}

int rt_lock_memory(void) {
#ifdef _WIN32
    /* Best-effort: raise our minimum working set so the OS keeps pages
     * resident under normal load. Doesn't truly pin like mlockall but
     * doesn't require SeLockMemoryPrivilege either. */
    SIZE_T min_ws = 0, max_ws = 0;
    if (!GetProcessWorkingSetSize(GetCurrentProcess(), &min_ws, &max_ws)) {
        return -1;
    }
    SIZE_T new_min = 64 * 1024 * 1024; /* 64 MiB - far above what we use */
    SIZE_T new_max = max_ws < new_min * 2 ? new_min * 2 : max_ws;
    if (!SetProcessWorkingSetSizeEx(GetCurrentProcess(), new_min, new_max, QUOTA_LIMITS_HARDWS_MIN_ENABLE)) {
        rt_log_warn_once("rt: SetProcessWorkingSetSizeEx failed (continuing)");
        return -1;
    }
    return 0;
#elif defined(__APPLE__)
    /* macOS has no mlockall. THREAD_TIME_CONSTRAINT_POLICY (set above)
     * already prevents the kernel from paging out real-time threads. */
    (void)0;
    return 0;
#else
    /* Lock what is already allocated, but do not use MCL_FUTURE.  With a
     * normal RLIMIT_MEMLOCK, MCL_FUTURE makes a later pthread_create() fail
     * with EAGAIN because the new thread stack can no longer be locked.  The
     * audio buffers are allocated before this call; future allocations are
     * small and rare. */
    if (mlockall(MCL_CURRENT) != 0) {
        rt_log_warn_once("rt: mlockall failed (try ulimit -l unlimited or set RLIMIT_MEMLOCK)");
        return -1;
    }
    return 0;
#endif
}
