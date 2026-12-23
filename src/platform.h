#ifndef ULLLAS_PLATFORM_H
#define ULLLAS_PLATFORM_H

/* What differs between operating systems outside audio and sockets: the clock,
 * waiting, and being asked to quit. */

#ifdef __cplusplus
extern "C" {
#endif

/* Monotonic time in seconds.  The first call has to happen before any other
 * thread exists. */
double mono_seconds(void);

void sleep_ms(unsigned ms);
/* Wait on the main thread. */
void main_sleep_ms(unsigned ms);

/* Ctrl-C, SIGTERM, closing the console etc. make app_should_run() return 0. */
void app_catch_signals(void);
int  app_should_run(void);
/* Everything is shut down, the process may go away now. */
void app_finished(void);

#ifdef __cplusplus
}
#endif

#endif
