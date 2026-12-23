#include "audio.h"

#include <stdio.h>
#include <string.h>

#ifdef HAS_ASIO
extern AudioBackend *asio_backend_create(void);
#endif
#ifdef HAS_COREAUDIO
extern AudioBackend *coreaudio_backend_create(void);
#endif
#ifdef HAS_JACK
extern AudioBackend *jack_backend_create(void);
#endif
#ifdef ULLLAS_TEST_BACKEND
#include "test_report.h"
#endif

AudioBackend *audio_backend_create(const char *backend_name, const char *client_name) {
    AudioBackend *ab = NULL;
#ifdef ULLLAS_TEST_BACKEND
    if (strcmp(backend_name, "null") == 0) ab = test_backend_create();
#endif
#ifdef HAS_ASIO
    if (!ab && strcmp(backend_name, "asio") == 0) ab = asio_backend_create();
#endif
#ifdef HAS_COREAUDIO
    if (!ab && strcmp(backend_name, "coreaudio") == 0) ab = coreaudio_backend_create();
#endif
#ifdef HAS_JACK
    if (!ab && strcmp(backend_name, "jack") == 0) ab = jack_backend_create();
#endif
    if (!ab) {
        fprintf(stderr, "No supported backend available for '%s'\n", backend_name);
        return NULL;
    }
    ab->client_name = client_name;
    return ab;
}
