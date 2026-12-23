/*
 * Tests of src/asio_backend.cpp against a scripted ASIO driver.
 *
 * The host API (ASIO*()) and the driver list are replaced, so this runs on any
 * Windows machine without audio hardware.
 */
#include "asio_backend.h"
#include "asiosys.h"
#include "asio.h"
#include "asiodrivers.h"

#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>

static int g_failures = 0, g_checks = 0;
#define CHECK(cond)                                                           \
    do {                                                                      \
        g_checks++;                                                           \
        if (!(cond)) {                                                        \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);   \
            g_failures++;                                                     \
        }                                                                     \
    } while (0)

/* ---------- scripted driver ---------- */

static struct FakeDriver {
    std::vector<std::string> names{"First ASIO"};
    std::string loaded;
    long min = 64, max = 2048, preferred = 512, granularity = 64;
    long only_size = 0; /* createBuffers() accepts nothing else if set */
    long type = ASIOSTInt32LSB;
    double rate = 48000.0;
    bool rate_locked = false;
    long created = 0;
    ASIOCallbacks cb{};
    double in[2][2][4096];  /* [half][channel], large enough for any type */
    double out[2][2][4096];
} drv;

AsioDrivers *asioDrivers = 0;
AsioDriverList::AsioDriverList() : lpdrvlist(0), numdrv(0) {}
AsioDriverList::~AsioDriverList() {}
LONG AsioDriverList::asioGetNumDev() { return (LONG)drv.names.size(); }
/* Same truncation rules as the SDK's asiolist.cpp. */
LONG AsioDriverList::asioGetDriverName(int id, char *name, int size) {
    const std::string &n = drv.names[(size_t)id];
    if ((int)n.size() < size) strcpy(name, n.c_str());
    else {
        memcpy(name, n.c_str(), (size_t)size - 4);
        strcpy(name + size - 4, "...");
    }
    return 0;
}
AsioDrivers::AsioDrivers() { curIndex = -1; }
AsioDrivers::~AsioDrivers() {}
bool AsioDrivers::loadDriver(char *name) {
    char dname[64];
    for (int i = 0; i < asioGetNumDev(); i++) {
        asioGetDriverName(i, dname, 32);
        if (strcmp(name, dname) == 0) { drv.loaded = drv.names[(size_t)i]; return true; }
    }
    return false;
}
void AsioDrivers::removeCurrentDriver() {}

ASIOError ASIOInit(ASIODriverInfo *) { return ASE_OK; }
ASIOError ASIOExit(void) { return ASE_OK; }
ASIOError ASIOStart(void) { return ASE_OK; }
ASIOError ASIOStop(void) { return ASE_OK; }
ASIOError ASIOGetChannels(long *in, long *out) { *in = *out = 2; return ASE_OK; }
ASIOError ASIOGetBufferSize(long *mn, long *mx, long *pref, long *gran) {
    *mn = drv.min; *mx = drv.max; *pref = drv.preferred; *gran = drv.granularity;
    return ASE_OK;
}
ASIOError ASIOCanSampleRate(ASIOSampleRate) { return ASE_OK; }
ASIOError ASIOGetSampleRate(ASIOSampleRate *r) { *r = drv.rate; return ASE_OK; }
ASIOError ASIOSetSampleRate(ASIOSampleRate r) {
    if (!drv.rate_locked) drv.rate = r;
    return ASE_OK;
}
ASIOError ASIOGetChannelInfo(ASIOChannelInfo *info) { info->type = drv.type; return ASE_OK; }
ASIOError ASIOCreateBuffers(ASIOBufferInfo *infos, long n, long size, ASIOCallbacks *cb) {
    if (drv.only_size && size != drv.only_size) return ASE_InvalidMode;
    drv.created = size;
    drv.cb = *cb;
    for (long i = 0; i < n; i++)
        for (int half = 0; half < 2; half++)
            infos[i].buffers[half] = infos[i].isInput ? (void *)drv.in[half][infos[i].channelNum]
                                                      : (void *)drv.out[half][infos[i].channelNum];
    return ASE_OK;
}
ASIOError ASIODisposeBuffers(void) { return ASE_OK; }
ASIOError ASIOOutputReady(void) { return ASE_OK; }

/* ---------- helpers ---------- */

static int32_t g_captured[2];
static int32_t g_play[2];
static int callback(const int32_t *const *in, int32_t *const *out, int, void *) {
    for (int i = 0; i < 2; i++) {
        if (in) g_captured[i] = in[0][i];
        if (out) out[0][i] = g_play[i];
    }
    return 0;
}

static AudioBackend *open_backend(int buffer, int in_ch, const char *device = "", int *rc = NULL) {
    AudioBackend *ab = asio_backend_create();
    int r = ab->vtable->init(ab, device, 48000, in_ch, in_ch ? 0 : 1, NULL, NULL, buffer, callback, NULL);
    if (rc) *rc = r;
    return ab;
}
static void close_backend(AudioBackend *ab) {
    ab->vtable->destroy(ab);
    free(ab);
}
static long negotiated(int request) {
    AudioBackend *ab = open_backend(request, 1);
    long size = ab->buffer_size;
    CHECK(size == drv.created);
    close_backend(ab);
    return size;
}

/* ---------- tests ---------- */

static void test_buffer_size() {
    drv = FakeDriver();
    CHECK(negotiated(256) == 256);
    CHECK(negotiated(16) == 64);
    CHECK(negotiated(4096) == 2048);
    CHECK(negotiated(200) == 192);
    drv.min = 144; /* steps count from min, 256 itself is invalid */
    CHECK(negotiated(256) == 208);
    drv = FakeDriver();
    drv.granularity = -1; /* powers of two */
    CHECK(negotiated(200) == 128);
    CHECK(negotiated(256) == 256);
    drv = FakeDriver();
    drv.only_size = 512; /* fixed by the driver's control panel */
    CHECK(negotiated(256) == 512);
}

static void test_driver_selection() {
    drv = FakeDriver();
    drv.names = {"Voicemeeter Virtual ASIO Insert", "Voicemeeter Virtual ASIO",
                 "A driver with a name longer than thirty-two characters"};
    close_backend(open_backend(256, 1, "Voicemeeter Virtual ASIO"));
    CHECK(drv.loaded == "Voicemeeter Virtual ASIO");
    close_backend(open_backend(256, 1, "Insert"));
    CHECK(drv.loaded == "Voicemeeter Virtual ASIO Insert");
    int rc = -1;
    close_backend(open_backend(256, 1, "longer than", &rc));
    CHECK(rc == 0 && drv.loaded == drv.names[2]);
}

static void test_driver_messages() {
    drv = FakeDriver();
    AudioBackend *ab = open_backend(256, 1);
    CHECK(drv.cb.asioMessage(kAsioEngineVersion, 0, NULL, NULL) == 2);
    CHECK(drv.cb.asioMessage(kAsioSelectorSupported, kAsioResetRequest, NULL, NULL) == 1);
    CHECK(drv.cb.asioMessage(kAsioSelectorSupported, kAsioSupportsTimeInfo, NULL, NULL) == 0);
    CHECK(drv.cb.sampleRateDidChange != NULL);
    drv.cb.sampleRateDidChange(48000.0);
    CHECK(ab->needs_restart == 0);
    drv.cb.sampleRateDidChange(44100.0);
    CHECK(ab->needs_restart == 1);
    ab->needs_restart = 0;
    CHECK(drv.cb.asioMessage(kAsioResetRequest, 0, NULL, NULL) == 1);
    CHECK(ab->needs_restart == 1);
    close_backend(ab);

    drv.rate_locked = true;
    drv.rate = 44100.0;
    ab = open_backend(256, 1);
    CHECK(ab->sample_rate == 44100);
    close_backend(ab);
}

template <typename T> static void check_format(long type, T in0, T in1, int32_t want0, int32_t want1) {
    drv = FakeDriver();
    drv.type = type;
    AudioBackend *ab = open_backend(64, 1);
    T in[2] = {in0, in1};
    memcpy(drv.in[0][0], in, sizeof(in));
    drv.cb.bufferSwitch(0, ASIOTrue);
    CHECK(g_captured[0] == want0 && g_captured[1] == want1);
    close_backend(ab);

    ab = open_backend(64, 0);
    g_play[0] = want0;
    g_play[1] = want1;
    drv.cb.bufferSwitch(1, ASIOTrue);
    CHECK(memcmp(drv.out[1][0], in, sizeof(in)) == 0);
    close_backend(ab);
}

static void test_sample_formats() {
    check_format<int32_t>(ASIOSTInt32LSB, 0x12345678, INT32_MIN, 0x12345678, INT32_MIN);
    check_format<int32_t>(ASIOSTInt32LSB24, 0x123456, -2, 0x12345600, -512);
    check_format<int32_t>(ASIOSTInt32LSB16, 0x1234, -1, 0x12340000, -65536);
    check_format<int16_t>(ASIOSTInt16LSB, 0x1234, -1, 0x12340000, -65536);
    check_format<float>(ASIOSTFloat32LSB, 1.0f, -1.0f, INT32_MAX, INT32_MIN); /* clipped input */
    check_format<double>(ASIOSTFloat64LSB, 0.5, -0.25, 1 << 30, -(1 << 29));

    /* Unknown layouts must be refused, not played as noise. */
    drv = FakeDriver();
    drv.type = ASIOSTInt32MSB;
    int rc = 0;
    close_backend(open_backend(64, 0, "", &rc));
    CHECK(rc != 0);
}

int main() {
    test_buffer_size();
    test_driver_selection();
    test_driver_messages();
    test_sample_formats();
    printf("asio backend tests: %d checks, %d failure(s)\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
