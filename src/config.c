#include "config.h"
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define strcasecmp _stricmp
#define ulllas_strtok strtok_s
#else
#include <strings.h>
#define ulllas_strtok strtok_r
#endif

static void config_set_defaults(Config *cfg) {
    memset(cfg, 0, sizeof(Config));
    cfg->is_sender      = false;
    cfg->sample_rate    = 48000;
    cfg->bit_depth      = 24;
    cfg->buffer_size    = 128;
    cfg->port           = 9000;
    cfg->use_multicast  = true;
    cfg->jitter_packets = 2;
    cfg->jitter_set    = false;
    cfg->plc            = false;
    cfg->fec_group_size = 0;
    cfg->drift_comp     = false;
    cfg->list_devices   = false;
    cfg->verbose        = false;
#ifdef __APPLE__
    strncpy(cfg->backend, "coreaudio", sizeof(cfg->backend) - 1);
#elif defined(__linux__)
    strncpy(cfg->backend, "jack", sizeof(cfg->backend) - 1);
#else
    strncpy(cfg->backend, "asio", sizeof(cfg->backend) - 1);
#endif
    strncpy(cfg->bind_addr, "0.0.0.0", sizeof(cfg->bind_addr) - 1);
    strncpy(cfg->iface_addr, "0.0.0.0", sizeof(cfg->iface_addr) - 1);
    cfg->device_name[0] = '\0';
    cfg->target_addr[0] = '\0';
}

/* Strict unsigned-integer parser for CLI numeric options.  Rejects empty
 * strings, signs, trailing garbage, non-digits and overflow. */
static int parse_uint_strict(const char *s, unsigned long max_value, unsigned long *out) {
    if (!s || !*s) return -1;
    for (const char *p = s; *p; p++) {
        if (*p < '0' || *p > '9') return -1;
    }
    errno      = 0;
    char *end  = NULL;
    unsigned long v = strtoul(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v > max_value) return -1;
    *out = v;
    return 0;
}

/* Parse a comma-separated list of channel indices.  Returns the number of
 * entries (>0) on success, or -1 on empty, malformed, out-of-range lists. */
static int parse_channels(const char *s, int *map, int max_ch) {
    if (!s || !*s) return -1;
    const char *p = s;
    int         count = 0;
    for (;;) {
        if (*p == '\0' || *p == ',') return -1;
        if (count >= max_ch) return -1;
        errno = 0;
        char *end = NULL;
        long  v   = strtol(p, &end, 10);
        if (errno != 0 || end == p || v < 0 || v > 1023) return -1;
        map[count++] = (int)v;
        if (*end == '\0') break;
        if (*end != ',') return -1;
        p = end + 1;
    }
    return count > 0 ? count : -1;
}

static int parse_option_uint(const char *option, const char *value, unsigned long max_value,
                             unsigned long *out) {
    if (parse_uint_strict(value, max_value, out) != 0) {
        fprintf(stderr, "Invalid value for %s: '%s'\n", option, value ? value : "");
        return -1;
    }
    return 0;
}

void config_print_usage(const char *prog) {
    fprintf(stderr,
            "ULLLAS - Ultra Low Latency LAN Audio Streamer v2.1.0\n\n"
            "Usage: %s <mode> [options]\n\n"
            "Modes:\n"
            "  send     Capture local audio and stream to network\n"
            "  recv     Receive network audio and play locally\n\n"
            "Options:\n"
            "  --backend <name>       Audio backend: coreaudio (macOS), asio (Windows), jack (Linux)\n"
            "                          [default: auto (platform-dependent)]\n"
            "  --device <name>        Audio device name (list with --list-devices)\n"
            "  --jack-name <name>     Stable JACK client name (aliases: --client-name, --name).\n"
            "                          Use a unique name per instance so saved routings survive.\n"
            "  --in-channels <a,b,..>  Input channel indices to capture (sender)\n"
            "  --out-channels <a,b,..> Output channel indices to play to (receiver)\n"
            "  --sample-rate <hz>     Sample rate [default: 48000] (ignored on JACK)\n"
            "  --bit-depth <bits>     Bit depth: 16, 24, or 32 [default: 24]\n"
            "  --buffer <samples>     Audio buffer size in samples [default: 128]\n"
            "  --target <ip>           Target IP address (sender) or multicast group (receiver)\n"
            "                          [default: 239.77.77.77]\n"
            "  --bind <ip>            Bind address for receiver [default: 0.0.0.0]\n"
            "  --port <port>          UDP port for send and receive [default: 9000]\n"
            "  --iface <ip>           Multicast interface IP. Sender: outbound iface; receiver: NIC to\n"
            "                          join group on [default: 0.0.0.0]\n"
            "  --unicast              Use unicast instead of multicast\n"
            "                          (sender: required when --target is not a multicast IP)\n"
            "  --jitter <packets>     Jitter buffer size in packets (receiver, 1-8) [default: 2]\n"
            "  --plc                  Enable packet loss concealment (receiver). Holds the last frame\n"
            "                          briefly and fades to silence on loss. Opt-in.\n"
            "  --fec <N>              Enable XOR forward error correction. Sender emits a parity\n"
            "                          packet every N data packets. Receiver delays playback by\n"
            "                          one FEC group (N+1 packets) to enable recovery. Adds latency.\n"
            "                          N in [2..16]. Sender and receiver --fec must match.\n"
            "  --drift-comp           Enable clock-drift compensation (receiver). Smoothly adjusts the\n"
            "                          sample rate via a polyphase SRC to track the sender's clock.\n"
            "                          Delay-lock loop; exact filter-distance latency accounting.\n"
            "  --list-devices         List available audio devices and exit\n"
            "  --verbose              Verbose output (peak levels in status)\n\n"
            "Multicast (default): one sender reaches all receivers on the LAN.\n"
            "  Sender:   ulllas send --in-channels 0,1\n"
            "  Receiver: ulllas recv --out-channels 0,1\n"
            "  Both default to multicast group 239.77.77.77 port 9000 - just run and go.\n\n"
            "Unicast: point-to-point between two machines with known IP addresses.\n"
            "  Sender:   ulllas send --in-channels 0,1 --target 192.168.1.100 --unicast\n"
            "  Receiver: ulllas recv --out-channels 0,1\n"
            "  Use --unicast on the sender when the target is not in the multicast range.\n\n"
            "Examples:\n"
            "  %s send --backend asio --in-channels 0,1\n"
            "  %s recv --backend asio --out-channels 0,1 --plc\n"
            "  %s send --backend jack --in-channels 0,1 --target 192.168.1.100 --unicast --fec 4\n",
            prog, prog, prog, prog);
}

int config_parse(Config *cfg, int argc, char **argv) {
    config_set_defaults(cfg);
    int in_set = 0, out_set = 0;

    if (argc < 2) {
        config_print_usage(argv[0]);
        return -1;
    }

    if (strcmp(argv[1], "send") == 0) {
        cfg->is_sender = true;
    } else if (strcmp(argv[1], "recv") == 0) {
        cfg->is_sender = false;
    } else if (strcmp(argv[1], "--help") == 0 || strcmp(argv[1], "-h") == 0) {
        config_print_usage(argv[0]);
        return -1;
    } else {
        fprintf(stderr, "Unknown mode: %s (expected 'send' or 'recv')\n", argv[1]);
        config_print_usage(argv[0]);
        return -1;
    }

    for (int i = 2; i < argc; i++) {
        if (strcmp(argv[i], "--backend") == 0 && i + 1 < argc) {
            strncpy(cfg->backend, argv[++i], sizeof(cfg->backend) - 1);
        } else if (strcmp(argv[i], "--device") == 0 && i + 1 < argc) {
            strncpy(cfg->device_name, argv[++i], sizeof(cfg->device_name) - 1);
        } else if ((strcmp(argv[i], "--jack-name") == 0 ||
                    strcmp(argv[i], "--client-name") == 0 ||
                    strcmp(argv[i], "--name") == 0) && i + 1 < argc) {
            const char *name = argv[++i];
            if (strlen(name) >= sizeof(cfg->client_name)) {
                fprintf(stderr, "Invalid --jack-name: name is too long (max %zu characters)\n",
                        sizeof(cfg->client_name) - 1);
                return -1;
            }
            snprintf(cfg->client_name, sizeof(cfg->client_name), "%s", name);
        } else if (strcmp(argv[i], "--in-channels") == 0 && i + 1 < argc) {
            int n = parse_channels(argv[++i], cfg->in_channel_map, MAX_CHANNELS);
            if (n < 0) {
                fprintf(stderr, "Invalid --in-channels list\n");
                return -1;
            }
            cfg->in_channel_count = n;
            in_set                = 1;
        } else if (strcmp(argv[i], "--out-channels") == 0 && i + 1 < argc) {
            int n = parse_channels(argv[++i], cfg->out_channel_map, MAX_CHANNELS);
            if (n < 0) {
                fprintf(stderr, "Invalid --out-channels list\n");
                return -1;
            }
            cfg->out_channel_count = n;
            out_set                = 1;
        } else if (strcmp(argv[i], "--sample-rate") == 0 && i + 1 < argc) {
            unsigned long v = 0;
            if (parse_option_uint("--sample-rate", argv[++i], UINT_MAX, &v) != 0) return -1;
            cfg->sample_rate = (unsigned int)v;
        } else if (strcmp(argv[i], "--bit-depth") == 0 && i + 1 < argc) {
            unsigned long v = 0;
            if (parse_option_uint("--bit-depth", argv[++i], UINT_MAX, &v) != 0) return -1;
            cfg->bit_depth = (unsigned int)v;
        } else if (strcmp(argv[i], "--buffer") == 0 && i + 1 < argc) {
            unsigned long v = 0;
            if (parse_option_uint("--buffer", argv[++i], UINT_MAX, &v) != 0) return -1;
            cfg->buffer_size = (unsigned int)v;
        } else if (strcmp(argv[i], "--target") == 0 && i + 1 < argc) {
            const char *val   = argv[++i];
            const char *colon = strrchr(val, ':');
            if (colon) {
                fprintf(stderr, "Warning: port in --target is ignored, use --port instead\n");
                size_t ip_len = (size_t)(colon - val);
                if (ip_len >= sizeof(cfg->target_addr)) ip_len = sizeof(cfg->target_addr) - 1;
                memcpy(cfg->target_addr, val, ip_len);
                cfg->target_addr[ip_len] = '\0';
            } else {
                strncpy(cfg->target_addr, val, sizeof(cfg->target_addr) - 1);
            }
        } else if (strcmp(argv[i], "--bind") == 0 && i + 1 < argc) {
            strncpy(cfg->bind_addr, argv[++i], sizeof(cfg->bind_addr) - 1);
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            unsigned long v = 0;
            if (parse_option_uint("--port", argv[++i], 65535UL, &v) != 0) return -1;
            if (v == 0) {
                fprintf(stderr, "Invalid --port: must be 1-65535\n");
                return -1;
            }
            cfg->port = (uint16_t)v;
        } else if (strcmp(argv[i], "--iface") == 0 && i + 1 < argc) {
            strncpy(cfg->iface_addr, argv[++i], sizeof(cfg->iface_addr) - 1);
        } else if (strcmp(argv[i], "--unicast") == 0) {
            cfg->use_multicast = false;
    } else if (strcmp(argv[i], "--jitter") == 0 && i + 1 < argc) {
        unsigned long v = 0;
        if (parse_option_uint("--jitter", argv[++i], UINT_MAX, &v) != 0) return -1;
        cfg->jitter_packets = (unsigned int)v;
        cfg->jitter_set     = true;
        } else if (strcmp(argv[i], "--plc") == 0) {
            cfg->plc = true;
        } else if (strcmp(argv[i], "--fec") == 0 && i + 1 < argc) {
            unsigned long v = 0;
            if (parse_option_uint("--fec", argv[++i], UINT_MAX, &v) != 0) return -1;
            cfg->fec_group_size = (unsigned int)v;
        } else if (strcmp(argv[i], "--drift-comp") == 0) {
            cfg->drift_comp = true;
        } else if (strcmp(argv[i], "--list-devices") == 0) {
            cfg->list_devices = true;
        } else if (strcmp(argv[i], "--verbose") == 0) {
            cfg->verbose = true;
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            config_print_usage(argv[0]);
            return -1;
        } else {
            fprintf(stderr, "Unknown option: %s\n", argv[i]);
            config_print_usage(argv[0]);
            return -1;
        }
    }

    if (cfg->client_name[0] && strchr(cfg->client_name, ':')) {
        fprintf(stderr, "Invalid --jack-name: ':' is reserved in JACK port names\n");
        return -1;
    }

    if (cfg->bit_depth != 16 && cfg->bit_depth != 24 && cfg->bit_depth != 32) {
        fprintf(stderr, "Invalid bit depth: %u (must be 16, 24, or 32)\n", cfg->bit_depth);
        return -1;
    }

    if (cfg->sample_rate < 8000 || cfg->sample_rate > 384000) {
        fprintf(stderr, "Invalid sample rate: %u\n", cfg->sample_rate);
        return -1;
    }

    if (cfg->buffer_size < 8 || cfg->buffer_size > 4096) {
        fprintf(stderr, "Invalid buffer size: %u (must be 8-4096)\n", cfg->buffer_size);
        return -1;
    }

    if (cfg->jitter_packets < 1 || cfg->jitter_packets > 8) {
        fprintf(stderr, "Invalid jitter: %u (must be 1-8)\n", cfg->jitter_packets);
        return -1;
    }

    if (cfg->fec_group_size != 0 && (cfg->fec_group_size < 2 || cfg->fec_group_size > 16)) {
        fprintf(stderr, "Invalid --fec: %u (must be 0 or in [2..16])\n", cfg->fec_group_size);
        return -1;
    }

    if (cfg->target_addr[0] == '\0') {
        strncpy(cfg->target_addr, "239.77.77.77", sizeof(cfg->target_addr) - 1);
    }

    if (cfg->is_sender && out_set) {
        fprintf(stderr, "Warning: --out-channels has no effect in send mode (use --in-channels)\n");
    }
    if (!cfg->is_sender && in_set) {
        fprintf(stderr, "Warning: --in-channels has no effect in recv mode (use --out-channels)\n");
    }

    if (cfg->is_sender && cfg->drift_comp) {
        fprintf(stderr, "Warning: --drift-comp only affects the receiver, ignoring on sender\n");
    }
    if (cfg->is_sender && cfg->plc) {
        fprintf(stderr, "Warning: --plc only affects the receiver, ignoring on sender\n");
    }
    if (cfg->is_sender && cfg->jitter_set) {
        fprintf(stderr, "Warning: --jitter only affects the receiver, ignoring on sender\n");
    }

    if (!cfg->list_devices) {
        if (cfg->is_sender && cfg->in_channel_count == 0) {
            cfg->in_channel_map[0] = 0;
            cfg->in_channel_map[1] = 1;
            cfg->in_channel_count  = 2;
        }
        if (!cfg->is_sender && cfg->out_channel_count == 0) {
            cfg->out_channel_map[0] = 0;
            cfg->out_channel_map[1] = 1;
            cfg->out_channel_count  = 2;
        }
    }

    return 0;
}
