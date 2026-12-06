/* Input byte stream and IQ sample conversion. */

static int read_exactish(uint8_t *buf, size_t bytes) {
    size_t got = 0;
    while (got < bytes) {
        ssize_t n = read(STDIN_FILENO, buf + got, bytes - got);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            perror("read");
            return -1;
        }
        if (n == 0) {
            break;
        }
        got += (size_t)n;
    }
    return (int)got;
}
static size_t convert_iq(const uint8_t *raw, size_t raw_bytes, const Config *cfg, complexd *samples) {
    size_t iq_samples = raw_bytes / (cfg->iq_format == IQ_FORMAT_S16 ? 4 : 2);
    if (cfg->iq_format == IQ_FORMAT_S16) {
        const int16_t *raw_samples = (const int16_t *)raw;
        for (size_t i = 0; i < iq_samples; i++) {
            samples[i].re = (double)raw_samples[2 * i] / 32768.0;
            samples[i].im = (double)raw_samples[2 * i + 1] / 32768.0;
        }
    } else {
        for (size_t i = 0; i < iq_samples; i++) {
            samples[i].re = ((double)raw[2 * i] - 127.5) / 127.5;
            samples[i].im = ((double)raw[2 * i + 1] - 127.5) / 127.5;
        }
    }

    return iq_samples;
}
#if NICAM_ENABLE_LEGACY_DEMOD
static size_t raw_to_samples(const uint8_t *raw, size_t bytes, const Config *cfg, complexd **out) {
    size_t count = bytes / (cfg->iq_format == IQ_FORMAT_S16 ? 4 : 2);
    *out = calloc(count, sizeof(complexd));
    return *out ? convert_iq(raw, bytes, cfg, *out) : 0;
}
#endif
