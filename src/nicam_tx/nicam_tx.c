#include "nicam_tx.h"

#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FRAME_BITS 728
#define BODY_BITS 720
#define PAYLOAD_BITS 704

static const uint8_t FAW[8] = {0, 1, 0, 0, 1, 1, 1, 0};

typedef struct {
    double b0;
    double b1;
    double a1;
    double x1[2];
    double y1[2];
} J17Filter;

typedef struct {
    int enabled;
    int sps;
    int taps_len;
    double *taps;
    double *hist_i;
    double *hist_q;
} RrcShaper;

struct nicam_tx {
    J17Filter j17;
    RrcShaper shaper;
    double amplitude;
    int phase_quarter;
    uint64_t frame_index;
    char station_id[9];
    uint8_t scramble[BODY_BITS];
};

static int16_t clamp_i16(long value) {
    if (value > 32767) {
        return 32767;
    }
    if (value < -32768) {
        return -32768;
    }
    return (int16_t)value;
}

static int16_t scale_to_i16(double sample) {
    if (sample > 1.0) {
        sample = 1.0;
    } else if (sample < -1.0) {
        sample = -1.0;
    }
    return clamp_i16(lrint(sample * 32767.0));
}

static void init_scramble(uint8_t scramble[BODY_BITS]) {
    uint16_t reg = 0x1ff;
    for (int i = 0; i < BODY_BITS + 9; i++) {
        uint8_t out = (reg >> 8) & 1;
        uint8_t feedback = ((reg >> 8) ^ (reg >> 4)) & 1;
        if (i >= 9) {
            scramble[i - 9] = out;
        }
        reg = (uint16_t)(((reg << 1) & 0x1fe) | feedback);
    }
}

static void j17_init(J17Filter *f) {
    double k = 2.0 * 32000.0;
    double zero = 3000.0;
    double pole = 3000.0 * sqrt(75.0);
    double gain = pow(75.0, 0.25);
    f->b0 = gain * (k + zero) / (k + pole);
    f->b1 = gain * (zero - k) / (k + pole);
    f->a1 = (pole - k) / (k + pole);
    f->x1[0] = f->x1[1] = 0.0;
    f->y1[0] = f->y1[1] = 0.0;
}

static void j17_process(J17Filter *f, int16_t pcm[NICAM_TX_PCM_VALUES]) {
    for (int frame = 0; frame < NICAM_TX_PCM_FRAMES; frame++) {
        for (int ch = 0; ch < 2; ch++) {
            int idx = frame * 2 + ch;
            double x = (double)pcm[idx];
            double y = f->b0 * x + f->b1 * f->x1[ch] - f->a1 * f->y1[ch];
            f->x1[ch] = x;
            f->y1[ch] = y;
            pcm[idx] = clamp_i16(lrint(y));
        }
    }
}

static double sinc1(double x) {
    if (fabs(x) < 1e-12) {
        return 1.0;
    }
    return sin(M_PI * x) / (M_PI * x);
}

static int rrc_init(RrcShaper *shaper, int enabled, int sps, double rolloff, int span_symbols) {
    memset(shaper, 0, sizeof(*shaper));
    shaper->enabled = enabled;
    shaper->sps = sps;
    if (!enabled) {
        return 0;
    }
    if (sps <= 0 || rolloff < 0.0 || rolloff > 1.0) {
        return -1;
    }

    int span = span_symbols < 2 ? 2 : span_symbols;
    if (span & 1) {
        span++;
    }
    int half = span * sps / 2;
    shaper->taps_len = half * 2 + 1;
    shaper->taps = calloc((size_t)shaper->taps_len, sizeof(double));
    shaper->hist_i = calloc((size_t)span + 1, sizeof(double));
    shaper->hist_q = calloc((size_t)span + 1, sizeof(double));
    if (shaper->taps == NULL || shaper->hist_i == NULL || shaper->hist_q == NULL) {
        return -1;
    }

    double sum = 0.0;
    for (int idx = 0; idx < shaper->taps_len; idx++) {
        double t = (double)(idx - half) / (double)sps;
        double tap;
        if (rolloff == 0.0) {
            tap = sinc1(t);
        } else if (fabs(t) < 1e-12) {
            tap = 1.0 + rolloff * (4.0 / M_PI - 1.0);
        } else if (fabs(fabs(4.0 * rolloff * t) - 1.0) < 1e-12) {
            double angle = M_PI / (4.0 * rolloff);
            tap = rolloff / sqrt(2.0) *
                  ((1.0 + 2.0 / M_PI) * sin(angle) +
                   (1.0 - 2.0 / M_PI) * cos(angle));
        } else {
            double numerator =
                sin(M_PI * t * (1.0 - rolloff)) +
                4.0 * rolloff * t * cos(M_PI * t * (1.0 + rolloff));
            double denominator = M_PI * t * (1.0 - pow(4.0 * rolloff * t, 2.0));
            tap = numerator / denominator;
        }
        shaper->taps[idx] = tap;
        sum += tap;
    }
    if (sum != 0.0) {
        for (int idx = 0; idx < shaper->taps_len; idx++) {
            shaper->taps[idx] /= sum;
        }
    }
    return 0;
}

static void rrc_free(RrcShaper *shaper) {
    free(shaper->taps);
    free(shaper->hist_i);
    free(shaper->hist_q);
    memset(shaper, 0, sizeof(*shaper));
}

static void rrc_symbol(RrcShaper *shaper, double i, double q, int16_t *out_i, int16_t *out_q) {
    size_t history = (size_t)(shaper->taps_len - 1) / shaper->sps;
    memmove(shaper->hist_i + 1, shaper->hist_i, history * sizeof(double));
    memmove(shaper->hist_q + 1, shaper->hist_q, history * sizeof(double));
    shaper->hist_i[0] = i * shaper->sps;
    shaper->hist_q[0] = q * shaper->sps;
    /* In phase p, only taps p, p+sps, ... see nonzero input symbols. */
    for (int phase = 0; phase < shaper->sps; phase++) {
        double re = 0.0, im = 0.0;
        size_t symbol = 0;
        for (int tap = phase; tap < shaper->taps_len; tap += shaper->sps) {
            re += shaper->taps[tap] * shaper->hist_i[symbol];
            im += shaper->taps[tap] * shaper->hist_q[symbol];
            symbol++;
        }
        out_i[phase] = scale_to_i16(re);
        out_q[phase] = scale_to_i16(im);
    }
}

static int range_word_and_shift(const int16_t samples14[NICAM_TX_PCM_FRAMES], int *shift) {
    int peak = 0;
    for (int i = 0; i < NICAM_TX_PCM_FRAMES; i++) {
        int value = samples14[i];
        int mag = value < 0 ? -value : value;
        if (mag > peak) {
            peak = mag;
        }
    }
    if (peak >= 4096) {
        *shift = 4;
        return 7;
    }
    if (peak >= 2048) {
        *shift = 3;
        return 6;
    }
    if (peak >= 1024) {
        *shift = 2;
        return 5;
    }
    if (peak >= 512) {
        *shift = 1;
        return 3;
    }
    if (peak >= 256) {
        *shift = 0;
        return 4;
    }
    if (peak >= 128) {
        *shift = 0;
        return 2;
    }
    *shift = 0;
    return 0;
}

static void encode_channel(const int16_t *samples, int stride, uint8_t words[NICAM_TX_PCM_FRAMES][11], int *range_word) {
    int16_t samples14[NICAM_TX_PCM_FRAMES];
    for (int i = 0; i < NICAM_TX_PCM_FRAMES; i++) {
        int value = samples[i * stride] >> 2;
        if (value > 8191) {
            value = 8191;
        } else if (value < -8192) {
            value = -8192;
        }
        samples14[i] = (int16_t)value;
    }

    int shift = 0;
    *range_word = range_word_and_shift(samples14, &shift);
    for (int i = 0; i < NICAM_TX_PCM_FRAMES; i++) {
        int compressed = samples14[i] >> shift;
        uint16_t word = (uint16_t)(compressed & 0x3ff);
        int parity = 0;
        for (int bit = 0; bit < 10; bit++) {
            words[i][bit] = (word >> bit) & 1;
            if (bit >= 4) {
                parity ^= words[i][bit];
            }
        }
        words[i][10] = (uint8_t)parity;
    }
}

static void apply_signalling(uint8_t words[NICAM_TX_PCM_VALUES][11], int left_range, int right_range) {
    static const int masks[6] = {4, 4, 2, 2, 1, 1};
    int ranges[2] = {left_range, right_range};
    for (int start = 0; start < 6; start++) {
        if (ranges[start & 1] & masks[start]) {
            for (int word = start; word < 54; word += 6) {
                words[word][10] ^= 1;
            }
        }
    }
}

static void interleave_payload(const uint8_t raw[PAYLOAD_BITS], uint8_t out[PAYLOAD_BITS]) {
    for (int raw_index = 0; raw_index < PAYLOAD_BITS; raw_index++) {
        int row = raw_index % 44;
        int col = raw_index / 44;
        out[row * 16 + col] = raw[raw_index] & 1;
    }
}

static void encode_payload(int16_t pcm[NICAM_TX_PCM_VALUES], uint8_t payload[PAYLOAD_BITS]) {
    uint8_t left[NICAM_TX_PCM_FRAMES][11];
    uint8_t right[NICAM_TX_PCM_FRAMES][11];
    uint8_t words[NICAM_TX_PCM_VALUES][11];
    uint8_t raw[PAYLOAD_BITS];
    int left_range = 0;
    int right_range = 0;

    encode_channel(&pcm[0], 2, left, &left_range);
    encode_channel(&pcm[1], 2, right, &right_range);
    for (int i = 0; i < NICAM_TX_PCM_FRAMES; i++) {
        memcpy(words[2 * i], left[i], 11);
        memcpy(words[2 * i + 1], right[i], 11);
    }
    apply_signalling(words, left_range, right_range);

    for (int word = 0; word < NICAM_TX_PCM_VALUES; word++) {
        for (int bit = 0; bit < 11; bit++) {
            raw[word * 11 + bit] = words[word][bit];
        }
    }
    interleave_payload(raw, payload);
}

static void station_id_bits(const char station_id[9], uint64_t frame_index, uint8_t ad[11]) {
    memset(ad, 0, 11);
    if (station_id[0] == '\0') {
        return;
    }
    int pos = (int)((frame_index / 120) % 8);
    unsigned char ch = station_id[pos] ? (unsigned char)station_id[pos] : (unsigned char)' ';
    for (int bit = 0; bit < 3; bit++) {
        ad[bit] = (pos >> bit) & 1;
    }
    for (int bit = 0; bit < 8; bit++) {
        ad[3 + bit] = (ch >> bit) & 1;
    }
}

static void build_frame_bits(const uint8_t scramble[BODY_BITS], const uint8_t payload[PAYLOAD_BITS], uint64_t frame_index, const char station_id[9], int uecp_byte, uint8_t bits[FRAME_BITS]) {
    uint8_t body[BODY_BITS];
    uint8_t ad[11];
    if (uecp_byte<0) {
        station_id_bits(station_id, frame_index, ad);
    } else {
        /* Private studio-link profile. AD10 distinguishes a UECP octet
         * from a printable legacy station-ID character. */
        for (int bit=0;bit<11;bit++) ad[bit]=((0x400|uecp_byte)>>bit)&1;
    }

    body[0] = ((frame_index % 16) < 8) ? 1 : 0;
    body[1] = 0;
    body[2] = 0;
    body[3] = 0;
    body[4] = 0;
    memcpy(body + 5, ad, 11);
    memcpy(body + 16, payload, PAYLOAD_BITS);

    memcpy(bits, FAW, 8);
    for (int i = 0; i < BODY_BITS; i++) {
        bits[8 + i] = (body[i] ^ scramble[i]) & 1;
    }
}

static void modulate_frame(
    const uint8_t bits[FRAME_BITS],
    int *phase_quarter,
    RrcShaper *shaper,
    double amp,
    int16_t *iq_i,
    int16_t *iq_q
) {
    size_t pos = 0;
    for (int b = 0; b < FRAME_BITS; b += 2) {
        int code = bits[b] * 2 + bits[b + 1];
        int step = 0;
        if (code == 1) {
            step = -1;
        } else if (code == 2) {
            step = 1;
        } else if (code == 3) {
            step = 2;
        }
        *phase_quarter = (*phase_quarter + step) & 3;
        double re = 0.0;
        double im = 0.0;
        switch (*phase_quarter) {
            case 0:
                re = amp;
                break;
            case 1:
                im = amp;
                break;
            case 2:
                re = -amp;
                break;
            default:
                im = -amp;
                break;
        }
        if (shaper->enabled) {
            rrc_symbol(shaper, re, im, iq_i + pos, iq_q + pos);
            pos += shaper->sps;
        } else {
            int16_t si = scale_to_i16(re);
            int16_t sq = scale_to_i16(im);
            for (int s = 0; s < 4; s++) {
                iq_i[pos] = si;
                iq_q[pos] = sq;
                pos++;
            }
        }
    }
}

void nicam_tx_destroy(nicam_tx *tx) {
    if (tx) {
        rrc_free(&tx->shaper);
        free(tx);
    }
}

nicam_tx *nicam_tx_create(int pulse_shape, double rolloff, int span,
                          double amplitude, const char *station_id) {
    if (!isfinite(amplitude) || !isfinite(rolloff) || span > INT_MAX / 4 - 1 ||
        (station_id && strlen(station_id) > 8)) return NULL;
    nicam_tx *tx = calloc(1, sizeof(*tx));
    if (!tx) return NULL;
    if (rrc_init(&tx->shaper, pulse_shape, 4, rolloff, span) < 0) {
        nicam_tx_destroy(tx);
        return NULL;
    }
    tx->amplitude = amplitude;
    if (station_id) strcpy(tx->station_id, station_id);
    init_scramble(tx->scramble);
    j17_init(&tx->j17);
    return tx;
}

void nicam_tx_frame_metadata(nicam_tx *tx, const char ps[9], int uecp_byte, const int16_t pcm[NICAM_TX_PCM_VALUES],
                    int16_t i[NICAM_TX_IQ_SAMPLES], int16_t q[NICAM_TX_IQ_SAMPLES]) {
    int16_t emphasized[NICAM_TX_PCM_VALUES];
    uint8_t payload[PAYLOAD_BITS];
    uint8_t bits[FRAME_BITS];
    memcpy(emphasized, pcm, sizeof(emphasized));
    j17_process(&tx->j17, emphasized);
    encode_payload(emphasized, payload);
    build_frame_bits(tx->scramble, payload, tx->frame_index++, ps, uecp_byte, bits);
    modulate_frame(bits, &tx->phase_quarter, &tx->shaper, tx->amplitude, i, q);
}

void nicam_tx_frame(nicam_tx *tx, const int16_t pcm[NICAM_TX_PCM_VALUES],
                    int16_t i[NICAM_TX_IQ_SAMPLES], int16_t q[NICAM_TX_IQ_SAMPLES]) {
    nicam_tx_frame_metadata(tx,tx->station_id,-1,pcm,i,q);
}
