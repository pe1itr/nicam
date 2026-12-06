/* Compare the polyphase modulator to direct zero-stuffed convolution before
 * the file writer's 8-bit quantization. Keep filter state across frame edges. */
#include "../src/nicam_tx/nicam_tx.c"

static int compare(double beta, int span) {
    RrcShaper shaper;
    if (rrc_init(&shaper, 1, 4, beta, span)) return 1;
    double levels[] = {0.0, 0.63, 0.0, -0.63};
    double hi[128] = {0}, hq[128] = {0};
    unsigned rng = 1;
    for (int n = 0; n < 364 * 8; n++) {
        rng = rng * 1664525u + 1013904223u;
        int idx = rng >> 30;
        double i = levels[(idx + 1) % 4], q = levels[idx];
        int16_t oi[4], oq[4];
        rrc_symbol(&shaper, i, q, oi, oq);
        for (int p = 0; p < 4; p++) {
            size_t bytes = (shaper.taps_len - 1) * sizeof(double);
            memmove(hi + 1, hi, bytes);
            memmove(hq + 1, hq, bytes);
            hi[0] = p == 0 ? 4 * i : 0;
            hq[0] = p == 0 ? 4 * q : 0;
            double re = 0, im = 0;
            for (int k = 0; k < shaper.taps_len; k++) {
                re += hi[k] * shaper.taps[k];
                im += hq[k] * shaper.taps[k];
            }
            if (oi[p] != scale_to_i16(re) || oq[p] != scale_to_i16(im)) return 1;
        }
    }
    rrc_free(&shaper);
    return 0;
}

int main(void) {
    return compare(0.4, 6) || compare(0, 2) || compare(1, 12);
}
