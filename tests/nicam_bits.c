/* Test probe: raw bit decisions before frame sync and audio concealment. */
#define main nicam_cli_main
#include "../src/nicam_rx/nicam_cli.c"
#undef main

int main(int argc, char **argv) {
    Config cfg;
    if (parse_args(argc, argv, &cfg) || !cfg.adaptive_fixed) return 1;
    MatchedFilter filter;
    AdaptiveHypothesisState *state;
    size_t hypotheses;
    cfg.matched_filter = 1;
    if (init_matched_filter(&filter, &cfg) ||
        adaptive_setup_hypotheses(&cfg, &state, &hypotheses)) return 1;

    size_t n = (size_t)cfg.chunk_bytes / 2;
    uint8_t *raw = malloc(2 * n);
    uint8_t *bits = malloc(2 * n);
    complexd *iq = calloc(n + 1, sizeof(*iq));
    if (!raw || !bits || !iq) return 1;
    int previous = 0;
    int got;
    while ((got = read_exactish(raw, 2 * n)) > 0) {
        size_t count = convert_iq(raw, got, &cfg, iq + 1);
        filter_iq_stream(&filter, iq + 1, count, iq + 1);
        size_t len = adaptive_process_samples(state, &cfg, iq + 1 - previous,
                                              count + previous, bits);
        if (fwrite(bits, 1, len, stdout) != len) return 1;
        iq[0] = iq[count];
        previous = 1;
    }
    free_matched_filter(&filter);
    free(state);
    free(raw);
    free(iq);
    free(bits);
    return got < 0;
}
