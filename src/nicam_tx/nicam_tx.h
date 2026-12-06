#ifndef NICAM_TX_H
#define NICAM_TX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    NICAM_TX_PCM_FRAMES = 32,
    NICAM_TX_PCM_VALUES = 2 * NICAM_TX_PCM_FRAMES,
    NICAM_TX_IQ_SAMPLES = 1456
};

typedef struct nicam_tx nicam_tx;

/* One continuous stereo stream per instance. Use pulse_shape=1, rolloff=0.4,
 * span=6 and a null station_id for the standard studio-link profile.
 * Amplitude is a linear fraction of full-scale IQ. Returns NULL on failure. */
nicam_tx *nicam_tx_create(int pulse_shape, double rolloff, int span,
                          double amplitude, const char *station_id);
void nicam_tx_destroy(nicam_tx *tx);

/* Encode 1 ms of interleaved 32 kHz signed stereo PCM into separate I and Q
 * arrays at 1.456 MS/s. All three arrays belong to the caller. */
void nicam_tx_frame(nicam_tx *tx, const int16_t pcm[NICAM_TX_PCM_VALUES],
                    int16_t i[NICAM_TX_IQ_SAMPLES], int16_t q[NICAM_TX_IQ_SAMPLES]);

/* Same audio coding with live metadata. Pass -1 to emit the current PS
 * position, or 0..255 to carry one framed UECP byte in the AD field. */
void nicam_tx_frame_metadata(nicam_tx *tx, const char ps[9], int uecp_byte,
                             const int16_t pcm[NICAM_TX_PCM_VALUES],
                             int16_t i[NICAM_TX_IQ_SAMPLES], int16_t q[NICAM_TX_IQ_SAMPLES]);

#ifdef __cplusplus
}
#endif
#endif
