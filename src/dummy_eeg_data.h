#ifndef DUMMY_EEG_DATA_H
#define DUMMY_EEG_DATA_H

#ifdef __cplusplus
extern "C" {
#endif

#include <zephyr/types.h>

#define EEG_MAX_SAMPLES_PER_FRAME 26

typedef struct __packed {
	uint8_t data[9];
} eeg_sample_t;

typedef struct __packed {
	uint8_t sequence_number;
	uint8_t sample_count;
	eeg_sample_t samples[EEG_MAX_SAMPLES_PER_FRAME];
} eeg_frame_t;

void dummy_eeg_generate_sample(eeg_sample_t *sample);

#ifdef __cplusplus
}
#endif

#endif /* DUMMY_EEG_DATA_H */
