#include <math.h>

#include "dummy_eeg_data.h"

static const float amplitude = 10000.0f;
static const uint32_t period_samples = 250U;

static uint32_t sample_counter;

static void encode_int24_be(uint8_t *dst, int32_t value)
{
	dst[0] = (value >> 16) & 0xFF;
	dst[1] = (value >> 8) & 0xFF;
	dst[2] = value & 0xFF;
}

void dummy_eeg_generate_sample(eeg_sample_t *sample)
{
	float phase = 2.0f * 3.14159f * ((float)sample_counter / (float)period_samples);

	int32_t v1 = (int32_t)(sinf(phase) * amplitude);
	int32_t v2 = (int32_t)(sinf(phase + 2.094f) * amplitude);
	int32_t v3 = (int32_t)(sinf(phase + 4.188f) * amplitude);

	encode_int24_be(&sample->data[0], v1);
	encode_int24_be(&sample->data[3], v2);
	encode_int24_be(&sample->data[6], v3);

	sample_counter++;
	if (sample_counter >= period_samples) {
		sample_counter = 0U;
	}
}
