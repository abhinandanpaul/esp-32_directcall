#pragma once
#include "CallLogic.h"
#include <math.h>

namespace wt {

constexpr float PI_F = 3.14159265358979323846f;
constexpr int16_t IMA_STEPS[89] = {
  7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
  50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230,
  253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963,
  1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327,
  3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442,
  11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
};
constexpr int8_t IMA_INDEX[8] = {-1, -1, -1, -1, 2, 4, 6, 8};

// DSP tasks. Saturate before converting to signed PCM.
inline int16_t pcm16(float sample) {
  if (sample >= 32767.0f) return 32767;
  if (sample <= -32768.0f) return -32768;
  return int16_t(sample);
}
// DSP tasks. Clamp bounded internal controls.
inline float clampFloat(float x, float low, float high) { return x < low ? low : (x > high ? high : x); }
// DSP tasks. One-pole coefficient for a millisecond time constant.
inline float alpha(float ms, unsigned rate) { return 1.0f - expf(-1000.0f / (ms * float(rate))); }
// DSP tasks. Follow a target with distinct attack and release rates.
inline float envelope(float previous, float sample, float attack, float release) {
  return previous + (sample > previous ? attack : release) * (sample - previous);
}

struct Ima {
  int predictor = 0, index = 0;

  // Codec tasks. Apply one nibble using the historical IMA reconstruction rules.
  int16_t step(unsigned code) {
    const int quantum = IMA_STEPS[index];
    int delta = quantum >> 3;
    if (code & 4) delta += quantum;
    if (code & 2) delta += quantum >> 1;
    if (code & 1) delta += quantum >> 2;
    predictor += (code & 8) ? -delta : delta;
    if (predictor < -32768) predictor = -32768;
    if (predictor > 32767) predictor = 32767;
    index += IMA_INDEX[code & 7];
    if (index < 0) index = 0;
    if (index > 88) index = 88;
    return int16_t(predictor);
  }
};

// Capture task. Save the starting predictor/index so each block decodes independently.
inline void encode(const int16_t* in, uint8_t* data, Ima& state) {
  put16(data, uint16_t(state.predictor));
  data[2] = uint8_t(state.index);
  data[3] = 0;
  for (unsigned i = 0; i < BLOCK_SAMPLES; ++i) {
    int difference = int(in[i]) - state.predictor;
    unsigned code = 0;
    if (difference < 0) { code = 8; difference = -difference; }
    int quantum = IMA_STEPS[state.index];
    if (difference >= quantum) { code |= 4; difference -= quantum; }
    quantum >>= 1;
    if (difference >= quantum) { code |= 2; difference -= quantum; }
    if (difference >= (quantum >> 1)) code |= 1;
    state.step(code);
    auto& byte = data[ADPCM_HDR + i / 2];
    if (i & 1) byte |= uint8_t(code << 4);
    else byte = uint8_t(code);
  }
}

// Playout task. Restore the block's own predictor and step index before decoding.
inline void decode(const uint8_t* data, int16_t* out) {
  Ima state;
  const int initial = int(get16(data));
  state.predictor = initial >= 32768 ? initial - 65536 : initial;
  state.index = data[2] <= 88 ? data[2] : 88;
  for (unsigned i = 0; i < BLOCK_SAMPLES; ++i) {
    const unsigned byte = data[ADPCM_HDR + i / 2];
    out[i] = state.step((i & 1) ? (byte >> 4) : (byte & 15));
  }
}

// Boot. The original normalized 49-tap, 3300 Hz Hamming-windowed sinc.
inline void designFir(float* taps) {
  constexpr int half = int((FIR_TAPS - 1) / 2);
  constexpr float cutoff = FIR_CUTOFF_HZ / float(FS_IN);
  float sum = 0.0f;
  for (unsigned n = 0; n < FIR_TAPS; ++n) {
    const int k = int(n) - half;
    const float sinc = k == 0 ? 2.0f * cutoff : sinf(2.0f * PI_F * cutoff * k) / (PI_F * k);
    taps[n] = sinc * (0.54f - 0.46f * cosf(2.0f * PI_F * n / (FIR_TAPS - 1)));
    sum += taps[n];
  }
  for (unsigned n = 0; n < FIR_TAPS; ++n) taps[n] /= sum;
}

enum class Speech : uint8_t { Idle, NearOnly, FarOnly, DoubleTalk };
struct Echo {
  float nearLevel = 0, coupling = ECHO_COUPLING_START, txGain = 1, rxTarget = 1;
  unsigned hang = 0;
  Speech mode = Speech::Idle;
  const float attack = alpha(ECHO_ATTACK_MS, FS_IN);
  const float release = alpha(ECHO_RELEASE_MS, FS_IN);
  const float learn = alpha(ECHO_LEARN_MS, FS_IN);

  // Capture task. Remove history and learned acoustic coupling from the previous call.
  void reset() {
    nearLevel = 0;
    txGain = rxTarget = 1;
    coupling = ECHO_COUPLING_START;
    hang = 0;
    mode = Speech::Idle;
  }
  // Capture task. Classify speech from pre-AGC mic and decoded speaker envelope.
  void update(float mic, float far, bool enabled) {
    nearLevel = envelope(nearLevel, fabsf(mic), attack, release);
    if (enabled && far >= ECHO_FAR_GATE) hang = FS_IN * ECHO_HANG_MS / 1000;
    else if (hang) --hang;
    if (!enabled) hang = 0;
    mode = nearLevel >= ECHO_NEAR_GATE ? Speech::NearOnly : Speech::Idle;
    float targetTx = 1, targetRx = 1;
    if (hang) {
      const float farForEstimate = far > ECHO_FAR_GATE ? far : ECHO_FAR_GATE;
      const float expected = coupling * farForEstimate;
      if (nearLevel >= ECHO_NEAR_GATE && nearLevel > expected * ECHO_DOUBLE_RATIO + ECHO_DOUBLE_OFFSET) {
        mode = Speech::DoubleTalk;
        targetTx = targetRx = ECHO_DOUBLE_GAIN;
      } else {
        mode = Speech::FarOnly;
        targetTx = ECHO_FAR_TX_GAIN;
        if (far >= ECHO_FAR_GATE && nearLevel >= 0.5f * ECHO_NEAR_GATE) {
          const float ratio = clampFloat(nearLevel / far, ECHO_COUPLING_MIN, ECHO_COUPLING_MAX);
          coupling += learn * (ratio - coupling);
        }
      }
    }
    txGain = envelope(txGain, targetTx, release, attack);
    rxTarget = targetRx;                  // Playout smooths this at its 8 kHz sample clock.
  }
};

struct Nlms {
  float weights[AEC_NLMS_ENABLE ? NLMS_TAPS : 1]{};
  float history[AEC_NLMS_ENABLE ? NLMS_TAPS * 2 : 1]{};
  unsigned pos = 0;
  float energy = 0;

  // Capture task. Remove coefficients and delayed reference from the previous call.
  void reset() {
    memset(weights, 0, sizeof(weights));
    memset(history, 0, sizeof(history));
    pos = 0;
    energy = 0;
  }
  // Capture task at 8 kHz. Filter a calibrated reference and adapt during far-only speech.
  float process(float mic, float ref, bool adapt) {
    if (!AEC_NLMS_ENABLE) return mic;
    const float old = history[pos];
    energy += ref * ref - old * old;
    if (energy < 0) energy = 0;
    history[pos] = history[pos + NLMS_TAPS] = ref;
    const float* newest = &history[pos + NLMS_TAPS];
    if (++pos == NLMS_TAPS) pos = 0;
    float predicted = 0;
    for (unsigned k = 0; k < NLMS_TAPS; ++k) predicted += weights[k] * newest[-int(k)];
    const float error = mic - predicted;
    if (adapt && energy > NLMS_REGULARIZER) {
      const float scale = NLMS_STEP * error / (energy + NLMS_REGULARIZER);
      for (unsigned k = 0; k < NLMS_TAPS; ++k)
        weights[k] = clampFloat(weights[k] + scale * newest[-int(k)], -32768.0f, 32768.0f);
    }
    return error;
  }
};

// Playout task. Soft-limit, round, and clamp using the same path for voice and tones.
inline uint8_t dacCode(float pcm) {
  const long signal = lroundf(float(DAC_LIMIT) * tanhf(pcm / PLAY_REF));
  const long safe = signal < -long(DAC_LIMIT) ? -long(DAC_LIMIT) :
                    (signal > long(DAC_LIMIT) ? long(DAC_LIMIT) : signal);
  return uint8_t(long(DAC_MID) + safe);
}

}  // namespace wt
