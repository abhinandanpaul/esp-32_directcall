#pragma once
#include <stdint.h>

// USER SETTINGS. Flash identical values on both units.
constexpr uint8_t PAIR_ID = 1;                    // 1..255; use a distinct ID for each pair
constexpr uint8_t ESPNOW_CHANNEL = 1;             // 1..11; same on both units
constexpr bool MAX_TX_POWER_ENABLE = false;      // request 78 quarter-dBm units, rounded/capped by PHY
constexpr bool USE_FIXED_PEER = false;
constexpr uint8_t FIXED_UNIT_A_MAC[6] = {0, 0, 0, 0, 0, 0}; // fill both STA MACs before enabling
constexpr uint8_t FIXED_UNIT_B_MAC[6] = {0, 0, 0, 0, 0, 0};
constexpr unsigned BLOCK_SAMPLES = 400;           // 400 (50 ms) or 200 (25 ms)
constexpr unsigned JB_TARGET_BLOCKS = 3;         // 2..6; same value recommended for both units
constexpr unsigned JB_SLOTS = 16;                // 16..64, power of two
constexpr unsigned MIC_SHIFT = 11;               // signed I2S word shift, 8..18
constexpr bool AGC_ENABLE = true;
constexpr float AGC_TARGET = 3000.0f;            // mean absolute PCM counts, 1..32767
constexpr float AGC_GATE = 120.0f;                // PCM counts, 0..AGC_TARGET
constexpr float AGC_MAX_GAIN = 10.0f;            // linear multiplier, 1..10
constexpr float AGC_ENV_ATTACK_MS = 5.0f, AGC_ENV_RELEASE_MS = 312.5f; // >0 ms
constexpr float AGC_GAIN_UP_MS = 125.0f, AGC_GAIN_DOWN_MS = 6.2f; // >0 ms
constexpr float PLAY_REF = 3000.0f;               // PCM counts, >0
constexpr unsigned DAC_LIMIT = 10;                // reduce to 1..10 counts for quieter playback
constexpr bool RING_TONE_ENABLE = false;
constexpr unsigned DEBUG_LEVEL = 1;              // 0 quiet, 1 statistics, 2 also call transitions
constexpr bool DEBUG_MIC_PLOT = false;            // prints raw mic extrema about 12 times/second
constexpr unsigned TEST_RX_LOSS_PERCENT = 0;      // test only, 0..100; session packets, both directions
constexpr bool ECHO_ENABLE = true;                // false bypasses echo control
constexpr float ECHO_FAR_GATE = 180.0f;          // decoded PCM envelope, 1..32767 counts
constexpr float ECHO_NEAR_GATE = 120.0f;         // pre-AGC mic envelope, 1..32767 counts
constexpr float ECHO_COUPLING_START = 0.20f;     // near/far envelope ratio, 0.01..20
constexpr float ECHO_COUPLING_MIN = 0.01f;       // ratio, >0
constexpr float ECHO_COUPLING_MAX = 20.0f;       // ratio, >= initial ratio
constexpr float ECHO_DOUBLE_RATIO = 2.2f;       // near/expected-echo margin, >1
constexpr float ECHO_DOUBLE_OFFSET = 180.0f;    // excess near envelope margin, PCM counts
constexpr float ECHO_FAR_TX_GAIN = 0.0631f;      // linear, -24 dB; practical range 0.032..0.1
constexpr float ECHO_DOUBLE_GAIN = 0.447f;       // linear, -7 dB; practical range 0.316..0.501
constexpr unsigned ECHO_HANG_MS = 200;            // 150..300 ms
constexpr float ECHO_ATTACK_MS = 5.0f;           // >0 ms
constexpr float ECHO_RELEASE_MS = 50.0f;         // >0 ms
constexpr float ECHO_LEARN_MS = 1500.0f;         // >0 ms, coupling estimator time constant
constexpr bool AEC_NLMS_ENABLE = false;           // experimental; benchmark on hardware first
constexpr unsigned NLMS_TAPS = 128;               // 128..256 taps at 8 kHz
constexpr unsigned NLMS_DELAY_MS = 8;             // 0..30 ms from actual DAC output to mic sample
constexpr float NLMS_STEP = 0.12f;               // normalized step, 0 < step <= 0.5
constexpr float NLMS_REGULARIZER = 0.10f;        // positive energy floor

// Hardware and protocol constants.
constexpr unsigned PIN_MIC_SCK = 32, PIN_MIC_WS = 33, PIN_MIC_SD = 34;
constexpr unsigned PIN_DAC = 25, PIN_BUTTON = 27, PIN_LED = 4;
constexpr unsigned FS_IN = 16000, FS_OUT = 8000, DMA_SAMPLES = 256;
constexpr unsigned FIR_TAPS = 49;
constexpr float FIR_CUTOFF_HZ = 3300.0f, HP_R = 0.96f;
constexpr unsigned ADPCM_HDR = 4, BLOCK_BYTES = ADPCM_HDR + BLOCK_SAMPLES / 2;
constexpr unsigned BLOCK_MS = BLOCK_SAMPLES * 1000 / FS_OUT;
constexpr unsigned DAC_MID = 128, DAC_RING = 512, DAC_FILL = 96;
constexpr unsigned FADE_SAMPLES = FS_OUT * 20 / 1000;
constexpr unsigned CROSSFADE_SAMPLES = FS_OUT * 5 / 1000;
constexpr unsigned TX_AUDIO_SLOTS = 4;
constexpr uint32_t RING_MS = 10000, DEBOUNCE_MS = 40, PRESS_GUARD_MS = 400;
constexpr uint32_t HELLO_MS = 2000, PING_MS = 500, LINK_MS = 2000, RETRY_MS = 120;
constexpr uint8_t CONTROL_ATTEMPTS = 6, END_ATTEMPTS = 3;

static_assert(PAIR_ID > 0 && ESPNOW_CHANNEL >= 1 && ESPNOW_CHANNEL <= 11, "Radio settings");
static_assert(BLOCK_SAMPLES == 200 || BLOCK_SAMPLES == 400, "Use 25 or 50 ms blocks");
static_assert(JB_SLOTS >= 16 && JB_SLOTS <= 64 && (JB_SLOTS & (JB_SLOTS - 1)) == 0, "Jitter ring geometry");
static_assert(JB_TARGET_BLOCKS >= 2 && JB_TARGET_BLOCKS <= 6 && JB_TARGET_BLOCKS + 3 < JB_SLOTS, "Jitter target");
static_assert(DAC_LIMIT >= 1 && DAC_LIMIT <= 10 && DAC_LIMIT <= 12, "DAC safety ceiling");
static_assert((DAC_RING & (DAC_RING - 1)) == 0 && DAC_FILL < DAC_RING, "DAC ring geometry");
static_assert(MIC_SHIFT >= 8 && MIC_SHIFT <= 18 && PLAY_REF > 0 && AGC_TARGET > 0 &&
              AGC_GATE >= 0 && AGC_GATE <= AGC_TARGET && AGC_MAX_GAIN >= 1 && AGC_MAX_GAIN <= 10 &&
              AGC_ENV_ATTACK_MS > 0 && AGC_ENV_RELEASE_MS > 0 &&
              AGC_GAIN_UP_MS > 0 && AGC_GAIN_DOWN_MS > 0, "Audio settings");
static_assert(DEBUG_LEVEL <= 2 && TEST_RX_LOSS_PERCENT <= 100, "Diagnostic settings");
static_assert(ECHO_COUPLING_MIN > 0 && ECHO_COUPLING_START >= ECHO_COUPLING_MIN &&
              ECHO_COUPLING_START <= ECHO_COUPLING_MAX && ECHO_DOUBLE_RATIO > 1 &&
              ECHO_FAR_TX_GAIN > 0 && ECHO_FAR_TX_GAIN <= 1 && ECHO_DOUBLE_GAIN > 0 &&
              ECHO_DOUBLE_GAIN <= 1 && ECHO_ATTACK_MS > 0 && ECHO_RELEASE_MS > 0 &&
              ECHO_LEARN_MS > 0 && ECHO_HANG_MS >= 150 && ECHO_HANG_MS <= 300 &&
              ECHO_FAR_GATE > 0 && ECHO_NEAR_GATE > 0 && ECHO_DOUBLE_OFFSET >= 0, "Echo settings");
static_assert(NLMS_TAPS >= 128 && NLMS_TAPS <= 256 && NLMS_DELAY_MS <= 30 &&
              NLMS_STEP > 0 && NLMS_STEP <= 0.5f && NLMS_REGULARIZER > 0, "NLMS settings");
