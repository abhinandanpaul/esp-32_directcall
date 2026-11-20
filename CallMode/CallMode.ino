/*
 * Full-duplex ESP-NOW call firmware for the original ESP32-WROOM-32 walkie talkie.
 * Settings.h holds user settings. CallLogic.h also builds on a desktop.
 * Flash this same folder to both units.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <atomic>
#include <driver/i2s.h>
#include <esp_idf_version.h>
#include <esp_now.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <soc/rtc_io_reg.h>
#include <soc/soc.h>
#include "Dsp.h"

#if !CONFIG_IDF_TARGET_ESP32
#error This DAC ISR requires the original ESP32.
#endif

using wt::State;
using wt::Notice;
using wt::Type;

using U32 = std::atomic<uint32_t>;
static_assert(sizeof(U32) == 4 && alignof(U32) >= 4, "ISR uses native aligned 32-bit loads and stores");

constexpr unsigned WT_CTRL_RX = 12, WT_AUDIO_RX = 12, WT_PLAY_RX = 12, WT_CTRL_TX = 12;
constexpr unsigned WT_STACK_CAPTURE = 6144, WT_STACK_PLAY = 6144, WT_STACK_SEND = 4096;
constexpr unsigned WT_TONE_PEAK = 2100, WT_RING_HALF_MS = 250, WT_FLASH_HALF_MS = 110;
constexpr unsigned WT_REF_SLOTS = 1024;
constexpr uint32_t WT_CB_WARN_MS = 100, WT_CONTROL_AGE_MS = 360, WT_AUDIO_AGE_MS = BLOCK_MS + 10;
constexpr unsigned WT_MIC_SETTLE_SAMPLES = FS_IN * 64 / 1000;
static_assert(WT_REF_SLOTS > NLMS_TAPS + NLMS_DELAY_MS * (FS_OUT / 1000) +
              DMA_SAMPLES / 2 + FIR_TAPS / 4, "NLMS reference covers the longest configured delay");

struct WtRx { uint8_t mac[6]; wt::Wire wire; };
struct WtTx { uint32_t queuedAt; wt::Wire wire; };
struct WtPlayed { uint32_t id; uint16_t seq; uint8_t data[BLOCK_BYTES]; };
template<class T, unsigned N> struct WtQueue {
  StaticQueue_t control{};
  alignas(4) uint8_t storage[sizeof(T) * N]{};
  QueueHandle_t handle = nullptr;

  // Boot. Create a statically backed queue and expose any initialization failure.
  bool begin() { handle = xQueueCreateStatic(N, sizeof(T), storage, &control); return handle != nullptr; }
};

enum class WtTone : uint8_t { Quiet, Ring, Connect, End, Decline };
struct WtDepth { uint32_t count, sum, low, high; };
struct WtCounters {
  U32 tx{0}, rx{0}, voice{0}, concealed{0}, sendFail{0}, slow{0}, noMem{0};
  U32 txDrop{0}, rxDrop{0}, late{0}, duplicate{0}, drift{0}, rebuffer{0}, simLoss{0};
  U32 capUs{0}, playUs{0}, sendUs{0}, i2sError{0};
};
struct WtCapture {
  uint32_t id = 0;
  unsigned discard = 0, filled = 0, cursor = 0, phase = 0;
  uint16_t seq = 0;
  float x1 = 0, y1 = 0, agc = 1, agcEnv = 0, gate = 1;
  bool first = true;
  float history[FIR_TAPS * 2]{};
  int16_t block[BLOCK_SAMPLES]{};
  wt::Ima ima{};
  wt::Echo echo{};
  wt::Nlms nlms{};
};
struct WtPlayer {
  wt::Jitter jitter{};
  unsigned pos = BLOCK_SAMPLES, plc = 0, fadeIn = 0, tail = 0, blend = 0;
  int16_t pcm[BLOCK_SAMPLES]{}, previous[BLOCK_SAMPLES]{};
  bool havePrevious = false, voiced = false;
  float lastVoice = 0, tailStart = 0, blendStart = 0, far = 0;
  float dcIn = 0, dcOut = 0, rxGain = 1.0f;
  uint32_t id = 0, toneStamp = 0;
  WtTone tone = WtTone::Quiet;
  unsigned tonePos = 0;
  float phase = 0;
};
struct WtUi {
  wt::Button button{};
  uint32_t flashAt = 0, ringAt = 0, reportAt = 0, toneCounter = 0, nextId = 0;
  uint32_t previousTx = 0, previousRx = 0, previousVoice = 0, previousPlc = 0;
  uint32_t previousCapUs = 0, previousPlayUs = 0, previousSendUs = 0;
  unsigned flashes = 0, debug = DEBUG_LEVEL, logLength = 0, logSent = 0;
  bool fatal = false;
  char log[640]{};
};
struct WtEffects {
  // Supervisor. Build and queue a signalling frame.
  void send(Type t, uint32_t id, uint16_t seq, uint32_t alternate);
  // Supervisor. Publish audio ownership and update local user feedback.
  void changed(State state, uint32_t id, Notice notice);
};

static WtQueue<WtRx, WT_CTRL_RX> wtCtrlRx;
static WtQueue<WtRx, WT_AUDIO_RX> wtAudioRx;
static WtQueue<WtPlayed, WT_PLAY_RX> wtPlayRx;
static WtQueue<WtTx, WT_CTRL_TX> wtCtrlTx;
static WtCounters wtCount;
static WtUi wtUi;
static WtCapture wtCapture;
static WtPlayer wtPlayer;
static WtEffects wtEffects;
static wt::Call<WtEffects> wtCall(wtEffects);
static WtDepth wtDepth{};
static portMUX_TYPE wtDepthMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE wtTxMux = portMUX_INITIALIZER_UNLOCKED;
static WtTx wtTxAudio[TX_AUDIO_SLOTS];
static unsigned wtTxOldest = 0, wtTxSize = 0;
static StaticTask_t wtCcb, wtPcb, wtScb;
static StackType_t wtCstack[WT_STACK_CAPTURE / sizeof(StackType_t)];
static StackType_t wtPstack[WT_STACK_PLAY / sizeof(StackType_t)];
static StackType_t wtSstack[WT_STACK_SEND / sizeof(StackType_t)];
static TaskHandle_t wtCtask = nullptr, wtPtask = nullptr, wtStask = nullptr;
static hw_timer_t* wtDacTimer = nullptr;

static constexpr uint8_t WT_BROADCAST[6] = {255, 255, 255, 255, 255, 255};
static uint8_t wtLocalMac[6], wtPeerMac[6];          // peer MAC is immutable after publication
static uint32_t wtBoot = 0, wtPeerBoot = 0, wtPrevPeerBoot = 0, wtHelloAt = 0;
static U32 wtPeerReady{0}, wtSession{0}, wtSignallingId{0};
static U32 wtToneRequest{0}, wtFarLevel{0}, wtNearLevel{0}, wtCoupling{0}, wtSpeech{0}, wtRxGain{32768};
static U32 wtEchoBypass{!ECHO_ENABLE}, wtSendResult{0};

// Explicit internal RAM for state touched by the 8 kHz ISR. One writer per index.
DRAM_ATTR static uint8_t wtDacRing[DAC_RING];
DRAM_ATTR static U32 wtDacRead{0}, wtDacWrite{0}, wtDacRunning{0};
DRAM_ATTR static U32 wtDacFaults{0}, wtDacUnderruns{0}, wtDacTicks{0};
DRAM_ATTR static bool wtUnderrunLatched = false;
DRAM_ATTR static U32 wtDacReference[AEC_NLMS_ENABLE ? WT_REF_SLOTS : 1];
static float wtFir[FIR_TAPS];
static const float wtAgcEnvAttack = wt::alpha(AGC_ENV_ATTACK_MS, FS_IN);
static const float wtAgcEnvRelease = wt::alpha(AGC_ENV_RELEASE_MS, FS_IN);
static const float wtAgcGainUp = wt::alpha(AGC_GAIN_UP_MS, FS_IN);
static const float wtAgcGainDown = wt::alpha(AGC_GAIN_DOWN_MS, FS_IN);
static const float wtPlayAttack = wt::alpha(ECHO_ATTACK_MS, FS_OUT);
static const float wtPlayRelease = wt::alpha(ECHO_RELEASE_MS, FS_OUT);
static const float wtIdleFarRelease = wt::alpha(ECHO_RELEASE_MS, 1000);

// Explicit declarations keep Arduino's .ino prototype generator out of custom signatures.
static void wtDacIsr();
static bool wtBeginDac();
static bool wtBeginMic();
static bool wtBeginRadio();
static bool wtAddPeer(const uint8_t* mac);
static void wtQueueAudio(const WtTx& tx);
static bool wtNextAudio(WtTx& tx);
static void wtSendTask(void*);
static void wtCaptureTask(void*);
static void wtPlayTask(void*);
static void wtQueueTone(WtTone tone);
static void wtHello();
static void wtHandleRx(const WtRx& rx, uint32_t now);
static void wtTraffic(uint32_t now);
static void wtUpdateUi(uint32_t now);
static void wtSerial(uint32_t now);
static void wtReport(uint32_t now);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void wtOnSent(const wifi_tx_info_t*, esp_now_send_status_t status);
#else
static void wtOnSent(const uint8_t*, esp_now_send_status_t status);
#endif
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void wtOnRx(const esp_now_recv_info_t* info, const uint8_t* bytes, int length);
#else
static void wtOnRx(const uint8_t* mac, const uint8_t* bytes, int length);
#endif
static void wtResetCapture(WtCapture& cap, uint32_t id);
static void wtCaptureChunk(WtCapture& cap, const int32_t* raw, unsigned count, uint32_t dacTick);
static float wtReference(uint32_t tick);
static void wtResetPlayer(WtPlayer& player, uint32_t session);
static bool wtLoadBlock(WtPlayer& player);
static void wtDepthSample(unsigned depth);
static float wtVoiceSample(WtPlayer& player);
static float wtToneSample(WtPlayer& player);
static void wtDacFill(WtPlayer& player);
static uint32_t wtCandidate();
static bool wtFixedMatch(const uint8_t* mac);
static bool wtUseFrame(const WtTx& tx, uint32_t now);
static const char* wtStateName(State state);

// Timer ISR. Drain one byte, independently enforce the limit, then write DAC1's RTC register.
static void IRAM_ATTR wtDacIsr() {
  const uint32_t read = wtDacRead.load(std::memory_order_relaxed);
  uint8_t value = DAC_MID;
  if (read != wtDacWrite.load(std::memory_order_acquire)) {
    value = wtDacRing[read & (DAC_RING - 1)];
    wtDacRead.store(read + 1, std::memory_order_release);
    wtUnderrunLatched = false;
  } else if (wtDacRunning.load(std::memory_order_relaxed)) {
    if (!wtUnderrunLatched) {
      wtDacUnderruns.store(wtDacUnderruns.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
      wtUnderrunLatched = true;
    }
  } else {
    wtUnderrunLatched = false;
  }
  if (value < DAC_MID - DAC_LIMIT || value > DAC_MID + DAC_LIMIT) {
    wtDacFaults.store(wtDacFaults.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    value = value < DAC_MID ? DAC_MID - DAC_LIMIT : DAC_MID + DAC_LIMIT;
  }
  SET_PERI_REG_BITS(RTC_IO_PAD_DAC1_REG, RTC_IO_PDAC1_DAC, value, RTC_IO_PDAC1_DAC_S);
  if (AEC_NLMS_ENABLE) {
    const uint32_t tick = wtDacTicks.load(std::memory_order_relaxed);
    wtDacReference[tick & (WT_REF_SLOTS - 1)].store((tick << 8) | value, std::memory_order_relaxed);
    wtDacTicks.store(tick + 1, std::memory_order_release);
  }
}

// Boot. Configure the original 8 kHz timer and center the DAC before audio starts.
static bool wtBeginDac() {
  dacWrite(PIN_DAC, DAC_MID);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  wtDacTimer = timerBegin(1000000);
  if (!wtDacTimer) return false;
  timerAttachInterrupt(wtDacTimer, wtDacIsr);
  timerAlarm(wtDacTimer, 1000000 / FS_OUT, true, 0);
#else
  wtDacTimer = timerBegin(0, 80, true);
  if (!wtDacTimer) return false;
  timerAttachInterrupt(wtDacTimer, wtDacIsr, true);
  timerAlarmWrite(wtDacTimer, 1000000 / FS_OUT, true);
  timerAlarmEnable(wtDacTimer);
#endif
  return true;
}

// Boot. Install only the legacy RX driver, with the original DMA and left-slot geometry.
static bool wtBeginMic() {
  i2s_config_t cfg{};
  cfg.mode = i2s_mode_t(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = FS_IN;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
#if ESP_IDF_VERSION_MAJOR >= 5
  cfg.dma_desc_num = 6;
  cfg.dma_frame_num = DMA_SAMPLES;
#else
  cfg.dma_buf_count = 6;
  cfg.dma_buf_len = DMA_SAMPLES;
#endif
  i2s_pin_config_t pins{};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = PIN_MIC_SCK;
  pins.ws_io_num = PIN_MIC_WS;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = PIN_MIC_SD;
  return i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr) == ESP_OK &&
         i2s_set_pin(I2S_NUM_0, &pins) == ESP_OK;
}

// Wi-Fi task. Publish the result for the sender's single outstanding frame.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void wtOnSent(const wifi_tx_info_t*, esp_now_send_status_t status) {
#else
static void wtOnSent(const uint8_t*, esp_now_send_status_t status) {
#endif
  wtSendResult.store(status == ESP_NOW_SEND_SUCCESS ? 1 : 2, std::memory_order_release);
}

// Wi-Fi task. Copy only structurally valid packets into nonblocking, bounded RX queues.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void wtOnRx(const esp_now_recv_info_t* info, const uint8_t* bytes, int length) {
  const uint8_t* mac = info ? info->src_addr : nullptr;
#else
static void wtOnRx(const uint8_t* mac, const uint8_t* bytes, int length) {
#endif
  if (!mac || !bytes || length < int(wt::HEADER) || length > int(sizeof(wt::Wire))) return;
  WtRx item{};
  memcpy(item.mac, mac, sizeof(item.mac));
  memcpy(&item.wire, bytes, size_t(length));
  if (!wt::validWire(item.wire, size_t(length))) return;
  const auto queue = Type(item.wire.type) == Type::Audio ? wtAudioRx.handle : wtCtrlRx.handle;
  if (xQueueSend(queue, &item, 0) != pdTRUE) ++wtCount.rxDrop;
}

// Boot/supervisor. Install a station peer on the currently selected channel.
static bool wtAddPeer(const uint8_t* mac) {
  if (esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, mac, sizeof(peer.peer_addr));
  peer.ifidx = WIFI_IF_STA;
  peer.channel = ESPNOW_CHANNEL;
  return esp_now_add_peer(&peer) == ESP_OK;
}

// Boot. Start the station, lock the channel and register both short callbacks.
static bool wtBeginRadio() {
  if (!WiFi.mode(WIFI_STA)) return false;
  WiFi.disconnect();
  if (esp_wifi_get_mac(WIFI_IF_STA, wtLocalMac) != ESP_OK ||
      esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK ||
      esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
  if (MAX_TX_POWER_ENABLE && esp_wifi_set_max_tx_power(78) != ESP_OK)
    Serial.println("Maximum TX power request rejected; using the radio setting");
  wtBoot = esp_random();
  if (!wtBoot) wtBoot = 1;
  wtUi.nextId = esp_random();
  return esp_now_init() == ESP_OK && wtAddPeer(WT_BROADCAST) &&
         esp_now_register_send_cb(wtOnSent) == ESP_OK && esp_now_register_recv_cb(wtOnRx) == ESP_OK;
}

// Capture task. Drop the oldest frame atomically if the radio has fallen behind.
static void wtQueueAudio(const WtTx& tx) {
  bool dropped = false;
  portENTER_CRITICAL(&wtTxMux);
  if (wtTxSize == TX_AUDIO_SLOTS) {
    wtTxOldest = (wtTxOldest + 1) % TX_AUDIO_SLOTS;
    --wtTxSize;
    dropped = true;
  }
  wtTxAudio[(wtTxOldest + wtTxSize) % TX_AUDIO_SLOTS] = tx;
  ++wtTxSize;
  portEXIT_CRITICAL(&wtTxMux);
  if (dropped) ++wtCount.txDrop;
}

// Sender task. Pop one fresh candidate without waiting on the producer.
static bool wtNextAudio(WtTx& tx) {
  portENTER_CRITICAL(&wtTxMux);
  const bool available = wtTxSize != 0;
  if (available) {
    tx = wtTxAudio[wtTxOldest];
    wtTxOldest = (wtTxOldest + 1) % TX_AUDIO_SLOTS;
    --wtTxSize;
  }
  portEXIT_CRITICAL(&wtTxMux);
  return available;
}

// Sender task. Expire queued audio/control and reject frames superseded while queued.
static bool wtUseFrame(const WtTx& tx, uint32_t now) {
  const auto type = Type(tx.wire.type);
  const uint32_t id = wt::get32(tx.wire.call);
  if (type == Type::Audio) {
    if (id == wtSession.load(std::memory_order_acquire) && !wt::elapsed(now, tx.queuedAt, WT_AUDIO_AGE_MS)) return true;
    ++wtCount.txDrop;
    return false;
  }
  if (wt::elapsed(now, tx.queuedAt, WT_CONTROL_AGE_MS)) return false;
  if (type == Type::Request || type == Type::Accept || type == Type::Ping)
    return id == wtSignallingId.load(std::memory_order_acquire);
  return true;
}

// Sender task, core 1. Service control first and feed at most one frame to ESP-NOW at a time.
static void wtSendTask(void*) {
  bool pending = false, warned = false;
  uint32_t sentAt = 0, backoffAt = 0;
  unsigned backoff = 0;
  WtTx tx{};
  for (;;) {
    const uint32_t now = millis();
    if (pending) {
      const uint32_t result = wtSendResult.exchange(0, std::memory_order_acq_rel);
      if (result != 0) {
        if (result == 1) ++wtCount.tx;
        else ++wtCount.sendFail;
        pending = false;
      } else if (!warned && wt::elapsed(now, sentAt, WT_CB_WARN_MS)) {
        ++wtCount.slow;
        warned = true;
      }
    }
    if (!pending && wt::elapsed(now, backoffAt, backoff)) {
      for (unsigned i = 0; i < WT_CTRL_TX + TX_AUDIO_SLOTS; ++i) {
        if (xQueueReceive(wtCtrlTx.handle, &tx, 0) != pdTRUE && !wtNextAudio(tx)) break;
        const uint32_t dequeuedAt = millis();
        if (!wtUseFrame(tx, dequeuedAt)) continue;
        const bool broadcast = Type(tx.wire.type) == Type::Hello;
        if (!broadcast && !wtPeerReady.load(std::memory_order_acquire)) continue;
        const uint8_t* dest = broadcast ? WT_BROADCAST : wtPeerMac;
        const uint32_t started = micros();
        const esp_err_t result = esp_now_send(dest, reinterpret_cast<const uint8_t*>(&tx.wire),
                                              wt::HEADER + tx.wire.length);
        wtCount.sendUs.fetch_add(micros() - started, std::memory_order_relaxed);
        if (result == ESP_OK) {
          pending = true; warned = false; sentAt = dequeuedAt; backoff = 0;
        } else {
          ++wtCount.sendFail;
          if (result == ESP_ERR_ESPNOW_NO_MEM) ++wtCount.noMem;
          backoffAt = dequeuedAt;
          backoff = 5;
        }
        break;
      }
    }
    vTaskDelay(1);
  }
}

// Capture task. Reset all per-call capture and echo state before the settle interval.
static void wtResetCapture(WtCapture& cap, uint32_t id) {
  cap.id = id;
  cap.discard = id ? WT_MIC_SETTLE_SAMPLES : 0;
  cap.filled = cap.cursor = cap.phase = 0;
  cap.seq = 0;
  cap.x1 = cap.y1 = cap.agcEnv = 0;
  cap.agc = cap.gate = 1;
  cap.first = true;
  cap.ima = {};
  cap.echo.reset();
  cap.nlms.reset();
  memset(cap.history, 0, sizeof(cap.history));
  wtNearLevel.store(0);
  wtCoupling.store(uint32_t(ECHO_COUPLING_START * 1000));
  wtSpeech.store(uint32_t(wt::Speech::Idle));
  wtRxGain.store(32768);
}

// Capture task. Fetch the exact DAC code from the requested tick if its tag is still current.
static float wtReference(uint32_t tick) {
  if (!AEC_NLMS_ENABLE) return 0;
  const uint32_t entry = wtDacReference[tick & (WT_REF_SLOTS - 1)].load(std::memory_order_relaxed);
  if ((entry >> 8) != (tick & 0x00ffffff) ||
      (entry & 255) < DAC_MID - DAC_LIMIT || (entry & 255) > DAC_MID + DAC_LIMIT) return 0;
  return float(int(entry & 255) - int(DAC_MID)) / float(DAC_LIMIT);
}

// Capture task. High-pass, estimate speech, apply AGC, decimate, and emit full ADPCM blocks.
static void wtCaptureChunk(WtCapture& cap, const int32_t* raw, unsigned count, uint32_t dacTick) {
  const float far = float(wtFarLevel.load(std::memory_order_relaxed));
  const bool echoEnabled = !wtEchoBypass.load(std::memory_order_relaxed);
  for (unsigned i = 0; i < count; ++i) {
    if (cap.discard) { --cap.discard; continue; }
    const float x = float(raw[i] >> MIC_SHIFT);
    if (cap.first) { cap.x1 = x; cap.first = false; }
    float sample = x - cap.x1 + HP_R * cap.y1;
    cap.x1 = x;
    cap.y1 = sample;
    cap.echo.update(sample, far, echoEnabled);
    if (AGC_ENABLE) {
      if (!cap.echo.hang) {
        cap.agcEnv = wt::envelope(cap.agcEnv, fabsf(sample), wtAgcEnvAttack, wtAgcEnvRelease);
        const float target = cap.agcEnv <= AGC_GATE ? 1.0f : wt::clampFloat(AGC_TARGET / cap.agcEnv, 1, AGC_MAX_GAIN);
        cap.agc = wt::envelope(cap.agc, target, wtAgcGainUp, wtAgcGainDown);
        const float gateTarget = AGC_GATE > 0 ? wt::clampFloat(cap.agcEnv / AGC_GATE, 0, 1) : 1.0f;
        cap.gate = wt::envelope(cap.gate, gateTarget, wtAgcEnvAttack, wtAgcGainUp);
      }
      sample *= cap.agc * cap.gate;
    }
    const unsigned at = cap.cursor;
    cap.history[at] = cap.history[at + FIR_TAPS] = sample;
    if (++cap.cursor == FIR_TAPS) cap.cursor = 0;
    cap.phase ^= 1;
    if (cap.phase) continue;
    const float* newest = &cap.history[at + FIR_TAPS];
    float filtered = 0;
    for (unsigned tap = 0; tap < FIR_TAPS; ++tap) filtered += wtFir[tap] * newest[-int(tap)];
    if (AEC_NLMS_ENABLE && echoEnabled) {
      // DMA is timestamped at return. Subtract its relative sample age and FIR delay
      // from the actual DAC timeline before applying the calibrated acoustic offset.
      const uint32_t refTick = dacTick - 1 - (count - 1 - i) / 2 -
                               (FIR_TAPS - 1) / 4 - NLMS_DELAY_MS * (FS_OUT / 1000);
      const float gain = AGC_ENABLE ? wt::clampFloat(cap.agc * cap.gate, 0.1f, AGC_MAX_GAIN) : 1.0f;
      filtered = gain * cap.nlms.process(filtered / gain, wtReference(refTick),
                                        cap.echo.mode == wt::Speech::FarOnly);
    }
    cap.block[cap.filled++] = wt::pcm16(filtered * cap.echo.txGain);
    if (cap.filled == BLOCK_SAMPLES) {
      WtTx tx{};
      tx.queuedAt = millis();
      wt::makeWire(tx.wire, Type::Audio, wtBoot, cap.id, cap.seq++, BLOCK_BYTES);
      wt::encode(cap.block, tx.wire.data, cap.ima);
      if (wtSession.load(std::memory_order_acquire) == cap.id) wtQueueAudio(tx);
      cap.filled = 0;
    }
  }
  wtNearLevel.store(uint32_t(cap.echo.nearLevel), std::memory_order_relaxed);
  wtCoupling.store(uint32_t(cap.echo.coupling * 1000), std::memory_order_relaxed);
  wtSpeech.store(uint32_t(cap.echo.mode), std::memory_order_relaxed);
  wtRxGain.store(uint32_t(cap.echo.rxTarget * 32768), std::memory_order_relaxed);
}

// Capture task, core 1. Always service DMA. The only blocking call is waiting for microphone data.
static void wtCaptureTask(void*) {
  static int32_t raw[DMA_SAMPLES];
  unsigned plotChunks = 0;
  int16_t plotLow = 32767, plotHigh = -32768;
  for (;;) {
    size_t bytes = 0;
    const auto status = i2s_read(I2S_NUM_0, raw, sizeof(raw), &bytes, pdMS_TO_TICKS(25));
    if (status != ESP_OK && status != ESP_ERR_TIMEOUT) {
      ++wtCount.i2sError;
      vTaskDelay(1);
      continue;
    }
    if (!bytes || bytes > sizeof(raw)) { ++wtCount.i2sError; continue; }
    const uint32_t stamp = AEC_NLMS_ENABLE ? wtDacTicks.load(std::memory_order_acquire) : 0;
    const uint32_t start = micros();
    const unsigned count = unsigned(bytes / sizeof(raw[0]));
    const uint32_t id = wtSession.load(std::memory_order_acquire);
    if (id != wtCapture.id) wtResetCapture(wtCapture, id);
    if (id) wtCaptureChunk(wtCapture, raw, count, stamp);
    if (DEBUG_MIC_PLOT) {
      for (unsigned i = 0; i < count; ++i) {
        const int16_t value = wt::pcm16(float(raw[i] >> MIC_SHIFT));
        if (value < plotLow) plotLow = value;
        if (value > plotHigh) plotHigh = value;
      }
      if (++plotChunks >= 5) {
        char line[24];
        const int n = snprintf(line, sizeof(line), "%d,%d\n", int(plotLow), int(plotHigh));
        if (n > 0 && n <= Serial.availableForWrite()) Serial.write(reinterpret_cast<const uint8_t*>(line), n);
        plotChunks = 0; plotLow = 32767; plotHigh = -32768;
      }
    }
    wtCount.capUs.fetch_add(micros() - start, std::memory_order_relaxed);
  }
}

// Playout task. Clear decode history on session changes and finish a short local fade if needed.
static void wtResetPlayer(WtPlayer& player, uint32_t session) {
  if (player.voiced) {
    player.tailStart = player.lastVoice * player.rxGain;
    player.tail = FADE_SAMPLES;
  }
  player.jitter.reset();
  player.id = session;
  player.pos = BLOCK_SAMPLES;
  player.plc = player.fadeIn = player.blend = 0;
  player.havePrevious = player.voiced = false;
  player.lastVoice = player.far = 0;
  player.rxGain = 1.0f;
  wtFarLevel.store(0);
  wtDacRunning.store(0);
}

// Playout task. Accumulate depth for the next supervisor report.
static void wtDepthSample(unsigned depth) {
  portENTER_CRITICAL(&wtDepthMux);
  if (!wtDepth.count || depth < wtDepth.low) wtDepth.low = depth;
  if (!wtDepth.count || depth > wtDepth.high) wtDepth.high = depth;
  ++wtDepth.count;
  wtDepth.sum += depth;
  portEXIT_CRITICAL(&wtDepthMux);
}

// Playout task. Pull a tagged block, handle drift and prepare the next rendered segment.
static bool wtLoadBlock(WtPlayer& player) {
  uint8_t data[BLOCK_BYTES];
  bool drift = false;
  const unsigned depth = player.jitter.depth();
  const wt::Playout result = player.jitter.next(data, drift);
  if (result == wt::Playout::Waiting) return false;
  wtDepthSample(depth);
  if (drift) ++wtCount.drift;
  if (result == wt::Playout::Rebuffer) {
    ++wtCount.rebuffer;
    player.tailStart = player.lastVoice * player.rxGain;
    player.tail = FADE_SAMPLES;
    player.voiced = player.havePrevious = false;
    player.plc = 0;
    wtDacRunning.store(0, std::memory_order_relaxed);
    return false;
  }

  const bool fromConcealment = player.plc != 0;
  if (result == wt::Playout::Frame) {
    wt::decode(data, player.pcm);
    memcpy(player.previous, player.pcm, sizeof(player.pcm));
    player.havePrevious = true;
    player.plc = 0;
    ++wtCount.voice;
  } else {
    ++wtCount.concealed;
    const int divisor = 1 << ++player.plc;          // Jitter caps the run at three.
    for (unsigned i = 0; i < BLOCK_SAMPLES; ++i)
      player.pcm[i] = player.havePrevious ? int16_t(player.previous[i] / divisor) : 0;
  }
  if (!player.voiced) player.fadeIn = FADE_SAMPLES;
  else if (drift || fromConcealment || result == wt::Playout::Conceal) {
    player.blendStart = player.lastVoice;
    player.blend = CROSSFADE_SAMPLES;
  }
  player.voiced = true;
  player.pos = 0;
  return true;
}

// Playout task. Crossfade PLC/drift boundaries and apply a 20 ms voice fade-in.
static float wtVoiceSample(WtPlayer& player) {
  float voice = player.pcm[player.pos++];
  if (player.blend) {
    const float fraction = float(player.blend--) / CROSSFADE_SAMPLES;
    voice += fraction * (player.blendStart - voice);
  }
  if (player.fadeIn) voice *= 1.0f - float(player.fadeIn--) / FADE_SAMPLES;
  player.lastVoice = voice;
  return voice;
}

// Playout task. Generate short, centered tones through the same output path as voice.
static float wtToneSample(WtPlayer& player) {
  constexpr unsigned segment = FS_OUT * 80 / 1000;
  constexpr unsigned ramp = FS_OUT * 10 / 1000;
  unsigned duration = segment;
  unsigned pos = player.tonePos;
  float hz = 0;
  switch (player.tone) {
    case WtTone::Connect: hz = pos < segment ? 660 : 990; duration *= 2; break;
    case WtTone::End: hz = pos < segment ? 880 : 440; duration *= 2; break;
    case WtTone::Decline: hz = 400; break;
    case WtTone::Ring: hz = 760; break;
    case WtTone::Quiet: return 0;
  }
  if (pos >= duration) { player.tone = WtTone::Quiet; return 0; }
  pos %= segment;
  if (pos == 0) player.phase = 0;
  const float attack = float(pos) / ramp;
  const float release = float(segment - 1 - pos) / ramp;
  const float shape = wt::clampFloat(attack < release ? attack : release, 0, 1);
  const float wave = sinf(player.phase) * WT_TONE_PEAK * shape;
  player.phase += 2.0f * wt::PI_F * hz / FS_OUT;
  if (player.phase >= 2.0f * wt::PI_F) player.phase -= 2.0f * wt::PI_F;
  if (++player.tonePos == duration) player.tone = WtTone::Quiet;
  return wave;
}

// Playout task. Refill only the low watermark. The ISR's read clock determines the pace.
static void wtDacFill(WtPlayer& player) {
  uint32_t write = wtDacWrite.load(std::memory_order_relaxed);
  const uint32_t read = wtDacRead.load(std::memory_order_acquire);
  unsigned remaining = write - read < DAC_FILL ? DAC_FILL - unsigned(write - read) : 0;
  bool tryBlock = player.id != 0;
  const float rxTarget = float(wtRxGain.load(std::memory_order_relaxed)) / 32768.0f;
  while (remaining--) {
    if (player.pos == BLOCK_SAMPLES && tryBlock) tryBlock = wtLoadBlock(player);
    const bool haveVoice = player.pos < BLOCK_SAMPLES;
    if (!haveVoice && player.tone == WtTone::Quiet && !player.tail) break;
    const float voice = haveVoice ? wtVoiceSample(player) : 0;
    const float tone = wtToneSample(player);
    const float tail = player.tail ? player.tailStart * (float(player.tail--) / FADE_SAMPLES) : 0;
    const float audibleVoice = voice * player.rxGain;
    player.far = wt::envelope(player.far, fabsf(audibleVoice + tone + tail), wtPlayAttack, wtPlayRelease);
    // Capture publishes a smoothed target, then the player interpolates between chunks.
    player.rxGain = wt::envelope(player.rxGain, rxTarget, wtPlayRelease, wtPlayAttack);
    const float mixed = audibleVoice + tone + tail;
    const float dcBlocked = mixed - player.dcIn + 0.995f * player.dcOut;
    player.dcIn = mixed;
    player.dcOut = dcBlocked;
    wtDacRing[write++ & (DAC_RING - 1)] = wt::dacCode(dcBlocked);
  }
  if (write == wtDacWrite.load(std::memory_order_relaxed) && write == read) {
    player.dcIn = player.dcOut = 0;
    player.far *= 1.0f - wtIdleFarRelease;  // 1 ms ticks during silence/re-prefill.
  }
  wtDacWrite.store(write, std::memory_order_release);
  wtDacRunning.store(player.voiced, std::memory_order_relaxed);
  wtFarLevel.store(uint32_t(player.far), std::memory_order_relaxed);
}

// Playout task, core 1. Own the jitter slots, decoder, mixing and the DAC write index.
static void wtPlayTask(void*) {
  WtPlayed incoming{};
  for (;;) {
    const uint32_t started = micros();
    const uint32_t id = wtSession.load(std::memory_order_acquire);
    if (id != wtPlayer.id) wtResetPlayer(wtPlayer, id);
    const uint32_t tone = wtToneRequest.load(std::memory_order_acquire);
    if (tone != wtPlayer.toneStamp) {
      wtPlayer.toneStamp = tone;
      wtPlayer.tone = WtTone(tone & 255);
      wtPlayer.tonePos = 0;
      wtPlayer.phase = 0;
    }
    for (unsigned i = 0; i < WT_PLAY_RX; ++i) {
      if (xQueueReceive(wtPlayRx.handle, &incoming, 0) != pdTRUE) break;
      if (!id || incoming.id != id) continue;
      switch (wtPlayer.jitter.insert(incoming.seq, incoming.data)) {
        case wt::Insert::Stored: break;
        case wt::Insert::Duplicate: ++wtCount.duplicate; break;
        case wt::Insert::Late: ++wtCount.late; break;
        case wt::Insert::TooFar: ++wtCount.rxDrop; break;
      }
    }
    wtDacFill(wtPlayer);
    wtCount.playUs.fetch_add(micros() - started, std::memory_order_relaxed);
    vTaskDelay(1);
  }
}

// Supervisor. Stamp every tone request so a repeat of the same code can be played again.
static void wtQueueTone(WtTone tone) {
  wtToneRequest.store((++wtUi.toneCounter << 8) | uint8_t(tone), std::memory_order_release);
}

// Supervisor. Queue a versioned control packet, independent of capture/backpressure.
void WtEffects::send(Type type, uint32_t id, uint16_t seq, uint32_t alternate) {
  WtTx frame{};
  frame.queuedAt = millis();
  wt::makeWire(frame.wire, type, wtBoot, id, seq, type == Type::Accept ? 4 : 0);
  if (type == Type::Accept) wt::put32(frame.wire.data, alternate);
  if (xQueueSend(wtCtrlTx.handle, &frame, 0) != pdTRUE) ++wtCount.sendFail;
}

// Supervisor. Handle the four call states plus tone and LED overlays.
void WtEffects::changed(State state, uint32_t id, Notice notice) {
  const uint32_t now = millis();
  wtSignallingId.store(id, std::memory_order_release);
  wtSession.store(state == State::InCall ? id : 0, std::memory_order_release);
  if (state == State::Calling || state == State::Ringing) wtQueueTone(WtTone::Quiet);
  wtUi.flashes = 0;
  switch (notice) {
    case Notice::Ring: wtUi.ringAt = now - 1000; break;
    case Notice::Connect:
      wtUi.reportAt = now;
      wtUi.previousTx = wtCount.tx.load(); wtUi.previousRx = wtCount.rx.load();
      wtUi.previousVoice = wtCount.voice.load(); wtUi.previousPlc = wtCount.concealed.load();
      wtUi.previousCapUs = wtCount.capUs.load(); wtUi.previousPlayUs = wtCount.playUs.load();
      wtUi.previousSendUs = wtCount.sendUs.load();
      portENTER_CRITICAL(&wtDepthMux);
      wtDepth = {};
      portEXIT_CRITICAL(&wtDepthMux);
      wtQueueTone(WtTone::Connect);
      break;
    case Notice::Declined: wtUi.flashes = 3; wtQueueTone(WtTone::Decline); break;
    case Notice::Missed: wtUi.flashes = 3; wtQueueTone(WtTone::Quiet); break;
    case Notice::Unreachable: case Notice::Lost: wtUi.flashes = 5; wtQueueTone(WtTone::Quiet); break;
    case Notice::Ended: wtUi.flashes = 2; wtQueueTone(WtTone::End); break;
    case Notice::None: wtQueueTone(WtTone::Quiet); break;
  }
  wtUi.flashAt = now;
  if (!DEBUG_MIC_PLOT && wtUi.debug >= 2 && wtUi.logSent == wtUi.logLength) {
    wtUi.logLength = unsigned(snprintf(wtUi.log, sizeof(wtUi.log), "state=%s call=%08lX event=%u\n",
      wtStateName(state), static_cast<unsigned long>(id), unsigned(notice)));
    wtUi.logSent = 0;
  }
}

// Supervisor. Announce the boot token, pair ID and selected codec geometry.
static void wtHello() {
  WtTx frame{};
  frame.queuedAt = millis();
  wt::makeWire(frame.wire, Type::Hello, wtBoot, 0, BLOCK_SAMPLES, 3);
  frame.wire.data[0] = 'W'; frame.wire.data[1] = 'T'; frame.wire.data[2] = PAIR_ID;
  xQueueSend(wtCtrlTx.handle, &frame, 0);
}

// Supervisor. Derive the reciprocal peer from the same two-MAC configuration.
static bool wtFixedMatch(const uint8_t* mac) {
  if (!USE_FIXED_PEER) return true;
  const bool localA = memcmp(wtLocalMac, FIXED_UNIT_A_MAC, 6) == 0;
  const bool localB = memcmp(wtLocalMac, FIXED_UNIT_B_MAC, 6) == 0;
  return localA != localB && memcmp(mac, localA ? FIXED_UNIT_B_MAC : FIXED_UNIT_A_MAC, 6) == 0;
}

// Supervisor. Accept application traffic only from the paired MAC and its current boot.
static void wtHandleRx(const WtRx& rx, uint32_t now) {
  const auto& w = rx.wire;
  const auto type = Type(w.type);
  const uint32_t boot = wt::get32(w.boot);
  const bool paired = wtPeerReady.load(std::memory_order_acquire);
  if (type == Type::Hello) {
    if (memcmp(wtLocalMac, rx.mac, 6) == 0 || !wtFixedMatch(rx.mac) ||
        (paired && memcmp(wtPeerMac, rx.mac, 6) != 0) ||
        boot == wtPeerBoot || boot == wtPrevPeerBoot || wtCall.state() != State::Idle) return;
    if (!paired) {
      if (!wtAddPeer(rx.mac)) return;
      memcpy(wtPeerMac, rx.mac, 6);
      wtPeerReady.store(1, std::memory_order_release);
    }
    wtPrevPeerBoot = wtPeerBoot;
    wtPeerBoot = boot;
    wtCall.peerBoot(memcmp(wtLocalMac, wtPeerMac, 6) < 0);
    if (!DEBUG_MIC_PLOT && wtUi.logSent == wtUi.logLength) {
      wtUi.logLength = unsigned(snprintf(wtUi.log, sizeof(wtUi.log),
        "Paired with %02X:%02X:%02X:%02X:%02X:%02X\n",
        unsigned(rx.mac[0]), unsigned(rx.mac[1]), unsigned(rx.mac[2]),
        unsigned(rx.mac[3]), unsigned(rx.mac[4]), unsigned(rx.mac[5])));
      wtUi.logSent = 0;
    }
    wtHello();
    wtHelloAt = now;
    return;
  }
  if (!paired || boot != wtPeerBoot || memcmp(wtPeerMac, rx.mac, 6) != 0) return;
  if (TEST_RX_LOSS_PERCENT && esp_random() % 100 < TEST_RX_LOSS_PERCENT) {
    ++wtCount.simLoss;
    return;
  }
  const uint32_t id = wt::get32(w.call);
  const uint16_t seq = wt::get16(w.sequence);
  const bool inCall = wtCall.state() == State::InCall && wtCall.id() == id;
  if (inCall) ++wtCount.rx;
  if (type == Type::Audio && !inCall) return;
  wtCall.receive(type, id, seq, type == Type::Accept ? wt::get32(w.data) : 0, now);
  if (type == Type::Audio && wtCall.state() == State::InCall) {
    WtPlayed play{};
    play.id = id; play.seq = seq;
    memcpy(play.data, w.data, BLOCK_BYTES);
    if (xQueueSend(wtPlayRx.handle, &play, 0) != pdTRUE) ++wtCount.rxDrop;
  }
}

// Supervisor. Cap work per tick and prioritize ring, ACK and hang-up traffic.
static void wtTraffic(uint32_t now) {
  WtRx rx{};
  for (unsigned i = 0; i < WT_CTRL_RX && xQueueReceive(wtCtrlRx.handle, &rx, 0) == pdTRUE; ++i)
    wtHandleRx(rx, now);
  for (unsigned i = 0; i < WT_AUDIO_RX && xQueueReceive(wtAudioRx.handle, &rx, 0) == pdTRUE; ++i)
    wtHandleRx(rx, now);
  if (wt::elapsed(now, wtHelloAt, HELLO_MS)) { wtHello(); wtHelloAt = now; }
}

// Supervisor. Generate monotonic, nonzero call IDs from the randomized boot seed.
static uint32_t wtCandidate() {
  if (++wtUi.nextId == 0) ++wtUi.nextId;
  return wtUi.nextId;
}

// Supervisor. Blink twice per second while ringing and show short terminal overlays.
static void wtUpdateUi(uint32_t now) {
  if (wtUi.button.sample(digitalRead(PIN_BUTTON) == LOW, now))
    wtCall.press(now, wtPeerReady.load(), wtCall.state() == State::Idle ? wtCandidate() : 0);
  const State state = wtCall.state();
  bool led = state == State::InCall;
  if (state == State::Calling || state == State::Ringing)
    led = ((now - wtCall.changedAt()) / WT_RING_HALF_MS) % 2 == 0;
  if (state == State::Ringing && RING_TONE_ENABLE && wt::elapsed(now, wtUi.ringAt, 1000)) {
    wtQueueTone(WtTone::Ring);
    wtUi.ringAt = now;
  }
  if (wtUi.flashes) {
    const uint32_t step = (now - wtUi.flashAt) / WT_FLASH_HALF_MS;
    if (step >= 2 * wtUi.flashes) wtUi.flashes = 0;
    else led = step % 2 == 0;
  }
  digitalWrite(PIN_LED, led ? HIGH : LOW);
}

// Supervisor and diagnostics. Get the user-visible name of the current call state.
static const char* wtStateName(State state) {
  switch (state) {
    case State::Idle: return "IDLE";
    case State::Calling: return "CALLING";
    case State::Ringing: return "RINGING";
    case State::InCall: return "IN_CALL";
  }
  return "?";
}

// Supervisor. Collect interval/cumulative statistics and defer UART output to the serial pump.
static void wtReport(uint32_t now) {
  if (DEBUG_MIC_PLOT || wtUi.logSent != wtUi.logLength) return;
  const uint32_t span = now - wtUi.reportAt;
  const uint32_t ms = span ? span : 1;
  wtUi.reportAt = now;
  const uint32_t tx = wtCount.tx.load(), rx = wtCount.rx.load();
  const uint32_t voice = wtCount.voice.load(), plc = wtCount.concealed.load();
  const uint32_t capUs = wtCount.capUs.load(), playUs = wtCount.playUs.load(), sendUs = wtCount.sendUs.load();
  WtDepth depth{};
  portENTER_CRITICAL(&wtDepthMux);
  depth = wtDepth;
  wtDepth = {};
  portEXIT_CRITICAL(&wtDepthMux);
  const uint32_t count = voice - wtUi.previousVoice + plc - wtUi.previousPlc;
  const unsigned depth10 = depth.count ? unsigned(uint64_t(depth.sum) * 10 / depth.count) : 0;
  const unsigned loss10 = count ? unsigned(uint64_t(plc - wtUi.previousPlc) * 1000 / count) : 0;
  const unsigned tx10 = unsigned(uint64_t(tx - wtUi.previousTx) * 10000 / ms);
  const unsigned rx10 = unsigned(uint64_t(rx - wtUi.previousRx) * 10000 / ms);
  const unsigned latency = BLOCK_MS + 8 + 2 + 8 + (depth10 > 10 ? (depth10 - 10) * BLOCK_MS / 10 : 0)
                           + 1000 * DAC_FILL / FS_OUT;
  const unsigned coupling = wtCoupling.load();
  const unsigned cap10 = (capUs - wtUi.previousCapUs) / ms;
  const unsigned play10 = (playUs - wtUi.previousPlayUs) / ms;
  const unsigned send10 = (sendUs - wtUi.previousSendUs) / ms;
  const char* speech[] = {"IDLE", "NEAR_ONLY", "FAR_ONLY", "DOUBLE_TALK"};
  const unsigned sp = wtSpeech.load();
  const int len = snprintf(wtUi.log, sizeof(wtUi.log),
    "%s tx/s=%u.%u rx/s=%u.%u PLC-loss=%u.%u%% jb=%u/%u.%u/%u one-way~%ums "
    "fail=%u slow=%u noMem=%u DACund=%u DACclamp=%u rebuf=%u dropTx=%u dropRx=%u late=%u dup=%u drift=%u plc=%u sim=%u micErr=%u "
    "echo=%s near=%u far=%u coupling=%u.%03u heap=%u/%u stackB=%u/%u/%u/%u work%%=%u.%u/%u.%u/%u.%u\n",
    wtStateName(wtCall.state()), tx10 / 10, tx10 % 10, rx10 / 10, rx10 % 10, loss10 / 10, loss10 % 10,
    unsigned(depth.low), depth10 / 10, depth10 % 10, unsigned(depth.high), latency, unsigned(wtCount.sendFail.load()),
    unsigned(wtCount.slow.load()), unsigned(wtCount.noMem.load()), unsigned(wtDacUnderruns.load()),
    unsigned(wtDacFaults.load()), unsigned(wtCount.rebuffer.load()), unsigned(wtCount.txDrop.load()),
    unsigned(wtCount.rxDrop.load()), unsigned(wtCount.late.load()), unsigned(wtCount.duplicate.load()),
    unsigned(wtCount.drift.load()), unsigned(plc), unsigned(wtCount.simLoss.load()), unsigned(wtCount.i2sError.load()),
    wtEchoBypass.load() ? "BYPASS" : speech[sp < 4 ? sp : 0], unsigned(wtNearLevel.load()),
    unsigned(wtFarLevel.load()), coupling / 1000, coupling % 1000,
    unsigned(ESP.getFreeHeap()), unsigned(ESP.getMinFreeHeap()),
    unsigned(uxTaskGetStackHighWaterMark(wtCtask)), unsigned(uxTaskGetStackHighWaterMark(wtPtask)),
    unsigned(uxTaskGetStackHighWaterMark(wtStask)), unsigned(uxTaskGetStackHighWaterMark(nullptr)),
    cap10 / 10, cap10 % 10, play10 / 10, play10 % 10, send10 / 10, send10 % 10);
  wtUi.logLength = len < 0 ? 0 : (len < int(sizeof(wtUi.log)) ? unsigned(len) : sizeof(wtUi.log) - 1);
  wtUi.logSent = 0;
  wtUi.previousTx = tx; wtUi.previousRx = rx; wtUi.previousVoice = voice; wtUi.previousPlc = plc;
  wtUi.previousCapUs = capUs; wtUi.previousPlayUs = playUs; wtUi.previousSendUs = sendUs;
}

// Supervisor. Read bounded commands and write only as much as the UART can accept.
static void wtSerial(uint32_t now) {
  for (unsigned i = 0; i < 8 && Serial.available(); ++i) {
    switch (Serial.read()) {
      case 'c':
        if (wtCall.state() == State::Idle) wtCall.press(now, wtPeerReady.load(), wtCandidate());
        break;
      case 'e':
        if (wtCall.state() == State::Calling || wtCall.state() == State::InCall)
          wtCall.press(now, true, 0);
        break;
      case 'd': wtUi.debug = (wtUi.debug + 1) % 3; break;
      case 's': wtReport(now); break;
      case 'b': wtEchoBypass.store(!wtEchoBypass.load()); break;
    }
  }
  if (wtUi.debug && wtCall.state() == State::InCall && wt::elapsed(now, wtUi.reportAt, 1000)) wtReport(now);
  if (wtUi.logSent < wtUi.logLength) {
    const int capacity = Serial.availableForWrite();
    if (capacity > 0) {
      const unsigned left = wtUi.logLength - wtUi.logSent;
      const unsigned chunk = left < unsigned(capacity) ? left : unsigned(capacity);
      wtUi.logSent += Serial.write(reinterpret_cast<const uint8_t*>(wtUi.log + wtUi.logSent), chunk);
    }
  }
}

// Arduino setup, core 1. Hardware, queues and all task stacks are ready before entering the UI.
void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  wtUi.button.raw = wtUi.button.stable = digitalRead(PIN_BUTTON) == LOW;
  wt::designFir(wtFir);
  if (!wtBeginDac() || !wtCtrlRx.begin() || !wtAudioRx.begin() || !wtPlayRx.begin() ||
      !wtCtrlTx.begin() || !wtBeginMic() || !wtBeginRadio()) {
    wtUi.fatal = true;
    Serial.println("Initialization failed (DAC, queues, I2S or Wi-Fi). Check hardware and reset.");
    return;
  }
  wtCtask = xTaskCreateStaticPinnedToCore(wtCaptureTask, "callMic", WT_STACK_CAPTURE, nullptr,
                                         5, wtCstack, &wtCcb, 1);
  wtPtask = xTaskCreateStaticPinnedToCore(wtPlayTask, "callPlay", WT_STACK_PLAY, nullptr,
                                         5, wtPstack, &wtPcb, 1);
  wtStask = xTaskCreateStaticPinnedToCore(wtSendTask, "callSend", WT_STACK_SEND, nullptr,
                                         4, wtSstack, &wtScb, 1);
  if (!wtCtask || !wtPtask || !wtStask) {
    wtUi.fatal = true;
    Serial.println("Task creation failed. Reset after checking the board configuration.");
    return;
  }
  if (!DEBUG_MIC_PLOT) {
    Serial.printf("CallMode ESP32 %02X:%02X:%02X:%02X:%02X:%02X pair=%u channel=%u block=%ums DAC=128+/-%u heap=%u\n",
      unsigned(wtLocalMac[0]), unsigned(wtLocalMac[1]), unsigned(wtLocalMac[2]), unsigned(wtLocalMac[3]),
      unsigned(wtLocalMac[4]), unsigned(wtLocalMac[5]), unsigned(PAIR_ID), unsigned(ESPNOW_CHANNEL),
      BLOCK_MS, DAC_LIMIT, unsigned(ESP.getFreeHeap()));
    Serial.println("Commands c call, e end/cancel, d debug, s statistics, b echo bypass");
  }
  const uint32_t now = millis();
  wtCall.begin(now);
  wtUi.reportAt = now;
  wtHelloAt = now - HELLO_MS;
}

// Arduino loop, core 1. Own the supervisor and UI. No per-sample processing here.
void loop() {
  const uint32_t now = millis();
  if (wtUi.fatal) {
    digitalWrite(PIN_LED, (now / 100) % 2);
    delay(10);
    return;
  }
  wtTraffic(now);
  wtCall.advance(now);
  wtUpdateUi(now);
  wtSerial(now);
  delay(2);
}
