// Host tests exercise the exact protocol, call, jitter and DSP code included by the sketch.
#include "../CallMode/Dsp.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace wt;

// Fail with a source location even when compiling with NDEBUG.
#define CHECK(condition) do { if (!(condition)) { \
  std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); std::exit(1); \
} } while (false)

struct Frame {
  Type type;
  uint32_t id;
  uint16_t seq;
  uint32_t alt;
};

struct Stub {
  std::vector<Frame> frames;
  std::vector<Notice> notices;

  // Host effect sink. Hold packets so tests can inject delays, duplicates and loss.
  void send(Type t, uint32_t id, uint16_t seq, uint32_t alt) { frames.push_back({t, id, seq, alt}); }
  // Host effect sink. Record the UI and audio transition notices.
  void changed(State, uint32_t, Notice n) { notices.push_back(n); }
  // Host assertion helper. Count packets of the selected type.
  size_t copies(Type t) const {
    return size_t(std::count_if(frames.begin(), frames.end(), [t](const Frame& f) { return f.type == t; }));
  }
};

struct Unit {
  Stub io;
  Call<Stub> call;

  // Test adapter. Configure one end of a paired call.
  explicit Unit(bool lower) : call(io) { call.begin(1000); call.peerBoot(lower); }
  // Test adapter. Deliver a prevalidated packet from the current compatible peer.
  void rx(const Frame& f, uint32_t now) { call.receive(f.type, f.id, f.seq, f.alt, now); }
};

// Test adapter. Deliver all emitted frames and retain new replies for the next transfer.
static void transfer(Unit& source, Unit& dest, uint32_t now) {
  std::vector<Frame> frames;
  frames.swap(source.io.frames);
  for (const Frame& f : frames) dest.rx(f, now);
}

// Exercise malformed length/type, wrong pair and version, codec mismatch and audio metadata.
static void wireTest() {
  Wire w{};
  makeWire(w, Type::Hello, 0x8432e158u, 0, BLOCK_SAMPLES, 3);
  w.data[0] = 'W'; w.data[1] = 'T'; w.data[2] = PAIR_ID;
  CHECK(get32(w.boot) == 0x8432e158u);
  CHECK(validWire(w, HEADER + 3));
  CHECK(!validWire(w, HEADER + 2));
  CHECK(!validWire(w, 0));
  CHECK(!validWire(w, 251));
  ++w.version;
  CHECK(!validWire(w, HEADER + 3));
  w.version = VERSION; ++w.pair;
  CHECK(!validWire(w, HEADER + 3));
  w.pair = PAIR_ID; put16(w.sequence, BLOCK_SAMPLES == 400 ? 200 : 400);
  CHECK(!validWire(w, HEADER + 3));
  makeWire(w, Type::Audio, 1, 3, 65535, BLOCK_BYTES);
  w.data[2] = 88; w.data[3] = 0;
  CHECK(validWire(w, sizeof(w)) && get16(w.sequence) == 65535);
  w.data[2] = 89;
  CHECK(!validWire(w, sizeof(w)));
  w.data[2] = 0; w.data[3] = 1;
  CHECK(!validWire(w, sizeof(w)));
  makeWire(w, Type::Accept, 1, 3, 0, 4);
  put32(w.data, 0);
  CHECK(validWire(w, HEADER + 4));
  put32(w.data, 3);
  CHECK(!validWire(w, HEADER + 4));
  makeWire(w, Type::ControlAck, 1, 4, uint8_t(Type::End), 0);
  CHECK(validWire(w, HEADER));
  put16(w.sequence, uint8_t(Type::Audio));
  CHECK(!validWire(w, HEADER));
  makeWire(w, Type(252), 1, 3, 0, 0);
  CHECK(!validWire(w, HEADER));
}

// Check a noisy, held and re-pressed active-low input across millis wrap.
static void buttonTest() {
  Button b;
  CHECK(!b.sample(true, 0xfffffff0u));
  CHECK(!b.sample(false, 0xfffffff4u));
  CHECK(!b.sample(true, 0xfffffffeu));
  CHECK(!b.sample(true, 37));
  CHECK(b.sample(true, 38));
  CHECK(!b.sample(true, 500));
  CHECK(!b.sample(false, 501));
  CHECK(!b.sample(false, 541));
  CHECK(!b.sample(true, 550));
  CHECK(b.sample(true, 590));
}

// Check no peer, six spread out attempts, premature presses, and a missing request ACK.
static void unreachableTest() {
  Unit a(true);
  a.call.press(1000, false, 41);
  CHECK(a.call.state() == State::Idle && a.io.notices.back() == Notice::Unreachable);
  a.call.press(1001, true, 42);
  CHECK(a.call.state() == State::Calling && a.io.copies(Type::Request) == 1);
  a.call.press(1400, true, 0);
  CHECK(a.call.state() == State::Calling);
  for (unsigned attempt = 1; attempt < CONTROL_ATTEMPTS; ++attempt) {
    const uint32_t when = 1001 + attempt * RETRY_MS;
    a.call.advance(when - 1);
    CHECK(a.io.copies(Type::Request) == attempt);
    a.call.advance(when);
    CHECK(a.io.copies(Type::Request) == attempt + 1);
  }
  a.call.advance(1001 + CONTROL_ATTEMPTS * RETRY_MS);
  CHECK(a.call.state() == State::Idle && a.io.notices.back() == Notice::Unreachable);
  CHECK(a.io.copies(Type::Cancel) == 1);
}

// Check both 10-second deadlines, deadline wrap, no-answer patterns and late ACCEPT.
static void noAnswerTest() {
  Unit a(true), b(false);
  const uint32_t t = 0xfffff000u;
  a.call.begin(t);
  b.call.begin(t);
  a.call.press(t, true, 80);
  transfer(a, b, t + 4); transfer(b, a, t + 8);
  CHECK(a.call.state() == State::Calling && b.call.state() == State::Ringing);
  a.call.advance(t + 9000);
  CHECK(a.io.frames.empty());
  a.call.advance(t + RING_MS - 1);
  CHECK(a.call.state() == State::Calling);
  a.call.advance(t + RING_MS);
  CHECK(a.call.state() == State::Idle && a.io.notices.back() == Notice::Declined);
  b.call.advance(t + RING_MS + 4);
  CHECK(b.call.state() == State::Idle && b.io.notices.back() == Notice::Declined);
  a.rx({Type::Accept, 80, 0, 0}, t + RING_MS + 5);
  CHECK(a.call.state() == State::Idle && a.io.copies(Type::ControlAck) == 1);

  Unit c(true);
  c.call.press(1000, true, 81);
  c.rx({Type::RequestAck, 81, 0, 0}, 1010);
  c.rx({Type::Decline, 81, 0, 0}, 9000);
  CHECK(c.call.state() == State::Idle && c.io.notices.back() == Notice::Declined);
}

// Check early cancellation, missed UI, terminal ACK retries, duplicates and replay fencing.
static void cancelTest() {
  Unit a(true), b(false);
  a.call.press(1000, true, 100);
  transfer(a, b, 1005); transfer(b, a, 1010);
  b.rx({Type::Request, 100, 0, 0}, 1190);
  CHECK(b.call.state() == State::Ringing && b.call.changedAt() == 1005);
  b.io.frames.clear();
  a.call.press(1400, true, 0);
  CHECK(a.call.state() == State::Idle && a.io.copies(Type::Cancel) == 1);
  transfer(a, b, 1405);
  CHECK(b.call.state() == State::Idle && b.io.notices.back() == Notice::Missed);
  transfer(b, a, 1410);
  a.call.advance(1520);
  CHECK(a.io.copies(Type::Cancel) == 0);
  b.rx({Type::Request, 100, 0, 0}, 1600);
  b.rx({Type::Request, 99, 0, 0}, 1620);
  CHECK(b.call.state() == State::Idle && b.io.copies(Type::RequestAck) == 2);
  b.rx({Type::Cancel, 101, 0, 0}, 1630);
  b.rx({Type::Request, 101, 0, 0}, 1640);
  CHECK(b.call.state() == State::Idle);
}

// Check accept loss/retry, connect once, press guard, stale AUDIO and three END copies.
static void answerTest() {
  Unit a(true), b(false);
  a.call.press(1000, true, 28);
  transfer(a, b, 1004); transfer(b, a, 1008);
  b.call.press(1403, true, 0);
  CHECK(b.call.state() == State::Ringing);
  b.call.press(1404, true, 0);
  CHECK(b.call.state() == State::InCall && b.io.copies(Type::Accept) == 1);
  b.call.press(1405, true, 0);
  CHECK(b.call.state() == State::InCall);
  b.io.frames.clear();                       // Drop first ACCEPT.
  b.call.advance(1524);
  CHECK(b.io.copies(Type::Accept) == 1);
  transfer(b, a, 1529);
  CHECK(a.call.state() == State::InCall && a.call.id() == b.call.id());
  transfer(a, b, 1534);
  b.call.advance(1644);
  CHECK(b.io.copies(Type::Accept) == 0);
  a.rx({Type::Accept, 28, 0, 0}, 1650);
  a.rx({Type::End, 27, 0, 0}, 1660);
  a.rx({Type::Audio, 27, 2, 0}, 1670);
  CHECK(a.io.notices.size() == 2 && a.call.state() == State::InCall);
  a.io.frames.clear();
  a.call.press(1929, true, 0);
  CHECK(a.call.state() == State::Idle && a.io.notices.back() == Notice::Ended);
  transfer(a, b, 1932);
  CHECK(b.call.state() == State::Idle && b.io.notices.back() == Notice::Ended);
  const size_t notices = b.io.notices.size();
  transfer(b, a, 1935);
  for (unsigned n = 1; n < END_ATTEMPTS; ++n) a.call.advance(1929 + RETRY_MS * n);
  CHECK(a.io.copies(Type::End) == END_ATTEMPTS - 1);
  transfer(a, b, 2175);
  CHECK(b.io.notices.size() == notices && b.io.copies(Type::ControlAck) == END_ATTEMPTS - 1);
  a.call.advance(1929 + RETRY_MS * END_ATTEMPTS);
  CHECK(a.io.copies(Type::End) == 0);
}

// Check both directions of one-way control loss during simultaneous outgoing calls.
static void glareTest() {
  for (const bool dropLower : {false, true}) {
    Unit a(true), b(false);
    a.call.press(1000, true, 100);
    b.call.press(1001, true, 200);
    if (dropLower) a.io.frames.clear();
    else b.io.frames.clear();
    transfer(a, b, 1004); transfer(b, a, 1008); transfer(a, b, 1012); transfer(b, a, 1016);
    CHECK(a.call.state() == State::InCall && b.call.state() == State::InCall);
    CHECK(a.call.id() == 100 && b.call.id() == 100);
    a.rx({Type::Request, 200, 0, 0}, 1100);
    b.rx({Type::Request, 100, 0, 0}, 1100);
    CHECK(a.io.copies(Type::RequestAck) == 1 && b.io.copies(Type::RequestAck) == 1);
    CHECK(a.io.notices.size() == 2 && b.io.notices.size() == 2);
  }
  Unit a(true), b(false);
  a.call.press(1000, true, 1234);
  b.call.press(1000, true, 1234);
  transfer(a, b, 1004); transfer(b, a, 1008); transfer(a, b, 1012);
  CHECK(a.call.state() == State::InCall && b.call.state() == State::InCall);
  CHECK(a.call.id() == 1234 && b.call.id() == 1234);
}

// Check keepalive, exact link expiry, stale-call filtering, and peer boot reset.
static void timeoutTest() {
  Unit a(true);
  a.call.press(1000, true, 10);
  a.rx({Type::Accept, 10, 0, 0}, 1010);
  a.call.advance(1510);
  CHECK(a.io.copies(Type::Ping) == 1);
  a.rx({Type::Ping, 10, 0, 0}, 1700);
  a.rx({Type::Audio, 11, 1, 0}, 3000);
  a.call.advance(3699);
  CHECK(a.call.state() == State::InCall);
  a.call.advance(3700);
  CHECK(a.call.state() == State::Idle && a.io.notices.back() == Notice::Lost);
  a.rx({Type::Request, 10, 0, 0}, 4000);
  CHECK(a.call.state() == State::Idle);
  a.call.peerBoot(true);
  a.rx({Type::Request, 10, 0, 0}, 4300);
  CHECK(a.call.state() == State::Ringing);
}

// A late media packet cannot revive an expired call, even when handled before the timer tick.
static void expiredCallPacketTest() {
  Unit a(true);
  a.call.press(1000, true, 10);
  a.rx({Type::Accept, 10, 0, 0}, 1010);
  a.rx({Type::Audio, 10, 1, 0}, 1010 + LINK_MS);
  CHECK(a.call.state() == State::Idle && a.io.notices.back() == Notice::Lost);
}

// The caller pressing cancel may still know only the losing simultaneous-call ID.
static void glareCancelTest() {
  Unit a(true), b(false);
  a.call.press(1000, true, 100);
  b.call.press(1000, true, 200);
  a.io.frames.clear();
  transfer(b, a, 1010);
  CHECK(a.call.state() == State::InCall && a.call.id() == 100);
  CHECK(b.call.state() == State::Calling);
  b.call.press(1400, true, 0);
  transfer(b, a, 1410);
  CHECK(a.call.state() == State::Idle && b.call.state() == State::Idle);
  CHECK(a.io.notices.back() == Notice::Ended);
}

using Block = std::array<uint8_t, BLOCK_BYTES>;

// Fill the tagged buffer, reorder across wrap, conceal, re-prefill and correct over-depth.
static void jitterTest() {
  Jitter jb;
  Block frame{}, out{};
  bool drift;
  frame[0] = 12;
  CHECK(jb.insert(65535, frame.data()) == Insert::Stored);
  CHECK(jb.insert(65535, frame.data()) == Insert::Duplicate);
  CHECK(jb.next(out.data(), drift) == Playout::Waiting);
  frame[0] = 11;
  CHECK(jb.insert(65534, frame.data()) == Insert::Stored);
  for (unsigned i = 0; i < JB_TARGET_BLOCKS - 2; ++i)
    CHECK(jb.insert(uint16_t(i), frame.data()) == Insert::Stored);
  CHECK(jb.next(out.data(), drift) == Playout::Frame && out[0] == 11 && !drift);
  CHECK(jb.next(out.data(), drift) == Playout::Frame && out[0] == 12);
  CHECK(jb.insert(65534, frame.data()) == Insert::Late);
  for (unsigned i = 0; i < JB_TARGET_BLOCKS - 2; ++i)
    CHECK(jb.next(out.data(), drift) == Playout::Frame);
  for (unsigned i = 0; i < 3; ++i) CHECK(jb.next(out.data(), drift) == Playout::Conceal);
  CHECK(jb.next(out.data(), drift) == Playout::Rebuffer);
  CHECK(jb.next(out.data(), drift) == Playout::Waiting);
  for (unsigned i = 0; i < JB_TARGET_BLOCKS + 3; ++i) {
    frame[0] = uint8_t(i);
    CHECK(jb.insert(uint16_t(100 + i), frame.data()) == Insert::Stored);
  }
  CHECK(jb.next(out.data(), drift) == Playout::Frame && out[0] == 1 && drift);
  CHECK(jb.depth() == JB_TARGET_BLOCKS + 1);
  CHECK(jb.insert(300, frame.data()) == Insert::TooFar);
  jb.reset();
  CHECK(jb.depth() == 0 && jb.next(out.data(), drift) == Playout::Waiting);
  for (unsigned i = 0; i < JB_TARGET_BLOCKS; ++i) CHECK(jb.insert(uint16_t(i), frame.data()) == Insert::Stored);
  for (unsigned i = 0; i < JB_TARGET_BLOCKS; ++i) CHECK(jb.next(out.data(), drift) == Playout::Frame);
  for (unsigned i = 0; i < JB_TARGET_BLOCKS + 3; ++i) {
    frame[0] = uint8_t(i);
    CHECK(jb.insert(uint16_t(JB_TARGET_BLOCKS + 1 + i), frame.data()) == Insert::Stored);
  }
  CHECK(jb.next(out.data(), drift) == Playout::Frame && out[0] == 1 && drift);
}

// Drive virtual sender and DAC clocks for hours, including 16-bit wrap and seeded loss.
static void jitterSoak(int ppm, unsigned loss) {
  Jitter jb;
  Block frame{}, out{};
  unsigned sent = 0, delivered = 0, played = 0, plc = 0, rebuffer = 0, dropped = 0, peak = 0;
  uint32_t rng = 991421u;
  int64_t tx = 0, dac = 0;
  const int64_t interval = BLOCK_MS * 1000LL;
  const int64_t txInterval = interval * (1000000 - ppm) / 1000000;
  const int64_t stop = 2 * 3600 * 1000000LL;
  while (dac < stop) {
    for (; tx <= dac; tx += txInterval) {
      rng = rng * 1664525u + 1013904223u;
      if ((rng >> 16) % 100 >= loss) {
        if (jb.insert(uint16_t(sent), frame.data()) == Insert::Stored) ++delivered;
      }
      ++sent;
    }
    peak = std::max(peak, jb.depth());
    bool drift;
    switch (jb.next(out.data(), drift)) {
      case Playout::Frame: ++played; break;
      case Playout::Conceal: ++plc; break;
      case Playout::Rebuffer: ++rebuffer; break;
      case Playout::Waiting: break;
    }
    if (drift) ++dropped;
    dac += interval;
  }
  std::printf("  2 h jitter: %d ppm, %u%% loss, sent=%u played=%u PLC=%u drift=%u rebuffer=%u peak=%u\n",
              ppm, loss, sent, played, plc, dropped, rebuffer, peak);
  CHECK(peak <= JB_TARGET_BLOCKS + 4 && sent > 65536);
  CHECK(played > sent * (loss ? 70 : 99) / 100);
  CHECK(delivered >= played);
  if (loss) CHECK(plc > sent * 12 / 100 && rebuffer < sent / 50);
  else CHECK(rebuffer == 0 && plc < 30);
  if (!loss && ppm > 0) CHECK(dropped > 0);
}

// Check FIR response, independent ADPCM blocks, limiter symmetry and the speech switch.
static void dspTest() {
  std::array<float, FIR_TAPS> taps{};
  designFir(taps.data());
  float sum = 0;
  for (unsigned i = 0; i < FIR_TAPS; ++i) {
    sum += taps[i];
    CHECK(fabsf(taps[i] - taps[FIR_TAPS - 1 - i]) < 0.00001f);
  }
  CHECK(fabsf(sum - 1) < 0.00001f);
  for (const float hz : {3300.0f, 3840.0f}) {
    float re = 0, im = 0;
    for (unsigned i = 0; i < FIR_TAPS; ++i) {
      re += taps[i] * cosf(2 * PI_F * hz * i / FS_IN);
      im += taps[i] * sinf(2 * PI_F * hz * i / FS_IN);
    }
    const float db = 20 * log10f(sqrtf(re * re + im * im));
    CHECK(hz == 3300.0f ? (db < -5.9f && db > -6.2f) : db < -40.0f);
    std::printf("  FIR at %.0f Hz: %.2f dB\n", double(hz), double(db));
  }
  Ima state;
  Block wire{};
  std::array<int16_t, BLOCK_SAMPLES> pcm{}, decoded{};
  for (unsigned i = 0; i < BLOCK_SAMPLES; ++i) pcm[i] = pcm16(7000 * sinf(2 * PI_F * i / 17.0f));
  encode(pcm.data(), wire.data(), state);      // Receiver can lose this block.
  const int expected = state.predictor;
  const int index = state.index;
  encode(pcm.data(), wire.data(), state);
  CHECK(get16(wire.data()) == uint16_t(expected) && wire[2] == index && wire[3] == 0);
  decode(wire.data(), decoded.data());
  CHECK(decoded.back() == state.predictor);
  unsigned error = 0;
  for (unsigned i = 0; i < BLOCK_SAMPLES; ++i) error += unsigned(std::abs(int(pcm[i]) - decoded[i]));
  CHECK(error / BLOCK_SAMPLES < 800);
  for (int i = 0; i <= 1000000; i += 17) {
    const unsigned positive = dacCode(float(i)), negative = dacCode(-float(i));
    CHECK(positive <= DAC_MID + DAC_LIMIT && negative >= DAC_MID - DAC_LIMIT);
    CHECK(positive + negative == 2 * DAC_MID);
  }
  Echo echo;
  for (unsigned i = 0; i < FS_IN / 2; ++i) echo.update(600, 0, true);
  CHECK(echo.mode == Speech::NearOnly && echo.txGain > 0.98f);
  for (unsigned i = 0; i < FS_IN * 2; ++i) echo.update(260, 1300, true);
  CHECK(echo.mode == Speech::FarOnly && echo.txGain < 0.067f && echo.hang);
  for (unsigned i = 0; i < FS_IN / 10; ++i) echo.update(2000, 1300, true);
  CHECK(echo.mode == Speech::DoubleTalk && echo.txGain > 0.35f && echo.rxTarget == ECHO_DOUBLE_GAIN);
  for (unsigned i = 0; i < FS_IN / 10; ++i) echo.update(0, 0, true);
  CHECK(echo.hang);
  for (unsigned i = 0; i < FS_IN / 3; ++i) echo.update(0, 1300, false);
  CHECK(echo.mode == Speech::Idle && echo.txGain > 0.98f && !echo.hang);
  if (AEC_NLMS_ENABLE) {
    Nlms nlms;
    float average = 0;
    for (unsigned i = 0; i < FS_OUT; ++i) {
      const float ref = sinf(0.41f * i);
      const float residual = nlms.process(ref * 50.0f, ref, true);
      if (i >= FS_OUT - 100) average += fabsf(residual) / 100;
    }
    CHECK(average < 1);
  }
}

// Run all host checks and report their supported audio configuration.
int main() {
  std::printf("CallMode host tests, %u ms blocks%s\n", BLOCK_MS, AEC_NLMS_ENABLE ? ", NLMS enabled" : "");
  wireTest();
  buttonTest();
  unreachableTest();
  noAnswerTest();
  cancelTest();
  answerTest();
  glareTest();
  glareCancelTest();
  timeoutTest();
  expiredCallPacketTest();
  jitterTest();
  jitterSoak(40, 0);
  jitterSoak(-40, 0);
  jitterSoak(40, 20);
  dspTest();
  std::puts("PASS: wire, buttons, call/retries, jitter, DSP and DAC limits");
}
