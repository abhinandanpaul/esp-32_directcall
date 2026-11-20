#pragma once
#include "Settings.h"
#include <stddef.h>
#include <string.h>

namespace wt {

enum class Type : uint8_t {
  Hello = 1, Request, RequestAck, Accept, Decline, Cancel, End, Audio, Ping, ControlAck
};
enum class State : uint8_t { Idle, Calling, Ringing, InCall };
enum class Notice : uint8_t { None, Ring, Connect, Declined, Missed, Unreachable, Ended, Lost };

// Explicit little-endian fields make both the layout and unaligned access portable.
struct __attribute__((packed)) Wire {
  uint8_t type, version, pair, length;
  uint8_t call[4], boot[4], sequence[2];
  uint8_t data[BLOCK_BYTES];
};
constexpr uint8_t VERSION = 1;
constexpr size_t HEADER = offsetof(Wire, data);
static_assert(HEADER == 14 && sizeof(Wire) == HEADER + BLOCK_BYTES && sizeof(Wire) <= 250, "ESP-NOW v1 frame");

// Portable helper. Read an unsigned little-endian 32-bit field.
inline uint32_t get32(const uint8_t* p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
// Portable helper. Read the sequence or acknowledged opcode.
inline uint16_t get16(const uint8_t* p) { return uint16_t(uint16_t(p[0]) | (uint16_t(p[1]) << 8)); }
// Portable helper. Store an unsigned little-endian 32-bit field.
inline void put32(uint8_t* p, uint32_t v) {
  for (unsigned i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i));
}
// Portable helper. Store an unsigned little-endian 16-bit field.
inline void put16(uint8_t* p, uint16_t v) { p[0] = uint8_t(v); p[1] = uint8_t(v >> 8); }
// Portable helper. Compare unsigned clocks across wrap.
inline bool elapsed(uint32_t now, uint32_t start, uint32_t ms) { return now - start >= ms; }
// Portable helper. Use the half-range rule for sequential remote request IDs.
inline bool newer(uint32_t a, uint32_t b) { return a != b && uint32_t(a - b) < 0x80000000u; }
// Portable helper. Use the half-range rule for audio sequences.
inline bool behind(uint16_t a, uint16_t b) { return uint16_t(a - b) >= 0x8000u; }
// Portable helper. A terminal frame can close a negotiated or established call.
inline bool terminal(Type t) { return t == Type::Decline || t == Type::Cancel || t == Type::End; }

// Sender/supervisor helper. Initialize the shared wire header.
inline void makeWire(Wire& w, Type t, uint32_t boot, uint32_t id, uint16_t seq, uint8_t size) {
  w.type = uint8_t(t);
  w.version = VERSION;
  w.pair = PAIR_ID;
  w.length = size;
  put32(w.call, id);
  put32(w.boot, boot);
  put16(w.sequence, seq);
}

// Wi-Fi callback/host helper. Validate before a packet can enter the receive queues.
inline bool validWire(const Wire& w, size_t n) {
  if (n < HEADER || n > sizeof(Wire) || n != HEADER + w.length ||
      w.version != VERSION || w.pair != PAIR_ID || get32(w.boot) == 0) return false;
  const auto t = Type(w.type);
  const uint16_t seq = get16(w.sequence);
  const uint32_t id = get32(w.call);
  if (t == Type::Hello) {
    // Block size fingerprint prevents pairing firmware compiled with a different codec geometry.
    return id == 0 && seq == BLOCK_SAMPLES && w.length == 3 &&
           w.data[0] == 'W' && w.data[1] == 'T' && w.data[2] == PAIR_ID;
  }
  if (!id) return false;
  switch (t) {
    case Type::Audio: return w.length == BLOCK_BYTES && w.data[2] <= 88 && w.data[3] == 0;
    case Type::Accept: return seq == 0 && w.length == 4 && get32(w.data) != id;
    case Type::ControlAck:
      return w.length == 0 && (seq == uint8_t(Type::Accept) || seq == uint8_t(Type::Decline) ||
             seq == uint8_t(Type::Cancel) || seq == uint8_t(Type::End));
    case Type::Request: case Type::RequestAck: case Type::Decline:
    case Type::Cancel: case Type::End: case Type::Ping:
      return w.length == 0 && seq == 0;
    default: return false;
  }
}

struct Button {
  bool raw = false, stable = false;
  uint32_t changed = 0;

  // Supervisor. Emit one press after the input has remained low for 40 ms.
  bool sample(bool down, uint32_t now) {
    if (down != raw) { raw = down; changed = now; }
    if (stable == raw || !elapsed(now, changed, DEBOUNCE_MS)) return false;
    stable = raw;
    return stable;
  }
};

struct Retry {
  Type type = Type::Hello;
  uint32_t id = 0, alternate = 0, sentAt = 0;
  uint8_t attempts = 0, limit = 0;

  // Supervisor. Send the initial copy, then one per retry interval.
  template<class Sink> void send(Sink& io, uint32_t now) {
    io.send(type, id, 0, alternate);
    sentAt = now;
    ++attempts;
  }
  // Supervisor. Start a new bounded transaction.
  template<class Sink> void start(Sink& io, Type t, uint32_t call, uint32_t alt, uint8_t count, uint32_t now) {
    type = t; id = call; alternate = alt; attempts = 0; limit = count;
    send(io, now);
  }
  // Supervisor. Return true on exhaustion and leave the preceding reply window open for a full period.
  template<class Sink> bool tick(Sink& io, uint32_t now) {
    if (!id || !elapsed(now, sentAt, RETRY_MS)) return false;
    if (attempts < limit) { send(io, now); return false; }
    id = 0;
    return true;
  }
};

template<class Sink> class Call {
  Sink& io_;
  State state_ = State::Idle;
  uint32_t id_ = 0, changed_ = uint32_t(0) - PRESS_GUARD_MS, lastLive_ = 0, lastPing_ = 0;
  uint32_t glareId_ = 0, newestRequest_ = 0;
  bool localLower_ = false;
  Retry opening_{};
  Retry closing_[4]{};
  uint32_t retired_[16]{};
  unsigned closePos_ = 0, retirePos_ = 0;

  // Supervisor. Keep a small recent-ID fence for cancelled, declined and superseded calls.
  void retire(uint32_t id) { if (id && !retired(id)) retired_[retirePos_++ % 16] = id; }
  // Supervisor. Detect previously closed call IDs.
  bool retired(uint32_t id) const {
    for (uint32_t entry : retired_) if (entry == id) return true;
    return false;
  }
  // Supervisor. Change state before publishing audio/signalling ownership to the runtime.
  void transition(State state, uint32_t id, Notice notice, uint32_t now) {
    state_ = state; id_ = id; changed_ = now;
    io_.changed(state, id, notice);
  }
  // Supervisor. Start a session and optionally send an acknowledged ACCEPT.
  void connect(uint32_t id, uint32_t alternate, bool transmit, uint32_t now) {
    if (id_ != id) retire(id_);
    opening_ = {};
    glareId_ = alternate;
    lastLive_ = lastPing_ = now;
    transition(State::InCall, id, Notice::Connect, now);
    if (transmit) opening_.start(io_, Type::Accept, id, alternate, CONTROL_ATTEMPTS, now);
  }
  // Supervisor. End local audio immediately and optionally retry a closing frame in the background.
  void close(Notice notice, uint32_t now, Type reason = Type::Hello) {
    const uint32_t previous = id_;
    retire(previous);
    retire(glareId_);
    glareId_ = 0;
    opening_ = {};
    transition(State::Idle, 0, notice, now);
    if (terminal(reason)) {
      closing_[closePos_++ % 4].start(io_, reason, previous, 0,
        reason == Type::End ? END_ATTEMPTS : CONTROL_ATTEMPTS, now);
    }
  }
  // Supervisor. The lower STA MAC owns the canonical ID in a simultaneous call.
  void requestReceived(uint32_t id, uint32_t now) {
    if (state_ == State::Calling && id == id_) {
      io_.send(Type::RequestAck, id, 0, 0);
      connect(id, 0, true, now);
      return;
    }
    if (id == id_ || (glareId_ && id == glareId_) || retired(id) ||
        (newestRequest_ && !newer(id, newestRequest_))) {
      io_.send(Type::RequestAck, id, 0, 0);
      return;
    }
    if (state_ != State::Idle && state_ != State::Calling) return;
    newestRequest_ = id;
    io_.send(Type::RequestAck, id, 0, 0);
    if (state_ == State::Idle) {
      transition(State::Ringing, id, Notice::Ring, now);
    } else {
      const uint32_t local = id_;
      connect(localLower_ ? local : id, localLower_ ? id : local, true, now);
    }
  }

 public:
  // Supervisor/host. Store the runtime's frame and state effect sink.
  explicit Call(Sink& io) : io_(io) {}
  // Supervisor. Read state from its sole owning context.
  State state() const { return state_; }
  // Supervisor. Read the candidate or active call ID.
  uint32_t id() const { return id_; }
  // Supervisor. Timestamp shared by the timing and LED logic.
  uint32_t changedAt() const { return changed_; }
  // Supervisor. Seed the wrap-safe press guard after boot.
  void begin(uint32_t now) { changed_ = now - PRESS_GUARD_MS; }

  // Supervisor. Reset receive replay bookkeeping when a compatible peer boots.
  void peerBoot(bool localLower) {
    localLower_ = localLower;
    newestRequest_ = 0;
    memset(retired_, 0, sizeof(retired_));
    for (auto& retry : closing_) retry = {};
  }

  // Supervisor. Route one physical or simulated press.
  void press(uint32_t now, bool paired, uint32_t candidate) {
    if (!elapsed(now, changed_, PRESS_GUARD_MS)) return;
    switch (state_) {
      case State::Idle:
        if (!paired) { io_.changed(state_, 0, Notice::Unreachable); return; }
        if (!candidate || retired(candidate)) return;
        transition(State::Calling, candidate, Notice::None, now);
        opening_.start(io_, Type::Request, candidate, 0, CONTROL_ATTEMPTS, now);
        break;
      case State::Calling: close(Notice::None, now, Type::Cancel); break;
      case State::Ringing:
        if (elapsed(now, changed_, RING_MS)) close(Notice::Declined, now, Type::Decline);
        else connect(id_, 0, true, now);
        break;
      case State::InCall: close(Notice::Ended, now, Type::End); break;
    }
  }

  // Supervisor. Process a prevalidated frame from the current peer and boot.
  void receive(Type t, uint32_t id, uint16_t seq, uint32_t alternate, uint32_t now) {
    // Apply deadlines before a late press or late packet can resurrect a session.
    if (((state_ == State::Calling || state_ == State::Ringing) && elapsed(now, changed_, RING_MS)) ||
        (state_ == State::InCall && elapsed(now, lastLive_, LINK_MS))) advance(now);
    if (id == id_ && state_ == State::InCall) lastLive_ = now;
    switch (t) {
      case Type::Request: requestReceived(id, now); break;
      case Type::RequestAck:
        if (state_ == State::Calling && id == id_ && opening_.type == Type::Request) opening_ = {};
        break;
      case Type::Accept:
        if (state_ == State::Calling && !retired(id) && (id == id_ || (!localLower_ && alternate == id_))) {
          connect(id, alternate, false, now);
        }
        // An ACK terminates retries but never reopens a retired call.
        if ((state_ == State::InCall && id == id_) || retired(id))
          io_.send(Type::ControlAck, id, uint8_t(t), 0);
        break;
      case Type::ControlAck:
        if (id == opening_.id && seq == uint8_t(opening_.type)) opening_ = {};
        for (auto& retry : closing_) {
          if (id == retry.id && seq == uint8_t(retry.type) && retry.type != Type::End) retry = {};
        }
        break;
      case Type::Cancel: case Type::Decline: case Type::End:
        io_.send(Type::ControlAck, id, uint8_t(t), 0);
        // The higher-MAC unit can cancel its own outgoing ID before learning that
        // the lower-MAC unit already accepted their simultaneous requests.
        if ((id == id_ && state_ != State::Idle) ||
            (t == Type::Cancel && state_ == State::InCall && localLower_ && id == glareId_)) {
          if (state_ == State::Calling) close(Notice::Declined, now);
          else if (state_ == State::Ringing) close(Notice::Missed, now);
          else close(Notice::Ended, now);
        } else retire(id);
        break;
      case Type::Hello: case Type::Audio: case Type::Ping: break;
    }
  }

  // Supervisor. Advance retry, ring, and link timers using the local monotonic clock.
  void advance(uint32_t now) {
    if (state_ == State::Calling && elapsed(now, changed_, RING_MS)) {
      close(Notice::Declined, now, Type::Cancel);
    } else if (state_ == State::Ringing && elapsed(now, changed_, RING_MS)) {
      close(Notice::Declined, now, Type::Decline);
    } else if (state_ == State::InCall && elapsed(now, lastLive_, LINK_MS)) {
      close(Notice::Lost, now);
    }
    if (opening_.tick(io_, now) && state_ == State::Calling) close(Notice::Unreachable, now, Type::Cancel);
    for (auto& retry : closing_) retry.tick(io_, now);
    if (state_ == State::InCall && elapsed(now, lastPing_, PING_MS)) {
      io_.send(Type::Ping, id_, 0, 0);
      lastPing_ = now;
    }
  }
};

enum class Insert : uint8_t { Stored, Duplicate, Late, TooFar };
enum class Playout : uint8_t { Waiting, Frame, Conceal, Rebuffer };

class Jitter {
  struct Slot { uint16_t seq; bool valid; uint8_t payload[BLOCK_BYTES]; };
  Slot slots_[JB_SLOTS]{};
  unsigned depth_ = 0, misses_ = 0;
  uint16_t cursor_ = 0, latest_ = 0;
  bool anchored_ = false, started_ = false, played_ = false, held_ = false;

  // Playout task. Invalidate a slot only if its wrapped sequence tag matches.
  bool remove(uint16_t seq, uint8_t* p) {
    auto& slot = slots_[seq & (JB_SLOTS - 1)];
    if (!slot.valid || slot.seq != seq) return false;
    if (p) memcpy(p, slot.payload, BLOCK_BYTES);
    slot.valid = false;
    --depth_;
    return true;
  }
  // Playout task. Clear buffered data without changing the existing sequence anchor.
  void clear() { for (auto& slot : slots_) slot.valid = false; depth_ = 0; }

 public:
  // Playout task. Discard the old call, including clock and PLC history.
  void reset() {
    clear();
    misses_ = 0;
    anchored_ = started_ = played_ = held_ = false;
  }
  // Playout task. Return the number of actual buffered blocks.
  unsigned depth() const { return depth_; }
  // Playout task. Insert a validated block and allow short reordering during the first prefill.
  Insert insert(uint16_t seq, const uint8_t* p) {
    if (!anchored_) { anchored_ = true; cursor_ = latest_ = seq; }
    if (behind(seq, cursor_)) {
      if (played_ || uint16_t(latest_ - seq) >= JB_SLOTS) return Insert::Late;
      cursor_ = seq;
    }
    if (uint16_t(seq - cursor_) >= JB_SLOTS) {
      if (started_) return Insert::TooFar;
      clear();
      cursor_ = latest_ = seq;
    }
    auto& slot = slots_[seq & (JB_SLOTS - 1)];
    if (slot.valid) return slot.seq == seq ? Insert::Duplicate : Insert::TooFar;
    if (!behind(seq, latest_)) latest_ = seq;
    slot.valid = true;
    slot.seq = seq;
    memcpy(slot.payload, p, BLOCK_BYTES);
    ++depth_;
    return Insert::Stored;
  }
  // Playout task. Decide the next DAC-clocked frame and report deliberate drift drops.
  Playout next(uint8_t* out, bool& dropped) {
    dropped = false;
    if (!started_) {
      if (depth_ < JB_TARGET_BLOCKS) return Playout::Waiting;
      started_ = true;
      misses_ = 0;
    }
    if (depth_ > JB_TARGET_BLOCKS + 2) {
      // With enough newer audio in hand, walk past any holes to discard a real block.
      for (unsigned i = 0; i < JB_SLOTS; ++i) {
        const uint16_t seq = cursor_++;
        if (remove(seq, nullptr)) { dropped = true; break; }
      }
    }
    played_ = true;
    if (remove(cursor_, out)) {
      ++cursor_;
      misses_ = 0;
      held_ = false;
      return Playout::Frame;
    }
    if (depth_ == 0 && !held_) {
      held_ = true;                       // One extra interval for a clock that is slightly slow.
    } else {
      ++cursor_;
    }
    if (++misses_ <= 3) return Playout::Conceal;
    started_ = false;
    held_ = false;
    if (depth_ != 0 && behind(latest_, cursor_)) clear();
    return Playout::Rebuffer;
  }
};

}  // namespace wt
