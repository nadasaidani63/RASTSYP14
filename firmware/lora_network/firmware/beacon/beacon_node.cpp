// beacon_node.cpp - see beacon_node.h. Plain C++ (no Arduino calls).
#include "beacon_node.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "beacon_rules.h"
#include "frame_text.h"

// "Has time nowMs reached atMs?" Safe when millis() wraps around (after ~49 days).
static bool timeReached(unsigned long nowMs, unsigned long atMs) { return (long)(nowMs - atMs) >= 0; }

BeaconNode::BeaconNode(Radio& radio, Storage& storage, uint32_t randomSeed)
    : radio_(radio), storage_(storage), random_(randomSeed ? randomSeed : 1) {}

// Small pseudo-random generator (xorshift32): each beacon has its own, seeded differently.
uint32_t BeaconNode::randomBelow(uint32_t limit) {
  random_ ^= random_ << 13;
  random_ ^= random_ >> 17;
  random_ ^= random_ << 5;
  return limit ? random_ % limit : 0;
}

void BeaconNode::log(const char* format, ...) {
  if (!logFn_) return;
  char line[300];
  va_list args;
  va_start(args, format);
  vsnprintf(line, sizeof(line), format, args);
  va_end(args);
  logFn_(line, logContext_);
}

void BeaconNode::begin(unsigned long nowMs) {
  dedupe_.clear();
  relays_.clear();
  hasMemory_ = false;
  uint8_t stored[FRAME_SIZE];
  BeaconFrame frame;
  if (storage_.load(stored)) {
    if (decodeFrame(stored, FRAME_SIZE, frame) == FRAME_OK) {   // never trust flash blindly
      memory_ = frame;
      memcpy(memoryBytes_, stored, FRAME_SIZE);
      hasMemory_ = true;
      // After a reset, wait a random part of a period so beacons do not all talk together.
      nextAdvertMs_ = nowMs + randomBelow(BEACON_ADVERT_PERIOD_MS);
      char text[240];
      describeFrame(memory_, text, sizeof(text));
      log("memory loaded from flash: %s", text);
      return;
    }
    log("flash content is damaged: erased, beacon is blank");
    storage_.erase();
  }
  log("blank beacon: waiting for a WRITE");
}

void BeaconNode::erase() {
  hasMemory_ = false;
  storage_.erase();
  relays_.clear();
  dedupe_.clear();
  log("memory erased: beacon is blank");
}

// ---------------------------------------------------------------- receiving
void BeaconNode::onPacket(const uint8_t* data, size_t length, const RxInfo& info, unsigned long nowMs) {
  uint8_t type = 0;
  BeaconFrame frame;
  const uint8_t* frameBytes = nullptr;
  FrameStatus frameStatus;
  MessageStatus status = parseMessage(data, length, type, frame, frameBytes, frameStatus);
  if (status != MSG_OK) {
    counters.invalid++;
    log("ignored %u-byte packet (RSSI %d): %s%s%s", (unsigned)length, info.rssi,
        messageStatusName(status), status == MSG_BAD_FRAME ? " " : "",
        status == MSG_BAD_FRAME ? frameStatusName(frameStatus) : "");
    return;
  }

  if (!hasMemory_) {   // ---- BLANK: only a WRITE can give us a memory
    if (type == MSG_WRITE && frame.beacon_id != 0) {
      adopt(frameBytes, frame, nowMs);
    } else {
      counters.ignored++;
      log("blank: ignored %s from B%03u (only a WRITE can configure me)", messageTypeName(type),
          (unsigned)frame.beacon_id);
    }
    return;
  }

  if (frame.beacon_id == memory_.beacon_id) {
    handleOwn(type, frame, frameBytes, nowMs);
  } else {
    handleOther(type, frame, data, nowMs);
  }
}

void BeaconNode::adopt(const uint8_t* frameBytes, const BeaconFrame& frame, unsigned long nowMs) {
  memory_ = frame;
  memcpy(memoryBytes_, frameBytes, FRAME_SIZE);   // keep the Writer's exact bytes
  hasMemory_ = true;
  storage_.save(memoryBytes_);
  counters.written++;
  char text[240];
  describeFrame(memory_, text, sizeof(text));
  log("WRITE accepted: I am %s", text);
  advertiseSoon(nowMs);   // the Writer waits for this advertisement to confirm the drop
}

void BeaconNode::handleOwn(uint8_t type, const BeaconFrame& frame, const uint8_t* frameBytes,
                           unsigned long nowMs) {
  if (type == MSG_ADVERT) {           // our own frame, relayed back by a neighbour
    counters.ignored++;
    return;
  }

  if (type == MSG_WRITE) {
    if (memcmp(frameBytes, memoryBytes_, FRAME_SIZE) == 0) {
      counters.confirmations++;       // the Writer did not hear our confirmation: say it again
      log("same WRITE again: re-advertising as confirmation");
      advertiseSoon(nowMs);
    } else if (sequenceIsNewer(frame.sequence, memory_.sequence)) {
      memory_ = frame;                // the Writer rewrites us (e.g. a navigation beacon
      memcpy(memoryBytes_, frameBytes, FRAME_SIZE);   // becomes an event beacon)
      storage_.save(memoryBytes_);
      counters.rewritten++;
      char text[240];
      describeFrame(memory_, text, sizeof(text));
      log("WRITE with newer sequence: memory replaced: %s", text);
      advertiseSoon(nowMs);
    } else {
      counters.refused++;
      log("WRITE refused: sequence %u is not newer than mine (%u)", (unsigned)frame.sequence,
          (unsigned)memory_.sequence);
    }
    return;
  }

  // type == MSG_RESOLVE
  BeaconFrame updated;
  ResolveResult result = applyResolve(memory_, frame, updated);
  if (result == RESOLVE_DONE) {
    if (replaceMemory(updated, nowMs)) {
      counters.resolved++;
      log("RESOLVE accepted: event marked RESOLVED (seq %u)", (unsigned)memory_.sequence);
    }
  } else if (result == RESOLVE_SUSPECT_DONE) {
    if (replaceMemory(updated, nowMs)) {
      counters.suspected++;
      log("SUSPECT accepted: confidence set to 0 (seq %u)", (unsigned)memory_.sequence);
    }
  } else if (result == RESOLVE_ALREADY_DONE || result == RESOLVE_ALREADY_SUSPECT) {
    counters.confirmations++;         // the robot did not hear us yet: confirm again
    log("write-back again: %s, re-advertising as confirmation", resolveResultName(result));
    advertiseSoon(nowMs);
  } else {
    counters.refused++;
    log("RESOLVE %s", resolveResultName(result));
  }
}

void BeaconNode::handleOther(uint8_t type, const BeaconFrame& frame, const uint8_t* message,
                             unsigned long nowMs) {
  // 1. A newcomer that names us as its "previous" beacon: record it as our "next".
  if ((type == MSG_ADVERT || type == MSG_WRITE) && frame.previous_id == memory_.beacon_id &&
      frame.beacon_id != 0) {
    BeaconFrame updated;
    if (linkNext(memory_, frame, updated) && replaceMemory(updated, nowMs)) {
      counters.linked++;
      log("next beacon is now B%03u (seq %u)", (unsigned)memory_.next_id, (unsigned)memory_.sequence);
    }
  }

  // 2. Only ADVERTs are relayed: WRITE and RESOLVE are one-hop messages.
  if (type != MSG_ADVERT) {
    counters.ignored++;
    return;
  }
  if (dedupe_.seen(frame.beacon_id, frame.sequence, nowMs)) {
    counters.duplicates++;
    return;
  }
  dedupe_.remember(frame.beacon_id, frame.sequence, nowMs);
  unsigned long delay = RELAY_MIN_DELAY_MS + randomBelow(RELAY_MAX_DELAY_MS - RELAY_MIN_DELAY_MS + 1);
  if (relays_.schedule(message, MESSAGE_SIZE, nowMs + delay)) {
    log("will relay B%03u seq %u in %lu ms", (unsigned)frame.beacon_id, (unsigned)frame.sequence, delay);
  } else {
    counters.relayDropped++;
    log("relay queue full: B%03u seq %u not relayed", (unsigned)frame.beacon_id, (unsigned)frame.sequence);
  }
}

// Our own update (RESOLVE or "next" link): new frame -> new CRC -> flash -> advertise soon.
bool BeaconNode::replaceMemory(const BeaconFrame& updated, unsigned long nowMs) {
  uint8_t bytes[FRAME_SIZE];
  if (encodeFrame(updated, bytes) != FRAME_OK) {
    log("update refused: the new frame could not be encoded");
    return false;
  }
  memory_ = updated;
  memcpy(memoryBytes_, bytes, FRAME_SIZE);
  storage_.save(memoryBytes_);
  advertiseSoon(nowMs);
  return true;
}

// ---------------------------------------------------------------- sending
void BeaconNode::advertiseSoon(unsigned long nowMs) {
  nextAdvertMs_ = nowMs + BEACON_ACK_DELAY_MS + randomBelow(200);
}

void BeaconNode::scheduleNextAdvert(unsigned long nowMs) {
  nextAdvertMs_ = nowMs + BEACON_ADVERT_PERIOD_MS + randomBelow(BEACON_ADVERT_JITTER_MS + 1);
}

void BeaconNode::advertiseNow(unsigned long nowMs) {
  uint8_t message[MESSAGE_SIZE];
  buildMessage(MSG_ADVERT, memoryBytes_, message);   // our stored bytes, unchanged
  if (radio_.send(message, MESSAGE_SIZE)) {
    counters.advertised++;
    log("advertised B%03u seq %u", (unsigned)memory_.beacon_id, (unsigned)memory_.sequence);
  } else {
    log("advertisement could not be sent");
  }
  scheduleNextAdvert(nowMs);
}

void BeaconNode::tick(unsigned long nowMs) {
  uint8_t message[RADIO_MAX_PACKET];
  size_t length;
  while ((length = relays_.popDue(nowMs, message, sizeof(message))) > 0) {
    if (radio_.send(message, length)) {
      counters.relayed++;
      log("relayed %s of B%03u", messageTypeName(message[0]),
          (unsigned)((message[5] << 8) | message[6]));   // beacon ID = frame bytes 4-5
    }
  }
  if (hasMemory_ && timeReached(nowMs, nextAdvertMs_)) advertiseNow(nowMs);
}

void BeaconNode::poll(unsigned long nowMs) {
  uint8_t packet[RADIO_MAX_PACKET];
  RxInfo info;
  size_t length;
  while ((length = radio_.receive(packet, sizeof(packet), info)) > 0) {
    onPacket(packet, length, info, nowMs);
  }
  tick(nowMs);
}
