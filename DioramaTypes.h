#ifndef DIORAMA_TYPES_H
#define DIORAMA_TYPES_H

#include <Arduino.h>
#include <math.h>
#include <atomic>
#include "app_espnow_protocol.h"

// SECTION 3 — TYPES & EVENTS
// ============================================================


// ---- Stage 2 types (unchanged) ----

enum class DioramaEvent : uint8_t {
  NONE                = 0,
  DOOR_OPEN           = 10,
  WALL_LIGHTS_ON      = 20,
  WALL_LIGHTS_OFF     = 21,
  WALL_LIGHTS_FLICKER = 22,
  EMERGENCY_ON        = 30,
  EMERGENCY_OFF       = 31,
  TERMINAL_ON         = 40,
  SCENE_TRIGGER       = 50,
};


struct DioramaMessage {
  DioramaEvent event;
  uint8_t      value;
  uint32_t     timestamp;
};


struct RadioSnapshot {
  bool wasRadioOn = false;
  int  trackIndex = 0;
};


enum class LightMode : uint8_t {
  OFF        = 0,
  FLICKERING = 1,
  ON         = 2
};



// BASE_PWM is defined in the main .ino (extern for default member initializers)
extern const uint8_t BASE_PWM;

struct FlickerEngine {
  bool     running           = false;
  uint32_t startMs           = 0;
  uint8_t  blinkIdx          = 0;

  uint32_t forcedDipUntilMs  = 0;
  uint8_t  forcedDipPwm      = BASE_PWM;

  float    smoothedPwm       = (float)BASE_PWM;
  uint8_t  currentPwm        = BASE_PWM;

  uint32_t lastDebugMs       = 0;

  uint32_t lastPatternStepMs = 0;
  uint8_t  cachedPatternPwm  = BASE_PWM;
  bool     patternPrimed     = false;
};


// ---- Stage 2.5 additions — Event Engine types ----

enum EventSource : uint8_t {
  SRC_NONE      = 0,
  SRC_TRIPOD    = 1,
  SRC_WALL_LAMP = 2,
  SRC_DOOR      = 3,
  SRC_ALARM     = 4
};

// ── UI / Logging helpers ─────────────────────────────────────
static const char* SRC_NAMES[] = {"NONE","TRIPOD","WALL_LAMP","DOOR","ALARM"};
static inline const char* srcName(EventSource src) {
  uint8_t i = (uint8_t)src;
  return (i < (sizeof(SRC_NAMES)/sizeof(SRC_NAMES[0]))) ? SRC_NAMES[i] : "UNKNOWN";
}
static inline float quantizeVolume(float v, float step) {
  v = constrain(v, 0.0f, 1.0f);
  return roundf(v / step) * step;
}
static inline int pct(float v) { return (int)lroundf(constrain(v,0.0f,1.0f) * 100.0f); }


enum EventAction : uint8_t {
  ACT_NONE    = 0,
  ACT_ON      = 1,
  ACT_OFF     = 2,
  ACT_TRIGGER = 3,
  ACT_OPEN    = 4,
  ACT_CLOSE   = 5
};

enum EventKind : uint8_t {
  EVT_PERSISTENT = 0,
  EVT_ONESHOT    = 1
};

struct DioramaEventMsg {
  EventSource source;
  EventAction action;
  uint8_t     payload;
};

struct EventMapEntry {
  EventSource source;
  EventAction action;
  EventKind   kind;
  const char* sfxFile;
  bool        sfxLoop;
  uint8_t     priority;
};

struct WorldState {
  bool tripodActive = false;
  bool alarmActive  = false;  // FIX-U7: wallLampActive removed (wall lamp is now EVT_ONESHOT)
};

static const uint8_t SFX_IDX_NONE = 255;

struct SfxRuntime {
  bool    active    = false;
  bool    isLoop    = false;
  bool    isOneShot = false;
  uint8_t mapIndex  = SFX_IDX_NONE;
  uint8_t priority  = 0;
};


// ── Stage 3: Wire transport structs ──────────────────────────

// WireEventMsg is owned by app_espnow_protocol.h.
// Keep the legacy packet layout single-sourced across all Stage 5 firmware.

struct RxEnvelope {
  uint8_t      mac[6];
  WireEventMsg msg;
};

// RxEnvelope: value-copyable item stored in FreeRTOS queue.
// NO pointers — queue copies entire struct by value.


// RemoteWallLampState: per-module transport state tracker.
// Separates "is the link alive" (online/lastSeenMs)
// from "what did we last inject into audio engine" (active).
struct RemoteWallLampState {
  bool     online       = false;
  bool     active       = false;
  uint8_t  lastSeq      = 0;
  bool     seqInit      = false;
  uint32_t lastSeenMs   = 0;
  uint8_t  lastPayload  = 0;    // FIX-P1: payload-aware state-change filter
  bool     payloadInit  = false;
  // Diagnostics
  uint32_t cntRxOk      = 0;
  uint32_t cntRxDup     = 0;
  uint32_t cntRxBadVer  = 0;
  uint32_t cntRxTimeout = 0;
  std::atomic<uint32_t> cntQueueFull{0}; // FIX-P2: atomic RMW across cores
};

// FIX-S3: Compile-time wire contract sync guards.
// Build fails loudly if lamp constants and server enums diverge.


// ============================================================

// v.4 Stage 1: Door remote transport state tracker.
// Door is stateless one-shot: no payload semantics, no active/lastPayload fields.
struct RemoteDoorState {
    bool     online    = false;
    uint8_t  lastSeq   = 0;
    bool     seqInit   = false;
    uint32_t lastSeenMs = 0;

    uint32_t cntRxOk      = 0;
    uint32_t cntRxDup     = 0;
    uint32_t cntRxBadVer  = 0;
    uint32_t cntRxTimeout = 0;
    std::atomic<uint32_t> cntQueueFull{0};
};

#endif // DIORAMA_TYPES_H
