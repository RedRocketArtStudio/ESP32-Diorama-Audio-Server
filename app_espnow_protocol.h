/*
  File: app_espnow_protocol.h
  Project: Fallout Central Terminal
  Layer: ESP-NOW Protocol Definitions
  Protocol Version: v0.3.1-intent-contract-freeze1
  Status: FROZEN v2 intent/status contract for Terminal + Lamps&Doors; ready as baseline before Radio v2 migration

  Ownership:
  - This file owns ESP-NOW wire constants, packed packet layouts and protocol label/helper functions.
  - This file must not write app_state.
  - This file must not call LVGL.
  - This file must not own ESP-NOW runtime, RX queue, watchdog or TX sending.
  - app_espnow_link.h owns runtime RX/TX, parser/dispatcher, watchdog and app_state apply bridge.

  Core architecture rule:
  - Central Terminal is a remote button and status display.
  - Central Terminal sends INTENT commands that are equivalent to local button actions.
  - External modules own their behavior/state-machine logic.
  - External modules report the resulting state through STATUS packets.
  - Central Terminal must render returned status, not assume final state from a sent command.

  Protocol families and migration plan:
  - Legacy v1 WireEventMsg is kept only as a temporary compatibility/event bridge for existing Radio/Audio Server SFX handling.
  - Terminal v2 is the primary and future single shared protocol for Central Terminal, Lamps&Doors and Radio/Audio Server.
  - During migration, Lamps&Doors may send both:
      * legacy v1 WireEventMsg to Radio/Audio Server for SFX compatibility;
      * v2 LampsDoorsStatusMsg to Central Terminal for app_state truth.
  - After Radio/Audio Server is migrated to v2 status edge detection, legacy v1 TX from Lamps&Doors can be disabled.

  Final v2 target model:
  - Terminal -> modules:
      CommandMsg v2 with intent/action commands.
  - Lamps&Doors -> network:
      LampsDoorsStatusMsg v2.
      Terminal displays it.
      Radio/Audio Server later listens to the same status packet and plays SFX by edge detection.
  - Radio/Audio Server -> Terminal:
      RadioStatusMsg v2 with playback, tripod, SFX-volume confirmation and power telemetry.
  - Legacy WireEventMsg v1:
      temporary only; disabled after Radio v2 migration is validated.

  Physical ownership model:
  - DESK LAMP is local to the Central Terminal. It is not controlled by ESP-NOW v2.
  - MAIN LIGHT in Terminal UI means remote wall-lamp short-press intent on Lamps&Doors.
  - ALARM MODE in Terminal UI means remote wall-lamp long-press intent on Lamps&Doors.
  - DOOR is owned by Lamps&Doors. Normal UI door action is a remote door-button intent.
  - RADIO playback and track controls are owned by Radio/Audio Server and are action/button-like commands.
  - SFX volume commands are explicit absolute commands: set slot volume to 0..100 percent.
  - TRIPOD light/flicker status is owned by Radio/Audio Server and is reported by RadioStatusMsg tripod flags.

  Terminal v2 telemetry rule:
  - Power telemetry fields are part of v2 status packets and must not be removed.
  - Unknown power telemetry is represented by flags and sentinel values, not by changing packet layout.
  - If INA219/power monitor is not installed or disabled, sender should still send fixed-size status packets:
      flags: include ROBCO_STATUS_FLAG_VALID, omit ROBCO_STATUS_FLAG_INA219_VALID and ROBCO_STATUS_FLAG_BATTERY_VALID.
      batteryPercent: ROBCO_BATTERY_PERCENT_UNKNOWN.
      busVoltageMv: 0.
      currentMa: 0.

  Command dispatch rule:
  - Normal UI commands should use precise targets, not grouped targets:
      * ROBCO_TARGET_LIGHTS for wall-lamp intents.
      * ROBCO_TARGET_DOOR for door-button intent.
      * ROBCO_TARGET_RADIO or ROBCO_TARGET_AUDIO_SERVER for radio/audio commands.
  - ROBCO_TARGET_LAMPS_DOORS is retained as a group identifier but modules should reject it for command dispatch unless a future command is explicitly defined as unambiguous for the grouped target.
  - This avoids commandId collisions such as commandId=1 meaning SET_LAMP_MODE for LIGHTS and DOOR_OPEN for DOOR.

  Legacy v1 -> v2 replacement map for future Radio migration:
  - v1 WALL_LAMP / ACT_ON with warm payload:
      v2 transition lampMode != WARM -> WARM.
      Radio should play wall_lamp.WAV once.
  - v1 WALL_LAMP / ACT_OFF:
      v2 transition lampMode != OFF -> OFF.
      Radio should play lamp_off.WAV once.
  - v1 ALARM persistent behavior:
      v2 transition lampMode != ALARM -> ALARM.
      Radio should start alarm_loop.WAV as persistent SFX.
  - v2 transition lampMode == ALARM -> WARM/OFF:
      Radio should stop alarm_loop.WAV.
      Optional follow-up SFX is a Radio policy decision, not a protocol requirement.
  - v1 DOOR / DOOR_ACT_OPEN:
      v2 transition doorState != OPENING -> OPENING.
      Radio should play heavy_door.WAV once.
  - v1 DOOR / DOOR_ACT_CLOSE:
      v2 transition doorState != CLOSING -> CLOSING.
      Radio should play heavy_door_close.WAV once.
  - v1 DOOR / DOOR_ACT_OPENED:
      v2 state doorState = OPEN.
      No mandatory SFX by default.
  - v1 DOOR / DOOR_ACT_CLOSED:
      v2 state doorState = CLOSED.
      No mandatory SFX by default.
  - v1 DOOR / DOOR_ACT_STOPPED:
      v2 state doorState = STOPPED.
      No mandatory SFX by default.
  - Radio must not replay SFX on unchanged heartbeat packets.
  - Radio must initialize previous state silently on the first valid v2 status packet to avoid startup SFX bursts.

  Change Log:
  v0.3.1-intent-contract-freeze1 - 2026-06-26
    - Frozen v2 contract before Lamps&Doors Stage B and Radio v2 migration.
    - Added explicit legacy v1 -> v2 replacement map for future Radio edge detection.
    - Added migration plan and final v2 target model.
    - Preserved all packet layouts and static_assert sizes.
    - No wire layout changes from v0.3.0.

  v0.3.0-intent-contract-lock1 - 2026-06-26
    - Added intent-first command model: Terminal is a remote button, modules own logic.
    - Added ROBCO_CMD_LIGHT_INTENT with MAIN_PRESS and ALARM_PRESS intents.
    - Added ROBCO_CMD_DOOR_INTENT with BUTTON_PRESS intent.
    - Clarified that SET_LAMP_MODE and explicit DOOR_OPEN/CLOSE/STOP are service/debug explicit commands, not preferred UI flow.
    - Clarified that Radio track commands are action/button-like, while volume and SFX volume commands are absolute.
    - Clarified migration target: v2 should eventually replace legacy v1 after Radio/Audio Server supports v2 status edge detection.
    - Preserved all packet layouts and static_assert sizes: WireEventMsg=5, CommandMsg=8, LampsDoorsStatusMsg=12, RadioStatusMsg=17.
    - Preserved all telemetry fields and RadioStatusMsg SFX volume/tripod fields.
    - Documented ROBCO_TARGET_LAMPS_DOORS as unsafe for ambiguous command dispatch.

  v0.2.0-terminal-remote-contract-lock1 - 2026-06-26
    - Locked existing v2 packet layouts as the primary Terminal <-> external modules contract.
    - Preserved CommandMsg at 8 bytes, LampsDoorsStatusMsg at 12 bytes and RadioStatusMsg at 17 bytes.
    - Preserved all v2 telemetry fields: flags, batteryPercent, busVoltageMv, currentMa and status seq.
    - Preserved RadioStatusMsg SFX volume array and tripod status flags.
    - Added explicit physical ownership notes: Desk local, Main=WARM, Alarm=ALARM, Tripod owned by Radio/Audio.
    - Clarified ROBCO_CMD_SET_LAMP_MODE payload semantics: arg0 carries WARM/ALARM/OFF, arg1 reserved.
    - Clarified Door command semantics: OPEN/CLOSE/STOP, args reserved.
    - Clarified Radio command semantics including SET_VOLUME and SET_SFX_VOL.
    - Added sentinel constants for unknown battery percent and invalid track index.
    - Added helper functions for status/source/target/command labels where safe and header-only.
    - Kept legacy WireEventMsg compatibility and documented that it is not the new Terminal control path.

  v0.1.1-radio-sfx-volume-command-doc-fix1 - 2026-06-22
    - Documented ROBCO_CMD_RADIO_SET_SFX_VOL command payload.
    - Confirmed CommandMsg arg0 carries SFX slot index and arg1 carries volume percent 0..100.
    - Preserved all packet layouts and static_assert packet sizes.

  v0.1.0-stage0-protocol-skeleton - 2026-06-21
    - Added legacy WireEventMsg layout, fixed at 5 bytes.
    - Added LampsDoorsStatusMsg v2 layout, fixed at 12 bytes.
    - Added RadioStatusMsg v2 layout, fixed at 17 bytes.
    - Added CommandMsg v2 layout, fixed at 8 bytes.
    - Added source IDs, message types, target IDs and command IDs.
    - Documented LampMode mapping: WARM / ALARM / OFF.
    - Documented that Door progress and pump pressure are terminal-side display values, not wire telemetry.
    - Documented SFX volume slots as four independent Audio Server values.
*/
#ifndef APP_ESPNOW_PROTOCOL_H
#define APP_ESPNOW_PROTOCOL_H

#include <Arduino.h>
#include <stdint.h>

// -------------------------------------------------------------
// Protocol versions
// -------------------------------------------------------------
#define ROBCO_PROTO_VERSION_LEGACY 0x01U
#define ROBCO_PROTO_VERSION_V2     0x02U

// -------------------------------------------------------------
// Common sentinel values
// -------------------------------------------------------------
#define ROBCO_BATTERY_PERCENT_UNKNOWN 255U
#define ROBCO_TRACK_INDEX_NONE        0U

// -------------------------------------------------------------
// Source IDs
// -------------------------------------------------------------
#define ROBCO_SRC_NONE          0U
#define ROBCO_SRC_TRIPOD        1U
#define ROBCO_SRC_WALLLAMP      2U
#define ROBCO_SRC_DOOR          3U
#define ROBCO_SRC_ALARM         4U
#define ROBCO_SRC_AUDIO_SERVER  5U
#define ROBCO_SRC_TERMINAL      6U
#define ROBCO_SRC_LAMPS_DOORS   7U

// -------------------------------------------------------------
// Message types for protocol v2 packets
// -------------------------------------------------------------
#define ROBCO_MSG_RADIO_STATUS        0x10U
#define ROBCO_MSG_LAMPS_DOORS_STATUS  0x11U
#define ROBCO_MSG_COMMAND             0x20U

// -------------------------------------------------------------
// Wall lamp mode values reported by LampsDoorsStatusMsg
// -------------------------------------------------------------
#define ROBCO_LAMP_MODE_WARM     0U
#define ROBCO_LAMP_MODE_ALARM    1U
#define ROBCO_LAMP_MODE_OFF      2U
#define ROBCO_LAMP_MODE_UNKNOWN  255U

// -------------------------------------------------------------
// Door state values reported by LampsDoorsStatusMsg
// -------------------------------------------------------------
#define ROBCO_DOOR_STATE_UNKNOWN  0U
#define ROBCO_DOOR_STATE_CLOSED   1U
#define ROBCO_DOOR_STATE_OPENING  2U
#define ROBCO_DOOR_STATE_OPEN     3U
#define ROBCO_DOOR_STATE_CLOSING  4U
#define ROBCO_DOOR_STATE_STOPPED  5U
#define ROBCO_DOOR_STATE_ERROR    6U

// -------------------------------------------------------------
// Radio runtime state values reported through RadioStatusMsg.stateFlags
// -------------------------------------------------------------
#define ROBCO_RADIO_STATE_UNKNOWN    0U
#define ROBCO_RADIO_STATE_STOPPED    1U
#define ROBCO_RADIO_STATE_PLAYING    2U
#define ROBCO_RADIO_STATE_ERROR      3U
#define ROBCO_RADIO_STATE_NO_SIGNAL  4U

// -------------------------------------------------------------
// Common status flags used by LampsDoorsStatusMsg and RadioStatusMsg
// -------------------------------------------------------------
#define ROBCO_STATUS_FLAG_VALID             0x01U
#define ROBCO_STATUS_FLAG_INA219_VALID      0x02U
#define ROBCO_STATUS_FLAG_BATTERY_VALID     0x04U
#define ROBCO_STATUS_FLAG_LOW_BATTERY       0x08U
#define ROBCO_STATUS_FLAG_OVERCURRENT       0x10U
#define ROBCO_STATUS_FLAG_EXTERNAL_POWER    0x20U

// -------------------------------------------------------------
// RadioStatusMsg.stateFlags layout
// -------------------------------------------------------------
#define ROBCO_RADIO_STATE_MASK              0x07U
#define ROBCO_RADIO_FLAG_PLAYING            0x08U
#define ROBCO_RADIO_FLAG_SFX_ACTIVE         0x10U
#define ROBCO_RADIO_FLAG_TRIPOD_KNOWN       0x20U
#define ROBCO_RADIO_FLAG_TRIPOD_ON          0x40U

// -------------------------------------------------------------
// SFX volume slots owned by the Radio/Audio Server
// -------------------------------------------------------------
#define ROBCO_SFX_SLOT_TRIPOD       0U
#define ROBCO_SFX_SLOT_WALL_LAMP    1U
#define ROBCO_SFX_SLOT_DOOR         2U
#define ROBCO_SFX_SLOT_ALARM        3U
#define ROBCO_SFX_SLOT_COUNT        4U

// -------------------------------------------------------------
// Command targets
// -------------------------------------------------------------
#define ROBCO_TARGET_LIGHTS       1U
#define ROBCO_TARGET_DOOR         2U
#define ROBCO_TARGET_RADIO        3U
#define ROBCO_TARGET_AUDIO_SERVER 4U
#define ROBCO_TARGET_LAMPS_DOORS  5U

// -------------------------------------------------------------
// Command IDs
// -------------------------------------------------------------
#define ROBCO_CMD_NONE             0U

// Lamps&Doors wall lamp explicit mode command. Service/debug command.
#define ROBCO_CMD_SET_LAMP_MODE    1U

// Lamps&Doors wall lamp intent command. Preferred UI command path.
#define ROBCO_CMD_LIGHT_INTENT     2U
#define ROBCO_LIGHT_INTENT_MAIN_PRESS   1U  // equivalent to short wall button press
#define ROBCO_LIGHT_INTENT_ALARM_PRESS  2U  // equivalent to long wall button press

// Door explicit service/debug commands.
#define ROBCO_CMD_DOOR_OPEN        1U
#define ROBCO_CMD_DOOR_CLOSE       2U
#define ROBCO_CMD_DOOR_STOP        3U

// Door intent command. Preferred UI command path.
#define ROBCO_CMD_DOOR_INTENT      4U
#define ROBCO_DOOR_INTENT_BUTTON_PRESS 1U

// Radio / Audio Server action/button-like commands.
#define ROBCO_CMD_RADIO_PREV        1U
#define ROBCO_CMD_RADIO_PLAY        2U
#define ROBCO_CMD_RADIO_STOP        3U
#define ROBCO_CMD_RADIO_NEXT        4U

// Radio absolute volume commands.
#define ROBCO_CMD_RADIO_SET_VOLUME  5U
#define ROBCO_CMD_RADIO_SET_SFX_VOL 6U

// Reserved generic status query command.
#define ROBCO_CMD_GET_STATUS       250U

// -------------------------------------------------------------
// Legacy v1 packet, fixed at 5 bytes
// -------------------------------------------------------------
struct __attribute__((packed)) WireEventMsg {
  uint8_t version;
  uint8_t source;
  uint8_t action;
  uint8_t payload;
  uint8_t seq;
};

// -------------------------------------------------------------
// Terminal v2 Lamps&Doors status packet, fixed at 12 bytes
// -------------------------------------------------------------
struct __attribute__((packed)) LampsDoorsStatusMsg {
  uint8_t  version;
  uint8_t  source;
  uint8_t  msgType;
  uint8_t  lampMode;
  uint8_t  doorState;
  uint8_t  flags;
  uint8_t  batteryPercent;
  uint16_t busVoltageMv;
  int16_t  currentMa;
  uint8_t  seq;
};

// -------------------------------------------------------------
// Terminal v2 Radio/Audio Server status packet, fixed at 17 bytes
// -------------------------------------------------------------
struct __attribute__((packed)) RadioStatusMsg {
  uint8_t  version;
  uint8_t  source;
  uint8_t  msgType;
  uint8_t  stateFlags;
  uint8_t  radioVolume;
  uint8_t  trackIndex;
  uint8_t  sfxVolume[ROBCO_SFX_SLOT_COUNT];
  uint8_t  flags;
  uint8_t  batteryPercent;
  uint16_t busVoltageMv;
  int16_t  currentMa;
  uint8_t  seq;
};

// -------------------------------------------------------------
// Terminal v2 command packet, fixed at 8 bytes
// -------------------------------------------------------------
struct __attribute__((packed)) CommandMsg {
  uint8_t version;
  uint8_t source;
  uint8_t msgType;
  uint8_t target;
  uint8_t commandId;
  uint8_t arg0;
  uint8_t arg1;
  uint8_t seq;
};

static_assert(sizeof(WireEventMsg) == 5, "WireEventMsg must be 5 bytes");
static_assert(sizeof(LampsDoorsStatusMsg) == 12, "LampsDoorsStatusMsg must be 12 bytes");
static_assert(sizeof(RadioStatusMsg) == 17, "RadioStatusMsg must be 17 bytes");
static_assert(sizeof(CommandMsg) == 8, "CommandMsg must be 8 bytes");

static inline uint8_t robco_radio_state_from_flags(uint8_t stateFlags) {
  return (uint8_t)(stateFlags & ROBCO_RADIO_STATE_MASK);
}

static inline bool robco_radio_flag_is_set(uint8_t stateFlags, uint8_t flag) {
  return (stateFlags & flag) != 0U;
}

static inline bool robco_status_flag_is_set(uint8_t flags, uint8_t flag) {
  return (flags & flag) != 0U;
}

static inline uint8_t robco_clamp_percent(uint8_t value) {
  return value > 100U ? 100U : value;
}

static inline bool robco_battery_percent_is_known(uint8_t batteryPercent, uint8_t flags) {
  return robco_status_flag_is_set(flags, ROBCO_STATUS_FLAG_BATTERY_VALID) && batteryPercent <= 100U;
}

static inline const char *robco_source_label(uint8_t source) {
  switch (source) {
    case ROBCO_SRC_TRIPOD: return "TRIPOD";
    case ROBCO_SRC_WALLLAMP: return "WALL LAMP";
    case ROBCO_SRC_DOOR: return "DOOR";
    case ROBCO_SRC_ALARM: return "ALARM";
    case ROBCO_SRC_AUDIO_SERVER: return "AUDIO SERVER";
    case ROBCO_SRC_TERMINAL: return "TERMINAL";
    case ROBCO_SRC_LAMPS_DOORS: return "LAMPS DOORS";
    default: return "UNKNOWN";
  }
}

static inline const char *robco_target_label(uint8_t target) {
  switch (target) {
    case ROBCO_TARGET_LIGHTS: return "LIGHTS";
    case ROBCO_TARGET_DOOR: return "DOOR";
    case ROBCO_TARGET_RADIO: return "RADIO";
    case ROBCO_TARGET_AUDIO_SERVER: return "AUDIO SERVER";
    case ROBCO_TARGET_LAMPS_DOORS: return "LAMPS DOORS";
    default: return "UNKNOWN";
  }
}

static inline const char *robco_lamp_mode_label(uint8_t lampMode) {
  switch (lampMode) {
    case ROBCO_LAMP_MODE_WARM: return "WARM";
    case ROBCO_LAMP_MODE_ALARM: return "ALARM";
    case ROBCO_LAMP_MODE_OFF: return "OFF";
    default: return "UNKNOWN";
  }
}

static inline const char *robco_light_intent_label(uint8_t intent) {
  switch (intent) {
    case ROBCO_LIGHT_INTENT_MAIN_PRESS: return "MAIN PRESS";
    case ROBCO_LIGHT_INTENT_ALARM_PRESS: return "ALARM PRESS";
    default: return "UNKNOWN";
  }
}

static inline const char *robco_door_intent_label(uint8_t intent) {
  switch (intent) {
    case ROBCO_DOOR_INTENT_BUTTON_PRESS: return "BUTTON PRESS";
    default: return "UNKNOWN";
  }
}

static inline const char *robco_door_state_label(uint8_t doorState) {
  switch (doorState) {
    case ROBCO_DOOR_STATE_CLOSED: return "CLOSED";
    case ROBCO_DOOR_STATE_OPENING: return "OPENING";
    case ROBCO_DOOR_STATE_OPEN: return "OPEN";
    case ROBCO_DOOR_STATE_CLOSING: return "CLOSING";
    case ROBCO_DOOR_STATE_STOPPED: return "STOPPED";
    case ROBCO_DOOR_STATE_ERROR: return "ERROR";
    default: return "UNKNOWN";
  }
}

static inline const char *robco_radio_state_label(uint8_t radioState) {
  switch (radioState) {
    case ROBCO_RADIO_STATE_STOPPED: return "STOPPED";
    case ROBCO_RADIO_STATE_PLAYING: return "PLAYING";
    case ROBCO_RADIO_STATE_ERROR: return "ERROR";
    case ROBCO_RADIO_STATE_NO_SIGNAL: return "NO SIGNAL";
    default: return "UNKNOWN";
  }
}

static inline const char *robco_sfx_slot_label(uint8_t slot) {
  switch (slot) {
    case ROBCO_SFX_SLOT_TRIPOD: return "TRIPOD";
    case ROBCO_SFX_SLOT_WALL_LAMP: return "WALL LAMP";
    case ROBCO_SFX_SLOT_DOOR: return "DOOR";
    case ROBCO_SFX_SLOT_ALARM: return "ALARM";
    default: return "UNKNOWN";
  }
}

static inline const char *robco_command_label(uint8_t target, uint8_t commandId) {
  if (target == ROBCO_TARGET_LIGHTS) {
    switch (commandId) {
      case ROBCO_CMD_SET_LAMP_MODE: return "SET LAMP MODE";
      case ROBCO_CMD_LIGHT_INTENT: return "LIGHT INTENT";
      default: break;
    }
  }

  if (target == ROBCO_TARGET_DOOR) {
    switch (commandId) {
      case ROBCO_CMD_DOOR_OPEN: return "DOOR OPEN";
      case ROBCO_CMD_DOOR_CLOSE: return "DOOR CLOSE";
      case ROBCO_CMD_DOOR_STOP: return "DOOR STOP";
      case ROBCO_CMD_DOOR_INTENT: return "DOOR INTENT";
      default: break;
    }
  }

  if (target == ROBCO_TARGET_LAMPS_DOORS) {
    return "AMBIGUOUS LAMPS DOORS COMMAND";
  }

  if (target == ROBCO_TARGET_RADIO || target == ROBCO_TARGET_AUDIO_SERVER) {
    switch (commandId) {
      case ROBCO_CMD_RADIO_PREV: return "RADIO PREV";
      case ROBCO_CMD_RADIO_PLAY: return "RADIO PLAY";
      case ROBCO_CMD_RADIO_STOP: return "RADIO STOP";
      case ROBCO_CMD_RADIO_NEXT: return "RADIO NEXT";
      case ROBCO_CMD_RADIO_SET_VOLUME: return "RADIO SET VOLUME";
      case ROBCO_CMD_RADIO_SET_SFX_VOL: return "RADIO SET SFX VOLUME";
      default: break;
    }
  }

  if (commandId == ROBCO_CMD_GET_STATUS) return "GET STATUS";
  return "UNKNOWN";
}

#endif // APP_ESPNOW_PROTOCOL_H
