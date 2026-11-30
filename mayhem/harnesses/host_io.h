// mayhem/harnesses/host_io.h — shared helpers for the HAL/LINUX host harnesses.
#pragma once
#include "../../Marlin/src/inc/MarlinConfig.h"
#include "../../Marlin/src/MarlinCore.h"
#include "../../Marlin/src/gcode/queue.h"
#include "../../Marlin/src/gcode/parser.h"
#include "../../Marlin/src/module/planner.h"
#include "../../Marlin/src/module/motion.h"
#include "../../Marlin/src/module/temperature.h"
#include "../../Marlin/src/module/printcounter.h"
#include "../../Marlin/src/lcd/marlinui.h"
#if HAS_LEVELING
  #include "../../Marlin/src/feature/bedlevel/bedlevel.h"
#endif
#if ENABLED(BABYSTEPPING)
  #include "../../Marlin/src/feature/babystep.h"
#endif
#include <string>
#include <thread>

// One-time host bring-up, mirroring HAL/LINUX/main.cpp minus its stdin and simulation threads:
// the harness writes the RX ring itself. With tx_thread, a thread empties the 128-byte TX ring
// exactly like main.cpp's write_serial_thread (output discarded) — HalSerial::write() spins while
// the ring is full, so the firmware's longer replies (status, SD messages) need a reader. Without
// it (the self-test), the caller drains the ring with mayhem_drain_tx() and keeps the text.
inline bool &mayhem_tx_thread() { static bool on = false; return on; }
inline void mayhem_host_init(const bool tx_thread = true) {
  static bool done = false;
  if (done) return;
  done = true;
  mayhem_tx_thread() = tx_thread;
  if (tx_thread)
    std::thread([] {
      for (;;) {
        while (usb_serial.transmit_buffer.available()) usb_serial.transmit_buffer.read();
        std::this_thread::yield();
      }
    }).detach();
  Clock::setFrequency(F_CPU);
  Clock::setTimeMultiplier(1.0);
  MYSERIAL1.begin(BAUDRATE);
  #if HAS_KILL
    // setup() configures the kill button with a pull-up (released = HIGH). The simulated GPIO
    // starts at 0, which reads as "kill pressed" and makes the first idle() call kill().
    SET_INPUT_PULLUP(KILL_PIN);
    WRITE(KILL_PIN, !KILL_PIN_STATE);
  #endif
}

// Host serial output: what the firmware sent back (e.g. "ok", "Error:...").
inline std::string &mayhem_host_tx() { static std::string s; return s; }
// Only one reader may consume the TX ring: with the drain thread running this is a no-op.
inline void mayhem_drain_tx() {
  if (mayhem_tx_thread()) return;
  for (std::size_t i = usb_serial.transmit_buffer.available(); i > 0; i--) {
    const int c = usb_serial.transmit_buffer.read();
    if (mayhem_host_tx().size() < (1u << 16)) mayhem_host_tx().push_back((char)c);
  }
}

// Motion is not simulated: HAL/LINUX steps the planner from timer threads a run-once harness does
// not start, so a queued move would never finish and Planner::synchronize() (A19 stop, homing,
// M400...) would wait forever. Blocks a command queued are discarded once it returns, as if the
// move had completed instantly.
inline void mayhem_discard_motion() {
  if (planner.has_blocks_queued()) planner.quick_stop();
  planner.cleaning_buffer_counter = 0;
}

// Read every parameter of the command GCodeParser::parse() just split, the way handlers do.
inline void mayhem_touch_params() {
  volatile float acc = 0;
  for (char c = 'A'; c <= 'Z'; c++) {
    if (parser.seen(c)) {
      acc += parser.value_float();
      acc += parser.value_long();
      acc += parser.value_linear_units();
      acc += parser.value_bool();
    }
  }
  if (parser.string_arg) acc += strlen(parser.string_arg);
  (void)acc;
}

// Per-input reset of the firmware state the fuzzed commands can change (G/M handlers in fuzz_gcode
// and fuzz_sdcard, ExtUI calls behind the touchscreen commands in fuzz_tft / fuzz_sdcard), so each
// input starts from the same state: the configured defaults (mayhem_load_defaults()). The firmware's own "factory defaults",
// MarlinSettings::reset() (M502), cannot be used on this host: HAL/shared/progmem.h's
// pgm_read_dword() reads an 8-byte `unsigned long` from settings.cpp's uint32_t _DMA[] table, an
// ASan global-buffer-overflow on every call (4 bytes on AVR). Instead every static the allowed
// handlers and the panel commands write is snapshotted once (byte copy; all are plain data) and
// copied back before every input:
//  * planner settings (steps/mm, accel/feedrate limits, min segment time / feedrates) and the
//    values derived from them (mm_per_step, max_acceleration_steps_per_s2), jerk / junction
//    deviation, flow %, e_factor, volumetric state, planner position;
//  * feedrate %, logical position, home offset / position shift / workspace offset, probe offset;
//  * hotend and bed heater state (target, PID constants), fan speeds;
//  * print job timer (stopped, zeroed) and status line;
//  * host serial MeatPack decoder state (packed / no-spaces mode, half-assembled char) and the
//    MeatpackSerial wrapper's 2-char output buffer (reset_state() / charCount / readIndex).
// Call it after mayhem_host_init().
// The configured defaults MarlinSettings::reset() would load at boot (the same DEFAULT_* values from
// Configuration.h), for the planner, jerk, offsets, PID and filament settings the allowed handlers
// read and modify; without them every steps/mm and acceleration is 0 and M92 & co. divide by zero,
// which no real board does. Followed by what MarlinSettings::postprocess() derives from them.
inline void mayhem_load_defaults() {
  {
    const uint32_t dma[] = DEFAULT_MAX_ACCELERATION;
    const float dasu[] = DEFAULT_AXIS_STEPS_PER_UNIT, dmf[] = DEFAULT_MAX_FEEDRATE;
    for (uint8_t i = 0; i < DISTINCT_AXES; i++) {
      planner.settings.max_acceleration_mm_per_s2[i] = dma[_MIN(i, (int)COUNT(dma) - 1)];
      planner.settings.axis_steps_per_mm[i] = dasu[_MIN(i, (int)COUNT(dasu) - 1)];
      planner.settings.max_feedrate_mm_s[i] = dmf[_MIN(i, (int)COUNT(dmf) - 1)];
    }
  }
  planner.settings.min_segment_time_us = DEFAULT_MINSEGMENTTIME;
  planner.settings.acceleration = DEFAULT_ACCELERATION;
  planner.settings.retract_acceleration = DEFAULT_RETRACT_ACCELERATION;
  planner.settings.travel_acceleration = DEFAULT_TRAVEL_ACCELERATION;
  planner.settings.min_feedrate_mm_s = feedRate_t(DEFAULT_MINIMUMFEEDRATE);
  planner.settings.min_travel_feedrate_mm_s = feedRate_t(DEFAULT_MINTRAVELFEEDRATE);
  #if HAS_CLASSIC_JERK
    planner.max_jerk.set(NUM_AXIS_LIST(DEFAULT_XJERK, DEFAULT_YJERK, DEFAULT_ZJERK, 0, 0, 0, 0, 0, 0));
    TERN_(HAS_CLASSIC_E_JERK, planner.max_jerk.e = DEFAULT_EJERK);
  #endif
  TERN_(HAS_JUNCTION_DEVIATION, planner.junction_deviation_mm = float(JUNCTION_DEVIATION_MM));
  TERN_(HAS_HOME_OFFSET, home_offset.reset());
  #if HAS_BED_PROBE
    {
      constexpr float dpo[] = NOZZLE_TO_PROBE_OFFSET;
      #if HAS_PROBE_XY_OFFSET
        LOOP_NUM_AXES(a) probe.offset[a] = dpo[a];
      #else
        probe.offset.set(NUM_AXIS_LIST(0, 0, dpo[Z_AXIS], 0, 0, 0, 0, 0, 0));
      #endif
    }
  #endif
  #if ENABLED(PIDTEMP) && DISABLED(PID_PARAMS_PER_HOTEND)
    HOTEND_LOOP() thermalManager.temp_hotend[e].pid.set(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD);
  #endif
  TERN_(PIDTEMPBED, thermalManager.temp_bed.pid.set(DEFAULT_BED_KP, DEFAULT_BED_KI, DEFAULT_BED_KD));
  #if DISABLED(NO_VOLUMETRICS)
    parser.volumetric_enabled = ENABLED(VOLUMETRIC_DEFAULT_ON);
    for (uint8_t q = 0; q < COUNT(planner.filament_size); ++q)
      planner.filament_size[q] = DEFAULT_NOMINAL_FILAMENT_DIA;
  #endif
  planner.refresh_acceleration_rates();
  planner.refresh_positioning();
  TERN_(PIDTEMP, thermalManager.updatePID());
  #if DISABLED(NO_VOLUMETRICS)
    planner.calculate_volumetric_multipliers();
  #endif
  LOOP_NUM_AXES(i) update_workspace_offset((AxisEnum)i);
}

#include <vector>
struct MayhemStateBlob { void *p; size_t n; std::vector<uint8_t> v; };
inline std::vector<MayhemStateBlob> &mayhem_state() { static std::vector<MayhemStateBlob> s; return s; }
#define MAYHEM_SNAP(X) mayhem_state().push_back({(void *)&(X), sizeof(X), \
  std::vector<uint8_t>((const uint8_t *)&(X), (const uint8_t *)&(X) + sizeof(X))})
inline void mayhem_reset_firmware() {
  if (mayhem_state().empty()) {
    mayhem_load_defaults();
    MAYHEM_SNAP(planner.settings);
    MAYHEM_SNAP(planner.mm_per_step);
    MAYHEM_SNAP(planner.max_acceleration_steps_per_s2);
    MAYHEM_SNAP(planner.position);
    TERN_(HAS_POSITION_FLOAT, MAYHEM_SNAP(planner.position_float));
    TERN_(HAS_CLASSIC_JERK, MAYHEM_SNAP(planner.max_jerk));
    TERN_(HAS_JUNCTION_DEVIATION, MAYHEM_SNAP(planner.junction_deviation_mm));
    #if HAS_EXTRUDERS
      MAYHEM_SNAP(planner.flow_percentage);
      MAYHEM_SNAP(planner.e_factor);
    #endif
    #if DISABLED(NO_VOLUMETRICS)
      MAYHEM_SNAP(planner.filament_size);
      MAYHEM_SNAP(planner.volumetric_area_nominal);
      MAYHEM_SNAP(planner.volumetric_multiplier);
      MAYHEM_SNAP(parser.volumetric_enabled);
    #endif
    TERN_(VOLUMETRIC_EXTRUDER_LIMIT, MAYHEM_SNAP(planner.volumetric_extruder_limit));
    TERN_(VOLUMETRIC_EXTRUDER_LIMIT, MAYHEM_SNAP(planner.volumetric_extruder_feedrate_limit));
    MAYHEM_SNAP(feedrate_percentage);
    MAYHEM_SNAP(current_position);
    TERN_(HAS_HOME_OFFSET, MAYHEM_SNAP(home_offset));
    TERN_(HAS_POSITION_SHIFT, MAYHEM_SNAP(position_shift));
    #if HAS_HOME_OFFSET && HAS_POSITION_SHIFT
      MAYHEM_SNAP(workspace_offset);
    #endif
    TERN_(HAS_BED_PROBE, MAYHEM_SNAP(probe.offset));
    TERN_(HAS_HOTEND, MAYHEM_SNAP(thermalManager.temp_hotend));
    TERN_(HAS_HEATED_BED, MAYHEM_SNAP(thermalManager.temp_bed));
    TERN_(HAS_FAN, MAYHEM_SNAP(thermalManager.fan_speed));
    // Written by the touchscreen commands through ExtUI (setMeshPoint, the A31 mesh shift,
    // setSoftEndstopState, babystepAxis_steps / setZOffset_mm with BABYSTEP_ZPROBE_OFFSET,
    // setUserConfirmed) and read back by later commands (getMeshPoint, move clamping).
    TERN_(HAS_MESH, MAYHEM_SNAP(bedlevel.z_values));
    TERN_(MESH_BED_LEVELING, MAYHEM_SNAP(bedlevel.z_offset));
    TERN_(HAS_LEVELING, MAYHEM_SNAP(planner.leveling_active));
    TERN_(HAS_SOFTWARE_ENDSTOPS, MAYHEM_SNAP(soft_endstop));
    #if ENABLED(BABYSTEPPING)
      MAYHEM_SNAP(babystep.steps);
      MAYHEM_SNAP(babystep.accum);
      TERN_(BABYSTEP_DISPLAY_TOTAL, MAYHEM_SNAP(babystep.axis_total));
    #endif
    TERN_(HAS_RESUME_CONTINUE, MAYHEM_SNAP(wait_for_user));
    #if HAS_STATUS_MESSAGE
      MAYHEM_SNAP(ui.alert_level);
      mayhem_state().push_back({(void *)ui.status_message, MAX_MESSAGE_LENGTH + 1,
        std::vector<uint8_t>((const uint8_t *)ui.status_message, (const uint8_t *)ui.status_message + MAX_MESSAGE_LENGTH + 1)});
    #endif
  }
  mayhem_discard_motion();
  for (const MayhemStateBlob &b : mayhem_state()) memcpy(b.p, b.v.data(), b.n);
  // Stopwatch::reset(), not PrintCounter::stop(): stop() would save the print statistics to the
  // host EEPROM file and call back into the panel.
  print_job_timer.Stopwatch::reset();
  #if ENABLED(MEATPACK_ON_SERIAL_PORT_1)
    mpSerial1.meatpack.reset_state();
    mpSerial1.charCount = 0;
    mpSerial1.readIndex = 0;
  #endif
}

// G/M handlers the harnesses execute (GcodeSuite::process_parsed_command, after parse()). Only
// codes that finish without the stepper ISR, the heater thread, a user or the persistent store,
// and whose state mayhem_reset_firmware() restores. Not executed, with the reason:
//  * G0-G5, G10/G11, G12, G27-G38, G42, G60/G61, G76, G80, G425, M48: queue or wait for motion /
//    probing (the stepper ISR is not running, Planner::synchronize() never returns);
//  * M0/M1 (wait for the user), M109/M190/M191/M303 (wait for the heater thread), M400 (wait for
//    motion), M410/M112/M999/M81 (quick stop / kill / stop / power off);
//  * M500/M501/M504 (write/read the EEPROM file on the host disk: state outside the process);
//  * M502 (MarlinSettings::reset(): overreads _DMA[] on every call on this 64-bit host, see above);
//  * M600/M701/M702/M125 (filament change: waits for the user and moves);
//  * M42/M226/M43/M280 (raw pin writes and waits), M300 (tone), M17/M18/M84 (stepper enables),
//    G20/G21/G90/G91/M82/M83/M149 (mode switches not covered by mayhem_reset_firmware()).
// Codes this build does not enable are answered "Unknown command" by the dispatcher itself.
#include "../../Marlin/src/gcode/gcode.h"
inline bool mayhem_gcode_allowed() {
  const int n = parser.codenum;
  switch (parser.command_letter) {
    case 'M':
      switch (n) {
        case 20: case 23: case 30: case 32: case 33:         // SD: list / select / delete / print
        case 92:                                              // steps per unit
        case 104: case 140: case 106: case 107:               // set (not wait for) temps, fans
        case 105: case 114: case 115: case 119:               // reports
        case 117: case 118:                                   // status line, echo strings
        case 200: case 201: case 203: case 204: case 205:     // filament, accel, feedrate, jerk
        case 206: case 220: case 221:                         // home offset, feedrate %, flow %
        case 301: case 304:                                   // PID
        case 503:                                             // report settings
        case 851:                                             // probe offset
          return true;
      }
  }
  return false;
}
// Run the command parse() just split, if it is on the allowlist. no_ok: the harness has no host
// to acknowledge. Motion a handler plans anyway is discarded as in mayhem_discard_motion().
inline void mayhem_execute_parsed() {
  if (!mayhem_gcode_allowed()) return;
  GcodeSuite::process_parsed_command(true);
  mayhem_discard_motion();
}
