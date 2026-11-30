// mayhem/harnesses/fuzz_gcode.cpp — host serial G-code (the USB/host port).
//
// Bytes enter exactly as from a host: written into usb_serial's RX ring buffer, then
// GCodeQueue::get_available_commands() runs the firmware's line assembler (line numbers N...,
// *checksums, comments, escapes, emergency parser) and enqueues complete commands. Each queued
// command is then split by GCodeParser::parse(), every parameter is read back, and the command is
// executed by GcodeSuite::process_parsed_command() if it is on the allowlist in host_io.h
// (mayhem_gcode_allowed(): the handlers that need no stepper ISR, heater thread, user or EEPROM
// file — settings, temperatures/fans set, reports, strings, SD file commands).
//
// Per-input state reset: the command ring, the serial line state (last_N, partial line), the
// MeatPack decoder and the captured TX are cleared, and the firmware state the allowed handlers
// change is restored (mayhem_reset_firmware()) before every input.
#include "host_io.h"

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
  mayhem_host_init();
  mayhem_reset_firmware();
  queue.clear();
  GCodeQueue::serial_state[0] = GCodeQueue::SerialState();
  usb_serial.receive_buffer.clear();
  mayhem_drain_tx();
  mayhem_host_tx().clear();

  size_t pos = 0;
  while (pos < size) {
    // Feed at most one line (or 64 bytes) per pass so the 128-byte TX ring never fills while the
    // queue reports an error (HalSerial::write() would otherwise spin forever).
    size_t n = 0;
    while (pos < size && n < 64) {
      const uint8_t c = data[pos++];
      usb_serial.receive_buffer.write(c);
      n++;
      if (c == '\n' || c == '\r') break;
    }
    queue.get_available_commands();
    mayhem_drain_tx();
    while (queue.ring_buffer.occupied()) {
      parser.parse(queue.ring_buffer.peek_next_command_string());
      mayhem_touch_params();
      mayhem_execute_parsed();
      queue.ring_buffer.advance_r();
    }
  }
  return 0;
}
