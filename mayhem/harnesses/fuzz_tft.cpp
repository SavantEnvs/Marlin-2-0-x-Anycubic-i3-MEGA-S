// mayhem/harnesses/fuzz_tft.cpp — Anycubic touchscreen UART protocol (LCD_SERIAL "A<n>" commands).
//
// The input is the byte stream the panel sends. It is served by the in-memory LCD_SERIAL
// (mayhem/shim/host_shim.h) and consumed by the firmware's own polling entry point,
// AnycubicTouchscreenClass::CommandScan() (ExtUI::onIdle), which assembles lines in
// GetCommandFromTFT() and dispatches A0..A50 + the special menu.
//
// Per-input state reset (tft_state.h): firmware settings, temperatures, fans, feedrate/flow,
// position and print timer (mayhem_reset_firmware()), then the touchscreen object, its statics and
// file-scope flags, restored to what Setup() left. After the input, empty lines are fed so a
// partial line is dispatched; G-code the panel injects into the command queue is discarded (it
// would be executed by the main loop, which is out of scope here).
#include "tft_state.h"

// One byte per CommandScan(): GetCommandFromTFT() reads everything available and may dispatch up
// to four lines per call; byte-wise delivery keeps it to at most one command per scan, so the
// motion a command queues can be discarded before the next one runs (mayhem_discard_motion()), and
// mayhem_tft_would_halt() sees each line just before the firmware dispatches it.
static bool scan_bytes(const uint8_t *data, size_t size) {
  for (size_t i = 0; i < size; i++) {
    if (mayhem_tft_would_halt(data[i])) return false;
    mayhem_lcd_serial.feed(data + i, 1);
    AnycubicTouchscreen.CommandScan();
    queue.clear();
    queue.injected_commands_P = nullptr;
    queue.injected_commands[0] = '\0';
    mayhem_discard_motion();
  }
  mayhem_lcd_serial.feed(nullptr, 0);
  return true;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
  static bool init = false;
  if (!init) {
    init = true;
    mayhem_host_init();
    mayhem_tft_init();
  }
  mayhem_tft_reset();
  // A line that would dispatch A12 (kill) or A19 (stop steppers, never returns without the stepper
  // ISR) rejects the input (see mayhem_tft_would_halt()); everything before it has run.
  static const uint8_t flush[] = "\n\n\n\n\n\n";
  if (!scan_bytes(data, size) || !scan_bytes(flush, sizeof flush - 1)) return -1;
  return 0;
}
