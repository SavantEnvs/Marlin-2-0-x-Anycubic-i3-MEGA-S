// mayhem/harnesses/tft_state.h — per-input reset of the Anycubic touchscreen state (fuzz_tft,
// fuzz_sdcard).
//
// AnycubicTouchscreenClass keeps its menu flags (SpecialMenu, MMLMenu, FlowMenu, BLTouchMenu,
// LevelMenu), file selection, flow / z-offset buffers, mesh point, power-off flag and the TFT line
// assembler in private members, its print / pause state in private statics, and a few flags in
// file-scope globals of anycubic_touchscreen.cpp. Any panel command can change them, so the state
// Setup() leaves is captured once and copied back before every input:
//  * the object itself (copy assignment; members are plain arrays/scalars and the shim's String),
//  * the four class statics,
//  * the file-scope globals PowerInt, PowerTestFlag, Temp_Buf_*, ResumingFlag (only compiled with
//    POWER_OUTAGE_TEST, which this MEGA_S build does not enable),
//  * the file-static TFTcomment_mode, which only the firmware can reach: one empty line with an
//    empty line buffer (restored above) clears it, exactly as GetCommandFromTFT() does.
// The class is opened with `#define private public` for this header only (no upstream change).
#pragma once
#include "host_io.h"
#define private public
#include "../../Marlin/src/lcd/extui/knutwurst/anycubic_touchscreen.h"
#undef private

#if ENABLED(POWER_OUTAGE_TEST)
extern int           PowerInt;
extern unsigned char PowerTestFlag;
extern int           Temp_Buf_Extuder_Temperature;
extern int           Temp_Buf_Bed_Temperature;
extern unsigned char ResumingFlag;
#endif

struct MayhemTftSnapshot {
  AnycubicTouchscreenClass obj;
  AnycubicMediaPrintState  printState;
  AnycubicMediaPauseState  pauseState;
  uint32_t time_last_cyclic;
  uint8_t  delayed;
  int powerInt, tempE, tempB;
  unsigned char powerTest, resuming;
};

inline MayhemTftSnapshot &mayhem_tft_snapshot() { static MayhemTftSnapshot s; return s; }

// After mayhem_host_init(): Setup() once, then capture.
inline void mayhem_tft_init() {
  AnycubicTouchscreen.Setup();
  MayhemTftSnapshot &s = mayhem_tft_snapshot();
  s.obj              = AnycubicTouchscreen;
  s.printState       = AnycubicTouchscreenClass::mediaPrintingState;
  s.pauseState       = AnycubicTouchscreenClass::mediaPauseState;
  s.time_last_cyclic = AnycubicTouchscreenClass::time_last_cyclic_tft_command;
  s.delayed          = AnycubicTouchscreenClass::delayed_tft_command;
  #if ENABLED(POWER_OUTAGE_TEST)
    s.powerInt = PowerInt; s.tempE = Temp_Buf_Extuder_Temperature; s.tempB = Temp_Buf_Bed_Temperature;
    s.powerTest = PowerTestFlag; s.resuming = ResumingFlag;
  #endif
}

// Start of every input: firmware state first (its callbacks may touch the panel object), then the
// panel's own state, then clear TFTcomment_mode with one empty line.
inline void mayhem_tft_reset() {
  mayhem_reset_firmware();
  const MayhemTftSnapshot &s = mayhem_tft_snapshot();
  AnycubicTouchscreen = s.obj;
  AnycubicTouchscreenClass::mediaPrintingState           = s.printState;
  AnycubicTouchscreenClass::mediaPauseState              = s.pauseState;
  AnycubicTouchscreenClass::time_last_cyclic_tft_command = s.time_last_cyclic;
  AnycubicTouchscreenClass::delayed_tft_command          = s.delayed;
  #if ENABLED(POWER_OUTAGE_TEST)
    PowerInt = s.powerInt; Temp_Buf_Extuder_Temperature = s.tempE; Temp_Buf_Bed_Temperature = s.tempB;
    PowerTestFlag = s.powerTest; ResumingFlag = s.resuming;
  #endif
  static const uint8_t nl = '\n';
  mayhem_lcd_serial.feed(&nl, 1);
  AnycubicTouchscreen.GetCommandFromTFT();
  mayhem_lcd_serial.feed(nullptr, 0);
  mayhem_lcd_serial.tx.clear();
  queue.clear();
}

// A12 (kill) and A19 (quick_stop + synchronize, which waits for the stepper ISR this harness does
// not run) cannot return. Called before each byte is handed to the firmware: true if that byte
// would end the line now in the TFT line buffer and GetCommandFromTFT() would dispatch it as 12 or
// 19 — the same terminator test, the same strchr('A') and the same (int)strtod() as the firmware,
// on the firmware's own buffer. TFTcomment_mode is not visible here, so a line in comment mode
// (which the firmware does not dispatch) is treated as dispatched: rejects a few extra inputs, never
// lets a halting command through. The whole input is then rejected with -1.
inline bool mayhem_tft_would_halt(const uint8_t c) {
  AnycubicTouchscreenClass &t = AnycubicTouchscreen;
  if (t.TFTbuflen >= TFTBUFSIZE) return false;  // the firmware does not read the byte
  const int n = t.serial3_count;
  if (!(c == '\n' || c == '\r' || c == ':' || n >= TFT_MAX_CMD_SIZE - 1) || n == 0) return false;
  char line[TFT_MAX_CMD_SIZE + 1];
  memcpy(line, t.TFTcmdbuffer[t.TFTbufindw], n);
  line[n] = '\0';
  const char *a = strchr(line, 'A');
  if (!a) return false;
  const double v = strtod(a + 1, nullptr);  // (int) truncates: 12 and 19 are [12,13) and [19,20)
  return (v >= 12 && v < 13) || (v >= 19 && v < 20);
}
