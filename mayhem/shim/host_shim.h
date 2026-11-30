// mayhem/shim/host_shim.h — force-included (-include) into every C++ TU of the host (HAL/LINUX)
// fuzz build. HAL/LINUX lacks two things the Anycubic touchscreen code needs on AVR:
//   * Arduino's `String` (used for two status-line buffers with .replace()).
//   * an LCD_SERIAL port (HAL/LINUX only defines MYSERIAL1 = usb_serial).
// Both are provided here as minimal in-memory stand-ins; no upstream file is modified.
#pragma once
#if defined(__cplusplus) && defined(__PLAT_LINUX__)
#include <string>
#include <cstdio>
#include <cstdint>
#include <cstddef>
#include <cctype>

// Arduino core helpers the touchscreen code uses that HAL/LINUX's Arduino.h lacks.
typedef bool boolean;
inline bool isPrintable(int c) { return isprint(c); }
inline void tone(int, unsigned int, unsigned long = 0) {}

class String {
  std::string s;
 public:
  String() {}
  String(const char *c) : s(c ? c : "") {}
  String(const std::string &o) : s(o) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(double v, int dec = 2) { char b[64]; snprintf(b, sizeof b, "%.*f", dec, v); s = b; }
  String(float v, int dec = 2) : String((double)v, dec) {}
  const char *c_str() const { return s.c_str(); }
  unsigned length() const { return (unsigned)s.size(); }
  void replace(const String &from, const String &to) {
    if (from.s.empty()) return;
    for (size_t p = 0; (p = s.find(from.s, p)) != std::string::npos; p += to.s.size())
      s.replace(p, from.s.size(), to.s);
  }
  String &operator=(const char *c) { s = c ? c : ""; return *this; }
  String &operator+=(const String &o) { s += o.s; return *this; }
};

// In-memory LCD (touchscreen) UART. The fuzz harness fills `rx`; everything the firmware
// sends to the panel is appended to `tx` (bounded) so a harness/test can inspect it.
class MayhemLcdSerial {
 public:
  const uint8_t *rx = nullptr;
  size_t rx_len = 0, rx_pos = 0;
  std::string tx;
  void begin(long) {}
  void feed(const uint8_t *d, size_t n) { rx = d; rx_len = n; rx_pos = 0; }
  int available() { return (int)(rx_len - rx_pos); }
  int read() { return rx_pos < rx_len ? rx[rx_pos++] : -1; }
  size_t write(uint8_t c) { if (tx.size() < (1u << 16)) tx.push_back((char)c); return 1; }
  size_t print(const char *str) { size_t n = 0; while (str && *str) n += write((uint8_t)*str++); return n; }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(long v) { char b[32]; snprintf(b, sizeof b, "%ld", v); return print(b); }
  size_t print(unsigned long v) { char b[32]; snprintf(b, sizeof b, "%lu", v); return print(b); }
  size_t print(int v) { return print((long)v); }
  size_t print(unsigned v) { return print((unsigned long)v); }
  size_t print(short v) { return print((long)v); }
  size_t print(unsigned short v) { return print((unsigned long)v); }
  size_t print(unsigned char v) { return print((unsigned long)v); }
  size_t print(double v, int dec = 2) { char b[64]; snprintf(b, sizeof b, "%.*f", dec, v); return print(b); }
  size_t print(float v, int dec = 2) { return print((double)v, dec); }
};
extern MayhemLcdSerial mayhem_lcd_serial;
#define LCD_SERIAL mayhem_lcd_serial
#endif
