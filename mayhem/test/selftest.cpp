// mayhem/test/selftest.cpp — known-answer tests for the host (HAL/LINUX) firmware build:
// host G-code line assembly + parsing, and the Anycubic touchscreen command protocol.
// Built by build.sh with normal flags; run by test.sh. Prints "PASS <name>"/"FAIL <name>".
#include "../harnesses/host_io.h"
#include "../../Marlin/src/lcd/extui/knutwurst/anycubic_touchscreen.h"
#include <cstdio>
#include <cmath>

static int passed = 0, failed = 0;
static void check(const char *name, bool ok, const std::string &got = "") {
  if (ok) { passed++; printf("PASS %s\n", name); }
  else { failed++; printf("FAIL %s (got: %s)\n", name, got.c_str()); }
}

// Send text over the host port (Marlin keeps the space before a stripped comment).
// Send text over the host port; return the queued commands, '|'-joined.
static std::string host_send(const char *text) {
  queue.clear();
  mayhem_drain_tx();
  mayhem_host_tx().clear();
  std::string out;
  for (const char *p = text; *p; p++) {
    usb_serial.receive_buffer.write(*p);
    if (*p == '\n') {
      queue.get_available_commands();
      mayhem_drain_tx();
      while (queue.ring_buffer.occupied()) {
        if (!out.empty()) out += "|";
        out += queue.ring_buffer.peek_next_command_string();
        queue.ring_buffer.advance_r();
      }
    }
  }
  return out;
}

static std::string tft_send(const char *text) {
  mayhem_lcd_serial.tx.clear();
  mayhem_lcd_serial.feed((const uint8_t *)text, strlen(text));
  for (int i = 0; i < 16; i++) { AnycubicTouchscreen.CommandScan(); queue.clear(); mayhem_drain_tx(); }
  mayhem_lcd_serial.feed(nullptr, 0);
  return mayhem_lcd_serial.tx;
}

int main() {
  mayhem_host_init(false);
  AnycubicTouchscreen.Setup();

  std::string q = host_send("G1 X10.5 Y-2 F3000 ; move\n");
  check("queue_strips_comment", q == "G1 X10.5 Y-2 F3000 ", q);

  char buf[MAX_CMD_SIZE];
  strcpy(buf, "G1 X10.5 Y-2 F3000");
  parser.parse(buf);
  check("parse_letter_code", parser.command_letter == 'G' && parser.codenum == 1);
  check("parse_float_param", parser.seenval('X') && fabs(parser.value_float() - 10.5f) < 1e-4);
  check("parse_negative_param", parser.seenval('Y') && fabs(parser.value_float() + 2.0f) < 1e-4);
  check("parse_long_param", parser.seenval('F') && parser.value_long() == 3000);
  check("parse_absent_param", !parser.seen('Z'));

  strcpy(buf, "M117 Hello World");
  parser.parse(buf);
  check("parse_string_arg", parser.command_letter == 'M' && parser.codenum == 117 &&
        parser.string_arg && std::string(parser.string_arg) == "Hello World");

  // N3 is not last_N+1 -> rejected with a line-number error, nothing queued.
  q = host_send("N3 G28*39\n");
  check("line_number_rejected", q.empty() && mayhem_host_tx().find("Line Number") != std::string::npos,
        q + " / " + mayhem_host_tx());
  // Valid N/checksum sequence: N0 M110*35 (checksum = XOR of the bytes before '*').
  q = host_send("N0 M110*35\n");
  check("checksum_accepted", q == "N0 M110*35", q + " / " + mayhem_host_tx());
  q = host_send("N1 G28*99\n");
  check("checksum_mismatch_rejected", q.empty() && mayhem_host_tx().find("checksum mismatch") != std::string::npos,
        q + " / " + mayhem_host_tx());

  std::string r = tft_send("A0\r\n");
  check("tft_A0_hotend_temp", r.find("A0V   0") != std::string::npos, r);
  r = tft_send("A2\r\n");
  check("tft_A2_bed_temp", r.find("A2V   0") != std::string::npos, r);
  r = tft_send("A5\r\n");
  check("tft_A5_position", r.find("A5V X: ") != std::string::npos, r);
  r = tft_send("A7\r\n");
  check("tft_A7_print_time", r.find("A7V") != std::string::npos, r);

  printf("SELFTEST passed=%d failed=%d\n", passed, failed);
  return failed ? 1 : 0;
}
