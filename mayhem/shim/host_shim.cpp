// mayhem/shim/host_shim.cpp — hardware stand-ins for the host (HAL/LINUX) fuzz build.
#ifdef __PLAT_LINUX__
#include "../../Marlin/src/inc/MarlinConfig.h"

MayhemLcdSerial mayhem_lcd_serial;

// HAL/LINUX has no SPI bus. The SD card (Sd2Card) talks SPI: an idle bus (MISO high, 0xFF)
// is what real hardware reads with no card inserted, so card init fails cleanly.
void spiBegin() {}
void spiInit(uint8_t) {}
uint8_t spiRec() { return 0xFF; }
void spiRead(uint8_t *buf, uint16_t n) { memset(buf, 0xFF, n); }
void spiSend(uint8_t) {}
void spiSendBlock(uint8_t, const uint8_t *) {}
#endif

#ifdef __PLAT_LINUX__
#include "../../Marlin/src/gcode/gcode.h"
#if ENABLED(G26_MESH_VALIDATION)
// gcode/bedlevel/G26.cpp does not compile with clang 19 (a typedef'd anonymous struct with
// default member initializers is a hard error: -Wnon-c-typedef-for-linkage). G26 only draws a
// mesh-validation print pattern from already-parsed numeric parameters; it is excluded from the
// host build and answered as a no-op here so the G-code dispatcher still links.
void GcodeSuite::G26() {}
#endif
#endif
