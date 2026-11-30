// mayhem/harnesses/fuzz_sdcard.cpp — SD card image (FAT16/FAT32 volume, directory entries with long
// file names, G-code file contents), driven through the touchscreen like a user would.
//
// The input is the raw card image, served block-by-block by an in-memory DiskIODriver installed
// with CardReader::changeMedia() (the firmware's own media-driver switch). Per input:
//   1. CardReader::mount()  -> SdVolume::init (MBR / boot sector / FAT geometry), root dir open.
//   2. For the first regular files, the panel commands "A13 <name>" (select) and "A14" (print) go
//      through AnycubicTouchscreenClass::CommandScan(); the M23/M24 the firmware queues for that are
//      executed, then GCodeQueue::get_available_commands() streams the G-code file off the card,
//      GCodeParser::parse() splits every line and the allowlisted handlers run
//      (mayhem_execute_parsed(), host_io.h; motion needs the stepper/heater threads a run-once
//      harness does not have).
//   3. The panel lists the card ("A8 S0", "A8 S4": RenderCurrentFileList / RenderCurrentFolder).
// State reset: before each input the firmware and touchscreen state is restored (tft_state.h:
// mayhem_tft_reset()); after it the print is aborted, the card released, queue and TX buffers
// cleared. The image copy is per input, so writes the firmware makes to the card never carry over.
// A file name that would make the panel line dispatch A12/A19 rejects the input (-1), as in fuzz_tft.
#include "host_io.h"
#include "../../Marlin/src/sd/cardreader.h"
#include "../../Marlin/src/gcode/gcode.h"
#include "../../Marlin/src/lcd/extui/ui_api.h"
#include "tft_state.h"
#include <vector>

class RamDisk : public DiskIODriver {
 public:
  std::vector<uint8_t> img;
  uint32_t cur = 0;
  bool init(const uint8_t, const pin_t) override { return true; }
  bool readCSD(csd_t *const) override { return false; }
  bool readBlock(const uint32_t block, uint8_t *const dst) override {
    const uint64_t off = (uint64_t)block * 512;
    memset(dst, 0, 512);
    if (off < img.size()) memcpy(dst, img.data() + off, std::min<uint64_t>(512, img.size() - off));
    return true;
  }
  bool writeBlock(const uint32_t block, const uint8_t *const src) override {
    const uint64_t off = (uint64_t)block * 512;
    if (off < img.size()) memcpy(img.data() + off, src, std::min<uint64_t>(512, img.size() - off));
    return true;
  }
  bool readStart(const uint32_t block) override { cur = block; return true; }
  bool readData(uint8_t *const dst) override { return readBlock(cur++, dst); }
  bool readStop() override { return true; }
  bool writeStart(const uint32_t block, const uint32_t) override { cur = block; return true; }
  bool writeData(const uint8_t *src) override { return writeBlock(cur++, src); }
  bool writeStop() override { return true; }
  // The image only holds the blocks the volume uses; the card is as large as its FAT says
  // (absent blocks read as zero, like a freshly erased card).
  uint32_t cardSize() override { return 1UL << 22; }
  bool isReady() override { return true; }
  void idle() override {}
};
static RamDisk disk;

static void drain_queue(const bool run_sd_start) {
  // A14 -> ExtUI::printFile() -> CardReader::openAndPrintFile() injects "M23 <name>\nM24": run
  // exactly those (open the selected file, start the SD print); nothing else is executed.
  queue.injected_commands_P = nullptr;
  for (int i = 0; run_sd_start && i < 2 && (!strncmp(queue.injected_commands, "M23 ", 4) ||
                                            !strncmp(queue.injected_commands, "M24", 3)); i++)
    queue.advance();
  while (queue.ring_buffer.occupied()) {
    parser.parse(queue.ring_buffer.peek_next_command_string());
    mayhem_touch_params();
    mayhem_execute_parsed();
    queue.ring_buffer.advance_r();
  }
  queue.injected_commands_P = nullptr;
  queue.injected_commands[0] = '\0';
  mayhem_drain_tx();
}

static bool tft(const char *line) {
  for (const char *p = line; *p; p++) {  // byte-wise, as in fuzz_tft.cpp
    if (mayhem_tft_would_halt((uint8_t)*p)) return false;
    mayhem_lcd_serial.feed((const uint8_t *)p, 1);
    AnycubicTouchscreen.CommandScan();
    drain_queue(true);
    mayhem_discard_motion();
  }
  for (int i = 0; i < 4; i++) { AnycubicTouchscreen.CommandScan(); drain_queue(true); }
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
  queue.clear();
  mayhem_lcd_serial.tx.clear();
  disk.img.assign(data, data + size);
  card.release();
  card.changeMedia(&disk);
  card.mount();
  bool halted = false;
  if (card.isMounted()) {
    ExtUI::FileList files;
    const uint16_t n = files.count();
    char name[TFT_MAX_CMD_SIZE];
    for (uint16_t i = 0, printed = 0; i < n && printed < 2; i++) {
      files.seek(i, false);
      if (files.isDir()) continue;
      printed++;
      snprintf(name, sizeof name, "A13 %s\r\n", files.shortFilename());
      if (!tft(name)) { halted = true; break; }
      tft("A14\r\n");
      for (int k = 0; k < 256 && card.isFileOpen(); k++) {
        queue.get_available_commands();
        drain_queue(false);
      }
      if (card.isFileOpen()) card.abortFilePrintNow();
      card.cdroot();
      queue.clear();
    }
    if (!halted) {
      tft("A8 S0\r\n");
      tft("A8 S4\r\n");
    }
  }
  if (card.isFileOpen()) card.abortFilePrintNow();
  card.release();
  queue.clear();
  mayhem_drain_tx();
  return halted ? -1 : 0;
}
