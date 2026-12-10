// M12e: the native first boot, start to finish - the upstream's
// emu/bootstrap.first_run on the counted path (digiemu-src 6f2d619):
//
//   stage 1  cold_boot: the .syx's MAIN OS from reset to the counted park
//            (cf_coldboot.h)
//   stage 2  boot_to_ui: the intro in 20M chunks until the UI is up
//            (mainloop > 100, lit > 1200), at most 600M (cf_intro.h)
//   stage 3  settle_ui: 50M chunks until 120 untorn main-UI frames in a
//            row, at most 3G
//
// -> the settled machine as the DGNATIVE2 image the plugin boots, and the
// card's writes (SdCard::saveWrites) - the +Drive is opened read-only, so
// the first boot's own card work (INITIALIZING +DRIVE, the factory project
// and sounds) travels as writes, never into the file.
//
// coldboot_tool --intro/--settle is this same call with a chunk callback
// that dumps the state; tools/intro_diff.py and tools/firstboot_e2e.py
// compare that with the upstream at every chunk, and the image byte for byte.
#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace cf {

class IntroBoot;

class FirstBoot {
public:
    struct Options {
        std::string dll;        // the patched Unicorn
        std::string capstone;   // capstone.dll (semscan)
        std::string syx;        // the firmware
        std::string card;       // the +Drive image, read-only; "" = blank
        std::vector<uint8_t> card_writes;   // already on it (DGCW1)
        bool settle = true;     // stage 3 (else stop when the UI is up)
        uint64_t intro_budget = 600000000ull;
        uint64_t settle_budget = 3000000000ull;
    };
    // Called after stage 1 ('P', ib = the fresh intro, total = the park's
    // instruction count) and after every chunk ('T' intro, 'S' settle;
    // total = that stage's instructions so far). false = cancel.
    using ChunkFn = std::function<bool(char stage, IntroBoot& ib, uint64_t total, bool ok,
                                       const std::string& stop)>;

    // -> true when the machine settled (or with !settle, reached the UI).
    // image / card_writes may be null (not wanted). *why on failure.
    static bool run(const Options& o, std::vector<uint8_t>* image,
                    std::vector<uint8_t>* card_writes, const ChunkFn& chunk, std::string* why);
};

}  // namespace cf
