// M12d: the native cold boot, stage 1 - the upstream's emu/dspboot.run as
// emu/bootstrap.cold_boot drives it (fast=True, coverage=False, sdgate=True,
// esdhc=True), digiemu-src 6f2d619.
//
// From reset: the MAIN OS (section 3 of the .syx) loaded at 0x40000400, the
// flash (the .syx's container at 0x80000) answered by the flash_read HLE,
// the transport's completion semaphore satisfied at its pend, the depacker's
// runaway copy clamped, a vector-32 tick every 20000 idle-spin passes, the
// GPIO continuity loopback the SD bring-up checks for (emu/gpio.py SdGate),
// the eSDHC with the +Drive (read-only, the overlay takes the writes), the
// three forced status registers, the exceptions. Every address comes from
// the image (cf_symbols.h). Nothing else: no timers, no DSP, no panel -
// those are the intro's (stage 2).
//
// tools/coldboot_diff.py runs the upstream's dspboot.run counted to the same
// instruction counts and compares every mapped page and every register.
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "cf_engine.h"
#include "cf_esdhc.h"
#include "cf_symbols.h"

namespace cf {

class ColdBoot {
public:
    struct Options {
        std::string dll;      // the patched Unicorn
        std::string syx;      // the firmware
        std::string card;     // the +Drive image (read-only); "" = a blank card
        // M12d3: writes already on that card (SdCard::saveWrites, DGCW1) - the
        // format and the samples, as the upstream has them in the card file.
        std::vector<uint8_t> card_writes;
        bool sdgate = true;
        bool esdhc = true;
    };
    struct Stats {
        uint64_t spin = 0, kicks = 0, clamps = 0, reads = 0;
        uint64_t gate_sets = 0, gate_clears = 0, gate_senses = 0;
        int driven = 0;
        uint64_t tasks = 0;   // distinct task_create sites hit (the park rule)
    };

    ColdBoot();
    ~ColdBoot();
    bool create(const Options& o, std::string* why);
    // Counted: exactly `count` more guest instructions (fewer if a vector
    // has no handler: unhandledVector() then says which).
    bool run(uint64_t count, uint64_t* executed = nullptr);
    // emu/bootstrap.cold_boot's stop rule, in its counted form (the
    // upstream's path without the native block budget): run in chunks of
    // `chunk` instructions until one is mostly idle-spin passes (more than
    // chunk / idle_fraction) with no task created. -> the instructions run
    // when it parked, 0 if it never did within `limit` (or a vector had no
    // handler: core().unhandledVector()).
    uint64_t runToPark(uint64_t chunk = 10000000, uint64_t limit = 600000000,
                       uint64_t idle_fraction = 4);
    uint64_t executed() const { return done_; }

    Core& core() { return core_; }
    const Profile& profile() const { return prof_; }
    const Stats& stats() const { return st_; }
    Esdhc* esdhc() { return esdhc_.get(); }
    const std::vector<uint8_t>& mainOs() const { return img_; }
    const std::vector<uint8_t>& flash() const { return flash_; }
    // M14: the Digitone DSP's section 7 (empty on every other product)
    const std::vector<uint8_t>& section7() const { return s7_; }
    uint32_t entry() const { return entry_; }

    static constexpr uint32_t kMainLoad = 0x40000400;
    static constexpr int kTickVec = 32;
    static constexpr uint64_t kTickEvery = 20000;
    static constexpr uint32_t kDepackCap = 0x10000;

private:
    static void onFlashRead(uc_engine*, uint64_t, uint32_t, void*);
    static void onDepack(uc_engine*, uint64_t, uint32_t, void*);
    static void onPend(uc_engine*, uint64_t, uint32_t, void*);
    static void onTaskCreate(uc_engine*, uint64_t, uint32_t, void*);
    static void onHalt(uc_engine*, uint64_t, uint32_t, void*);
    static void onGateSet(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onGateClear(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onGateSense(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onForced(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);

    Core core_;
    Profile prof_;
    Stats st_;
    std::vector<uint8_t> img_, flash_, s7_;
    std::unique_ptr<Esdhc> esdhc_;
    uint32_t entry_ = 0, completion_sem_ = 0;
    struct Forced { ColdBoot* self; uint32_t addr, value; };
    std::vector<std::unique_ptr<Forced>> forced_;
    std::vector<uint64_t> task_sites_hit_;
    uint64_t done_ = 0;
};

}  // namespace cf
