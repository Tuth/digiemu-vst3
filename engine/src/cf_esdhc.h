// M12b: the eSDHC controller and the eMMC (+Drive) behind it - a port of
// the upstream's emu/esdhc.py (digiemu-src 6f2d619), register for register.
//
// The controller (0xFC0CC000) keeps every register it owns up to date in
// guest memory, so ordinary reads need no hook. Hooks: a READ hook on SYSCTL
// (its self-clearing bits are cleared on read - a write hook runs before the
// store lands), WRITE hooks on XFERTYP (writing it issues the command) and
// DATPORT (the bus test's pattern), and SERQ (eDMA channel 59 armed for the
// command's bulk data). Bulk data moves through channel 59's TCD, as the
// SoC's eDMA would; the controller's own DMA is unused by this firmware.
//
// THE CARD: a backing image file opened READ-ONLY (memory-mapped), plus an
// in-memory overlay of written sectors and a list of erased ranges. The
// overlay is part of the machine's state (M12a), so it rides in the DAW
// project. M12i: flushToFile folds it into the file (as the upstream's
// card.flush() does) - only when the plugin says so (its write mode).
#pragma once
#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "cf_engine.h"

namespace cf {

class SdCard {
public:
    // The upstream's PART (emu/esdhc.py): the part-table row the firmware
    // recognises (manufacturer 0x11, "004GE0") and its SLC sector count.
    static constexpr uint32_t kSectorsSlc = 0x003B0000;

    SdCard();
    ~SdCard();
    // An empty path is the upstream's in-memory card (reads zero).
    bool open(const std::string& path, std::string* why);
    void close();
    const std::string& path() const { return path_; }
    uint64_t imageSize() const { return size_; }
    uint32_t blocks() const { return blocks_; }

    // -> the four response words (resp0..resp3).
    void command(uint32_t idx, uint32_t arg, uint32_t r[4]);
    uint32_t readWord(uint32_t idx, uint32_t pattern) const;
    // The data a data-read command hands back; false = none (upstream None).
    bool dataFor(uint32_t idx, uint32_t arg, uint64_t length,
                 std::vector<uint8_t>& out) const;
    void writeData(uint32_t idx, uint32_t arg, const uint8_t* p, size_t n);
    void erase(uint64_t lo, uint64_t hi);
    // Bytes [start, start+n) as the card reads them now.
    void readBytes(uint64_t start, uint8_t* out, size_t n) const;

    // M12a: the run-time state (cf_save.h); the overlay is saved separately.
    template <class A> void stateIo(A& a) {
        a(rca_); a(selected_); a(erase_lo_); a(erase_hi_); a(erased_);
    }
    std::map<uint64_t, std::array<uint8_t, 512>>& overlay() { return overlay_; }
    // M12d2: another card's writes (its overlay and erases), as the
    // upstream's card.flush() + reopen carries them from stage to stage.
    void carryWrites(const SdCard& o) { overlay_ = o.overlay_; erased_ = o.erased_; }
    // M12d3: what the upstream's Esdhc checkpoint restores of the card
    // (rca, selected, the overlay, the erases).
    void carryCheckpoint(const SdCard& o) {
        rca_ = o.rca_; selected_ = o.selected_; overlay_ = o.overlay_; erased_ = o.erased_;
    }
    const std::vector<std::pair<uint64_t, uint64_t>>& erased() const { return erased_; }
    // M12d3: the card's writes as a file, handed from stage to stage (the
    // sample write, the cold boot, the run): "DGCW1", u32 n + n x (u64 lo,
    // u64 hi) erases, u32 m + m x (u64 sector, 512 bytes), little-endian.
    // loadWrites REPLACES this card's overlay and erases.
    void saveWrites(std::vector<uint8_t>& out) const;
    bool loadWrites(const uint8_t* p, size_t n, std::string* why);
    uint64_t commands() const { return commands_; }
    // M12i: the overlay and the erases written INTO the card file (the
    // plugin's write mode - the card works as a real SD card; the user's choice,
    // 2026-12-04). The erases (zeros, up to the file's end) first, then the
    // overlay's sectors (a sector past the end grows the file); the card
    // reads the same before and after. -> false: the file could not be
    // written - the overlay and the erases stay (the reads stay right).
    // *sectors = the overlay's sectors written.
    bool flushToFile(std::string* why, uint64_t* sectors = nullptr);

private:
    bool remap(std::string* why);
    std::string path_;
    void* file_ = nullptr;      // HANDLE
    void* mapping_ = nullptr;   // HANDLE
    const uint8_t* view_ = nullptr;
    uint64_t size_ = 0;
    uint32_t blocks_ = kSectorsSlc;
    uint8_t ext_csd_[512] = {};
    uint32_t cid_[4] = {};
    uint32_t csd_[4] = {};
    uint32_t ocr_ = 0xC0FF8080;
    uint32_t rca_ = 0;
    bool selected_ = false;
    int64_t erase_lo_ = -1;     // CMD35, pending its CMD38 (-1 = none)
    int64_t erase_hi_ = -1;     // CMD36
    std::vector<std::pair<uint64_t, uint64_t>> erased_;   // [lo, hi), merged
    std::map<uint64_t, std::array<uint8_t, 512>> overlay_;   // by sector
    uint64_t commands_ = 0;
};

// The driver's addresses, from the firmware itself (findSdDriver).
struct SdDriver {
    uint32_t bringup = 0;   // sd_bringup
    uint32_t flag = 0;      // the driver struct's base (sd_flag)
    uint32_t status() const { return flag + 0x30; }
    uint32_t capacity() const { return flag + 0x24; }
    uint32_t cmdSem() const { return flag + 0x4C; }
    uint32_t dataSem() const { return flag + 0x44; }
    uint32_t dmaSem() const { return flag + 0x3C; }
};

// The upstream resolves sd_bringup by signature (emu/symbols.py); its five
// known builds (Digitone 1.44, Digitakt 1.53/1.54, Model:Cycles/Samples
// 1.13) all open the routine with the same bytes:
//   4fef ffe8  48d7 0c3c  42a7  76xx  4eb9 <call32>  4879 <pea32>  78x3  42b9 <flag32>
// and the flag is the clr.l operand 28 bytes in (the upstream's
// Operand('sd_bringup', at=28)). Exactly one match, or none is used.
bool findSdDriver(const uint8_t* main_os, size_t size, uint32_t load,
                  SdDriver* out, int* matches = nullptr);

class Esdhc {
public:
    static constexpr uint64_t kBase = 0xFC0CC000;
    static constexpr int kDmaChan = 59;

    Esdhc(Core& core, const SdDriver& drv) : core_(core), drv_(drv) {}
    SdCard& card() { return card_; }
    // write_reset: the registers' reset values (when the image does not
    // carry the controller's page - the upstream writes them before the
    // snapshot's pages land).
    bool install(bool write_reset);
    // The upstream's _reassert_capacity: the card's size back into the
    // driver's own word, if the snapshot carries another one.
    bool reassertCapacity(uint32_t* was);

    uint64_t commands() const { return commands_; }
    uint64_t dmaBytes() const { return dma_bytes_; }
    uint64_t memFailures() const { return mem_failures_; }
    uint32_t lastCommand() const { return last_idx_; }
    // A test log of every command (index, argument); off unless enabled.
    void enableLog(bool on) { log_on_ = on; }
    const std::vector<std::pair<uint32_t, uint32_t>>& log() const { return log_; }

    // M12d3: the upstream's Esdhc.restore_checkpoint_state - pattern, armed,
    // dma_bytes and the card's (the command log starts empty).
    void carryCheckpoint(const Esdhc& o) {
        pattern_ = o.pattern_; armed_ = o.armed_; dma_bytes_ = o.dma_bytes_;
        card_.carryCheckpoint(o.card_);
    }
    template <class A> void stateIo(A& a) {
        a(pattern_); a(armed_); a(dma_bytes_); a(commands_); a(last_idx_);
        a(mem_failures_);
        card_.stateIo(a);
    }

private:
    static void sysctl_read(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void xfertyp_write(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void datport_write(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void serq_write(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    void onXfertyp(int size, uint32_t value);

    uint32_t get(uint32_t off);
    void put(uint32_t off, uint32_t v);
    uint32_t rd32(uint64_t a);
    uint16_t rd16(uint64_t a);
    void wr32(uint64_t a, uint32_t v);
    void wr16(uint64_t a, uint16_t v);
    void post(uint32_t sem);
    uint64_t dmaSize();
    uint64_t dmaOut(const std::vector<uint8_t>& payload);
    void dmaIn(std::vector<uint8_t>& payload);

    Core& core_;
    SdDriver drv_;
    SdCard card_;
    uint32_t pattern_ = 0;
    int32_t armed_ = -1;        // the upstream's armed (None = -1)
    uint64_t dma_bytes_ = 0;
    uint64_t commands_ = 0;
    uint32_t last_idx_ = 0;
    uint64_t mem_failures_ = 0;
    bool log_on_ = false;
    std::vector<std::pair<uint32_t, uint32_t>> log_;
};

}  // namespace cf
