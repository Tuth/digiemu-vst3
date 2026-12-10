// THE HEADLESS's MACHINE's IMPLEMENTATION (Phase 11ch) - **THE **WIRING
// **AND **THE **RUN's LOOP, **MOVED **VERBATIM **OUT **OF **THE
// HARNESS** (THE **DIAGNOSTIC's CLI) **SO **THE **LIBRARY **CARRIES **NO
// INSTRUMENT's CODE **AND **THE **VST3's WRAPPER **CAN **LINK **IT.**

#include "cf_machine.h"
#include "cf_softfloat.h"
#include "cf_save.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace cf {


namespace {

bool read_all(const char* path, std::vector<uint8_t>& out) {
    FILE* f = fopen(path, "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    out.resize(n > 0 ? (size_t)n : 0);
    const size_t got = out.empty() ? 0 : fread(out.data(), 1, out.size(), f);
    fclose(f);
    return got == out.size();
}

struct Reader {
    const uint8_t* p = nullptr;
    size_t left = 0;
    bool ok = true;
    template <typename T>
    T get() {
        T v = T();
        if (left < sizeof(T)) { ok = false; return v; }
        memcpy(&v, p, sizeof(T));
        p += sizeof(T);
        left -= sizeof(T);
        return v;
    }
    const uint8_t* bytes(size_t n) {
        if (left < n) { ok = false; return nullptr; }
        const uint8_t* b = p;
        p += n;
        left -= n;
        return b;
    }
};

bool parse_image(const std::vector<uint8_t>& raw, const char* path, Image& img);

bool load_image(const char* path, Image& img) {
    std::vector<uint8_t> raw;
    if (!read_all(path, raw)) {
        printf("cannot read %s\n", path);
        return false;
    }
    return parse_image(raw, path, img);
}

bool parse_image(const std::vector<uint8_t>& raw, const char* path, Image& img) {
    if (raw.size() < 17 || memcmp(raw.data(), "DGNATIVE2", 9) != 0) {
        printf("%s is not a native boot image\n", path);
        return false;
    }
    Reader r{raw.data() + 9, raw.size() - 9};
    img.cores = r.get<uint32_t>();
    img.pages = r.get<uint32_t>();
    // THE TIMERS' SECTION: THE MAGIC, THE COUNT, THE DOUBLES.
    {
        const uint8_t* magic = r.bytes(4);
        if (magic && memcmp(magic, "DGTM", 4) == 0) {
            const uint32_t n = r.get<uint32_t>();
            for (uint32_t i = 0; i < n && i < 8; i++)
                img.timers[i] = r.get<double>();
            img.timers_count = (int)n;
        }
    }
    for (uint32_t c = 0; c < img.cores && r.ok; c++) {
        Image::Core core;
        const uint32_t nr = r.get<uint32_t>();
        const uint32_t np = r.get<uint32_t>();
        const uint32_t nreg = r.get<uint32_t>();
        const uint32_t nmmio = r.get<uint32_t>();
        const uint32_t nctl = r.get<uint32_t>();
        for (uint32_t i = 0; i < nr && r.ok; i++) {
            const uint64_t base = r.get<uint64_t>();
            const uint64_t size = r.get<uint64_t>();
            core.ranges.push_back({base, size});
        }
        for (uint32_t i = 0; i < np && r.ok; i++) {
            const uint64_t base = r.get<uint64_t>();
            const uint8_t* data = r.bytes(0x100000);
            if (!data) break;
            core.pages.push_back({base, std::vector<uint8_t>(data, data + 0x100000)});
        }
        for (uint32_t i = 0; i < nreg && r.ok; i++) {
            const uint32_t id = r.get<uint32_t>();
            const uint64_t val = r.get<uint64_t>();
            core.regs.push_back({id, val});
        }
        for (uint32_t i = 0; i < nmmio && r.ok; i++) {
            const uint64_t addr = r.get<uint64_t>();
            const uint32_t val = r.get<uint32_t>();
            core.mmio.push_back({addr, val});
        }
        for (uint32_t i = 0; i < nctl && r.ok; i++) {
            const uint32_t rc = r.get<uint32_t>();
            const uint32_t val = r.get<uint32_t>();
            core.ctl.push_back({rc, val});
        }
        img.core.push_back(std::move(core));
    }
    if (r.ok && r.left >= 8 && memcmp(r.p, "DGTX", 4) == 0) {   // M12b
        r.bytes(4);
        img.tx_pending = (int)r.get<uint32_t>();
    }
    if (!r.ok) {
        printf("the native boot image is truncated\n");
        return false;
    }
    return true;
}

// The MOVEC sites in the loaded image: the upstream emulates them in a code
// hook because Unicorn crashes on them (emu/harness.py). The patched
// Unicorn has the ColdFire ISA_A+ feature set, so this only COUNTS them:
// if the guest reaches one and Unicorn handles it, the run continues.
uint32_t count_movec(const Image::Core& core) {
    uint32_t n = 0;
    for (const auto& page : core.pages) {
        for (size_t off = 0; off + 1 < page.second.size(); off += 2) {
            const uint16_t w = (uint16_t)((page.second[off] << 8) |
                                          page.second[off + 1]);
            if (w == 0x4E7A || w == 0x4E7B) n++;
        }
    }
    return n;
}

}  // namespace

// The panel input: the upstream's own mechanism (emu/panelin.py:54-70).
// The bytes go into the UART8 receive ring, the eDMA 34's DADDR
// advances with the hardware's modulo, and the RX vector (154) is
// raised so the firmware's own ISR drains the ring.
//
// MEASURED (tools/digitone_panel.py, the Digitone OS 1.44):
//   the ring's base 0x4BC0A000, the eDMA 34's DADDR 0xFC045450,
//   the ring's mask 0x3FF, the RX vector 154,
//   the PLAY  (the code 11): the channel 3 the bit 2 -> 23 04 / 23 00
//   the TRIG 1 (the code 26): the channel 3 the bit 1 -> 23 02 / 23 00
//
// WITHOUT THIS THE NATIVE ENGINE NEVER PLAYS: the golden WAV
// (work/dn1/phase1.wav) was made with the PLAY and the TRIG 1 pressed
// (tools/phase1_boot_audio.py:122-135), and with no trig there is no
// sound and the parameter blocks never change.
static constexpr uint64_t kPanelRing = 0x4BC0A000;
// The uart8 globals block (the Digitone OS 1.44, measured by
// tools/digitone_panel.py): the ring pointer's cell, the consume index
// and the receive callback's pointer.
static constexpr uint64_t kUart8RingPtr = 0x405285F0;
static constexpr uint64_t kUart8ConsumeIdx = 0x40528610;
static constexpr uint64_t kTcd34Daddr = 0xFC045450;
static constexpr uint32_t kPanelRingMask = 0x3FF;
static constexpr uint16_t kPanelRxVector = 154;

// THE **MIDI's INPUT (THE **VST3's **MIDI **IN, **PHASE M4**):
//
// **THE **UPSTREAM's **OWN's WORDS** (emu/midi.py:1-14):
//
//   "The MIDI IN jack of a Digitakt or Digitone mk1 is UART9
//    (0xEC074000; both builds program its baud divisor to 132, 31250 baud
//    at the 132 MHz bus clock). **The firmware never reads UART9's
//    receive register itself: eDMA channel 36 moves each byte into a 32 KB
//    ring (TCD36's DMOD is 15), and channel 36's completion interrupt,
//    vector 156, drains the ring from its own read index up to TCD36's
//    DADDR and hands each byte to the MIDI parser.** It is the panel link's
//    mechanism on UART8 / channel 34 / vector 154 again (emu/panelin.py),
//    so it is fed the same way: **write the bytes where DADDR points,
//    advance DADDR modulo the ring, raise vector 156**."
//
// **=>** **THE **MIDI's PATH **IS **THE **PANEL's PATH **WITH **ANOTHER's
// **CHANNEL **AND **VECTOR** - **AND **THE **NATIVE **HAD **NONE **OF
// **IT** (THE **PANEL's **EVENTS **WERE **COUNTED **AND **DROPPED**).
//
// **THE **RING's SIZE **IS **NOT **HARDCODED**: **THE **UPSTREAM's `feed()`
// **READS **TCD36's **ATTR **AND **TAKES **THE **SIZE **FROM **IT**
// (**`size = 1 << ((attr >> 3) & 0x1F)`**) - **THE **DMOD's FIELD**.
static constexpr uint64_t kTcd36 = 0xFC045000 + 36 * 0x20;
static constexpr uint64_t kTcd36Attr = kTcd36 + 0x04;
static constexpr uint64_t kTcd36Daddr = kTcd36 + 0x10;
static constexpr uint16_t kMidiRxVector = 156;

static uint32_t be32of(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static void put32be(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);    p[3] = (uint8_t)v;
}

Machine::Machine() {
    // THE **CORES **SHARE **THE **MACHINE's **STATE** (THE **CLOCK **AND **THE
    // **COUNTERS**). **THE **MACHINE's **CTOR's BODY **RUNS **AFTER **THE
    // **MEMBER's INITIALISERS** - **AND **THE **PERIPHERALS **ONLY **STORE
    // **THE **POINTER** - **SO **THIS **IS **THE **RIGHT's PLACE.**
    cores_[0].setState(&state_);
    cores_[1].setState(&state_);
}
Machine::~Machine() = default;

// THE RAISE's THUNK: **THE **CALLBACK's DISPATCH. **THE **CONTEXT **IS **THE
// **MACHINE's OWN **POINTER** (PER-INSTANCE** - **THE **OLD's FILE-SCOPE's
// POINTER **WOULD **HAVE **BEEN **SHARED **BY **TWO's INSTANCES**).
void Machine::raise_thunk(uint16_t vec, int level, uint32_t sr, void* ctx) {
    Machine* m = static_cast<Machine*>(ctx);
    if (m && m->raise_cb_)
        m->raise_cb_(vec, level, sr, m->executed_main_);
}

// THE LOG: THE LIBRARY'S OWN MESSAGES, ROUTED OUT. **NO **PRINTF **HERE**
// (THE **VST3's WRAPPER **DECIDES **WHERE **THEY **GO** - **AND **THE
// **PRODUCTION's BUILD **CAN **DROP **THEM **ENTIRELY**).
void Machine::logf(const char* fmt, ...) {
    if (!log_cb_) return;
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    log_cb_(std::string(buf));
}

// THE MACHINE's CONSTRUCTION: THE IMAGE, THE TWO's CORES, THE SHARED's
// WINDOW, THE PERIPHERALS AND THE PANEL's INPUT.
bool Machine::create(const Options& o) {
    uint64_t budget = o.budget, ms = o.ms, quantum = o.quantum;
    bool sr_last = o.sr_last;
    // THE **SPEED's OPTIONS (THE **M5**): **THE **VALUE **IS **CARRIED **FROM
    // **THE **LIVE's BRANCH **TO **THE **CREATE's LOOP** (**WHERE **THE
    // **CORES **HAVE **AN **ENGINE**).
    uint32_t speed_options = 0;
    // THE DIAGNOSTIC's MODE: **THE **LINK's **FOUR's PHASE's HOOKs **ARE
    // **ONLY **INSTALLED **WHEN **THE **CALLER **ASKS.**
    link_.setDiagnosticMode(o.diagnostic);
    ssi_.setDiagnosticMode(o.diagnostic);
    // THE **DIAGNOSTIC's MODE **IS **A **WHOLE-ENGINE's MODE** (cf_state.h).
    state_.diagnostic_mode = o.diagnostic;
    // THE **CLOCK's RATE (THE **M3's LEVER**): **THE **UPSTREAM's LIVE
    // **MODE **RUNS **THE **GUEST **AT **18.72 **MHz** (emu/gui.py's
    // post_intro_ips) - **THE **BIT-EXACT's GATE **STAYS **AT **64 **MHz**,
    // **AND **THE **RATE **IS **THE **CALLER's **DECISION.**
    ips_ = o.ips;
    timers_.setIps(o.ips);
    ssi_.setIps(o.ips);
    // THE **THREADED's DSP** (THE **LIVE-MODE's FEATURE** - **THE
    // **SEQUENTIAL's PATH **IS **THE **BIT-EXACT's ONE**).
    if (o.threaded_dsp) {
        // THE **THREADED's MODE: **THE **DSP's CORE **BELONGS **TO **THE
        // **WORKER** - **THE **SCHEDULER **MUST **NOT **STEP **IT**.
        sched_.setThreadedDsp(true);
        link_.startThread();
    }
    // THE **LIVE's MODE (THE **M5's THREE's LEVERS** - **THE **UPSTREAM's
    // **LIVE's MODE**, emu/longrun.py's **`fast`** **+ **`fast_idle`** **+
    // **emu/native.py's **`enable_options`**).
    //
    // **1. THE **SPEED's OPTIONS (emu/native.py): **`NATIVE_RTE` **| **
    // **`NO_MEM_EXIT`** **| **`NO_HOOK_PC_SYNC`** (= **7**). **MEASURED
    // **(THE **TCG's HARNESS**, **THE **SAME's DLL**): **184.69 **-> **
    // **193.07 **Minstr/s**.
    // **2. THE **FAST's STEPPER (emu/longrun.py:953-957): **THE **CORE
    // **RUNS **BY **BLOCKs** - **THE **`emu_start`** **CALL's FIXED's
    // **OVERHEAD **IS **THE **WHOLE's PROBLEM** (MEASURED: **43,749
    // **CALLs/s **x **40.57 **µs**).
    // **3. THE **FAST's IDLE (emu/longrun.py:482-493): **THE **STEP **ENDS
    // **AT **THE **SPIN** **AND **THE **CLOCK **JUMPS **TO **THE **NEXT's
    // **DEADLINE**.
    if (getenv("CF_BOOT_TRACE")) {
        printf("[boot-trace] the machine's create: the live %d the threaded %d\n",
               (int)o.live_mode, (int)o.threaded_dsp);
        fflush(stdout);
    }
    if (!o.script_panel) panel_done_ = 3;   // no golden presses (the plugin)
    script_play_ch_ = o.script_play_ch;
    script_play_mask_ = o.script_play_mask;
    script_trig_ch_ = o.script_trig_ch;
    script_trig_mask_ = o.script_trig_mask;
    if (o.live_mode) {
        // THE **SPEED's OPTIONS (THE **VALUE**): **IT **IS **APPLIED **AFTER
        // **THE **CORES **ARE **CREATED** (**THE **MOVE** - **THE **M5's
        // **CRASH's FIX**).
        speed_options = 1 | 2 | 4;   // NATIVE_RTE | NO_MEM_EXIT | NO_HOOK_PC_SYNC
        if (const char* so = getenv("CF_SPEED_OPTS")) speed_options = (uint32_t)atoi(so);   // bisect

        // THE **SPEED's OPTIONS's **MOVE (THE **M5's **CRASH's FIX**):
        //
        // **THE **BUG: **THE **LIVE's BRANCH **RAN **BEFORE **THE **CORES's
        // **CREATE** (**THE **ORDER: **THE **LIVE's BRANCH **AT **2564**, **THE
        // **`loadApi`** **AT **4391**, **THE **`.create()`** **AT **6423**) - **SO
        // **`cores_[i].enableSpeedOptions(kSpeed)`** **RAN **ON **A **CORE
        // **WITH **NO **API** **AND **NO **ENGINE**.
        //
        // **THE **CRASH: **`g_api`** **IS **A **FILE-SCOPE's GLOBAL** - **SO
        // **THE **FIRST's INSTANCE **FOUND **IT **EMPTY** (**THE **GUARD's
        // **`if (!g_api.digikit_options_supported ...)`** **RETURNED **FALSE**
        // **AND **THE **BOOT **CONTINUED**) - **BUT **THE **SECOND's INSTANCE
        // **FOUND **THE **GLOBAL's FUNCTION's POINTERS **POPULATED**
        // (**FROM **THE **FIRST's **`loadApi`**) **AND **CALLED
        // **`uc_digikit_set_options(nullptr, options)`** - **=>** **THE
        // **PATCHED's DLL **DEREFERENCES **A **NULL's ENGINE** - **=>** **THE
        // **SEGFAULT** (**EXIT **139**).
        //
        // **=>** **THE **SPEED's OPTIONS **ARE **NOW **APPLIED **AFTER **THE
        // **CORES **EXIST** (**BELOW**, **RIGHT **AFTER **THE **CREATE**).
        // **AND** **`enableSpeedOptions`** **GUARDS **ON **`uc_`** (**SO **A
        // **CORE **WITHOUT **AN **ENGINE **CAN **NEVER **REACH **THE **DLL**).
        sched_.setFastStepper(getenv("CF_NO_FAST_STEPPER") == nullptr);
        idle_.setFastIdle(getenv("CF_NO_FAST_IDLE") == nullptr);
        link_.setFastMode(getenv("CF_NO_FAST_LINK") == nullptr);
        // THE **THREADED's DSP's A/B (THE **MEASUREMENT's CHANNEL**): **THE
        // **LIVE's MODE **WITHOUT **THE **THREADED's DSP** (THE **RENDER
        // **RUNS **INLINE** - **THE **COUNTED's SHAPE **WITH **THE **FAST's
        // **STEPPER**).

        logf("[boot] the LIVE's MODE: the fast's stepper and the fast's idle "
               "are on\n");
    }
    std::string image_path = o.snapshot;
    std::string dll = o.dll;
    Image& img = img_;
    if (o.image ? !parse_image(*o.image, image_path.c_str(), img)
                : !load_image(image_path.c_str(), img))
        return false;
    // One ColdFire (Digitakt mk1, Model:Cycles/Samples) or two (Digitone mk1,
    // whose second CPU - the firmware's "DSP" - renders the FM voices).
    has_dsp_ = img.core.size() >= 2;
    softfloat_ = o.softfloat;
    link_.setHasDsp(has_dsp_);
    if (!has_dsp_ && o.threaded_dsp) {        // nothing to run on a thread
        link_.stopThread();
        sched_.setThreadedDsp(false);
    }
    // A one-ColdFire machine renders its voices on the main CPU, and that
    // render (Digitakt mk1: ~83k exact instructions per 42.7k-instruction
    // period at 64M/s) only fits upstream's clock: its Session counts BLOCK
    // ENTRIES x 3.87 (emu/longrun.py _FastStepper), never instructions.
    // Counted exactly, the render never ends and the sequencer never runs -
    // so these always step the upstream way, offline bounces included. The
    // output is bit-identical to the oracle (measured M10b). The Digitone's
    // counted (golden) mode is untouched.
    if (!has_dsp_ && !o.live_mode && getenv("CF_FORCE_COUNTED") == nullptr) {
        sched_.setFastStepper(true);
        idle_.setFastIdle(true);
        logf("[boot] one ColdFire: the block-budget stepper (upstream's clock)\n");
    }
    if (getenv("CF_BOOT_TRACE")) {
        printf("[boot-trace] the image: the cores %u the pages %u\n", img.cores,
               img.pages);
        fflush(stdout);
    }
    logf("[boot] the native boot image: %u cores, %u pages\n", img.cores,
           img.pages);

    Core* cores = cores_;
    if (!cores[0].loadApi(dll)) {
        logf("%s\n", cores[0].error().c_str());
        return false;
    }
    logf("[boot] the API: %s\n", dll.c_str());

    // The shared dsplink RAM: ONE host buffer, mapped into BOTH engines at
    // their own window addresses (the upstream, emu/dsplink.py:307 and :325):
    //
    //     m.uc.mem_map_ptr(WINDOW,     PAGE, UC_PROT_ALL, addressof(buf))
    //     d.uc.mem_map_ptr(DSP_WINDOW, PAGE, UC_PROT_ALL, addressof(buf))
    //
    // WINDOW = 0x10000000 (the main CPU's FlexBus side), DSP_WINDOW = 0x0
    // (the DSP's CS0). The main CPU's offset X and the DSP's offset X are
    // the same bytes - that is how the two cores exchange the voice data.
    //
    // Measured (engine/src/shm_test.cpp): the patched TCG DOES serve a
    // uc_mem_map_ptr region to the guest, the two engines DO share one
    // host buffer, the guest's writes DO reach the host buffer and the
    // engine's own uc_mem_write into the region DOES land in the host
    // buffer (so the snapshot restore fills the shared window through this
    // mapping, exactly as the upstream's comment says).
    shared_ram_.assign(cf::kPageSize, 0);
    std::vector<uint8_t>& shared_ram = shared_ram_;
    const uint64_t kSharedMain = 0x10000000;
    const uint64_t kSharedDsp = 0x00000000;
    // The ColdFire's slave space: the main core's window onto the DSP's
    // SRAM. The firmware writes the eDMA channel 47's destination there
    // (measured: 0x04040010), and the image has no such page - so the
    // transfer was writing into the void. The upstream models no slave
    // space at all (emu/boot.py:59 lists 0, 0x40000000, 0x80000000,
    // 0xfc000000 and 0xec000000), and its eDMA refuses the transfer; the
    // native engine gives the page, so the firmware's own write lands.
    const uint64_t kSlaveSpace = 0x04000000;

    uint64_t movec_sites = 0;
    for (size_t c = 0; c < img.core.size() && c < 2; c++) {
        const Image::Core& src = img.core[c];
        cf::Core& core = cores[c];
        if (!core.create(c == 0 ? "main" : "dsp")) {
            logf("%s\n", core.error().c_str());
            return false;
        }
        // THE **SPEED's OPTIONS (THE **M5's **CRASH's FIX** - **THE **MOVE):
        // **THE **LIVE's MODE's **SPEED's OPTIONS **ARE **NOW **APPLIED
        // **HERE** - **AFTER **THE **CORE **HAS **AN **ENGINE** - **NOT **IN
        // **THE **LIVE's BRANCH **BEFORE **THE **CREATE** (**WHERE **THE
        // **NULL's ENGINE **REACHED **THE **PATCHED's DLL** - **THE
        // **SEGFAULT**).
        // Each core right after its own create: the old loop ran at core 0's
        // create and also asked core 1, which had no engine yet ("no
        // engine"), so the DSP - 57% of an in-line run - never had them
        // (M11c). CF_SPEED_MAIN_ONLY=1 restores that for the A/B.
        const bool speed_this = c == 0 || getenv("CF_SPEED_MAIN_ONLY") == nullptr;
        if (o.live_mode && speed_this) {
            if (!core.enableSpeedOptions(speed_options)) {
                logf("[boot] the speed's options failed on core %zu: %s\n", c,
                     core.error().c_str());
            }
            logf("[boot] the LIVE's MODE: core %zu the speed's options %u (the "
                   "DLL's supported %u)\n", c, speed_options,
                 core.speedOptionsSupported());
        }
        // The memory first, then the registers.
        for (const auto& range : src.ranges) {
            // The shared window is NOT mapped as ordinary RAM: it is the
            // shared buffer, mapped at the engine's own window address.
            const uint64_t window = (c == 0) ? kSharedMain : kSharedDsp;
            if (range.first == window) {
                if (!core.mapPtr(window, (size_t)range.second,
                                 shared_ram.data())) {
                    logf("the shared map of 0x%llX failed: %s\n",
                           (unsigned long long)window, core.error().c_str());
                    return false;
                }
                continue;
            }
            if (!core.map(range.first, (size_t)range.second)) {
                logf("the map of 0x%llX failed: %s\n",
                       (unsigned long long)range.first,
                       core.error().c_str());
                return false;
            }
        }
        // The slave space: the main core's window onto the DSP's SRAM. The
        // firmware writes the eDMA channel 47's destination there
        // (measured: 0x04040010) and the image carries no such page, so
        // the transfer was writing into the void.
        if (c == 0) {
            bool has_slave = false;
            for (const auto& range : src.ranges) {
                if (range.first == kSlaveSpace) has_slave = true;
            }
            if (!has_slave) {
                if (!core.map(kSlaveSpace, cf::kPageSize)) {
                    logf("the slave space map of 0x%llX failed: %s\n",
                           (unsigned long long)kSlaveSpace,
                           core.error().c_str());
                    return false;
                }
                logf("[boot] the slave space (0x%llX) is mapped for the "
                       "main CPU\n", (unsigned long long)kSlaveSpace);
            }
        }
        // The DSP's window is not in the snapshot's range list (the
        // upstream's DSP state excludes it: emu/dsplink.py:647 - "mapped=
        // sorted(b for b in d.mapped if b != DSP_WINDOW)"), so it is
        // mapped here.
        if (c == 1) {
            bool has_window = false;
            for (const auto& range : src.ranges) {
                if (range.first == kSharedDsp) has_window = true;
            }
            if (!has_window) {
                if (!core.mapPtr(kSharedDsp, cf::kPageSize,
                                 shared_ram.data())) {
                    logf("the shared map of 0x%llX failed: %s\n",
                           (unsigned long long)kSharedDsp,
                           core.error().c_str());
                    return false;
                }
            }
        }
        for (const auto& page : src.pages) {
            if (!core.write(page.first, page.second.data(), page.second.size())) {
                logf("the write of 0x%llX failed: %s\n",
                       (unsigned long long)page.first,
                       core.error().c_str());
                return false;
            }
        }
        // The forced MMIO values: the upstream writes them into the guest's
        // memory so a status register reads as the saved value.
        for (const auto& mm : src.mmio) {
            uint32_t v = mm.second;
            if (!core.write(mm.first, &v, 4)) {
                logf("the forced MMIO write at 0x%llX failed: %s\n",
                       (unsigned long long)mm.first, core.error().c_str());
            }
        }
        // The registers, in the UPSTREAM'S ORDER (emu/snapshot.py:394-397):
        // the SR FIRST, then the rest.
        //
        // This is not cosmetic. On the m68k the SR's supervisor bit selects
        // the active stack-pointer bank, and writing the SR swaps A7 with
        // the inactive one (QEMU's cpu_m68k_switch_sp). So an A7 written
        // BEFORE the SR lands in the bank the CPU then stops using: the
        // guest's stack pointer reads back as 0 and the first stack push
        // wraps the 32-bit address space. Measured: the first invalid
        // access was a write to 0xFFFFFFF0, which is A7=0 minus the
        // movem.l frame.
        // --sr-last restores the old order, for the A/B measurement.
        const auto write_sr = [&](const std::pair<uint32_t, uint64_t>& reg) {
            if (reg.first == UC_M68K_REG_SR) {
                core.setReg((int)reg.first, (uint32_t)reg.second);
            }
        };
        const auto write_rest = [&](const std::pair<uint32_t, uint64_t>& reg) {
            if (reg.first != UC_M68K_REG_SR) {
                core.setReg((int)reg.first, (uint32_t)reg.second);
            }
        };
        if (sr_last) {
            for (const auto& reg : src.regs) write_rest(reg);
            for (const auto& reg : src.regs) write_sr(reg);
        } else {
            for (const auto& reg : src.regs) write_sr(reg);
            for (const auto& reg : src.regs) write_rest(reg);
        }
        // The stack pointer, read back: the measurement that shows whether
        // the restore landed in the active bank.
        uint32_t snapshot_a7 = 0;
        for (const auto& reg : src.regs) {
            if (reg.first == UC_M68K_REG_A7) {
                snapshot_a7 = (uint32_t)reg.second;
            }
        }
        logf("[boot]   the restored A7: 0x%08X (the snapshot's: 0x%08X), "
               "the SR: 0x%04X%s\n",
               (unsigned long long)core.reg(UC_M68K_REG_A7),
               (unsigned long long)snapshot_a7,
               (unsigned long long)core.reg(UC_M68K_REG_SR),
               sr_last ? " [SR LAST]" : "");
        const uint32_t mc = count_movec(src);
        movec_sites += mc;
        // The MOVEC interception. The PATCHED Unicorn ABORTS on MOVEC
        // (measured: tools/movec_probe.py), so the instruction has to be
        // emulated in software - exactly as the upstream does
        // (emu/harness.py:469-482). The hook is installed PER ADDRESS: a
        // global UC_HOOK_CODE would fire on every instruction and cost the
        // engine 2-4x (the upstream's own measurement).
        if (!core.installMovecHooks(src.pages)) {
            logf("[boot] the MOVEC hooks failed on the core %s: %s\n",
                   c == 0 ? "main" : "dsp", core.error().c_str());
            return false;
        }
        // The soft-float HLE (emu/softfloat.py), on the main core: the
        // firmware's float routines answered by the host on their fast path.
        // Upstream's sessions all run with it (the snapshot's manifest says
        // 'softfloat': True); without it the Digitakt's render outlasts its
        // audio period and the sequencer never ticks. The entries are
        // resolved from the image as upstream resolves its sf_* symbols.
        if (c == 0 && softfloat_) {
            static const uint32_t kLoad = 0x40000400, kHi = 0x40400000;
            std::vector<uint8_t> main_img(kHi - kLoad, 0);
            if (core.read(kLoad, main_img.data(), main_img.size())) {
                const SoftFloatEntries sf =
                    resolveSoftFloat(main_img.data(), main_img.size(), kLoad);
                std::string which;
                const int n = installSoftFloat(core, sf, sf_hooks_, &which);
                logf("[boot] the soft-float HLE: %d of 7 routines hooked:%s\n", n,
                     which.c_str());
            } else {
                logf("[boot] the soft-float HLE: the main image is unreadable\n");
            }
        }
        // The snapshot's control registers, the upstream's ctlregs: the
        // values the guest had written with MOVEC before the snapshot was
        // taken. They go in before the run, so a MOVEC read returns them.
        for (const auto& ctl : src.ctl) {
            core.ctlregs()[(uint16_t)ctl.first] = ctl.second;
        }
        logf("[boot] the core %s: %zu ranges, %zu pages, %zu registers, "
               "%zu forced MMIO, %zu control regs, %u MOVEC sites\n",
               c == 0 ? "main" : "dsp", src.ranges.size(), src.pages.size(),
               src.regs.size(), src.mmio.size(), src.ctl.size(), mc);
        logf("[boot]   the entry PC: 0x%llX\n",
               (unsigned long long)core.pc());
        for (const auto& r : src.regs) {
            logf("[boot]   the saved register %d: 0x%08X\n", r.first,
                   (uint32_t)r.second);
        }
        for (const auto& ctl : src.ctl) {
            logf("[boot]   the control register 0x%03X: 0x%08X\n",
                   (uint16_t)ctl.first, (uint32_t)ctl.second);
        }
    }
    logf("[boot] the MOVEC sites in the images: %llu (the upstream emulates "
           "them in a code hook)\n", (unsigned long long)movec_sites);
    logf("[boot] the shared dsplink RAM: one host buffer at 0x%llX (the "
           "main CPU) and 0x%llX (the DSP)\n",
           (unsigned long long)kSharedMain, (unsigned long long)kSharedDsp);

    // The on-demand page mapping, installed AFTER the snapshot's pages are
    // mapped (the upstream installs its invalid-memory hook in the Machine
    // constructor, before the restore; the order does not matter as long as
    // the hook is in place before the run).
    for (size_t c = 0; c < img.core.size() && c < 2; c++) {
        if (!cores[c].installDemandPaging()) {
            logf("[boot] the demand paging failed on the core %s: %s\n",
                   c == 0 ? "main" : "dsp", cores[c].error().c_str());
            return false;
        }
    }
    logf("[boot] the demand paging is on (the upstream's UC_HOOK_MEM_INVALID "
           "hook, emu/harness.py:155)\n");

    // The exception dispatcher: the `trap #N` the RTOS uses as its
    // scheduler yield, and any CPU fault. The upstream's
    // Machine.install_exceptions (emu/harness.py:530-563).
    for (size_t c = 0; c < img.core.size() && c < 2; c++) {
        if (!cores[c].installExceptions()) {
            logf("[boot] the exception dispatcher failed on the core %s: "
                   "%s\n", c == 0 ? "main" : "dsp",
                   cores[c].error().c_str());
            return false;
        }
    }
    logf("[boot] the exception dispatcher is on (the upstream's "
           "UC_HOOK_INTR hook, emu/harness.py:557)\n");

    cf::Scheduler& sched = sched_;
    sched.setQuantum(quantum);

    // The native eDMA: the software-started channels. The patched Unicorn
    // runs the major loop itself, reading the TCDs from the guest's own
    // memory, so no copy of the descriptors is needed.
    //
    // The claimed channels are the ones another model drives (the
    // upstream's own set, emu/edma_sw.py:424): 35 (the UART8 transmit
    // ring), 48, 50 (the Digitakt II's SSI), 52, 54 (the Digitone mk1's
    // SSI) and 59 (the eSDHC).
    //
    // The channel 47 is NOT claimed: the firmware starts it by writing
    // START into its CSR, and the main CPU then SPINS on the DONE bit
    // (measured: 0x4009c362 - "move.w $fc0455fe.l, d0; andi.l #$80, d0;
    // beq.b $4009c362" - and 0xfc0455fe is TCD 47's CSR). The patched
    // library's CSR watcher is what has to run that transfer, so the
    // channel must not be excluded from it.
    // The channel 47 joins the claimed set: the patched library writes
    // POISON values back over the descriptor the firmware programmed
    // (measured: the source 0x80001fa0, the destination 0x04040010,
    // the CITER 0xdead - none of them the firmware's own values), and
    // the firmware reads the descriptor back. The upstream starts this
    // channel through SSRT, never through the CSR (emu/edma_sw.py:
    // 425-432), and the SSRT model below runs it with the upstream's
    // own rules.
    const uint64_t kClaimed = (1ull << 35) | (1ull << 47) | (1ull << 48) |
                              (1ull << 50) | (1ull << 52) | (1ull << 54) |
                              (1ull << 59);
    if (!cores[0].installEdma(0xFC045000, cf::kPageSize, kClaimed)) {
        logf("[boot] the native eDMA failed: %s\n",
               cores[0].error().c_str());
        return false;
    }
    logf("[boot] the native eDMA is on (the TCD array at 0xFC045000, the "
           "claimed channels 35/47/48/50/52/54/59)\n");

    // The SSRT: the Set START Request register. The Digitone's audio
    // handler starts its DSP transfer on channel 47 through here
    // instead of through the CSR (the upstream's own note,
    // emu/edma_sw.py:425-432) - and the measured firmware (OS 1.44)
    // does: this model ran the channel 3362 times in the last round.
    //
    // The channel 47 is driven by this model (the CSR path is the
    // patched library's, and its write-back poisoned the descriptor),
    // and the channels the other models drive are excluded, so no
    // transfer is done twice.
    cf::EdmaSsrt& ssrt = ssrt_;
    ssrt.setClaimed((1ull << 35) | (1ull << 48) | (1ull << 50) |
                    (1ull << 52) | (1ull << 54) | (1ull << 59));
    // THE **LIVE's MODE (THE **M5**): **THE **EARLY's TRIGGER **IS **ON** -
    // **THE **UPSTREAM's LIVE's MODE **IS **THE **ONE **THAT **WIRES
    // **`attach_dma`** (emu/gui.py:835).
    ssrt.setLiveMode(o.live_mode);
    {
        // M12b: the UART8 TX wait loop, found in the firmware itself
        static const uint32_t kLoad = 0x40000400, kHi = 0x40400000;
        std::vector<uint8_t> os(kHi - kLoad, 0);
        for (uint32_t a = 0; a < os.size(); a += 0x1000)
            cores[0].read(kLoad + a, os.data() + a, std::min<size_t>(0x1000, os.size() - a));
        uint32_t tw = 0;
        int tm = 0;
        if (!findTxWait(os.data(), os.size(), kLoad, &tw, &tm)) tw = 0;
        if (const char* ov = getenv("CF_TX_WAIT"))   // a diagnostic override (0 = none)
            tw = (uint32_t)strtoul(ov, nullptr, 16);
        ssrt.setTxWait(tw);
        ssrt.setTxPending(img.tx_pending);
        logf("[boot] the UART8 TX wait loop: 0x%08X (%d matches), %d queued completions\n",
             tw, tm, img.tx_pending);
    }
    if (!ssrt.install()) {
        logf("[boot] the SSRT hook failed: %s\n",
               cores[0].error().c_str());
        return false;
    }
    logf("[boot] the SSRT is on (0xFC04401E: the channel 47's DSP "
           "transfer)\n");

    // THE IDLE's SPIN's STAND-IN (THE UPSTREAM'S `do_halt`, emu/longrun.py:
    // 476-496) - **THE CODE's HOOK AT EVERY `bra.b $self` (60 FE) IN THE
    // MAIN OS's IMAGE, THE GLOBAL PASS's COUNTER, **AND THE VECTOR 32 (THE
    // RTOS's RESCHEDULE) EVERY 20,000 PASSES.**
    //
    // **WITHOUT IT THE GUEST SPINS AT 0x4008D3EC FOREVER: **THE UPSTREAM
    // LEAVES THE SPIN AT PASS 20,000 (MEASURED) AND ITS RTOS's SCHEDULER
    // (0x40000410) RUNS FOR THE FOURTH TIME - **THE NATIVE's NEVER DID.**
    cf::IdleSpin& idle = idle_;
    idle.setTxDeliver([&ssrt]() { return ssrt.txDeliver(); });
    if (!idle.install()) {
        logf("[boot] the idle's spin hook failed: %s\n",
               cores[0].error().c_str());
        return false;
    }
    logf("[boot] the idle's spin is on (%llu spins in the MAIN OS, the "
           "yield every %llu passes)\n",
           (unsigned long long)idle.spinCount(),
           (unsigned long long)cf::kIdleYield);

    // The timers and the SSI source.
    //
    // The instruction rate: the upstream's device configuration
    // (devices/digitone.toml:344, ips = 64000000) is the emulated clock
    // the timer periods are computed against.
    const uint64_t kIps = o.ips;
    // The upstream's own run (tools/phase1_boot_audio.py:126-140) is
    // 2100 ms in all: the PLAY pressed and held for 60 ms, the TRIG 1
    // for 40 ms, then 2000 ms of recording. The native's budget is in
    // instructions, so 2100 ms at 64 MHz is 134,400,000 - which is the
    // golden's 100,800 frames at 48 kHz.
    // THE **BUDGET **FOLLOWs **THE **CLOCK's RATE** (THE **ips**): **THE
    // **RUN **IS **N **ms **OF **EMULATED's TIME, **AND **THE **EMULATED's
    // **TIME **IS **THE **INSTRUCTIONS **DIVIDED **BY **THE **ips** (THE
    // **FIRST's VERSION **USED **THE **HARD-CODED's 64e6** - **=>** **THE
    // **ips's A/B **DID **NOT **CHANGE **THE **WORK**).
    if (ms && !budget) budget = ms * kIps / 1000;
    cf::Timers& timers = timers_;
    // THE RAISE's TIMELINE (THE INSTRUMENT): EVERY VECTOR, ITS LEVEL AND
    // THE INSTRUCTION COUNT - TO BE COMPARED WITH THE ORACLE's.
    // THE RAISE's HOOK: **THE **DIAGNOSTIC's LAYER's **CALLBACK **- **THE
    // LIBRARY **INSTALLS **NO **HOOK **AND **PRINTS **NOTHING** (A **HOOK
    // ON **EVERY's RAISE **IS **A **COST **IN **THE **PRODUCTION's BUILD**).
    if (raise_cb_) {
        // THE THUNK's CONTEXT: **THE **MACHINE **ITSELF** (PER-INSTANCE**).
        cores_[0].raise_hook = &Machine::raise_thunk;
        cores_[0].raise_hook_ctx = this;
    }
    // THE RESTORED COUNTDOWNS: THE SNAPSHOT'S TIMER DEADLINES CONTINUE
    // WHERE THEY LEFT OFF. WITHOUT THEM THE PIT 0 STARTS A FULL PERIOD
    // LATE (20 ms) AND THE RTOS WAKES 20 ms AFTER THE ORACLE'S - WHICH IS
    // WHY THE POINTER-BUILDING ISR RAN AT 25.4 ms INSTEAD OF ~1 ms.
    if (img.timers_count >= 8) {
        timers.restoreDeadlines(img.timers, img.timers + 4);
        logf("[boot] the TIMERS' COUNTDOWNS: the PIT 0 %.0f the PIT 2 %.0f "
               "the DTIM 3 %.0f\n", img.timers[0], img.timers[2],
               img.timers[7]);
    } else {
        logf("[boot] the TIMERS' COUNTDOWNS: THE IMAGE HAS NONE\n");
    }
    cf::SsiDma& ssi = ssi_;
    if (!ssi.install()) {
        logf("[boot] the SSI source's SERQ hook failed: %s\n",
               cores[0].error().c_str());
        return false;
    }
    // The descriptors the firmware programmed before the snapshot: the
    // SERQ write that enabled them is already history, so the channels
    // have to be claimed from the descriptors themselves (the upstream's
    // arm_legacy, emu/ssi.py:201-226).
    const bool armed = ssi.armLegacy(cores[0]);
    logf("[boot] the SSI source's SERQ hook is on; the descriptors: %s%s\n",
           ssi.armReport().c_str(), armed ? "" : "  <- UNEXPECTED SHAPE");
    sched.setTimers(&timers);
    sched.setSsi(&ssi);
    if (o.forced_irqs) {
        if (!forced_.install()) {
            logf("[boot] the INTC0 force hook failed: %s\n", cores[0].error().c_str());
            return false;
        }
        sched.setForced(&forced_);
        logf("[boot] the INTC0 forced sources (the sequencer's clock) are on\n");
    }
    if (o.usb) {
        usb_.reset(new UsbOtg(cores[0], ips_));
        if (!usb_->install() || !forced1_.install()) {
            logf("[boot] the USB controller could not be installed (%s)\n", cores[0].error().c_str());
            usb_.reset();
        } else {
            usb_->setLog([](void* ctx, const char* s) { static_cast<Machine*>(ctx)->logf("%s\n", s); },
                         this);
            sched.setUsb(usb_.get(), &forced1_);
            logf("[boot] the USB OTG controller (device mode) and its host are on\n");
        }
    }
    logf("[boot] the timers (PIT 3/2/0, DTIM 3) and the SSI source (48000 "
           "Hz) are on\n");

    // The two cores' link: the main CPU's PA4 edge becomes the DSP's
    // vector 96 (the DMA timer capture), and the transmit ISR's forced
    // interrupt becomes the main CPU's render (the vector 191).
    cf::DspLink& link = link_;
    if ((has_dsp_ && !link.install()) || !link.installForceHook() ||
        !link.installForceRteHook()) {
        logf("[boot] the two cores' link failed: %s\n",
               cores[0].error().c_str());
        return false;
    }
    if (!has_dsp_) {
        link.markBooted();      // no DSP boot to wait for
        logf("[boot] one ColdFire: no DSP core; the link delivers the vector 191 only\n");
    }
    // (The per-instruction counter - the measurement build - is NOT
    // installed: a global UC_HOOK_CODE breaks the write hooks' PC sync,
    // and the SSI's SERQ hook then fails. The upstream says the same:
    // "a global UC_HOOK_CODE would fire on every instruction and cost the
    // engine 2-4x", emu/harness.py:435.)
    sched.setDspLink(&link);
    link.setSsi(&ssi);
    timers.setRenderWindow(&ssi);
    // The render trigger: a transfer whose destination lands inside the
    // shared window means the main CPU's parameters have arrived, and
    // the DSP renders now (the upstream's own rule, emu/dsplink.py:
    // 573-606).
    ssrt.setDspLink(&link);
    logf("[boot] the two cores' link is on (the PA4 edge -> the DSP's "
           "vector 96, the forced interrupt -> the vector 191)\n");

    // The DSP's side, watched: the shared window's voices (the DSP's
    // window is at 0) and the eDMA's registers. The question: does the
    // DSP write the voices into the shared window at all, and does it
    // THE **RUN's **PARAMETERS, **AFTER **THE **WIRING** (THE BUDGET's
    // COMPUTATION **HAPPENS **INSIDE **THE **WIRING**).
    budget_ = budget;
    quantum_ = quantum;
    ms_ = ms;
    steps_ = o.steps;

    // THE **THREADED's DSP** (THE **LIVE-MODE's FEATURE** - **THE
    // **SEQUENTIAL's PATH **IS **THE **BIT-EXACT's ONE**). **THE **WORKER
    // **STARTS **HERE, **AFTER **THE **WIRING** - **THE **FIRST's VERSION
    // **STARTED **IT **BEFORE **THE **IMAGE **WAS **LOADED** (=>**THE
    // **WORKER **TOUCHED **AN **UNWIRED's ENGINE**).
    // M12b: the eSDHC and the +Drive. The driver is found in the firmware
    // itself (findSdDriver); a build it does not recognise runs without
    // the model, as before.
    if (o.esdhc) {
        static const uint32_t kLoad = 0x40000400, kHi = 0x40400000;
        std::vector<uint8_t> os(kHi - kLoad, 0);
        SdDriver drv;
        int matches = 0;
        // 4 KiB at a time: the window is not mapped whole on every image
        // (an unmapped chunk stays zero and cannot match).
        for (uint32_t a = 0; a < os.size(); a += 0x1000)
            cores_[0].read(kLoad + a, os.data() + a,
                           std::min<size_t>(0x1000, os.size() - a));
        if (findSdDriver(os.data(), os.size(), kLoad, &drv, &matches)) {
            // The controller's page: the snapshot's bytes win over the reset
            // values (the upstream writes RESET before restore_into).
            const uint64_t io_page = Esdhc::kBase & ~(kPageSize - 1);
            bool in_image = false;
            for (const auto& pg : img.core[0].pages)
                if (pg.first == io_page) in_image = true;
            bool mapped = false;
            for (const auto& r : cores_[0].mappedRanges())
                if (Esdhc::kBase >= r.first && Esdhc::kBase < r.first + r.second) mapped = true;
            if (!mapped && !cores_[0].map(io_page, kPageSize)) {
                logf("[boot] the eSDHC's page cannot be mapped: %s\n", cores_[0].error().c_str());
                return false;
            }
            esdhc_.reset(new Esdhc(cores_[0], drv));
            std::string why;
            if (!esdhc_->card().open(o.card, &why)) {
                logf("[boot] the +Drive: %s - a blank card instead\n", why.c_str());
                esdhc_->card().open("", nullptr);
            }
            if (!o.card_writes.empty() &&
                !esdhc_->card().loadWrites(o.card_writes.data(), o.card_writes.size(), &why)) {
                logf("[boot] the +Drive's writes: %s\n", why.c_str());
                return false;
            }
            if (!esdhc_->install(!in_image)) {
                logf("[boot] the eSDHC's hooks failed: %s\n", cores_[0].error().c_str());
                return false;
            }
            uint32_t was = 0;
            if (esdhc_->reassertCapacity(&was))
                logf("[boot] the eSDHC: the driver's capacity %u -> %u sectors\n", was,
                     esdhc_->card().blocks());
            logf("[boot] the eSDHC: sd_bringup 0x%08X, the driver 0x%08X, the card %s "
                 "(%llu bytes)%s\n", drv.bringup, drv.flag,
                 o.card.empty() ? "(blank)" : o.card.c_str(),
                 (unsigned long long)esdhc_->card().imageSize(),
                 in_image ? "" : ", the reset values");
        } else {
            logf("[boot] the eSDHC: the SD driver was not found (%d matches) - no model\n",
                 matches);
        }
    }

    if (o.threaded_dsp && has_dsp_) link_.startThread();

    return true;
}

void Machine::destroy() {
    // THE **THREADED's DSP's WORKER **MUST **BE **JOINED** (IT **OWNS **THE
    // **DSP's CORE**).
    link_.stopThread();
    // THE **TX's DUMP **MUST **BE **CLOSED **HERE** - **THE **FILE's
    // **BUFFER **KEPT **THE **STREAM's **TAIL** (THE **CRC's GATE's
    // **INSTRUMENT** **MEASURED **802,816's BYTES **INSTEAD **OF
    // **806,400** - **WHILE **THE **WAVs **WERE **BYTE-IDENTICAL**).
    // **THE **CLOSE **IS **AFTER **THE **WORKER's JOIN** - **=>** **THE
    // **LAST's RENDER's **BYTES **ARE **IN **THE **FILE **TOO**.
    ssi_.closeTxDump();
}

// THE RUN: THE UPSTREAM'S LOOP (THE PANEL's SEQUENCE, THE DEADLINE's STEP,
// THE SERVICE AT THE BOUNDARY).
void Machine::run() {
    // THE **RUN **IS **A **LOOP **OVER **THE **STEP** (Phase 11ci, M2: **THE
    // **HOST's WORKER **NEEDS **THE **STEP **TO **BE **INTERRUPTIBLE** - **THE
    // **PANEL **AND **THE **MIDI **MUST **LAND **ON **A **STEP's BOUNDARY**).
    // **THE **SEQUENCE **AND **THE **ORDER **ARE **UNCHANGED** - **THE **CRC
    // **GATE **PROVES **IT** (EAD117A7 **STANDS**).**
    const uint64_t steps = steps_;
    uint64_t done = 0;
    for (uint64_t i = 0; i < steps && !failed_; i++) {
        if (!runStep()) break;
        done = i + 1;
    }
    steps_ = done;
}

// THE **STEP**: **ONE **DEADLINE's STEP **OF **THE **UPSTREAM'S LOOP** (THE
// **PANEL's SEQUENCE, **THE **DEADLINE's STEP, **THE **SERVICE **AT **THE
// **BOUNDARY**). **RETURNS **FALSE **WHEN **THE **RUN **IS **OVER.**
bool Machine::runStep() {
    Core* cores = cores_;
    cf::Scheduler& sched = sched_;
    const uint64_t kIps = ips_;
    uint64_t quantum = quantum_;
    uint64_t budget = budget_;
    bool failed = failed_;
    uint64_t executed_main = executed_main_;
    // THE PANEL: PLAY and TRIG 1, the upstream's own sequence
    // (tools/phase1_boot_audio.py:122-135): the PLAY down, 60 ms, the
    // PLAY up and the TRIG 1 down, 40 ms, the TRIG 1 up.
    const uint64_t kPlayDown = 0;
    const uint64_t kPlayUp = kIps * 60 / 1000;    // the PLAY held 60 ms
    const uint64_t kTrigUp = kIps * 100 / 1000;    // the TRIG 1 held 40 ms
    // THE **PANEL's **STATE **IS **A **MEMBER** (THE **RUN's **STATE**): **IT
    // **MUST **SURVIVE **THE **STEP's **BOUNDARIES** (THE **STEP **IS **THE
    // **CALLER's **UNIT **NOW** - **AND** **A **LOCAL **WOULD **RESET **AND
    // **RE-FIRE **THE **BUTTONS **ON **EVERY **STEP**).
    int& panel_done = panel_done_;
    {
        const uint64_t i = 0;  // THE **STEP's INDEX (THE **LOOP's OWN **COUNT
                               // **LIVES **IN **THE **CALLER**).
        if (budget && executed_main >= budget) { failed_ = failed; return false; }
        // THE STEP's CALLBACK: **THE **DIAGNOSTIC's LAYER's **PER-STEP
        // HOOK (THE **INSTRUMENTS) - **THE **LIBRARY **KNOWS **NOTHING
        // **OF **IT.**
        if (step_cb_) step_cb_(executed_main);
        // THE PANEL's PRESSES, AT THE UPSTREAM'S INSTANTS AND **IN THE
        // UPSTREAM'S EXACT SEQUENCE** (tools/oracle/oracle_raw.py:801-808,
        // THE UPSTREAM's OWN phase1_boot_audio.py:122-135):
        //
        //   sess.press(play)   -> the channel 3, the mask 0x04
        //   sess.run_ms(60)
        //   sess.press(trig1)  -> the channel 4, the mask 0x10 | 0x04
        //                          (**THE PLAY IS STILL HELD** - THE
        //                          ORACLE NEVER RELEASES IT)
        //   sess.run_ms(40)
        //
        // **THERE IS NO RELEASE.** THE NATIVE USED TO RELEASE THE PLAY AT
        // THE TRIG's PRESS AND TO RELEASE THE TRIG AFTERWARDS - AND **THE
        // FIRMWARE XORs THE MASK, SO A DROPPED BIT IS A RELEASE.** THE
        // TWO ENGINES WERE NOT EVEN PLAYING THE SAME INPUT SEQUENCE.
        if (panel_done == 0 && executed_main >= kPlayDown) {
            panelButton(cores[0], script_play_ch_, script_play_mask_);   // the PLAY down
            logf("[panel] the PLAY down at %llu main instructions "
                   "(%.3f ms at 64 MHz)\n",
                   (unsigned long long)executed_main,
                   1000.0 * executed_main / kIps);
            panel_done = 1;
        }
        if (panel_done == 1 && executed_main >= kPlayUp) {
            // THE PLAY up AND the TRIG 1 down - **AS BEFORE, THE MEASURED
            // BEST FORM.**
            //
            // **THE MEASURED A/B (Phase 11bx): THE UPSTREAM'S CHANNEL AND
            // MASK ARE MEASURED - THE PLAY's WIRE IS (3, 2) AND THE TRIG
            // 1's IS (4, 4) (the device's wire_for()) - BUT SENDING THE
            // UPSTREAM's SEQUENCE MADE THE AUDIO **WORSE**: r 0.9357 ->
            // 0.9200 (THE CHANNEL 4's TRIG WITH THE PLAY's BIT, 0x14),
            // 0.9183 (WITHOUT IT, 0x10) AND 0.9196 (WITHOUT THE RELEASES
            // AT ALL). **SO THE PANEL IS NOT THE r0's STEP's CAUSE, AND
            // THE UPSTREAM'S CHANNEL IS NOT WHAT MOVES IT.** THE SEQUENCE
            // IS REVERTED TO THE MEASURED-BEST ONE AND THE QUESTION STAYS
            // OPEN - **THE UPSTREAM'S PRESS IS NOT THE ONLY DIFFERENCE IN
            // THE INPUT PATH.**
            panelButton(cores[0], script_play_ch_, 0x00);   // the PLAY up
            // THE TRIG 1 down: **CHANNEL 3, THE MASK 0x02 - **THE
            // MEASURED-BETTER's FORM.**
            //
            // **THE UPSTREAM's EXACT's WIRE **IS (4, 4) - MEASURED BY
            // ORACLE_PANEL=1 ("[pn] the TRIG1's wire (4, 4)") - **AND
            // **SENDING **IT **MEASURED-WORSE: **r **0.9998 -> 0.9955**
            // (THE PHASE 11cc's BASELINE). **=> **THE NATIVE's FEED IS NOT
            // EQUIVALENT **TO **THE UPSTREAM's `feed()`** IN **SOMETHING
            // THE **WIRE **CANNOT **COMPENSATE** - **AND **THE **CANDIDATE
            // IS **THE **MISSING's SRTRAP** (THE NATIVE **PUSHES **A
            // STALE's SR **INTO **THE **PANEL's ISR's FRAME**, **WHILE
            // THE UPSTREAM's TRAMPOLINE **MATERIALISES **THE **TRUE's SR
            // WITH **THE **GUEST's OWN `move.w sr,d0`**).
            panelButton(cores[0], script_trig_ch_, script_trig_mask_);   // the TRIG 1 down
            logf("[panel] the PLAY up and the TRIG 1 down at %llu main "
                   "instructions (%.3f ms at 64 MHz)\n",
                   (unsigned long long)executed_main,
                   1000.0 * executed_main / kIps);
            panel_done = 2;
        }
        if (panel_done == 2 && executed_main >= kTrigUp) {
            panelButton(cores[0], script_trig_ch_, 0x00);   // the TRIG 1 up
            logf("[panel] the TRIG 1 up at %llu main instructions "
                   "(%.3f ms at 64 MHz)\n",
                   (unsigned long long)executed_main,
                   1000.0 * executed_main / kIps);
            panel_done = 3;
        }
        // The step is the DEADLINE, not a fixed chunk: the upstream runs to
        // the next timer deadline (emu/pit.py:382-388), and the sources
        // are serviced at the boundary.
        uint64_t step = sched.nextStep(quantum);
        // The render window: while the render runs, the step ends at its
        // rte (the upstream's `stepper.left = 0`, emu/ssi.py:627), so the
        // next service boundary lands AFTER the render and never inside
        // it. Without this the transmit interrupt is raised inside the
        // render - at the render's IPL - and the forced vector's gate
        // refuses it (measured: 1748 of the 3117 renders lost).
        if (sched.stepEndRequested()) {
            sched.clearStepEnd();
            step = 1;
        }
        if (budget && executed_main + step > budget) {
            step = budget - executed_main;
            if (!step) { failed_ = failed; return false; }
        }
        sched.setQuantum(step);
        uint64_t ea = 0, eb = 0;
        // THE PHASE's TIMERS (CF_PHASE_TIME): **THE **RUN **VS **THE
        // **SERVICE** - **WHERE **DO **THE **21.3x's WALL's TIME **GO?**
        if (!sched.step(&ea, &eb)) {
            logf("[boot] the run failed: %s / %s\n",
                   cores[0].error().c_str(), cores[1].error().c_str());
            logf("[boot]   the PC after the fault: 0x%llX / 0x%llX\n",
                   (unsigned long long)cores[0].pc(),
                   (unsigned long long)cores[1].pc());
            failed = true;
        }
        executed_main += ea;
        executed_main_ = executed_main;
        // THE GUEST's CLOCK: **THE **PER-INSTANCE's STATE** (THE **HARNESS
        // **USED **TO **OWN **IT **AS **A **GLOBAL **AND **THE **LIBRARY's
        // **PERIPHERALS **LINKED **AGAINST **IT** - **AND **A **GLOBAL's
        // **CLOCK **IS **A **CORRUPTION's WAIT **IN **A **DAW**).
        state_.main_instructions = executed_main;
        state_.main_step_index = i;
        if (clock_cb_) clock_cb_(executed_main);
        state_.now_ms = 1000.0 * executed_main / (double)ips_;
        // The service at the boundary. raise_vector moves the PC, so it is
        // re-read afterwards.
        sched.service();
        executed_main_ = executed_main;
        failed_ = failed;
        return true;
    }
    // THE **LOOP'S **END (THE **STEPS **RAN **OUT**).
    executed_main_ = executed_main;
    failed_ = failed;
    return false;
}

// THE **MIDI's INPUT (THE **VST3's **MIDI **IN, **PHASE M4**):
//
// **THE **UPSTREAM's `feed()` (emu/midi.py:96-106), **VERBATIM**:
//
//   def feed(m, data):
//       \"\"\"Write `data` where channel 36's DADDR points and advance it, modulo
//       the ring the descriptor's DMOD sets, as the channel itself would.\"\"\"
//       attr = struct.unpack('>H', bytes(m.uc.mem_read(TCD36 + TCD_ATTR, 2)))[0]
//       size = 1 << ((attr >> 3) & 0x1F)
//       daddr = struct.unpack('>I', bytes(m.uc.mem_read(TCD36 + TCD_DADDR, 4)))[0]
//       base = daddr & ~(size - 1)
//       for byte in data:
//           m.uc.mem_write(daddr, bytes([byte]))
//           daddr = base + ((daddr - base + 1) & (size - 1))
//       m.uc.mem_write(TCD36 + TCD_DADDR, struct.pack('>I', daddr))
//
// **=>** **THE **RING's BASE **IS **THE **DADDR's OWN's PAGE** (**THE
// **UPSTREAM's `base = daddr & ~(size - 1)`**) **- **SO **THE **BASE **IS
// **NOT **HARDCODED** (**THE **PANEL's **IS, **BECAUSE **THE **PANEL's
// **RING **IS **A **FIXED's ADDRESS**).
//
// **THE **VECTOR: **THE **UPSTREAM **RAISES **156** (THE **UPSTREAM's
// **`deliver`**: **`if m.raise_vector(RX_VECTOR, level=level)`** - **THE
// **LEVEL **IS **LOOKED **UP**). **THE **NATIVE **RAISES **THE **PANEL's
// **WITH **NO **LEVEL** (**THE **UPSTREAM's `panelin.py` **DOES **THE
// **SAME**: **"m.raise_vector(RX_VECTOR) **WITH **NO **LEVEL**"**) - **=>**
// **THE **AMBIENT's IPL **IS **LEFT **ALONE** (THE **PANEL's **A/B's
// **GROUND**).
bool Machine::midiBytes(Core& main, const uint8_t* data, size_t count) {
    if (!count) return false;
    // THE **RING's SIZE (THE **UPSTREAM's `feed()`: **THE **ATTR's **DMOD).
    uint8_t attr_raw[2] = {0, 0};
    if (!main.read(kTcd36Attr, attr_raw, 2)) return false;
    const uint16_t attr = (uint16_t)((attr_raw[0] << 8) | attr_raw[1]);
    const uint32_t size = 1u << ((attr >> 3) & 0x1F);
    if (!size) return false;
    // THE **DADDR (THE **UPSTREAM's `feed()`).
    uint8_t daddr_raw[4] = {0, 0, 0, 0};
    if (!main.read(kTcd36Daddr, daddr_raw, 4)) return false;
    uint32_t daddr = be32of(daddr_raw);
    const uint32_t base = daddr & ~(size - 1);
    for (size_t i = 0; i < count; i++) {
        const uint8_t byte = data[i];
        main.write(daddr, &byte, 1);
        daddr = base + ((daddr - base + 1) & (size - 1));
    }
    put32be(daddr_raw, daddr);
    main.write(kTcd36Daddr, daddr_raw, 4);
    // THE **VECTOR (THE **UPSTREAM's `deliver`: **156, **NO **LEVEL**).
    main.raiseVector(kMidiRxVector, -1, false);
    midi_bytes_in_ += count;
    return true;
}

// THE **GUEST's SIDE (THE **MIDI's CONSUMPTION's PROOF**): **THE
// **FIRMWARE's ISR **DRAINS **THE **RING **BY **ADVANCING **THE **TCD36's
// **DADDR** (THE **SAME's REGISTER **THE **`midiBytes()`** **WRITES**) - **=>**
// **IF **THE **GUEST **TOOK **THE **BYTES, **THE **DADDR **MOVED**.
//
// **THIS **IS **THE **PROOF's OTHER's END: **THE **`midiBytesIn()`** **COUNTS
// **WHAT **WE **PUSHED** **AND **THIS **COUNTS **WHAT **THE **GUEST **DREW** -
// **THE **DIFFERENCE **IS **THE **RING's **RESIDUE** (THE **BYTES **THE
// **GUEST **HAS **NOT **YET **DRAWN**).
//
// **THE **MEASUREMENT **MUST **BE **TAKEN **ON **THE **WORKER's THREAD**
// (**THE **GUEST's MEMORY **IS **NOT **THREAD-SAFE**).
uint64_t Machine::midiDaddr() {
    uint8_t daddr_raw[4] = {0, 0, 0, 0};
    Core& main = *cores();
    if (!main.read(kTcd36Daddr, daddr_raw, 4)) return 0;
    return be32of(daddr_raw);
}

void Machine::panelButton(Core& main, uint8_t channel, uint8_t mask) {
    uint8_t daddr_raw[4] = {0, 0, 0, 0};
    if (!main.read(kTcd34Daddr, daddr_raw, 4)) return;
    uint32_t daddr = be32of(daddr_raw);
    // (TAG_BUTTON << 4) | channel - TAG_BUTTON IS 0x2 (emu/panelin.py:41).
    const uint8_t bytes[2] = {(uint8_t)((0x2 << 4) | (channel & 0x0F)), mask};
    // The ring's base: eDMA modulo addressing needs the ring aligned to its
    // size, so it is DADDR's aligned part - the same base the upstream reads
    // from its per-build `uart8_ring_ptr` symbol (Digitone 1.44: 0x4BC0A000),
    // with no symbol to resolve (any device, any OS).
    const uint32_t ring = daddr & ~kPanelRingMask;
    for (uint8_t byte : bytes) {
        main.write(daddr, &byte, 1);
        daddr = ring + (((daddr - ring) + 1) & kPanelRingMask);
    }
    put32be(daddr_raw, daddr);
    main.write(kTcd34Daddr, daddr_raw, 4);
    // The RX vector: the firmware's own ISR drains the ring.
    // THE PROBE: THE VECTOR TABLE's SLOT FOR 154 (THE HANDLER's ADDRESS)
    // AND THE VBR ITSELF - IF THE SLOT IS NOT A VALID HANDLER, THE RAISE
    // IS REFUSED (cf_engine.cpp's raiseVector) AND THE BUTTON IS LOST.
    {
        const uint32_t vbr = main.vectorBase();
        uint8_t slot[4] = {0, 0, 0, 0};
        main.read(vbr + (uint64_t)kPanelRxVector * 4, slot, 4);
        const uint32_t handler = ((uint32_t)slot[0] << 24) |
                                 ((uint32_t)slot[1] << 16) |
                                 ((uint32_t)slot[2] << 8) | slot[3];
        // THE PROBE MUST NOT RAISE: IT USED TO RUN THE RAISE INSIDE THE
        // printf's ARGUMENTS, SO THE PANEL's VECTOR WAS RAISED **TWICE** PER
        // PRESS - THE ORACLE RAISES IT ONCE.
        DIAG_PRINTF(state_.diagnostic_mode, "[panel] the VECTOR's TABLE: the VBR 0x%08X the slot %u's "
               "handler 0x%08X\n", vbr, kPanelRxVector, handler);
    }
    // THE PANEL's LEVEL: THE UPSTREAM's panelin.py:69 CALLS
    // `m.raise_vector(RX_VECTOR)` WITH **NO LEVEL**, AND THE UPSTREAM's
    // SRTRAP PICKS ITS SLOT AS `SRTRAP_SLOTS - 1 if level is None else
    // (level & 7)` (emu/harness.py:645-648) - THE "LEAVE THE MASK ALONE"
    // SLOT IS THE **LAST** ONE, THE LEVEL-7 TRAMPOLINE. MEASURED: THE
    // ORACLE's PANEL ISR RAN AT **IPL 7** (THE SR 0x2700) WHILE THE
    // NATIVE'S RAN AT THE AMBIENT IPL 3. (THE INTC1's ICR FOR THE SOURCE
    // 26 - 0xFC04C05A - SAYS 4, BUT THE UPSTREAM NEVER LOOKS IT UP FOR
    // THE PANEL.)
    // THE A/B (Phase 11cf): **THE **UPSTREAM's `feed()` (emu/panelin.py:69)
    // CALLS `m.raise_vector(RX_VECTOR)` **WITH **NO LEVEL** - **=> **THE
    // AMBIENT's IPL **IS **LEFT **ALONE.** **THE NATIVE **FORCED **LEVEL
    // 7** - **=> **THE IPL's 7 **MASKED **THE **v174 (LEVEL 6) **AND **THE
    // **v191 **DURING **THE **PANEL's ISR.**
    main.raiseVector(kPanelRxVector, -1, false);
    DIAG_PRINTF(state_.diagnostic_mode, "[panel] the AFTER the raise: the PC 0x%08X the SR 0x%04X the A7 "
           "0x%08X\n", main.pc(), main.reg(UC_M68K_REG_SR),
           main.reg(UC_M68K_REG_A7));
    // The instrument: does the firmware drain the ring?
    // index is the uart8 globals block's +0x30, and the ring's pointer
    // its +0x10 - so the globals block starts 0x10 below the ring.
    uint8_t cb[4] = {0, 0, 0, 0};
    uint8_t pb[4] = {0, 0, 0, 0};
    main.read(0x405285F0, pb, 4);   // the uart8 globals: the ring pointer
    main.read(0x40528610, cb, 4);   // the uart8 globals: the consume index
    // THE BYTES, AS WRITTEN - **NOT A HARDCODED "23"**: THE HEADER IS
    // (TAG_BUTTON << 4) | THE CHANNEL, AND THE TRIG IS ON **CHANNEL 4**
    // (THE UPSTREAM's wire_for(), MEASURED). THE PRINT USED TO SAY "23"
    // ALWAYS, WHICH HID THE CHANNEL.
    DIAG_PRINTF(state_.diagnostic_mode, "[panel] the button: the channel %u the mask 0x%02X the bytes "
           "%02X %02X the DADDR 0x%08X the ring's pointer %08X the consume "
           "index %08X\n", (unsigned)(bytes[0] & 0x0F), mask, bytes[0],
           bytes[1], daddr, be32of(pb), be32of(cb));
}
void Machine::panelEncoder(Core& main, uint8_t channel, int8_t delta) {
    uint8_t daddr_raw[4] = {0, 0, 0, 0};
    if (!main.read(kTcd34Daddr, daddr_raw, 4)) return;
    uint32_t daddr = be32of(daddr_raw);
    // (TAG_ENCODER << 4) | channel - TAG_ENCODER is 0x3 (emu/panelin.py:42).
    const uint8_t bytes[2] = {(uint8_t)((0x3 << 4) | (channel & 0x0F)),
                              (uint8_t)delta};
    const uint32_t ring = daddr & ~kPanelRingMask;   // see panelButton
    for (uint8_t byte : bytes) {
        main.write(daddr, &byte, 1);
        daddr = ring + (((daddr - ring) + 1) & kPanelRingMask);
    }
    put32be(daddr_raw, daddr);
    main.write(kTcd34Daddr, daddr_raw, 4);
    // The same raise as panelButton (no level: the ambient IPL, Phase 11cf).
    main.raiseVector(kPanelRxVector, -1, false);
}

// ===================================================================
// M12a: THE MACHINE's SAVE / RESTORE.
//
// The save is a DELTA against the base image the machine was created from
// (the DAW project already names that image): 4 KiB chunks whose bytes
// differ from the image's (or from zero where the image has no page),
// the CPU's context, and every engine object's run-time fields. The
// firmware's code is in the image and stays out of the save.
// ===================================================================
static constexpr char kSaveMagic[8] = {'D', 'G', 'S', 'A', 'V', 'E', '0', '1'};
static constexpr uint32_t kSaveVersion = 2;   // 2: M12b's SDHC section
static constexpr uint64_t kChunk = 0x1000;
static constexpr uint64_t kSharedMainBase = 0x10000000;
static constexpr uint64_t kSharedDspBase = 0x00000000;

uint64_t Machine::imageFingerprint() {
    if (fingerprint_) return fingerprint_;
    uint64_t h = 1469598103934665603ull;    // FNV-1a 64, over 8-byte words
    const auto mix = [&h](uint64_t v) { h ^= v; h *= 1099511628211ull; };
    mix(img_.core.size());
    for (const auto& core : img_.core) {
        for (const auto& r : core.ranges) { mix(r.first); mix(r.second); }
        for (const auto& pg : core.pages) {
            mix(pg.first);
            const uint8_t* d = pg.second.data();
            for (size_t i = 0; i + 8 <= pg.second.size(); i += 8) {
                uint64_t w;
                memcpy(&w, d + i, 8);
                mix(w);
            }
        }
    }
    fingerprint_ = h ? h : 1;
    return fingerprint_;
}

namespace {

// The image's bytes for one chunk of core c (nullptr = zero). The shared
// RAM is one buffer seen at 0x10000000 by the main and at 0 by the DSP;
// create() writes the main's pages first and the DSP's last, so the DSP's
// page wins.
const uint8_t* baseChunk(const Image& img, size_t c, uint64_t addr) {
    const auto find = [&img](size_t core, uint64_t a) -> const uint8_t* {
        if (core >= img.core.size()) return nullptr;
        const uint64_t page = a & ~(kPageSize - 1);
        for (const auto& pg : img.core[core].pages)
            if (pg.first == page) return pg.second.data() + (a - page);
        return nullptr;
    };
    if (c == 0 && addr >= kSharedMainBase && addr < kSharedMainBase + kPageSize) {
        const uint8_t* d = find(1, kSharedDspBase + (addr - kSharedMainBase));
        return d ? d : find(0, addr);
    }
    return find(c, addr);
}

// The ranges whose bytes a core's save carries: everything mapped, except
// the DSP's view of the shared RAM (the main's view carries it).
bool carries(const Core& core, size_t c, const std::pair<uint64_t, uint64_t>& r) {
    return !(c == 1 && core.isPtrRange(r.first));
}

}  // namespace

bool Machine::saveState(std::vector<uint8_t>& out, std::string* why) {
    const auto fail = [why](const std::string& m) { if (why) *why = m; return false; };
    link_.quiesce();      // no DSP render in flight

    SaveOut o;
    o.bytes(kSaveMagic, 8);
    {
        const size_t at = o.begin("INFO");
        o.pod(kSaveVersion);
        o.pod(imageFingerprint());
        o.pod((uint32_t)img_.core.size());
        o.pod((uint32_t)sizeof(EngineState));
        o.pod(ips_);
        o.end(at);
    }
    {
        const size_t at = o.begin("MACH");
        o(executed_main_); o(panel_done_); o(midi_bytes_in_); o(failed_);
        EngineState es = state_;
        es.owner = nullptr;
        o.pod(es);
        o.end(at);
    }
    { const size_t at = o.begin("SCHD"); sched_.stateIo(o); o.end(at); }
    { const size_t at = o.begin("TIMR"); timers_.stateIo(o); o.end(at); }
    { const size_t at = o.begin("IDLE"); idle_.stateIo(o); o.end(at); }
    { const size_t at = o.begin("SSI_"); ssi_.stateIo(o); o.end(at); }
    { const size_t at = o.begin("FIRQ"); forced_.stateIo(o); o.end(at); }
    { const size_t at = o.begin("LINK"); link_.stateIo(o); o.end(at); }
    { const size_t at = o.begin("SSRT"); ssrt_.stateIo(o); o.end(at); }
    {
        // M12b: the eSDHC and the card's written sectors (present or not)
        const size_t at = o.begin("SDHC");
        o.pod((uint8_t)(esdhc_ ? 1 : 0));
        if (esdhc_) {
            esdhc_->stateIo(o);
            auto& ov = esdhc_->card().overlay();
            o.pod((uint64_t)ov.size());
            for (const auto& kv : ov) { o.pod(kv.first); o.bytes(kv.second.data(), 512); }
        }
        o.end(at);
    }

    const size_t ncores = img_.core.size() < 2 ? img_.core.size() : 2;
    std::vector<uint8_t> chunk(kChunk);
    static const uint8_t kZero[kChunk] = {0};
    for (size_t c = 0; c < ncores; c++) {
        Core& core = cores_[c];
        const char cpu_tag[4] = {'C', 'P', 'U', (char)('0' + c)};
        const char mem_tag[4] = {'M', 'E', 'M', (char)('0' + c)};
        {
            const size_t at = o.begin(cpu_tag);
            std::vector<uint8_t> ctx;
            if (!core.saveContext(ctx)) return fail(core.error());
            o(ctx);
            o(core.mappedRanges());
            core.stateIo(o);
            o.end(at);
        }
        {
            const size_t at = o.begin(mem_tag);
            for (const auto& r : core.mappedRanges()) {
                if (!carries(core, c, r)) continue;
                for (uint64_t a = r.first; a < r.first + r.second; a += kChunk) {
                    if (!core.read(a, chunk.data(), kChunk))
                        return fail("the read of 0x" + std::to_string(a) + " failed");
                    const uint8_t* base = baseChunk(img_, c, a);
                    if (memcmp(chunk.data(), base ? base : kZero, kChunk) == 0) continue;
                    o.pod(a);
                    o.bytes(chunk.data(), kChunk);
                }
            }
            o.end(at);
        }
    }
    out.swap(o.b);
    return true;
}

bool Machine::restoreState(const uint8_t* data, size_t size, std::string* why) {
    const auto fail = [why](const std::string& m) { if (why) *why = m; return false; };
    if (size < 8 || memcmp(data, kSaveMagic, 8) != 0) return fail("not a DGSAVE01 state");
    SaveIn in(data + 8, size - 8);
    {
        SaveIn s = in.section("INFO");
        const uint32_t ver = s.pod<uint32_t>();
        const uint64_t fp = s.pod<uint64_t>();
        const uint32_t nc = s.pod<uint32_t>();
        const uint32_t es = s.pod<uint32_t>();
        const uint64_t ips = s.pod<uint64_t>();
        if (!s.done()) return fail("the INFO section is malformed");
        if (ver != kSaveVersion) return fail("the state's version differs");
        if (fp != imageFingerprint()) return fail("the state was saved on another base image");
        if (nc != img_.core.size()) return fail("the state's core count differs");
        if (es != sizeof(EngineState)) return fail("the state's engine layout differs");
        if (ips != ips_) return fail("the state's clock differs");
    }
    // Everything is parsed and checked before anything is applied, so a
    // refused state leaves the machine as create() made it.
    SaveIn mach = in.section("MACH");
    SaveIn schd = in.section("SCHD");
    SaveIn timr = in.section("TIMR");
    SaveIn idle = in.section("IDLE");
    SaveIn ssi = in.section("SSI_");
    SaveIn firq = in.section("FIRQ");
    SaveIn link = in.section("LINK");
    SaveIn ssrt = in.section("SSRT");
    SaveIn sdhc = in.section("SDHC");
    const size_t ncores = img_.core.size() < 2 ? img_.core.size() : 2;
    SaveIn cpu[2] = {SaveIn(nullptr, 0), SaveIn(nullptr, 0)};
    SaveIn mem[2] = {SaveIn(nullptr, 0), SaveIn(nullptr, 0)};
    for (size_t c = 0; c < ncores; c++) {
        const char cpu_tag[4] = {'C', 'P', 'U', (char)('0' + c)};
        const char mem_tag[4] = {'M', 'E', 'M', (char)('0' + c)};
        cpu[c] = in.section(cpu_tag);
        mem[c] = in.section(mem_tag);
    }
    if (!in.done()) return fail("the state is truncated or has trailing bytes");
    // M12b: the eSDHC's section, parsed into a scratch model first.
    std::unique_ptr<Esdhc> sd_scratch;
    std::map<uint64_t, std::array<uint8_t, 512>> sd_overlay;
    {
        const uint8_t present = sdhc.pod<uint8_t>();
        if (!sdhc.ok || present != (esdhc_ ? 1 : 0))
            return fail("the state's eSDHC differs from this machine's");
        if (present) {
            sd_scratch.reset(new Esdhc(cores_[0], SdDriver()));
            sd_scratch->stateIo(sdhc);
            const uint64_t n = sdhc.pod<uint64_t>();
            for (uint64_t i = 0; i < n && sdhc.ok; i++) {
                const uint64_t sector = sdhc.pod<uint64_t>();
                const uint8_t* d = sdhc.take(512);
                if (!d) break;
                std::array<uint8_t, 512> a;
                memcpy(a.data(), d, 512);
                sd_overlay[sector] = a;
            }
        }
        if (!sdhc.done()) return fail("the eSDHC's section is malformed");
    }

    // Dry-run the object sections into scratch copies? The objects are
    // read in place below; their lengths are checked first instead: a
    // section must be consumed exactly by its own field list.
    {
        SaveOut probe;
        sched_.stateIo(probe);
        if (probe.b.size() != schd.left()) return fail("the scheduler's layout differs");
        probe.b.clear(); timers_.stateIo(probe);
        if (probe.b.size() != timr.left()) return fail("the timers' layout differs");
        probe.b.clear(); idle_.stateIo(probe);
        if (probe.b.size() != idle.left()) return fail("the idle's layout differs");
        probe.b.clear(); ssi_.stateIo(probe);
        if (probe.b.size() != ssi.left()) return fail("the SSI's layout differs");
        probe.b.clear(); forced_.stateIo(probe);
        if (probe.b.size() != firq.left()) return fail("the forced IRQs' layout differs");
        probe.b.clear(); link_.stateIo(probe);
        if (probe.b.size() != link.left()) return fail("the DSP link's layout differs");
        probe.b.clear(); ssrt_.stateIo(probe);
        if (probe.b.size() != ssrt.left()) return fail("the eDMA's layout differs");
    }
    // The cores: the context, the ranges, the core's fields (parsed now).
    std::vector<uint8_t> ctx[2];
    std::vector<std::pair<uint64_t, uint64_t>> ranges[2];
    for (size_t c = 0; c < ncores; c++) {
        cpu[c](ctx[c]);
        cpu[c](ranges[c]);
        if (!cpu[c].ok) return fail("the CPU section is malformed");
        // the create()'s ranges must be a prefix of the saved ones
        const auto& now = cores_[c].mappedRanges();
        if (now.size() > ranges[c].size()) return fail("the saved memory map is smaller than the image's");
        for (size_t i = 0; i < now.size(); i++)
            if (now[i] != ranges[c][i]) return fail("the saved memory map differs from the image's");
    }

    // ---- APPLY ----
    for (size_t c = 0; c < ncores; c++) {
        Core& core = cores_[c];
        // the pages the run mapped on demand
        for (size_t i = core.mappedRanges().size(); i < ranges[c].size(); i++) {
            if (!core.map(ranges[c][i].first, (size_t)ranges[c][i].second))
                return fail("the re-map of 0x" + std::to_string(ranges[c][i].first) +
                            " failed: " + core.error());
        }
        // the memory: the saved chunk where there is one, else the image's
        std::map<uint64_t, const uint8_t*> saved;
        while (mem[c].left()) {
            const uint64_t a = mem[c].pod<uint64_t>();
            const uint8_t* d = mem[c].take(kChunk);
            if (!mem[c].ok) return fail("the memory section is malformed");
            saved[a] = d;
        }
        static const uint8_t kZero[kChunk] = {0};
        std::vector<uint8_t> cur(kChunk);
        for (const auto& r : core.mappedRanges()) {
            if (!carries(core, c, r)) continue;
            for (uint64_t a = r.first; a < r.first + r.second; a += kChunk) {
                const auto it = saved.find(a);
                const uint8_t* want = it != saved.end() ? it->second : baseChunk(img_, c, a);
                if (!want) want = kZero;
                if (!core.read(a, cur.data(), kChunk))
                    return fail("the read of 0x" + std::to_string(a) + " failed");
                if (memcmp(cur.data(), want, kChunk) != 0 && !core.write(a, want, kChunk))
                    return fail("the write of 0x" + std::to_string(a) + " failed");
            }
        }
        if (!core.restoreContext(ctx[c].data(), ctx[c].size())) return fail(core.error());
        core.stateIo(cpu[c]);
        if (!cpu[c].done()) return fail("the core's fields' layout differs");
    }
    mach(executed_main_); mach(panel_done_); mach(midi_bytes_in_); mach(failed_);
    {
        void* owner = state_.owner;
        mach(state_);
        state_.owner = owner;
    }
    if (!mach.done()) return fail("the machine's layout differs");
    sched_.stateIo(schd);
    timers_.stateIo(timr);
    idle_.stateIo(idle);
    ssi_.stateIo(ssi);
    forced_.stateIo(firq);
    link_.stateIo(link);
    ssrt_.stateIo(ssrt);
    if (esdhc_) {
        // the scratch model's fields -> the live one (the card file stays)
        SaveOut tmp;
        sd_scratch->stateIo(tmp);
        SaveIn back(tmp.b.data(), tmp.b.size());
        esdhc_->stateIo(back);
        esdhc_->card().overlay().swap(sd_overlay);
    }
    for (size_t c = 0; c < ncores; c++) cores_[c].flushTranslations();
    return true;
}

}  // namespace cf
