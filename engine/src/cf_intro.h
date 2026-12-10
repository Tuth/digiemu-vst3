// M12d2: the native cold boot, stage 2 - the upstream's emu/bootstrap.boot_to_ui
// (fast=False, the counted path) on emu/longrun.build's GUI flag set
// (unblock, softfloat, bitmap, dsp; edma, sdgate and esdhc on by default),
// digiemu-src 6f2d619.
//
// It starts where stage 1 parked (cf_coldboot.h) the way the upstream does:
// cold_boot saves boot.snap (pages, MMIO table, MOVEC registers, registers;
// no components) and build() restores it onto a FRESH machine. So this is a
// fresh Core with longrun.build's hooks, the parked core's pages, forced
// MMIO, control registers and registers copied in the restore's order, a
// fresh eSDHC on the same card (the cold boot's card writes carried over, as
// the upstream's card.flush() + reopen carries them), and every host-side
// counter starting at zero (the idle-spin count, the gate, the eDMA channel).
//
// The intro policy (boot_to_ui): PIT3 alone paces the intro (Pits on
// `intro_channels`, delivering), DTIM1/DTIM3 held; at the intro's exit
// (profile.intro_done + 2) the frame semaphore stops being faked, the PITs
// become (3, 2, 0) and both are released. The UI is up when the main loop
// has run more than 100 times and the front framebuffer has more than 1200
// pixels lit, checked after each 20M-instruction spin.
//
// BootPits / BootDtims / BootTimers are emu/pit.py's Pits, emu/dtim.py's
// Dtims and Timers line for line - channel lists, hold/release, the DTIM arm
// set and DTCN serving - for the boot stages. The runtime keeps cf::Timers.
//
// tools/intro_diff.py runs the upstream's boot_to_ui loop from the upstream's
// own counted-park boot.snap and compares the state at every chunk.
#pragma once
#include <cstdint>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "cf_coldboot.h"
#include "cf_engine.h"
#include "cf_esdhc.h"
#include "cf_symbols.h"

namespace cf {

// emu/pit.py's Pits.
class BootPits {
public:
    static constexpr double kIps = 4680000.0;   // INSTR_PER_SEC
    BootPits(Core& core, std::vector<int> channels, bool hold, double ips = kIps);
    void release() { held = false; }
    // -> the deadline (absolute instruction count); false = None.
    bool deadline(uint64_t done, double* d);
    uint64_t step(uint64_t done);
    void service(uint64_t done);

    std::vector<int> channels;
    bool held;
    double ips;
    double next[4] = {0, 0, 0, 0};
    bool has_next[4] = {false, false, false, false};   // next[ch] is not None
    uint64_t now = 0;
    std::set<int> pending;
    uint64_t fired[4] = {0, 0, 0, 0}, missed[4] = {0, 0, 0, 0};

private:
    bool period(int ch, double* p);
    bool nothingDue(uint64_t done) const;
    Core& core_;
};

// emu/dtim.py's Dtims (clear_stale=True).
class BootDtims {
public:
    BootDtims(Core& core, std::vector<int> channels, bool hold, double ips = BootPits::kIps,
              bool clear_stale = true);
    bool install(std::string* why);   // the arm write hooks + the DTCN read hooks
    void release() { held = false; }
    bool deadline(uint64_t done, double* d);
    uint64_t step(uint64_t done);
    void service(uint64_t done);

    std::vector<int> channels;
    bool held;
    double ips;
    double next[4] = {0, 0, 0, 0};
    bool has_next[4] = {false, false, false, false};
    uint64_t now = 0, clock = 0;
    std::set<int> pending, arm;
    std::vector<int> stale;
    uint64_t fired[4] = {0, 0, 0, 0}, missed[4] = {0, 0, 0, 0};

private:
    struct Ctx { BootDtims* self; int ch; };
    static void onArm(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onCount(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    void serveCount(int ch);
    bool period(int ch, double* p);
    bool nothingDue(uint64_t done) const;
    Core& core_;
    std::vector<std::unique_ptr<Ctx>> ctx_;
};

// emu/dtim.py's Timers(pit, dtim).
class BootTimers {
public:
    BootTimers(Core& core, std::vector<int> pit_channels, bool pit_hold,
               std::vector<int> dtim_channels, bool dtim_hold, bool clear_stale = true)
        : pit(core, pit_channels, pit_hold),
          dtim(core, dtim_channels, dtim_hold, BootPits::kIps, clear_stale) {}
    uint64_t now() const { return pit.now; }
    void setNow(uint64_t v) { pit.now = v; dtim.now = v; }
    void release() { pit.release(); dtim.release(); }
    uint64_t step(uint64_t done) {
        const uint64_t a = pit.step(done), b = dtim.step(done);
        return a < b ? a : b;
    }
    void service(uint64_t done) { pit.service(done); dtim.service(done); }
    BootPits pit;
    BootDtims dtim;
};

// M14: the Digitone's second CPU in the first boot - emu/dsplink.py's DspCpu
// in its batch mode (renders in line at the main CPU's step boundaries, so
// the boot is deterministic), digiemu-src 6f2d619.
//
// The two CPUs share a 128 KB dual-port RAM: one 1 MiB host buffer, mapped at
// 0x10000000 on the main core (before the restore fills it) and at 0 on the
// DSP. The main CPU's PB6 is the DSP's reset: its release builds the DSP's
// engine (section 7 at 0x40000400, its MOVEC sites, the exceptions, the
// buffer, the FPGA/PIT1 read stubs, the PG2 write hooks) and starts it at
// 0x40000b92. The DSP's PG2 edges become edge-port pulses into the main
// CPU (EPFR bit 4, vector 68); the main CPU's PA4 edges become the DSP's
// vector 96 (DTIM0 capture, level 3). While it boots, the DSP runs as long as
// the main CPU ran (at most 4 x 200k a step); once it has reached its idle
// loop (0x40000b90) it runs only from an interrupt, to its idle loop.
class BootDsp {
public:
    static constexpr uint32_t kWindow = 0x10000000, kDspWindow = 0;
    static constexpr uint32_t kDspLoad = 0x40000400, kDspEntry = 0x40000b92,
                              kDspIdle = 0x40000b90, kDspInitialSp = 0x8000FFEC;
    static constexpr int kDspVector = 96, kDspLevel = 3, kVector = 68;
    static constexpr uint64_t kPendingStep = 2048, kBootSlice = 200000,
                              kRenderCap = 2000000;
    static constexpr double kPerBlock = 3.87;

    BootDsp(Core& main, const std::vector<uint8_t>& s7, const std::string& dll);
    ~BootDsp();
    // The shared window and the main-side hooks (reset, PA4): before the
    // restore, as the upstream's constructor runs before it.
    bool install(std::string* why);
    // restore_checkpoint_state from `prev` (settle_ui's reopen): the link's
    // counters and, when the DSP is out of reset, a fresh DSP engine with
    // prev's pages (not the window), control registers and registers.
    bool restoreFrom(BootDsp& prev, std::string* why);
    // The async-source protocol (longrun.spin): 0 = None.
    uint64_t step(uint64_t done);
    void service(uint64_t done);

    Core* dsp() { return dsp_.get(); }
    bool booted() const { return booted_; }
    bool idle() const { return idle_; }
    uint32_t pc() const { return pc_; }

    uint64_t pulses = 0, irqs = 0, edges = 0, now = 0, last = 0, renders = 0;
    uint64_t dsp_instructions = 0;
    int pa4 = 0, pg2 = 0;
    uint64_t f_release = 0, f_reset = 0, f_boot = 0, f_irq = 0, f_pa4 = 0, f_dsp_irq = 0;
    std::string error;          // the last DSP run's engine error

private:
    static void onResetRelease(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onResetAssert(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onPa4(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onPg2(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onStub(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    bool newMachine(std::string* why);
    void resetReleased();
    void resetAsserted();
    void pulse();
    bool deliver();
    void run(uint64_t instructions);
    bool serviceDsp(uint64_t elapsed);

    Core& m_;
    std::vector<uint8_t> s7_;
    std::string dll_;
    std::vector<uint8_t> buf_;          // the shared RAM (1 MiB, 128 KB used)
    std::unique_ptr<Core> dsp_;
    uint32_t pc_ = 0;
    bool idle_ = false, booted_ = false;
};

class IntroBoot {
public:
    struct Options {
        std::string dll;                  // the patched Unicorn
        std::string card;                 // the +Drive image (read-only); "" = blank
        std::vector<int> intro_channels{3};
        bool except_frame_sem = true;
    };
    struct Stats {
        uint64_t spin = 0, yields = 0, kicks = 0, clamps = 0, reads = 0;
        uint64_t satisfied = 0, set_pixel = 0, get_pixel = 0;
        uint64_t tx_bytes = 0, tx_transfers = 0, tx_delivered = 0, tx_pending = 0;
        uint64_t dsp_polls = 0, dsp_words = 0, dsp_bursts = 0, uart_out = 0;
        uint64_t mainloop = 0, intro_done = 0, idle_tick_yields = 0;
        uint64_t gate_sets = 0, gate_clears = 0, gate_senses = 0;
        int driven = 0;
        // settle_ui's FrameCounter and job_pump hits.
        uint64_t job_pump = 0, frames = 0, overlays = 0, run = 0;
        int last_lit = 0;
    };

    IntroBoot();
    ~IntroBoot();
    // From the parked stage 1 (cold.core() is left as it is).
    bool create(ColdBoot& cold, const Options& o, std::string* why);
    // M12d3: stage 3 (settle_ui) from a finished intro, as gui.snap is
    // reopened: a fresh core, the eSDHC's and the timers' checkpoint state
    // carried, the TX channel's pending completions carried, the frame counter
    // on panel_diff. `prev` is left as it is.
    bool createSettle(IntroBoot& prev, const Options& o, std::string* why);
    bool settling() const { return settle_; }
    // M12d3: the machine as the native boot image (DGNATIVE2) - what
    // snap_import.cpp makes of the snapshot settle_ui saves of it.
    bool saveImage(std::vector<uint8_t>& out, std::string* why);
    // longrun.spin(m, pc, instrs, pits=timers), counted: whole deadline steps
    // until at least `instrs` ran. -> false and *stop when the emulator
    // stopped (an unhandled vector, pc zero).
    bool spin(uint64_t instrs, uint64_t* executed, std::string* stop);
    // boot_to_ui's verdict pieces: the front buffer's lit pixels (-1 = no
    // buffer) and the PIT3 vector slot.
    int lit();
    uint32_t pit3Slot();

    Core& core() { return core_; }
    BootTimers& timers() { return *timers_; }
    const Stats& stats() const { return st_; }
    Esdhc* esdhc() { return esdhc_.get(); }
    const std::set<uint32_t>& neverFake() const { return never_fake_; }
    const std::set<uint32_t>& skip() const { return skip_; }
    // M14: the Digitone's DSP link (null on every other product)
    BootDsp* dspLink() { return dsp_.get(); }
    // the DSP's status word (dsp_status): 2 = running, 1 = DSP BOOT FAILURE;
    // -1 = not a Digitone, or unreadable
    int64_t dspStatus();

private:
    static void onFlashRead(uc_engine*, uint64_t, uint32_t, void*);
    static void onPend(uc_engine*, uint64_t, uint32_t, void*);
    static void onDepack(uc_engine*, uint64_t, uint32_t, void*);
    static void onTxWait(uc_engine*, uint64_t, uint32_t, void*);
    static void onHalt(uc_engine*, uint64_t, uint32_t, void*);
    static void onSetPixel(uc_engine*, uint64_t, uint32_t, void*);
    static void onGetPixel(uc_engine*, uint64_t, uint32_t, void*);
    static void onSatisfy(uc_engine*, uint64_t, uint32_t, void*);
    static void onIntroDoneSkip(uc_engine*, uint64_t, uint32_t, void*);
    static void onMainloop(uc_engine*, uint64_t, uint32_t, void*);
    static void onHandover(uc_engine*, uint64_t, uint32_t, void*);
    static void onJobPump(uc_engine*, uint64_t, uint32_t, void*);
    static void onFrame(uc_engine*, uint64_t, uint32_t, void*);
    bool build(const std::vector<uint8_t>& img, const std::vector<uint8_t>& flash,
               const Profile& prof, Core& from, Esdhc* from_sd, IntroBoot* prev,
               const std::vector<uint8_t>& s7, const Options& o, std::string* why);
    static void onSerq(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onDspRead(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onDspWrite(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onDspLatch(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onUartRead(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onUartWrite(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onGateSet(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onGateClear(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onGateSense(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);
    static void onForced(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void*);

    // emu/edma.py's TxChannel (UART8 TX, channel 35, vector 155).
    uint64_t txRun();
    bool txDeliver();
    // emu/idletick.py's IdleTick (an async source of spin()).
    bool idleInLoop();
    int idleNothingElse();   // 1 true, 0 false, -1 None
    bool idleSample();

    Core core_;
    Profile prof_;
    Stats st_;
    std::vector<uint8_t> img_, flash_;
    std::unique_ptr<Esdhc> esdhc_;
    std::unique_ptr<BootTimers> timers_;
    std::vector<std::shared_ptr<void>> sf_hooks_;
    std::set<uint32_t> never_fake_, skip_, skip_callers_;
    uint32_t completion_sem_ = 0, frame_sem_ = 0, ui_frame_sem_ = 0;
    struct Forced { IntroBoot* self; uint32_t addr, value; };
    std::vector<std::unique_ptr<Forced>> forced_;
    bool idle_tick_ = false, settle_ = false;
    int min_lit_ = 1200;
    uint32_t current_tcb_ = 0, prio_heads_ = 0, slots_ = 0;
    uint32_t dsp_polls_since_write_ = 0;
    std::vector<uint8_t> s7_;
    std::unique_ptr<BootDsp> dsp_;
    uint64_t tx_pending_ = 0;
};

}  // namespace cf
