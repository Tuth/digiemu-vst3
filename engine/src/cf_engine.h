// cf_engine.h - the native engine's core: the patched Unicorn (QEMU TCG) with
// a hook-free, count-based two-CPU scheduler and a native MMIO dispatch.
//
// Architecture rules, each one measured (see STATE.json):
//  1. NO per-instruction hook on the hot path. The budget hook
//     (uc_digikit_add_budget_hook) costs 38% of the engine's throughput
//     (192 -> 118 Minstr/s), so the scheduler asks for an exact instruction
//     count until the next computed deadline instead of trapping.
//  2. The MMIO is dispatched in C++ (no Python, no FFI): one C-level memory
//     hook per peripheral region, each with its own counters.
//  3. The two ColdFires are stepped in lockstep quanta, so the emulated time
//     of the two CPUs stays in sync (the Digitone renders its FM voices on
//     the second CPU).
//  4. The guest's memory is mapped ON DEMAND, exactly like the upstream
//     (emu/harness.py:155 installs the UC_HOOK_MEM_INVALID hook and
//     _fault -> ensure() maps the 1 MiB page the guest just touched). A
//     snapshot records only the pages that were mapped at save time, so the
//     firmware's first access to a page the snapshot never held is a normal
//     event, not a fault to die on.
#pragma once

#include <unicorn/unicorn.h>

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "cf_state.h"

namespace cf {
class UsbOtg;

// The SSI source lives in cf_periph.h, which includes this header; the
// scheduler only needs its pointer.
class SsiDma;

class Timers;
class SsiDma;
class DspLink;
class ForcedIrqs;

// THE SLICE's LENGTH AND THE TRANSMIT INTERRUPT's RAISES (the two
// engines' NUMBERS, FOR THE ALIGNED's TABLE). DECLARED HERE BECAUSE THE
// TABLE LIVES IN cf_dsp.cpp AND THE COUNTERS IN cf_periph.cpp.

// THE STEP's COMPETITION: WHAT EACH SOURCE OFFERED AT THE LAST BOUNDARY
// AND WHICH ONE WON THE MINIMUM.
//
// The upstream's spin() (emu/longrun.py:1047-1053) BUILDS
// `steps = [pits.step(...)] + [event.step(...) FOR EVERY async_event]` AND
// TAKES `min(steps)` - **SO THE RENDER's BOUNDARY IS DECIDED BY THIS
// COMPETITION**, AND THE STEPS ARE THE NUMBERS THAT SAY WHICH SOURCE
// WON IT. THE NATIVE HAS TWO SOURCES (THE TIMERS AND THE SSI); THE
// UPSTREAM HAS MORE - SO THE TABLE SAYS WHICH ONE WON, AND THE OTHER
// SOURCE's OFFER IS PRINTED BESIDE IT.
//
// MEASURED (Phase 11bv): THE NATIVE's r1/r2/r4's SLICES WERE 42,666/42,667
// WHERE THE ORACLE's WERE 2,048 - THE TIMERS' PENDING_STEP (2048,
// emu/pit.py:132-137) AGAINST THE SSI's HALF-BUFFER's DEADLINE. **SO THE
// COMPETITION IS THE PLACE TO LOOK**, NOT THE RENDER.
// 0 = the timers won, 1 = the SSI won, 2 = neither (the budget's limit).

// The upstream's page size (emu/harness.py:48, PAGE = 0x100000). The guest's
// memory is mapped in these pages, and the on-demand mapping uses the same
// granularity.
constexpr uint64_t kPageSize = 0x100000;

#define DK_CHANNELS 64

// The native budget's state struct, EXACTLY as the patch declares it
// (patches/unicorn-2.1.4-m68k-digikit-accel.patch):
//   struct uc_digikit_budget { int64_t left; int64_t blocks; };
//
// The upstream's block accounting (emu/native.py:130, NativeBudget): the
// hook fires at every TRANSLATION BLOCK (about 3.87 instructions each),
// the engine stops at a BLOCK BOUNDARY, and the count reported back is
// the blocks entered times PER_BLOCK - an ESTIMATE, not an instruction
// count.
struct DigikitBudget {
    int64_t left;    // blocks still allowed in this step
    int64_t blocks;  // blocks entered
};

// The native eDMA's state struct, EXACTLY as the patch declares it
// (patches/unicorn-2.1.4-m68k-digikit-accel.patch, lines 78-92). The patch
// writes into the arrays, so this struct's size is checked against the
// DLL's own uc_digikit_edma_size() before it is used - a mismatch would be
// a buffer overrun, not a subtle difference.
struct DigikitEdma {
    uint32_t tcd_base;
    uint32_t map_page;
    uint64_t claimed;
    uint16_t pending[DK_CHANNELS];
    uint8_t deferred[DK_CHANNELS];
    uint8_t any_deferred;
    uint8_t pad[7];
    uint64_t transfers[DK_CHANNELS];
    uint64_t links[DK_CHANNELS];
    uint64_t bytes[DK_CHANNELS];
    uint64_t refused[DK_CHANNELS];
    uint64_t ndeferred[DK_CHANNELS];
    uint64_t links_ignored[DK_CHANNELS];
};

// A peripheral's address window and its access counters.
struct MmioRegion {
    uint64_t base = 0;
    uint64_t size = 0;
    const char* name = "";
    // How many bytes the memory hook covers. The upstream installs its hooks
    // PER REGISTER (emu/modelboard.py: begin=PANEL_DATA, end=PANEL_DATA + 1),
    // and the patched Unicorn's fast-mem path is sensitive to wide hooks: a
    // page-wide hook marks the whole page TLB_WATCHPOINT and takes it on the
    // slow path - and with it the first instruction fetch faults as
    // unmapped.
    uint64_t hook_bytes = 4;
};

struct MmioCounters {
    uint64_t reads = 0;
    uint64_t writes = 0;
    uint64_t last_addr = 0;
    uint64_t last_value = 0;
};

// One invalid access, aggregated per 1 MiB page. The upstream keeps the same
// record (emu/harness.py: fault_pages) so the unmodeled hardware can be
// REPORTED instead of hidden: an unmapped peripheral that reads as zero
// looks exactly like a firmware bug.
//
// The ADDRESS is the measurement. The PC is only where the access happened to
// be noticed - the handoff's Step 2 rule, after a session confused the PC
// with the fault address.
struct FaultRecord {
    uint64_t page = 0;       // the 1 MiB page base
    uint64_t address = 0;    // the first address touched in this page
    uint64_t pc = 0;         // the PC of the first touch
    uint64_t count = 0;      // the accesses in this page
    uint64_t reads = 0;
    uint64_t writes = 0;
    uint64_t fetches = 0;
    bool blocked = false;    // the page could not be mapped (the run stops)
};

// The MOVEC control registers (Rc -> value), the upstream's ctlregs.
//
// MOVEC is a PRIVILEGED instruction that the PATCHED Unicorn ABORTS on
// (measured: tools/movec_probe.py - "MOVEC #0x801,D0 raised: UcError()").
// The upstream intercepts it in a software hook (emu/harness.py:469-482)
// and keeps the control registers in a dictionary; the native engine does
// the same, with the same encoding:
//
//     ext = the extension word at addr+2
//     rc  = ext & 0x0FFF          the control register
//     rn  = (ext >> 12) & 7       the register number
//     is_a = (ext >> 15) & 1      1 = an address register
//
//     0x4E7A: MOVEC Rc,Rn  (read the control register into Rn)
//     0x4E7B: MOVEC Rn,Rc  (write Rn into the control register)
using CtlRegs = std::map<uint16_t, uint32_t>;

// One ColdFire: the Unicorn engine, its memory map and its MMIO counters.
class Core {
public:
    Core();

    // THE ENGINE's STATE (THE **CLOCK **AND **THE **COUNTERS**) - **ONE
    // PER **cf::Machine** (THE **MULTI-INSTANCE's SAFETY**).
    void setState(EngineState* state) {
        state_ = state;
    }
    EngineState* state() const {
        return state_;
    }
    ~Core();

    // Resolve the Unicorn API from the patched DLL at run time (no import
    // library, no build-time dependency: the same DLL the oracle uses).
    bool loadApi(const std::string& dll);
    bool create(const char* name);
    void destroy();

    bool map(uint64_t base, size_t size);
    // Zero-copy: map HOST memory into the guest. The TCD window (0xFC045000)
    // is a plain 32-byte descriptor array in RAM, so it does not need an MMIO
    // hook at all - the guest writes it at native TCG speed and the host
    // reads the same bytes.
    bool mapPtr(uint64_t base, size_t size, void* ptr);
    // Map the stack and point A7 at its top (the stack grows down). Without
    // this the guest's very first stack access hits address 0.
    bool setupStack(uint64_t base, size_t size);
    bool write(uint64_t base, const void* data, size_t size);
    bool read(uint64_t base, void* data, size_t size);
    // Drop all translated blocks (between runs only; see the .cpp).
    bool flushTranslations();
    uint64_t countedCalls() const { return counted_calls_; }
    uint64_t freeCalls() const { return free_calls_; }

    void setPc(uint64_t pc);
    uint64_t pc() const;
    // A general-purpose register (the Unicorn's m68k register ids).
    void setReg(int reg, uint32_t value);
    uint32_t reg(int reg) const;

    // The count-based run: the core executes exactly `count` instructions
    // (or until it faults). No per-instruction hook is installed.
    bool run(uint64_t count, uint64_t* executed = nullptr);

    // The step's end.
    //
    // The upstream's own mechanism (emu/longrun.py:897-932): the fast
    // stepper's budget `left` is set to 0 by a hook, and the block hook
    // then calls uc_emu_stop() - so the step ends AT that instruction,
    // not at the instruction count it was given. The upstream uses it
    // for the audio render: "this hook ends the step as the render
    // returns, right before the rte that drops the IPL" (emu/ssi.py:
    // 623-626). The waiting sources are then served at the first
    // boundary AFTER the mask has dropped.
    //
    // The native does it at the NEXT boundary instead (the scheduler's
    // step-end request, which the harness turns into a one-instruction
    // step). A mid-run uc_emu_stop would be WRONG here: Core::run(count)
    // credits the full count when the run is cut short, so sched.now_
    // would advance by the unexecuted count and the SSI's and the
    // timers' deadlines would drift forward.

    // The run with an UNTIL address: the core stops when it reaches it
    // (the upstream's own way of running the DSP: emu/dsplink.py:_run
    // does uc.emu_start(self.pc, DSP_IDLE, count=instructions), so the
    // DSP stops at its idle loop instead of at an instruction count).
    bool runUntil(uint64_t count, uint64_t until, uint64_t* executed = nullptr);

    // The FREE run to an UNTIL address with NO per-block hook (the fast
    // DSP render): no count, no budget hook (removed if the boot left it
    // installed) - the engine runs translated code until it reaches
    // `until`. At `until` already, nothing is run.
    bool runFree(uint64_t until);

    // THE BLOCK-BUDGET RUN (the upstream's own accounting).
    //
    // The upstream runs BOTH cores BY BLOCKS, NOT BY AN INSTRUCTION
    // COUNT (emu/longrun.py:873-932, emu/dsplink.py:426-443): the
    // budget hook fires at every TRANSLATION BLOCK (about 3.87
    // instructions each) and the engine stops at a BLOCK BOUNDARY.
    //
    // The native ran by emu_start's `count` - an exact instruction
    // count - so the DSP stopped at a DIFFERENT instruction and its
    // render ended mid-arithmetic. MEASURED: the two engines' TX
    // streams were BIT-IDENTICAL for 10,315 bytes and then diverged by
    // ONE LSB, and the difference fed back into the signal.
    //
    // `left` is the number of blocks allowed (the upstream's
    // max(1, int(instructions / PER_BLOCK)) for the DSP and
    // ceil(step / PER_BLOCK) for the main core). The returned count is
    // the blocks entered times PER_BLOCK - the upstream's own estimate.
    //
    // CF_NO_BUDGET: the old count-based run, so the two can be compared.
    // THE **SPEED's OPTIONS (THE **M5's LEVER**): **THE **UPSTREAM's LIVE's
    // **MODE **TURNS **THESE **ON** (emu/native.py): **`NATIVE_RTE`** = 1,
    // **`NO_MEM_EXIT`** = 2, **`NO_HOOK_PC_SYNC`** = 4. **THE **COUNTED's
    // **GATE **MUST **NOT **USE **THEM** (THE **GATE **IS **THE
    // **BIT-EXACT's PATH**).
    bool enableSpeedOptions(uint32_t options);
    uint32_t speedOptions() const { return speed_options_; }
    uint32_t speedOptionsSupported() const { return speed_options_supported_; }
    // THE **STEP's END (THE **UPSTREAM's **`stepper.left = 0`**): **THE
    // **ENGINE **STOPS **AT **THE **NEXT's BLOCK's BOUNDARY** - **THE
    // **FAST's IDLE **USES **THIS **TO **END **THE **STEP **AT **THE
    // **SPIN**.
    void stopEmulation();
    bool runBudget(uint64_t left, uint64_t until, uint64_t* executed = nullptr);
    // The budget hook's state (the upstream's stepper.left / .blocks).
    void setBudgetLeft(int64_t v);
    int64_t budgetLeft() const;
    void setBudgetBlocks(int64_t v);
    int64_t budgetBlocks() const;
    bool budgetInstalled() const { return budget_.left || budget_.blocks || budget_hook_; }

    // The native MMIO dispatch: one C-level hook per region. The callback
    // is C++ (no Python), so an access costs a direct call.
    void installMmio(const std::vector<MmioRegion>& regions);
    const MmioCounters& counters(size_t region) const { return counters_[region]; }
    size_t regionCount() const { return counter_count_; }

    // The on-demand page mapping (the upstream's UC_HOOK_MEM_INVALID hook,
    // emu/harness.py:155). The guest's memory is mapped when it is first
    // touched, and every such touch is recorded.
    bool installDemandPaging();
    // M12d: the upstream's Machine.ensure - map the 1 MiB page around
    // `address` if it is not mapped yet (the cold boot's flash HLE).
    bool ensure(uint64_t address) { return isMapped(address) || mapOnDemand(address); }
    // M12d: the upstream's Machine.poke/peek - guest memory written or read
    // from INSIDE a memory hook, where mapping a page is unsafe. A write to a
    // page that is not mapped yet is held and made when the page is mapped
    // (by the guest's own first access, or ensure()); a read of such a page
    // sees zeros with the held writes on top. Mapped pages: plain access.
    bool poke(uint64_t address, const void* data, size_t size);
    bool peek(uint64_t address, void* out, size_t size);
    // Map every page poke() still holds writes for (outside emulation).
    void flushPending();
    const std::vector<FaultRecord>& faults() const { return faults_; }
    uint64_t faultTotal() const { return fault_total_; }
    // True when an invalid access could not be mapped (the address is inside
    // a mapped region but is not accessible) - the run cannot continue.
    bool faultBlocked() const { return fault_blocked_; }
    // The address of the last invalid access (the measurement, not the PC).
    uint64_t lastFaultAddress() const { return last_fault_addr_; }

    // The MOVEC interception. The PATCHED Unicorn ABORTS on MOVEC
    // (measured: tools/movec_probe.py), so the instruction has to be
    // emulated in software - exactly as the upstream does
    // (emu/harness.py:469-482).
    //
    // The hook is installed PER ADDRESS: the MOVEC opcodes are found by
    // scanning the image once, and only those addresses get a hook. A
    // global UC_HOOK_CODE would fire on every instruction and cost the
    // engine 2-4x (the upstream's own measurement, emu/harness.py:435).
    bool installMovecHooks(const std::vector<std::pair<uint64_t, std::vector<uint8_t>>>& pages);
    // The control registers, the upstream's ctlregs. The snapshot's saved
    // values go in here before the run.
    CtlRegs& ctlregs() { return ctlregs_; }
    const CtlRegs& ctlregs() const { return ctlregs_; }
    uint64_t movecCount() const { return movec_count_; }
    // The number of MOVEC sites found in the image (the upstream's count).
    size_t movecSites() const { return movec_sites_; }

    // Install a write hook over one byte. The upstream installs its hooks
    // the same way (emu/ssi.py:163).
    //
    // The hook goes through the Core, because the Unicorn API is resolved
    // at run time from the patched DLL - there is no import library to
    // link against.
    // A code hook over an address range: the callback gets the address
    // of every instruction executed inside it. The upstream's GUI counts
    // the DSP's own way in (emu/harness.py), and so must we.
    bool installCodeHook(uint64_t address, uint64_t end,
                          void (*cb)(uc_engine*, uint64_t, uint32_t, void*),
                          void* user_data);

    bool installWriteHook(uint64_t address, uint64_t end,
                          uc_hook_type type, void* callback, void* user_data);

    // Install the exception dispatcher.
    //
    // The upstream's Machine.install_exceptions (emu/harness.py:530-563):
    // a UC_HOOK_INTR hook that turns the exception into a vector, and the
    // native rte (the patched library's own ColdFire return, so no Python
    // call per return).
    //
    // The `trap #N` the RTOS uses as its scheduler yield arrives here as
    // well: the frame must resume AFTER the trap, or the task re-traps the
    // instant the scheduler restores it (the upstream's note in
    // emu/harness.py:587-594).
    //
    // A vector with no handler is a HALT: the upstream stops the run and
    // says which vector it was ("unhandled vector %d"), because a run that
    // silently continues is worse than a run that stops and says why.
    bool installExceptions();
    // The vector that could not be delivered, or 0.
    uint32_t unhandledVector() const { return unhandled_vector_; }
    // The number of exceptions delivered.
    uint64_t exceptions() const { return exceptions_; }

    const std::string& error() const { return error_; }

    // Raise an interrupt: push the exception frame and jump to the
    // handler.
    //
    // The upstream's Machine.raise_vector (emu/harness.py:583-663):
    //  * the vector table is at the VBR the firmware programmed with MOVEC
    //    (the control register 0x801), or 0x40000000 if it never did;
    //  * a handler has to be CODE: in the cached DDR or the SRAM. An
    //    empty slot (zero) is not a handler and the vector is refused;
    //  * the frame is 8 bytes: the format word, the SR and the PC;
    //  * the live SR gets S set (the CPU is in supervisor mode inside the
    //    handler) and, for an asynchronous interrupt, the IPL raised to
    //    the source's level so a same-or-lower-level source cannot
    //    re-enter.
    //
    // The SR in the FRAME is the interrupted SR, and it is read from the
    // CPU. The patched Unicorn's SR read is non-destructive and returns
    // the COMPUTED condition codes (patches/
    // unicorn-2.1.4-m68k-hook-ccr-sync.patch: "A read must not mutate
    // cc_op"), so the frame carries the real flags - which is what the
    // upstream's srtrap trampoline exists to achieve, and what the
    // patched library gives for free.
    //
    // -> true when the vector was taken.
    bool raiseVector(uint16_t vector, int level = -1, bool fromInstruction = false);
    // THE DIAGNOSTIC HOOK (THE HARNESS's INSTRUMENT): EVERY RAISE, WITH
    // ITS VECTOR AND ITS LEVEL. THE UPSTREAM'S raise_vector HAS THE SAME
    // SHAPE, SO THE TWO TIMELINES CAN BE COMPARED DIRECTLY.
    void (*raise_hook)(uint16_t, int, uint32_t, void*) = nullptr;
    // THE **HOOK's CONTEXT (THE **MULTI-INSTANCE's SAFETY**): **THE
    // raise_hook IS **A **PLAIN **FUNCTION's POINTER **WITHOUT **A
    // **CONTEXT**, **SO **THE **CONTEXT **COMES **HERE** - **AND **THE
    // **CALL **PASSES **IT **ON** (cf_engine.cpp's THE raise's CALL**).
    void* raise_hook_ctx = nullptr;
    // The VBR the firmware programmed, or the upstream's default.
    uint32_t vectorBase() const;

    // The exception frame's layout: the format word, the SR, the PC.
    static constexpr uint16_t kVectorFormat = 0x4000;
    static constexpr uint32_t kDefaultVbr = 0x40000000;

    // The native eDMA: the software-started channels. The patched Unicorn
    // runs the major loop itself, reading the TCDs from the guest's own
    // memory (patches/unicorn-2.1.4-m68k-digikit-accel.patch:496 -
    // uc_digikit_edma_install), so no copy of the descriptors is needed.
    //
    // `claimed` is the mask of the channels another model drives: the
    // upstream's own set (emu/edma_sw.py:424) is {35, 48, 50, 52, 54, 59}.
    // A claimed channel is ignored by the native side, so a peripheral's
    // transfers are not done twice.
    //
    // The struct's size is CHECKED against the DLL's own
    // uc_digikit_edma_size() - the patch writes into the struct's arrays,
    // so a mismatch would be a buffer overrun, not a subtle difference.
    bool installEdma(uint64_t tcd_base, uint64_t map_page, uint64_t claimed);
    // The eDMA's own counters, for the report.
    uint64_t edmaTransfers(int channel) const;
    uint64_t edmaBytes(int channel) const;
    uint64_t edmaRefused(int channel) const;
    uint64_t edmaDeferred(int channel) const;
    uint64_t edmaPending(int channel) const;
    uint64_t edmaTotalTransfers() const;
    bool edmaAvailable() const { return edma_installed_; }
    // M12a: the core's save/restore. The CPU's whole register file is
    // Unicorn's own context (uc_context_save: every CPUM68KState field up
    // to end_reset_fields - the EMAC, the FPU, the VBR, the CC flags).
    template <class A> void stateIo(A& a) {
        a(counted_calls_); a(free_calls_); a(fault_total_);
        a(last_fault_addr_); a(fault_blocked_); a(faults_); a(ctlregs_);
        a(movec_count_); a(edma_); a(budget_); a(exceptions_);
        a(unhandled_vector_);
    }
    bool saveContext(std::vector<uint8_t>& out);
    bool restoreContext(const uint8_t* data, size_t size);
    const std::vector<std::pair<uint64_t, uint64_t>>& mappedRanges() const {
        return mapped_ranges_;
    }
    bool isPtrRange(uint64_t base) const;
    const std::string& name() const { return name_; }
    uc_engine* raw() const { return uc_; }

private:
    Core(const Core&);
    Core& operator=(const Core&);
    Core(Core&&) = delete;
    Core& operator=(Core&&) = delete;

    // The invalid-memory callback. The user_data is the Core itself.
    static bool invalid_hook_cb(uc_engine* uc, uc_mem_type type,
                                uint64_t address, int size, int64_t value,
                                void* user_data);
    // Map the 1 MiB page (or the 4 KiB page, if the big one overlaps an
    // existing mapping) around `address`. False when it cannot be mapped.
    bool mapOnDemand(uint64_t address);
    // Is the address inside one of the engine's mapped regions?
    bool isMapped(uint64_t address);

    // The MOVEC code hook. The user_data is the Core.
    static void movec_hook(uc_engine* uc, uint64_t address, uint32_t size,
                           void* user_data);
    // The exception dispatcher. The user_data is the Core.
    static void intr_hook(uc_engine* uc, uint32_t intno, void* user_data);

    void* mod_ = nullptr;
    uc_engine* uc_ = nullptr;
    uint64_t counted_calls_ = 0, free_calls_ = 0;   // emu_start: count>0 / count==0
    std::string name_;
    std::string error_;
    // THE ENGINE's STATE (THE **CLOCK **AND **THE **COUNTERS**).
    EngineState* state_ = nullptr;
    uint32_t options_ = 0;
    std::vector<MmioRegion> regions_;
    // The counters live in a heap array, NOT in a vector: the hook's
    // user_data points at them, so their addresses must never change.
    std::unique_ptr<MmioCounters[]> counters_;
    size_t counter_count_ = 0;
    std::vector<uc_hook> hooks_;
    // The mapped ranges, so the on-demand mapping never maps a page twice
    // (uc_mem_map over an existing range fails with UC_ERR_MAP).
    std::vector<uint64_t> ptr_ranges_;   // M12a: the mapPtr'd (shared) ranges
    std::vector<std::pair<uint64_t, uint64_t>> mapped_ranges_;
    // poke()'s held writes: page base -> [(address, bytes)], in order.
    std::map<uint64_t, std::vector<std::pair<uint64_t, std::vector<uint8_t>>>> pending_;
    void applyPending(uint64_t base, uint64_t size);
    // The invalid-access records, one per 1 MiB page.
    std::vector<FaultRecord> faults_;
    uint64_t fault_total_ = 0;
    uint64_t last_fault_addr_ = 0;
    bool fault_blocked_ = false;
    // One hook per invalid-access kind (read/write/fetch, unmapped/prot).
    uc_hook invalid_hooks_[6] = {0, 0, 0, 0, 0, 0};
    // The MOVEC state: the control registers and the counters.
    CtlRegs ctlregs_;
    uint64_t movec_count_ = 0;
    size_t movec_sites_ = 0;
    std::vector<uc_hook> movec_hooks_;
    std::vector<uc_hook> code_hooks_;
    // The native eDMA: the state struct the patch writes into, and the two
    // hooks it installs (the write hook and the read hook).
    DigikitEdma edma_{};
    uc_hook edma_hw_ = 0;
    uc_hook edma_hr_ = 0;
    // The native budget: the state struct the patch writes into, and the
    // hook it installs (the block hook). THE UPSTREAM'S ACCOUNTING -
    // emu/native.py:130, NativeBudget.
    DigikitBudget budget_{};
    // THE **SPEED's OPTIONS (THE **WHAT **WAS **ASKED **FOR **AND **THE
    // **WHAT **THE **DLL **SUPPORTED** - **THE **READ-BACK **IS **THE
    // **TRUTH**).
    uint32_t speed_options_ = 0;
    uint32_t speed_options_supported_ = 0;
    uc_hook budget_hook_ = 0;
    bool edma_installed_ = false;
    // The exception dispatcher.
    uc_hook intr_hook_ = 0;
    uint32_t unhandled_vector_ = 0;
    uint64_t exceptions_ = 0;
};

// The two-CPU scheduler: the Digitone's main CPU and its DSP CPU, stepped in
// lockstep quanta. The quantum comes from the timer deadlines (the PIT and
// the DTIM); until the native timers exist, a fixed quantum is used and the
// harness measures what it costs.
class Scheduler {
public:
    // The DSP's idle loop: the address the upstream's DSP parks at
    // (emu/dsplink.py: DSP_IDLE = 0x40000b90). The DSP's run stops there
    // (the upstream's own uc.emu_start(self.pc, DSP_IDLE, count=...)),
    // so a quantum always ends at the same place the upstream's does.
    static constexpr uint64_t kDspIdle = 0x40000B90;
public:
    Scheduler(Core& a, Core& b, EngineState* state)
        : a_(a), b_(b), state_(state) {}

    // THE **THREADED's DSP (THE **UPSTREAM's `threaded`): **THE **DSP's
    // **CORE **BELONGS **TO **THE **WORKER** - **=>** **THE **SCHEDULER
    // **MUST **NOT **STEP **IT** (TWO's THREADS **ON **ONE's UNICORN
    // **ENGINE **IS **A **SEGFAULT** - **THE **FIRST's VERSION **DID
    // **EXACTLY **THAT**).
    void setThreadedDsp(bool on) { threaded_dsp_ = on; }
    bool threadedDsp() const { return threaded_dsp_; }

    void setQuantum(uint64_t instructions) { quantum_ = instructions; }
    uint64_t quantum() const { return quantum_; }

    // One quantum on each core: the count-based run, no hooks.
    template <class A> void stateIo(A& a) { a(total_); a(now_); a(quantum_); }
    bool step(uint64_t* executed_a = nullptr, uint64_t* executed_b = nullptr);

    uint64_t totalExecuted() const { return total_; }

    // The deadline-driven stepping. The upstream's spin (emu/longrun.py:961)
    // runs to the next TIMER deadline, not to a fixed chunk: "with a fixed
    // chunk the same 60M instructions from the same snapshot produces
    // different fault counts ... depending only on the chunk size, which
    // makes every post-intro measurement an artifact of the harness
    // rather than a property of the firmware" (emu/pit.py:382-388).
    //
    // The deadline is the earliest of the sources' (the timers, the SSI
    // request), and the sources are serviced at the boundary. The counter
    // is absolute, so successive calls continue the same clock.
    void setTimers(Timers* timers) { timers_ = timers; }
    void setSsi(SsiDma* ssi) { ssi_ = ssi; }
    void setDspLink(DspLink* link) { link_ = link; }
    void setForced(ForcedIrqs* f) { forced_ = f; }
    // M15: the USB controller and its INTC1 software source (both null
    // unless the machine was asked for USB, so the gates' runs are as before).
    void setUsb(UsbOtg* u, ForcedIrqs* f) { usb_ = u; forced1_ = f; }
    // The instruction counter: the guest's clock.
    uint64_t now() const { return now_; }
    // The step: the instructions to run before the next source is due.
    uint64_t nextStep(uint64_t remaining);
    // The step was ended early at the render's rte (the upstream's
    // `stepper.left = 0`, emu/ssi.py:627).
    // THE **LIVE's MODE (THE **M5's SWITCH**): **THE **UPSTREAM's FAST's
    // STEPPER - **THE **CORE **RUNS **BY **BLOCKs**, **NOT **BY **COUNT**.
    // **THE **COUNTED's GATE **MUST **NOT **USE **THIS**.
    void setFastStepper(bool on) { fast_stepper_ = on; }
    bool fastStepper() const { return fast_stepper_; }
    uint64_t fastBlocks(uint64_t step) const;
    bool stepEndRequested() const;
    void clearStepEnd();
    // The service at a boundary: the sources are serviced and the PC is
    // re-read, because raise_vector moves it (emu/longrun.py:1083-1087:
    // "Resuming at the stale one leaves the exception frame stranded on
    // the stack").
    void service();

private:
    Core& a_;
    Core& b_;
    // THE ENGINE's STATE (THE **CLOCK **AND **THE **COUNTERS**) - **ONE
    // PER **cf::Machine** (THE **MULTI-INSTANCE's SAFETY**).
    EngineState* state_ = nullptr;
    // THE **THREADED's DSP: **THE **DSP's CORE **IS **THE **WORKER's**.
    bool threaded_dsp_ = false;
    // THE **LIVE's MODE (THE **M5's SWITCH**): **THE **UPSTREAM's FAST's
    // STEPPER - **THE **CORE **RUNS **BY **BLOCKs**, **NOT **BY **COUNT**.
    // **THE **COUNTED's GATE **MUST **NOT **USE **THIS**.
    bool fast_stepper_ = false;
    uint64_t quantum_ = 320000;   // the Python path's budget, for comparison
    uint64_t total_ = 0;
    uint64_t now_ = 0;
    Timers* timers_ = nullptr;
    SsiDma* ssi_ = nullptr;
    DspLink* link_ = nullptr;
    ForcedIrqs* forced_ = nullptr;
    UsbOtg* usb_ = nullptr;
    ForcedIrqs* forced1_ = nullptr;
};

// The engine's threads are audio threads: in a DAW they compete with its
// own MMCSS "Pro Audio" threads and worker pools, and at normal priority
// they were starved (measured under a 24-thread load: 0.54x real time, the
// sequencer slowed and chopped - "the tape drags"). Registers the calling
// thread with MMCSS "Pro Audio" (avrt.dll, loaded at run time) and raises
// its priority; DIGIEMU_NO_MMCSS=1 skips it. Returns true if MMCSS took it.
bool raiseAudioThread();

}  // namespace cf
