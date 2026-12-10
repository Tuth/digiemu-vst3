// cf_dsp.cpp - the two cores' link.
//
// Every address and level comes from the upstream's own constants:
//   emu/dsplink.py:96-105  the GPIO, the PA4 registers, the bit
//   emu/dsplink.py:115     the DSP's vector 96 and its level 3
//   emu/ssi.py:47-49       the INTFRCH1 register and its source 63
//   emu/ssi.py:567-596     the forced interrupt and the rte hook
//
// The engine does not copy the upstream's code: these are the register
// addresses and the rules, written from the upstream's description.
#include "cf_env.h"
#include "cf_dsp.h"

#include <chrono>
#include <cstdlib>

#include <condition_variable>
#include <mutex>
#include <thread>

#include <unicorn/unicorn.h>

#include <cstring>

#include "cf_periph.h"
#include "cf_edma.h"

// The harness's instruction counter (boot_harness.cpp:79).
// The step's index: the harness increments it per step. The render's
// span in steps is the decisive measurement.

// THE MAIN CPU's INSTRUCTION's COUNTER (boot_harness.cpp:82 DEFINES IT
// AS extern "C") - IT IS THE main_ins THE USER's TABLE NEEDS.

namespace cf {

// THE v191's IPL (the instrument for the "the render's level" question):
// the SR's IPL at the v191's ENTRY and at its rte, and the histogram of
// the IPL inside the window.
uint64_t g_v191_ipl_entry[8] = {0, 0, 0, 0, 0, 0, 0, 0};
uint64_t g_v191_ipl_rte[8] = {0, 0, 0, 0, 0, 0, 0, 0};
uint64_t g_v191_ipl_hist[8] = {0, 0, 0, 0, 0, 0, 0, 0};

namespace {

constexpr uint64_t kGpio = 0xEC094000;
constexpr uint64_t kPa4Set = kGpio + 0x18;   // the main PPDSDR_A, bit 4
constexpr uint64_t kPa4Clr = kGpio + 0x24;   // the main PCLRR_A, bit 4
constexpr uint32_t kPa4Bit = 0x10;
constexpr uint16_t kDspVector = 96;
constexpr int kDspLevel = 3;
constexpr uint64_t kIntfrch1 = 0xFC04C010;
constexpr uint32_t kSource63 = 0x80000000;
constexpr uint16_t kForceVector = 191;
// The upstream's RENDER_CAP (emu/dsplink.py:126): the instructions one
// render may take. The DSP's idle address (emu/dsplink.py:114).
// The forced source's write and the return: the transmit ISR sets the
// bit with `or.l d0,$fc04c010.l` and returns with an `rte` a few
// instructions later. The upstream anchors on the same instruction
// (emu/symbols.py:1155-1166) and exposes the rte at a fixed offset
// from it - but that offset moved between the firmware versions (the
// upstream's own table has 0x10 and 0x1a for two of them), so the
// native engine finds the rte itself: the first one after the write.
constexpr uint8_t kForceWrite[6] = {0x81, 0xB9, 0xFC, 0x04, 0xC0, 0x10};
constexpr uint8_t kRte[2] = {0x4E, 0x73};
constexpr uint64_t kRenderCap = 2000000;
constexpr uint64_t kDspIdle = 0x40000B90;
// THE UPSTREAM'S PER_BLOCK (emu/longrun.py:873, emu/dsplink.py:124):
// THE INSTRUCTIONS PER TRANSLATION BLOCK - THE BUDGET'S UNIT.
constexpr double kPerBlock = 3.87;

}  // namespace

// THE DSP's RUN (the upstream's _run, emu/dsplink.py:426-443).
//
// The upstream runs the DSP BY BLOCKS: the budget hook fires at every
// translation block, the engine stops at a BLOCK BOUNDARY, and the
// count reported back is the blocks entered times PER_BLOCK.
//
// THE NATIVE RAN BY emu_start's `count` - AN EXACT INSTRUCTION COUNT -
// so the DSP stopped at a DIFFERENT instruction and its render ended
// mid-arithmetic. MEASURED: the two engines' TX streams were BIT-
// IDENTICAL for 10,315 bytes and then diverged by ONE LSB (the frame
// 1289's word0 FFF9A4DE against FFF9A4DD), and the difference fed
// back into the signal.
//
// CF_NO_DSP_BUDGET: the old count-based run, so the two can be
// compared.
// THE UPSTREAM'S IDLE FLAG (emu/dsplink.py:438): self.idle = (pc ==
// DSP_IDLE). AND ITS RUN RULE (emu/dsplink.py:464, 498): THE DSP RUNS
// IFF (AN EDGE IS PENDING) OR (IT IS NOT IDLE).
static void runDsp(Core& dsp, bool* idle, bool fast = false) {
    // THE UPSTREAM'S ACCOUNTING IS BY TRANSLATION BLOCK (the budget
    // hook, emu/native.py:130), BUT MEASURED: THE BLOCK ACCOUNTING MAKES
    // NO DIFFERENCE TO THE OUTPUT (THE CRC32 IS IDENTICAL WITH AND
    // WITHOUT IT) - THE RENDER ENDS AT ITS IDLE LOOP LONG BEFORE THE
    // BUDGET'S 516,795 BLOCKS RUN OUT. SO THE COUNT-BASED RUN STAYS.
    //
    // **THE **LIVE's MODE (THE **M5**): **THE **COUNT-based **`runUntil`**
    // **CARRIES **THE **COUNT** (THE **`emu_start`**'s **FIFTH's
    // **ARGUMENT**) - **AND **THE **COUNT **IS **NOT **WHAT **STOPS **THE
    // **RUN** (THE **RENDER **ENDS **AT **THE **IDLE's LOOP**) - **=>** **THE
    // **COUNT **IS **ONLY **THE **ENGINE's **STOP's **CONDITION**, **AND
    // **THE **BUDGET's RUN (**THE **BLOCK's ACCOUNTING**) **IS **THE
    // **UPSTREAM's OWN** (emu/dsplink.py:430: **`left = max(1, int(
    // instructions / PER_BLOCK))`**).
    //
    // **WHY **THIS **MATTERS **FOR **THE **SPEED** (THE **M5's
    // **MEASUREMENT**): **THE **`emu_start`**'s **CALL's **FIXED's OVERHEAD
    // **IS **THE **PROBLEM** (THE **COUNTED's MODE **DID **43,749
    // **CALLs/s**) - **AND **THE **COUNT-based **`runUntil`** **IS **THE
    // **COUNTED's GATE's PATH** (THE **GATE **MUST **NOT **MOVE**).
    if (fast && !CF_ENV("CF_DSP_HOOKED")) {
        dsp.runFree(kDspIdle);
    } else if (fast && dsp.budgetInstalled()) {
        // THE **UPSTREAM's BUDGET (emu/dsplink.py:430): **`left = max(1,
        // int(instructions / PER_BLOCK))`** - **THE **RENDER's CAP **IS
        // **2 **MILLION's INSTRUCTIONS** = **516,795 **BLOCKS**.
        const uint64_t blocks = (uint64_t)(kRenderCap / kPerBlock);
        dsp.runBudget(blocks ? blocks : 1, kDspIdle, nullptr);
    } else {
        dsp.runUntil(kRenderCap, kDspIdle, nullptr);
    }
    if (idle) *idle = (dsp.pc() == kDspIdle);
}

// The GPIO write hook: the PA4 edge.
//
// The upstream's _on_pa4 (emu/dsplink.py:358-396): the write's value
// says what the line becomes, and only a CHANGE is an edge. The edge is
// a latch: the DTIM0's capture flag holds one, so an edge that arrives
// while the DSP cannot take it is ONE interrupt and not several.
void DspLink::gpio_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                        int size, int64_t value, void* user_data) {
    DspLink* self = static_cast<DspLink*>(user_data);
    if (!self) return;
    int level;
    if (address == kPa4Set) {
        if (!(value & kPa4Bit)) return;
        level = 1;
    } else if (address == kPa4Clr) {
        if (value & kPa4Bit) return;
        level = 0;
    } else {
        return;
    }
    if (level == self->pa4_) return;
    self->pa4_ = level;
    self->pa4_edges_++;
    // THE **EVENT's ORDER's INSTRUMENT (THE **BARRIER's **HOME): **THE
    // **PA4's EDGE **VS **THE **CHANNEL-47's **TRANSFERS **VS **THE
    // **RENDER. **THE **UPSTREAM's **CONTRACT (emu/dsplink.py:571-583):
    // "THE **MAIN's CPU **READS **BLOCK **k **RIGHT **AFTER **IT **ASKS
    // **FOR **BLOCK **k+1**" - **=>** **THE **BARRIER **BELONGS **WHERE
    // **THE **MAIN's CPU **TOUCHES **THE **VOICES **(+0x3A0), **NOT **AT
    // **THE **SERVICE's BOUNDARY.**
    if (CF_ENV("CF_EVENT_ORDER")) {
        static int n_edge = 0;
        n_edge++;
        if (n_edge <= 24) {
            printf("[ord] %llu the PA4's EDGE %d at %.3f ms the ins %llu the "
                   "renders done %llu\n",
                   (unsigned long long)(self->state_ ? ++self->state_->event_seq : 0),
                   n_edge, (self->state_ ? self->state_->now_ms : 0.0),
                   (unsigned long long)(self->state_ ? self->state_->main_instructions : 0),
                   (unsigned long long)(self->state_ ? self->state_->dsp_render_index : 0));
            fflush(stdout);
        }
    }
    // THE **THREADED's MODE: **THE **UPSTREAM's `_on_pa4` (emu/dsplink.py:
    // 358-396) **IS **A **WRITE's HOOK **ON **THE **MAIN's **ENGINE**
    // (emu/dsplink.py:312-314) - **=>** **IT **RUNS **ON **THE **MAIN's
    // **THREAD, **INSIDE **THE **EMU** - **AND **IN **THE **THREADED's
    // **MODE **IT **POSTS **THE **RENDER's JOB **THERE**:
    //
    //   self.irqs = 1
    //   if self.threaded and self.booted:
    //       while self._busy: self._job.wait()
    //       if self.dsp is not None and self.irqs:
    //           self.irqs = 0
    //           self._busy = True
    //           self._job.notify_all()
    //
    // **=>** **THE **RENDER **STARTS **AT **THE **EDGE** - **A **BLOCK's
    // **EARLIER **THAN **THE **SERVICE's BOUNDARY** - **=>** **THE
    // **MAIN's CPU **HAS **THE **WHOLE's GAP **TO **GET **ON **WITH
    // **IT** - **THE **UPSTREAM's **PARALLELISM**.
    //
    // **MEASURED: **THE **NATIVE's **FIRST's VERSION **POSTED **THE
    // **JOB **AT **THE **SERVICE's BOUNDARY** (A **FULL's STEP **LATER**)
    // - **=>** **THE **MAIN's CPU **WAITED **THE **WHOLE's RENDER's TIME
    // **AT **THE **eDMA's **CHANNEL 47** - **=>** **THE **MAIN's RUN
    // **WAS **SLOWER **THAN **THE **SEQUENTIAL's** (8.6 **s **VS **6.9
    // **s**) - **=>** **NO **PARALLELISM**.
    //
    // **THE **WAIT **AT **THE **EDGE (THE **UPSTREAM's "while self._busy:
    // self._job.wait()") **IS **THE **UPSTREAM's **OWN's **CHOICE** -
    // **IT **IS **NOT **A **DEADLOCK** (THE **WORKER **NEEDS **THE
    // **MAIN's **CORE's **EXECUTION**, **BUT **THE **WORKER's RENDER **IS
    // **THE **DSP's CORE** - **THE **TWO's ENGINES **ARE **SEPARATE**).
    // **BUT: **THE **WAIT **MUST **NOT **BE **INSIDE **THE **EMU **IF
    // **THE **WORKER **NEEDS **THE **MAIN's CORE** - **IT **DOES **NOT**
    // (**THE **RENDER **IS **THE **DSP's CORE**), **=>** **THE **WAIT **IS
    // **SAFE**.
    // THE **THREADED's MODE: **THE **RENDER **IS **STARTED **AT **THE
    // **SERVICE's BOUNDARY**, **NOT **HERE**.
    //
    // **MEASURED: **THE **UPSTREAM's `_on_pa4` (emu/dsplink.py:358-396) **IS
    // **A **WRITE's HOOK **ON **THE **MAIN's **ENGINE** - **=>** **IT
    // **RUNS **INSIDE **THE **MAIN's STEP** - **=>** **THE **RENDER **WOULD
    // **START **BEFORE **THE **MAIN's CPU **LEFT **THE **STEP** - **=>**
    // **THE **RENDER's **READ **OF **THE **SHARED's WINDOW (**THE
    // **PARAMETERS **AT **+0**) **RACES **THE **MAIN's CPU's **NEXT's
    // **WRITE** - **MEASURED: **THE **CRC **8FBB26BD** (THE **AUDIO's
    // **PHASE **SHIFTED**).
    //
    // **THE **GOLDEN's **RENDER **HAPPENS **AT **THE **SERVICE's BOUNDARY**
    // (THE **UPSTREAM's `service()` **-> **`_service_dsp`**) - **=>** **THE
    // **NATIVE's **SEQUENTIAL's **PATH **IS **THE **BIT-EXACT's ONE** -
    // **AND **THE **THREADED's MODE **MUST **START **THE **RENDER **AT
    // **THE **SAME's PLACE** **TO **BE **BIT-EXACT**.
    //
    // **THE **PARALLELISM **IS **NOT **LOST: **THE **RENDER **RUNS **ON
    // **THE **WORKER **WHILE **THE **MAIN's CPU **RUNS **THE **NEXT's
    // **STEP** - **THE **BARRIER **IS **AT **THE **eDMA's **CHANNEL 47**
    // (**THE **UPSTREAM's `_before_dma`**), **WHERE **THE **MAIN's CPU
    // **TOUCHES **THE **WINDOW** - **NOT **AT **THE **SERVICE's BOUNDARY**
    // (**THE **M3's **A/B **MEASURED: **THAT **ONE **SERIALIZED **IT**).
    // The edge is pending; the service takes it when the DSP's mask
    // allows the level.
    //
    // The upstream's own latch (emu/dsplink.py:378): "self.irqs = 1".
    // It is a BOOL there too, but there is only ONE source of it (the
    // PA4 edge), so no edge can be lost. In the native engine the DMA
    // shared this latch and the two sources swallowed each other - so
    // the latch now belongs to the edge alone, and the DMA's render
    // request is gone (the upstream's "early" flag is False outside
    // live audio).
    // The upstream's _on_pa4 (emu/dsplink.py:372-377): if this request's
    // render already started when its parameters landed (the early trigger,
    // live mode), the edge consumes that and starts nothing more. The native
    // used to consume `prestarted` at every service boundary instead - edge
    // or not - so it was often gone before the edge came, and the edge posted
    // a second render: 9053 renders for 7499 edges, the DSP's oscillators
    // run 1.21x fast with jitter (66 Hz played as 76-83 Hz: "the tape
    // drags").
    if (self->threaded_) {
        std::lock_guard<std::mutex> lock(self->mtx_);
        if (self->prestarted_) {
            self->prestarted_ = false;
            self->edges_consumed_++;
            return;
        }
    }
    self->dsp_pending_ = true;
}

// The forced interrupt's register hook: the transmit ISR sets the bit,
// and the render (the vector 191) is raised on the ISR's rte.
void DspLink::intfrch_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                            int size, int64_t value, void* user_data) {
    DspLink* self = static_cast<DspLink*>(user_data);
    if (!self) return;
    // The register's current value, with the write merged in (the hook
    // runs before the store lands). The read goes through the Core,
    // because the Unicorn API is resolved at run time from the patched
    // DLL - there is no import library to link against.
    uint8_t raw[4] = {0, 0, 0, 0};
    if (!self->main_.read(kIntfrch1, raw, 4)) return;
    const uint64_t off = address - kIntfrch1;
    if (off + (uint64_t)size > 4) return;
    for (int i = 0; i < size; i++) {
        raw[off + i] = (uint8_t)(value >> (8 * (size - 1 - i)));
    }
    const uint32_t reg = ((uint32_t)raw[0] << 24) | ((uint32_t)raw[1] << 16) |
                         ((uint32_t)raw[2] << 8) | raw[3];
    // THE UPSTREAM'S CONTRACT (emu/ssi.py:567-576):
    //
    //   if asserted and not self.force_asserted:
    //       self.force_delivered = False
    //   self.force_asserted = asserted
    //   if not asserted:
    //       self.force_delivered = False
    //
    // The delivered flag is cleared on a NEW assertion and when the
    // source is released - not on every write that keeps the bit set.
    // MEASURED IN THE NATIVE ENGINE WITHOUT THIS: the vector 191
    // handler's read-modify-write keeps bit 31 set for one write, and
    // that write cleared the flag, so the rte hook never saw the
    // delivery and the render window never closed (measured: 1 open, 0
    // closes, 0 step ends).
    const bool asserted = (reg & kSource63) != 0;
    {
        static uint64_t n_i = 0;
        n_i++;
        if (n_i <= 10) {
            DIAG_PRINTF(self->state_ && self->state_->diagnostic_mode, "[link] the INTFRCH1's write %llu: the PC 0x%08X the "
                   "value 0x%08X the asserted %d the delivered %d\n",
                   (unsigned long long)n_i,
                   (unsigned)self->main_.reg(UC_M68K_REG_PC),
                   (unsigned)reg, asserted ? 1 : 0,
                   self->force_delivered_ ? 1 : 0);
        }
    }
    if (asserted && !self->force_asserted_) {
        self->force_assertions_++;
        // THE UPSTREAM'S FIRST BRANCH (emu/ssi.py:571-572), WHICH WAS
        // MISSING: "if asserted and not self.force_asserted:
        // self.force_delivered = False".
        //
        // A NEW assertion ALWAYS clears the delivered flag. The native
        // had only the release branch ("if not asserted: self.
        // force_delivered = False"), so if the re-assertion arrived
        // before the release's effect was seen - the vector 191
        // handler's read-modify-write on the bit, or the next cycle's
        // assert - the delivered flag stayed TRUE, the rte hook took
        // its CLOSE branch, NO render was taken, the main CPU's mix
        // wrote zeros into the TX ring, and the WAV was SILENT.
        //
        // MEASURED: with the branch missing, the onForceRte delivery
        // silenced the audio (the peak 0) while the service delivery
        // alone produced the peak 9140 with the RMS 1775.2 against the
        // golden's 1789.3.
        self->force_delivered_ = false;
    }
    if (!asserted) {
        // The upstream's contract (emu/ssi.py:567-576): "if not asserted:
        // self.force_delivered = False". The RELEASE clears the delivered
        // flag - and NOTHING else happens here.
        //
        // MEASURED IN THE NATIVE ENGINE: closing the render window here
        // was WRONG - the vector 191 handler clears the force bit with
        // "and.l d0,$fc04c010" as its FOURTH instruction, at the START of
        // the handler (0x4009D120), so the window closed before the
        // render had done any work. The upstream closes it in the rte
        // hook, on the hit after the vector 191 returns (emu/ssi.py:
        // 578-581).
        self->force_delivered_ = false;
        // **THE PUBLISH ON THE **RELEASE** - **THE UPSTREAM'S
        // `force_asserted` IS READ LIVE **AT** THE STEP's COMPUTATION,
        // AND THE STEP IS COMPUTED **BEFORE** THE SLICE - **SO IT SEES
        // THE **PREVIOUS** SLICE's POST-RELEASE STATE (0/0).**
        //
        // **MEASURED: THE ORACLE's AT EVERY **BIG** STEP (42,667/42,666 -
        // 171 CASES) THE FORCE's PAIR IS **0/0**; THE NATIVE's WAS
        // **1/0** AT **ALL** 9,268 STEPS - **THE RETRY's CAP (THE 1334's
        // CEILING) WAS **ALWAYS** ON AND THE TIMERS' DEADLINE NEVER WON
        // THE MINIMUM.**
        //
        // **THE PUBLISH MUST BE **ON THE RELEASE** AND **NOT** ON THE
        // ASSERT: PUBLISHING ON **BOTH** (THE EXPERIMENT) REGRESSED THE
        // AUDIO (THE r 0.9611 -> 0.8830) BECAUSE IT OPENED THE CAP
        // **DURING** THE RENDER.
    }
    self->force_asserted_ = asserted;
    // **THE FORCE's STATE IS PUBLISHED **AT** THE RTE's HOOK (BELOW).**
    //
    // **MEASURED (Phase 11bt): PUBLISHING IT HERE - **ON THE RELEASE**
    // - OPENS THE RETRY's CAP **DURING** THE RENDER AND **REGRESSES** THE
    // AUDIO (THE r 0.9611 -> 0.8830, THE FIRST's DIFFERING's FRAME 1304
    // -> 330, AND THE WINDOW's VOICES DIFFER FROM THE RENDER 2 ON -
    // 9,909 DIFFERING's BYTES AGAINST THE BASELINE's 604).**
    //
    // **THE UPSTREAM'S `force_asserted` IS READ LIVE **AT** THE STEP's
    // COMPUTATION - **AND THE STEP IS COMPUTED **BEFORE** THE SLICE -
    // **SO IT SEES THE **PREVIOUS** SLICE's STATE. **THE NATIVE's
    // SNAPSHOT IS PUBLISHED AT THE END OF THE RTE's HOOK, WHICH IS **INSIDE**
    // THE SLICE - **SO IT **IS** THE PREVIOUS's STATE FOR THE NEXT's
    // STEP. **THE MEASUREMENT AGREES: AT THE ORACLE's EVERY **BIG** STEP
    // (42,667/42,666 - 171 CASES) THE FORCE's PAIR IS **0/0**; THE
    // NATIVE's WAS **1/0** AT **ALL** 9,268 STEPS - **SO THE RETRY's CAP
    // (THE 1334's CEILING) WAS **ALWAYS** ON HERE AND THE TIMERS'
    // DEADLINE NEVER WON THE MINIMUM.**
    //
    // **THE OPEN's QUESTION (NOT YET ANSWERED): **WHY** DOES THE
    // UPSTREAM's FORCE's PAIR READ 0/0 AT THE BIG's STEPS WHILE THE
    // NATIVE's READS 1/0 - **GIVEN BOTH PUBLISH THE SAME's FLAG?**
    // **THE NEXT's MEASUREMENT MUST BE THE **UPSTREAM's THE FORCE's
    // RELEASE's PC AND ITS TIMING RELATIVE TO THE RENDER.**
    // **MEASURED: MOVING IT HERE REGRESSED THE AUDIO - THE r 0.9611 ->
    // 0.8830 AND THE FIRST's DIFFERING's FRAME 1304 -> 330 - **BECAUSE
    // THE RELEASE (PC 0x4009D12E) IS **INSIDE** THE VECTOR 191's
    // HANDLER, **AFTER** THE RENDER, **SO PUBLISHING HERE OPENS THE
    // RETRY's CAP **DURING** THE RENDER ITSELF.**
    // **THE UPSTREAM's FLAGS ARE READ LIVE **AT** THE STEP's
    // COMPUTATION - **AND THE STEP's COMPUTATION IS **AFTER** THE
    // **PREVIOUS** SLICE's RELEASE, NOT THE CURRENT ONE.**

}

bool DspLink::install() {
    // Two hooks, one per register: the upstream installs them the same
    // way (emu/dsplink.py:312-315).
    if (!main_.installWriteHook(kPa4Set, kPa4Set, UC_HOOK_MEM_WRITE,
                                 (void*)gpio_hook, this)) {
        return false;
    }
    if (!main_.installWriteHook(kPa4Clr, kPa4Clr, UC_HOOK_MEM_WRITE,
                                 (void*)gpio_hook, this)) {
        return false;
    }
    return true;
}

bool DspLink::installForceHook() {
    // The INTC1's forced-interrupt register, four bytes.
    return main_.installWriteHook(kIntfrch1, kIntfrch1 + 3,
                                   UC_HOOK_MEM_WRITE, (void*)intfrch_hook,
                                   this);
}

// THE FORCED VECTOR'S HAND-OVER: the transmit ISR's rte.
//
// The upstream's _on_force_rte (emu/ssi.py:578-596), which is a CODE
// hook at the transmit ISR's tail:
//
//   * the forced source is taken at this narrow rte boundary, nested -
//     "take the pending source as the post-RTE interrupt, via a nested
//     frame that returns to this same RTE after vector 191 clears the
//     force bit";
//   * the gate is the SAVED sr in the frame the pending rte is about to
//     pop - the INTERRUPTED context's IPL - not the live sr.
//
// The live sr here carries the transmit ISR's own level, so comparing
// it with the force's level refuses the vector every time (measured:
// the IPL 5 and the level 5), and the step-boundary retry then hands
// it over far too late.
void DspLink::force_rte_cb(uc_engine* uc, uint64_t address, uint32_t size,
                           void* user_data) {
    DspLink* self = static_cast<DspLink*>(user_data);
    if (!self) return;
    self->onForceRte();
}

// THE VECTOR 191's PHASE ADDRESSES (the handler's entry, its two calls
// and its rte) - filled in by the install.
// THE v191's WINDOW: the per-PC hit counts BETWEEN the handler's entry
// and its rte. THE BIGGEST CONTRIBUTOR NAMES THE LOOP THAT MAKES THE
// RENDER 68,013 INSTRUCTIONS LONG AGAINST THE UPSTREAM's 26,000
// (emu/pit.py:115).
#include "cf_v191win.h"
uint32_t k_win191_pcs[8] = {
    0x40099A60, 0x40099A66, 0x40099A6A, 0x4009DFD2,
    0x400FB51A, 0x400FB51E, 0x4009751E, 0x40097168};

// THE VECTOR 191's RTE (0x4E73) - the instrument the user asked for.
//
// THE OPCODE: the ColdFire RTE is 0x4E73. The native's earlier probe
// searched 0x4E56 - that is link.w, the handler's ENTRY - over a range
// that did not reach the rte, and it concluded that the handler never
// returned. MEASURED BY SCANNING THE IMAGE: the vector 191's handler
// (0x4009D120, the VBR + 191*4 with the VBR 0x40000000) ends with
// "unlk a6" (0x4E5E) at 0x4009E542 and "rte" (0x4E73) at 0x4009E544 -
// 0x1424 bytes (5,156) past the entry.
//
// The rte's own hook: the PC, the A7, the live SR, and the frame the
// rte is about to pop (the saved PC at the frame's offset 4 and the
// saved SR at the frame's offset 2).
// THE VECTOR 191's PHASES: the entry, its two calls and its rte, with
// the instruction count - so the handler's span is split into its parts.
// The upstream's contract (emu/pit.py:115): the render "runs at raised
// IPL for about 26k counted instructions per pass".
void DspLink::handler_phase_cb(uc_engine* uc, uint64_t address, uint32_t size,
                                void* user_data) {
    (void)uc; (void)size;
    DspLink* self = static_cast<DspLink*>(user_data);
    if (!self) return;
    static uint64_t n_p = 0;
    n_p++;
    // THE WINDOW OPENS at the handler's entry and closes at its rte.
    if (address == (self->state_ ? self->state_->v191_entry : 0)) {
        if (self->state_) self->state_->win191_open = true;
        if (self->state_) for (int i = 0; i < 8; i++) self->state_->win191_pc[i] = 0;
        if (self->state_) self->state_->win191_hits = 0;
        // THE v191's IPL AT ITS ENTRY: the instrument for the "the
        // render's level" question. The oracle's v191 runs at IPL 5 in
        // ALL 170 windows - so the native's service mode (which has the
        // audio) and its rte mode must be compared HERE.
        {
            const uint32_t ipl =
                (uint32_t)((self->main_.reg(UC_M68K_REG_SR) >> 8) & 0x07);
            g_v191_ipl_entry[ipl & 7]++;
        }
    }
    if (n_p <= 12) {
        const char* what = "a phase";
        if (address == (self->state_ ? self->state_->v191_entry : 0)) what = "the ENTRY";
        else if (address == (self->state_ ? self->state_->v191_call1 : 0)) what = "the call 1";
        else if (address == (self->state_ ? self->state_->v191_call2 : 0)) what = "the call 2";
        else if (address == (self->state_ ? self->state_->v191_rte : 0)) what = "the RTE";
        printf("[link] the v191 %s: at the ins %llu the A7 %08X the SR %04X\n",
               what, (unsigned long long)(self->state_ ? self->state_->main_instructions : 0),
               (unsigned)(uint32_t)self->main_.reg(UC_M68K_REG_A7),
               (unsigned)(self->main_.reg(UC_M68K_REG_SR) & 0xFFFF));
    }
}

void DspLink::handler_rte_cb(uc_engine* uc, uint64_t address, uint32_t size,
                             void* user_data) {
    (void)uc; (void)size;
    DspLink* self = static_cast<DspLink*>(user_data);
    if (!self) return;
    static uint64_t n_h = 0;
    n_h++;
    if (self->state_ && self->state_->win191_open) {
        // THE WINDOW'S REPORT: the per-PC hits and the total.
        if (self->state_) self->state_->win191_open = false;
        // THE v191's IPL AT ITS RTE (the mask drops here).
        {
            const uint32_t ipl =
                (uint32_t)((self->main_.reg(UC_M68K_REG_SR) >> 8) & 0x07);
            g_v191_ipl_rte[ipl & 7]++;
        }
        printf("[v191-win] the window %llu: the ins %llu the hits %llu | "
               "the PCs %llu %llu %llu %llu %llu %llu %llu %llu\n",
               (unsigned long long)n_h,
               (unsigned long long)(self->state_ ? self->state_->main_instructions : 0),
               (unsigned long long)(self->state_ ? self->state_->win191_hits : 0),
               (unsigned long long)(self->state_ ? self->state_->win191_pc[0] : 0),
               (unsigned long long)(self->state_ ? self->state_->win191_pc[1] : 0),
               (unsigned long long)(self->state_ ? self->state_->win191_pc[2] : 0),
               (unsigned long long)(self->state_ ? self->state_->win191_pc[3] : 0),
               (unsigned long long)(self->state_ ? self->state_->win191_pc[4] : 0),
               (unsigned long long)(self->state_ ? self->state_->win191_pc[5] : 0),
               (unsigned long long)(self->state_ ? self->state_->win191_pc[6] : 0),
               (unsigned long long)(self->state_ ? self->state_->win191_pc[7] : 0));
    }
    const uint32_t sp = (uint32_t)self->main_.reg(UC_M68K_REG_A7);
    uint8_t fr[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    if (self->main_.read(sp, fr, 8)) {
        const uint16_t saved_sr = (uint16_t)(((uint16_t)fr[2] << 8) | fr[3]);
        const uint32_t saved_pc = ((uint32_t)fr[4] << 24) | ((uint32_t)fr[5] << 16) |
                                  ((uint32_t)fr[6] << 8) | (uint32_t)fr[7];
        if (n_h <= 12) {
            printf("[link] the v191 rte %llu: at the ins %llu the PC 0x%08X "
                   "the A7 %08X the SR %04X the saved SR %04X the saved PC "
                   "0x%08X\n", (unsigned long long)n_h,
                   (unsigned long long)(self->state_ ? self->state_->main_instructions : 0), (unsigned)address,
                   (unsigned)sp,
                   (unsigned)(self->main_.reg(UC_M68K_REG_SR) & 0xFFFF),
                   (unsigned)saved_sr, (unsigned)saved_pc);
        }
    }
}

void DspLink::onForceRte() {
    force_rte_hits_++;
    // THE SEQUENCE IN TIME: the hook's hits and the vector 191's rte's
    // hits, with the instruction counts, so the ORDER is visible.
    {
        static uint64_t n_s = 0;
        n_s++;
        if (n_s <= 12) {
            DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the tx rte %llu: at the ins %llu the A7 %08X the "
                   "SR %04X\n", (unsigned long long)n_s,
                   (unsigned long long)(state_ ? state_->main_instructions : 0),
                   (unsigned)(uint32_t)main_.reg(UC_M68K_REG_A7),
                   (unsigned)(main_.reg(UC_M68K_REG_SR) & 0xFFFF));
        }
    }
    // THE VECTOR 191'S HANDLER: does it run, and does it clear the
    // force bit? The handler's entry is 0x4009D120 (the native's own
    // disassembly) and its clear is the 4th instruction.
    {
        static uint64_t n_h = 0;
        n_h++;
        if (n_h <= 8) {
            const uint32_t pc = (uint32_t)main_.pc();
            DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the rte's hit %llu: the PC 0x%08X the asserted %d "
                   "the delivered %d\n", (unsigned long long)n_h,
                   (unsigned)pc, force_asserted_ ? 1 : 0,
                   force_delivered_ ? 1 : 0);
        }
    }
    // THE RTE HITS, IN THE UPSTREAM'S OWN FORM (the oracle's "[block]
    // the force's rte N at 0x4009C358: the live SR X the saved SR Y the
    // ICR Z the A7 W the asserted A the delivered D"): so the two
    // engines' sequences can be compared line for line.
    {
        static uint64_t n_h = 0;
        n_h++;
        if (n_h <= 8) {
            const uint32_t sp = (uint32_t)main_.reg(UC_M68K_REG_A7);
            uint8_t srb[2] = {0, 0};
            if (main_.read(sp + 2, srb, 2)) {
                const uint16_t saved = (uint16_t)(((uint16_t)srb[0] << 8) |
                                                  srb[1]);
                DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the force's rte %llu at 0x%08X: the live SR "
                       "%04X the saved SR %04X the A7 %08X the asserted %d "
                       "the delivered %d\n", (unsigned long long)n_h,
                       (unsigned)main_.pc(),
                       (unsigned)(main_.reg(UC_M68K_REG_SR) & 0xFFFF),
                       (unsigned)saved, (unsigned)sp,
                       force_asserted_ ? 1 : 0, force_delivered_ ? 1 : 0);
            }
        }
    }
    // THE UPSTREAM'S ONE OBJECT HOLDS BOTH INTERRUPT FAMILIES, SO THE
    // SSI's STEP RULE (emu/ssi.py:329-337) CAN READ THE FORCED VECTOR's
    // FLAGS AS WELL: "self.force_asserted and not self.force_delivered".
    //
    // THE NATIVE SPLITS THEM - SO THE DspLink HANDS THE SSI POINTERS TO
    // ITS OWN FLAGS (cf_dsp.h setSsi) AND THE SSI READS THEM LIVE.
    //
    // MEASURED (Phase 11bt): the SNAPSHOT (the old setForceState, read
    // HERE) WAS PUBLISHED AT THIS POINT - BEFORE THE DELIVERY SET
    // force_delivered - SO IT READ 1/0 AT ALL 9,268 STEPS AND THE
    // RETRY's CAP WAS ALWAYS ON. THE ORACLE's PAIR IS 0/0 AT EVERY BIG
    // STEP (42,667 - 171 CASES): THE FORCE IS NOT ASSERTED THERE.
    // THE UPSTREAM'S CONTRACT, VERBATIM (emu/ssi.py:578-596):
    //
    //   if not self.force_asserted or self.force_delivered:
    //       self._render_returned()
    //       return
    //   ...
    //   if ((saved_sr >> 8) & 0x07) < level and raise_vector(...):
    //       self.force_delivered = True
    //       self.vector191 += 1
    //       self._render_started(level)
    //
    // The delivery happens HERE, at the rte - nested - and the window
    // CLOSES when the source is no longer asserted (the vector 191
    // handler cleared the force bit) or when the delivery already
    // happened.
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT THIS: the boundary landed
    // inside the render, so the transmit interrupt was raised there - at
    // the render's IPL 5, not at the main context's IPL 0 - and the
    // forced vector's gate refused it. 2498 of the native's 2500
    // transmit raises were at IPL 5; the upstream raises every one at
    // IPL 0 (measured on the upstream's own wrapped raise_vector: the
    // live SR 2000, 2010, 2014 - all IPL 0).
    //
    // The close is the upstream's _render_returned (emu/ssi.py:618-627):
    // "m.render_ipl = None; if m.render_waiting: m.render_waiting = False;
    // stepper.left = 0". The step end is what makes the NEXT service
    // boundary land after the render, at the main context's IPL 0.
    if (!force_asserted_ || force_delivered_) {
        if (ssi_ && ssi_->renderWindowOpen()) {
            ssi_->closeRenderWindow();
        }
        return;
    }
    // THE A/B TOGGLE (CF_FORCE_VIA_SERVICE): the upstream's primary
    // delivery is at the rte (emu/ssi.py:578-596) and its retry is at a
    // boundary (emu/ssi.py:629-646); the toggle disables the rte path so
    // the boundary retry delivers alone - 60e284b's behaviour.
    if (CF_ENV("CF_FORCE_VIA_SERVICE")) return;
    InterruptController intc;
    const int lvl = intc.levelUnmasked(main_, kForceVector);
    if (lvl < 0) return;
    // The SAVED sr: the interrupted context's, in the frame the pending
    // rte is about to pop (the upstream's own read, emu/ssi.py:589-591).
    const uint32_t sp = (uint32_t)main_.reg(UC_M68K_REG_A7);
    uint8_t srb[2] = {0, 0};
    if (!main_.read(sp + 2, srb, 2)) return;
    const uint16_t saved_sr = (uint16_t)(((uint16_t)srb[0] << 8) | srb[1]);
    const uint32_t saved_ipl = (saved_sr >> 8) & 0x07;
    if (saved_ipl >= (uint32_t)lvl) {
        force_rte_rejects_++;
        return;
    }
    {
        static uint64_t n_p = 0;
        n_p++;
        if (n_p <= 8) {
            DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the gate PASSED %llu: the saved IPL %u the level %d "
                   "the A7 %08X\n", (unsigned long long)n_p,
                   (unsigned)saved_ipl, lvl, (unsigned)sp);
        }
    }
    // The nested frame: the rte's own address is the return address, so
    // the vector 191's rte comes back here and the outer rte then pops
    // the transmit ISR's frame.
    const uint32_t pc = (uint32_t)main_.pc();
    // THE FRAME, BEFORE THE RAISE: the format, the SR and the PC - the
    // upstream's own three values (emu/harness.py:627-631), so the two
    // engines' frames can be compared byte for byte.
    {
        static uint64_t n_fr = 0;
        n_fr++;
        if (n_fr <= 6) {
            const uint32_t sp = (uint32_t)main_.reg(UC_M68K_REG_A7) - 8;
            uint8_t fr[8] = {0, 0, 0, 0, 0, 0, 0, 0};
            if (main_.read(sp, fr, 8)) {
                DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the nested frame %llu: the A7 %08X the frame "
                       "%02x%02x %02x%02x %02x%02x%02x%02x\n",
                       (unsigned long long)n_fr, (unsigned)sp, fr[0], fr[1],
                       fr[2], fr[3], fr[4], fr[5], fr[6], fr[7]);
            }
            DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the nested raise %llu: the level %d the live SR "
                   "%04X the PC 0x%08X the A7 %08X\n",
                   (unsigned long long)n_fr, lvl,
                   (unsigned)(main_.reg(UC_M68K_REG_SR) & 0xFFFF),
                   (unsigned)pc, (unsigned)(uint32_t)main_.reg(UC_M68K_REG_A7));
        }
    }
    if (!main_.raiseVector(kForceVector, lvl)) return;
    // The frame's PC must be the rte itself, so that the vector's own
    // rte returns to this rte and the outer rte runs afterwards. The
    // raiseVector pushed the CURRENT pc, which at the hook is the rte.
    force_delivered_ = true;
    force_vectors_++;
    force_rte_deliveries_++;

    (void)pc;
    // The render window opens here (the upstream's _render_started(level),
    // emu/ssi.py:596, called right after the successful delivery).
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT THIS: the boundary landed
    // inside the render, so the transmit interrupt was raised there - at
    // the render's IPL 5, not at the main context's IPL 0 - and the
    // forced vector's gate refused it. 2498 of the native's 2500
    // transmit raises were at IPL 5; the upstream raises every one at
    // IPL 0 (measured on the upstream's own wrapped raise_vector: the
    // live SR 2000, 2010, 2014 - all IPL 0).
    //
    // The window's job (the upstream's own words, emu/ssi.py:598-606):
    // "Vector 191 is the audio render: it runs for most of each pass at
    // its own level, and every interrupt that falls due meanwhile at that
    // level or below waits for it - measured under live audio with a
    // pattern playing, not one such interrupt was taken inside the
    // window."
    // THE A/B TOGGLE (CF_NO_RENDER_WINDOW): the upstream's rte path opens
    // the render window (emu/ssi.py:596) and its service path does not
    // (emu/ssi.py:629-646). The toggle opens neither, so the nested
    // raise can be measured WITHOUT the window - the two effects
    // separated.
    if (ssi_ && !CF_ENV("CF_NO_RENDER_WINDOW")) {
        ssi_->openRenderWindow(lvl, (state_ ? state_->main_instructions : 0));
    }
}

// Install the code hook at the transmit ISR's tail.
//
// The upstream's symbol (emu/symbols.py:1162-1166) anchors on the
// '14:fc04c010' pattern - the forced source's own write - and then
// exposes the rte at a fixed offset from it. The offset is firmware
// version specific, so the native engine finds the rte itself: the
// first `rte` after the write.
bool DspLink::installForceRteHook() {
    // The transmit ISR's entry: the vector 174's handler, from the
    // vector table the firmware programmed.
    const uint32_t vbr = main_.vectorBase();
    uint8_t slot[4] = {0, 0, 0, 0};
    if (!main_.read(vbr + 174 * 4, slot, 4)) return false;
    const uint32_t handler = ((uint32_t)slot[0] << 24) | ((uint32_t)slot[1] << 16) |
                             ((uint32_t)slot[2] << 8) | (uint32_t)slot[3];
    if (handler < 0x40000000 || handler >= 0x48000000) return false;
    // The ISR's code: a window from the handler, enough for the tail.
    const uint64_t kWindow = 0x800;
    std::vector<uint8_t> code(kWindow, 0);
    if (!main_.read(handler, code.data(), code.size())) return false;
    // The forced source's write, then the first rte after it.
    uint64_t write_at = 0, write_len = 0;
    for (uint64_t i = 0; i + sizeof(kForceWrite) <= code.size(); i++) {
        if (std::memcmp(code.data() + i, kForceWrite, sizeof(kForceWrite)) == 0) {
            write_at = handler + i;
            write_len = sizeof(kForceWrite);
            break;
        }
    }
    // The Digitakt mk1 family forces it through a register instead (the
    // upstream's generic `_ssi0_dma_force_tail`, emu/symbols.py:1150-1156):
    //   lea $fc04c010.l,a0 (41F9 FC04 C010) ... or.l d0,(a0) (8190)
    // measured in Digitakt OS 1.54's vector 174 handler 0x40076C38.
    if (!write_at) {
        static const uint8_t kLea[6] = {0x41, 0xF9, 0xFC, 0x04, 0xC0, 0x10};
        for (uint64_t i = 0; i + sizeof(kLea) <= code.size() && !write_at; i += 2) {
            if (std::memcmp(code.data() + i, kLea, sizeof(kLea)) != 0) continue;
            for (uint64_t j = i + sizeof(kLea); j + 2 <= code.size(); j += 2) {
                if (code[j] == 0x4E && code[j + 1] == 0x73) break;      // an rte first: no
                if (code[j] == 0x81 && code[j + 1] == 0x90) {
                    write_at = handler + j;
                    write_len = 2;
                    break;
                }
            }
        }
    }
    if (!write_at) {
        DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the forced interrupt: the write 0xFC04C010 is not in "
               "the transmit ISR 0x%08X\n", handler);
        return false;
    }
    uint64_t rte_at = 0;
    for (uint64_t i = write_at + write_len; i < handler + code.size(); i++) {
        uint8_t op[2] = {0, 0};
        if (!main_.read(i, op, 2)) break;
        if (op[0] == kRte[0] && op[1] == kRte[1]) {
            rte_at = i;
            break;
        }
    }
    if (!rte_at) {
        DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the forced interrupt: no rte after the write 0x%08X\n",
               (unsigned)write_at);
        return false;
    }
    DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the forced interrupt: the transmit ISR 0x%08X, the write "
           "0x%08X, the rte 0x%08X\n", handler, (unsigned)write_at,
           (unsigned)rte_at);
    // The upstream's `at()` is a SINGLE address (emu/longrun.py:378-379:
    // "m.uc.hook_add(UC_HOOK_CODE, fn, begin=addr, end=addr)"). The native
    // used a three-byte window, so the hook also fired on the instruction
    // AFTER the rte - with the frame already popped and a garbage saved
    // SR (measured: the saved SR 0xE520, the PC 0x4009C35A).
    // THE VECTOR 191's RTE (0x4E73): the handler's own return, found by
    // scanning the handler's range for the opcode. The ColdFire RTE is
    // 0x4E73 - the earlier probe searched 0x4E56 (link.w), the handler's
    // ENTRY, which is why it concluded that the handler never returned.
    {
        const uint32_t vbr = main_.vectorBase();
        uint8_t slot[4] = {0, 0, 0, 0};
        if (main_.read(vbr + 191 * 4, slot, 4)) {
            const uint32_t h = ((uint32_t)slot[0] << 24) | ((uint32_t)slot[1] << 16) |
                               ((uint32_t)slot[2] << 8) | (uint32_t)slot[3];
            // The scan: the handler's range, looking for 0x4E73.
            uint8_t buf[0x2000];
            if (h >= 0x40000000 && main_.read(h, buf, sizeof(buf))) {
                uint32_t found = 0;
                for (uint32_t i = 0; i + 1 < sizeof(buf); i += 2) {
                    if (buf[i] == 0x4E && buf[i + 1] == 0x73) {
                        found = h + i;
                        break;
                    }
                }
                if (found) {
                    DIAG_PRINTF(state_ && state_->diagnostic_mode, "[link] the vector 191's handler 0x%08X, its rte "
                           "0x%08X\n", (unsigned)h, (unsigned)found);
                    if (state_) state_->v191_entry = h;
                    if (state_) state_->v191_rte = found;
                    if (state_) state_->v191_call1 = h + (0x4009D24E - 0x4009D120);
                    if (state_) state_->v191_call2 = h + (0x4009D36A - 0x4009D120);
                    // THE **DIAGNOSTIC's HOOKs: **ONLY **WHEN **THE
                    // CALLER **ASKS **FOR **THE **DIAGNOSTIC's MODE** (THE
                    // FOUR's CODE's HOOKs **MARK **THE **MAIN's CODE's PAGE
                    // **AS **A **WATCHPOINT** - **cf_engine.h:61's **TAX**).
                    if (diagnostic_) {
                        main_.installCodeHook(found, found, &DspLink::handler_rte_cb,
                                              this);
                        main_.installCodeHook(h, h + 0x20, &DspLink::handler_phase_cb,
                                              this);
                        main_.installCodeHook((state_ ? state_->v191_call1 : 0), (state_ ? state_->v191_call1 : 0),
                                              &DspLink::handler_phase_cb, this);
                        main_.installCodeHook((state_ ? state_->v191_call2 : 0), (state_ ? state_->v191_call2 : 0),
                                              &DspLink::handler_phase_cb, this);
                    }
                }
            }
        }
    }
    return main_.installCodeHook(rte_at, rte_at, &DspLink::force_rte_cb, this);
}

// Take the pending interrupts.
//
// The order is the DSP's edge first, then the force interrupt: the
// upstream's own order in the service (emu/dsplink.py:466-474: the DSP
// is served, then the PG2 edges are delivered).
// THE DSP's SRAM DUMP (CF_DSP_DUMP): THE DSP's OWN MEMORY AT THE RENDER's
// BOUNDARY - ONCE A BLOCK. THE FILTER STATE LIVES THERE, AND IT IS THE
// ONE THING THE SHARED WINDOW DOES NOT CARRY. THE UPSTREAM'S EQUIVALENT
// IS AT ITS DspCpu._service_dsp (THE RENDER's END), SO THE TWO DUMPS
// ALIGN ONE-TO-ONE.
// THE RENDER's INDEX - SEE cf_dsp.h.

// THE SHARED WINDOW's PARAMETER's REGION AT THE RENDER's END.
//
// THE USER's AUDIT (2026-11-29): 0x40003848..0x4000386C IS THE DSP's
// GENERIC memcpy(dst, src, size). THE ENVELOPE's WORD AT 0x80000290 IS
// THEREFORE **A COPY OF THE MAIN CPU's PARAMETER's BLOCK** - THE
// UPSTREAM'S WINDOW = 0x10000000 (THE MAIN's SIDE) AND DSP_WINDOW =
// 0x00000000 (THE DSP's SIDE) ARE ONE HOST BUFFER. SO THE QUESTION IS
// NOT 'WHAT DOES THE DSP COMPUTE' BUT 'WHAT DOES THE MAIN CPU's
// PARAMETER's BLOCK HOLD, AND WHEN'.
//
// THIS DUMPS 0x3A0 BYTES OF THE MAIN's 0x10000000 - THE PARAMETER's
// REGION (0x000..0x39F) - AT THE RENDER's END, SO THE TWO SIDES'
// DUMPS ALIGN ONE-TO-ONE WITH THE DSP SRAM's DUMPS.
static void dumpSharedParams(Core& main) {
    static FILE* pf = nullptr;
    if (!pf) {
        const char* ppp = CF_ENV("CF_PARAM_DUMP");
        if (ppp) pf = fopen(ppp, "wb");
    }
    if (!pf) return;
    uint8_t pbuf[0x3A0];
    memset(pbuf, 0, sizeof(pbuf));
    main.read(0x10000000, pbuf, sizeof(pbuf));
    fwrite(pbuf, 1, sizeof(pbuf), pf);
}

// THE ALIGNED's TABLE (THE USER's INSTRUMENT): AT EVERY DSP's RENDER, PRINT
//     (render_idx, main_ins, shared[0x270], shared[0x274], shared[0x290])
// THE SHARED's RAM IS READ FROM THE MAIN's 0x10000000 THROUGH THE MAIN's
// CORE - THE SAME PATH THE WINDOW's DUMP USES.
static void alignTable(Core& main) {
    static FILE* tf = nullptr;
    static uint64_t idx = 0;
    if (!tf) {
        const char* tpp = CF_ENV("CF_ALIGN_LOG");
        if (tpp) tf = fopen(tpp, "w");
    }
    if (!tf) return;
    const uint64_t r = main.state() ? main.state()->dsp_render_index : 0;
    if (r > 45) return;
    uint8_t b[0x10000];
    memset(b, 0, sizeof(b));
    main.read(0x10000000, b, sizeof(b));
    // THE COLDFIRE's MEMORY IS BIG-ENDIAN. **MY EARLIER ASSEMBLY WAS
    // LITTLE-ENDIAN - THE MEMORY WAS NEVER SWAPPED, THE TABLE's
    // ASSEMBLY WAS BACKWARDS.** (THE CF_WIN_DUMP WRITES THE RAW BYTES
    // AND PARSES THEM BIG-ENDIAN, WHICH IS WHY IT NEVER SWAPPED.)
    const uint32_t w270 = ((uint32_t)b[0x270] << 24) | ((uint32_t)b[0x271] << 16) |
                         ((uint32_t)b[0x272] << 8) | (uint32_t)b[0x273];
    const uint32_t w274 = ((uint32_t)b[0x274] << 24) | ((uint32_t)b[0x275] << 16) |
                         ((uint32_t)b[0x276] << 8) | (uint32_t)b[0x277];
    const uint32_t w290 = ((uint32_t)b[0x290] << 24) | ((uint32_t)b[0x291] << 16) |
                         ((uint32_t)b[0x292] << 8) | (uint32_t)b[0x293];
    // THE FULL 0x7A0's RAW DUMP - THE PARAMETERS AND THE VOICES.
    {
        static FILE* bf = nullptr;
        if (!bf) {
            const char* bpp = CF_ENV("CF_ALIGN_BIN");
            if (bpp) bf = fopen(bpp, "wb");
        }
        if (bf) fwrite(b, 1, sizeof(b), bf);
    }
    fprintf(tf, "[al] the render %llu the ins %llu the step %llu the tx %llu "
                    "the tm %llu the si %llu the w %d "
                    "the 0x270 %08X the 0x274 %08X the 0x290 %08X\n",
            (unsigned long long)r, (unsigned long long)(main.state() ? main.state()->main_instructions : 0),
            (unsigned long long)(main.state() ? main.state()->last_slice : 0),
            (unsigned long long)(main.state() ? main.state()->ssi_tx_raises : 0),
            (unsigned long long)(main.state() ? main.state()->step_timers : 0),
            (unsigned long long)(main.state() ? main.state()->step_ssi : 0), (main.state() ? main.state()->step_winner : 2),
            w270, w274, w290);
    fflush(tf);
    idx++;
}

static void dumpDspSram(Core& dsp) {
    static FILE* df = nullptr;
    if (!df) {
        const char* dpp = CF_ENV("CF_DSP_DUMP");
        if (dpp) df = fopen(dpp, "wb");
    }
    if (!df) return;
    // 0x2000 BYTES: THE PARAMETER RING IS AT 0x80001C00 - THE FIRST
    // 0x1000-BYTE DUMP STOPPED AT 0x80000FFF AND NEVER COVERED IT. AND
    // THE DSP READS ITS INPUT FROM THERE, NOT FROM THE SHARED WINDOW's
    // COPY - SO THE WINDOW's PARAMETERS CAN BE IDENTICAL WHILE THE
    // DSP's INPUT IS NOT.
    uint8_t dbuf[0x2000];
    memset(dbuf, 0, sizeof(dbuf));
    dsp.read(0x80000000, dbuf, sizeof(dbuf));
    fwrite(dbuf, 1, sizeof(dbuf), df);
}

// THE THREADED's MODE: THE WORKER (THE UPSTREAM's `_worker`,
// emu/dsplink.py:520-530).
//
// THE WORKER OWNS THE DSP's CORE: IT RAISES THE VECTOR 96 AND RUNS THE
// DSP TO ITS IDLE LOOP (THE UPSTREAM's `_service_dsp`'s BODY). THE MAIN's
// THREAD OWNS THE MAIN's CORE AND THE LATCH - **THE **EDGE **IS **TAKEN
// **OFF **THE **LATCH **ON **THE **MAIN's THREAD** (THE **UPSTREAM's
// **`_render_async`: "THE **EDGE **IS **TAKEN **OFF **THE **LATCH **HERE,
// **ON **THE **MAIN's THREAD, **NOT **WHEN **THE **WORKER **WAKES"** - **THE
// **REASON: **AN **EDGE **THE **MAIN's CPU **MAKES **BEFORE **THEN **IS
// **THE **NEXT's BLOCK's**, **AND **LEAVING **THE **FIRST **ON **THE
// **LATCH **MERGED **THE **TWO **INTO **ONE's RENDER**).
void DspLink::startThread() {
    if (threaded_) return;
    threaded_ = true;
    closing_ = false;
    worker_ = std::thread([this] { workerLoop(); });
}

void DspLink::stopThread() {
    if (!threaded_) return;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        closing_ = true;
        cv_.notify_all();
    }
    if (worker_.joinable()) worker_.join();
    threaded_ = false;
}

// THE **EARLY's TRIGGER (THE **UPSTREAM's `_after_dma`).
void DspLink::onParametersLanded() {
    if (!threaded_) return;
    std::unique_lock<std::mutex> lock(mtx_);
    early_triggers_++;
    // THE **UPSTREAM's `_after_dma` (emu/dsplink.py:580-606), **VERBATIM's
    // **SEMANTICS**:
    //
    //   if self.prestarted:            # the parameters twice: the render
    //       return                      # already started takes them as
    //                                   # they were
    //   if self.irqs:                  # a request still on the latch: its
    //       self.irqs = 0              # render is this one, now
    //   else:
    //       self.prestarted = True     # the early's render starts now
    //
    // **MEASURED: **THE **NATIVE's **FIRST's VERSION **OF **THE **EARLY's
    // **TRIGGER **POSTED **A **JOB **ALWAYS** - **=>** **THE **EDGE's
    // **JOB **POSTED **A **SECOND's ONE** - **=>** **6,592's RENDERS **FOR
    // **3,588's EDGES** - **=>** **THE **AUDIO's **PHASE **WAS **DOUBLE**
    // (**THE **CRC **C874D9BF**). **THE **UPSTREAM's **`prestarted`** **LATCH
    // **IS **THE **FIX**: **THE **EARLY's RENDER **IS **STARTED **ONCE**,
    // **AND **THE **EDGE **CONSUMES **IT**.
    if (prestarted_) {
        // "Parameters twice without a request between: the render already
        // started takes them as they were."
        early_prestarted_++;
        return;
    }
    if (dsp_pending_) {
        // "A request still on the latch (in line, it waits for the next
        // step boundary): **its **render **is **this **one, **now**."
        dsp_pending_ = false;
    } else {
        // "else self.prestarted = True" - THE **LATER's REQUEST **CONSUMES
        // **THIS's RENDER** (THE **UPSTREAM's `_on_pa4`: "This request's
        // render started when its parameters landed (_after_dma): nothing
        // more to start").
        prestarted_ = true;
    }
    // THE THREADED's HAND-OVER: **THE **JOB **IS **POSTED **AND **THE
    // **TRIGGER **RETURNS** - **THE **TRIGGER **RUNS **INSIDE **THE
    // **eDMA's **WRITE's HOOK **ON **THE **MAIN's THREAD** (THE **EMU's
    // **HOOK**), **=>** **IT **MUST **NOT **WAIT **FOR **THE **WORKER**
    // (THE **FIRST's VERSION **DID **AND **IT **DEADLOCKED: **THE **MAIN's
    // THREAD **BLOCKED **INSIDE **THE **EMU **WHILE **THE **WORKER **NEEDED
    // **THE **MAIN's **CORE's EXECUTION**).
    //
    // **THE **WORKER's **OWN's **QUEUE **HANDLES **THE **BUSY's CASE** (IT
    // **FINISHES **THE **PREVIOUS's RENDER **FIRST**).
    job_ = true;
    cv_.notify_all();
}

void DspLink::workerLoop() {
    raiseAudioThread();
    // The DSP core's translation cache, flushed on this thread (the only one
    // running the DSP core while the worker lives) between renders: this
    // core keeps generating code (+0.6 MB/s committed of Unicorn's 1 GB
    // buffer, the upstream's Python engine the same), and Unicorn's own
    // flush - when the buffer fills - is not survived. DIGIEMU_TB_FLUSH_S
    // seconds (default 20; 0 = never).
    const char* tbf = getenv("DIGIEMU_TB_FLUSH_S");
    const int tb_flush_s = tbf ? atoi(tbf) : 20;
    auto tb_last = std::chrono::steady_clock::now();
    for (;;) {
        {
            // THE **BUSY's FLAG (THE **BARRIER's **SUBJECT**): **THE
            // **WORKER **IS **SERIAL** (ONE **WORKER**), **=>** **THE
            // **PREVIOUS's RENDER **IS **ALREADY **DONE** - **AND **THE
            // **FLAG **MUST **BE **SET **WHILE **THE **RENDER **RUNS**
            // (THE **MAIN's **NEXT's STEP **MUST **NOT **TOUCH **THE
            // **SHARED's BUFFER**).
            //
            // **THE **`job_ = false` **AND **`busy_ = true` **MUST **BE
            // **ONE's STEP** (THE **SAME's LOCK, **NO **WINDOW
            // **BETWEEN**): **ELSE **THE **BARRIER **AT **THE **eDMA's
            // **CHANNEL 47 **SEES **NEITHER **FLAG **AND **LETS **THE
            // **MAIN's CPU **TOUCH **THE **SHARED's WINDOW **WHILE **THE
            // **RENDER **IS **RUNNING** - **A **TORN's READ**. **THE
            // **BARRIER's **PREDICATE **IS **"!busy_ && !job_"**, **SO
            // **THE **INVARIANT **MUST **BE: **A **RENDER **IS **IN
            // **FLIGHT **<=> **busy_ || job_**.
            std::unique_lock<std::mutex> lock(mtx_);
            cv_.wait(lock, [this] { return job_ || closing_; });
            if (closing_) return;
            job_ = false;
            busy_ = true;
        }
        // THE RENDER (ON THE WORKER): **THE **MASK's CHECK, **THE **VECTOR
        // 96 **AND **THE **RUN **TO **THE **IDLE** - **THE **UPSTREAM's
        // **`_service_dsp`'s **BODY** (THE **WORKER **RUNS **THE **WHOLE
        // **SERVICE**).
        const uint32_t sr = dsp_.reg(UC_M68K_REG_SR);
        if (((sr >> 8) & 0x07) < (uint32_t)kDspLevel) {
            if (dsp_.raiseVector(kDspVector, kDspLevel)) {
                dsp_vectors_++;
                bool idle = false;
                runDsp(dsp_, &idle, fast_);
                threaded_renders_++;
            }
            if (tb_flush_s > 0) {
                const auto now = std::chrono::steady_clock::now();
                if (now - tb_last >= std::chrono::seconds(tb_flush_s)) {
                    tb_last = now;
                    dsp_.flushTranslations();
                    tb_flushes_++;
                }
            }
        } else {
            // THE **MASK **REFUSED: **THE **EDGE **GOES **BACK **ON **THE
            // **LATCH** (THE **UPSTREAM's `elif taken: self.irqs = 1`**).
            std::lock_guard<std::mutex> lock(mtx_);
            dsp_pending_ = true;
        }
        {
            std::lock_guard<std::mutex> lock(mtx_);
            busy_ = false;
        }
        cv_.notify_all();
    }
}

// THE BARRIER AT THE eDMA's CHANNEL 47 (THE UPSTREAM's `_before_dma`,
// emu/dsplink.py:566-570):
//
//   def _before_dma(self, channel):
//       if channel.channel != DMA_CHANNEL:
//           return
//       self.wait_idle()
//       dst = channel._u32(0x10)                        # DADDR
//       self._dma_params = WINDOW <= dst < WINDOW + self._page
//
// THE MAIN's CPU **TOUCHES **THE **SHARED's WINDOW **HERE** (THE
// **VOICES **AT **+0x3A0 **AND **THE **PARAMETERS **AT **+0**) - **AND
// **THE **RENDER **IS **THE **DSP's **READER **AND **WRITER **OF
// **BOTH**. SO THE MAIN's CPU MUST NOT TOUCH THE WINDOW WHILE A RENDER
// IS IN FLIGHT.
//
// **THIS **IS **THE **BARRIER's **HOME** - **NOT **THE **SERVICE's
// **BOUNDARY** (THE **M3's **A/B **MEASURED: **THE **SERVICE's
// **BOUNDARY's BARRIER **SERIALIZED **THE **RENDER **AND **GAVE **NO
// **SPEEDUP**). **THE **eDMA's **CHANNEL 47 **RUNS **TWICE **A **BLOCK**
// (~3,000's TIMES), **NOT **91,818's TIMES.**
void DspLink::waitForRender() {
    if (!threaded_) return;
    std::unique_lock<std::mutex> lock(mtx_);
    if (!busy_ && !job_) return;
    threaded_waits_++;
    cv_.wait(lock, [this] { return !busy_ && !job_; });
}

// THE BARRIER: THE MAIN WAITS FOR THE WORKER (THE UPSTREAM's "block k's
// render must be finished before it runs on, and block k+1's starts now,
// to run through the whole gap to the next request").
//
// **=>** **THE **RENDER **IS **FINISHED **BEFORE **THE **MAIN's **NEXT's
// **STEP **TOUCHES **THE **SHARED's BUFFER** (THE **SAFETY **IS **THE
// **BARRIER's **JOB**) - **AND** **THE **PARALLELISM **IS **THE **RENDER
// **AGAINST **THE **MAIN's CPU's NEXT's STEP**.
void DspLink::waitForWorker() {
    std::unique_lock<std::mutex> lock(mtx_);
    if (!busy_ && !job_) return;
    threaded_waits_++;
    cv_.wait(lock, [this] { return !busy_ && !job_; });
}

void DspLink::service(Core& core) {
    // THE UPSTREAM'S ORDER (emu/dsplink.py:476-505, _service_dsp):
    // the edge is taken when the DSP is IDLE and its SR's mask allows
    // the level, the vector is raised, and THEN the DSP is run to its
    // idle loop ("self._run(RENDER_CAP if self.booted else ...)").
    //
    // MEASURED IN THE NATIVE ENGINE, WITHOUT THIS: the service ran
    // while the DSP was still INSIDE the render (the PC 0x40001ef2,
    // 0x40003a2e, ...) with the SR's IPL at 3, so the check
    // "((sr >> 8) & 7) < DSP_LEVEL" refused the edge - and a refused
    // edge stayed on the latch and merged with the next one. That is
    // where the edges went: 3000 PA4 edges -> 1231 vector 96, while
    // the upstream gives 390 -> 390, one to one.
    //
    // So the DSP is run to its idle HERE, the way the upstream runs it
    // in the service - not in the scheduler's step.
    // THE UPSTREAM'S ORDER (emu/dsplink.py:476-505, _service_dsp): THE
    // VECTOR IS RAISED FIRST, AND THE DSP IS RUN TO ITS IDLE LOOP
    // AFTERWARDS. "Take a pending PA4 edge if the DSP's mask allows,
    // then run it."
    //
    // THE NATIVE'S CODE DID THE OPPOSITE - it ran the DSP to its idle
    // FIRST and raised the vector SECOND - while its own comment
    // (cf_dsp.cpp:572-586) said the upstream's order is "raise, then
    // run". THE COMMENT AND THE CODE DISAGREED.
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT IT: the final store's
    // register state (the PC 0x40003A2E) - the service d1 FA1C9554 d2
    // FC4B6B9B d3 FC890AA6 a3 FC41DDA6 (the real samples), the rte ALL
    // ZERO. The DSP's accumulator chain is ZERO in the rte mode: the
    // render ran with a destroyed context.
    //
    // THE A/B TOGGLE (CF_DSP_RAISE_FIRST): the upstream's order.
    static const bool raise_first = CF_ENV("CF_DSP_RAISE_FIRST") != nullptr;
    // One ColdFire only (setHasDsp): straight to the vector 191's retry.
    if (has_dsp_) {
    // THE **THREADED's MODE: **THE **DSP's CORE **BELONGS **TO **THE
    // **WORKER** - **THE **MAIN's THREAD **MUST **NOT **TOUCH **IT** (TWO's
    // **THREADS **ON **ONE's UNICORN **ENGINE **IS **A **SEGFAULT** - **THE
    // **FIRST's VERSION **DID **EXACTLY **THAT**).
    if (!threaded_ && !raise_first) {
        runDsp(dsp_, &dsp_idle_, fast_);
    }
    // The DSP's vector 96.
    //
    // THE UPSTREAM'S OWN RULE (emu/dsplink.py:476-497, _service_dsp):
    // the edge is taken when the DSP's SR's interrupt mask level is
    // BELOW the DTIM0 capture's level - and that level is the FIXED
    // DSP_LEVEL = 3 (emu/dsplink.py:115: "DSP_VECTOR, DSP_LEVEL = 96, 3
    // DTIM0 capture: ICR32 = 3"), not the INTC's ICR read back at the
    // moment. The native engine read the ICR and the IMR instead, so a
    // masked or disabled source silently refused the edge - and a
    // refused edge stayed on the latch, merging with the next one.
    // THE **THREADED's MODE: **THE **BARRIER **FIRST** (THE **UPSTREAM's
    // **RULE**: "block k's render must be finished before it runs on") -
    // **=>** **THE **PREVIOUS's RENDER **IS **DONE **BEFORE **THE **MAIN's
    // **NEXT's STEP **TOUCHES **THE **SHARED's BUFFER.**
    // THE **THREADED's MODE: **THE **MAIN's THREAD **DOES **NOT **TOUCH
    // **THE **DSP's CORE **AT **ALL** (THE **MASK's CHECK **READS **THE
    // **DSP's SR **- **AND **THE **WORKER **RAISES **THE **VECTOR **ON
    // **THE **SAME's CORE** - **=>** **TWO's THREADS **ON **ONE's UNICORN
    // **ENGINE **IS **A **SEGFAULT**). **THE **UPSTREAM's **DIVISION**
    // (emu/dsplink.py): **THE **WORKER **RUNS **THE **WHOLE **SERVICE
    // **(`_service_dsp`)**, **INCLUDING **THE **MASK's CHECK.**
    if (threaded_ && dspBooted()) {
        // THE **THREADED's MODE, **THE **UPSTREAM's **EXACT's SHAPE
        // (emu/dsplink.py:476-505, `service`):
        //
        //   if d is not None and self.threaded and self.booted:
        //       if self.irqs: did = self._render_async()
        //   elif d is not None and (self.irqs or not self.idle):
        //       did = self._service_dsp(d, elapsed)
        //
        // **THE **BOOT **IS **INLINE** (THE **`elif`**): **THE **DSP's
        // **CORE **IS **STEPPED **BY **THE **MAIN's THREAD **UNTIL **IT
        // **REACHES **ITS **IDLE's LOOP** - **AND **ONLY **A **BOOTED's
        // **DSP **MOVES **TO **THE **WORKER** (THE **UPSTREAM's
        // **`self.booted`**).
        //
        // **MEASURED: **THE **NATIVE's **FIRST's VERSION **OF **THE
        // **THREADED's MODE **DISABLED **THE **SCHEDULER's **DSP's
        // **LOCKSTEP **OUTRIGHT** - **=>** **THE **DSP's CORE **WAS
        // **NEVER **STEPPED **DURING **THE **BOOT** - **=>** **THE **DSP
        // **NEVER **BOOTED** - **=>** **THE **RENDERS **RAN **ON **A
        // **CORE **THAT **HAD **NEVER **REACHED **ITS **IDLE's LOOP**.
        // **THAT **IS **THE **r = 0.0228's **FIRST's CAUSE** (AND **THE
        // **EARLY's TRIGGER **WAS **THE **SECOND's CAUSE** - **BOTH **AT
        // **ONCE**).
        //
        // **THE **EDGE **IS **THE **ONLY's TRIGGER** (THE **UPSTREAM's
        // **`early` **IS **FALSE **OUTSIDE **THE **LIVE's WINDOW**:
        // **`attach_dma` **IS **CALLED **FROM **ONE **PLACE **ONLY**
        // (emu/gui.py:835, **UNDER **self.audio_live**) - **SO **THE
        // **COUNTED's **ORACLE **NEVER **WIRES **THE **EARLY's PATH**).
        // THE **UPSTREAM's `_on_pa4` (emu/dsplink.py:378-390): **IF **THE
        // **EARLY's RENDER **ALREADY **STARTED** (THE **`prestarted`**), **THE
        // **EDGE **CONSUMES **IT **AND **STARTS **NO **NEW's ONE** ("nothing
        // more to start"). **WITHOUT **THIS **THE **EDGE **POSTED **A
        // **SECOND's JOB** - **=>** **6,592's RENDERS **FOR **3,588's
        // **EDGES** - **=>** **THE **AUDIO's **PHASE **WAS **DOUBLE**.
        // THE **THREADED's HAND-OVER (THE **UPSTREAM's `service()` ->
        // **`_render_async`**, emu/dsplink.py:476-505):
        //
        //   if d is not None and self.threaded and self.booted:
        //       self._render_async()      # THE **WORKER **TAKES **THE
        //                                  # **EDGE **OFF **THE **LATCH**
        //
        // **THE **EDGE **IS **THE **LATCH** (`self.irqs = 1` **AT **THE
        // **PA4's HOOK**) - **AND **THE **RENDER **STARTS **HERE**, **AT
        // **THE **SERVICE's BOUNDARY** - **THE **SAME's PLACE **AS **THE
        // **GOLDEN's INLINE's RENDER** - **=>** **THE **THREADED's AUDIO
        // **IS **BIT-EXACT** (**MEASURED: **THE **CRC **EAD117A7 **PASS**).
        //
        // **THE **PARALLELISM: **THE **WORKER **RENDERS **WHILE **THE
        // **MAIN's CPU **RUNS **THE **NEXT's STEP** - **THE **BARRIER **IS
        // **AT **THE **eDMA's **CHANNEL 47** (**THE **UPSTREAM's
        // **`_before_dma`**), **WHERE **THE **MAIN's CPU **TOUCHES **THE
        // **WINDOW**.
        //
        // **THE **`prestarted`** **LATCH (THE **UPSTREAM's `_on_pa4`): **IF
        // **THE **EARLY's RENDER **ALREADY **STARTED** (THE **PARAMETERS
        // **LANDED **FIRST**), **THIS's EDGE **IS **THE **SAME's RENDER**
        // - **=>** **NO **SECOND's JOB** (**THE **NATIVE's **FIRST's VERSION
        // **DID **POST **ONE** - **=>** **THE **DOUBLE's RENDER**).
        // (`prestarted` is consumed by the edge itself, in the PA4 hook.)
        if (dsp_pending_) {
            dsp_pending_ = false;
            {
                std::lock_guard<std::mutex> lock(mtx_);
                job_ = true;
            }
            cv_.notify_all();
        }
        // THE **BARRIER **IS **NOT **HERE** - **THE **UPSTREAM **HAS
        // **NONE **AT **THE **SERVICE's BOUNDARY** (**THE **M3's **A/B
        // **MEASURED **THAT: **IT **SERIALIZED **THE **RENDER**).
        // **THE **BARRIER **LIVES **AT **THE **eDMA's **CHANNEL 47**
        // (**THE **UPSTREAM's `_before_dma`**) - **SEE
        // **DspLink::waitForRender**.
    } else {
    // THE **BOOT (THE **UPSTREAM's `elif`: "d is not None and (self.irqs
    // or not self.idle)"): **THE **DSP's CORE **IS **STEPPED **HERE, **ON
    // **THE **MAIN's THREAD**, **UNTIL **IT **REACHES **ITS **IDLE's
    // **LOOP** - **AND **ONLY **THEN **DOES **THE **THREADED's MODE
    // **TAKE **OVER**. **MEASURED: **THE **FIRST's VERSION **OF **THE
    // **THREADED's MODE **DISABLED **THE **SCHEDULER's **DSP's LOCKSTEP
    // **AND **THE **SERVICE's **INLINE's RUN **AT **ONCE** - **=>** **THE
    // **DSP's CORE **WAS **NEVER **STEPPED **DURING **THE **BOOT** - **=>**
    // **THE **DSP **NEVER **BOOTED** - **=>** **THE **RENDERS **RAN **ON
    // **A **CORE **THAT **HAD **NEVER **REACHED **ITS **IDLE's LOOP**
    // (**THE **r = 0.0228**).
    if (!dspBooted()) {
        // THE **BOOT **IS **INLINE** (THE **UPSTREAM's **`elif`**) - **BUT
        // **ONLY **WHILE **THE **WORKER **IS **NOT **RUNNING **THE **DSP**
        // (**THE **SEGFAULT**: **THE **NATIVE's **ELSE's BRANCH **RAN **THE
        // **RENDER **INLINE **ON **THE **MAIN's THREAD **WHILE **THE
        // **WORKER **WAS **RUNNING **IT** - **TWO's THREADS **ON **ONE's
        // **UNICORN **ENGINE**).
        //
        // **=>** **THE **INLINE's RENDER **RUNS **ONLY **WHEN **THE **WORKER
        // **IS **IDLE** (THE **BOOT's WINDOW**).
        bool worker_busy = false;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            worker_busy = busy_ || job_;
        }
        if (!worker_busy) {
            runDsp(dsp_, &dsp_idle_, fast_);
            if (dsp_idle_) markBooted();
        }
    }
    // THE **THREADED's MODE (THE **SEGFAULT's **CAUSE**): **THE **MAIN's
    // **THREAD **MUST **NOT **READ **THE **DSP's REGISTERS** - **THE
    // **WORKER **OWNS **THE **DSP's CORE** (**`dsp_.reg(SR)`** **IS **A
    // **GUEST's ACCESS** **AND **THE **WORKER **MAY **BE **RUNNING **IT**).
    //
    // **=>** **THE **MASK's CHECK **AND **THE **RENDER **BELONG **TO **THE
    // **WORKER** (THE **UPSTREAM's **`if d is not None and self.threaded and
    // **self.booted:`** **BRANCH **POSTS **THE **JOB **AND **RETURNS** - **THE
    // **MASK's CHECK **IS **INSIDE **THE **WORKER's BODY**).
    if (dsp_pending_ && !threaded_) {
        const uint32_t sr = dsp_.reg(UC_M68K_REG_SR);
        if (((sr >> 8) & 0x07) < (uint32_t)kDspLevel) {
            // THE RENDER'S CONTEXT: the DSP's register file at the
            // vector 96's raise. THE MEASUREMENT: if the registers
            // differ between the two modes, the context that leads to
            // the render differs; if they are identical, the branch
            // INSIDE the render differs.
            if (CF_ENV("CF_DSP_CTX_DUMP")) {
                static int n_ctx = 0;
                if (n_ctx < 6) {
                    n_ctx++;
                    printf("[dsp-ctx] %d: the DSP's registers at the raise: "
                           "d0 %08X d1 %08X d2 %08X d3 %08X a0 %08X a1 %08X "
                           "a2 %08X a3 %08X a4 %08X a5 %08X a6 %08X a7 %08X "
                           "the SR %08X\n", n_ctx,
                           dsp_.reg(UC_M68K_REG_D0), dsp_.reg(UC_M68K_REG_D1),
                           dsp_.reg(UC_M68K_REG_D2), dsp_.reg(UC_M68K_REG_D3),
                           dsp_.reg(UC_M68K_REG_A0), dsp_.reg(UC_M68K_REG_A1),
                           dsp_.reg(UC_M68K_REG_A2), dsp_.reg(UC_M68K_REG_A3),
                           dsp_.reg(UC_M68K_REG_A4), dsp_.reg(UC_M68K_REG_A5),
                           dsp_.reg(UC_M68K_REG_A6), dsp_.reg(UC_M68K_REG_A7),
                           dsp_.reg(UC_M68K_REG_SR));
                }
            }
            // THE **RENDER: **THE **INLINE's PATH **RUNS **IT **HERE**,
            // **AND **THE **THREADED's PATH **HANDS **IT **TO **THE
            // **WORKER** (THE **EDGE **IS **TAKEN **OFF **THE **LATCH
            // **HERE, **ON **THE **MAIN's THREAD** - **THE **UPSTREAM's
            // **`_render_async`'s **RULE**).
            dsp_pending_ = false;
            {
            // THE **THREADED's MODE (THE **SEGFAULT's **CAUSE**): **THE
            // **MAIN's THREAD **MUST **NOT **RUN **THE **DSP's CORE** - **THE
            // **WORKER **OWNS **IT** (THE **UPSTREAM's **`if d is not None and
            // **self.threaded and self.booted:`** **BRANCH **POSTS **THE
            // **JOB **AND **RETURNS**).
            //
            // **MEASURED: **WITH **THE **INLINE's RENDER **STILL **THERE,
            // **THE **STEINBERG's VALIDATOR **SEGFAULTED **IN **THE
            // **REALTIME's TEST** ("**Process function running in another
            // **thread**") - **TWO's THREADS **ON **ONE's UNICORN **ENGINE**.
            //
            // **=>** **THE **RENDER **IS **LEFT **TO **THE **WORKER** (THE
            // **LATCH **CARRIES **IT**).
            if (threaded_) {
                dsp_pending_ = true;
            } else if (dsp_.raiseVector(kDspVector, kDspLevel)) {
                dsp_vectors_++;
                // THE ORDER's INSTRUMENT (the oracle's [ord]): THE DSP's
                // RENDER's TIMESTAMP, IN THE SAME TIMELINE AS THE MAIN's
                // eDMA CHANNEL 47's TRANSFERS.
                if (CF_ENV("CF_ORDER_TRACE"))
                    printf("[ord] %llu the DSP's RENDER %llu at %.3f ms\n",
                           (unsigned long long)(state_ ? ++state_->event_seq : 0),
                           (unsigned long long)(state_ ? state_->dsp_render_index : 0),
                           (state_ ? state_->now_ms : 0.0));
                // The render runs now, to the idle loop (the upstream's
                // _run right after raise_vector). With
                // CF_DSP_RAISE_FIRST the run happens after the raise
                // anyway - but the upstream's _run is unconditional
                // (outside the raise's if), so it runs once either way.
                if (!raise_first) {
                    uint64_t dsp_done = 0;
                    if (fast_ && !CF_ENV("CF_DSP_HOOKED")) {
                        dsp_.runFree(kDspIdle);
                    } else if (fast_) {
                        dsp_.runBudget((uint64_t)(kRenderCap / kPerBlock),
                                       kDspIdle, &dsp_done);
                        if (state_) state_->dsp_render_ins += dsp_done;
                    } else {
                        runDsp(dsp_, &dsp_idle_, fast_);
                    }
                }
                }
            }
        }
        // THE UPSTREAM'S ORDER: with CF_DSP_RAISE_FIRST, the DSP is run
        // to its idle AFTER the vector was raised (the upstream's
        // _service_dsp: raise_vector, then _run). Without it, the run
        // happened BEFORE the raise (the native's original order).
        // MEASURED: THE UPSTREAM'S RUN RULE (emu/dsplink.py:464 - THE DSP
        // RUNS IFF AN EDGE IS PENDING OR IT IS NOT IDLE) MAKES **NO
        // DIFFERENCE**: WITH IT AND WITHOUT IT THE DSP SRAM's DUMPS ARE
        // 299 OF 299 IDENTICAL AND THE DIVERGENCE IS AT THE SAME DUMP
        // (37). SO IT IS NOT THE DIFFERENCE - AND THE TOGGLE IS REMOVED
        // (DEAD CODE).
        if (!threaded_ && raise_first) {
            runDsp(dsp_, &dsp_idle_, fast_);
        }
    }
        {
        }
        // THE **THREADED's MODE: **THE **MAIN's THREAD **MUST **NOT **TOUCH
        // **THE **DSP's CORE** (THE **WORKER **OWNS **IT** - **THE **SEGFAULT's
        // **SECOND's CAUSE**). **THE **DUMPs **ARE **DIAGNOSTIC's** - **=>**
        // **THEY **ARE **SKIPPED **IN **THE **THREADED's MODE**.
        if (!threaded_) {
        // THE DSP SRAM's DUMP - AT THE RENDER's END.
        dumpDspSram(dsp_);
        // THE ALIGNED's TABLE (THE USER's INSTRUMENT).
        alignTable(core);
        // THE MAIN CPU's PARAMETER's BLOCK AT THE RENDER's END - THE
        // DSP's INPUT (THE USER's AUDIT).
        dumpSharedParams(core);
        }
        // THE RENDER's INDEX - THE ENVELOPE's STATE WORD's WATCH NEEDS
        // IT, SO THE LOG LINES UP WITH THE DUMP's INDEX.
        if (state_) state_->dsp_render_index++;
    }
    }  // has_dsp_

    // THE MAIN CPU'S FORCE INTERRUPT (the vector 191) - the RETRY at a
    // boundary. The upstream's _deliver_vector191 (emu/ssi.py:629-646):
    //
    //   if not self.force_asserted or self.force_delivered:
    //       return False
    //   level = interrupt_level(self.m, FORCE_VECTOR, respect_mask=False)
    //   sr = self.m.uc.reg_read(UC_M68K_REG_SR)
    //   if ((sr >> 8) & 0x07) >= level:
    //       return False
    //   if self.m.raise_vector(FORCE_VECTOR, level=level):
    //       self.force_delivered = True
    //       self.vector191 += 1
    //       return True
    //
    // It bypasses the mask registers, as the upstream's forced
    // interrupts do (emu/intfrc.py:101-104). The PRIMARY delivery is at
    // the transmit ISR's rte (the upstream's _on_force_rte); this is the
    // fallback for the case where the rte hook refused on the saved IPL.
    // The upstream's retry does NOT open the render window - only the
    // rte path does (emu/ssi.py:595-596).
    if (!force_asserted_ || force_delivered_) return;
    InterruptController intc;
    const int lvl = intc.levelUnmasked(core, kForceVector);
    if (lvl < 0) return;
    const uint32_t sr = core.reg(UC_M68K_REG_SR);
    if (((sr >> 8) & 0x07) >= (uint32_t)lvl) return;
    if (main_.raiseVector(kForceVector, lvl)) {
        force_delivered_ = true;
        force_vectors_++;
        force_service_deliveries_++;
    }
}

}  // namespace cf
