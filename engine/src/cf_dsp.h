// cf_dsp.h - the two cores' link: the main CPU's PA4 edge becomes the
// DSP's vector 96, and the transmit ISR's completion becomes the main
// CPU's force interrupt (the vector 191).
//
// The upstream's own description of the chain (emu/dsplink.py:5-46):
//
//   * main PB6 is the DSP's reset;
//   * DSP PG2 -> the main edge port, pin 4 (INTC0 source 4, vector 68);
//   * main PA4 -> the DSP's DMA timer 0 input, which captures any edge
//     (vector 96).
//
//   RUNNING: each 32-frame audio block, the interrupt of the SSI1
//   transmit DMA (eDMA channel 54, vector 174) toggles PA4 through
//   0x4008d82a, and the DSP's DMA-timer capture interrupt (vector 96)
//   runs the render at 0x400008fa. The render copies the voice
//   parameters the main CPU left at +0x000..+0x39f into its SRAM,
//   renders eight voices of 32 samples and copies them to
//   +0x3a0..+0x79f. The main CPU's render (vector 191) runs eDMA
//   channel 47 twice a block, through SSRT: the voices in, and the next
//   parameters out.
//
// The addresses and the levels, from the upstream's own constants:
//   GPIO       0xEC094000
//   PA4_SET    GPIO + 0x18     the main PPDSDR_A, bit 4
//   PA4_CLR    GPIO + 0x24     the main PCLRR_A, bit 4
//   PA4_BIT    0x10
//   DSP_VECTOR 96, DSP_LEVEL 3  (the DTIM0 capture, INTC0 source 32)
//   INTFRCH1   0xFC04C010      the INTC1's forced-interrupt register
//   SOURCE63   0x80000000      the bit the transmit ISR sets
//   FORCE_VECTOR 191           the main CPU's render
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>

#include "cf_engine.h"
#include "cf_state.h"
#include "cf_diag.h"
#include "cf_periph.h"

namespace cf {
// THE RENDER's INDEX - THE DSP's RENDER COUNT. THE ENVELOPE's STATE
// WORD's WATCH (boot_harness.cpp) USES IT TO LINE ITS LOG UP WITH
// THE DSP SRAM's DUMP's INDEX.
extern uint64_t g_dsp_render_index;
// THE UPSTREAM'S self.idle (emu/dsplink.py:438). IT STARTS FALSE, BECAUSE
// THE UPSTREAM RUNS THE DSP WHILE IT BOOTS (emu/dsplink.py:500).
// (DECLARED IN THE DspLink - SEE BELOW.)

// The two cores' link.
// THE v191's IPL (the instrument for the "the render's level" question):
// the SR's IPL at the v191's ENTRY and at its rte.
extern uint64_t g_v191_ipl_entry[8];
extern uint64_t g_v191_ipl_rte[8];
extern uint64_t g_v191_ipl_hist[8];

class DspLink {
public:
    DspLink(Core& main, Core& dsp, EngineState* state)
        : main_(main), dsp_(dsp), state_(state) {}

    // THE THREADED's MODE (THE UPSTREAM's `threaded`, emu/dsplink.py:291):
    // "renders run on a thread of their own, alongside the main CPU's
    // emulation, as the two chips do. **The live-audio window turns it on
    // (emu/gui.py); every other run steps the DSP in line, so it is
    // deterministic.**"
    //
    // **=>** **THE **THREADED's MODE **IS **A **LIVE-MODE's FEATURE** (THE
    // DOC's §2's SHAPE B), **NOT **A **PARITY's CHANGE** - **AND **THE
    // DEFAULT **STAYS **FALSE** (THE CRC's GATE **PROVES **THE
    // SEQUENTIAL's PATH).
    void startThread();
    // THE **LIVE's MODE (THE **M5**): **THE **DSP's RUN **USES **THE
    // **BUDGET's **BLOCK's ACCOUNTING** (THE **UPSTREAM's OWN** - **THE
    // **COUNTED's GATE **MUST **NOT **USE **THIS**).
    void setFastMode(bool on) { fast_ = on; }
    void stopThread();
    bool threaded() const { return threaded_; }
    // THE **M3's MEASUREMENT's ACCESSORS.
    uint64_t earlyTriggers() const { return early_triggers_; }
    uint64_t earlyPrestarted() const { return early_prestarted_; }
    uint64_t edgesConsumed() const { return edges_consumed_; }
    uint64_t threadedRenders() const { return threaded_renders_; }
    uint64_t tbFlushes() const { return tb_flushes_; }
    uint64_t threadedWaits() const { return threaded_waits_; }

    // THE **EARLY's TRIGGER (THE **UPSTREAM's `_after_dma`,
    // emu/dsplink.py:580-606): **THE **eDMA's **CHANNEL 47 **WROTE **THE
    // **PARAMETERS **INTO **THE **SHARED's WINDOW - **=>** **THE **RENDER
    // **CAN **START **NOW** (A **BLOCK **BEFORE **THE **PA4's REQUEST**),
    // **AND **IT **RUNS **IN **PARALLEL **WITH **THE **MAIN's CPU.**
    // **THE **UPSTREAM's **RULE: **IF **A **REQUEST **IS **ON **THE
    // **LATCH, **TAKE **IT **NOW** (THE **RENDER **IS **THIS **ONE**);
    // **ELSE **MARK **THE **RENDER **AS **PRESTARTED** (IT **STARTS **WHEN
    // **THE **REQUEST **ARRIVES**).**
    void onParametersLanded();

    // THE DIAGNOSTIC's MODE: **THE **v191's PHASE's HOOKs (FOUR **CODE's
    // HOOKs **ON **THE **MAIN's CODE's PAGE**) **AND **THEIR **PRINTS** ARE
    // **THE **INSTRUMENT's BUSINESS, **NOT **THE **ENGINE's.** **THE
    // PRODUCTION's BUILD **LEAVES **THIS **OFF** - **AND **THE **MEASURED
    // **TAX **OF **A **CODE's HOOK **ON **THE **MAIN's PAGE **IS **THE
    // **WHOLE's **DIFFERENCE **BETWEEN **THE **DIAGNOSTIC's BUILD **AND
    // **THE **CLEAN's ONE** (cf_engine.h:61: **THE **HOOK **MARKS **THE
    // **WHOLE's 1 MiB's PAGE **AS **A **TLB_WATCHPOINT**).
    void setDiagnosticMode(bool on) {
        diagnostic_ = on;
    }
    bool diagnosticMode() const {
        return diagnostic_;
    }

    // Install the GPIO hooks over the PA4 registers, on the MAIN core:
    // the main CPU writes them and the DSP must see the edge.
    bool install();

    // The SSI source: the render window lives there (the upstream's
    // emu/ssi.py owns it), and the DspLink opens and closes it.
    //
    // THE SSI's STEP's RULE ALSO READS THE FORCED VECTOR's FLAGS - the
    // upstream keeps both interrupt families in ONE object (emu/ssi.py),
    // so its step() sees them LIVE. The native splits them, so the
    // DspLink hands the SSI POINTERS to its own flags.
    void setSsi(SsiDma* ssi) {
        ssi_ = ssi;
        if (ssi_) {
            ssi_->setForceFlags(&force_asserted_, &force_delivered_);
        }
    }
    // THE UPSTREAM'S "early" TRIGGER (emu/dsplink.py:578-606): the
    // render starts when the PARAMETERS' DMA lands (the dest inside the
    // shared window). The upstream's own reason (emu/dsplink.py:571-583):
    // "Started as soon as its parameters land it has a whole block to
    // run beside the main CPU, and the wait before the voices are moved
    // is the guarantee."
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT IT: the DSP's render's
    // source (the shared window's parameter block) is ALL ZEROS in the
    // rte mode while it has 252 non-zero bytes in the service mode -
    // the render runs a block late and renders the previous block's
    // (empty) parameters. The PA4 edge - the native's only trigger - is
    // a WHOLE BLOCK later than the parameters landing.
    void requestRenderOnDma() {
        render_requests_++;
        dsp_pending_ = true;
    }
    // A machine with ONE ColdFire (Digitakt mk1, Model:Cycles/Samples): no
    // second CPU to drive. The link then only delivers the main CPU's own
    // render (the forced vector 191 - the upstream's emu/ssi.py does that
    // for every Digitakt-family device) and never touches the DSP core.
    void setHasDsp(bool v) { has_dsp_ = v; }
    bool hasDsp() const { return has_dsp_; }

    // The GPIO write hook: the PA4 edge. It counts the edges and raises
    // the DSP's vector 96, but only when the DSP's mask allows its level
    // - the edge is a latch (the DTIM0's capture flag), so an edge that
    // arrives while the DSP cannot take it is ONE interrupt, not several
    // (the upstream's own note, emu/dsplink.py:370-372).
    static void gpio_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                          int size, int64_t value, void* user_data);

    // The forced interrupt: the transmit ISR sets INTFRCH1's bit 31 and
    // the main CPU's render (the vector 191) is raised on the ISR's rte.
    // The upstream watches the register and raises the vector from the
    // rte hook (emu/ssi.py:567-596); the native engine raises it at the
    // next step boundary, which is the same place the upstream's rte
    // hook runs at.
    bool installForceHook();
    static void intfrch_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                              int size, int64_t value, void* user_data);

    // Take the pending force interrupt, if the CPU's mask allows it.
    void service(Core& core);
    // THE BARRIER FOR THE eDMA's CHANNEL 47 (THE UPSTREAM's `_before_dma`,
    // emu/dsplink.py:566-570: "self.wait_idle()"): THE **CHANNEL 47's
    // TRANSFER **TOUCHES **THE **SHARED's WINDOW - **THE **VOICES **AT
    // **+0x3A0 **AND **THE **PARAMETERS **AT **+0** - **AND **THE
    // **RENDER **IS **THE **DSP's **READER **AND **WRITER **OF **BOTH**.
    // SO THE MAIN's CPU MUST NOT TOUCH THE WINDOW WHILE A RENDER IS IN
    // FLIGHT.
    void waitForRender();
    // THE DSP's BOOT's STATE (THE UPSTREAM's `self.booted`,
    // emu/dsplink.py:439): TRUE WHEN THE DSP's PC REACHED ITS IDLE LOOP.
    // THE THREADED's MODE TAKES OVER ONLY AFTER IT - THE UPSTREAM's
    // `service()`: "if d is not None and self.threaded and self.booted".
    bool dspBooted() const { return booted_.load(std::memory_order_acquire); }
    void markBooted() { booted_.store(true, std::memory_order_release); }

    // THE HAND-OVER POINT: the transmit ISR's tail.
    //
    // The upstream's own rule (emu/ssi.py:578-596, and the symbol note
    // at emu/symbols.py:1150-1153): "An SSI model may only hand vector
    // 191 over at this narrow RTE boundary; changing PC from the
    // INTFRCH memory-write hook is unsafe."
    //
    // MEASURED IN THE NATIVE ENGINE, WITHOUT THIS: the vector 191 was
    // delivered from the step boundary instead, comparing the LIVE sr
    // - which at that point carries the transmit ISR's own level - and
    // so it was refused whenever the two matched (the trace: the IPL 5
    // and the level 5). The result was 1748 vector 191s against 3117
    // transmit interrupts, while the upstream delivers one per
    // interrupt (390 of 390).
    //
    // The upstream's gate is the SAVED sr in the frame the pending rte
    // is about to pop - the interrupted context's IPL - and the vector
    // is taken NESTED, so the vector 191's own rte comes back to this
    // same rte and the outer rte then pops the transmit ISR's frame.
    bool installForceRteHook();
    static void force_rte_cb(uc_engine* uc, uint64_t address, uint32_t size,
                             void* user_data);
    // The vector 191's rte (0x4E73) - the handler's own return.
    static void handler_rte_cb(uc_engine* uc, uint64_t address, uint32_t size,
                               void* user_data);
    // The vector 191's phases (the entry, the calls, the rte).
    static void handler_phase_cb(uc_engine* uc, uint64_t address,
                                 uint32_t size, void* user_data);
    void onForceRte();

    // The render request: THERE IS NONE. The upstream's "early" render
    // - the one the DMA's completion starts - is attached only under
    // live audio (emu/gui.py:820-845) and its _after_dma returns
    // immediately when "self.early" is False (emu/dsplink.py:584).
    // Outside live audio the PA4 edge is the ONLY source of the DSP's
    // vector 96 (emu/dsplink.py:358-396): 390 edges, 390 renders, one
    // to one.
    //
    // MEASURED: with the DMA ALSO asking for a render, the native
    // engine's counters were 3000 PA4 edges + 1681 DMA requests ->
    // 1231 vector 96, and the first render ran BEFORE the first DMA
    // transfer (its parameter hash CB119662 against the transfer's
    // 0EC5D616). The two sources shared one latch.

    // The counters, for the report.
    uint64_t pa4Edges() const { return pa4_edges_; }
    uint64_t dspVectors() const { return dsp_vectors_.load(); }
    uint64_t forceVectors() const { return force_vectors_; }
    uint64_t forceAsserted() const { return force_assertions_; }
    uint64_t forceRteDeliveries() const { return force_rte_deliveries_; }
    uint64_t forceServiceDeliveries() const { return force_service_deliveries_; }
    uint64_t forceRteHits() const { return force_rte_hits_; }
    uint64_t forceRteRejects() const { return force_rte_rejects_; }
    // The DMA's render requests: always zero now (see above).
    uint64_t renderRequests() const { return render_requests_; }

    // The main CPU's PA4 level.
    // M12a: the run-time state (cf_save.h). Saved only with no render in
    // flight (quiesce() first): job_/busy_ are then false by definition.
    void quiesce() { if (threaded_) waitForWorker(); }
    template <class A> void stateIo(A& a) {
        a(pa4_); a(dsp_idle_); a(dsp_pending_); a(booted_); a(pa4_edges_);
        a(dsp_vectors_); a(render_requests_); a(dsp_report_);
        a(force_asserted_); a(force_rte_hits_); a(force_rte_rejects_);
        a(force_delivered_); a(force_assertions_); a(force_rte_deliveries_);
        a(force_service_deliveries_); a(force_vectors_); a(prestarted_);
        a(threaded_renders_); a(tb_flushes_); a(threaded_waits_);
        a(early_triggers_); a(early_prestarted_); a(edges_consumed_);
    }
    int pa4Level() const { return pa4_; }

private:
    // THE DIAGNOSTIC's MODE (THE v191's PHASE's HOOKs).
    bool diagnostic_ = false;
    SsiDma* ssi_ = nullptr;
    Core& main_;
    Core& dsp_;
    // THE ENGINE's STATE (THE **CLOCK **AND **THE **COUNTERS**).
    EngineState* state_ = nullptr;
    int pa4_ = 0;             // the PA4 line's level    // THE UPSTREAM'S self.idle (emu/dsplink.py:438): TRUE WHEN THE DSP's
    // PC IS AT ITS IDLE LOOP (0x40000B90).
    bool dsp_idle_ = false;
    // THE **LATCH (THE **UPSTREAM's `self.irqs`): **THE **WORKER **PUTS
    // **THE **EDGE **BACK **ON **IT **WHEN **THE **MASK **REFUSES** - **AND
    // **THE **MAIN's THREAD **TAKES **IT **OFF** - **=>** **IT **IS
    // **SHARED **BETWEEN **THE **THREADS** - **=>** **IT **IS **ATOMIC**.
    std::atomic<bool> dsp_pending_{false};
    // THE DSP's BOOT (THE UPSTREAM's `self.booted`): THE THREADED's MODE
    // TAKES OVER ONLY AFTER THE DSP REACHED ITS IDLE LOOP.
    std::atomic<bool> booted_{false};
    uint64_t pa4_edges_ = 0;
    std::atomic<uint64_t> dsp_vectors_{0};
    uint64_t render_requests_ = 0;
    int dsp_report_ = 0;
    bool force_asserted_ = false;
    uint64_t force_rte_hits_ = 0;
    uint64_t force_rte_rejects_ = 0;
    bool force_delivered_ = false;
    uint64_t force_assertions_ = 0;
    uint64_t force_rte_deliveries_ = 0;
    uint64_t force_service_deliveries_ = 0;
    uint64_t force_vectors_ = 0;

    // ---- THE THREADED's MODE (THE UPSTREAM's `_busy`/`_job`/`_lock`) ----
    bool threaded_ = false;
    bool has_dsp_ = true;
    // THE **LIVE's MODE (THE **M5**): **THE **DSP's RUN **USES **THE
    // **BUDGET's **BLOCK's ACCOUNTING** (THE **UPSTREAM's OWN**).
    bool fast_ = false;
    std::thread worker_;
    std::mutex mtx_;
    std::condition_variable cv_;
    bool job_ = false;       // a render is requested
    bool busy_ = false;      // a render is in flight
    bool prestarted_ = false;  // the parameters landed; the render waits
                                // for the request (the upstream's flag)
    bool closing_ = false;   // the worker is to stop
    // THE **WORKER's OWN's COUNTERS (THE **THREAD's HEALTH**).
    uint64_t threaded_renders_ = 0;
    uint64_t tb_flushes_ = 0;      // the DSP core's translation-cache flushes
    uint64_t threaded_waits_ = 0;
    // THE **EARLY's TRIGGER's COUNT (THE **M3's **MEASUREMENT**): **HOW
    // **MANY's TIMES **THE **PARAMETERS **LANDED** (THE **UPSTREAM's
    // **`_after_dma`**).
    uint64_t early_triggers_ = 0;
    uint64_t early_prestarted_ = 0;
    uint64_t edges_consumed_ = 0;   // PA4 edges that found their render started

    // THE WORKER's LOOP: THE RENDER, ON ITS OWN's THREAD.
    void workerLoop();
    // THE RENDER, ON THE WORKER (THE UPSTREAM's `_service_dsp`'s BODY).
    void renderOnWorker();
    // THE BARRIER: THE MAIN WAITS FOR THE WORKER (THE UPSTREAM's
    // "block k's render must be finished before it runs on").
    void waitForWorker();
};

}  // namespace cf
