// cf_periph.h - the native engine's peripheral models: the interrupt
// controller, the timers, and the SSI/eDMA audio source.
//
// Every number and rule here comes from the upstream's own models, which
// are the contract this engine is being measured against:
//
//   emu/pit.py:105     INTC = ((0xFC048000, 64), (0xFC04C000, 128),
//                              (0xFC050000, 192))
//   emu/pit.py:203-219 interrupt_level: the ICR byte at +0x40+source, the
//                      mask bits in IMRH/IMRL at +0x08/+0x0C
//   emu/pit.py:249-350 Pits: four PITs, vectors 205..208, the period from
//                      the firmware's own PCSR/PMR at a 132 MHz bus clock
//   emu/dtim.py:70-74  Dtims: four DMA timers, vectors 96..99
//   emu/dtim.py:263-275 the DTIM period from DTMR/DTXMR/DTRR
//   emu/harness.py:583-663 raise_vector: the exception frame, the SR, the PC
//   emu/ssi.py:88-95   the Digitone mk1's SSI profile (channels 52/54, the
//                      registers at 0xFC0C8000/0xFC0C8008)
//   emu/audioout.py:37-55 frames_from_ssi: 32-bit BE words -> 16-bit LE stereo
//
// The engine does NOT copy the upstream's code: these are the register
// layouts and the arithmetic, written from the upstream's description.
#pragma once

#include <cstdint>
#include <cstdio>
#include <atomic>
#include <functional>
#include <vector>

#include "cf_engine.h"
#include "cf_state.h"
#include "cf_diag.h"

namespace cf {

// The interrupt controller: the level of a vector, read from the INTC's own
// registers. The level is a property of the hardware's state, so it is read
// from the guest's memory, never assumed.
//
// The three controllers, each owning 64 vectors:
//   INTC0  0xFC048000  vectors 64..127
//   INTC1  0xFC04C000  vectors 128..191
//   INTC2  0xFC050000  vectors 192..255
//
// Per source: the ICR byte at +0x40+source (the level in its low three
// bits, 0 = the source is disabled), and the mask bit in IMRH/IMRL at
// +0x08/+0x0C.
class InterruptController {
public:
    // The level of a vector, or -1 when it is disabled or masked.
    int level(Core& core, uint16_t vector) const;

    // The same, ignoring the mask registers. The upstream's forced
    // interrupts "bypass the mask registers (as in emu/ssi.py)".
    int levelUnmasked(Core& core, uint16_t vector) const;

    static constexpr uint16_t kIntc0 = 64;    // the first vector of INTC0
    static constexpr uint16_t kIntc1 = 128;
    static constexpr uint16_t kIntc2 = 192;
};

// The four programmable interval timers and the four DMA timers.
//
// The periods come from the firmware's OWN registers, so a timer the
// firmware switched off costs two memory reads a step and fires nothing.
//
// PIT:   PCSR at +0 (EN = bit 0, PIE = bit 3, the prescaler in bits 8..11),
//        PMR at +2. The period is prescaler * (PMR + 1) bus cycles.
// DTIM:  DTMR at +0 (RST = bit 0, FRR = bit 3, ORRI = bit 4, the clock in
//        bits 1..2, the prescaler in bits 8..15), DTXMR at +2, DTER at +3,
//        DTRR at +4. The period is (DTRR + 1) * prescaler * clock-divisor.
class SsiDma;

class Timers {
public:
    // THE TIMER SERVICE's counters (the instrument for the "the ticks
    // never become due" question) **LIVE **IN **THE **EngineState** - **ONE
    // PER **cf::Machine** (THE **MULTI-INSTANCE's SAFETY**).
public:
    Timers(Core& main, uint64_t ips, EngineState* state);

    // THE **CLOCK's RATE **IS **SETTABLE** (THE **MACHINE's CTORs **RUN
    // **BEFORE **THE **OPTIONS **ARE **KNOWN**): **THE **TIMER's **DEADLINE's
    // **DENSITY **SCALES **WITH **IT** (emu/pit.py:343's **FORM**).
    // THE **CLOCK's RATE **IS **SETTABLE** (THE **SSI's PERIOD **IS
    // **Fraction(ips, request_hz)** - **emu/ssi.py:191** - **SO **THE **ips
    // **SCALES **THE **AUDIO's **PERIOD **TOO**). **THE **PERIOD **MUST **BE
    // **RECOMPUTED** - **THE **FIRST's VERSION **ONLY **CHANGED **THE
    // **MEMBER**, **=>** **THE **PERIOD **STAYED **AT **64 **MHz's **WHILE
    // **THE **BUDGET **HALVED** - **=>** **HALF **THE **AUDIO** (50,400
    // **FRAMES **INSTEAD **OF **100,800**).
    void setIps(uint64_t ips);
    uint64_t ips() const { return ips_; }

    // THE RENDER WINDOW (the upstream's render_holds, emu/pit.py:146-161).
    //
    // "-> True if a tick at `level` waiting now can be left to the audio
    // render's end instead of re-checked every PENDING_STEP.
    //
    // True only while emu/ssi.py has a render window open whose level is at
    // least `level`: the render holds the IPL there until its rte, and the
    // SSI's hook on that rte ends the step, so the tick is offered at the
    // first boundary after the mask drops -- sooner than a poll would.
    // Saying True also asks the hook to end that step."
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT THIS: the step boundary was
    // set by the TIMERS (the PIT ticks far more often than the SSI's
    // half-buffer), so the boundary landed inside the render and the
    // transmit interrupt was raised there - at the render's IPL 5, not at
    // the main context's IPL 0 - and the forced vector's gate refused it
    // (the saved IPL 5 against the force's level 5). The native measured
    // 2498 of its 2500 transmit raises at IPL 5; the upstream raises
    // every one of them at IPL 0.
    void setRenderWindow(SsiDma* ssi) { ssi_ = ssi; }

    // The instructions until the next tick is due (the earliest of the
    // armed channels), or 0 when nothing is armed.
    uint64_t deadline(uint64_t done) const;

    // The instructions to run before the next service: the deadline, or the
    // remaining budget when nothing is armed.
    uint64_t step(uint64_t done, uint64_t remaining) const;

    // The upstream's render_holds (emu/pit.py:146-161): True while a
    // render window is open whose level is at least `level`. Saying True
    // also asks the hook to end the step (emu/ssi.py:623-627).
    bool renderHolds(uint64_t done, int level);
    // True when a tick is waiting.
    bool anyPending() const;

    // Take the ticks that are due. The vector is raised only if the CPU's
    // interrupt mask allows its level; a refused tick waits, as PIF does on
    // the hardware.
    void service(Core& core, uint64_t done);

    // The ticks delivered, per channel, for the report.
    uint64_t firedPits(int channel) const { return pit_fired_[channel]; }
    uint64_t firedDtims(int channel) const { return dtim_fired_[channel]; }
    uint64_t missedPits(int channel) const { return pit_missed_[channel]; }
    // THE PERIOD AND THE NEXT DEADLINE (the instrument for the "the
    // ticks never become due" question): the period in instructions and
    // the deadline's absolute value, per channel.
    double pitPeriodOf(int channel) const { return pitPeriod(core_, channel); }
    double pitNextOf(int channel) const { return pit_next_[channel]; }

    // THE RESTORED COUNTDOWNS (THE IMAGE's TIMERS' SECTION): THE
    // SNAPSHOT'S DEADLINES CONTINUE WHERE THEY LEFT OFF. A NEGATIVE VALUE
    // MEANS "NO DEADLINE" (THE CHANNEL GETS ONE WHEN IT IS NEXT LOOKED AT).
    void restoreDeadlines(const double* pit_next, const double* dtim_next);
    bool pitArmedOf(int channel) const { return pit_armed_[channel]; }
    bool pitPendingOf(int channel) const { return pit_pending_[channel]; }
    double dtimPeriodOf(int channel) const { return dtimPeriod(core_, channel); }
    double dtimNextOf(int channel) const { return dtim_next_[channel]; }
    bool dtimArmedOf(int channel) const { return dtim_armed_[channel]; }
    uint64_t missedDtims(int channel) const { return dtim_missed_[channel]; }

    // The PIT channels the session delivers: 3 (the display frame timer),
    // 2 (the RTOS timer wheel) and 0 (the time slice). The DTIM channels:
    // 3 (the main application loop's tick).
    //
    // These are the upstream's own lists (emu/session.py:151: Pits(m,
    // hold=False) with its default channels (3, 2, 0), and Dtims(m,
    // channels=(3,), hold=False)).
    // M12a: the run-time state (cf_save.h).
    template <class A> void stateIo(A& a) {
        a(pit_next_); a(dtim_next_); a(pit_armed_); a(dtim_armed_);
        a(pit_pending_); a(dtim_pending_); a(pit_fired_); a(dtim_fired_);
        a(pit_missed_); a(dtim_missed_);
    }
    static const int* pitOrder();
    static const int* dtimOrder();
    static constexpr int kPitChannels = 3;
    static constexpr int kDtimChannels = 1;

private:
    // The upstream's TWO objects: the PIT's offer and the DTIM's offer,
    // each with ITS OWN pending's rule (emu/pit.py:404-407 and
    // emu/dtim.py:335-338), and the minimum of the two (emu/dtim.py:441).
    uint64_t pitOffer(uint64_t done) const;
    uint64_t dtimOffer(uint64_t done) const;
    // The upstream's constants: IDLE_STEP (emu/pit.py:110) and
    // PENDING_STEP (emu/pit.py:118).
    static constexpr uint64_t kIdleStep = 1000000;
    static constexpr uint64_t kPendingStep = 2048;

    // The period of a PIT channel in instructions, or 0 when it is off.
    double pitPeriod(Core& core, int channel) const;
    // The period of a DTIM channel in instructions, or 0 when it cannot fire.
    double dtimPeriod(Core& core, int channel) const;

    Core& core_;
    // THE ENGINE's STATE (THE **CLOCK **AND **THE **COUNTERS**).
    EngineState* state_ = nullptr;

    uint64_t ips_;
    SsiDma* ssi_ = nullptr;
    // The vectors: the PIT's 205..208 and the DTIM's 96..99 (the
    // upstream's VECTORS, emu/pit.py:129 and emu/dtim.py).
    static const uint16_t pit_vectors_[4];
    static const uint16_t dtim_vectors_[4];
    mutable double pit_next_[4] = {0, 0, 0, 0};
    mutable double dtim_next_[4] = {0, 0, 0, 0};
    mutable bool pit_armed_[4] = {false, false, false, false};
    mutable bool dtim_armed_[4] = {false, false, false, false};
    bool pit_pending_[4] = {false, false, false, false};
    bool dtim_pending_[4] = {false, false, false, false};
    uint64_t pit_fired_[4] = {0, 0, 0, 0};
    uint64_t dtim_fired_[4] = {0, 0, 0, 0};
    uint64_t pit_missed_[4] = {0, 0, 0, 0};
    uint64_t dtim_missed_[4] = {0, 0, 0, 0};
};

// The SSI0 audio source: the Digitone mk1's profile.
//
// The upstream's model (emu/ssi.py) is an EVENT SOURCE, not a register
// model: the guest programs the eDMA descriptors and writes SERQ to enable
// the request, and from then on the source moves the data itself, at the
// request cadence, and hands the transmit bytes to a sink.
//
// That is why the firmware never touches the SSI's registers: the measured
// guest's peripheral traffic over 2 s of audio is the eDMA's TCD array
// (110653 accesses), the three interrupt controllers, the eDMA's control
// registers and the GPIO - and NOT one SSI register access.
//
// The profile (emu/ssi.py:88-95, the MK1 one):
//   receive  channel 52, the register 0xFC0C8008, vector 172
//   transmit channel 54, the register 0xFC0C8000, vector 174
//   the descriptors the firmware programs: 8 bytes per minor loop (one
//   stereo pair of 32-bit words), 64 minor loops per major loop
// THE IDLE's SPIN's STAND-IN (THE UPSTREAM'S `do_halt`).
//
// WHY IT EXISTS (THE UPSTREAM'S OWN WORDS, emu/idletick.py:1-14):
// "The stock firmware's lowest-priority task (the init task, RTOS priority
// 1 on the mk1 builds) ends in a `bra.b $self` and waits there for the
// scheduler's timer tick to preempt it. The emulator leans on that spin
// twice: the cold boot has no timer, so every 20000 passes through a spin
// raise vector 32 (the RTOS's reschedule trap) in its place (dspboot.run,
// longrun.build's idle_yield)".
//
// THE RULE (emu/longrun.py:476-494) - **EXACTLY**:
//     before = spins['n'] // idle_yield
//     spins['n'] += 1
//     if tx is not None: tx.deliver()
//     if spins['n'] // idle_yield != before:
//         ev['stand_ins']['idle_yield'] += 1
//         m.raise_vector(32)
//
// THE SPINS (emu/dspboot.py:72-74): EVERY occurrence of the opcode
// 60 FE (`bra.b $self`) IN **THE MAIN OS's IMAGE** - **AND THE SPAN IS THE
// MAIN OS's IMAGE's SPAN**, **NOT "DDR OUTSIDE IT"**: the `IdleTick`
// CLASS's `in_loop()` (the "outside the image" test) is for PATCHED
// firmware that runs its own loop in DDR the image does not cover; **THE
// STOCK FIRMWARE's SPIN IS HANDLED BY THIS HOOK**. (MEASURED: THE SPAN
// IS 0x40000400..0x4029C4B0 **AND 0x4008D3EC IS INSIDE IT** - **SO A
// "OUTSIDE THE SPAN" CONDITION WOULD NEVER FIRE THERE.**)
//
// MEASURED (the oracle, ORACLE_SPIN): **16 SPINS**, AND THE LIVE
// `spins['n']` MATCHES THE HOOK's HIT's COUNT EXACTLY (1000/1000 ...
// 19000/19000), AND **THE VECTOR 32 IS RAISED AT PASS 20,000** - **WHICH
// IS EXACTLY WHERE THE UPSTREAM'S GUEST LEFT THE SPIN (0x4008D3EC) AND
// RAN THE RTOS's SCHEDULER (0x40000410) FOR THE FOURTH TIME** - **THE
// NATIVE's GUEST SPUN THERE FOREVER.**
//
// **NO STEP's CAP COMES WITH IT: **THE UPSTREAM'S `IdleTick` (THE
// async_source WITH THE "OUTSIDE THE IMAGE" TEST) CONTRIBUTES **NOTHING**
// FOR A STOCK RUN - `in_loop()` IS FALSE AT THE SPIN - **SO ONLY THE HOOK
// IS NEEDED.**
constexpr uint64_t kIdleYield = 20000;
constexpr uint64_t kMainOsLoad = 0x40000400;
constexpr uint64_t kMainOsSize = 2736304;   // THE Digitone 1.44's MAIN OS

class IdleSpin {
public:
    explicit IdleSpin(Core& core) : core_(core) {}

    // Scan the MAIN OS's image (IN THE LIVE MEMORY) for the `bra.b $self`
    // and hook every one of them.
    bool install();

    // The eDMA's TX's delivery, called on every pass (the upstream's
    // `tx.deliver()` inside do_halt). The callback returns true when the
    // completion's vector was handed over.
    void setTxDeliver(std::function<bool()> fn) { tx_deliver_ = fn; }

    uint64_t passes() const { return passes_; }
    uint64_t yields() const { return yields_; }
    uint64_t spinCount() const { return spins_.size(); }
    const std::vector<uint64_t>& spins() const { return spins_; }

    // THE **FAST's IDLE (THE **UPSTREAM's `fast_idle`** - **THE **M5's
    // **SECOND's LEVER**): **THE **UPSTREAM **ENDS **THE **STEP **THE
    // **MOMENT **THE **CPU **REACHES **THE **SPIN** - **THE **REST **OF
    // **THE **STEP **WOULD **BE **SPENT **SPINNING **THERE** - **AND **THE
    // **CLOCK **JUMPS **STRAIGHT **TO **THE **NEXT's DEADLINE**.
    //
    // **THE **COUNTED's GATE **MUST **NOT **USE **THIS** (THE **GATE **IS
    // **THE **BIT-EXACT's PATH**).
    void setFastIdle(bool on) { fast_idle_ = on; }
    bool fastIdle() const { return fast_idle_; }
    template <class A> void stateIo(A& a) {
        a(passes_); a(yields_); a(fast_stops_);
    }
    uint64_t fastStops() const { return fast_stops_; }

private:
    static void spin_hook(uc_engine*, uint64_t, uint32_t, void*);
    Core& core_;
    std::vector<uint64_t> spins_;
    uint64_t passes_ = 0;
    uint64_t yields_ = 0;
    bool fast_idle_ = false;
    uint64_t fast_stops_ = 0;
    std::function<bool()> tx_deliver_;
};

class SsiDma {
public:
    // THE **DESTRUCTOR: **THE **DUMP's **FILE **MUST **BE **CLOSED **HERE**
    // - **THE **SsiDma **HAD **NO **DESTRUCTOR**, **=>** **THE **FILE's
    // **STDIO's BUFFER **KEPT **THE **STREAM's **TAIL** **AND **THE **CRC's
    // **GATE's **INSTRUMENT **MEASURED **802,816's BYTES **INSTEAD **OF
    // **806,400** (**AND **THE **AMOUNT **DEPENDED **ON **THE **RUN's
    // **TIMING** - **THE **SEQUENTIAL **FLUSHED **IT, **THE **THREADED
    // **DID **NOT**).
    // THE **DESTRUCTOR: **THE **DUMP's **FILE **AND **THE **RX's RING
    // **MUST **BE **RELEASED** - **THE **RING **IS **THE **AUDIO's THREAD's
    // **MEMORY** (128 **KiB**) **AND **IT **IS **ALLOCATED **ONCE**.
    ~SsiDma() { closeTxDump(); delete[] rx_ring_; rx_ring_ = nullptr; }
    // THE **DUMP's **CLOSE (THE **CRC's GATE's **INSTRUMENT**): **THE
    // **FILE's **BUFFER **KEPT **THE **TAIL **OF **THE **STREAM** - **=>**
    // **THE **CRC's **MEASUREMENT **SHORT **BY **3,584's BYTES** (THE
    // **SEQUENTIAL's **DUMP: **806,400's BYTES, **THE **THREADED's:
    // **802,816** - **WHILE **THE **WAVs **WERE **BYTE-IDENTICAL**!).
    // **THE **FILE **MUST **BE **CLOSED **BEFORE **THE **CRC **IS
    // **READ**.
    void closeTxDump() {
        if (tx_dump_) {
            const long pos = ftell(tx_dump_);
            if (state_ && state_->diagnostic_mode)
                fprintf(stderr, "[dump] the CLOSE: the opens %llu the written %llu the ftell %ld\n",
                        (unsigned long long)tx_dump_opens_,
                        (unsigned long long)tx_dump_written_, pos);
            fclose(tx_dump_); tx_dump_ = nullptr;
        }
    }
    uint64_t txDumpWritten() const { return tx_dump_written_; }
    uint64_t txDumpOpens() const { return tx_dump_opens_; }
    // THE DIAGNOSTIC's MODE: **THE **SSI's **ALWAYS-ON's TRACE's PRINTS**
    // (THE **COUNTERS, **THE **GAPS, **THE **BATCHES**) **ARE **THE
    // **INSTRUMENT's BUSINESS, **NOT **THE **ENGINE's.**
    void setDiagnosticMode(bool on) {
        diagnostic_ = on;
    }
    bool diagnosticMode() const {
        return diagnostic_;
    }
    SsiDma(Core& main, uint64_t request_hz, uint64_t ips,
           EngineState* state);

    // THE **CLOCK's RATE **IS **SETTABLE** (THE **SSI's PERIOD **IS
    // **Fraction(ips, request_hz)** - **emu/ssi.py:191** - **SO **THE **ips
    // **SCALES **THE **AUDIO's **PERIOD **TOO**).
    // THE **CLOCK's RATE **IS **SETTABLE** (THE **SSI's PERIOD **IS
    // **Fraction(ips, request_hz)** - **emu/ssi.py:191** - **SO **THE **ips
    // **SCALES **THE **AUDIO's **PERIOD **TOO**). **THE **PERIOD **MUST **BE
    // **RECOMPUTED** - **THE **FIRST's VERSION **ONLY **CHANGED **THE
    // **MEMBER**, **=>** **THE **PERIOD **STAYED **AT **64 **MHz's **WHILE
    // **THE **BUDGET **HALVED** - **=>** **HALF **THE **AUDIO** (50,400
    // **FRAMES **INSTEAD **OF **100,800**).
    void setIps(uint64_t ips);
    uint64_t ips() const { return ips_; }

    // THE **RECEIVE's **INPUT (THE **VST3's **AUDIO **IN, **PHASE M4**):
    //
    // **THE **UPSTREAM **HAS **NO **AUDIO's INPUT **AT **ALL** -
    // **MEASURED: **emu/ssi.py:351 **RUNS **THE **RX's CHANNEL **FROM **THE
    // **GUEST's OWN **MEMORY** (`_run_minors(self.p.rx_chan, False, n)`)
    // **AND **THERE **IS **NO **`audioin` **MODULE **IN **`emu/`**. **=>**
    // **THE **RX **IS **A **NATIVE-only **MODEL** **AND **IT **MUST **BE
    // **BUILT **FROM **THE **HARDWARE's **FORMAT**.
    //
    // **THE **FORMAT (THE **NATIVE's TX's PATH, **WHICH **IS **BIT-EXACT
    // **AGAINST **THE **ORACLE**): **THE **DMA **MOVES **32-bit
    // **BIG-ENDIAN **WORDS**; **EACH **WORD **IS **A **24-bit **SAMPLE**
    // **RIGHT-**JUSTIFIED**; **THE **WORDs **ALTERNATE **L/R**. **THE
    // **WORD **AS **THE **GUEST **SEES **IT **IS **THE **SAMPLE **SHIFTED
    // **LEFT **BY **8** (THE **24-bit **SAMPLE **IN **THE **TOP's 24 **BITS
    // **OF **THE **32**).
    //
    // **THE **RING **CARRIES **THE **RAW's WORDS** (THE **BYTES **THE
    // **DMA **MOVES**) - **THE **CONVERSION **FROM **THE **DAW's **FLOAT32
    // **TO **THE **24-bit's WORDS **IS **THE **CALLER's **JOB** (THE
    // **VST3's WRAPPER **DOES **IT, **AT **THE **HOST's RATE**).
    //
    // **THE **RING **IS **LOCK-FREE** (THE **AUDIO's THREAD **WRITES **IT,
    // **THE **WORKER **READS **IT** - **THE **SAME's CONTRACT **AS **THE
    // **TX's RING**).
    void pushRxWords(const uint32_t* words, size_t count);
    // THE **RX's **DRAIN (THE **WORKER's THREAD): **THE **WORDS **ARE
    // **WRITTEN **INTO **THE **GUEST's MEMORY** **BY **THE **WORKER** - **SO
    // **THE **RING **IS **READ **ON **THE **WORKER's THREAD** (THE **GUEST's
    // **MEMORY **IS **NOT **THREAD-SAFE**).
    size_t rxWordsAvailable() const;
    bool rxPopWord(uint32_t* out);
    // THE **RX's **COUNTERS (THE **INSTRUMENT**).
    uint64_t rxWordsIn() const { return rx_words_in_; }
    uint64_t rxWordsOut() const { return rx_words_out_; }
    uint64_t rxOverruns() const { return rx_overruns_; }

    // Install the SERQ hook: the guest writes the channel number there to
    // enable the request.
    bool install();

    // Claim the descriptors the firmware has ALREADY programmed.
    //
    // The upstream's arm_legacy (emu/ssi.py:201-226): "Refusing to start
    // on an unexpected shape is the point -- it is what stops this model
    // from silently driving something that is not the audio path."
    //
    // This is needed because the snapshot was taken with the channels
    // already enabled: the SERQ write that enabled them happened BEFORE
    // the snapshot, so the hook - which only sees writes from now on -
    // would never see it and the audio would never start.
    //
    // The shape checked is the upstream's own (emu/ssi.py:88-95, the MK1
    // profile):
    //   channel 52 (receive):  the register 0xFC0C8008, ATTR 0x0202,
    //                          DOFF 0, NBYTES 8, SOFF 4, CSR 0x06
    //   channel 54 (transmit): the register 0xFC0C8000, ATTR 0x0202,
    //                          SOFF 4, NBYTES 8, DOFF 0, CSR 0x06
    // -> true when the descriptors have the expected shape and the
    //    channels are armed.
    bool armLegacy(Core& core);
    // The shape the last armLegacy() found, for the report.
    const std::string& armReport() const { return arm_report_; }

    // The instructions until the next request is due.
    uint64_t deadline(uint64_t done);
    uint64_t step(uint64_t done, uint64_t remaining);
    // The requests until the transmit channel's next half/major boundary
    // (the upstream's _frames_to_event, emu/ssi.py:284-296). The upstream
    // runs them IN BULK, and the step's deadline is measured from the LAST
    // of them (emu/ssi.py:300-303: "self._dl = self.next + self.period *
    // (self._due - 1)"). That is why an upstream step spans a whole
    // half-buffer: the render (about 26k instructions) fits inside it, and
    // the next service boundary never lands inside the render.
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT THE BATCH: the step was ONE
    // frame-period long (1333 instructions), so the boundary landed inside
    // the render and the transmit interrupt was raised there - at IPL 5,
    // not at the main context's IPL 0 - and the forced vector's gate (the
    // upstream's: the SAVED sr in the frame the pending rte is about to
    // pop) then refused it: the saved IPL 5 against the force's level 5.
    // 611 of the 3117 renders were lost that way.
    uint32_t framesToEvent() const;

    // Move the data that is due and deliver the completion interrupt.
    void service(Core& core, uint64_t done);

    // The captured transmit bytes, as 16-bit little-endian stereo.
    //
    // A vector, not a deque: the WAV is written with one fwrite, and a
    // deque's elements are NOT contiguous - an earlier version wrote
    // 1013 frames of 96001 and the file was garbage.
    const std::vector<uint8_t>& pcm() const { return pcm_; }
    // THE CAPTURE's QUALITY: the captures, the non-zero bytes and the
    // bytes (the instrument for the "the DMA read a zero buffer"
    // question).
    uint64_t txCaptures() const { return tx_captures_; }
    uint64_t txNonZero() const { return tx_nz_; }
    uint64_t txBytes() const { return tx_bytes_; }
    uint64_t requests() const { return requests_; }
    // THE SSI's CADENCE COUNTERS (THE INSTRUMENT): THE CLAMP's FIRINGS (THE
    // DEADLINE'S RESET DROPS A FRAME), THE FRAMES DROPPED, THE SERVICE
    // DELTAS THAT ARE NOT 1333/1334, AND THE CAPTURES INSIDE THE FIRST
    // 3,200,000 INSTRUCTIONS (50 ms - 2,400 FRAMES EXPECTED).
    uint64_t services() const { return services_; }
    uint64_t clampHits() const { return clamp_hits_; }
    double droppedFrames() const { return dropped_; }
    uint64_t badDeltas() const { return delta_bad_; }
    uint64_t captures() const { return captures_; }
    uint64_t capturesEarly() const { return captures_early_; }
    uint64_t lastDone() const { return last_done_; }
    uint64_t majorLoops() const { return major_loops_; }
    uint64_t vectorsDelivered() const { return vectors_; }
    void clearPcm() { pcm_.clear(); }

    // The SERQ hook enables the channels. It is a free function, so the
    // two flags it sets are public.
    bool enabled_tx_ = false;
    bool enabled_rx_ = false;

    // THE RENDER WINDOW (the upstream's own mechanism, emu/ssi.py:598-627
    // and emu/pit.py:146-161).
    //
    // The upstream's rule: "the render window. Vector 191 is the audio
    // render: it runs for most of each pass at its own level, and every
    // interrupt that falls due meanwhile at that level or below waits for
    // it". The render holds the IPL until its rte, and the SSI's hook on
    // that rte ENDS THE STEP, so the waiting sources are offered at the
    // first boundary after the mask drops - never inside the render.
    //
    // MEASURED IN THE NATIVE ENGINE, WITHOUT THIS: the step boundary
    // landed inside the render, so the transmit interrupt was raised
    // there - at IPL 5, not at the main context's IPL 0 - and the forced
    // vector's gate (the upstream's: the SAVED sr in the frame the
    // pending rte is about to pop) then refused it: the saved IPL 5
    // against the force's level 5. The result was 1748 vector 191s
    // against 3117 transmit interrupts, while the upstream delivers one
    // per interrupt (390 of 390).
    //
    // The window is opened when the render is taken and closed at the
    // render's rte, which is the moment the mask drops.
    // The window is opened here. The upstream opens it ONLY in the fast
    // mode (emu/ssi.py:607-616: "if getattr(m, '_fast_stepper_obj', None)
    // is None: return"), and the counted mode - the golden's mode - never
    // creates that object (emu/longrun.py:953-958, 1060-1062). **SO THE
    // WINDOW IS NEVER OPENED IN THE COUNTED MODE** - and that is what
    // makes the upstream's pending cap always on (emu/pit.py:157).
    static constexpr bool kHasFastStepper = false;
    void openRenderWindow(int level, uint64_t now);
    void closeRenderWindow();
    bool renderWindowOpen() const { return render_level_ > 0; }
    int renderWindowLevel() const { return render_level_; }
    uint64_t renderWindowSince() const { return render_since_; }
    // The step ends at the render's rte: the upstream's `stepper.left = 0`
    // (emu/ssi.py:627).
    // The upstream's render_holds sets the WAITING flag; the render's
    // return then ends the step (emu/ssi.py:618-627).
    void requestStepEnd() { render_waiting_ = true; }
    bool stepEndRequested() const { return step_end_; }
    // The window's counters: how many times it was opened and closed.
    uint64_t windowOpens() const { return window_opens_; }
    uint64_t windowCloses() const { return window_closes_; }
    void clearStepEnd() { step_end_ = false; }
    // THE GUEST's CLEAR of THE CHANNEL's INTERRUPT (the upstream's
    // _on_cint, emu/ssi.py:562-564):
    //   if size == 1 and (value & 0x40 or (value & 0x3F) == tx_chan):
    //       self.int50_asserted = False
    //       self.int50_delivered = False
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT THIS: the assert was
    // cleared at the DELIVERY instead, so a pending assert that the
    // guest's own CINT's write should have DROPPED was still
    // delivered - an extra transmit interrupt, and so an extra render.
    void onCint(int size, int64_t value) {
        if (size != 1) return;
        if (!(value & 0x40) && ((value & 0x3F) != 54)) return;
        int_asserted_ = false;
        int_delivered_ = false;
        cints_++;
    }
    // The number of the guest's CINT's writes that cleared the flags.
    uint64_t cints() const { return cints_; }

    // THE FORCED VECTOR's FLAGS - A **LIVE** VIEW, NOT A SNAPSHOT.
    //
    // The upstream keeps BOTH interrupt families in ONE object (the SSI -
    // emu/ssi.py), so its step rule (emu/ssi.py:329-337) reads the
    // forced vector's flags LIVE, at the step's computation:
    //   "if self.batch and ((self.int50_asserted and not self.int50_delivered)
    //    or (self.force_asserted and not self.force_delivered))"
    // The native splits them: the half interrupt's flags are here, the
    // forced vector's are in the DspLink. So the DspLink hands this
    // object POINTERS to its own flags and the step reads them WHERE
    // THEY ARE.
    //
    // MEASURED (Phase 11bt): a SNAPSHOT published at the rte hook (the
    // old setForceState) was ONE TRANSITION STALE - the publish ran
    // BEFORE the delivery set force_delivered (the upstream's
    // _on_force_rte sets it AFTER), so the pair was 1/0 at ALL 9,268
    // steps and the retry's cap was ALWAYS ON. THE ORACLE's PAIR IS
    // 0/0 AT EVERY BIG STEP (42,667 - 171 CASES) - THE FORCE IS NOT
    // ASSERTED THERE.
    // M12a: the run-time state (cf_save.h). Not the PCM (the output
    // already handed out) and not the receive ring (the live input).
    template <class A> void stateIo(A& a) {
        a(enabled_tx_); a(enabled_rx_); a(armed_);
        a(per_num_); a(per_den_); a(next_num_);
        a(requests_); a(services_); a(clamp_hits_); a(dropped_);
        a(delta_bad_); a(captures_); a(captures_early_); a(last_done_);
        a(tx_bytes_); a(tx_crc32_); a(major_loops_); a(vectors_);
        a(int_asserted_); a(int_delivered_); a(cints_); a(due_);
        a(render_level_); a(window_opens_); a(window_closes_);
        a(render_since_); a(render_waiting_); a(step_end_);
        a(tx_captures_); a(tx_nz_);
    }
    void setForceFlags(const bool* asserted, const bool* delivered) {
        force_asserted_p_ = asserted;
        force_delivered_p_ = delivered;
    }

private:
    // THE DIAGNOSTIC's MODE (THE ALWAYS-ON's TRACE's PRINTS).
    bool diagnostic_ = false;
    // THE TRANSMIT's BATCH - THE UPSTREAM's BULK's PATH (emu/ssi.py:
    // 360-423). ONE CAPTURE OF nbytes*n BYTES, ONE DESCRIPTOR's WRITE,
    // AND THE HALF's CROSSING's TEST WITH n.
    void runBatch(Core& core, uint32_t n);
    // One minor loop of the transmit channel: the bytes leave the buffer.
    // **THE UPSTREAM's FALLBACK's PATH** (emu/ssi.py:385-387) - USED ONLY
    // WHEN THE SHAPE DOES NOT MEET THE UPSTREAM'S "simple" TEST.
    void runMinor(Core& core);
    // The same for the receive channel: nothing arrives, so the
    // destination is left untouched, exactly as the upstream does when no
    // peer supplies the FIFO.
    void runMinorRx(Core& core);

    Core& core_;
    // THE ENGINE's STATE (THE **CLOCK **AND **THE **COUNTERS**).
    EngineState* state_ = nullptr;

    // THE **RECEIVE's **RING (THE **LOCK-FREE's WORDS **FROM **THE **DAW**).
    //
    // **THE **LAYOUT: **A **POWER-OF-TWO's CAPACITY **OF **uint32_t's WORDS**
    // (THE **SSI's RECEIVE's DATA **IS **32-bit's WORDS** - **THE **TCD's
    // **ATTR 0x0202 **SAYS **SO: **THE **src_size **4 **AND **THE
    // **dst_size **4**). **THE **PRODUCER **IS **THE **AUDIO's THREAD**,
    // **THE **CONSUMER **IS **THE **WORKER's THREAD**.
    static constexpr size_t kRxRingWords = 1 << 15;   // 128 KiB = 32768 words
    uint32_t* rx_ring_ = nullptr;
    std::atomic<size_t> rx_write_{0};
    std::atomic<size_t> rx_read_{0};
    std::atomic<uint64_t> rx_words_in_{0};
    std::atomic<uint64_t> rx_words_out_{0};
    std::atomic<uint64_t> rx_overruns_{0};
    uint64_t request_hz_;
    uint64_t ips_;
    bool armed_ = false;
    // THE SSI's CLOCK, **EXACTLY** - AND IT HAS TO BE, BECAUSE THE
    // UPSTREAM'S PERIOD IS A **Fraction**, NOT A FLOAT (emu/ssi.py:191:
    // "p = Fraction(self.ips, self.request_hz)"). FOR THE DIGITONE THAT IS
    // 64,000,000 / 48,000 = **4000/3** - A NUMBER NO IEEE DOUBLE CAN HOLD.
    //
    // **AND THAT IS THE +1's INSTRUCTION's DRIFT.** 32 * 4000/3 =
    // 42,666.67 HITS AN EXACT INTEGER EVERY THIRD BATCH, AND THE NATIVE's
    // double next_ ACCUMULATED THE ERROR: THE VALUE READ 1e-11 ABOVE THE
    // TRUE ONE, SO ceil() ROUNDED UP - **ONE INSTRUCTION LATE, EVERY
    // THIRD RENDER** (THE r35, r38, r41 AND r44 OF THE ALIGNED's TABLE).
    //
    // SO THE CLOCK IS NOW INTEGER-EXACT: next_ IS next_num_/per_den_, AND
    // EVERY ARITHMETIC ON IT IS INTEGER.
    int64_t per_num_ = 0;    // the period's numerator
    int64_t per_den_ = 1;    // the period's denominator
    int64_t next_num_ = 0;   // next_ * per_den_
    // ceil(a/b) for b > 0, EXACTLY, for ANY INTEGER a.
    static int64_t ceilDiv(int64_t a, int64_t b) {
        return (a >= 0) ? (a + b - 1) / b : -((-a) / b);
    }
    uint64_t requests_ = 0;
    uint64_t services_ = 0;
    uint64_t clamp_hits_ = 0;
    double dropped_ = 0;
    uint64_t delta_bad_ = 0;
    uint64_t captures_ = 0;
    uint64_t captures_early_ = 0;
    uint64_t last_done_ = 0;
    uint64_t tx_bytes_ = 0;
    // THE TX STREAM's CRC32 (the upstream's tx_crc32, emu/ssi.py:412):
    // THE BIT-EXACT FINGERPRINT OF THE CAPTURED BYTES. THE UPSTREAM KEEPS
    // IT, SO THE TWO ENGINES' STREAMS CAN BE COMPARED BY ONE NUMBER -
    // AND A PER-BATCH CRC SAYS EXACTLY WHICH BATCH DIVERGED FIRST.
    uint32_t tx_crc32_ = 0;
    // THE RAW TX BYTES (CF_TX_DUMP): THE CAPTURED BYTES AS THEY COME OUT
    // OF THE DMA, NOT CONVERTED TO PCM. THE UPSTREAM'S `self._raw` IS THE
    // SAME THING (emu/session.py:124), SO THE TWO ENGINES' RAW STREAMS
    // CAN BE DIFFED BYTE FOR BYTE - THE PCM's CONVERSION COULD HIDE A
    // DIFFERENCE (OR ADD ONE).
    std::vector<uint8_t> tx_raw_;
    FILE* tx_dump_ = nullptr;
    // THE **DUMP's **WRITE's COUNTER (THE **INSTRUMENT): **WHAT **WE
    // **HANDED **TO **fwrite** - **VS **THE **FILE's **SIZE **VS **THE
    // **CAPTURE's COUNTER. **THE **THREE **MUST **MATCH**.
    uint64_t tx_dump_written_ = 0;
    uint64_t tx_dump_opens_ = 0;
    uint64_t major_loops_ = 0;
    uint64_t vectors_ = 0;
    bool int_asserted_ = false;
    bool int_delivered_ = false;
    // The guest's CINT's writes that cleared the interrupt's flags.
    uint64_t cints_ = 0;
    // THE FORCED VECTOR'S FLAGS (the upstream's force_asserted and
    // force_delivered, emu/ssi.py:567-576 and the step rule at
    // emu/ssi.py:329-337). The upstream keeps both interrupt families in
    // ONE object - the SSI - so its step rule can read both. The native
    // splits them: the half interrupt's flags are here, the forced
    // vector's are in the DspLink. So the DspLink hands this object
    // POINTERS to its own flags and the step reads them LIVE - the
    // upstream's own rule.
    //
    // MEASURED (Phase 11bt): the SNAPSHOT (the old setForceState) was
    // ONE TRANSITION STALE - it was published at the rte hook, BEFORE
    // the delivery set force_delivered - so the pair read 1/0 at ALL
    // 9,268 steps and the retry's cap was ALWAYS ON.
    const bool* force_asserted_p_ = nullptr;
    const bool* force_delivered_p_ = nullptr;
    // The batch: the requests until the transmit channel's next half/major
    // boundary (the upstream's _due, emu/ssi.py:284-296). The upstream
    // runs them in bulk and its step deadline is measured from the LAST
    // one (emu/ssi.py:302), so a step spans a whole half-buffer.
    uint32_t due_ = 0;
    // The render window's state.
    int render_level_ = 0;
    uint64_t window_opens_ = 0;
    uint64_t window_closes_ = 0;
    uint64_t render_since_ = 0;
    bool render_waiting_ = false;
    bool step_end_ = false;
    std::vector<uint8_t> pcm_;
    uint64_t tx_captures_ = 0;
    uint64_t tx_nz_ = 0;
    std::string arm_report_;
};

// ---------------------------------------------------------------------------
// Software-forced interrupts on INTC0: the sequencer's clock (emu/intfrc.py).
//
// INTFRCH (sources 32-63) at 0xFC048010 and INTFRCL (sources 0-31) at
// 0xFC048014: a set bit asserts the source as if its peripheral had. The
// Digitone mk1's sequencer runs on two of them, chained: the render (vector
// 191) counts samples down and at zero forces source 44 (vector 108, the
// sequencer tick, level 5); that handler forces source 57 (vector 121, level
// 2). Without this model PLAY sets the transport and the pattern never
// advances: the render forces one tick and parks its countdown (M8, measured:
// one note, then a fade, no next step).
//
// The upstream's rules, verbatim: a forced source is delivered once per
// assertion, at the first step boundary where the IPL allows its level (the
// mask registers are bypassed); the guest's clear re-arms it; a level-0
// source is retired; highest level first, then the highest source number.
// While one waits, steps are cut to PENDING_STEP unless the render's window
// holds it (render_holds).
// ---------------------------------------------------------------------------
class ForcedIrqs {
public:
    ForcedIrqs(Core& main, Timers* timers) : core_(main), timers_(timers) {}
    // M15: another INTC's force registers, only the sources in `mask`
    // (INTC1 source 6: the USB driver's deferred work, vector 134).
    ForcedIrqs(Core& main, Timers* timers, uint64_t base, uint16_t first_vector, uint64_t mask)
        : core_(main), timers_(timers), base_(base), first_vector_(first_vector), mask_(mask) {}
    bool install();                       // the write hook + the current bits
    uint64_t step(uint64_t done, uint64_t remaining);
    bool service(Core& core, uint64_t done);
    uint64_t fired(int source) const { return (source >= 0 && source < 64) ? fired_[source] : 0; }
    // The hook's body (public for the C callback).
    template <class A> void stateIo(A& a) {
        a(asserted_); a(delivered_); a(fired_);
    }
    void onWrite(uint64_t address, int size, int64_t value);

private:
    uint64_t forcedFrom(const uint8_t regs[8]) const;
    int icrLevel(int source) const;
    Core& core_;
    Timers* timers_;
    uint64_t asserted_ = 0;               // bit s = source s
    uint64_t delivered_ = 0;
    uint64_t fired_[64] = {};
    uint64_t base_ = 0xFC048000;          // INTC0
    uint16_t first_vector_ = 64;
    uint64_t mask_ = ~0ull;               // the sources watched
    uint64_t intfrch() const { return base_ + 0x10; }
    static constexpr uint64_t kPendingStep = 2048;
};

}  // namespace cf
