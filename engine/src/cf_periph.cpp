// cf_periph.cpp - the native engine's peripheral models.
//
// Every rule here is the upstream's own, written from its description:
//
//   emu/pit.py:203-219   interrupt_level: the ICR byte at +0x40+source,
//                        the mask bits in IMRH/IMRL at +0x08/+0x0C
//   emu/pit.py:327-345   Pits.period: prescaler * (PMR + 1) bus cycles at
//                        132 MHz, and the period in instructions
//   emu/pit.py:412-459   Pits.service: the tick waits when the IPL refuses
//   emu/dtim.py:263-275  Dtims._period_from
//   emu/dtim.py:343-393  Dtims.service: DTER's REF bit is set before the
//                        vector is raised (the ISR write-1-clears it)
//   emu/ssi.py:360-423  the minor loop and the major-loop completion
//   emu/ssi.py:444-507  one minor loop
//   emu/ssi.py:509-529  the major loop: SLAST, then DLAST or scatter-gather
//   emu/audioout.py:37-55 frames_from_ssi
//
// The engine does not copy the upstream's code: these are the register
// layouts and the arithmetic, written from the upstream's description.
#include "cf_env.h"
#include "cf_periph.h"

#include <unicorn/unicorn.h>

#include <cmath>
#include <cstring>

// THE CRC32 (the upstream's zlib.crc32, emu/ssi.py:412): THE REFLECTED
// CRC-32 WITH THE POLYNOMIAL 0xEDB88320, THE INITIAL VALUE 0xFFFFFFFF
// AND THE FINAL XOR 0xFFFFFFFF. THE UPSTREAM'S NUMBERS ARE ITS
// zlib.crc32(captured, self.tx_crc32) - SO THIS MUST MATCH IT BIT FOR
// BIT, OR THE TWO ENGINES' FINGERPRINTS WOULD NOT BE COMPARABLE.
//
// THE TABLE IS BUILT ONCE (THE ALGORITHM IS THE STANDARD ONE, NOT THE
// UPSTREAM's CODE).
static uint32_t crc32Update(uint32_t crc, const uint8_t* buf, size_t len) {
    static uint32_t table[256];
    static bool built = false;
    if (!built) {
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++)
                c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            table[i] = c;
        }
        built = true;
    }
    for (size_t i = 0; i < len; i++)
        crc = table[(crc ^ buf[i]) & 0xFF] ^ (crc >> 8);
    return crc;
}

// The main CPU's instruction counter (the harness's global, cf_dsp.cpp
// declares the same symbol).

namespace cf {

// THE SLICE's LENGTH - THE MAIN CPU's INSTRUCTIONS OF THE LAST SLICE
// THAT ENDED AT THIS BOUNDARY. THE UPSTREAM'S spin() (longrun.py:1047)
// RUNS `step` INSTRUCTIONS AND THEN SERVICES THE SOURCES, SO THE
// RENDER's BOUNDARY IS THE END OF A SLICE OF THAT LENGTH. IT IS THE
// STEP's SIZE THAT THE TWO ENGINES' DEADLINE-MIX IS ABOUT - SO IT
// BELONGS IN THE ALIGNED's TABLE.

// THE TRANSMIT INTERRUPT's RAISES (the upstream's ssi.vector170). THE
// UPSTREAM COUNTS THEM AT THE DELIVERY, AND SO DOES THE NATIVE - SO THE
// TWO NUMBERS ARE DIRECTLY COMPARABLE.

// THE STEP's COMPETITION (cf_engine.h).

namespace {

// The eDMA's register block and its descriptor array. The layout is the
// ColdFire one, NOT the Kinetis one (the upstream's note in emu/edma.py:
// "CITER/DOFF and BITER/CSR are swapped relative to it, which is what
// makes CITER land at +0x14").
constexpr uint64_t kEdmaBase = 0xFC044000;
constexpr uint64_t kTcdBase = 0xFC045000;
constexpr uint64_t kSerq = kEdmaBase + 0x18;   // the set-enable-request byte
constexpr uint64_t kCint = kEdmaBase + 0x1C;   // the channel interrupt clear

// The descriptor's fields.
constexpr uint32_t kSaddr = 0x00, kAttr = 0x04, kSoff = 0x06;
constexpr uint32_t kNbytes = 0x08, kSlast = 0x0C;
constexpr uint32_t kDaddr = 0x10, kCiter = 0x14, kDoff = 0x16;
constexpr uint32_t kDlast = 0x18, kBiter = 0x1C, kCsr = 0x1E;

// The CSR's bits.
constexpr uint16_t kCsrStart = 0x0001;
constexpr uint16_t kCsrIntMajor = 0x0002;
constexpr uint16_t kCsrIntHalf = 0x0004;
constexpr uint16_t kCsrActive = 0x0040;
constexpr uint16_t kCsrDone = 0x0080;
constexpr uint16_t kCsrEsg = 0x0010;

// The bus clock the timer periods are computed at (emu/pit.py:76).
constexpr double kBusClock = 132000000.0;

uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}
uint16_t be16(const uint8_t* p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}
void put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}
void put16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v;
}

}  // namespace

// ---------------------------------------------------------------------------
// The interrupt controller
// ---------------------------------------------------------------------------

int InterruptController::level(Core& core, uint16_t vector) const {
    return levelUnmasked(core, vector);
}

int InterruptController::levelUnmasked(Core& core, uint16_t vector) const {
    uint64_t base = 0;
    int src = 0;
    if (vector >= kIntc0 && vector < kIntc0 + 64) {
        base = 0xFC048000; src = vector - kIntc0;
    } else if (vector >= kIntc1 && vector < kIntc1 + 64) {
        base = 0xFC04C000; src = vector - kIntc1;
    } else if (vector >= kIntc2 && vector < kIntc2 + 64) {
        base = 0xFC050000; src = vector - kIntc2;
    } else {
        return -1;
    }
    // The ICR: one byte per source, the level in the low three bits. A
    // level of 0 means the source is disabled and can never interrupt.
    uint8_t icr = 0;
    if (!core.read(base + 0x40 + (uint64_t)src, &icr, 1)) return -1;
    const int lvl = icr & 0x07;
    if (lvl == 0) return -1;

    // The mask registers: IMRH at +0x08, IMRL at +0x0C.
    uint8_t imr[8] = {0};
    if (!core.read(base + 0x08, imr, 8)) return lvl;
    const uint32_t imrh = be32(imr);
    const uint32_t imrl = be32(imr + 4);
    const uint32_t masked = (src < 32) ? ((imrl >> src) & 1)
                                        : ((imrh >> (src - 32)) & 1);
    return masked ? -1 : lvl;
}

// ---------------------------------------------------------------------------
// The timers
// ---------------------------------------------------------------------------

Timers::Timers(Core& main, uint64_t ips, EngineState* state)
    : core_(main), ips_(ips), state_(state) {}

void Timers::restoreDeadlines(const double* pit_next, const double* dtim_next) {
    for (int ch = 0; ch < 4; ch++) {
        const double p = pit_next ? pit_next[ch] : -1.0;
        pit_next_[ch] = p;
        pit_armed_[ch] = (p >= 0.0);
        const double d = dtim_next ? dtim_next[ch] : -1.0;
        dtim_next_[ch] = d;
        dtim_armed_[ch] = (d >= 0.0);
        dtim_pending_[ch] = false;
    }
}

// The PIT channels the session delivers: 3 (the display frame timer), 2
// (the RTOS timer wheel) and 0 (the time slice). The order is the
// tie-break when two of them come due on the same instruction: the first
// one taken raises the IPL to its own level, which refuses any later one
// at the same level (emu/pit.py:259-270).
const int* Timers::pitOrder() {
    static const int order[3] = {3, 2, 0};
    return order;
}

// The DTIM channels: 3 (the main application loop's tick, emu/dtim.py:43-52).
const int* Timers::dtimOrder() {
    static const int order[1] = {3};
    return order;
}


// The PIT's period in instructions, or 0 when the firmware has it switched
// off (emu/pit.py:327-345).
double Timers::pitPeriod(Core& core, int channel) const {
    static const uint64_t bases[4] = {0xFC080000, 0xFC084000,
                                      0xFC088000, 0xFC08C000};
    uint8_t raw[4] = {0};
    if (!core.read(bases[channel], raw, 4)) return 0;
    const uint16_t pcsr = be16(raw);
    const uint16_t pmr = be16(raw + 2);
    const uint16_t en = 0x01, pie = 0x08;
    if (!(pcsr & en) || !(pcsr & pie)) return 0;
    const double prescale = (double)(1u << (((pcsr >> 8) & 0xF) + 1));
    return prescale * (double)(pmr + 1) / kBusClock * (double)ips_;
}

// The DTIM's period in instructions, or 0 when it cannot fire
// (emu/dtim.py:263-275).
double Timers::dtimPeriod(Core& core, int channel) const {
    static const uint64_t bases[4] = {0xFC070000, 0xFC074000,
                                      0xFC078000, 0xFC07C000};
    uint8_t raw[8] = {0};
    if (!core.read(bases[channel], raw, 8)) return 0;
    const uint16_t dtmr = be16(raw);
    const uint8_t dtxmr = raw[2];
    const uint32_t dtrr = be32(raw + 4);
    const uint16_t rst = 0x01, frr = 0x08, orri = 0x10, dmaen = 0x80;
    if (!(dtmr & rst) || !(dtmr & orri) || (dtxmr & dmaen)) return 0;
    const int clk = (dtmr >> 1) & 0x03;
    if (clk == 0 || clk == 3) return 0;      // stopped, or an external pin
    const double div = (clk == 1) ? 1.0 : 16.0;
    const double ticks = (double)(dtrr + 1) *
                         (double)(((dtmr >> 8) & 0xFF) + 1) * div;
    return ticks / kBusClock * (double)ips_;
}

uint64_t Timers::deadline(uint64_t done) const {
    double best = 0;
    bool any = false;
    // The PIT channels the session delivers: 3, 2, 0 (the display frame
    // timer, the RTOS timer wheel, the time slice).
    const int* pit_order = pitOrder();
    for (int i = 0; i < kPitChannels; i++) {
        const int ch = pit_order[i];
        const double p = pitPeriod(core_, ch);
        if (p <= 0) { pit_next_[ch] = 0; pit_armed_[ch] = false; continue; }
        if (!pit_armed_[ch]) {
            pit_next_[ch] = (double)done + p;
            pit_armed_[ch] = true;
        }
        if (!any || pit_next_[ch] < best) { best = pit_next_[ch]; any = true; }
    }
    // The DTIM channels: 3 (the main application loop's tick).
    const int* dtim_order = dtimOrder();
    for (int i = 0; i < kDtimChannels; i++) {
        const int ch = dtim_order[i];
        const double p = dtimPeriod(core_, ch);
        if (p <= 0) { dtim_next_[ch] = 0; dtim_armed_[ch] = false; continue; }
        if (!dtim_armed_[ch]) {
            dtim_next_[ch] = (double)done + p;
            dtim_armed_[ch] = true;
        }
        if (!any || dtim_next_[ch] < best) { best = dtim_next_[ch]; any = true; }
    }
    if (!any) return 0;
    if (best <= (double)done) return 1;
    return (uint64_t)std::ceil(best - (double)done);
}

// The upstream's render_holds (emu/pit.py:146-161).
//
// "True only while emu/ssi.py has a render window open whose level is at
// least `level`: the render holds the IPL there until its rte, and the
// SSI's hook on that rte ends the step, so the tick is offered at the
// first boundary after the mask drops -- sooner than a poll would.
// Saying True also asks the hook to end that step."
//
// The upstream's window is closed by the SSI's hook on the render's rte
// (emu/ssi.py:618-627), so the window's lifetime is the render's.
//
// MEASURED IN THE NATIVE ENGINE WITHOUT THIS: the boundary landed inside
// the render, and the transmit interrupt was raised there - at the
// render's IPL 5, not at the main context's IPL 0 - and the forced
// vector's gate refused it. 2498 of the native's 2500 transmit raises
// were at IPL 5; the upstream raises every one at IPL 0.
bool Timers::renderHolds(uint64_t done, int level) {
    if (!ssi_ || !ssi_->renderWindowOpen() || level < 0) return false;
    if (level > ssi_->renderWindowLevel()) return false;
    // The upstream's RENDER_MAX (emu/pit.py:141-143): a render window
    // older than 200000 instructions is not trusted to end the step
    // itself (a snapshot resumed mid-render, say): polling resumes.
    if (done - ssi_->renderWindowSince() > 200000) return false;
    // The upstream asks the hook to end the step (emu/ssi.py:624-627).
    ssi_->requestStepEnd();
    return true;
}

bool Timers::anyPending() const {
    for (int i = 0; i < kPitChannels; i++) {
        if (pit_pending_[pitOrder()[i]]) return true;
    }
    for (int i = 0; i < kDtimChannels; i++) {
        if (dtim_pending_[dtimOrder()[i]]) return true;
    }
    return false;
}

// The upstream's VECTORS (emu/pit.py:129: "VECTORS = (205, 206, 207,
// 208)"; the DTIM's are emu/dtim.py's).
const uint16_t Timers::pit_vectors_[4] = {205, 206, 207, 208};
const uint16_t Timers::dtim_vectors_[4] = {96, 97, 98, 99};

uint64_t Timers::pitOffer(uint64_t done) const {
    // The upstream's Pits.deadline() (emu/pit.py:355-374), over ITS OWN
    // channels only - the PIT's, not the DTIM's.
    double best = 0;
    bool any = false;
    const int* order = pitOrder();
    for (int i = 0; i < kPitChannels; i++) {
        const int ch = order[i];
        const double p = pitPeriod(core_, ch);
        if (p <= 0) { pit_next_[ch] = 0; pit_armed_[ch] = false; continue; }
        if (!pit_armed_[ch]) {
            pit_next_[ch] = (double)done + p;
            pit_armed_[ch] = true;
        }
        if (!any || pit_next_[ch] < best) { best = pit_next_[ch]; any = true; }
    }
    // The upstream's IDLE_STEP (emu/pit.py:110): 1,000,000 instructions
    // while no channel is armed. The upstream's spin() calls step() with
    // remaining=None (emu/longrun.py:1049), so this value is the offer.
    uint64_t n = kIdleStep;
    if (any) {
        const double d = best - (double)done;
        n = (d <= 0) ? 1 : (uint64_t)std::ceil(d);
    }
    // The upstream's PENDING's RULE, VERBATIM (emu/pit.py:404-407):
    //
    //   if self.pending and not all(
    //           render_holds(self.m, done, self.level(VECTORS[ch]))
    //           for ch in self.pending):
    //       n = min(n, PENDING_STEP)
    //
    // **EVERY** PENDING CHANNEL IS CHECKED** - AND `all()` SHORT-CIRCUITS
    // AT THE FIRST ONE THAT IS NOT HELD. A CHANNEL WHOSE LEVEL IS MASKED
    // OR DISABLED IS **NOT** HELD: the upstream's level() RETURNS None
    // THEN (emu/pit.py:347-353), AND render_holds RETURNS False FOR A
    // None LEVEL (emu/pit.py:157). SO SUCH A CHANNEL FORCES THE CAP.
    //
    // MEASURED (Phase 11bv): THE NATIVE CHECKED **ONLY THE FIRST**
    // PENDING CHANNEL, SO AT THE BOOTSTRAP'S r1/r2/r4 THE NATIVE's TIMERS
    // OFFERED 1,059,363 (NO CAP) WHERE THE ORACLE's OFFERED 2,048 (THE
    // CAP). THE NATIVE THEN TOOK A 42,666's SLICE WHERE THE ORACLE TOOK
    // 2,048 - AND THE RENDER's BOUNDARY, AND SO THE AUDIO's PHASE, MOVED.
    //
    // THE ORDER IS THE CHANNEL's NUMBER, WHICH IS HOW A PYTHON SET OF
    // SMALL INTS ITERATES.
    bool any_pending = false;
    for (int i = 0; i < kPitChannels; i++) {
        if (pit_pending_[pitOrder()[i]]) any_pending = true;
    }
    if (any_pending) {
        InterruptController intc;
        bool all_held = true;
        for (int ch = 0; ch < 4 && all_held; ch++) {
            if (!pit_pending_[ch]) continue;
            const int lvl = intc.level(core_, pit_vectors_[ch]);
            if (!const_cast<Timers*>(this)->renderHolds(done, lvl)) {
                all_held = false;
            }
        }
        if (!all_held) n = (n < kPendingStep) ? n : kPendingStep;
    }
    return n;
}

uint64_t Timers::dtimOffer(uint64_t done) const {
    // The upstream's Dtims.deadline() (emu/dtim.py:296-320), over ITS OWN
    // channels only.
    double best = 0;
    bool any = false;
    const int* order = dtimOrder();
    for (int i = 0; i < kDtimChannels; i++) {
        const int ch = order[i];
        const double p = dtimPeriod(core_, ch);
        if (p <= 0) { dtim_next_[ch] = 0; dtim_armed_[ch] = false; continue; }
        if (!dtim_armed_[ch]) {
            dtim_next_[ch] = (double)done + p;
            dtim_armed_[ch] = true;
        }
        if (!any || dtim_next_[ch] < best) { best = dtim_next_[ch]; any = true; }
    }
    uint64_t n = kIdleStep;
    if (any) {
        const double d = best - (double)done;
        n = (d <= 0) ? 1 : (uint64_t)std::ceil(d);
    }
    // The upstream's Dtims' PENDING's RULE (emu/dtim.py:335-338) - the
    // SAME rule as the PIT's, over the DTIM's OWN pending set.
    bool any_pending = false;
    for (int i = 0; i < kDtimChannels; i++) {
        if (dtim_pending_[dtimOrder()[i]]) any_pending = true;
    }
    if (any_pending) {
        InterruptController intc;
        bool all_held = true;
        for (int ch = 0; ch < 4 && all_held; ch++) {
            if (!dtim_pending_[ch]) continue;
            const int lvl = intc.level(core_, dtim_vectors_[ch]);
            if (!const_cast<Timers*>(this)->renderHolds(done, lvl)) {
                all_held = false;
            }
        }
        if (!all_held) n = (n < kPendingStep) ? n : kPendingStep;
    }
    return n;
}

uint64_t Timers::step(uint64_t done, uint64_t remaining) const {
    // THE UPSTREAM HAS **TWO** TIMER OBJECTS - emu/pit.py's Pits AND
    // emu/dtim.py's Dtims - AND emu/dtim.py's Timers.step TAKES THE
    // MINIMUM OF THEIR TWO OFFERS (emu/dtim.py:441-442):
    //
    //   def step(self, done, remaining=None):
    //       return min(s.step(done, remaining) for s in self.sources)
    //
    // **AND EACH ONE APPLIES ITS OWN PENDING's RULE TO ITS OWN pending
    // SET** - SO THE TWO RULES ARE INDEPENDENT, AND THE NATIVE'S SINGLE
    // COMBINED OBJECT COULD NOT REPRODUCE THEM. (SEE pitOffer AND
    // dtimOffer, AND THE MEASUREMENT IN pitOffer's COMMENT.)
    //
    // THE UPSTREAM'S spin() CALLS IT WITH remaining=None
    // (emu/longrun.py:1049), SO THE CALLER'S BUDGET IS NOT A CLAMP HERE -
    // THE SCHEDULER'S MINIMUM IS THE UPSTREAM'S MINIMUM. (remaining == 0
    // MEANS "NONE", THE UPSTREAM'S SENTINEL.)
    const uint64_t p = pitOffer(done);
    const uint64_t d = dtimOffer(done);
    uint64_t n = (p < d) ? p : d;
    if (remaining) n = (n < remaining) ? n : remaining;
    return n ? n : 1;
}

// THE TIMER SERVICE's CALL COUNT AND ITS DECISIONS (the instrument for
// the "the ticks never become due" question): how often the service
// runs, how often each channel's deadline passed, and how often each
// channel was refused by the IPL or by the render window.

void Timers::service(Core& core, uint64_t done) {
    if (state_) state_->tsvc++;
    // THE IPL AT THE SERVICE POINT: the histogram. THE QUESTION: the
    // upstream's service points land at IPL 0 (its timers fire while
    // its v191 runs at IPL 5) - where do the native's land?
    {
        const uint32_t ipl = (core.reg(UC_M68K_REG_SR) >> 8) & 0x07;
        if (state_) state_->tipl_at_service[ipl]++;
    }
    InterruptController intc;
    // The PITs, in the session's order: 3, 2, 0. The order is the
    // tie-break when two timers come due on the same instruction: the
    // first one taken raises the IPL to its own level, which refuses any
    // later one at the same level (emu/pit.py:259-270).
    const int* pit_order = pitOrder();
    const uint16_t* pit_vectors = pit_vectors_;
    for (int i = 0; i < kPitChannels; i++) {
        const int ch = pit_order[i];
        const double p = pitPeriod(core, ch);
        if (p <= 0) {
            pit_next_[ch] = 0;
            pit_armed_[ch] = false;
            pit_pending_[ch] = false;
            continue;
        }
        if (!pit_armed_[ch]) { pit_next_[ch] = (double)done + p; pit_armed_[ch] = true; }
        if ((double)done >= pit_next_[ch]) {
            if (state_) state_->tdue[ch]++;
            pit_next_[ch] += p;
            if (pit_next_[ch] <= (double)done) pit_next_[ch] = (double)done + p;
            if (pit_pending_[ch]) pit_missed_[ch]++;
            pit_pending_[ch] = true;
        }
        if (!pit_pending_[ch]) continue;
        const int lvl = intc.level(core, pit_vectors[ch]);
        if (lvl < 0) {
            pit_pending_[ch] = false;
            pit_missed_[ch]++;
            continue;
        }
        const uint32_t sr = core.reg(UC_M68K_REG_SR);
        if (((sr >> 8) & 0x07) >= (uint32_t)lvl) {
            if (state_) state_->tipl[ch]++;   // waits
            continue;
        }
        // The render window (the upstream's render_holds): a tick at or
        // below the render's level waits for the render's end.
        if (renderHolds(done, lvl)) {
            if (state_) state_->thold[ch]++;  // waits
            continue;
        }
        pit_pending_[ch] = false;
        if (state_) state_->traised++;
        if (core.raiseVector(pit_vectors[ch], lvl)) pit_fired_[ch]++;
    }

    // The DTIMs: 3. Before the vector is raised, DTER's REF bit is set -
    // the ISR write-1-clears it, so a model that never sets it hands the
    // handler a register that reads zero (emu/dtim.py:363-370).
    const int* dtim_order = dtimOrder();
    const uint16_t* dtim_vectors = dtim_vectors_;
    static const uint64_t dtim_bases[4] = {0xFC070000, 0xFC074000,
                                           0xFC078000, 0xFC07C000};
    for (int i = 0; i < kDtimChannels; i++) {
        const int ch = dtim_order[i];
        const double p = dtimPeriod(core, ch);
        if (p <= 0) {
            dtim_next_[ch] = 0;
            dtim_armed_[ch] = false;
            dtim_pending_[ch] = false;
            continue;
        }
        if (!dtim_armed_[ch]) { dtim_next_[ch] = (double)done + p; dtim_armed_[ch] = true; }
        if ((double)done >= dtim_next_[ch]) {
            dtim_next_[ch] += p;
            if (dtim_next_[ch] <= (double)done) dtim_next_[ch] = (double)done + p;
            if (dtim_pending_[ch]) dtim_missed_[ch]++;
            dtim_pending_[ch] = true;
            uint8_t dter = 0;
            if (core.read(dtim_bases[ch] + 0x03, &dter, 1)) {
                dter |= 0x02;
                core.write(dtim_bases[ch] + 0x03, &dter, 1);
            }
        }
        if (!dtim_pending_[ch]) continue;
        const int lvl = intc.level(core, dtim_vectors[ch]);
        if (lvl < 0) {
            dtim_pending_[ch] = false;
            dtim_missed_[ch]++;
            continue;
        }
        const uint32_t sr = core.reg(UC_M68K_REG_SR);
        if (((sr >> 8) & 0x07) >= (uint32_t)lvl) continue;
        // The render window (the upstream's render_holds).
        if (renderHolds(done, lvl)) continue;
        dtim_pending_[ch] = false;
        if (core.raiseVector(dtim_vectors[ch], lvl)) dtim_fired_[ch]++;
    }
}

// ---------------------------------------------------------------------------
// The SSI0 audio source
// ---------------------------------------------------------------------------

SsiDma::SsiDma(Core& main, uint64_t request_hz, uint64_t ips,
               EngineState* state)
    : core_(main), request_hz_(request_hz), ips_(ips), state_(state) {
    // THE PERIOD, REDUCED TO AN EXACT FRACTION (the upstream's
    // Fraction(self.ips, self.request_hz), emu/ssi.py:191). FOR THE
    // DIGITONE: 64,000,000 / 48,000 = **4000/3**.
    int64_t a = (int64_t)ips_, b = (int64_t)request_hz_;
    while (b) { const int64_t t = a % b; a = b; b = t; }
    const int64_t g = a ? a : 1;
    per_num_ = (int64_t)ips_ / g;
    per_den_ = (int64_t)request_hz_ / g;
    // THE **RECEIVE's **RING (THE **VST3's **AUDIO **IN, **PHASE M4**).
    // **IT **IS **ALLOCATED **ONCE, **AT **THE **CONSTRUCTION** - **THE
    // **AUDIO's THREAD **MUST **NEVER **ALLOCATE** (THE **VST3's
    // **REALTIME's CONTRACT**).
    rx_ring_ = new uint32_t[kRxRingWords]();
}

// THE **CLOCK's RATE (THE **TIMER's SIDE**): **THE **DEADLINE's **FORM
// **ALREADY **CARRIES **THE **ips** (emu/pit.py:343's **FORM**:
// **`prescale * (pmr + 1) / F_BUS * self.ips`**) - **=>** **THE **ips's
// **CHANGE **SCALES **THE **TIMER's **DENSITY **WITH **THE **SSI's
// **PERIOD**, **AND **THE **WHOLE's TIMELINE **STAYS **CONSISTENT.**
void Timers::setIps(uint64_t ips) { ips_ = ips; }

// THE **CLOCK's RATE: **THE **PERIOD **IS **RECOMPUTED** (THE **UPSTREAM's
// **`Fraction(self.ips, self.request_hz)`** - **emu/ssi.py:191**). **THE
// **TIMER's **DEADLINE **AND **THE **SSI's **PERIOD **MUST **SCALE
// **TOGETHER** - **=>** **THE **AUDIO's **LENGTH **IS **THE **SAME's **AT
// **EVERY's RATE** (THE **SAME's **N **ms **OF **EMULATED's TIME**).
void SsiDma::setIps(uint64_t ips) {
    ips_ = ips;
    int64_t a = (int64_t)ips_, b = (int64_t)request_hz_;
    while (b) { const int64_t t = a % b; a = b; b = t; }
    const int64_t g = a ? a : 1;
    per_num_ = (int64_t)ips_ / g;
    per_den_ = (int64_t)request_hz_ / g;
    // THE **NEXT's DEADLINE **MUST **BE **RE-BASED **ON **THE **NEW's
    // **PERIOD** - **THE **OLD's **next_num_ **IS **IN **THE **OLD's
    // **UNITS** (next_ * per_den_)** - **=>** **THE **OLD's **ABSOLUTE's
    // **DEADLINE **IS **CONVERTED **THROUGH **THE **OLD's **DENOMINATOR**
    // **INTO **THE **NEW's **ONE.**
    const int64_t old_den = per_den_;
    const int64_t old_num = per_num_;
    if (old_den > 0) {
        // next_ = next_num_ / old_den; THE NEW's numerator = next_ * new_den.
        next_num_ = (next_num_ * per_den_) / old_den;
    }
    (void)old_num;
}

// The SERQ hook: the guest writes the channel number there to enable the
// request (emu/ssi.py:554-560 and emu/edma.py:163-168).
static void serq_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                      int size, int64_t value, void* user_data) {
    SsiDma* self = static_cast<SsiDma*>(user_data);
    if (!self) return;
    if (size != 1) return;
    const int64_t v = value & 0xFF;
    if (v & 0x40) return;                 // "set all channels": nothing uses it
    // The Digitone mk1's channels: 52 receives, 54 transmits.
    if ((v & 0x3F) == 54) self->enabled_tx_ = true;
    if ((v & 0x3F) == 52) self->enabled_rx_ = true;
}

// The CINT hook: the guest's write to the channel interrupt clear
// register (0xFC04401C).
//
// The upstream (emu/ssi.py:562-564):
//   def _on_cint(self, uc, access, address, size, value, user_data):
//       if size == 1 and (value & 0x40 or (value & 0x3F) == self.p.tx_chan):
//           self.int50_asserted = False
//           self.int50_delivered = False
//
// IT IS THE GUEST's OWN "the interrupt is acknowledged" WRITE - AND IT
// DROPS A PENDING ASSERT. WITHOUT IT THE NATIVE DELIVERED AN INTERRUPT
// THE UPSTREAM NEVER DELIVERED - AN EXTRA TRANSMIT INTERRUPT, AND SO AN
// EXTRA RENDER.
static void cint_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                      int size, int64_t value, void* user_data) {
    SsiDma* self = static_cast<SsiDma*>(user_data);
    if (!self) return;
    self->onCint(size, value);
}

bool SsiDma::install() {
    if (!core_.raw()) return false;
    // The hook is a plain write hook over one byte. The upstream installs
    // it the same way (emu/ssi.py:163).
    //
    // It goes through the Core, because the Unicorn API is resolved at run
    // time from the patched DLL.
    if (!core_.installWriteHook(kSerq, kSerq, UC_HOOK_MEM_WRITE,
                                 (void*)serq_hook, this)) {
        return false;
    }
    // The CINT's WRITE HOOK (the upstream's, emu/ssi.py:164).
    if (!core_.installWriteHook(kCint, kCint, UC_HOOK_MEM_WRITE,
                                 (void*)cint_hook, this)) {
        return false;
    }
    return true;
}

// Claim the descriptors the firmware has already programmed.
//
// The upstream's arm_legacy (emu/ssi.py:201-226): the shape is checked
// against the profile's own expectation, and a mismatch is refused - "it
// is what stops this model from silently driving something that is not the
// audio path".
//
// This is also what makes the audio start at all from a snapshot: the
// SERQ write that enabled the channels happened BEFORE the snapshot, so
// the hook - which only sees writes from now on - would never see it.
bool SsiDma::armLegacy(Core& core) {
    struct Expect {
        int channel;
        uint32_t peripheral;
        uint16_t attr;
        int16_t soff;     // the transmit channel's source offset
        uint32_t nbytes;
        int16_t doff;     // the transmit channel's destination offset
        uint16_t csr;
        bool is_rx;
    };
    // The Digitone mk1's profile (emu/ssi.py:88-95, the MK1 one).
    static const Expect expected[2] = {
        {52, 0xFC0C8008, 0x0202, 0, 8, 4, 0x06, true},
        {54, 0xFC0C8000, 0x0202, 4, 8, 0, 0x06, false},
    };
    arm_report_.clear();
    bool ok = true;
    for (const Expect& e : expected) {
        const uint64_t tcd = kTcdBase + (uint64_t)e.channel * 0x20;
        uint8_t raw[32] = {0};
        if (!core.read(tcd, raw, 32)) {
            arm_report_ += "the TCD" + std::to_string(e.channel) + " unreadable; ";
            ok = false;
            continue;
        }
        const uint32_t peripheral = e.is_rx ? be32(raw + kSaddr)
                                            : be32(raw + kDaddr);
        const uint16_t attr = be16(raw + kAttr);
        const int16_t soff = (int16_t)be16(raw + kSoff);
        const int16_t doff = (int16_t)be16(raw + kDoff);
        const uint32_t nbytes = be32(raw + kNbytes);
        const uint16_t csr = be16(raw + kCsr) & 0x16;
        const uint32_t citer = be16(raw + kCiter) & 0x7FFF;
        const uint32_t biter = be16(raw + kBiter) & 0x7FFF;
        char line[256];
        snprintf(line, sizeof(line),
                 "TCD%d: the register 0x%08X, ATTR 0x%04X, SOFF %d, NBYTES %u, "
                 "DOFF %d, CSR 0x%02X, CITER %u, BITER %u; ",
                 e.channel, peripheral, attr, soff, nbytes, doff, csr,
                 citer, biter);
        arm_report_ += line;
        const bool shape_ok =
            peripheral == e.peripheral && attr == e.attr && nbytes == e.nbytes &&
            csr == e.csr && citer != 0 && biter != 0 &&
            (e.is_rx ? (doff == e.doff && soff == e.soff)
                     : (soff == e.soff && doff == e.doff));
        if (!shape_ok) {
            arm_report_ += "UNEXPECTED; ";
            ok = false;
            continue;
        }
        if (e.is_rx) enabled_rx_ = true;
        else enabled_tx_ = true;
    }
    return ok;
}

// The requests until the transmit channel's next half/major boundary (the
// upstream's _frames_to_event, emu/ssi.py:284-296).
uint32_t SsiDma::framesToEvent() const {
    const uint64_t tcd = kTcdBase + 54 * 0x20;
    uint8_t raw[32] = {0};
    if (!core_.read(tcd, raw, 32)) return 1;
    const uint32_t citer = be16(raw + kCiter) & 0x7FFF;
    const uint32_t biter = be16(raw + kBiter) & 0x7FFF;
    if (!citer) return 1;
    const uint32_t half = biter / 2;
    // The half-way interrupt is enabled and the count is past the half:
    // the batch runs up to the half boundary.
    uint32_t n = citer;
    if ((be16(raw + kCsr) & kCsrIntHalf) && citer > half) {
        n = citer - half;
    }

    return n;
}

// The upstream's _deadline (emu/ssi.py:300-303): "self._dl = self.next +
// self.period * (self._due - 1)" - the batch's LAST request. The upstream's
// step therefore spans a whole half-buffer (32 requests, about 42600
// instructions at 64 MHz), which is long enough to contain the transmit
// ISR and the render (about 26000 instructions).
//
// MEASURED IN THE NATIVE ENGINE WITHOUT THIS: the step was ONE frame
// period long (1333 instructions) and the batch ran at the START of the
// half-buffer, so the service boundary landed inside the render and the
// transmit interrupt was raised there - at the render's IPL 5, not at the
// main context's IPL 0 - and the forced vector's gate refused it. 611 of
// the 3117 renders were lost that way.
uint64_t SsiDma::deadline(uint64_t done) {
    if (!enabled_tx_ && !enabled_rx_) return 0;
    if (!armed_) {
        armed_ = true;
        // EXACT: next_ = done + period.
        next_num_ = (int64_t)done * per_den_ + per_num_;
    }
    // THE TRUE UNBATCHED MODE (CF_SSI_UNBATCHED): the upstream's
    // unbatched path - "if not self.batch or ...: return 1"
    // (emu/ssi.py:284-296). The deadline is then ONE frame period
    // (1333 instructions) and one minor runs per service, so the
    // request rate stays at 48,000/s.
    //
    // MEASURED IN THE NATIVE ENGINE: the first attempt at the unbatched
    // A/B kept the BATCH's deadline (42667 instructions) while running
    // one minor per service - so the SSI ran at 2900 requests/s instead
    // of 48,000/s and the WAV held only 6,102 frames. The deadline and
    // the run must both change.
    if (due_ == 0) due_ = CF_ENV("CF_SSI_UNBATCHED") ? 1u : framesToEvent();
    // EXACT, THE UPSTREAM'S OWN FORM (emu/ssi.py:300-303 and 326-327):
    //   "self._dl = self.next + self.period * (self._due - 1)"
    //   "self._dl_ceil = math.ceil(self._dl)"
    //   "step = max(1, self._deadline_ceil() - done)"
    // THE CEILING IS TAKEN **OF THE ABSOLUTE DEADLINE**, NOT OF THE
    // DIFFERENCE - AND WITH THE EXACT FRACTION THE TWO AGREE (done IS AN
    // INTEGER), SO THE FORM IS THE UPSTREAM's.
    const int64_t last = next_num_ + per_num_ * (int64_t)(due_ - 1);
    const int64_t dl_ceil = ceilDiv(last, per_den_);
    const int64_t s = dl_ceil - (int64_t)done;
    return s > 1 ? (uint64_t)s : 1;
}

// The render window's open and close (the upstream's own mechanism,
// emu/ssi.py:607-627 and emu/pit.py:146-161).
//
// The window opens when the render (the vector 191) is taken and closes
// at the render's rte, which is the moment the mask drops. While it is
// open the step ends there, so the waiting sources are offered at the
// first boundary AFTER the render - never inside it.
void SsiDma::openRenderWindow(int level, uint64_t now) {
    // THE UPSTREAM'S _render_started, VERBATIM (emu/ssi.py:607-616):
    //
    //   if getattr(m, '_fast_stepper_obj', None) is None:
    //       return
    //   if getattr(m, 'render_ipl', None) is None:
    //       m.render_since = self.now
    //       m.render_waiting = False
    //   m.render_ipl = level
    //
    // **THE FIRST LINE IS THE WHOLE POINT.** `_fast_stepper_obj` IS ONLY
    // CREATED BY emu/longrun.py's _fast_stepper() - WHICH spin() CALLS
    // **ONLY IN THE FAST MODE** (emu/longrun.py:1060-1062: "if fast:
    // stepper = fast if hasattr(fast, 'run') else _fast_stepper(m)").
    // **THE COUNTED MODE (sess.stepper = False) NEVER CREATES IT**, SO THE
    // UPSTREAM'S render_ipl STAYS None **FOR THE WHOLE RUN**.
    //
    // AND THAT IS THE WHOLE DIFFERENCE: emu/pit.py's render_holds()
    // RETURNS False WHEN THE WINDOW IS CLOSED (emu/pit.py:157: "if ipl is
    // None ... return False"), SO IN THE COUNTED MODE **THE PENDING's CAP
    // IS ALWAYS ON** - EVERY PENDING CHANNEL FORCES THE STEP TO 2,048.
    //
    // MEASURED (Phase 11bv): THE NATIVE OPENED THE WINDOW UNCONDITIONALLY,
    // SO ITS PIT2's PENDING TICK (LEVEL 3) WAS "HELD" BY THE WINDOW (LEVEL
    // 5) AND THE CAP NEVER APPLIED - THE NATIVE's TIMERS OFFERED 1,059,363
    // AT THE BOOTSTRAP's r1/r2/r4 WHERE THE ORACLE's OFFERED 2,048. THE
    // NATIVE THEN TOOK A 42,666's SLICE WHERE THE ORACLE TOOK 2,048, AND
    // THE RENDER's BOUNDARY - AND SO THE AUDIO's PHASE - MOVED.
    //
    // **THE COUNTED MODE IS THE TARGET** (the golden WAV is the counted
    // oracle's), AND THE UPSTREAM'S WINDOW IS A FAST-MODE-ONLY MECHANISM
    // - SO THE WINDOW IS NEVER OPENED HERE. THE UPSTREAM'S OWN COMMENT
    // SAYS SO (emu/ssi.py:607-608): "Fast stepping only: a counted run has
    // no step to end, so the window is never opened there and nothing
    // changes."
    //
    // AND THAT IS THE WHOLE DIFFERENCE: emu/pit.py's render_holds()
    // RETURNS False WHEN THE WINDOW IS CLOSED (emu/pit.py:157: "if ipl is
    // None ... return False"), SO IN THE COUNTED MODE **THE PENDING's CAP
    // IS ALWAYS ON** - EVERY PENDING CHANNEL FORCES THE STEP TO 2,048.
    //
    // MEASURED (Phase 11bv): THE NATIVE OPENED THE WINDOW UNCONDITIONALLY,
    // SO ITS PIT2's PENDING TICK (LEVEL 3) WAS "HELD" BY THE WINDOW (LEVEL
    // 5) AND THE CAP NEVER APPLIED - THE NATIVE's TIMERS OFFERED 1,059,363
    // AT THE BOOTSTRAP's r1/r2/r4 WHERE THE ORACLE's OFFERED 2,048. THE
    // NATIVE THEN TOOK A 42,666's SLICE WHERE THE ORACLE TOOK 2,048, AND
    // THE RENDER's BOUNDARY - AND SO THE AUDIO's PHASE - MOVED.
    if (!kHasFastStepper) return;

    // A NEW window resets the waiting flag; an already open window keeps
    // its waiters (the transmit ISR's window hands over to the render's).
    if (render_level_ == 0) {
        render_since_ = now;
        render_waiting_ = false;
        render_level_ = level;
        window_opens_++;
    } else if (level > render_level_) {
        render_level_ = level;
    }
}

void SsiDma::closeRenderWindow() {
    if (render_level_ > 0) window_closes_++;
    render_level_ = 0;
    // THE UPSTREAM'S _render_returned, VERBATIM (emu/ssi.py:618-627):
    //
    //   m.render_ipl = None
    //   if m.render_waiting:
    //       m.render_waiting = False
    //       stepper.left = 0
    //
    // The step ends only if something was WAITING for the render's end.
    // Who waits: the upstream's render_holds (emu/pit.py:158: "m.
    // render_waiting = True; return True") - a timer tick that the
    // render holds - and the upstream's own note: "Saying True also
    // asks the hook to end that step" (emu/pit.py:154-155).
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT THIS: the boundary landed
    // inside the render, so the transmit interrupt was raised there - at
    // the render's IPL 5, not at the main context's IPL 0 - and the
    // forced vector's gate refused it. 2498 of the native's 2500
    // transmit raises were at IPL 5; the upstream raises every one at
    // IPL 0.
    if (render_waiting_) {
        render_waiting_ = false;
        step_end_ = true;
    }
}

uint64_t SsiDma::step(uint64_t done, uint64_t remaining) {
    // The upstream's deadline (emu/ssi.py:300-303): the next batch's LAST
    // request - "self._dl = self.next + self.period * (self._due - 1)".
    // The upstream's step therefore spans the whole half-buffer (32
    // requests, about 42600 instructions at 64 MHz), which is long enough
    // to contain the whole transmit ISR and the render (about 26000
    // instructions). The native's step was ONE frame-period long, so the
    // service boundary landed INSIDE the render and the transmit
    // interrupt was raised there - at the render's IPL 5, not at the main
    // context's IPL 0 - and the forced vector's gate then refused it.
    const uint64_t d = deadline(done);
    if (d == 0) return remaining;
    // The upstream's retry rule (emu/ssi.py:329-337): an interrupt the
    // current IPL blocked is retried at the next step boundary; batched
    // it could be a whole half-buffer later, which makes the render late
    // and sends one half twice (measured). Keep retries a frame apart.
    // THE UPSTREAM'S _period_ceil (emu/ssi.py:192): "max(1, math.ceil(p))"
    // WITH p THE **Fraction** - SO IT IS AN EXACT INTEGER, NOT A FLOAT'S.
    const uint64_t period_ceil = (uint64_t)ceilDiv(per_num_, per_den_);
    // THE UPSTREAM'S RULE IN FULL (emu/ssi.py:329-337): "if self.batch
    // and ((self.int50_asserted and not self.int50_delivered) or
    // (self.force_asserted and not self.force_delivered)): ... Keep
    // retries a frame apart." The native's rule had ONLY the half
    // interrupt's half - the forced vector's own retry was missing.
    //
    // THE FORCED VECTOR's FLAGS ARE READ **LIVE** - THROUGH THE
    // POINTERS the DspLink handed over - BECAUSE THAT IS WHERE THE
    // UPSTREAM READS THEM (the upstream keeps both families in ONE
    // object, so its step() sees the flags as they are NOW).
    //
    // MEASURED (Phase 11bt): the SNAPSHOT (the old setForceState, read
    // from the members) was published at the rte hook - BEFORE the
    // delivery set force_delivered - so it read 1/0 at ALL 9,268 steps
    // and the cap was ALWAYS ON. THE ORACLE's PAIR IS 0/0 AT EVERY BIG
    // STEP (42,667 - 171 CASES): THE FORCE IS NOT ASSERTED THERE.
    const bool force_asserted = force_asserted_p_ ? *force_asserted_p_ : false;
    const bool force_delivered = force_delivered_p_ ? *force_delivered_p_ : true;
    if ((int_asserted_ && !int_delivered_) ||
        (force_asserted && !force_delivered)) {
        return d < period_ceil ? d : period_ceil;
    }
    return d;
}

// THE UPSTREAM's **FALLBACK's** PATH (emu/ssi.py:440-507): ONE MINOR's
// LOOP. **THE ORACLE NEVER TAKES IT** (THE DIGITONE's SHAPE MEETS THE
// UPSTREAM'S "simple" TEST, emu/ssi.py:378-383) - SO IT IS HERE ONLY SO
// THE FALLBACK IS THE UPSTREAM's AND NOT A THIRD THING OF OUR OWN.
//
// **AND ITS HALF's TEST IS THE PER-MINOR's ONE** ("citer == half",
// emu/ssi.py:501-503) - WHICH IS **NOT** THE BULK's CROSSING's TEST. THE
// TWO DIFFER, AND THE ORACLE RUNS THE BULK's.
void SsiDma::runMinor(Core& core) {
    const uint64_t tcd = kTcdBase + 54 * 0x20;
    uint8_t raw[32] = {0};
    if (!core.read(tcd, raw, 32)) return;
    uint16_t citer_raw = be16(raw + kCiter);
    uint16_t biter_raw = be16(raw + kBiter);
    if (citer_raw & 0x8000 || biter_raw & 0x8000) return;  // no ELINK here
    uint32_t citer = citer_raw & 0x7FFF;
    if (!citer) return;
    const uint16_t attr = be16(raw + kAttr);
    const uint32_t src_size = 1u << (attr & 0x7);
    const uint32_t dst_size = 1u << ((attr >> 8) & 0x7);
    if (src_size != 4 || dst_size != 4) return;   // only the observed shape
    const uint32_t nbytes = be32(raw + kNbytes);
    if (!nbytes || (nbytes % src_size)) return;
    uint32_t source = be32(raw + kSaddr);
    uint32_t dest = be32(raw + kDaddr);
    const int16_t soff = (int16_t)be16(raw + kSoff);
    const int16_t doff = (int16_t)be16(raw + kDoff);

    std::vector<uint8_t> captured;
    captured.reserve(nbytes);
    for (uint32_t beat = 0; beat < nbytes / src_size; beat++) {
        uint8_t word[4] = {0};
        if (!core.read(source, word, src_size)) return;
        captured.insert(captured.end(), word, word + src_size);
        source = (uint32_t)(source + soff);
        dest = (uint32_t)(dest + doff);
    }

    // The descriptor's state advances (emu/ssi.py:487-490).
    put32(raw + kSaddr, source);
    put32(raw + kDaddr, dest);
    put16(raw + kCiter, (uint16_t)(citer - 1));
    core.write(tcd, raw, 32);

    {
        uint32_t nz = 0;
        for (size_t i = 0; i < captured.size(); i++) if (captured[i]) nz++;
        tx_captures_++;
        tx_nz_ += nz;
        tx_bytes_ += captured.size();
    }
    for (size_t i = 0; i + 3 < captured.size(); i += 4) {
        pcm_.push_back(captured[i + 2]);
        pcm_.push_back(captured[i + 1]);
    }
    tx_crc32_ = crc32Update(tx_crc32_, captured.data(), captured.size());
    // (tx_raw_ is no longer kept: nothing read it, and it grew 384 KB/s;
    // the gate's CRC is tx_crc32_, accumulated above.)
    if (!tx_dump_) {
        const char* p = CF_ENV("CF_TX_DUMP");
        if (p) { tx_dump_ = fopen(p, "wb"); tx_dump_opens_++; }
    }
    if (tx_dump_ && !captured.empty()) {
        tx_dump_written_ += fwrite(captured.data(), 1, captured.size(), tx_dump_);
    }

    citer--;
    if (citer) {
        // THE UPSTREAM's PER-MINOR's HALF's TEST (emu/ssi.py:501-503):
        // "citer == (biter_raw & 0x7FFF) // 2".
        const uint16_t csr = be16(raw + kCsr);
        const uint32_t half = (biter_raw & 0x7FFF) / 2;
        if ((csr & kCsrIntHalf) && citer == half) {
            int_asserted_ = true;
            int_delivered_ = false;
        }
        return;
    }

    // The major loop is done (emu/ssi.py:509-529).
    const uint16_t csr = be16(raw + kCsr);
    const int32_t slast = (int32_t)be32(raw + kSlast);
    source = (uint32_t)(source + slast);
    put32(raw + kSaddr, source);
    major_loops_++;
    if (csr & kCsrEsg) {
        const uint32_t pointer = be32(raw + kDlast);
        if (pointer & 0x1F) return;
        uint8_t next_tcd[32] = {0};
        if (!core.read(pointer, next_tcd, 32)) return;
        core.write(tcd, next_tcd, 32);
    } else {
        dest = (uint32_t)(dest + (int32_t)be32(raw + kDlast));
        put32(raw + kDaddr, dest);
        put16(raw + kCiter, biter_raw);
    }
}

// THE TRANSMIT's BATCH - **THE UPSTREAM'S BULK's PATH, VERBATIM**
// (emu/ssi.py:360-423, the `_run_minors` path the ORACLE TAKES).
//
// **THE NATIVE USED TO RUN THE UPSTREAM'S *PER-MINOR* FALLBACK PATH, AND
// THE ORACLE NEVER TAKES THAT PATH.** THE THREE DIFFERENCES THAT MATTER:
//
//  1. **THE HALF's INTERRUPT's ASSERT.** THE UPSTREAM's BULK's TEST IS A
//     **CROSSING's** TEST: "citer + n > half >= citer" (emu/ssi.py:417-418)
//     - THE BATCH CROSSED THE HALF. THE NATIVE's PER-MINOR TEST WAS
//     "citer == half" - THE MINOR THAT LANDS **ON** THE HALF. **THE TWO
//     FIRE AT DIFFERENT BATCHES**: WITH citer 64, n 32, half 32, THE
//     UPSTREAM'S TEST IS 96 > 32 >= 64 -> **FALSE** (SO NO ASSERT ON THE
//     FIRST BATCH), AND THE NATIVE'S FIRED ON THE FIRST BATCH'S 32nd
//     MINOR. **THE NATIVE THEREFORE ASSERTED THE HALF INTERRUPT ONE
//     BATCH EARLY** - AND THE UPSTREAM's RETRY's RULE (emu/ssi.py:329-337)
//     THEN CAPPED THE STEP TO period_ceil (1334) AT A MOMENT WHEN THE
//     UPSTREAM's HAD NO PENDING INTERRUPT. **THAT WAS THE r0's STEP (35,332
//     AGAINST 33,998) AND THE WHOLE 1,334's OFFSET.**
//  2. **THE DESCRIPTOR's WRITE.** THE UPSTREAM WRITES SADDR, DADDR AND
//     CITER **ONCE**, AT THE END OF THE BATCH (emu/ssi.py:403-407). THE
//     NATIVE WROTE THEM n TIMES.
//  3. **THE BYTES.** IDENTICAL: nbytes 8 WITH soff 4 MEANS nbytes/4 BEATS
//     AT STRIDE 4 = 8 CONTIGUOUS BYTES, AND THE BATCH IS n OF THOSE - SO
//     THE BULK's ONE CONTIGUOUS READ AND THE PER-MINOR's LOOP READ **THE
//     SAME BYTES**. THE UPSTREAM's BULK's READ IS "mem_read(source,
//     total)" (emu/ssi.py:391) - CONTIGUOUS, WITH THE SOFF NOT APPLIED
//     BETWEEN THE MINORS, WHICH IS THE SAME FOR THIS SHAPE.
//
// THE UPSTREAM'S "simple" TEST (emu/ssi.py:378-383) IS WHAT SELECTS THE
// BULK's PATH: "not citer_raw & 0x8000 and not biter_raw & 0x8000 and
// attr & 0x7 == 2 and (attr >> 8) & 0x7 == 2 and nbytes and not nbytes % 4
// and n <= citer", PLUS "soff == 4 and doff == 0" FOR THE TRANSMIT. **THE
// DIGITONE's SHAPE MEETS IT**, SO THE ORACLE ALWAYS TAKES THE BULK's
// PATH - AND SO MUST THE NATIVE.
//
// **IF THE SHAPE DOES NOT MEET IT, THE UPSTREAM FALLS BACK TO THE
// PER-MINOR's LOOP** (emu/ssi.py:385-387) - AND THAT IS KEPT HERE AS
// runMinor() SO THE FALLBACK IS STILL THE UPSTREAM's.
void SsiDma::runBatch(Core& core, uint32_t n) {
    const uint64_t tcd = kTcdBase + 54 * 0x20;
    uint8_t raw[32] = {0};
    if (!core.read(tcd, raw, 32)) return;
    uint16_t citer_raw = be16(raw + kCiter);
    uint16_t biter_raw = be16(raw + kBiter);
    if (citer_raw & 0x8000 || biter_raw & 0x8000) return;  // no ELINK here
    uint32_t citer = citer_raw & 0x7FFF;
    if (!citer) return;
    const uint16_t attr = be16(raw + kAttr);
    const uint32_t src_size = 1u << (attr & 0x7);
    const uint32_t dst_size = 1u << ((attr >> 8) & 0x7);
    if (src_size != 4 || dst_size != 4) return;   // only the observed shape
    const uint32_t nbytes = be32(raw + kNbytes);
    if (!nbytes || (nbytes % src_size)) return;
    uint32_t source = be32(raw + kSaddr);
    uint32_t dest = be32(raw + kDaddr);
    const int16_t soff = (int16_t)be16(raw + kSoff);
    const int16_t doff = (int16_t)be16(raw + kDoff);
    const uint16_t csr = be16(raw + kCsr);

    // THE UPSTREAM'S "simple" TEST (emu/ssi.py:378-383). IF IT FAILS, THE
    // UPSTREAM RUNS THE PER-MINOR's LOOP - SO THE NATIVE DOES TOO.
    const bool simple = (n <= citer) && (soff == 4) && (doff == 0);
    if (!simple) {
        for (uint32_t i = 0; i < n; i++) runMinor(core);
        return;
    }

    // THE BULK's CAPTURE: "total = nbytes * n" AND ONE CONTIGUOUS READ
    // (emu/ssi.py:389-391).
    const uint32_t total = nbytes * n;
    std::vector<uint8_t> captured;
    captured.reserve(total);
    for (uint32_t beat = 0; beat < total / src_size; beat++) {
        uint8_t word[4] = {0};
        if (!core.read(source, word, src_size)) return;
        captured.insert(captured.end(), word, word + src_size);
        source = (uint32_t)(source + src_size);
        dest = (uint32_t)(dest + doff);
    }

    // THE DESCRIPTOR's STATE, **ONCE** (emu/ssi.py:402-407): "citer -= n"
    // AND SADDR/DADDR/CITER WRITTEN IN ONE WRITE OF THE DESCRIPTOR JUST
    // READ (NOTHING RUNS IN BETWEEN TO CHANGE THE REST OF IT).
    put32(raw + kSaddr, source);
    put32(raw + kDaddr, dest);
    put16(raw + kCiter, (uint16_t)((citer - n) & 0xFFFF));
    core.write(tcd, raw, 32);

    // THE CAPTURE's QUALITY (the instrument for the "the DMA read a zero
    // buffer" question): the non-zero bytes in the captured block and
    // the SOURCE's address.
    {
        uint32_t nz = 0;
        for (size_t i = 0; i < captured.size(); i++) if (captured[i]) nz++;
        tx_captures_++;
        tx_nz_ += nz;
        tx_bytes_ += captured.size();
        // THE CAPTURE's GAP: THE 1,026 MISSING FRAMES OVER 2100 ms. THE
        // DELTA BETWEEN THE CONSECUTIVE CAPTURES' INSTRUCTION COUNTS, AND
        // THE GAPS (A DELTA MUCH BIGGER THAN THE 1,333-INSTRUCTION PERIOD).
        {
            static uint64_t last_ins = 0;
            static uint64_t n_gaps = 0;
            static uint64_t lost = 0;
            const uint64_t now = (state_ ? state_->main_instructions : 0);
            if (last_ins) {
                const uint64_t d = now - last_ins;
                const uint64_t expect = (uint64_t)std::ceil(
                    (double)ips_ / (double)request_hz_);
                if (d > expect + 4) {
                    lost += (d - expect) / expect;
                    if (n_gaps < 10) {
                        n_gaps++;
                        DIAG_PRINTF(state_ && state_->diagnostic_mode, "[ssi] the GAP %llu: the ins %llu the delta %llu "
                               "the expect %llu\n", (unsigned long long)n_gaps,
                               (unsigned long long)now, (unsigned long long)d,
                               (unsigned long long)expect);
                    }
                }
            }
            last_ins = now;
        }
        if ((state_ ? state_->main_instructions : 0) >= 0 && tx_captures_ <= 12) {
            DIAG_PRINTF(state_ && state_->diagnostic_mode, "[ssi] the capture %llu: the ins %llu the source %08X the "
                   "bytes %u the non-zero %u\n",
                   (unsigned long long)tx_captures_,
                   (unsigned long long)(state_ ? state_->main_instructions : 0),
                   (unsigned)be32(raw + kSaddr) - (unsigned)(nbytes),
                   (unsigned)nbytes, nz);
        }
    }
    // The captured bytes: 32-bit big-endian words -> 16-bit little-endian
    // stereo (emu/audioout.py:46-55). The 24-bit sample is the word's
    // bits 23..8, taken as a signed 16-bit value.
    for (size_t i = 0; i + 3 < captured.size(); i += 4) {
        pcm_.push_back(captured[i + 2]);
        pcm_.push_back(captured[i + 1]);
    }
    // THE CRC32 OF THE CAPTURED BYTES (the upstream's tx_crc32,
    // emu/ssi.py:412: zlib.crc32(captured, self.tx_crc32)). THE SAME
    // ALGORITHM (THE REFLECTED CRC-32, POLYNOMIAL 0xEDB88320, THE
    // INITIAL AND FINAL XOR 0xFFFFFFFF), SO THE TWO ENGINES' NUMBERS
    // ARE DIRECTLY COMPARABLE.
    tx_crc32_ = crc32Update(tx_crc32_, captured.data(), captured.size());
    // THE RAW STREAM (CF_TX_DUMP): THE BYTES AS THEY COME OUT OF THE
    // DMA, BEFORE THE PCM CONVERSION - THE UPSTREAM'S `self._raw`.
    // (tx_raw_ is no longer kept: nothing read it, and it grew 384 KB/s;
    // the gate's CRC is tx_crc32_, accumulated above.)
    if (!tx_dump_) {
        const char* p = CF_ENV("CF_TX_DUMP");
        if (p) { tx_dump_ = fopen(p, "wb"); tx_dump_opens_++; }
    }
    if (tx_dump_ && !captured.empty()) {
        tx_dump_written_ += fwrite(captured.data(), 1, captured.size(), tx_dump_);
    }

    // THE BATCH's CITER (emu/ssi.py:402): "citer -= n".
    citer -= n;
    if (citer) {
        // THE HALF-WAY INTERRUPT - **THE UPSTREAM'S BULK's CROSSING's
        // TEST, VERBATIM** (emu/ssi.py:415-419):
        //
        //   if citer:
        //       half = (biter_raw & 0x7FFF) // 2
        //       if (channel == self.p.tx_chan and csr & 0x0004
        //               and citer + n > half >= citer):
        //           self.half_loops += 1
        //           self.int50_asserted = True
        //           self.int50_delivered = False
        //
        // **THE CROSSING, NOT THE LANDING.** THE NATIVE'S OLD TEST WAS
        // "citer == half" - THE MINOR THAT LANDS ON THE HALF - WHICH
        // FIRED **ONE BATCH EARLY**: WITH citer 64, n 32, half 32, THE
        // UPSTREAM'S TEST IS 96 > 32 >= 64 -> **FALSE** (NO ASSERT ON THE
        // FIRST BATCH) AND TRUE ON THE SECOND. **AND THAT WAS THE r0's
        // STEP's WHOLE 1,334's DIFFERENCE (35,332 AGAINST 33,998)**: THE
        // NATIVE'S HALF INTERRUPT WAS PENDING A BATCH EARLY, SO THE
        // UPSTREAM's RETRY's RULE (emu/ssi.py:329-337) CAPPED ITS STEP TO
        // period_ceil AT A MOMENT WHEN THE UPSTREAM's HAD NOTHING PENDING.
        const uint32_t half = (biter_raw & 0x7FFF) / 2;
        if ((csr & kCsrIntHalf) && (citer + n) > half && half >= citer) {
            int_asserted_ = true;
            int_delivered_ = false;
        }
        return;
    }

    // The major loop is done: SLAST, then DLAST or scatter-gather, then
    // CITER reloads from BITER (emu/ssi.py:509-529).
    const int32_t slast = (int32_t)be32(raw + kSlast);
    source = (uint32_t)(source + slast);
    put32(raw + kSaddr, source);
    major_loops_++;
    if (csr & kCsrEsg) {
        const uint32_t pointer = be32(raw + kDlast);
        if (pointer & 0x1F) return;
        uint8_t next_tcd[32] = {0};
        if (!core.read(pointer, next_tcd, 32)) return;
        core.write(tcd, next_tcd, 32);
    } else {
        const int32_t dlast = (int32_t)be32(raw + kDlast);
        dest = (uint32_t)(dest + dlast);
        put32(raw + kDaddr, dest);
        put16(raw + kCiter, biter_raw);
        core.write(tcd, raw, 32);
    }
    if (csr & kCsrIntMajor) {
        int_asserted_ = true;
        int_delivered_ = false;
    }
}

// THE **RECEIVE's **RING (THE **VST3's **AUDIO **IN, **PHASE M4**):
//
// **THE **PRODUCER **IS **THE **AUDIO's THREAD** (THE **VST3's WRAPPER
// **PUSHES **THE **DAW's **WORDS) **AND **THE **CONSUMER **IS **THE
// **WORKER's THREAD** (THE **GUEST's MEMORY **MUST **NOT **BE **TOUCHED
// **FROM **THE **AUDIO's THREAD** - **THE **GUEST's MEMORY **IS **NOT
// **THREAD-SAFE**).
//
// **THE **RING **IS **LOCK-FREE** (THE **SAME's CONTRACT **AS **THE **TX's
// **RING**): **THE **AUDIO's THREAD **MUST **NEVER **BLOCK**.
void SsiDma::pushRxWords(const uint32_t* words, size_t count) {
    const size_t w = rx_write_.load(std::memory_order_relaxed);
    const size_t r = rx_read_.load(std::memory_order_acquire);
    const size_t free_space = kRxRingWords - (w - r);
    const size_t n = count < free_space ? count : free_space;
    for (size_t i = 0; i < n; i++)
        rx_ring_[(w + i) & (kRxRingWords - 1)] = words[i];
    rx_write_.store(w + n, std::memory_order_release);
    rx_words_in_.fetch_add(n, std::memory_order_relaxed);
    if (n != count) rx_overruns_.fetch_add(count - n, std::memory_order_relaxed);
}

size_t SsiDma::rxWordsAvailable() const {
    const size_t w = rx_write_.load(std::memory_order_acquire);
    const size_t r = rx_read_.load(std::memory_order_relaxed);
    return w - r;
}

bool SsiDma::rxPopWord(uint32_t* out) {
    const size_t r = rx_read_.load(std::memory_order_relaxed);
    const size_t w = rx_write_.load(std::memory_order_acquire);
    if (r == w) return false;
    *out = rx_ring_[r & (kRxRingWords - 1)];
    rx_read_.store(r + 1, std::memory_order_release);
    rx_words_out_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

// The receive channel: THE WORDS ARRIVE FROM THE HOST's RING **AND **ARE
// WRITTEN **INTO **THE **GUEST's MEMORY.
//
// **THE **UPSTREAM **LEAVES **THE **DESTINATION **UNTOUCHED**
// (emu/ssi.py:492-501: "with no peer the destination is left untouched") -
// **BECAUSE **THE **UPSTREAM **HAS **NO **AUDIO's INPUT **AT **ALL**.
// **THE **NATIVE **HAS **ONE **NOW** (PHASE M4, **THE **VST3's **AUDIO
// **IN**) - **=>** **THE **DESTINATION **IS **WRITTEN**.
//
// **THE **FORMAT: **THE **DMA **MOVES **32-bit's WORDS **FROM **THE **SSI's
// **PERIPHERAL **TO **THE **GUEST's MEMORY** (THE **RX's **TCD: **THE
// **SADDR **IS **THE **PERIPHERAL 0xFC0C8008, **THE **DOFF **IS **+4** -
// **ONE **WORD **PER **BEAT**). **THE **WORD **IS **THE **24-bit's SAMPLE
// **SHIFTED **LEFT **BY **8** (THE **NATIVE's TX's PATH, **BIT-EXACT
// **AGAINST **THE **ORACLE**: **THE **PCM **TAKES **BITS **23..8**).
//
// **THE **SILENT's FALLBACK: **IF **THE **RING **IS **EMPTY**, **THE
// **DESTINATION **IS **LEFT **UNTOUCHED** (THE **UPSTREAM's **BEHAVIOUR**)
// - **=>** **THE **CRC's GATE (THE **GOLDEN) **STAYS **100% **INTACT**
// (**THE **GOLDEN **HAS **NO **AUDIO's INPUT**).
void SsiDma::runMinorRx(Core& core) {
    const uint64_t tcd = kTcdBase + 52 * 0x20;
    uint8_t raw[32] = {0};
    if (!core.read(tcd, raw, 32)) return;
    const uint16_t citer_raw = be16(raw + kCiter);
    const uint16_t biter_raw = be16(raw + kBiter);
    if (citer_raw & 0x8000 || biter_raw & 0x8000) return;
    const uint32_t citer = citer_raw & 0x7FFF;
    if (!citer) return;
    const uint16_t attr = be16(raw + kAttr);
    const uint32_t src_size = 1u << (attr & 0x7);
    const uint32_t dst_size = 1u << ((attr >> 8) & 0x7);
    if (src_size != 4 || dst_size != 4) return;
    const uint32_t nbytes = be32(raw + kNbytes);
    if (!nbytes || (nbytes % src_size)) return;
    uint32_t source = be32(raw + kSaddr);
    uint32_t dest = be32(raw + kDaddr);
    const int16_t soff = (int16_t)be16(raw + kSoff);
    const int16_t doff = (int16_t)be16(raw + kDoff);
    // THE **WORDS **GO **INTO **THE **GUEST's MEMORY **AT **THE
    // **DESTINATION** - **THE **BEAT's LOOP **WRITES **THEM** (THE
    // **DESTINATION **ADVANCES **BY **doff** **PER **BEAT**).
    //
    // **THE **POINTER's ADVANCE **IS **THE **UPSTREAM's **OWN** (THE
    // **SOURCE **AND **THE **DESTINATION **MOVE **BY **THE **OFFSETS**).
    // **THE **WRITE **IS **THE **NATIVE's **ADDITION** (PHASE M4).
    const uint32_t beats = nbytes / src_size;
    // eDMA order: each beat transfers at the CURRENT address, then advances
    // (the TX path above does the same, cf_periph.cpp:944-950). The earlier
    // code advanced first: it skipped the buffer's first word (a stale sample
    // every major loop - the single-sample spikes measured at 64-frame
    // boundaries) and wrote the last word one past the buffer's end.
    for (uint32_t beat = 0; beat < beats; beat++) {
        const uint32_t at = dest;
        source = (uint32_t)(source + soff);
        dest = (uint32_t)(dest + doff);
        // THE **WORD **FROM **THE **HOST's RING** (THE **SILENT's FALLBACK:
        // **THE **RING **EMPTY **=>** **THE **DESTINATION **IS **LEFT
        // **UNTOUCHED**, **EXACTLY **AS **THE **UPSTREAM**).
        uint32_t word = 0;
        if (rxPopWord(&word)) {
            // THE **WORD **AS **THE **GUEST **SEES **IT: **THE **24-bit's
            // **SAMPLE **SHIFTED **LEFT **BY **8** (THE **DMA **MOVES
            // **32-bit's WORDS**).
            //
            // **THE **GUEST **IS **BIG-ENDIAN** (THE **SSI's WORDS **ARE
            // **BIG-ENDIAN** - **THE **TX's PATH: **THE **CAPTURE's BYTES
            // **ARE **THE **DMA's RAW's BYTES**, **=>** **THE **GUEST's
            // **MEMORY **HOLDS **THE **WORDS **BIG-ENDIAN**). **=>** **THE
            // **WORD **IS **WRITTEN **IN **BIG-ENDIAN's ORDER** (**THE
            // **CORE's WRITE **IS **A **RAW's BYTE's COPY**).
            const uint8_t be[4] = {
                (uint8_t)(word >> 24), (uint8_t)(word >> 16),
                (uint8_t)(word >> 8),  (uint8_t)word};
            core.write(at, be, 4);
        }
    }
    put32(raw + kSaddr, source);
    put32(raw + kDaddr, dest);
    put16(raw + kCiter, (uint16_t)(citer - 1));
    core.write(tcd, raw, 32);

    if (citer > 1) return;
    const uint16_t csr = be16(raw + kCsr);
    const int32_t slast = (int32_t)be32(raw + kSlast);
    source = (uint32_t)(source + slast);
    put32(raw + kSaddr, source);
    if (csr & kCsrEsg) {
        const uint32_t pointer = be32(raw + kDlast);
        if (pointer & 0x1F) return;
        uint8_t next_tcd[32] = {0};
        if (!core.read(pointer, next_tcd, 32)) return;
        core.write(tcd, next_tcd, 32);
    } else {
        const int32_t dlast = (int32_t)be32(raw + kDlast);
        dest = (uint32_t)(dest + dlast);
        put32(raw + kDaddr, dest);
        put16(raw + kCiter, biter_raw);
        core.write(tcd, raw, 32);
    }
}

void SsiDma::service(Core& core, uint64_t done) {
    if (!enabled_tx_ && !enabled_rx_) return;
    const double period = (double)per_num_ / (double)per_den_;
    // The batch (the upstream's service, emu/ssi.py:340-358): the due
    // requests run IN BULK, and the clock advances by the whole batch.
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT THE BATCH: the step was one
    // frame-period long (1333 instructions), so the service boundary landed
    // inside the render (about 26000 instructions), and the transmit
    // interrupt was raised there - at the render's IPL 5, not at the main
    // context's IPL 0 - and the forced vector's gate refused it. 611 of
    // the 3117 renders were lost that way. The upstream's batch spans 32
    // requests (about 42600 instructions), so the render fits inside one
    // step and the boundary never lands inside it.
    if (due_ == 0) {
        due_ = framesToEvent();
    }
    // The upstream's due test (emu/ssi.py:344-350): "due = done >=
    // self._deadline_ceil()" - the batch runs when its LAST request is
    // due, so the clock advances by the whole batch and the next batch's
    // deadline is a whole half-buffer away.
    // EXACT, THE UPSTREAM'S OWN DUE's TEST (emu/ssi.py:344-345): "due =
    // done >= self._deadline_ceil()" - THE CEILING OF THE EXACT DEADLINE.
    const int64_t last = next_num_ + per_num_ * (int64_t)(due_ - 1);
    if ((int64_t)done >= ceilDiv(last, per_den_)) {
        const uint32_t n = due_;
        due_ = 0;
        // THE CADENCE's INSTRUMENT.
        services_++;
        if (last_done_) {
            const uint64_t d = done - last_done_;
            if (d != 1333 && d != 1334) delta_bad_++;
        }
        last_done_ = done;
        // THE WINDOW DUMP (CF_WIN_DUMP): THE SHARED WINDOW AT
        // EVERY BATCH - THE DSP's RENDER OUTPUT (+0x3A0) AND THE
        // MAIN CPU's PARAMETERS (+0). THE TWO ENGINES' WINDOWS
        // ARE AT THE SAME ADDRESS (0x10000000), SO THE DUMPS CAN
        // BE COMPARED BYTE FOR BYTE - AND THE FIRST DIFFERING
        // BYTE SAYS WHETHER THE DIVERGENCE IS IN THE DSP's OUTPUT
        // OR IN THE MAIN CPU's PARAMETERS.
        {
            static FILE* wf = nullptr;
            if (!wf) {
                const char* wpp = CF_ENV("CF_WIN_DUMP");
                if (wpp) wf = fopen(wpp, "wb");
            }
            if (wf) {
                uint8_t wbuf[0x7A0];
                memset(wbuf, 0, sizeof(wbuf));
                core_.read(0x10000000, wbuf, sizeof(wbuf));
                fwrite(wbuf, 1, sizeof(wbuf), wf);
            }
            // THE TX's RING's DUMP (CF_TX_RING): **BOTH HALVES** (THE
            // SSI's SADDR ALTERNATES BETWEEN 0x80001A00 AND 0x80001B00 -
            // **THE **DOUBLE's BUFFER**), 1,024 BYTES PER WINDOW's DUMP,
            // **SO **THE **TWO's ENGINES' RINGS **CAN **BE **COMPARED **AT
            // **THE **SAME's MOMENTS** (THE **BYTE's SEARCH's ALIGNMENT).
            if (const char* rp = CF_ENV("CF_TX_RING")) {
                static FILE* rf = nullptr;
                if (!rf) rf = fopen(rp, "wb");
                if (rf) {
                    uint8_t rb[1024] = {0};
                    core_.read(0x80001A00, rb, 512);
                    core_.read(0x80001B00, rb + 512, 512);
                    fwrite(rb, 1, 1024, rf);
                    // THE **SSI's TX's DESCRIPTOR** (THE CHANNEL 54: **THE
                    // TCD's BASE 0xFC045000 **+ **54 **× **0x20 =
                    // **0xFC0456C0**) - **THE **SADDR **(+0x00) **AND **THE
                    // CITER (+0x14) **ARE **THE **CONSUME's POINTER **AND
                    // **THE **REMAINING's COUNT** - **=> **THE **PHASE's
                    // DELTA, **DIRECTLY **IN **BYTES.**
                    uint8_t tcd[32] = {0};
                    if (core_.read(0xFC0456C0, tcd, 32)) fwrite(tcd, 1, 32, rf);
                }
            }
        }

        // THE BATCH LOG (the user's instrument): the first ten batches
        // after t > 100 ms, with the descriptor's state, the RAW SLAST,
        // and the two halves' contents at the moment of the SSI's read.
        //
        // CF_SSI_LOG: THE SAME LOG FROM THE FIRST BATCH ON - THE EARLY
        // BATCHES ARE WHERE THE PHASE QUESTION LIVES (WHICH HALF DOES
        // THE READ SEE, AND WHEN), SO A GATE AT 100 ms HIDES IT.
        // CF_SSI_FROM / CF_SSI_N: THE WINDOW (THE DONE AND THE COUNT) - SO
        // THE LOG CAN BE TAKEN OVER THE AUDIO'S OWN REGION.
        {
            const char* from_env = CF_ENV("CF_SSI_FROM");
            const uint64_t from = from_env ? strtoull(from_env, nullptr, 0)
                                            : 6400000ULL;
            const char* n_env = CF_ENV("CF_SSI_N");
            const uint64_t max_b = n_env ? strtoull(n_env, nullptr, 0) : 10ULL;
            if ((state_ ? state_->main_instructions : 0) >= from) {
            static uint64_t n_b = 0;
            if (n_b < max_b) {
                n_b++;
                uint8_t raw2[32] = {0};
                core_.read(kTcdBase + 54 * 0x20, raw2, 32);
                const uint32_t saddr = be32(raw2 + kSaddr);
                const uint32_t slast = be32(raw2 + kSlast);
                const uint32_t citer2 = be16(raw2 + kCiter) & 0x7FFF;
                const uint32_t biter2 = be16(raw2 + kBiter) & 0x7FFF;
                auto nz = [this](uint64_t addr) -> uint32_t {
                    uint8_t buf[256] = {0};
                    uint32_t c = 0;
                    if (core_.read(addr, buf, 256)) {
                        for (uint32_t i = 0; i < 256; i++) if (buf[i]) c++;
                    }
                    return c;
                };
                // THE READ'S OWN WINDOW: THE 256 BYTES THE DMA IS ABOUT TO
                // MOVE. THE TWO HALVES' COUNTS ARE NOT ENOUGH - THE
                // QUESTION IS WHAT THE READ SEES, NOT WHAT THE RING HOLDS.
                uint8_t win[256] = {0};
                uint32_t nz_win = 0;
                if (core_.read(saddr, win, 256)) {
                    for (uint32_t i = 0; i < 256; i++) if (win[i]) nz_win++;
                }
                DIAG_PRINTF(state_ && state_->diagnostic_mode, "[ssi] the batch %llu: the done %llu the SADDR "
                       "0x%08X the CITER %u the BITER %u the SLAST %d "
                       "(0x%08X) the first half 0x80001900 %u/256 the second "
                       "half 0x80001A00 %u/256 the read at 0x%08X the read's "
                       "256 bytes' non-zero %u the CRC %08X\n",
                       (unsigned long long)n_b, (unsigned long long)done,
                       (unsigned)saddr, (unsigned)citer2, (unsigned)biter2,
                       (int)(int32_t)slast, (unsigned)(saddr + slast),
                       (unsigned)nz(0x80001900), (unsigned)nz(0x80001A00),
                       (unsigned)saddr, (unsigned)nz_win,
                       (unsigned)tx_crc32_);
            }
            }
        }
        // THE A/B TOGGLE (CF_SSI_UNBATCHED): the upstream's batch runs
        // all 32 minors at once (emu/ssi.py:360-423); 60e284b ran ONE
        // minor per step. The toggle restores the old behaviour so the
        // batching can be measured on its own - and it is the MEASUREMENT
        // that found the silence (see the STATE anchor).
        const bool unbatched = CF_ENV("CF_SSI_UNBATCHED") != nullptr;
        const uint32_t run = unbatched ? 1u : n;
        for (uint32_t i = 0; i < run; i++) {
            requests_++;
            captures_++;
            if (done < 3200000ULL) captures_early_++;
            if (enabled_rx_) runMinorRx(core);
        }
        // **THE TRANSMIT's BATCH, ONCE** (the upstream's BULK's PATH). THE
        // NATIVE USED TO RUN n PER-MINOR's LOOPS - THE UPSTREAM's
        // FALLBACK's PATH, WHICH THE ORACLE NEVER TAKES.
        if (enabled_tx_) {
            if (unbatched) {
                runMinor(core);
            } else {
                runBatch(core, n);
            }
        }
        // EXACT: next_ += period * n, THEN THE UPSTREAM'S CLAMP (emu/ssi.py:
        // 354-355): "if self.next <= done: self.next = Fraction(done) +
        // self.period".
        next_num_ += per_num_ * (int64_t)n;
        if (next_num_ <= (int64_t)done * per_den_) {
            // THE CLAMP: THE DEADLINE FELL BEHIND, SO IT IS RESET - AND THE
            // GAP (IN FRAMES) IS LOST.
            clamp_hits_++;
            dropped_ += (double)((int64_t)done * per_den_ - next_num_) /
                       (double)per_num_;
            next_num_ = (int64_t)done * per_den_ + per_num_;
        }
    }
    // The completion interrupt: the transmit channel's vector (174 on the
    // Digitone mk1). It is delivered only when the CPU's mask allows its
    // level (emu/ssi.py:531-550).
    //
    if (!int_asserted_ || int_delivered_) return;
    InterruptController intc;
    const int lvl = intc.level(core, 174);
    if (lvl < 0) return;
    const uint32_t sr = core.reg(UC_M68K_REG_SR);
    if (((sr >> 8) & 0x07) >= (uint32_t)lvl) return;
    // THE RENDER WINDOW (the upstream's render_holds, emu/pit.py:146-161):
    // "True only while emu/ssi.py has a render window open whose level is
    // at least `level`: the render holds the IPL there until its rte, and
    // the SSI's hook on that rte ends the step, so the tick is offered at
    // the first boundary after the mask drops".
    //
    // MEASURED IN THE NATIVE ENGINE WITHOUT THIS: the step boundary
    // landed inside the render, so the transmit interrupt was raised
    // there - at IPL 5, not at the main context's IPL 0 - and the forced
    // vector's gate (the upstream's: the SAVED sr in the frame the pending
    // rte is about to pop) then refused it: the saved IPL 5 against the
    // force's level 5. 1748 of the 3117 renders were lost, while the
    // upstream delivers one per interrupt (390 of 390).
    if (render_level_ > 0 && (uint32_t)render_level_ >= (uint32_t)lvl &&
        done - render_since_ <= 200000) {
        // The window holds this source: it waits for the render's end.
        // The upstream's render_holds sets the waiting flag AND asks the
        // hook to end that step (emu/pit.py:154-155: "Saying True also
        // asks the hook to end that step").
        requestStepEnd();
        return;
    }
    {
        static uint64_t n_tx = 0;
        static uint64_t hist[8] = {0};
        n_tx++;
        const uint32_t ipl = (core.reg(UC_M68K_REG_SR) >> 8) & 0x07;
        hist[ipl & 7]++;
        // THE IPL-5 PROBE: the first ten transmit raises that land
        // inside the render, with the PC and the live SR. That tells
        // whether the render handler (0x4009D120) is genuinely running
        // for more than one batch, and at which PC - or whether the IPL
        // 5 is a LEAK on the return.
        if (ipl == 5 && CF_ENV("CF_TRACE_IPL5")) {
            static uint64_t n_ipl5 = 0;
            n_ipl5++;
            if (n_ipl5 <= 10) {
                printf("[ssi] the tx's raise at the IPL 5 #%llu: the PC "
                       "0x%08X the live SR %04X the A7 %08X the done %llu\n",
                       (unsigned long long)n_ipl5, (unsigned)core.pc(),
                       (unsigned)(core.reg(UC_M68K_REG_SR) & 0xFFFF),
                       (unsigned)core.reg(UC_M68K_REG_A7),
                       (unsigned long long)done);
            }
        }
        // THE IPL HISTOGRAM, EVERY RAISE (the user's measurement): the
        // previous print was every 500 raises and there are fewer - so it
        // NEVER PRINTED. THE INSTRUMENT THAT CANNOT BE SILENT.
        if (CF_ENV("CF_IPL_HIST")) {
            printf("[ssi] the tx's raise %llu: the IPL %u | the hist 0 %llu "
                   "1 %llu 2 %llu 3 %llu 4 %llu 5 %llu 6 %llu 7\n",
                   (unsigned long long)n_tx, (unsigned)ipl,
                   (unsigned long long)hist[0], (unsigned long long)hist[1],
                   (unsigned long long)hist[2], (unsigned long long)hist[3],
                   (unsigned long long)hist[4], (unsigned long long)hist[5],
                   (unsigned long long)hist[6], (unsigned long long)hist[7]);
        }
        if (diagnostic_ && n_tx % 500 == 0) {
            printf("[ssi] the tx's raises %llu: the IPL 0 %llu 1 %llu 2 %llu "
                   "3 %llu 4 %llu 5 %llu 6 %llu 7\n",
                   (unsigned long long)n_tx,
                   (unsigned long long)hist[0], (unsigned long long)hist[1],
                   (unsigned long long)hist[2], (unsigned long long)hist[3],
                   (unsigned long long)hist[4], (unsigned long long)hist[5],
                   (unsigned long long)hist[6], (unsigned long long)hist[7]);
        }
    }
    if (core.raiseVector(174, lvl)) {
        int_delivered_ = true;
        // THE UPSTREAM (emu/ssi.py:540-541) SETS **int50_delivered = True**
        // AND **NOTHING ELSE** - THE ASSERT STAYS TRUE UNTIL THE GUEST's
        // OWN CINT's WRITE (the upstream's _on_cint, emu/ssi.py:562-564)
        // CLEARS BOTH:
        //   if size == 1 and (value & 0x40 or (value & 0x3F) == tx_chan):
        //       self.int50_asserted = False
        //       self.int50_delivered = False
        //
        // THE NATIVE CLEARED int_asserted_ HERE INSTEAD - SO A PENDING
        // ASSERT THAT THE GUEST'S CINT's WRITE SHOULD HAVE DROPPED WAS
        // STILL DELIVERED - AN EXTRA TRANSMIT INTERRUPT, AND SO AN EXTRA
        // RENDER.
        vectors_++;
        if (state_) state_->ssi_tx_raises++;
        // The render window opens here (the upstream's
        // _deliver_vector170, emu/ssi.py:540-551): "The transmit ISR runs
        // above the render's level and ends in the hooked rte, where the
        // render is taken without the IPL dropping below its level. So the
        // render window opens here: what waits at or below the render's
        // level waits until the render returns".
        //
        // The render's own level is the forced vector's (191) level, read
        // the upstream's way: the programmed level, ignoring the mask
        // (INTFRCH requests explicitly bypass the INTC mask registers).
        InterruptController ictl;
        // respect_mask=False: the forced source explicitly bypasses the
        // INTC mask registers (the upstream's interrupt_level with
        // respect_mask=False, emu/ssi.py:546).
        const int render = ictl.levelUnmasked(core, 191);
        if (render >= 0 && render <= lvl) {
            openRenderWindow(render, done);
        }
    }
}

// THE IDLE's SPIN's STAND-IN (THE UPSTREAM'S `do_halt`, emu/longrun.py:
// 476-496) - **THE SCAN AND THE HOOK.**
bool IdleSpin::install() {
    // THE MAIN OS's IMAGE, IN THE LIVE MEMORY (THE UPSTREAM SCANS THE
    // SECTION FILE; THE NATIVE'S IMAGE IS A PAGE CONTAINER, SO THE LIVE
    // MEMORY IS THE SAME BYTES - **MEASURED: THE SCAN YIELDS THE **SAME
    // 16 SPINS**, IN THE SAME ORDER).
    std::vector<uint8_t> buf(kMainOsSize);
    if (!core_.read(kMainOsLoad, buf.data(), kMainOsSize)) {
        return false;
    }
    for (uint64_t o = 0; o + 1 < kMainOsSize; o += 2) {
        if (buf[o] != 0x60 || buf[o + 1] != 0xFE) continue;
        const uint64_t addr = kMainOsLoad + o;
        spins_.push_back(addr);
        if (!core_.installCodeHook(addr, addr, spin_hook, this)) return false;
    }
    return !spins_.empty();
}

// THE SPIN's PASS: **THE UPSTREAM'S EXACT RULE.**
//
// THE **FAST's IDLE (THE **UPSTREAM's `fast_idle`** - **THE **M5's
// **SECOND's LEVER**): **THE UPSTREAM's `do_halt` (emu/longrun.py:476-496)
// **ENDS **THE **STEP **THE **MOMENT **THE **CPU **REACHES **THE **SPIN** -
// **THE **REST **OF **THE **STEP **WOULD **BE **SPENT **SPINNING **THERE**.
//
// THE **UPSTREAM's EXACT's WORDS:
//   "The CPU is parked in an idle spin: end the step at the next block and
//    count the `blocks` it would have spun as run (see fast_idle)."
//
// **=>** **THE **STEP **IS **ENDED **AT **THE **SPIN** (**THE **HOST's CPU
// **IS **NOT **SPENT **SPINNING**), **AND **THE **SPUN's BLOCKS **ARE
// **COUNTED **AS **RUN** (**SO **THE **CLOCK **JUMPS **STRAIGHT **TO **THE
// **NEXT's DEADLINE** - **THE **UPSTREAM's **`pits.now = base + done`**).
//
// **THE **COUNTED's GATE **MUST **NOT **USE **THIS** (THE **GATE **IS **THE
// **BIT-EXACT's PATH** - **THE **UPSTREAM's **COUNTED's MODE **SPINS **THE
// **REAL's 20,000 **PASSES **AND **THEN **YIELDS**).
void IdleSpin::spin_hook(uc_engine*, uint64_t, uint32_t, void* ud) {
    IdleSpin* self = static_cast<IdleSpin*>(ud);
    // THE **FAST's IDLE (THE **LIVe's MODE**): **STOP **THE **STEP **AT **THE
    // **SPIN** - **THE **HOST's CPU **IS **NOT **SPENT **HERE**.
    if (self->fast_idle_) {
        self->fast_stops_++;
        // THE eDMA's TX's DELIVERY (THE UPSTREAM'S ORDER: **THE **DELIVERY
        // **FIRST**, **THEN **THE **RESCHEDULE**).
        if (self->tx_deliver_) self->tx_deliver_();
        // THE **SPUN's BLOCKS **ARE **COUNTED **AS **RUN** (THE UPSTREAM's
        // **`stepper.idle_skip(skip)`**, emu/longrun.py:927) - **THIS **IS
        // **THE **"JUMP **THE **CLOCK **STRAIGHT **TO **THE **NEXT's
        // **DEADLINE**"**: **THE **CLOCK **JUMPS **BY **THE **WHOLE's
        // **BUDGET** (THE **STEP **WAS **THE **DEADLINE**), **NOT **BY **THE
        // **ONE's BLOCK **THAT **ACTUALLY **RAN**.
        //
        // **WITHOUT **THIS **THE **CLOCK **CRAWLED** (MEASURED: **THE
        // **BUDGET's LEFT **1010 **AND **THE **BLOCKS **1** - **THE **CLOCK
        // **MOVED **3.87 **INSTRUCTIONS **PER **STEP **INSTEAD **OF **THE
        // **DEADLINE's **THOUSANDS** - **AND **THE **RUN **PRODUCED **2,528
        // **FRAMES **INSTEAD **OF **100,800**).
        const int64_t skip = self->core_.budgetLeft();
        if (skip > 0) {
            self->core_.setBudgetBlocks(self->core_.budgetBlocks() + skip);
        }
        // THE **STEP's END: **THE **UPSTREAM's **`stepper.left = 0`** (THE
        // **ENGINE **STOPS **AT **THE **NEXT's BLOCK's BOUNDARY**).
        self->core_.setBudgetLeft(0);
        self->core_.stopEmulation();
        return;
    }
    const uint64_t before = self->passes_ / kIdleYield;
    self->passes_++;
    // THE eDMA's TX's DELIVERY, ON EVERY PASS (THE UPSTREAM'S
    // `if tx is not None: tx.deliver()`).
    if (self->tx_deliver_) self->tx_deliver_();
    if (self->passes_ / kIdleYield != before) {
        self->yields_++;
        // THE RTOS's RESCHEDULE (THE VECTOR 32) - **NO LEVEL**, SO THE IPL
        // IS LEFT ALONE (THE UPSTREAM'S raise_vector(32) WITH level=None:
        // "level=None marks a synchronous trap, which sets S but leaves
        // the IPL mask alone").
        self->core_.raiseVector(32, -1, false);
    }
}

// ---------------------------------------------------------------------------
// ForcedIrqs (emu/intfrc.py)
// ---------------------------------------------------------------------------

static void forced_hook(uc_engine*, uc_mem_type, uint64_t address, int size,
                        int64_t value, void* user_data) {
    if (auto* self = static_cast<ForcedIrqs*>(user_data)) self->onWrite(address, size, value);
}

uint64_t ForcedIrqs::forcedFrom(const uint8_t r[8]) const {
    const uint32_t hi = be32(r), lo = be32(r + 4);
    return (((uint64_t)hi << 32) | lo) & mask_;     // bit s = source s
}

bool ForcedIrqs::install() {
    if (!core_.raw()) return false;
    if (!core_.installWriteHook(intfrch(), intfrch() + 7, UC_HOOK_MEM_WRITE,
                                (void*)forced_hook, this))
        return false;
    // A snapshot taken with a source already forced delivers it.
    uint8_t r[8] = {0};
    if (core_.read(intfrch(), r, 8)) asserted_ = forcedFrom(r);
    delivered_ = 0;
    return true;
}

void ForcedIrqs::onWrite(uint64_t address, int size, int64_t value) {
    // The hook runs before the store lands: merge it in by hand.
    uint8_t r[8] = {0};
    if (!core_.read(intfrch(), r, 8)) return;
    const uint64_t off = address - intfrch();
    for (int i = 0; i < size && off + i < 8; i++)
        r[off + i] = (uint8_t)((uint64_t)value >> (8 * (size - 1 - i)));
    const uint64_t now = forcedFrom(r);
    // A source cleared (the handler's ack) or newly set is re-armed.
    delivered_ &= now & asserted_;
    asserted_ = now;
}

int ForcedIrqs::icrLevel(int source) const {
    uint8_t icr = 0;
    if (!core_.read(base_ + 0x40 + (uint64_t)source, &icr, 1)) return -1;
    const int lvl = icr & 0x07;
    return lvl ? lvl : -1;
}

uint64_t ForcedIrqs::step(uint64_t done, uint64_t remaining) {
    const uint64_t waiting = asserted_ & ~delivered_;
    if (!waiting) return remaining;
    bool all_held = true;
    for (int s = 0; s < 64; s++) {
        if (!((waiting >> s) & 1)) continue;
        if (!timers_ || !timers_->renderHolds(done, icrLevel(s))) { all_held = false; break; }
    }
    if (all_held) return remaining;
    return remaining < kPendingStep ? remaining : kPendingStep;
}

bool ForcedIrqs::service(Core& core, uint64_t done) {
    (void)done;
    const uint64_t waiting = asserted_ & ~delivered_;
    if (!waiting) return false;
    int lvl_of[64];
    for (int s = 0; s < 64; s++) {
        lvl_of[s] = -2;
        if (!((waiting >> s) & 1)) continue;
        lvl_of[s] = icrLevel(s);
        // Level 0 never interrupts: retire this assertion rather than
        // cutting every step short while the bit stays set.
        if (lvl_of[s] < 0) delivered_ |= (1ull << s);
    }
    bool taken = false;
    // Highest level first; within a level the highest source number.
    for (int lvl = 7; lvl >= 1; lvl--) {
        for (int s = 63; s >= 0; s--) {
            if (lvl_of[s] != lvl) continue;
            const uint32_t ipl = (core.reg(UC_M68K_REG_SR) >> 8) & 0x07;
            if ((int)ipl >= lvl) continue;
            if (core.raiseVector((uint16_t)(first_vector_ + s), lvl)) {
                delivered_ |= (1ull << s);
                fired_[s]++;
                taken = true;
            }
        }
    }
    return taken;
}

}  // namespace cf
