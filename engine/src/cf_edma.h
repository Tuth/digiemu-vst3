// cf_edma.h - the eDMA's Set START Request register, and the software
// major loop.
//
// WHY THIS EXISTS
//
// The Digitone's audio handler starts its DSP transfers on eDMA channel
// 47 through SSRT (0xFC04401E), never through the CSR (the upstream's own
// note, emu/edma_sw.py:425-432): "so a bank watching only the CSRs never
// ran them and the handler spun on DONE for ever."
//
// The patched Unicorn's native eDMA watches the CSRs only
// (patches/unicorn-2.1.4-m68k-digikit-accel.patch:496 installs a write
// hook over the TCD array and a read hook over it - the control register
// at 0xFC04401E is outside that range). So the SSRT path has to be
// modelled here.
//
// The descriptor's layout is the ColdFire one, NOT the Kinetis one
// (emu/edma.py:56-63): SADDR at +0x00, ATTR at +0x04, SOFF at +0x06,
// NBYTES at +0x08, SLAST at +0x0C, DADDR at +0x10, CITER at +0x14,
// DOFF at +0x16, DLAST at +0x18, BITER at +0x1C, CSR at +0x1E.
//
// The major loop, as the hardware does it:
//   * CITER minor loops, each moving NBYTES from the source to the
//     destination, in beats of the source and destination sizes (the
//     ATTR's low three bits and its bits 8..10);
//   * the source advances by SOFF and the destination by DOFF, modulo the
//     rings the ATTR describes (the source's in bits 11..15, the
//     destination's in bits 3..7);
//   * at the major loop's end the source takes SLAST, the destination
//     takes DLAST (or the scatter-gather pointer), and CITER reloads
//     from BITER;
//   * the CSR: START and ACTIVE clear, DONE sets.
//
// This is written from the register layout and the hardware's rules, not
// copied from the upstream's Python or from the patch.
#pragma once

#include <cstdint>
#include <cstdio>

#include "cf_engine.h"
#include "cf_state.h"

namespace cf {

// The harness's clock, for the instruments (the eDMA's own hook has no
// access to the main loop's state).

// THE GUEST's INSTRUCTION's COUNT (THE MAIN's CORE): **THE **CLOCK's ROLE
// **IS **THE **SAME's **AS **g_now_ms** - **A **SHARED's TIME's BASE **THE
// **PERIPHERALS **AND **THE **INSTRUMENTS **READ, **NOT **THE **MACHINE's
// **PRIVATE's STATE.** (IT **WAS **A **HARNESS's GLOBAL **AND **THE
// **LIBRARY's FILES **LINKED **AGAINST **IT** - **THE **CLEAN's CLI
// **WOULD **NOT **HAVE **LINKED **AT **ALL**.)

extern int g_trace_ssrt;
extern int g_trace_force;

class DspLink;   // the render trigger, below

// THE eDMA's CHANNEL 35 - **THE UART8's TX** (the upstream's emu/edma.py).
//
// **WHY IT IS NOT OPTIONAL (THE UPSTREAM'S OWN COMMENT, emu/edma.py:1-45):
// "Boot stalls 88 frames into the intro animation, and not on a semaphore.
// 0x4000220c is the firmware's 'queue bytes for the console' routine, and it
// opens with a spin loop waiting for room in a 4096-byte ring at
// 0x4FE1B000 ... Nothing advanced that channel, so the ring never drained
// and the intro draw task span there forever at priority 7, STARVING EVERY
// OTHER TASK."**
//
// **THE MEASUREMENT THAT PROVED IT: THE UPSTREAM RAISES THE VECTOR 155 (THE
// CHANNEL-35's HANDLER AT 0x40001E7C) AT 9,496 - **AND THE NATIVE NEVER
// DID** - **AND THE UPSTREAM's VECTOR 155's ISR IS THE **BOOT ROM**'s
// DRAWING's WORK (0x40001B34 .. 0x400F97FE .. 0x4003B946 .. 0x4011700C),
// WHICH IS EXACTLY WHERE THE UPSTREAM's THIRD BOUNDARY LANDED (PC
// 0x40001A04, IPL 7) WHILE THE NATIVE's WAS STILL SPINNING AT
// 0x4008D3EC. **=> THE NATIVE's GUEST NEVER WOKE UP.****
//
// **THE UPSTREAM'S RULES (emu/edma.py):**
//   * THE SERQ (0xFC044018) WITH THE CHANNEL 35 (OR BIT 6 = THE "ALL") RUNS
//     THE MAJOR LOOP.
//   * THE COMPLETION's VECTOR (155) IS **QUEUED**, NOT RAISED IN THE
//     WRITE's HOOK ("The completion interrupt is queued rather than raised
//     inside the write hook ... changing PC from a Unicorn memory hook is
//     not reliable in any case").
//   * THE DELIVERY IS AT **THE WAIT_LOOP (0x4000221C)** - A CODE's HOOK -
//     AND ONLY WHEN THE IPL ALLOWS IT ("(SR & 0x0700) == 0x0700 -> return
//     False").
constexpr int kTxChan = 35;
constexpr uint16_t kTxVector = 155;
constexpr uint64_t kSerq = 0xFC044018;
// THE UART8's TX's FREE-SPACE's LOOP - **THE PROFILE's RESOLVED's
// SYMBOL `uart8_tx_wait` (emu/symbols.py:1146), **MEASURED AT **0x40002644**
// FOR THE DIGITONE. **THE UPSTREAM'S DEFAULT (0x4000221C) IS **THE
// DIGITAKT's**, AND THE UPSTREAM's OWN COMMENT SAYS SO: "emu/serial.py
// hardcoded Digitakt's 0x4094CD84 ... On Digitone they read 0xFFFFFFFF".**
constexpr uint64_t kTxWaitLoop = 0x40002644;
// M12b: the wait loop is found per build, as the upstream does
// (emu/symbols.py `uart8_tx_wait`: Sig H(32, '2-5,10-13,16-19',
// '25:04547436')) - the head of the loop that reads channel 35's
// CITER/BITER, its three globals-block operands masked. Exactly one
// match, or none (Model:Cycles/Samples 1.13: none - the upstream then
// installs no delivery hook either). Measured, the same as the
// upstream's resolver: Digitone 1.44 0x40002644, Digitakt 1.53/1.54
// 0x400024D0. (kTxWaitLoop above was Digitone's, used for every build:
// on a Digitakt the queued completions were never delivered, so once
// the console ring filled the logging task span forever.)
bool findTxWait(const uint8_t* main_os, size_t size, uint32_t load,
                uint32_t* out, int* matches = nullptr);

// The software-started eDMA channels: the SSRT register and the major
// loop.
class EdmaSsrt {
public:
    explicit EdmaSsrt(Core& core, EngineState* state)
        : core_(core), state_(state) {}

    // Install the hook over the Set START Request register.
    bool install();

    // The hook: the guest writes a channel number there.
    static void ssrt_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                          int size, int64_t value, void* user_data);

    // THE UART8's TX: THE SERQ's HOOK (THE CHANNEL 35's START) AND THE
    // DELIVERY's HOOK (THE WAIT_LOOP).
    static void serq_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                          int size, int64_t value, void* user_data);
    static void tx_wait_hook(uc_engine* uc, uint64_t address, uint32_t size,
                             void* user_data);

    // The channels this model drives. The ones another model drives are
    // excluded, so a transfer is not done twice.
    void setClaimed(uint64_t mask) { claimed_ = mask; }
    // M12b: the UART8 TX wait loop's address (findTxWait); 0 = no
    // delivery hook. Set before install().
    void setTxWait(uint32_t addr) { tx_wait_ = addr; }
    uint32_t txWait() const { return tx_wait_; }
    // M12b: the snapshot's queued completions (the image's DGTX trailer).
    void setTxPending(int n) { tx_pending_ = n; }

    // The link: when a transfer's destination lands inside the shared
    // window, the DSP's render is what the main CPU is waiting for
    // (the upstream's own rule, emu/dsplink.py:573-606).
    void setDspLink(DspLink* link) { link_ = link; }
    // THE **LIVE's MODE (THE **M5**): **THE **UPSTREAM's LIVE's MODE **WIRES
    // **THE **EARLY's TRIGGER** (emu/gui.py:835, **UNDER **`self.audio_live``)
    // - **THE **COUNTED's GATE **MUST **NOT** (THE **GATE **IS **THE
    // **BIT-EXACT's PATH**).
    void setLiveMode(bool on) { live_mode_ = on; }

    uint64_t transfers() const { return transfers_; }
    uint64_t bytesMoved() const { return bytes_; }
    uint64_t refused() const { return refused_; }
    // THE PER-CHANNEL COUNTERS.
    uint64_t channelTransfers(int ch) const {
        return (ch >= 0 && ch < 8) ? ch_transfers_[ch] : 0;
    }
    uint64_t channelBytes(int ch) const {
        return (ch >= 0 && ch < 8) ? ch_bytes_[ch] : 0;
    }
    uint32_t lastSource(int ch) const {
        return (ch >= 0 && ch < 8) ? last_source_[ch] : 0;
    }
    uint32_t lastDest(int ch) const {
        return (ch >= 0 && ch < 8) ? last_dest_[ch] : 0;
    }
    uint32_t lastNbytes(int ch) const {
        return (ch >= 0 && ch < 8) ? last_nbytes_[ch] : 0;
    }
    // The channels that ran, for the report.
    const uint64_t* perChannel() const { return per_channel_; }

    // THE UART8's TX (THE CHANNEL 35): THE QUEUED's COMPLETION's VECTOR.
    // **THE UPSTREAM QUEUES IT AND GIVES IT OVER AT THE WAIT_LOOP, ONLY
    // WHEN THE IPL ALLOWS (emu/edma.py's TxChannel.deliver).**
    bool txPending() const { return tx_pending_ > 0; }
    uint64_t txDelivered() const { return tx_delivered_; }
    // THE DELIVERY: THE IPL's GATE (THE UPSTREAM's EXACT RULE).
    // M12a: the run-time state (cf_save.h).
    template <class A> void stateIo(A& a) {
        a(transfers_); a(bytes_); a(ch_transfers_); a(ch_bytes_);
        a(last_source_); a(last_dest_); a(last_nbytes_); a(refused_);
        a(per_channel_); a(tx_pending_); a(tx_delivered_);
    }
    bool txDeliver();

private:
    // One major loop of a channel. False when the descriptor's shape is
    // not usable.
    bool transfer(int channel);
    // The descriptor's fields, read from the guest's memory.
    bool readTcd(int channel, uint8_t* raw);
    void writeTcd(int channel, const uint8_t* raw);

    Core& core_;
    // THE ENGINE's STATE (THE **CLOCK **AND **THE **COUNTERS**).
    EngineState* state_ = nullptr;
    DspLink* link_ = nullptr;
    bool live_mode_ = false;
    uint64_t claimed_ = 0;
    uint64_t transfers_ = 0;
    uint64_t bytes_ = 0;
    // THE PER-CHANNEL TRANSFER COUNTERS (the instrument for the "the
    // parameters arrive by the EDMA" question).
    uint64_t ch_transfers_[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint64_t ch_bytes_[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t last_source_[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t last_dest_[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t last_nbytes_[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint64_t refused_ = 0;
    uint64_t per_channel_[64] = {0};
    // THE UART8's TX's QUEUED's COMPLETION's VECTOR.
    int tx_pending_ = 0;
    uint32_t tx_wait_ = (uint32_t)kTxWaitLoop;
    uint64_t tx_delivered_ = 0;
};

}  // namespace cf
