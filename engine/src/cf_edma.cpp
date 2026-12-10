// cf_edma.cpp - the eDMA's Set START Request register, and the software
// major loop.
//
// The rules and the register layout are in cf_edma.h's header comment.
#include "cf_env.h"
#include "cf_edma.h"

#include <unicorn/unicorn.h>

#include <cstring>

#include "cf_dsp.h"

// THE MAIN CPU's INSTRUCTION's COUNTER (boot_harness.cpp:82 DEFINES IT
// AS extern "C") - IT IS THE TIMESTAMP OF EVERY HOST-SIDE EDMA's
// TRANSFER.

namespace cf {


namespace {

constexpr uint64_t kEdmaBase = 0xFC044000;
constexpr uint64_t kSsrt = kEdmaBase + 0x1E;   // the Set START Request byte
constexpr uint64_t kTcdBase = 0xFC045000;

// The shared dsplink window: the main CPU at 0x10000000, the DSP at
// 0x00000000, one buffer (emu/dsplink.py:89-90, 309, 325).
constexpr uint64_t kSharedWindow = 0x10000000;
constexpr uint64_t kSharedBytes = 0x20000;

// The channel the main CPU's render runs: the voices in, then the next
// block's parameters out (emu/dsplink.py:116, 554-566).
constexpr int kDmaChannel = 47;

// The descriptor's fields.
constexpr uint32_t kSaddr = 0x00, kAttr = 0x04, kSoff = 0x06;
constexpr uint32_t kNbytes = 0x08, kSlast = 0x0C;
constexpr uint32_t kDaddr = 0x10, kCiter = 0x14, kDoff = 0x16;
constexpr uint32_t kDlast = 0x18, kBiter = 0x1C, kCsr = 0x1E;

// The CSR's bits.
constexpr uint16_t kCsrStart = 0x0001;
constexpr uint16_t kCsrIntMajor = 0x0002;
constexpr uint16_t kCsrActive = 0x0040;
constexpr uint16_t kCsrDone = 0x0080;
constexpr uint16_t kCsrEsg = 0x0010;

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

// CITER's count: with ELINK (bit 15) the count is in bits 8:0, else in
// bits 14:0.
uint32_t countOf(uint16_t raw) {
    return (raw & 0x8000) ? (uint32_t)(raw & 0x01FF) : (uint32_t)(raw & 0x7FFF);
}

// The address with the ring's modulo applied: the address's high bits
// stay, the low bits wrap inside the ring.
uint32_t modAdd(uint32_t addr, int64_t delta, unsigned mod) {
    if (!mod) return (uint32_t)(addr + delta);
    const uint32_t mask = (mod >= 32) ? 0xFFFFFFFFu : ((1u << mod) - 1);
    return (addr & ~mask) | ((uint32_t)(addr + delta) & mask);
}

}  // namespace

// The SSRT hook: the guest writes a channel number there.
void EdmaSsrt::ssrt_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                          int size, int64_t value, void* user_data) {
    EdmaSsrt* self = static_cast<EdmaSsrt*>(user_data);
    if (!self) return;
    if (size != 1) return;
    const int64_t v = value & 0xFF;
    if (v & 0x40) return;                 // "every channel": nothing uses it
    const int channel = (int)(v & 0x3F);
    // The instrument: every SSRT write, and whether it was refused.
    if ((self->state_ ? self->state_->trace_ssrt : 0)) {
        // THE PC OF THE FIRING - **THE SSRT's WRITE'S PC AGAINST
        // v191's 0x400FBB02's PC DECIDES WHETHER THE COPY CARRIES THE
        // PHASE's **OLD** OR **NEW** VALUE.** THE TWO ARE IN THE SAME
        // v191's PASS; THE INSTRUCTION's ORDER IS THE WHOLE TIE-BREAK.
        const uint32_t _pc = self->core_.reg(UC_M68K_REG_PC);
        const int trace_n = self->state_ ? self->state_->trace_ssrt++ : 0;
        DIAG_PRINTF(self->state_ && self->state_->diagnostic_mode, "[edma] the SSRT write %d at %.3f ms the ins %llu the PC "
               "0x%08X: the channel %d%s\n",
               trace_n, (self->state_ ? self->state_->now_ms : 0.0),
               (unsigned long long)(self->state_ ? self->state_->main_instructions : 0), _pc, channel,
               ((self->claimed_ >> channel) & 1) ? " (claimed, refused)" : "");
    }
    if ((self->claimed_ >> channel) & 1) return;
    // THE **BARRIER (THE **UPSTREAM's `_before_dma`,
    // emu/dsplink.py:566-570): **THE **UPSTREAM **REGISTERS **IT **AS
    // **`bank.before_ssrt`** - **A **BEFORE's HOOK - **SO **IT **RUNS
    // **BEFORE **THE **TRANSFER**, **NOT **AFTER**. **THE **MAIN's CPU
    // **MUST **NOT **TOUCH **THE **SHARED's WINDOW **WHILE **THE
    // **RENDER **IS **IN **FLIGHT** (THE **RENDER **IS **THE **DSP's
    // **READER **AND **WRITER **OF **BOTH **THE **VOICES **AT **+0x3A0
    // **AND **THE **PARAMETERS **AT **+0**).
    if (channel == 47 && self->link_) {
        self->link_->waitForRender();
    }
    // The instrument: the SSRT start's time. The main CPU's channel 47
    // is the gate for the DSP's copy into the shared window, so the two
    // engines' SSRT timelines are directly comparable.
    if ((self->state_ ? self->state_->trace_ssrt : 0)) {
        const int trace_n = self->state_ ? self->state_->trace_ssrt++ : 0;
        DIAG_PRINTF(self->state_ && self->state_->diagnostic_mode,
                    "[edma] the SSRT start %d at %.3f ms: the channel %d\n",
                    trace_n, (self->state_ ? self->state_->now_ms : 0.0), channel);
    }
    self->transfer(channel);
    // THE **EARLY's TRIGGER (THE **UPSTREAM's `_after_dma`,
    // emu/dsplink.py:580-606) **IS **OFF**: **THE **UPSTREAM's
    // **`early` **FLAG **IS **SET **BY **`attach_dma`** (emu/dsplink.py:562)
    // **AND **`attach_dma` **IS **CALLED **FROM **ONE **PLACE **ONLY**
    // (emu/gui.py:835, **UNDER **self.audio_live**) - **SO **THE
    // **COUNTED's **ORACLE **NEVER **WIRES **THE **EARLY's PATH **AND
    // **`early` **IS **FALSE** (THE **UPSTREAM's `_after_dma` **RETURNS
    // **IMMEDIATELY **WHEN **NOT (self.early and self.booted)**).
    //
    // **MEASURED: **WITH **THE **EARLY's TRIGGER **ON, **THE **NATIVE's
    // **RENDER's COUNT **WAS **3,588 **TRIGGERS **+ **3,444
    // **PRESTARTED **= **7,032 **RENDERS **FOR **3,588 **EDGES** - **THE
    // **AUDIO's **PHASE **WAS **DOUBLE** - **THE **r = 0.0228's **SECOND's
    // **CAUSE**. **THE **PA4's EDGE **IS **THE **ONLY's TRIGGER** (THE
    // **UPSTREAM's `_on_pa4`).
    //
    // **THE **EARLY's TRIGGER **CAN **BE **RE-ENABLED **WITH **THE
    // **CF_DSP_EARLY's ENV** - **BUT **ONLY **AFTER **THE **THREADED's
    // **MODE **PASSES **THE **CRC's GATE** (THE **USER's **ORDER**).
    // THE **EARLY's TRIGGER (THE **UPSTREAM's `_after_dma`,
    // emu/dsplink.py:580-606) **IS **THE **PARAMS's IN** - **THE
    // **UPSTREAM's `_before_dma` **COMPUTES **THE **FLAG **FROM **THE
    // **TRANSFER's **DESTINATION**:
    //
    //   dst = channel._u32(0x10)                        # DADDR
    //   self._dma_params = WINDOW <= dst < WINDOW + self._page
    //
    // **=>** **THE **TRIGGER **FIRES **ONLY **WHEN **THE **TRANSFER
    // **WRITES **THE **WINDOW** (THE **PARAMS **IN) - **NOT **WHEN **IT
    // **READS **IT** (THE **VOICES's OUT**). **MEASURED: **THE **NATIVE's
    // **FIRST's VERSION **FIRED **ON **BOTH** - **=>** **6,592's RENDERS
    // **FOR **3,588's EDGES** - **=>** **THE **AUDIO's **PHASE **WAS
    // **DOUBLE** (THE **CRC **C874D9BF**).
    // THE **LIVE's MODE (THE **M5**): **THE **EARLY's TRIGGER **IS **ON** -
    // **THE **UPSTREAM's LIVE's MODE **IS **THE **ONE **THAT **WIRES
    // **`attach_dma`** (emu/gui.py:835, **UNDER **`self.audio_live`**) - **=>**
    // **THE **LIVE's MODE **GETS **THE **UPSTREAM's LIVE's BEHAVIOUR**,
    // **AND **THE **COUNTED's GATE **DOES **NOT** (THE **GATE **IS **THE
    // **BIT-EXACT's PATH**).
    const bool early_on = CF_ENV("CF_DSP_EARLY") || (self->live_mode_ && !CF_ENV("CF_NO_EARLY"));
    if (channel == 47 && self->link_ && early_on) {
        // THE **DESTINATION **IS **THE **WINDOW? (THE **UPSTREAM's
        // **`_dma_params`**)
        uint8_t tcdraw[32] = {0};
        uint32_t dest = 0;
        if (self->readTcd(channel, tcdraw)) dest = be32(tcdraw + kDaddr);
        if (dest >= kSharedWindow && dest < kSharedWindow + kSharedBytes) {
            self->link_->onParametersLanded();
        }
    }
}

bool EdmaSsrt::install() {
    if (!core_.installWriteHook(kSsrt, kSsrt, UC_HOOK_MEM_WRITE,
                                 (void*)ssrt_hook, this)) {
        return false;
    }
    // THE SERQ (THE UART8's TX's CHANNEL 35's START) - THE UPSTREAM'S
    // emu/edma.py's on_serq.
    if (!core_.installWriteHook(kSerq, kSerq, UC_HOOK_MEM_WRITE,
                                 (void*)serq_hook, this)) {
        return false;
    }
    // THE DELIVERY's POINT: THE WAIT_LOOP (0x4000221C) - THE UPSTREAM'S
    // `at(wait_loop, lambda uc, a, s, d: ch.deliver())` (emu/edma.py:173).
    if (!tx_wait_) return true;   // M12b: no wait loop in this build
    return core_.installCodeHook(tx_wait_, tx_wait_, tx_wait_hook, this);
}

bool findTxWait(const uint8_t* os, size_t size, uint32_t load, uint32_t* out,
                int* matches) {
    // the 32 bytes at the loop's head; -1 = a masked operand byte
    static const int kSig[32] = {
        0x24, 0x39, -1, -1, -1, -1, 0xD4, 0x80, 0x22, 0x79, -1, -1, -1, -1, 0x28, 0x39,
        -1, -1, -1, -1, 0x93, 0xC4, 0x32, 0x39, 0xFC, 0x04, 0x54, 0x74, 0x36, 0x39,
        0xFC, 0x04};
    int n = 0;
    uint32_t at = 0;
    for (size_t i = 0; i + 32 <= size; i += 2) {   // instructions are word-aligned
        bool ok = true;
        for (int k = 0; k < 32 && ok; k++)
            if (kSig[k] >= 0 && os[i + k] != (uint8_t)kSig[k]) ok = false;
        if (ok) { n++; at = load + (uint32_t)i; }
    }
    if (matches) *matches = n;
    if (n != 1) return false;
    *out = at;
    return true;
}

// THE SERQ's HOOK: THE CHANNEL 35's MAJOR LOOP, AND THE COMPLETION's
// VECTOR **QUEUED** (THE UPSTREAM'S EXACT RULE - "The completion
// interrupt is queued rather than raised inside the write hook").
void EdmaSsrt::serq_hook(uc_engine* uc, uc_mem_type type, uint64_t address,
                         int size, int64_t value, void* user_data) {
    EdmaSsrt* self = static_cast<EdmaSsrt*>(user_data);
    if (!self) return;
    if (size != 1) return;
    const int64_t v = value & 0xFF;
    // THE SERQ's WRITE - THE INSTRUMENT (CF_TXLOG).
    if (CF_ENV("CF_TXLOG")) {
        printf("[edma] the SERQ's WRITE %d the PC 0x%08X the now %.3f ms\n",
               (int)(v & 0xFF), self->core_.reg(UC_M68K_REG_PC), (self->state_ ? self->state_->now_ms : 0.0));
    }
    if (!(v & 0x40) && (int)(v & 0x3F) != kTxChan) return;
    if (self->transfer(kTxChan)) {
        // THE COMPLETION IS **QUEUED** - THE UPSTREAM'S TxChannel.run
        // DOES `self.pending += 1`.
        self->tx_pending_++;
    }
}

// THE DELIVERY: AT THE WAIT_LOOP, ONLY WHEN THE IPL ALLOWS.
void EdmaSsrt::tx_wait_hook(uc_engine* uc, uint64_t address, uint32_t size,
                             void* user_data) {
    EdmaSsrt* self = static_cast<EdmaSsrt*>(user_data);
    if (!self) return;
    if (CF_ENV("CF_TXLOG")) {
        static int n_wait = 0;
        if (n_wait < 6) {
            n_wait++;
            printf("[edma] the WAIT's LOOP's hit %d the pending %d the now "
                   "%.3f ms\n", n_wait, self->tx_pending_, (self->state_ ? self->state_->now_ms : 0.0));
        }
    }
    self->txDeliver();
}

// THE IPL's GATE (THE UPSTREAM'S EXACT RULE, emu/edma.py's
// TxChannel.deliver): "(SR & 0x0700) == 0x0700 -> return False".
bool EdmaSsrt::txDeliver() {
    if (tx_pending_ <= 0) return false;
    const uint32_t sr = core_.reg(UC_M68K_REG_SR);
    if ((sr & 0x0700) == 0x0700) return false;
    tx_pending_--;
    tx_delivered_++;
    // THE VECTOR's LEVEL: THE UPSTREAM'S raise_vector(self.vector) - **NO
    // LEVEL** - **SO THE UPSTREAM'S LEVEL-7 SLOT'S TRAMPOLINE RUNS AND THE
    // IPL GOES TO 7.** THE NATIVE'S raiseVector TAKES THE LEVEL - **SO THE
    // LEVEL 7 IS PASSED EXPLICITLY, WHICH IS THE SAME SLOT.**
    if (state_ && state_->trace_force) {
        DIAG_PRINTF(state_ && state_->diagnostic_mode,
                    "[edma] the TX's COMPLETION: the vector %u the IPL %u the now "
                    "%.3f ms\n", (unsigned)kTxVector, (sr >> 8) & 7,
                    state_ ? state_->now_ms : 0.0);
    }
    core_.raiseVector(kTxVector, 7, false);
    return true;
}

bool EdmaSsrt::readTcd(int channel, uint8_t* raw) {
    return core_.read(kTcdBase + (uint64_t)channel * 0x20, raw, 32);
}

void EdmaSsrt::writeTcd(int channel, const uint8_t* raw) {
    core_.write(kTcdBase + (uint64_t)channel * 0x20, raw, 32);
}

// One major loop of a channel.
bool EdmaSsrt::transfer(int channel) {
    uint8_t raw[32] = {0};
    if (!readTcd(channel, raw)) { refused_++; return false; }

    // THE PRE-TRANSFER's TCD (32 BYTES) - THE DESCRIPTOR IS UPDATED IN
    // PLACE BY THE TRANSFER, SO ONLY THE PRE-TRANSFER's READ IS
    // COMPARABLE WITH THE UPSTREAM's.
    if (channel == kDmaChannel) {
        static int n_pre = 0;
        n_pre++;
        if (n_pre <= 12) {
            DIAG_PRINTF(state_ && state_->diagnostic_mode, "[edma]   the PRE TCD:");
            for (int i = 0; i < 32; i++) DIAG_PRINTF(state_ && state_->diagnostic_mode, " %02X", raw[i]);
            printf("\n");
        }
    }
    // THE PER-TRANSFER's ACTUAL BYTES - THE CITER's DECODED COUNT
    // TIMES THE NBYTES. THIS IS THE DIRECT MEASUREMENT.
    if (channel == kDmaChannel) {
        static int n_b = 0;
        n_b++;
        if (n_b <= 12) {
            DIAG_PRINTF(state_ && state_->diagnostic_mode, "[edma]   the loops %u the nbytes %u the bytes %u\n",
                   countOf(be16(raw + kCiter)), be32(raw + kNbytes),
                   countOf(be16(raw + kCiter)) * be32(raw + kNbytes));
        }
    }
    const uint16_t citer_raw = be16(raw + kCiter);
    const uint16_t biter_raw = be16(raw + kBiter);
    const uint32_t citer = countOf(citer_raw);
    const uint32_t nbytes = be32(raw + kNbytes);
    const uint16_t attr = be16(raw + kAttr);
    const uint32_t ssize = 1u << (attr & 0x7);
    const uint32_t dsize = 1u << ((attr >> 8) & 0x7);
    if (!citer || !nbytes || (nbytes % ssize) || (nbytes % dsize)) {
        refused_++;
        return false;
    }
    const unsigned smod = (attr >> 11) & 0x1F;
    const unsigned dmod = (attr >> 3) & 0x1F;
    const int16_t soff = (int16_t)be16(raw + kSoff);
    const int16_t doff = (int16_t)be16(raw + kDoff);
    uint32_t source = be32(raw + kSaddr);
    uint32_t dest = be32(raw + kDaddr);
    // The destination as the firmware programmed it: the upstream's
    // _before_dma reads it before the transfer moves it
    // (emu/dsplink.py:577).
    const uint32_t dest0 = dest;
    const uint32_t source0 = source;

    // THE PER-CHANNEL COUNTERS: the transfer's source, its destination
    // and its size (the instrument for the "the parameters arrive by the
    // EDMA" question).
    if (channel >= 0 && channel < 8) {
        ch_transfers_[channel]++;
        last_source_[channel] = source0;
        last_dest_[channel] = dest0;
        last_nbytes_[channel] = nbytes;
    }
    // The buffer for the beats. The hardware's beats are at most four
    // bytes, but a minor loop can be longer, so it is moved in pieces.
    uint8_t piece[4096];
    for (uint32_t loop = 0; loop < citer; loop++) {
        uint32_t left = nbytes;
        while (left) {
            const uint32_t chunk = left < sizeof(piece) ? left
                                                         : (uint32_t)sizeof(piece);
            if (!core_.read(source, piece, chunk)) { refused_++; return false; }
            if (!core_.write(dest, piece, chunk)) { refused_++; return false; }
            bytes_ += chunk;
            if (channel >= 0 && channel < 8) ch_bytes_[channel] += chunk;
            // The pointers advance by the offsets, in the ring's modulo.
            source = modAdd(source, (int64_t)soff * (chunk / ssize), smod);
            dest = modAdd(dest, (int64_t)doff * (chunk / dsize), dmod);
            left -= chunk;
        }
    }

    // The major loop's end: the source takes SLAST, the destination takes
    // DLAST (or the scatter-gather pointer), and CITER reloads.
    const int32_t slast = (int32_t)be32(raw + kSlast);
    source = modAdd(source, slast, smod);
    put32(raw + kSaddr, source);
    const uint16_t csr = be16(raw + kCsr);
    if (csr & kCsrEsg) {
        const uint32_t pointer = be32(raw + kDlast);
        if (pointer & 0x1F) { refused_++; return false; }
        uint8_t next_tcd[32] = {0};
        if (!core_.read(pointer, next_tcd, 32)) { refused_++; return false; }
        writeTcd(channel, next_tcd);
    } else {
        const int32_t dlast = (int32_t)be32(raw + kDlast);
        dest = modAdd(dest, dlast, dmod);
        put32(raw + kDaddr, dest);
        put16(raw + kCiter, biter_raw);
        writeTcd(channel, raw);
    }
    // The CSR: START and ACTIVE clear, DONE sets. The rest comes from
    // the descriptor the chain ENDED on.
    uint8_t final[32] = {0};
    if (readTcd(channel, final)) {
        uint16_t final_csr = be16(final + kCsr);
        final_csr = (uint16_t)((final_csr & ~(kCsrStart | kCsrActive)) |
                                kCsrDone);
        put16(final + kCsr, final_csr);
        writeTcd(channel, final);
    }
    transfers_++;
    per_channel_[channel]++;

    // The transfer that carried the parameters. THE UPSTREAM DOES NOT
    // START A RENDER HERE: the early render (the "early" flag) is
    // attached only under live audio (emu/gui.py:820-845: "if dsp is
    // not None and self.audio_live: dsp.start_thread();
    // dsp.attach_dma(ev['edma_sw_bank'])"), and the upstream's own
    // _after_dma returns immediately when "self.early" is False
    // (emu/dsplink.py:584). Outside live audio the PA4 edge is the ONLY
    // source of the DSP's vector 96 (emu/dsplink.py:358-396) - 390
    // edges give 390 renders, one to one.
    //
    // MEASURED: with the DMA ALSO asking for a render, the native
    // engine's counters were 3000 PA4 edges + 1681 DMA requests ->
    // 1231 vector 96: the two sources shared one latch and swallowed
    // each other, and the first render even ran before the first DMA
    // transfer (its parameter hash CB119662 against the transfer's
    // 0EC5D616).
    if (channel == kDmaChannel) {
        // THE **EVENT's ORDER's INSTRUMENT (THE **BARRIER's **HOME): **THE
        // **CHANNEL-47's TRANSFER **WITH **ITS **SOURCE **AND **DEST** -
        // **THE **VOICES **OUT **OF **+0x3A0 **IS **WHERE **THE **MAIN's
        // **CPU **TOUCHES **THE **DSP's OUTPUT.
        if (CF_ENV("CF_EVENT_ORDER")) {
            static int n_ord = 0;
            n_ord++;
            if (n_ord <= 48) {
                printf("[ord] %llu the channel 47's transfer %d at %.3f ms the ins %llu "
                       "the renders done %llu: the source 0x%08X the dest 0x%08X the size %u\n",
                       (unsigned long long)(state_ ? ++state_->event_seq : 0),
                       n_ord, (state_ ? state_->now_ms : 0.0),
                       (unsigned long long)(state_ ? state_->main_instructions : 0),
                       (unsigned long long)(state_ ? state_->dsp_render_index : 0),
                       source0, dest0, nbytes);
                fflush(stdout);
            }
        }
        // The instrument: every channel-47 transfer with its source and
        // destination and the time. The upstream's contract
        // (emu/dsplink.py:556-560): the main CPU's render (vector 191)
        // runs channel 47 twice a block - the voices OUT of the shared
        // RAM (+0x3a0) and then the next block's parameters INTO it
        // (+0). The DSP's copy into the shared window waits for that.
        static int n_ch47 = 0;
        n_ch47++;
        if (n_ch47 <= 400) {
            // THE MAIN CPU's INSTRUCTION's COUNT AT THE TRANSFER's
            // INSTANT - **THE EDMA's TRANSFER IS A HOST-SIDE MEMCPY
            // (core_.read/core_.write), SO THIS IS THE MAIN's TIMESTAMP
            // OF THE COPY.**
            DIAG_PRINTF(state_ && state_->diagnostic_mode, "[edma] the channel 47's transfer %d at %.3f ms the "
                   "ins %llu: the source 0x%08X the dest 0x%08X the "
                   "size %u\n",
                   n_ch47, (state_ ? state_->now_ms : 0.0),
                   (unsigned long long)(state_ ? state_->main_instructions : 0), source0, dest0,
                   nbytes);
            // THE RAW TCD (32 BYTES) - THE TWO ENGINES READ THE SAME
            // DESCRIPTOR BUT THE UPSTREAM'S TCD_FMT IS 28 BYTES AND THE
            // NATIVE's FIELD's OFFSETS DIFFER. THE RAW BYTES SETTLE IT.
            {
                uint8_t tcdraw[32] = {0};
                if (core_.read(kTcdBase + (uint64_t)channel * 0x20, tcdraw, 32)) {
                    DIAG_PRINTF(state_ && state_->diagnostic_mode, "[edma]   the TCD:");
                    for (int i = 0; i < 32; i++) DIAG_PRINTF(state_ && state_->diagnostic_mode, " %02X", tcdraw[i]);
                    printf("\n");
                }
            }
        }
        // THE TRANSFER'S REAL INPUT (the user's instrument): the FULL
        // 0x400 bytes of the source (the shared window's voice area,
        // +0x3A0..+0x79F per the upstream's contract, emu/dsplink.py:
        // 41-46) and the dest, at the MOMENT of the transfer - not at the
        // end of the run. After t > 100 ms only (the boot's own transfer
        // is not the one that matters).
        if ((state_ ? state_->now_ms : 0.0) > 100.0) {
            static int n_io = 0;
            n_io++;
            if (n_io <= 16) {
                auto dump = [&](uint64_t a, const char* what) {
                    uint8_t buf[1024] = {0};
                    uint32_t nz = 0;
                    if (core_.read(a, buf, sizeof(buf))) {
                        for (uint32_t i = 0; i < sizeof(buf); i++)
                            if (buf[i]) nz++;
                    }
                    DIAG_PRINTF(state_ && state_->diagnostic_mode, "[edma]   the %s at 0x%08llX: %u/1024 non-zero, "
                           "the first 8: %02x%02x%02x%02x%02x%02x%02x%02x\n",
                           what, (unsigned long long)a, (unsigned)nz, buf[0],
                           buf[1], buf[2], buf[3], buf[4], buf[5], buf[6],
                           buf[7]);
                };
                DIAG_PRINTF(state_ && state_->diagnostic_mode, "[edma] the channel 47's transfer %d at %.3f ms: the "
                       "source 0x%08X the dest 0x%08X\n", n_io, (state_ ? state_->now_ms : 0.0),
                       source0, dest0);
                dump(source0, "the source");
                dump(dest0, "the dest");
            }
        }
    }
    if (link_ && channel == kDmaChannel && dest0 >= kSharedWindow &&
        dest0 < kSharedWindow + kSharedBytes) {
        // The instrument: the shared window's parameter block's hash at
        // the moment the parameters land. The same probe runs in the
        // oracle (tools/oracle_blocks.py).
        static int n_dma = 0;
        if (state_ && state_->diagnostic_mode && n_dma < 16) {   // a developer's dump
            n_dma++;
            uint8_t par[1024] = {0};
            uint32_t h = 2166136261u;
            if (core_.read(kSharedWindow, par, sizeof(par))) {
                for (size_t i = 0; i < sizeof(par); i++) {
                    h ^= par[i];
                    h *= 16777619u;
                }
            }
            DIAG_PRINTF(state_ && state_->diagnostic_mode, "[dma] the transfer %d: the dest 0x%llX the shared "
                   "window's parameter hash %08X\n", n_dma,
                   (unsigned long long)dest0, h);
            // The dump: the parameter block's bytes, so the two engines'
            // blocks can be diffed field by field.
            {
                char path[160];
                snprintf(path, sizeof(path), "native_par_%02d.bin", n_dma);
                FILE* f = fopen(path, "wb");
                if (f) {
                    fwrite(par, 1, sizeof(par), f);
                    fclose(f);
                }
            }
        }
        // THE UPSTREAM'S TRIGGER (emu/dsplink.py:578-606, _after_dma):
        // "if channel.channel != DMA_CHANNEL or not self._dma_params:
        // return ... self._service_dsp(self.dsp, 0, taken=True)" - with
        // _dma_params set in _before_dma: "dst = channel._u32(0x10);
        // self._dma_params = WINDOW <= dst < WINDOW + self.page" - the
        // parameters' DMA (the dest inside the shared window).
        //
        // THE UPSTREAM'S OWN REASON (emu/dsplink.py:571-583): "the main
        // CPU spent that half WAITING for it, and not waiting (the old
        // threaded path) read half-written blocks: a phase jump at a
        // 32-sample edge, heard as crackle. Started as soon as its
        // parameters land it has a whole block to run beside the main
        // CPU, and the wait before the voices are moved is the
        // guarantee."
        //
        // MEASURED IN THE NATIVE ENGINE WITHOUT IT: the DSP's render's
        // source is all zeros in the rte mode (the hand-out 128: the
        // source's non-zero bytes 0) and has 252 non-zero bytes in the
        // service mode - the render runs a block late.
        //
        // THE A/B TOGGLE (CF_DSP_RENDER_ON_DMA): the upstream's trigger
        // is opt-in for the measurement.
        if (CF_ENV("CF_DSP_RENDER_ON_DMA") && link_) {
            link_->requestRenderOnDma();
        }
    }
    return true;
}

}  // namespace cf
