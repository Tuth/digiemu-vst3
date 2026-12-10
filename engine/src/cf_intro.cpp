// M12d2: the native cold boot, stage 2 (cf_intro.h) - emu/longrun.build's GUI
// flag set, emu/pit.py, emu/dtim.py, emu/edma.py, emu/dsp.py, emu/hle.py,
// emu/idletick.py and emu/bootstrap.boot_to_ui, in the upstream's order.
#include "cf_intro.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "cf_semscan.h"
#include "cf_softfloat.h"

namespace cf {

namespace {
constexpr double kFBus = 132000000.0;            // emu/pit.py F_BUS
constexpr uint64_t kIdleStep = 1000000;          // IDLE_STEP
constexpr uint64_t kPendingStep = 2048;          // PENDING_STEP
constexpr uint64_t kArmStep = 256;               // emu/dtim.py ARM_STEP
constexpr uint32_t kPitBases[4] = {0xFC080000, 0xFC084000, 0xFC088000, 0xFC08C000};
constexpr uint16_t kPitVectors[4] = {205, 206, 207, 208};
constexpr uint32_t kDtimBases[4] = {0xFC070000, 0xFC074000, 0xFC078000, 0xFC07C000};
constexpr uint16_t kDtimVectors[4] = {96, 97, 98, 99};
constexpr uint16_t kEn = 0x01, kPie = 0x08;                      // PCSR
constexpr uint16_t kRst = 0x01, kFrr = 0x08, kOrri = 0x10;       // DTMR
constexpr uint8_t kDmaen = 0x80;                                 // DTXMR
constexpr uint32_t kDtmr = 0x00, kDter = 0x03, kDtcn = 0x0C;

// emu/edma.py
constexpr uint32_t kSerq = 0xFC044000 + 0x18;
constexpr uint32_t kTcd35 = 0xFC045000 + 35 * 0x20;
constexpr uint16_t kTxVector = 155;
constexpr uint32_t kSaddr = 0x00, kAttr = 0x04, kSoff = 0x06, kNbytes = 0x08, kSlast = 0x0C;
constexpr uint32_t kCiter = 0x14, kBiter = 0x1C;
// emu/dsp.py
constexpr uint32_t kDspStatus = 0x8C000002, kDspLatch = 0x8C00000A;
// emu/longrun.py
constexpr uint32_t kUsr8 = 0xEC070004, kUdr8 = 0xEC07000C;
// emu/hle.py's Digitakt II defaults (set_pixel / get_pixel unresolved)
constexpr uint32_t kSetPixel = 0x40104eb4, kGetPixel = 0x40104f80;
// emu/gpio.py
constexpr uint32_t kPpdsdrC = 0xEC094000 + 0x18 + 2, kPpdsdrD = 0xEC094000 + 0x18 + 3;
constexpr uint32_t kPclrrD = 0xEC094000 + 0x24 + 3;
constexpr uint8_t kDriveBit = 0x10, kSenseBit = 0x08;
// emu/idletick.py
constexpr uint32_t kDdrLo = 0x40000000, kDdrHi = 0x48000000;
constexpr uint64_t kIdleEvery = 20000;
// emu/bootstrap.py
constexpr uint32_t kPit3Slot = 0x40000340;
// _from_profile's fallbacks (Digitakt 1.53's addresses), used when the
// profile's symbol is unresolved - as the upstream does, right or wrong.
constexpr uint32_t kIntroDoneDefault = 0x4006CB94, kFrameSemDefault = 0x41988BE4;
constexpr uint32_t kMainloopDefault = 0x4000B6E4;

uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
uint16_t be16(const uint8_t* p) { return (uint16_t)((p[0] << 8) | p[1]); }
void put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
bool rd32(Core& c, uint64_t a, uint32_t* v) {
    uint8_t b[4];
    if (!c.read(a, b, 4)) return false;
    *v = be32(b);
    return true;
}
void wr32(Core& c, uint64_t a, uint32_t v) {
    uint8_t b[4];
    put32(b, v);
    c.write(a, b, 4);
}

// emu/pit.py interrupt_level: the vector's programmed level, -1 = None.
int interruptLevel(Core& c, uint16_t vec, bool respect_mask = true) {
    static const uint32_t bases[3] = {0xFC048000, 0xFC04C000, 0xFC050000};
    static const uint16_t firsts[3] = {64, 128, 192};
    int k = -1;
    for (int i = 0; i < 3; i++)
        if (vec >= firsts[i] && vec < firsts[i] + 64) k = i;
    if (k < 0) return -1;
    const uint32_t src = vec - firsts[k];
    uint8_t icr = 0;
    if (!c.read(bases[k] + 0x40 + src, &icr, 1)) return -1;
    icr &= 0x07;
    if (!icr) return -1;
    if (!respect_mask) return icr;
    uint8_t imr[8];
    if (!c.read(bases[k] + 0x08, imr, 8)) return -1;
    const uint32_t imrh = be32(imr), imrl = be32(imr + 4);
    const uint32_t masked = src < 32 ? (imrl >> src) & 1 : (imrh >> (src - 32)) & 1;
    return masked ? -1 : icr;
}

uint64_t ceilStep(double d, uint64_t done) {
    const double n = std::ceil(d - (double)done);
    return n < 1 ? 1 : (uint64_t)n;
}
}  // namespace

// ------------------------------------------------------------- BootPits
BootPits::BootPits(Core& core, std::vector<int> ch, bool hold, double rate)
    : channels(std::move(ch)), held(hold), ips(rate), core_(core) {}

bool BootPits::period(int ch, double* p) {
    uint8_t raw[4];
    if (!core_.read(kPitBases[ch], raw, 4)) return false;
    const uint16_t pcsr = be16(raw), pmr = be16(raw + 2);
    if (!(pcsr & kEn) || !(pcsr & kPie)) return false;
    const uint64_t prescale = 1ull << (((pcsr >> 8) & 0xF) + 1);
    *p = (double)(prescale * ((uint64_t)pmr + 1)) / kFBus * ips;
    return true;
}

bool BootPits::nothingDue(uint64_t done) const {
    if (!pending.empty()) return false;
    for (int ch : channels)
        if (!has_next[ch] || (double)done >= next[ch]) return false;
    return true;
}

bool BootPits::deadline(uint64_t done, double* d) {
    if (held) return false;
    bool any = false;
    for (int ch : channels) {
        double p;
        if (!period(ch, &p)) { has_next[ch] = false; continue; }
        if (!has_next[ch]) { next[ch] = (double)done + p; has_next[ch] = true; }
        if (!any || next[ch] < *d) { *d = next[ch]; any = true; }
    }
    return any;
}

uint64_t BootPits::step(uint64_t done) {
    double d = 0;
    uint64_t n = deadline(done, &d) ? ceilStep(d, done) : kIdleStep;
    // render_holds is False with no SSI render window (emu/ssi.py not built).
    if (!pending.empty() && n > kPendingStep) n = kPendingStep;
    return n ? n : 1;
}

void BootPits::service(uint64_t done) {
    if (held || nothingDue(done)) return;
    for (int ch : channels) {
        double p;
        if (!period(ch, &p)) { has_next[ch] = false; pending.erase(ch); continue; }
        if (!has_next[ch]) { next[ch] = (double)done + p; has_next[ch] = true; continue; }
        if ((double)done >= next[ch]) {
            next[ch] += p;
            if (next[ch] <= (double)done) next[ch] = (double)done + p;
            if (pending.count(ch)) missed[ch]++;
            pending.insert(ch);
        }
        if (!pending.count(ch)) continue;
        const int lvl = interruptLevel(core_, kPitVectors[ch]);
        if (lvl < 0) { pending.erase(ch); missed[ch]++; continue; }
        if ((int)((core_.reg(UC_M68K_REG_SR) >> 8) & 0x07) >= lvl) continue;
        pending.erase(ch);
        if (core_.raiseVector(kPitVectors[ch], lvl, false)) fired[ch]++;
    }
}

// ------------------------------------------------------------ BootDtims
BootDtims::BootDtims(Core& core, std::vector<int> ch, bool hold, double rate, bool clear)
    : channels(std::move(ch)), held(hold), ips(rate), core_(core) {
    // clear_stale: stop any timer the snapshot left armed.
    for (int c : channels) {
        if (!clear) break;
        double p;
        if (!period(c, &p)) continue;
        const uint8_t zero[2] = {0, 0};
        core_.write(kDtimBases[c] + kDtmr, zero, 2);
        stale.push_back(c);
    }
}

bool BootDtims::install(std::string* why) {
    using MB = void*;
    for (int c : channels) {
        ctx_.emplace_back(new Ctx{this, c});
        if (!core_.installWriteHook(kDtimBases[c], kDtimBases[c] + 0x0F, UC_HOOK_MEM_WRITE,
                                    (MB)&BootDtims::onArm, ctx_.back().get())) {
            if (why) *why = "the DTIM arm hooks: " + core_.error();
            return false;
        }
    }
    clock = 0;
    for (int c = 0; c < 4; c++) {
        ctx_.emplace_back(new Ctx{this, c});
        if (!core_.installWriteHook(kDtimBases[c] + kDtcn, kDtimBases[c] + kDtcn + 3,
                                    UC_HOOK_MEM_READ, (MB)&BootDtims::onCount,
                                    ctx_.back().get())) {
            if (why) *why = "the DTCN hooks: " + core_.error();
            return false;
        }
    }
    return true;
}

void BootDtims::onArm(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    Ctx* x = static_cast<Ctx*>(user);
    x->self->arm.insert(x->ch);
}

void BootDtims::onCount(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    Ctx* x = static_cast<Ctx*>(user);
    x->self->serveCount(x->ch);
}

// _serve_count: DTCNn's value, put in place just before the firmware reads it.
void BootDtims::serveCount(int ch) {
    uint8_t raw[8];
    if (!core_.read(kDtimBases[ch] + kDtmr, raw, 8)) return;
    const uint16_t dtmr = be16(raw);
    const uint32_t dtrr = be32(raw + 4);
    uint64_t div;
    if (dtmr & kRst) {
        const int clk = (dtmr >> 1) & 0x03;
        if (clk != 1 && clk != 2) return;
        div = (uint64_t)(((dtmr >> 8) & 0xFF) + 1) * (clk == 1 ? 1 : 16);
    } else if (ch == 0 && dtmr == 0) {
        div = 1;
    } else {
        return;
    }
    uint64_t count = (uint64_t)((double)clock / ips * kFBus / (double)div);
    if ((dtmr & kRst) && (dtmr & kFrr)) count %= (uint64_t)dtrr + 1;
    wr32(core_, kDtimBases[ch] + kDtcn, (uint32_t)count);
}

bool BootDtims::period(int ch, double* p) {
    uint8_t raw[8];
    if (!core_.read(kDtimBases[ch] + kDtmr, raw, 8)) return false;
    const uint16_t dtmr = be16(raw);
    const uint8_t dtxmr = raw[2];
    const uint32_t dtrr = be32(raw + 4);
    if (!(dtmr & kRst) || !(dtmr & kOrri) || (dtxmr & kDmaen)) return false;
    const int clk = (dtmr >> 1) & 0x03;
    if (clk == 0 || clk == 3) return false;
    const uint64_t div = clk == 1 ? 1 : 16;
    const uint64_t ticks = ((uint64_t)dtrr + 1) * (uint64_t)(((dtmr >> 8) & 0xFF) + 1) * div;
    *p = (double)ticks / kFBus * ips;
    return true;
}

bool BootDtims::nothingDue(uint64_t done) const {
    if (!pending.empty()) return false;
    for (int ch : channels)
        if (!has_next[ch] || (double)done >= next[ch]) return false;
    return true;
}

bool BootDtims::deadline(uint64_t done, double* d) {
    if (held) return false;
    bool any = false;
    for (int ch : channels) {
        arm.erase(ch);
        double p;
        if (!period(ch, &p)) { has_next[ch] = false; continue; }
        if (!has_next[ch]) { next[ch] = (double)done + p; has_next[ch] = true; }
        if (!any || next[ch] < *d) { *d = next[ch]; any = true; }
    }
    return any;
}

uint64_t BootDtims::step(uint64_t done) {
    clock = done;
    double d = 0;
    uint64_t n = deadline(done, &d) ? ceilStep(d, done) : kIdleStep;
    if (!arm.empty() && n > kArmStep) n = kArmStep;
    if (!pending.empty() && n > kPendingStep) n = kPendingStep;
    return n ? n : 1;
}

void BootDtims::service(uint64_t done) {
    clock = done;
    if (held || nothingDue(done)) return;
    for (int ch : channels) {
        double p;
        if (!period(ch, &p)) { has_next[ch] = false; pending.erase(ch); continue; }
        if (!has_next[ch]) { next[ch] = (double)done + p; has_next[ch] = true; continue; }
        if ((double)done >= next[ch]) {
            next[ch] += p;
            if (next[ch] <= (double)done) next[ch] = (double)done + p;
            uint8_t dter = 0;
            core_.read(kDtimBases[ch] + kDter, &dter, 1);
            dter |= 0x02;
            core_.write(kDtimBases[ch] + kDter, &dter, 1);
            if (pending.count(ch)) missed[ch]++;
            pending.insert(ch);
        }
        if (!pending.count(ch)) continue;
        const int lvl = interruptLevel(core_, kDtimVectors[ch]);
        if (lvl < 0) { pending.erase(ch); missed[ch]++; continue; }
        if ((int)((core_.reg(UC_M68K_REG_SR) >> 8) & 0x07) >= lvl) continue;
        pending.erase(ch);
        if (core_.raiseVector(kDtimVectors[ch], lvl, false)) fired[ch]++;
    }
}

// ------------------------------------------------------------ IntroBoot
IntroBoot::IntroBoot() {}
IntroBoot::~IntroBoot() {
    timers_.reset();
    esdhc_.reset();
    core_.destroy();
}

void IntroBoot::onFlashRead(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    Core& c = s->core_;
    const uint32_t sp = c.reg(UC_M68K_REG_A7);
    uint8_t a[16];
    c.read(sp, a, 16);
    const uint32_t ret = be32(a), off = be32(a + 4), ln = be32(a + 8), dest = be32(a + 12);
    if (ln && dest && (uint64_t)off + ln <= s->flash_.size()) {
        for (uint64_t p = 0; p < (uint64_t)ln + 0x100000; p += 0x100000)
            c.ensure((uint32_t)(dest + p));
        c.write(dest, s->flash_.data() + off, ln);
        s->st_.reads++;
    }
    c.setReg(UC_M68K_REG_D0, 0);
    c.setReg(UC_M68K_REG_A7, sp + 4);
    c.setPc(ret);
}

void IntroBoot::onPend(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    wr32(s->core_, s->completion_sem_, 1);
    s->st_.kicks++;
}

void IntroBoot::onDepack(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    if (s->core_.reg(UC_M68K_REG_D2) > ColdBoot::kDepackCap) {
        s->st_.clamps++;
        s->core_.setReg(UC_M68K_REG_D2, 1);
    }
}

// emu/edma.py TxChannel.run: the whole major loop now.
uint64_t IntroBoot::txRun() {
    Core& c = core_;
    uint8_t b[2];
    c.read(kTcd35 + kCiter, b, 2);
    const uint32_t citer = be16(b) & 0x7FFF;
    c.read(kTcd35 + kBiter, b, 2);
    const uint32_t biter = be16(b) & 0x7FFF;
    if (!citer) return 0;
    uint32_t src = 0, nbytes = 0, slast = 0;
    rd32(c, kTcd35 + kSaddr, &src);
    c.read(kTcd35 + kSoff, b, 2);
    const int16_t soff = (int16_t)be16(b);
    rd32(c, kTcd35 + kNbytes, &nbytes);
    c.read(kTcd35 + kAttr, b, 2);
    const uint32_t smod = (be16(b) >> 11) & 0x1F;
    const uint32_t mask = smod ? (uint32_t)((1ull << smod) - 1) : 0;
    const uint32_t base = mask ? src & ~mask : 0;
    uint64_t moved = 0;
    for (uint32_t i = 0; i < citer; i++)
        for (uint32_t k = 0; k < nbytes; k++) {
            uint8_t byte = 0;
            c.read(src, &byte, 1);
            moved++;
            src += (uint32_t)(int32_t)soff;
            if (mask) src = base | (src & mask);
        }
    rd32(c, kTcd35 + kSlast, &slast);
    src += slast;
    if (mask) src = base | (src & mask);
    wr32(c, kTcd35 + kSaddr, src);
    b[0] = (uint8_t)(biter >> 8); b[1] = (uint8_t)biter;
    c.write(kTcd35 + kCiter, b, 2);
    st_.tx_bytes += moved;
    st_.tx_transfers++;
    tx_pending_++;
    return moved;
}

bool IntroBoot::txDeliver() {
    if (!tx_pending_) return false;
    if ((core_.reg(UC_M68K_REG_SR) & 0x0700) == 0x0700) return false;
    tx_pending_--;
    const bool ok = core_.raiseVector(kTxVector, -1, false);
    if (ok) st_.tx_delivered++;
    return ok;
}

void IntroBoot::onSerq(uc_engine*, uc_mem_type, uint64_t, int, int64_t v, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    if ((v & 0x40) || (v & 0x3F) == 35) s->txRun();
}

void IntroBoot::onTxWait(uc_engine*, uint64_t, uint32_t, void* user) {
    static_cast<IntroBoot*>(user)->txDeliver();
}

// do_halt: every pass delivers a queued TX completion; every 20000th raises 32.
void IntroBoot::onHalt(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    const uint64_t before = s->st_.spin / ColdBoot::kTickEvery;
    s->st_.spin++;
    s->txDeliver();
    if (s->st_.spin / ColdBoot::kTickEvery != before) {
        s->st_.yields++;
        s->core_.raiseVector(ColdBoot::kTickVec, -1, false);
    }
}

// emu/hle.py install_bitmap.
void IntroBoot::onSetPixel(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    Core& c = s->core_;
    const uint32_t sp = c.reg(UC_M68K_REG_A7);
    uint8_t a[20], f[16];
    c.read(sp, a, 20);
    const uint32_t ret = be32(a), bmp = be32(a + 4);
    const int32_t x = (int32_t)be32(a + 8), y = (int32_t)be32(a + 12);
    const uint32_t val = be32(a + 16);
    c.read(bmp + 4, f, 16);
    const int32_t w = (int32_t)be32(f), h = (int32_t)be32(f + 4), stride = (int32_t)be32(f + 8);
    const uint32_t data = be32(f + 12);
    if (0 <= x && x < w && 0 <= y && y < h) {
        const uint64_t off = (uint64_t)data + (uint64_t)(((int64_t)x * stride) + (y >> 5)) * 4;
        uint32_t word = 0;
        rd32(c, off, &word);
        const uint32_t mask = 0x80000000u >> (y & 31);
        word = (val & 1) ? (word | mask) : (word & ~mask);
        wr32(c, off, word);
    }
    c.setReg(UC_M68K_REG_A7, sp + 4);
    c.setPc(ret);
    s->st_.set_pixel++;
}

void IntroBoot::onGetPixel(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    Core& c = s->core_;
    const uint32_t sp = c.reg(UC_M68K_REG_A7);
    uint8_t a[16], f[16];
    c.read(sp, a, 16);
    const uint32_t ret = be32(a), bmp = be32(a + 4);
    const int32_t x = (int32_t)be32(a + 8), y = (int32_t)be32(a + 12);
    c.read(bmp + 4, f, 16);
    const int32_t w = (int32_t)be32(f), h = (int32_t)be32(f + 4), stride = (int32_t)be32(f + 8);
    const uint32_t data = be32(f + 12);
    uint32_t out = 0;
    if (0 <= x && x < w && 0 <= y && y < h) {
        const uint64_t off = (uint64_t)data + (uint64_t)(((int64_t)x * stride) + (y >> 5)) * 4;
        uint32_t word = 0;
        rd32(c, off, &word);
        out = word & (0x80000000u >> (y & 31));
    }
    c.setReg(UC_M68K_REG_D0, out);
    c.setReg(UC_M68K_REG_A7, sp + 4);
    c.setPc(ret);
    s->st_.get_pixel++;
}

// unblock's satisfy: a pend whose count is <= 0 is given a count of 1.
void IntroBoot::onSatisfy(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    Core& c = s->core_;
    const uint32_t sp = c.reg(UC_M68K_REG_A7);
    uint8_t a[8];
    if (!c.read(sp, a, 8)) return;
    const uint32_t ret = be32(a), sem = be32(a + 4);
    if (!sem || s->skip_.count(sem) || s->skip_callers_.count(ret)) return;
    uint32_t cnt;
    if (!rd32(c, sem, &cnt)) return;
    if ((int32_t)cnt <= 0) {
        wr32(c, sem, 1);
        s->st_.satisfied++;
    }
}

void IntroBoot::onIntroDoneSkip(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    s->skip_.insert(s->frame_sem_);
}

void IntroBoot::onMainloop(uc_engine*, uint64_t, uint32_t, void* user) {
    static_cast<IntroBoot*>(user)->st_.mainloop++;
}

// boot_to_ui's handover: the frame semaphore stops being faked, the OS gets
// its full timer set.
void IntroBoot::onHandover(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    if (s->st_.intro_done) return;
    s->st_.intro_done++;
    s->skip_.insert(s->ui_frame_sem_);
    s->timers_->pit.channels = {3, 2, 0};
    s->timers_->release();
}

void IntroBoot::onDspRead(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    s->dsp_polls_since_write_++;
    s->st_.dsp_polls++;
    const uint8_t ready[2] = {0, (uint8_t)(s->dsp_polls_since_write_ > 0 ? 1 : 0)};
    s->core_.write(kDspStatus, ready, 2);
}
void IntroBoot::onDspWrite(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    s->st_.dsp_words++;
    s->dsp_polls_since_write_ = 0;
}
void IntroBoot::onDspLatch(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    static_cast<IntroBoot*>(user)->st_.dsp_bursts++;
}

// The UART8 receive side (the input queue is empty here) and the transmit count.
void IntroBoot::onUartRead(uc_engine*, uc_mem_type, uint64_t addr, int, int64_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    uint8_t b = 0;
    if (addr == kUsr8) { b = 0x04; s->core_.write(kUsr8, &b, 1); }
    else if (addr == kUdr8) { s->core_.write(kUdr8, &b, 1); }
}
void IntroBoot::onUartWrite(uc_engine*, uc_mem_type, uint64_t addr, int, int64_t, void* user) {
    if (addr == kUdr8) static_cast<IntroBoot*>(user)->st_.uart_out++;
}

void IntroBoot::onGateSet(uc_engine*, uc_mem_type, uint64_t, int, int64_t v, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    if (v & kDriveBit) { s->st_.driven = 1; s->st_.gate_sets++; }
}
void IntroBoot::onGateClear(uc_engine*, uc_mem_type, uint64_t, int, int64_t v, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    if (!(v & kDriveBit)) { s->st_.driven = 0; s->st_.gate_clears++; }
}
void IntroBoot::onGateSense(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    s->st_.gate_senses++;
    uint8_t cur = 0;
    s->core_.read(kPpdsdrC, &cur, 1);
    cur = (uint8_t)((cur & ~kSenseBit) | (s->st_.driven ? kSenseBit : 0));
    s->core_.write(kPpdsdrC, &cur, 1);
}
void IntroBoot::onForced(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    Forced* f = static_cast<Forced*>(user);
    wr32(f->self->core_, f->addr, f->value);
}

// emu/idletick.py
bool IntroBoot::idleInLoop() {
    if (core_.reg(UC_M68K_REG_SR) & 0x0700) return false;
    const uint32_t pc = (uint32_t)core_.pc();
    const uint32_t lo = ColdBoot::kMainLoad, hi = lo + (uint32_t)img_.size();
    return kDdrLo <= pc && pc < kDdrHi && !(lo <= pc && pc < hi);
}
int IntroBoot::idleNothingElse() {
    uint32_t tcb = 0, slot = 0;
    if (!rd32(core_, current_tcb_, &tcb) || !tcb) return -1;
    if (!rd32(core_, (uint64_t)tcb + 8, &slot)) return -1;
    const int64_t diff = (int64_t)slot - (int64_t)prio_heads_;
    const int64_t prio = diff >= 0 ? diff / 4 : -((-diff + 3) / 4);
    if (!(0 <= prio && prio < (int64_t)slots_)) return -1;
    bool all_le = true;
    int below = 0;
    for (uint32_t p = 0; p < slots_; p++) {
        uint32_t v = 0;
        if (!rd32(core_, prio_heads_ + 4 * p, &v) || !v) continue;
        if ((int64_t)p > prio) all_le = false;
        if ((int64_t)p < prio) below++;
    }
    return (all_le && below <= 1) ? 1 : 0;
}
bool IntroBoot::idleSample() {
    if (!idleInLoop()) return false;
    if (idleNothingElse() < 0) return false;
    if (core_.raiseVector(32, -1, false)) st_.idle_tick_yields++;
    return true;
}

void IntroBoot::onJobPump(uc_engine*, uint64_t, uint32_t, void* user) {
    static_cast<IntroBoot*>(user)->st_.job_pump++;
}

// settle_ui's grab: the untorn frame at the panel diff's entry, counted.
void IntroBoot::onFrame(uc_engine*, uint64_t, uint32_t, void* user) {
    IntroBoot* s = static_cast<IntroBoot*>(user);
    const int n = s->lit();
    if (n < 0) return;
    s->st_.frames++;
    if (n <= s->min_lit_) { s->st_.overlays++; s->st_.run = 0; }
    else s->st_.run++;
    s->st_.last_lit = n;
}

// ------------------------------------------------------------- BootDsp
// emu/dsplink.py's DspCpu (batch mode) - see cf_intro.h.
namespace {
constexpr uint32_t kGpio = 0xEC094000;
constexpr uint32_t kResetSet = kGpio + 0x19, kResetClr = kGpio + 0x25;   // main PB6
constexpr uint8_t kResetBit = 0x40;
constexpr uint32_t kPa4Set = kGpio + 0x18, kPa4Clr = kGpio + 0x24;       // main PA4
constexpr uint8_t kPa4Bit = 0x10;
constexpr uint32_t kPg2Set = kGpio + 0x1E, kPg2Clr = kGpio + 0x2A;       // DSP PG2
constexpr uint8_t kPg2Bit = 0x04;
constexpr uint32_t kEpfr = 0xFC090000 + 6;
constexpr int kEportPin = 4;
// Reads section 7 waits on before it shakes hands: PIT1's PIF, the FPGA's
// INIT_B (PE0) and DONE (PF7).
struct Stub { uint32_t addr; int n; uint32_t v; };
const Stub kStubs[3] = {{0xFC084000, 2, 0x0004}, {0xEC09401C, 1, 0x01}, {0xEC09401D, 1, 0x80}};
const uint32_t kDspPages[3] = {0x40000000, 0x47F00000, 0x80000000};
const int kCoreRegs[18] = {UC_M68K_REG_D0, UC_M68K_REG_D1, UC_M68K_REG_D2, UC_M68K_REG_D3,
                           UC_M68K_REG_D4, UC_M68K_REG_D5, UC_M68K_REG_D6, UC_M68K_REG_D7,
                           UC_M68K_REG_A0, UC_M68K_REG_A1, UC_M68K_REG_A2, UC_M68K_REG_A3,
                           UC_M68K_REG_A4, UC_M68K_REG_A5, UC_M68K_REG_A6, UC_M68K_REG_A7,
                           UC_M68K_REG_PC, UC_M68K_REG_SR};
}  // namespace

BootDsp::BootDsp(Core& main, const std::vector<uint8_t>& s7, const std::string& dll)
    : m_(main), s7_(s7), dll_(dll), buf_((size_t)kPageSize, 0) {}

BootDsp::~BootDsp() = default;

bool BootDsp::install(std::string* why) {
    using MB = void*;
    bool ok = m_.mapPtr(kWindow, (size_t)kPageSize, buf_.data());
    ok = ok && m_.installWriteHook(kResetSet, kResetSet, UC_HOOK_MEM_WRITE,
                                   (MB)&BootDsp::onResetRelease, this);
    ok = ok && m_.installWriteHook(kResetClr, kResetClr, UC_HOOK_MEM_WRITE,
                                   (MB)&BootDsp::onResetAssert, this);
    ok = ok && m_.installWriteHook(kPa4Set, kPa4Set, UC_HOOK_MEM_WRITE, (MB)&BootDsp::onPa4, this);
    ok = ok && m_.installWriteHook(kPa4Clr, kPa4Clr, UC_HOOK_MEM_WRITE, (MB)&BootDsp::onPa4, this);
    if (!ok && why) *why = "the DSP link: " + m_.error();
    return ok;
}

bool BootDsp::newMachine(std::string* why) {
    std::unique_ptr<Core> d(new Core());
    using MB = void*;
    // Machine(): the engine and the on-demand paging; the scoped MOVEC
    // patches of section 7; the exceptions (NO_MEM_EXIT is Core::create's).
    bool ok = d->loadApi(dll_) && d->create("dsp") && d->installDemandPaging();
    std::vector<std::pair<uint64_t, std::vector<uint8_t>>> pages = {{kDspLoad, s7_}};
    ok = ok && d->installMovecHooks(pages) && d->installExceptions();
    ok = ok && d->mapPtr(kDspWindow, (size_t)kPageSize, buf_.data());
    for (const Stub& s : kStubs)
        ok = ok && d->installWriteHook(s.addr, s.addr + s.n - 1, UC_HOOK_MEM_READ,
                                       (MB)&BootDsp::onStub, this);
    ok = ok && d->installWriteHook(kPg2Set, kPg2Set, UC_HOOK_MEM_WRITE, (MB)&BootDsp::onPg2, this);
    ok = ok && d->installWriteHook(kPg2Clr, kPg2Clr, UC_HOOK_MEM_WRITE, (MB)&BootDsp::onPg2, this);
    if (!ok) {
        error = "the DSP's engine: " + d->error();
        if (why) *why = error;
        return false;
    }
    dsp_ = std::move(d);
    return true;
}

void BootDsp::onResetRelease(uc_engine*, uc_mem_type, uint64_t, int, int64_t v, void* u) {
    BootDsp* s = static_cast<BootDsp*>(u);
    if (v & kResetBit) {
        s->f_release++;
        s->resetReleased();
    }
}

void BootDsp::onResetAssert(uc_engine*, uc_mem_type, uint64_t, int, int64_t v, void* u) {
    BootDsp* s = static_cast<BootDsp*>(u);
    if (!(v & kResetBit)) {      // PCLRR clears the bits written as 0
        s->f_reset++;
        s->pulses = 0;
        s->resetAsserted();
    }
}

void BootDsp::resetReleased() {
    if (dsp_) return;
    if (!newMachine(nullptr)) return;
    Core& d = *dsp_;
    for (uint64_t a = kDspLoad & ~(kPageSize - 1); a < kDspLoad + s7_.size(); a += kPageSize)
        d.ensure(a);
    d.write(kDspLoad, s7_.data(), s7_.size());
    for (uint32_t p : kDspPages) d.ensure(p);
    d.setReg(UC_M68K_REG_SR, 0x2700);
    d.setReg(UC_M68K_REG_A7, kDspInitialSp);
    pc_ = kDspEntry;
    idle_ = booted_ = false;
    irqs = 0;
    pg2 = 0;
    f_boot++;
}

void BootDsp::resetAsserted() {
    dsp_.reset();
    pc_ = 0;
    idle_ = booted_ = false;
    irqs = 0;
}

void BootDsp::onStub(uc_engine*, uc_mem_type, uint64_t addr, int, int64_t, void* u) {
    BootDsp* s = static_cast<BootDsp*>(u);
    for (const Stub& st : kStubs) {
        if (st.addr <= addr && addr < st.addr + (uint32_t)st.n) {
            uint8_t b[2] = {(uint8_t)(st.v >> 8), (uint8_t)st.v};
            s->dsp_->poke(st.addr, st.n == 2 ? b : b + 1, (size_t)st.n);
        }
    }
}

void BootDsp::onPg2(uc_engine*, uc_mem_type, uint64_t addr, int, int64_t v, void* u) {
    BootDsp* s = static_cast<BootDsp*>(u);
    const int level = addr == kPg2Set ? 1 : 0;
    if (addr == kPg2Set && !(v & kPg2Bit)) return;
    if (addr == kPg2Clr && (v & kPg2Bit)) return;
    if (level != s->pg2) {
        s->pg2 = level;
        s->edges++;
    }
}

void BootDsp::onPa4(uc_engine*, uc_mem_type, uint64_t addr, int, int64_t v, void* u) {
    BootDsp* s = static_cast<BootDsp*>(u);
    int level;
    if (addr == kPa4Set) {
        if (!(v & kPa4Bit)) return;
        level = 1;
    } else {
        if (v & kPa4Bit) return;
        level = 0;
    }
    if (level != s->pa4) {
        s->pa4 = level;
        if (s->dsp_) {
            // DTIM0's capture flag is one latch.
            s->irqs = 1;
            s->f_pa4++;
        }
    }
}

void BootDsp::pulse() {
    pulses++;
    uint8_t flags = 0;
    m_.peek(kEpfr, &flags, 1);
    flags |= (uint8_t)(1 << kEportPin);
    m_.poke(kEpfr, &flags, 1);
}

bool BootDsp::deliver() {
    if (!pulses) return false;
    const int level = interruptLevel(m_, kVector, false);
    if (level < 0) return false;            // not armed yet: keep it pending
    if ((int)((m_.reg(UC_M68K_REG_SR) >> 8) & 7) >= level) return false;
    if (m_.raiseVector(kVector, level, false)) {
        pulses--;
        f_irq++;
        return true;
    }
    return false;
}

void BootDsp::run(uint64_t instructions) {
    Core& d = *dsp_;
    d.setPc(pc_);
    uint64_t ran = 0;
    const uint64_t left = std::max<uint64_t>(1, (uint64_t)((double)instructions / kPerBlock));
    if (!d.runBudget(left, kDspIdle, &ran)) error = d.error();
    pc_ = (uint32_t)d.pc();
    idle_ = pc_ == kDspIdle;
    if (idle_) booted_ = true;
    dsp_instructions += ran;
}

uint64_t BootDsp::step(uint64_t done) {
    now = done;
    if (pulses || edges || irqs) return kPendingStep;
    if (dsp_ && !booted_) return kBootSlice;
    return 0;
}

bool BootDsp::serviceDsp(uint64_t elapsed) {
    Core& d = *dsp_;
    if (irqs) {
        if ((int)((d.reg(UC_M68K_REG_SR) >> 8) & 7) < kDspLevel) {
            irqs = 0;
            d.setPc(pc_);
            if (d.raiseVector(kDspVector, kDspLevel, false)) {
                pc_ = (uint32_t)d.pc();
                idle_ = false;
                f_dsp_irq++;
                if (booted_) renders++;
            }
        }
    }
    if (idle_) return false;
    run(booted_ ? kRenderCap
                : std::max<uint64_t>(1000, std::min<uint64_t>(elapsed, kBootSlice * 4)));
    return true;
}

void BootDsp::service(uint64_t done) {
    const uint64_t elapsed = done > last ? done - last : 0;
    last = now = done;
    if (dsp_ && (irqs || !idle_)) serviceDsp(elapsed);
    const uint64_t e = edges;
    edges = 0;
    for (uint64_t k = 0; k < e; k++) pulse();
    deliver();
}

bool BootDsp::restoreFrom(BootDsp& prev, std::string* why) {
    pulses = prev.pulses; irqs = prev.irqs; pa4 = prev.pa4; pg2 = prev.pg2;
    now = prev.now; last = prev.last; renders = prev.renders;
    f_release = prev.f_release; f_reset = prev.f_reset; f_boot = prev.f_boot;
    f_irq = prev.f_irq; f_pa4 = prev.f_pa4; f_dsp_irq = prev.f_dsp_irq;
    if (!prev.dsp_) {
        resetAsserted();
        return true;
    }
    if (!newMachine(why)) return false;
    Core& d = *dsp_;
    Core& p = *prev.dsp_;
    p.flushPending();
    std::vector<uint8_t> page;
    for (const auto& r : p.mappedRanges()) {
        if (r.first == kDspWindow) continue;
        for (uint64_t a = r.first; a < r.first + r.second; a += kPageSize) d.ensure(a);
    }
    for (const auto& r : p.mappedRanges()) {
        if (r.first == kDspWindow) continue;
        page.assign((size_t)r.second, 0);
        if (!p.read(r.first, page.data(), page.size()) ||
            !d.write(r.first, page.data(), page.size())) {
            if (why) *why = "the DSP's page at " + std::to_string(r.first);
            return false;
        }
    }
    d.ctlregs() = p.ctlregs();
    d.setReg(UC_M68K_REG_SR, p.reg(UC_M68K_REG_SR));
    for (int r : kCoreRegs)
        if (r != UC_M68K_REG_SR) d.setReg(r, p.reg(r));
    pc_ = prev.pc_;
    idle_ = prev.idle_;
    booted_ = prev.booted_;
    return true;
}

bool IntroBoot::create(ColdBoot& cold, const Options& o, std::string* why) {
    return build(cold.mainOs(), cold.flash(), cold.profile(), cold.core(), cold.esdhc(), nullptr,
                 cold.section7(), o, why);
}

bool IntroBoot::createSettle(IntroBoot& prev, const Options& o, std::string* why) {
    return build(prev.img_, prev.flash_, prev.prof_, prev.core_, prev.esdhc_.get(), &prev, prev.s7_, o,
                 why);
}

bool IntroBoot::build(const std::vector<uint8_t>& img, const std::vector<uint8_t>& flash,
                      const Profile& prof, Core& from, Esdhc* from_sd, IntroBoot* prev,
                      const std::vector<uint8_t>& s7, const Options& o, std::string* why) {
    settle_ = prev != nullptr;
    img_ = img;
    flash_ = flash;
    prof_ = prof;
    completion_sem_ = prof_.addr("completion_sem");
    s7_ = s7;
    // M14: the Digitone's DSP is run for real (emu/dsplink.install with
    // section 7); the handshake stand-in (DspLink) is not ported.
    if (prof_.has("dsp_boot_task") && s7_.empty()) {
        if (why) *why = "this Digitone firmware has no runnable section 7 (the DSP's program)";
        return false;
    }
    if (prof_.has("model_scan_start")) {
        if (why) *why = "a Model (the model board) is not ported to the native intro yet";
        return false;
    }
    // build() uses the profile's frame_sem (unresolved = none); boot_to_ui
    // uses _from_profile's, which falls back to Digitakt 1.53's constants.
    frame_sem_ = prof_.has("frame_sem") ? prof_.addr("frame_sem") : 0;
    ui_frame_sem_ = frame_sem_ ? frame_sem_ : kFrameSemDefault;

    // Machine(): a fresh engine, demand paging, the scoped MOVEC patches.
    if (!core_.loadApi(o.dll) || !core_.create("main") || !core_.installDemandPaging()) {
        if (why) *why = core_.error();
        return false;
    }
    const uint32_t load = ColdBoot::kMainLoad;
    std::vector<std::pair<uint64_t, std::vector<uint8_t>>> pages = {{load, img_}};
    bool ok = core_.installMovecHooks(pages);
    using CB = void (*)(uc_engine*, uint64_t, uint32_t, void*);
    using MB = void*;
    auto at = [&](uint32_t a, CB cb) { ok = ok && core_.installCodeHook(a, a, cb, this); };
    auto mem = [&](uint32_t a, uint32_t e, uc_hook_type t, MB cb, void* u) {
        ok = ok && core_.installWriteHook(a, e, t, cb, u);
    };
    // longrun.build, in its order (the diagnostic-only hooks left out).
    at(prof_.addr("flash_read"), &IntroBoot::onFlashRead);
    at(prof_.addr("pend_call"), &IntroBoot::onPend);
    at(prof_.addr("depack_copy"), &IntroBoot::onDepack);
    // edma (emu/edma.py install): SERQ + the wait loop's delivery.
    mem(kSerq, kSerq, UC_HOOK_MEM_WRITE, (MB)&IntroBoot::onSerq, this);
    if (prof_.has("uart8_tx_wait")) at(prof_.addr("uart8_tx_wait"), &IntroBoot::onTxWait);
    // dsp (emu/dsp.py install).
    mem(kDspStatus, kDspStatus + 1, UC_HOOK_MEM_READ, (MB)&IntroBoot::onDspRead, this);
    mem(kDspStatus, kDspStatus + 1, UC_HOOK_MEM_WRITE, (MB)&IntroBoot::onDspWrite, this);
    mem(kDspLatch, kDspLatch + 1, UC_HOOK_MEM_WRITE, (MB)&IntroBoot::onDspLatch, this);
    // do_halt at every idle spin (db.find_idle_spins).
    for (size_t off = 0; off + 1 < img_.size(); off += 2)
        if (img_[off] == 0x60 && img_[off + 1] == 0xFE) at(load + (uint32_t)off, &IntroBoot::onHalt);
    // IdleTick: an async source when the scheduler's symbols resolve.
    if (prof_.has("current_tcb") && prof_.has("prio_heads")) {
        const int64_t d = (int64_t)prof_.addr("current_tcb") - (int64_t)prof_.addr("prio_heads");
        if (0 < d && d <= 4 * 64) {
            idle_tick_ = true;
            current_tcb_ = prof_.addr("current_tcb");
            prio_heads_ = prof_.addr("prio_heads");
            slots_ = (uint32_t)(d / 4);
        }
    }
    if (!ok) {
        if (why) *why = "the hooks: " + core_.error();
        return false;
    }
    // softfloat: the profile's entries (unresolved ones are dropped).
    SoftFloatEntries sf;
    auto sfa = [&](const char* n) { return prof_.has(n) ? prof_.addr(n) : 0u; };
    sf.mulsf3 = sfa("sf_mulsf3"); sf.subsf3 = sfa("sf_subsf3"); sf.addsf3 = sfa("sf_addsf3");
    sf.divsf3 = sfa("sf_divsf3"); sf.abssf2 = sfa("sf_abssf2"); sf.fixsfsi = sfa("sf_fixsfsi");
    sf.cmpsf2 = sfa("sf_cmpsf2");
    installSoftFloat(core_, sf, sf_hooks_, nullptr);
    // bitmap.
    at(prof_.has("set_pixel") ? prof_.addr("set_pixel") : kSetPixel, &IntroBoot::onSetPixel);
    at(prof_.has("get_pixel") ? prof_.addr("get_pixel") : kGetPixel, &IntroBoot::onGetPixel);
    // unblock.
    // boot_to_ui excepts _from_profile's frame_sem; settle_ui the profile's.
    if (o.except_frame_sem && !settle_) skip_.insert(ui_frame_sem_);
    if (o.except_frame_sem && settle_ && frame_sem_) skip_.insert(frame_sem_);
    if (prof_.has("display_sem")) skip_.insert(prof_.addr("display_sem"));
    if (prof_.has("give") && prof_.has("give_b")) {
        if (!Capstone::loaded()) {
            if (why) *why = "the never-fake scan needs Capstone (Capstone::load)";
            return false;
        }
        never_fake_ = neverFakeSemaphores(img_.data(), img_.size(), load, {208},
                                          prof_.addr("give"), prof_.addr("give_b"));
    }
    if (frame_sem_) never_fake_.erase(frame_sem_);
    for (const char* n : {"sd_cmd_sem", "sd_data_sem", "sd_dma_sem"})
        if (prof_.has(n)) never_fake_.insert(prof_.addr(n));
    skip_.insert(never_fake_.begin(), never_fake_.end());
    for (const char* n : {"queue_recv", "intro_park", "display_wait", "pump_wait", "tick_pend"})
        if (prof_.has(n)) skip_callers_.insert(prof_.addr(n));
    at(prof_.addr("sem_pend"), &IntroBoot::onSatisfy);
    if (prof_.has("pend_b")) at(prof_.addr("pend_b"), &IntroBoot::onSatisfy);
    if (prof_.has("intro_done") && frame_sem_) at(prof_.addr("intro_done"), &IntroBoot::onIntroDoneSkip);
    // The Digitone's second CPU (emu/dsplink.install, in longrun.build's
    // place): its request semaphore has a poster semscan cannot see, so it
    // is never faked.
    if (prof_.has("dsp_boot_task")) {
        dsp_.reset(new BootDsp(core_, s7_, o.dll));
        if (!dsp_->install(why)) return false;
        if (prof_.has("dsp_request_sem")) {
            skip_.insert(prof_.addr("dsp_request_sem"));
            never_fake_.insert(prof_.addr("dsp_request_sem"));
        }
    }
    // The UART8 registers.
    mem(kUsr8, kUdr8 + 3, UC_HOOK_MEM_READ, (MB)&IntroBoot::onUartRead, this);
    mem(kUsr8, kUdr8 + 3, UC_HOOK_MEM_WRITE, (MB)&IntroBoot::onUartWrite, this);
    if (!ok) {
        if (why) *why = "the hooks: " + core_.error();
        return false;
    }
    if (!core_.installExceptions()) {
        if (why) *why = core_.error();
        return false;
    }
    // The eSDHC, constructed before the restore (its reset values are then
    // overwritten by the snapshot's pages), on the card with stage 1's writes.
    SdDriver drv;
    drv.bringup = prof_.addr("sd_bringup");
    drv.flag = prof_.addr("sd_flag");
    core_.ensure(Esdhc::kBase);
    esdhc_.reset(new Esdhc(core_, drv));
    std::string w;
    if (!esdhc_->card().open(o.card, &w)) {
        if (why) *why = "the +Drive: " + w;
        return false;
    }
    if (from_sd && !settle_) esdhc_->card().carryWrites(from_sd->card());
    if (from_sd && settle_) esdhc_->carryCheckpoint(*from_sd);
    if (!esdhc_->install(true)) {
        if (why) *why = "the eSDHC hooks: " + core_.error();
        return false;
    }

    // restore_into: every mapped page, the control registers, SR, then the
    // rest of the registers.
    // snapshot.save flushes the held writes (Machine.flush_pending) first.
    from.flushPending();
    std::vector<uint8_t> page;
    for (const auto& r : from.mappedRanges())
        for (uint64_t a = r.first; a < r.first + r.second; a += kPageSize) core_.ensure(a);
    for (const auto& r : from.mappedRanges()) {
        page.assign((size_t)r.second, 0);
        if (!from.read(r.first, page.data(), page.size()) ||
            !core_.write(r.first, page.data(), page.size())) {
            if (why) *why = "the restore of the page at " + std::to_string(r.first);
            return false;
        }
    }
    core_.ctlregs() = from.ctlregs();
    core_.setReg(UC_M68K_REG_SR, from.reg(UC_M68K_REG_SR));
    static const int kRegs[17] = {UC_M68K_REG_D0, UC_M68K_REG_D1, UC_M68K_REG_D2, UC_M68K_REG_D3,
                                  UC_M68K_REG_D4, UC_M68K_REG_D5, UC_M68K_REG_D6, UC_M68K_REG_D7,
                                  UC_M68K_REG_A0, UC_M68K_REG_A1, UC_M68K_REG_A2, UC_M68K_REG_A3,
                                  UC_M68K_REG_A4, UC_M68K_REG_A5, UC_M68K_REG_A6, UC_M68K_REG_A7,
                                  UC_M68K_REG_PC};
    for (int r : kRegs) core_.setReg(r, from.reg(r));

    // SdGate (fresh), then install_mmio over the merged table.
    mem(kPpdsdrD, kPpdsdrD, UC_HOOK_MEM_WRITE, (MB)&IntroBoot::onGateSet, this);
    mem(kPclrrD, kPclrrD, UC_HOOK_MEM_WRITE, (MB)&IntroBoot::onGateClear, this);
    mem(kPpdsdrC, kPpdsdrC, UC_HOOK_MEM_READ, (MB)&IntroBoot::onGateSense, this);
    static const uint32_t kForced[3][2] = {
        {0xEC070004, 0x0D000000}, {0xFC05C02C, 0x100000F0}, {0xEC03802C, 0x80000000}};
    for (const auto& f : kForced) {
        forced_.emplace_back(new Forced{this, f[0], f[1]});
        mem(f[0], f[0] + 3, UC_HOOK_MEM_READ, (MB)&IntroBoot::onForced, forced_.back().get());
    }
    if (!ok) {
        if (why) *why = "the hooks: " + core_.error();
        return false;
    }
    if (settle_) {
        // A stateful checkpoint: the TX channel's queued completions, and the
        // timers rebuilt with clear_stale=False and their saved state claimed.
        tx_pending_ = prev->tx_pending_;
        st_.tx_bytes = prev->st_.tx_bytes;
        st_.tx_transfers = prev->st_.tx_transfers;
        const BootTimers& pt = *prev->timers_;
        timers_.reset(new BootTimers(core_, pt.pit.channels, pt.pit.held, pt.dtim.channels,
                                     pt.dtim.held, false));
        BootTimers& t = *timers_;
        for (int ch = 0; ch < 4; ch++) {
            t.pit.next[ch] = pt.pit.next[ch]; t.pit.has_next[ch] = pt.pit.has_next[ch];
            t.pit.fired[ch] = pt.pit.fired[ch]; t.pit.missed[ch] = pt.pit.missed[ch];
            t.dtim.next[ch] = pt.dtim.next[ch]; t.dtim.has_next[ch] = pt.dtim.has_next[ch];
            t.dtim.fired[ch] = pt.dtim.fired[ch]; t.dtim.missed[ch] = pt.dtim.missed[ch];
        }
        t.pit.now = pt.pit.now; t.pit.pending = pt.pit.pending;
        t.dtim.now = pt.dtim.now; t.dtim.pending = pt.dtim.pending;
        t.dtim.arm = pt.dtim.arm; t.dtim.stale = pt.dtim.stale;
        if (!t.dtim.install(why)) return false;
        if (dsp_ && prev->dsp_ && !dsp_->restoreFrom(*prev->dsp_, why)) return false;
        // settle_ui's counters and its frame counter.
        if (prof_.has("job_pump")) at(prof_.addr("job_pump"), &IntroBoot::onJobPump);
        if (prof_.has("mainloop")) at(prof_.addr("mainloop"), &IntroBoot::onMainloop);
        if (!prof_.has("panel_diff") || !prof_.has("fb_front")) {
            if (why) *why = "this image has no resolved panel_diff/fb_front";
            return false;
        }
        at(prof_.addr("panel_diff"), &IntroBoot::onFrame);
        if (!ok) {
            if (why) *why = "the settle hooks: " + core_.error();
            return false;
        }
        return true;
    }
    // The eDMA legacy kick: a transfer the snapshot resumed with armed.
    uint32_t armed = 0;
    if (prof_.has("uart8_tx_state") && rd32(core_, prof_.addr("uart8_tx_state"), &armed) && armed)
        txRun();

    // boot_to_ui: PIT3 on the intro's channels, DTIM1/3 held.
    timers_.reset(new BootTimers(core_, o.intro_channels, false, {1, 3}, true));
    if (!timers_->dtim.install(why)) return false;
    at(prof_.has("mainloop") ? prof_.addr("mainloop") : kMainloopDefault, &IntroBoot::onMainloop);
    at(prof_.has("intro_done") ? prof_.addr("intro_done") + 2 : kIntroDoneDefault,
       &IntroBoot::onHandover);
    if (!ok) {
        if (why) *why = "the intro hooks: " + core_.error();
        return false;
    }
    return true;
}

bool IntroBoot::spin(uint64_t instrs, uint64_t* executed, std::string* stop) {
    uint64_t done = 0;
    const uint64_t base = timers_->now();
    bool ok = true;
    while (done < instrs) {
        if (core_.pc() == 0) { if (stop) *stop = "pc zero"; ok = false; break; }
        uint64_t step = timers_->step(base + done);
        if (idle_tick_ && idleInLoop() && kIdleEvery < step) step = kIdleEvery;
        if (dsp_) {
            const uint64_t ds = dsp_->step(base + done);
            if (ds && ds < step) step = ds;
        }
        uint64_t ex = 0;
        if (!core_.run(step, &ex)) {
            if (stop) *stop = core_.error();
            ok = false;
            break;
        }
        if (core_.unhandledVector()) {
            if (stop) *stop = "unhandled vector " + std::to_string(core_.unhandledVector());
            ok = false;
            break;
        }
        if (core_.pc() == 0) { if (stop) *stop = "pc zero"; ok = false; break; }
        done += step;
        timers_->setNow(base + done);
        if (idle_tick_) idleSample();
        if (dsp_) dsp_->service(base + done);
        timers_->service(base + done);
    }
    if (executed) *executed = done;
    st_.tx_pending = tx_pending_;
    return ok;
}

namespace {
void put32le(std::vector<uint8_t>& o, uint32_t v) {
    for (int k = 0; k < 4; k++) o.push_back((uint8_t)(v >> (8 * k)));
}
void put64le(std::vector<uint8_t>& o, uint64_t v) {
    for (int k = 0; k < 8; k++) o.push_back((uint8_t)(v >> (8 * k)));
}
}  // namespace

bool IntroBoot::saveImage(std::vector<uint8_t>& o, std::string* why) {
    o.clear();
    // One core's pages, as snapshot.save keeps them: every mapped 1 MiB page
    // (sorted) and the ones that are not all zero. `skip`: a page left out
    // (the DSP's window: the main CPU's snapshot has it).
    struct CoreOut {
        std::vector<uint64_t> ranges;
        std::vector<std::pair<uint64_t, std::vector<uint8_t>>> pages;
    };
    auto collect = [&](Core& c, bool skip_window, CoreOut& out) {
        c.flushPending();
        std::set<uint64_t> bases;
        for (const auto& r : c.mappedRanges())
            for (uint64_t a = r.first & ~(kPageSize - 1); a < r.first + r.second; a += kPageSize)
                if (!(skip_window && a == BootDsp::kDspWindow)) bases.insert(a);
        for (uint64_t a : bases) {
            out.ranges.push_back(a);
            std::vector<uint8_t> p((size_t)kPageSize);
            if (!c.read(a, p.data(), p.size())) {
                if (why) *why = "a page cannot be read";
                return false;
            }
            bool zero = true;
            for (uint8_t b : p) if (b) { zero = false; break; }
            if (!zero) out.pages.emplace_back(a, std::move(p));
        }
        return true;
    };
    CoreOut mc, dc;
    Core* d = dsp_ ? dsp_->dsp() : nullptr;
    if (!collect(core_, false, mc)) return false;
    if (d && !collect(*d, true, dc)) return false;
    const char magic[] = "DGNATIVE2";
    o.insert(o.end(), magic, magic + 9);
    put32le(o, d ? 2 : 1);
    put32le(o, (uint32_t)(mc.pages.size() + dc.pages.size()));
    o.insert(o.end(), {'D', 'G', 'T', 'M'});
    // The timers: per source (Pits, Dtims) the four next - now, or -1.
    put32le(o, 8);
    auto deadlines = [&](const double* next, const bool* has, uint64_t now) {
        for (int ch = 0; ch < 4; ch++) {
            const double dl = has[ch] ? next[ch] - (double)now : -1.0;
            uint64_t u;
            memcpy(&u, &dl, 8);
            put64le(o, u);
        }
    };
    deadlines(timers_->pit.next, timers_->pit.has_next, timers_->pit.now);
    deadlines(timers_->dtim.next, timers_->dtim.has_next, timers_->dtim.now);
    static const int kRegs[18] = {UC_M68K_REG_D0, UC_M68K_REG_D1, UC_M68K_REG_D2, UC_M68K_REG_D3,
                                  UC_M68K_REG_D4, UC_M68K_REG_D5, UC_M68K_REG_D6, UC_M68K_REG_D7,
                                  UC_M68K_REG_A0, UC_M68K_REG_A1, UC_M68K_REG_A2, UC_M68K_REG_A3,
                                  UC_M68K_REG_A4, UC_M68K_REG_A5, UC_M68K_REG_A6, UC_M68K_REG_A7,
                                  UC_M68K_REG_PC, UC_M68K_REG_SR};
    static const uint32_t kMmio[3][2] = {
        {0xEC03802C, 0x80000000}, {0xEC070004, 0x0D000000}, {0xFC05C02C, 0x100000F0}};
    auto writeCore = [&](Core& c, const CoreOut& co, bool main) {
        put32le(o, (uint32_t)co.ranges.size());
        put32le(o, (uint32_t)co.pages.size());
        put32le(o, 18);
        put32le(o, main ? 3 : 0);
        put32le(o, (uint32_t)c.ctlregs().size());
        for (uint64_t a : co.ranges) { put64le(o, a); put64le(o, kPageSize); }
        for (const auto& p : co.pages) {
            put64le(o, p.first);
            o.insert(o.end(), p.second.begin(), p.second.end());
        }
        for (int r : kRegs) { put32le(o, (uint32_t)r); put64le(o, c.reg(r)); }
        if (main)
            for (const auto& m : kMmio) { put64le(o, m[0]); put32le(o, m[1]); }
        for (const auto& kv : c.ctlregs()) { put32le(o, kv.first); put32le(o, kv.second); }
    };
    writeCore(core_, mc, true);
    if (d) writeCore(*d, dc, false);
    if (tx_pending_ > 0) {
        o.insert(o.end(), {'D', 'G', 'T', 'X'});
        put32le(o, (uint32_t)tx_pending_);
    }
    return true;
}

int64_t IntroBoot::dspStatus() {
    uint32_t v = 0;
    if (!prof_.has("dsp_status") || !rd32(core_, prof_.addr("dsp_status"), &v)) return -1;
    return v;
}

int IntroBoot::lit() {
    uint32_t ptr = 0;
    if (!prof_.has("fb_front") || !rd32(core_, prof_.addr("fb_front"), &ptr)) return -1;
    if (!(0x40000000u <= ptr && ptr < 0x50000000u)) return -1;
    uint8_t buf[1024];
    if (!core_.read(ptr, buf, sizeof buf)) return -1;
    int n = 0;
    for (uint8_t b : buf)
        for (; b; b &= (uint8_t)(b - 1)) n++;
    return n;
}

uint32_t IntroBoot::pit3Slot() {
    uint32_t v = 0;
    rd32(core_, kPit3Slot, &v);
    return v;
}

}  // namespace cf
