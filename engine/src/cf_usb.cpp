// M15: the USB OTG device controller and its host (see cf_usb.h).
#include "cf_usb.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace cf {

namespace {

// Register offsets (MCF5441x RM chapter "USB On-the-Go", ChipIdea layout).
constexpr uint32_t GPTIMER0LD = 0x080, GPTIMER0CTRL = 0x084;
constexpr uint32_t USBCMD = 0x140, USBSTS = 0x144, USBINTR = 0x148, FRINDEX = 0x14C;
constexpr uint32_t EPLIST = 0x158, ULPI = 0x170, ENDPTNAK = 0x178, ENDPTNAKEN = 0x17C;
constexpr uint32_t PORTSC = 0x184, OTGSC = 0x1A4;
constexpr uint32_t SETUPSTAT = 0x1AC, PRIME = 0x1B0, FLUSH = 0x1B4, EPSTAT = 0x1B8, COMPLETE = 0x1BC;

constexpr uint32_t STS_UI = 1u << 0, STS_PCI = 1u << 2, STS_URI = 1u << 6, STS_NAKI = 1u << 16,
                   STS_TI0 = 1u << 24;
constexpr uint32_t OTG_BSV = 1u << 11, OTG_ASV = 1u << 9, OTG_BSVIS = 1u << 19, OTG_ASVIS = 1u << 17;

// INTC2 (vector 192 + source).
constexpr uint64_t kIntc2 = 0xFC050000;
constexpr int kSource = 17;
constexpr uint64_t kPendingStep = 2048;

void usb_read(uc_engine*, uc_mem_type, uint64_t address, int, int64_t, void* user) {
    static_cast<UsbOtg*>(user)->onRead(address);
}
void usb_write(uc_engine*, uc_mem_type, uint64_t address, int size, int64_t value, void* user) {
    static_cast<UsbOtg*>(user)->onWrite(address, size, value);
}

inline uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

// USB-MIDI 1.0: the bytes a Code Index Number carries.
int cinBytes(uint8_t cin) {
    static const int n[16] = {0, 0, 2, 3, 3, 1, 2, 3, 3, 3, 3, 3, 2, 2, 3, 1};
    return n[cin & 15];
}

}  // namespace

void UsbOtg::logf(const char* fmt, ...) {
    if (!log_) return;
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    log_(log_ctx_, buf);
}

uint32_t UsbOtg::rd32(uint64_t a) {
    uint8_t b[4] = {0, 0, 0, 0};
    core_.read(a, b, 4);
    return be32(b);
}

void UsbOtg::wr32(uint64_t a, uint32_t v) {
    const uint8_t b[4] = {(uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
    core_.write(a, b, 4);
}

bool UsbOtg::install() {
    if (!core_.raw()) return false;
    uint8_t page[0x200];
    if (!core_.read(kBase, page, sizeof page)) return false;   // the page is not mapped
    for (uint32_t off = 0; off < 0x200; off += 4) set(off, be32(page + off));
    // The cable starts out: no session, nothing pending on the wire.
    set(OTGSC, reg(OTGSC) & ~(OTG_BSV | OTG_ASV | 0x00FF0000u));
    set(USBSTS, 0);
    set(SETUPSTAT, 0);
    set(COMPLETE, 0);
    set(EPSTAT, 0);
    set(ENDPTNAK, 0);
    using CB = void*;
    if (!core_.installWriteHook(kBase, kBase + 0x1FF, UC_HOOK_MEM_READ, (CB)&usb_read, this) ||
        !core_.installWriteHook(kBase, kBase + 0x1FF, UC_HOOK_MEM_WRITE, (CB)&usb_write, this))
        return false;
    // A machine restored while the firmware still had the controller
    // running (RS) sees the cable go first, then come back.
    state_ = (reg(USBCMD) & 1) ? kTeardown : kUnplugged;
    installed_ = true;
    return true;
}

void UsbOtg::onRead(uint64_t address) {
    const uint32_t off = (uint32_t)(address - kBase) & ~3u;
    if (off == FRINDEX) set(FRINDEX, (uint32_t)(now_ms_ * 8.0) & 0x3FFF);
    wr32(kBase + off, reg(off));
}

void UsbOtg::onWrite(uint64_t address, int size, int64_t value) {
    uint32_t off = (uint32_t)(address - kBase);
    uint32_t val = (uint32_t)value;
    if (size != 4 || (off & 3)) {
        // Byte / word stores: merge into the register (none is W1C-sensitive
        // in the measured drivers).
        const uint32_t base = off & ~3u, sh = (4 - (off & 3) - (uint32_t)size) * 8;
        const uint32_t mask = (size >= 4 ? 0xFFFFFFFFu : ((1u << (8 * size)) - 1)) << sh;
        val = (reg(base) & ~mask) | ((val << sh) & mask);
        off = base;
    }
    const uint32_t old = reg(off);
    uint32_t now = val;
    switch (off) {
    case USBSTS: case SETUPSTAT: case COMPLETE: case ENDPTNAK:
        now = old & ~val;
        break;
    case OTGSC:
        // Status bits 16-23 are W1C; the read-only state bits 8-15 stay ours.
        now = (val & 0xFF0000FFu & ~0x00FF0000u) | (old & 0x0000FF00u) | (old & 0x00FF0000u & ~val) |
              (val & 0xFF000000u);
        break;
    case PRIME:
        set(EPSTAT, reg(EPSTAT) | val);
        now = 0;
        break;
    case FLUSH:
        set(EPSTAT, reg(EPSTAT) & ~val);
        now = 0;
        break;
    case USBCMD:
        now = val & ~0x2u;   // RST completes at once
        if (val & 0x2u) {
            set(EPSTAT, 0); set(SETUPSTAT, 0); set(COMPLETE, 0); set(USBSTS, 0);
        }
        break;
    case ULPI:
        if (val & 0x40000000u) {
            const uint8_t r = (uint8_t)(val >> 16);
            if (val & 0x20000000u) {
                ulpi_regs_[r] = (uint8_t)val;
                now = (val & 0x00FF00FFu) | 0x08000000u;
            } else {
                now = (val & 0x00FF0000u) | ((uint32_t)ulpi_regs_[r] << 8) | 0x08000000u;
            }
        } else {
            now = val & ~0x40000000u;
        }
        break;
    default:
        break;
    }
    set(off, now);
    // The store that follows lands `value`; the read hook puts the truth back.
}

bool UsbOtg::line() const {
    const uint32_t otg = reg(OTGSC);
    return (reg(USBSTS) & reg(USBINTR)) != 0 || (((otg >> 16) & (otg >> 24)) & 0xFF) != 0;
}

void UsbOtg::tickTimer(double now) {
    const uint32_t ctrl = reg(GPTIMER0CTRL);
    if (!(ctrl & 0x80000000u) || state_ == kUnplugged) { gpt_next_ = -1; return; }
    const double period = ((reg(GPTIMER0LD) & 0xFFFFFF) + 1) / 1000.0;
    if (gpt_next_ < 0) { gpt_next_ = now + period; return; }
    if (now >= gpt_next_) {
        irq(STS_TI0);
        const double behind = now - gpt_next_;
        gpt_next_ += period * ((int)(behind / period) + 1);
        if (!(ctrl & 0x01000000u)) set(GPTIMER0CTRL, ctrl & ~0x80000000u);
    }
}

void UsbOtg::readBuf(uint32_t td, uint32_t n, std::vector<uint8_t>& out) {
    uint32_t bufs[5];
    for (int i = 0; i < 5; i++) bufs[i] = rd32(td + 8 + 4 * i);
    uint32_t a = bufs[0];
    int i = 0;
    while (n) {
        const uint32_t room = 0x1000 - (a & 0xFFF), k = n < room ? n : room;
        const size_t at = out.size();
        out.resize(at + k);
        core_.read(a, out.data() + at, k);
        n -= k;
        if (n && ++i < 5) a = bufs[i] & ~0xFFFu; else if (n) break;
    }
}

void UsbOtg::writeBuf(uint32_t td, const uint8_t* data, uint32_t n) {
    uint32_t bufs[5];
    for (int i = 0; i < 5; i++) bufs[i] = rd32(td + 8 + 4 * i);
    uint32_t a = bufs[0];
    int i = 0;
    while (n) {
        const uint32_t room = 0x1000 - (a & 0xFFF), k = n < room ? n : room;
        core_.write(a, data, k);
        data += k; n -= k;
        if (n && ++i < 5) a = bufs[i] & ~0xFFFu; else if (n) break;
    }
}

// Complete what is primed: IN dTDs are drained to the host; OUT dTDs take the
// host's data (ep0's status stage completes empty once its data stage is in).
bool UsbOtg::runDtds(double now) {
    bool progressed = false;
    // The host keeps polling the MIDI IN endpoint: a poll of an unprimed IN
    // endpoint is a NAK.
    if (state_ == kConfigured && in_ep_ > 0) {
        const uint32_t bit = 1u << (16 + in_ep_);
        if (!(reg(EPSTAT) & bit) && !(reg(ENDPTNAK) & bit)) {
            set(ENDPTNAK, reg(ENDPTNAK) | bit);
            if (reg(ENDPTNAKEN) & bit) irq(STS_NAKI);
        }
    }
    // ep0 IN before ep0 OUT: a control read's data stage precedes its status.
    static const int order[] = {16, 0, 17, 1, 18, 2, 19, 3, 20, 4, 21, 5};
    for (int bit : order) {
        if (!(reg(EPSTAT) & (1u << bit))) continue;
        const bool in = bit >= 16;
        const int ep = bit & 15;
        // A primed MIDI OUT endpoint waits for the host's data: with none
        // queued there is nothing to read (it stays primed on every step).
        if (!in && ep != 0 && (ep != out_ep_ || to_dev_.empty())) continue;
        const uint64_t q = dqh(ep, in);
        const uint32_t td = rd32(q + 0x08);
        if (td & 1) continue;
        const uint32_t tok = rd32(td + 4);
        if (!(tok & 0x80)) continue;
        const uint32_t total = (tok >> 16) & 0x7FFF;
        uint32_t left = 0;
        if (in) {
            std::vector<uint8_t> data;
            readBuf(td, total, data);
            if (ep == 0) {
                if (!ctl_.empty()) {
                    Control& c = ctl_.front();
                    c.in.insert(c.in.end(), data.begin(), data.end());
                    if (c.setup[0] & 0x80) c.stage = 2;          // data stage in
                    else c.stage = 3;                             // status of a no-data request
                }
            } else {
                in_pkts_.insert(in_pkts_.end(), data.begin(), data.end());
            }
        } else if (ep == 0) {
            if (total == 0 || ctl_.empty() || ctl_.front().stage >= 2) {
                if (!ctl_.empty() && ctl_.front().stage == 2) ctl_.front().stage = 3;
                left = total;     // an empty status packet
            } else {
                continue;         // the status waits for the data stage
            }
        } else {
            if (ep != out_ep_ || to_dev_.empty()) continue;
            std::vector<uint8_t>& burst = to_dev_.front();
            const uint32_t n = (uint32_t)(burst.size() < total ? burst.size() : total);
            writeBuf(td, burst.data(), n);
            burst.erase(burst.begin(), burst.begin() + n);
            if (burst.empty()) to_dev_.pop_front();
            left = total - n;
        }
        const uint32_t done_tok = (tok & ~0x7FFF00FFu) | (left << 16);
        wr32(td + 4, done_tok);
        const uint32_t next = rd32(td);
        wr32(q + 0x04, td);
        wr32(q + 0x08, next);
        wr32(q + 0x0C, done_tok);
        if (next & 1) set(EPSTAT, reg(EPSTAT) & ~(1u << bit));
        set(COMPLETE, reg(COMPLETE) | (1u << bit));
        if (tok & 0x8000) irq(STS_UI);
        progressed = true;
    }
    (void)now;
    return progressed;
}

void UsbOtg::startControl(const uint8_t setup[8], int tag) {
    Control c;
    memcpy(c.setup, setup, 8);
    c.tag = tag;
    ctl_.push_back(c);
}

void UsbOtg::parseConfig(const std::vector<uint8_t>& cfg) {
    // The first MIDI streaming interface (class 1, subclass 3) and its bulk
    // endpoints.
    bool midi = false;
    for (size_t i = 0; i + 1 < cfg.size() && cfg[i] >= 2; i += cfg[i]) {
        const uint8_t len = cfg[i], type = cfg[i + 1];
        if (type == 4 && len >= 9) midi = cfg[i + 5] == 1 && cfg[i + 6] == 3;
        if (type == 5 && len >= 7 && midi && (cfg[i + 3] & 3) == 2) {
            const uint8_t addr = cfg[i + 2];
            if (addr & 0x80) { if (in_ep_ < 0) in_ep_ = addr & 15; }
            else if (out_ep_ < 0) out_ep_ = addr & 15;
        }
    }
}

void UsbOtg::controlDone(Control& c) {
    switch (c.tag) {
    case 1:      // the device descriptor
        if (c.in.size() >= 12) pid_ = (uint16_t)(c.in[10] | (c.in[11] << 8));
        break;
    case 2: {    // the configuration's header -> its whole length
        if (c.in.size() >= 4) {
            const uint16_t total = (uint16_t)(c.in[2] | (c.in[3] << 8));
            const uint8_t s[8] = {0x80, 6, 0, 2, 0, 0, (uint8_t)total, (uint8_t)(total >> 8)};
            Control c3; memcpy(c3.setup, s, 8); c3.tag = 3; ctl_.push_front(c3);   // next, before the rest
        }
        break;
    }
    case 3:
        cfg_ = c.in;
        parseConfig(cfg_);
        break;
    case 4:      // the product string
        product_.clear();
        for (size_t i = 2; i + 1 < c.in.size(); i += 2) product_ += (char)c.in[i];
        break;
    case 5:      // SET_CONFIGURATION
        state_ = kConfigured;
        logf("[usb] configured: %s (PID %04X), MIDI OUT ep%d IN ep%d", product_.c_str(), pid_,
             out_ep_, in_ep_);
        break;
    default:
        break;
    }
}

void UsbOtg::host(double now) {
    switch (state_) {
    case kTeardown:
        // The firmware had the cable from a saved machine: take it away.
        set(OTGSC, (reg(OTGSC) & ~(OTG_BSV | OTG_ASV)) | OTG_BSVIS | OTG_ASVIS);
        state_ = kUnplugged;
        t_next_ = now + 50;
        return;
    case kUnplugged:
        if (!want_plugged_ || now < t_next_) return;
        set(OTGSC, reg(OTGSC) | OTG_BSV | OTG_ASV | OTG_BSVIS | OTG_ASVIS);
        state_ = kWaitRun;
        t_next_ = now + 1000;    // the driver gets a second to start
        logf("[usb] the cable is in");
        return;
    case kWaitRun:
        if (reg(USBCMD) & 1) {
            state_ = kReset;
            t_next_ = now + 5;
        } else if (now >= t_next_) {
            t_next_ = now + 1000;   // keep waiting; the driver may start later
        }
        return;
    case kReset:
        if (now < t_next_) return;
        set(PORTSC, (reg(PORTSC) & ~(3u << 26)) | (2u << 26) | 1u);   // high speed, connected
        irq(STS_URI | STS_PCI);
        state_ = kEnumerate;
        t_next_ = now + 20;
        ctl_.clear();
        out_ep_ = in_ep_ = -1;
        {
            static const uint8_t s1[8] = {0x80, 6, 0, 1, 0, 0, 64, 0};
            static const uint8_t s2[8] = {0x00, 5, 5, 0, 0, 0, 0, 0};
            static const uint8_t s3[8] = {0x80, 6, 0, 2, 0, 0, 9, 0};
            static const uint8_t s4[8] = {0x80, 6, 2, 3, 0x09, 0x04, 0xFF, 0};
            static const uint8_t s5[8] = {0x00, 9, 1, 0, 0, 0, 0, 0};
            startControl(s1, 1);
            startControl(s2, 0);
            startControl(s3, 2);
            startControl(s4, 4);
            startControl(s5, 5);
        }
        return;
    case kEnumerate:
    case kConfigured:
        if (!want_plugged_) {
            set(OTGSC, (reg(OTGSC) & ~(OTG_BSV | OTG_ASV)) | OTG_BSVIS | OTG_ASVIS);
            state_ = kUnplugged;
            t_next_ = now + 50;
            logf("[usb] the cable is out");
            return;
        }
        if (ctl_.empty() || now < t_next_) return;
        {
            Control& c = ctl_.front();
            if (c.stage == 0) {
                // The setup packet: its two words little-endian in dQH0+0x28.
                const uint8_t le[8] = {c.setup[3], c.setup[2], c.setup[1], c.setup[0],
                                       c.setup[7], c.setup[6], c.setup[5], c.setup[4]};
                core_.write(dqh(0, false) + 0x28, le, 8);
                set(SETUPSTAT, reg(SETUPSTAT) | 1);
                irq(STS_UI);
                c.stage = 1;
                t_next_ = now + 200;     // a stalled request is given up on
            } else if (c.stage == 3) {
                Control done = c;
                ctl_.pop_front();
                controlDone(done);
                t_next_ = now + 1;
            } else if (now >= t_next_) {
                logf("[usb] a control request %02X %02X timed out", c.setup[0], c.setup[1]);
                ctl_.pop_front();
                t_next_ = now + 1;
            }
        }
        return;
    }
}

void UsbOtg::midiToDevice(const uint8_t* data, size_t n) {
    // MIDI bytes -> USB-MIDI 1.0 event packets on cable 0 (the byte stream
    // may split a message anywhere; the state carries over).
    std::vector<uint8_t> pk;
    auto emit = [&](uint8_t cin, const uint8_t* b, int k) {
        pk.push_back(cin);
        for (int j = 0; j < 3; j++) pk.push_back(j < k ? b[j] : 0);
    };
    for (size_t i = 0; i < n; i++) {
        const uint8_t b = data[i];
        if (b >= 0xF8) { emit(0x0F, &b, 1); continue; }          // real time, anywhere
        if (in_sysex_) {
            if (b == 0xF7 || b >= 0x80) {
                if (b == 0xF7) sysex_.push_back(b);
                const int k = (int)sysex_.size();
                if (k) emit((uint8_t)(k == 1 ? 0x05 : k == 2 ? 0x06 : 0x07), sysex_.data(), k);
                sysex_.clear();
                in_sysex_ = false;
                if (b == 0xF7) continue;
            } else {
                sysex_.push_back(b);
                if (sysex_.size() == 3) { emit(0x04, sysex_.data(), 3); sysex_.clear(); }
                continue;
            }
        }
        if (b == 0xF0) { in_sysex_ = true; sysex_.assign(1, b); running_ = 0; continue; }
        if (b >= 0x80) {
            msg_.assign(1, b);
            running_ = b < 0xF0 ? b : 0;
            need_ = (b >= 0xF0) ? (b == 0xF2 ? 3 : (b == 0xF1 || b == 0xF3) ? 2 : 1)
                                : (((b & 0xF0) == 0xC0 || (b & 0xF0) == 0xD0) ? 2 : 3);
        } else {
            if (msg_.empty()) {
                if (!running_) continue;          // a stray data byte
                msg_.assign(1, running_);
                need_ = (((running_ & 0xF0) == 0xC0 || (running_ & 0xF0) == 0xD0) ? 2 : 3);
            }
            msg_.push_back(b);
        }
        if ((int)msg_.size() >= need_) {
            const uint8_t s = msg_[0];
            uint8_t cin;
            if (s < 0xF0) cin = s >> 4;
            else if (need_ == 1) cin = 0x05;
            else cin = (uint8_t)need_;      // 2 -> CIN 2, 3 -> CIN 3
            emit(cin, msg_.data(), need_);
            msg_.clear();
        }
    }
    if (!pk.empty()) to_dev_.push_back(std::move(pk));
}

void UsbOtg::takeMidiFromDevice(std::vector<uint8_t>& out) {
    out.insert(out.end(), from_dev_.begin(), from_dev_.end());
    from_dev_.clear();
}

uint64_t UsbOtg::step(uint64_t done, uint64_t remaining) {
    if (!installed_) return remaining;
    uint64_t step = remaining;
    if (line()) step = remaining < kPendingStep ? remaining : kPendingStep;
    // The host's next action and the timer's next tick land on a boundary.
    const double now = ms(done);
    auto until = [&](double t) {
        if (t <= now) return (uint64_t)1;
        return (uint64_t)((t - now) * (double)ips_ / 1000.0) + 1;
    };
    if (state_ != kUnplugged || want_plugged_) {
        // The host's clock counts only while it has an action waiting: once
        // enumerated (no control request queued) t_next_ lies in the past,
        // and honouring it made every step ONE instruction (M15's CPU eater).
        const bool host_due = (state_ != kEnumerate && state_ != kConfigured) || !ctl_.empty() ||
                              !want_plugged_;
        if (host_due) {
            const uint64_t h = until(t_next_);
            if (h < step) step = h;
        }
        if (gpt_next_ >= 0) {
            const uint64_t g = until(gpt_next_);
            if (g < step) step = g;
        }
        if (state_ == kConfigured && !to_dev_.empty() && step > kPendingStep) step = kPendingStep;
    }
    return step;
}

bool UsbOtg::service(Core& core, uint64_t done) {
    if (!installed_) return false;
    now_ms_ = ms(done);
    if (state_ == kUnplugged && !want_plugged_) return false;
    host(now_ms_);
    tickTimer(now_ms_);
    runDtds(now_ms_);
    // IN packets -> MIDI bytes.
    for (size_t k = 0; k + 4 <= in_pkts_.size(); k += 4) {
        const int n = cinBytes(in_pkts_[k]);
        for (int j = 0; j < n; j++) from_dev_.push_back(in_pkts_[k + 1 + j]);
    }
    in_pkts_.erase(in_pkts_.begin(), in_pkts_.begin() + (in_pkts_.size() & ~(size_t)3));
    if (!line()) return false;
    int lvl = -1;
    {
        uint8_t icr = 0;
        if (core.read(kIntc2 + 0x40 + kSource, &icr, 1)) lvl = icr & 7;
        uint8_t imr[8] = {0};
        if (lvl > 0 && core.read(kIntc2 + 0x08, imr, 8) && ((be32(imr + 4) >> kSource) & 1)) lvl = -1;
    }
    if (lvl <= 0) return false;
    const uint32_t ipl = (core.reg(UC_M68K_REG_SR) >> 8) & 0x07;
    if ((int)ipl >= lvl) return false;
    return core.raiseVector(kVector, lvl);
}

}  // namespace cf
