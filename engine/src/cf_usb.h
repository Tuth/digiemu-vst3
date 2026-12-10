// M15: the MCF5441x USB OTG controller in device mode (a ChipIdea core at
// 0xFC0B0000) and a small USB host on the other end of the cable.
//
// The mk1's USB-MIDI is the ColdFire's own: MAIN OS carries Elektron device
// descriptors (VID 0x1935) and a ChipIdea device driver (its ISR is vector
// 209, INTC2 source 17; the deferred work runs on INTC1 software source 6,
// vector 134, which ForcedIrqs delivers). Elektron Transfer speaks SysEx over
// that USB-MIDI interface; over the DIN jack the firmware does not answer it.
//
// What is modelled (measured against both firmwares, scratchpad m15 notes):
//  * the registers 0x000-0x1FF are kept in a shadow: a read hook writes the
//    shadow into the page before the load, a write hook applies the
//    register's semantics (W1C status registers, PRIME -> ENDPTSTAT, FLUSH,
//    the self-clearing USBCMD RST, the ULPI viewport's run bit);
//  * the endpoint queue heads (dQH, 64 bytes each from ENDPOINTLISTADDR,
//    ep0 OUT, ep0 IN, ep1 OUT, ...) and transfer descriptors (dTD) the
//    firmware builds in its own memory, big-endian; the setup buffer at
//    dQH0+0x28 holds the 8 setup bytes as two little-endian words (the
//    driver BYTEREVs them);
//  * GPTIMER0 (LD 0x80, CTRL 0x84: RUN|REPEAT, a period of LD+1 us) setting
//    USBSTS TI0 (bit 24): the USB-MIDI class flushes its IN data from it;
//  * the host's IN polling: an IN endpoint the host polls while it is not
//    primed shows in ENDPTNAK (0x178), as on the wire;
//  * FRINDEX counts microframes (8 per emulated ms).
//
// The host: plug (OTGSC B-session valid), bus reset (high speed), the
// standard enumeration (device / configuration descriptors, SET_ADDRESS,
// SET_CONFIGURATION), then the USB-MIDI 1.0 bulk endpoints of the first
// MIDI streaming interface: MIDI bytes in -> 4-byte event packets on the
// OUT endpoint, IN packets -> MIDI bytes out.
#ifndef CF_USB_H
#define CF_USB_H

#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "cf_engine.h"

namespace cf {

class UsbOtg {
public:
    static constexpr uint64_t kBase = 0xFC0B0000;
    static constexpr uint16_t kVector = 209;

    UsbOtg(Core& main, uint64_t ips) : core_(main), ips_(ips) {}
    bool install();
    // The scheduler's source interface (the upstream's async event shape).
    uint64_t step(uint64_t done, uint64_t remaining);
    bool service(Core& core, uint64_t done);

    // The host side - the worker thread only (the guest's memory).
    void plug(bool on) { want_plugged_ = on; }
    void midiToDevice(const uint8_t* data, size_t n);
    // Drains what the device sent (MIDI bytes, SysEx whole).
    void takeMidiFromDevice(std::vector<uint8_t>& out);
    bool configured() const { return state_ == kConfigured; }
    const std::string& product() const { return product_; }
    uint16_t productId() const { return pid_; }
    void setLog(void (*cb)(void*, const char*), void* ctx) { log_ = cb; log_ctx_ = ctx; }

    // The hook bodies (public for the C callbacks).
    void onRead(uint64_t address);
    void onWrite(uint64_t address, int size, int64_t value);

private:
    enum State { kUnplugged, kTeardown, kWaitRun, kReset, kEnumerate, kConfigured };
    struct Control {
        uint8_t setup[8];
        std::vector<uint8_t> in;     // what the data stage brought
        int stage = 0;               // 0 not sent, 1 sent, 2 data done, 3 done
        int tag = 0;
    };
    uint32_t reg(uint32_t off) const { return r_[off >> 2]; }
    void set(uint32_t off, uint32_t v) { r_[off >> 2] = v; }
    void irq(uint32_t bits) { set(0x144, reg(0x144) | bits); }
    bool line() const;
    uint32_t rd32(uint64_t a);
    void wr32(uint64_t a, uint32_t v);
    uint64_t dqh(int ep, bool in) const { return reg(0x158) + (uint64_t)(ep * 2 + (in ? 1 : 0)) * 64; }
    double ms(uint64_t done) const { return 1000.0 * (double)done / (double)ips_; }
    void tickTimer(double now_ms);
    bool runDtds(double now_ms);
    void readBuf(uint32_t td, uint32_t n, std::vector<uint8_t>& out);
    void writeBuf(uint32_t td, const uint8_t* data, uint32_t n);
    void host(double now_ms);
    void startControl(const uint8_t setup[8], int tag);
    void controlDone(Control& c);
    void parseConfig(const std::vector<uint8_t>& cfg);
    void logf(const char* fmt, ...);

    Core& core_;
    uint64_t ips_;
    uint32_t r_[0x200 / 4] = {};
    bool installed_ = false;
    bool want_plugged_ = false;
    State state_ = kUnplugged;
    double t_next_ = 0;              // the host's next action (ms)
    double gpt_next_ = -1;
    double now_ms_ = 0;
    std::deque<Control> ctl_;
    std::vector<uint8_t> cfg_;
    int out_ep_ = -1, in_ep_ = -1;
    uint16_t pid_ = 0;
    std::string product_;
    std::deque<std::vector<uint8_t>> to_dev_;    // USB-MIDI packet bursts
    std::vector<uint8_t> from_dev_;              // MIDI bytes the device sent
    std::vector<uint8_t> sysex_;                 // a SysEx's bytes not yet in a packet
    bool in_sysex_ = false;
    std::vector<uint8_t> msg_;                   // a channel/system message being assembled
    int need_ = 0;
    uint8_t running_ = 0;
    std::vector<uint8_t> in_pkts_;               // IN packets not yet decoded
    uint8_t ulpi_regs_[256] = {};
    void (*log_)(void*, const char*) = nullptr;
    void* log_ctx_ = nullptr;
};

}  // namespace cf

#endif  // CF_USB_H
