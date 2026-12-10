// M15: the virtual MIDI port pair (see vst3_vmidi.h).
#include "vst3_vmidi.h"

#include <windows.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "cf_host.h"

namespace digiemu {

namespace {

// teVirtualMIDI's C API (the SDK's teVirtualMIDI.h).
typedef void(CALLBACK* VmDataCb)(void* port, LPBYTE data, DWORD length, DWORD_PTR instance);
typedef void*(CALLBACK* VmCreate)(LPCWSTR name, VmDataCb cb, DWORD_PTR instance, DWORD max_sysex,
                                  DWORD flags);
typedef void(CALLBACK* VmClose)(void* port);
typedef BOOL(CALLBACK* VmSend)(void* port, LPBYTE data, DWORD length);
constexpr DWORD kParseRx = 1, kParseTx = 2, kBoth = 12;
constexpr DWORD kMaxSysex = 65535;

struct Api {
    HMODULE dll = nullptr;
    VmCreate create = nullptr;
    VmClose close = nullptr;
    VmSend send = nullptr;
    bool load() {
        if (dll) return create && close && send;
        dll = LoadLibraryW(L"teVirtualMIDI64.dll");
        if (!dll) return false;
        create = (VmCreate)GetProcAddress(dll, "virtualMIDICreatePortEx2");
        close = (VmClose)GetProcAddress(dll, "virtualMIDIClosePort");
        send = (VmSend)GetProcAddress(dll, "virtualMIDISendData");
        return create && close && send;
    }
};
Api& api() {
    static Api a;
    return a;
}

void CALLBACK onDataThunk(void*, LPBYTE data, DWORD length, DWORD_PTR instance) {
    if (data && length) reinterpret_cast<VirtualMidiPort*>(instance)->onData(data, length);
}

std::wstring widen(const std::string& s) {
    std::wstring w;
    for (char c : s) w += (wchar_t)(unsigned char)c;
    return w;
}

// DIGIEMU_USB_TRACE=1: both directions into %TEMP%\digiemu-usb.log (the
// first 48 bytes of each message).
void trace(const char* dir, const uint8_t* d, size_t n) {
    static FILE* f = nullptr;
    static bool tried = false;
    if (!tried) {
        tried = true;
        if (getenv("DIGIEMU_USB_TRACE")) {
            char path[MAX_PATH + 32];
            const DWORD k = GetTempPathA(MAX_PATH, path);
            if (k && k <= MAX_PATH) { strcat(path, "digiemu-usb.log"); f = fopen(path, "a"); }
        }
    }
    if (!f) return;
    fprintf(f, "%llu %s %zu:", (unsigned long long)GetTickCount64(), dir, n);
    for (size_t i = 0; i < n && i < 48; i++) fprintf(f, " %02x", d[i]);
    fprintf(f, n > 48 ? " ...\n" : "\n");
    fflush(f);
}

}  // namespace

bool VirtualMidiPort::open(const std::string& name, cf::Host* host, std::string* why) {
    close();
    if (!api().load()) {
        if (why) *why = "no teVirtualMIDI driver (install loopMIDI)";
        return false;
    }
    for (int k = 1; k <= 8 && !port_; k++) {
        const std::string n = k == 1 ? name : name + " " + std::to_string(k);
        port_ = api().create(widen(n).c_str(), &onDataThunk, (DWORD_PTR)this, kMaxSysex,
                             kParseRx | kParseTx | kBoth);
        if (port_) name_ = n;
        else if (GetLastError() != ERROR_ALREADY_EXISTS) break;
    }
    if (!port_) {
        if (why) *why = "the port could not be created (error " + std::to_string(GetLastError()) + ")";
        return false;
    }
    host_ = host;
    running_ = true;
    thread_ = std::thread([this] { pump(); });
    return true;
}

void VirtualMidiPort::close() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (port_) {
        api().close(port_);
        port_ = nullptr;
    }
    host_ = nullptr;
}

void VirtualMidiPort::onData(const uint8_t* data, size_t n) {
    in_ += n;
    trace("in ", data, n);
    if (host_) host_->usbIn(data, n);
}

// Whole messages only (the driver parses what is sent): a SysEx may arrive
// over several IN transfers.
void VirtualMidiPort::sendMessages(const std::vector<uint8_t>& bytes) {
    for (uint8_t b : bytes) {
        if (b >= 0xF8) {                       // real time, never inside anything
            api().send(port_, &b, 1);
            out_ += 1;
            continue;
        }
        if (b == 0xF0) { pending_.assign(1, b); in_sysex_ = true; continue; }
        if (in_sysex_) {
            pending_.push_back(b);
            if (b == 0xF7) {
                api().send(port_, pending_.data(), (DWORD)pending_.size());
                trace("out", pending_.data(), pending_.size());
                out_ += pending_.size();
                pending_.clear();
                in_sysex_ = false;
            }
            continue;
        }
        if (b >= 0x80) pending_.assign(1, b);
        else if (!pending_.empty()) pending_.push_back(b);
        else continue;
        const uint8_t s = pending_[0];
        size_t need = 3;
        if (s >= 0xF0) need = s == 0xF2 ? 3 : (s == 0xF1 || s == 0xF3) ? 2 : 1;
        else if ((s & 0xF0) == 0xC0 || (s & 0xF0) == 0xD0) need = 2;
        if (pending_.size() >= need) {
            api().send(port_, pending_.data(), (DWORD)need);
            out_ += need;
            // running status: keep the status byte for the next data bytes
            pending_.assign(1, s);
            if (s >= 0xF0) pending_.clear();
        }
    }
}

void VirtualMidiPort::pump() {
    std::vector<uint8_t> got;
    while (running_.load()) {
        got.clear();
        // Blocks until the device sends (the worker wakes it) - no polling;
        // the timeout only lets close() end the thread.
        if (host_) host_->usbWait(got, 50);
        if (!got.empty()) sendMessages(got);
    }
}

}  // namespace digiemu
