#include "vst3_bridge.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#ifdef _WIN32
#include <windows.h>
#endif

namespace digiemu {

namespace {
// gui_server.py's layout.
const char kMagic[8] = {'D', 'G', 'B', 'R', 'I', 'D', 'G', '1'};
constexpr size_t OFF_VERSION = 8, OFF_CAP = 16, OFF_HEAD = 32, OFF_TAIL = 40,
                 OFF_FLAGS = 48, OFF_FB_SEQ = 56, OFF_FB_VER = 64, OFF_IN_HEAD = 72,
                 OFF_IN_TAIL = 80, OFF_CONTROL = 96, OFF_STATUS = 128, STATUS_LEN = 128,
                 OFF_FB = 256, FB_LEN = 1024, OFF_INPUT = 1280, INPUT_SLOTS = 256,
                 OFF_AUDIO = 4096;
constexpr uint64_t FLAG_RUNNING = 1, FLAG_STOPPED = 2, FLAG_FAILED = 4;
constexpr uint64_t kCapacity = 48000;          // 1 s of ring
constexpr uint64_t kPrime = 2400;              // 50 ms before playback starts
constexpr uint64_t kMaxFill = 12000;           // 250 ms: past it, skip ahead
std::atomic<unsigned> g_serial{0};

std::string quote(const std::string& s) { return "\"" + s + "\""; }
}  // namespace

Bridge::~Bridge() { stop(); }

uint64_t Bridge::u64(size_t off) const {
    uint64_t v;
    std::memcpy(&v, base_ + off, 8);      // aligned 8-byte load: atomic on x64
    return v;
}

void Bridge::set(size_t off, uint64_t v) { std::memcpy(base_ + off, &v, 8); }

bool Bridge::start(const Config& cfg) {
#ifdef _WIN32
    stop();
    fail_.clear();
    size_ = OFF_AUDIO + (size_t)kCapacity * 4;
    char name[96];
    snprintf(name, sizeof(name), "digiemu-bridge-%lu-%u-%llu", GetCurrentProcessId(),
             g_serial.fetch_add(1), (unsigned long long)GetTickCount64());
    map_ = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
                              (DWORD)size_, name);
    if (!map_) { fail_ = "shared memory could not be created"; return false; }
    base_ = (uint8_t*)MapViewOfFile(map_, FILE_MAP_ALL_ACCESS, 0, 0, size_);
    if (!base_) {
        CloseHandle(map_); map_ = nullptr;
        fail_ = "shared memory could not be mapped";
        return false;
    }
    std::memset(base_, 0, OFF_AUDIO);
    cap_ = kCapacity;
    set(OFF_VERSION, 1);
    set(OFF_CAP, cap_);
    std::memcpy(base_, kMagic, 8);
    primed_ = false;

    std::string cmd = quote(cfg.python) + " -u " + quote(cfg.server) + " --shm " + name +
                      " --shm-size " + std::to_string(size_) + " --parent-pid " +
                      std::to_string(GetCurrentProcessId());
    if (!cfg.work.empty()) cmd += " --work " + quote(cfg.work);
    if (!cfg.src.empty()) cmd += " --src " + quote(cfg.src);
    if (!cfg.device.empty()) cmd += " --device " + quote(cfg.device);
    if (!cfg.os.empty()) cmd += " --os " + quote(cfg.os);

    SECURITY_ATTRIBUTES sa{sizeof(sa), nullptr, TRUE};
    HANDLE logf = INVALID_HANDLE_VALUE;
    if (!cfg.log.empty())
        logf = CreateFileA(cfg.log.c_str(), GENERIC_WRITE, FILE_SHARE_READ, &sa,
                           CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    STARTUPINFOA si{};
    si.cb = sizeof(si);
    if (logf != INVALID_HANDLE_VALUE) {
        si.dwFlags = STARTF_USESTDHANDLES;
        si.hStdOutput = logf;
        si.hStdError = logf;
        si.hStdInput = nullptr;
    }
    PROCESS_INFORMATION pi{};
    std::string mutable_cmd = cmd;
    const BOOL ok = CreateProcessA(nullptr, &mutable_cmd[0], nullptr, nullptr,
                                   logf != INVALID_HANDLE_VALUE, CREATE_NO_WINDOW,
                                   nullptr, nullptr, &si, &pi);
    if (logf != INVALID_HANDLE_VALUE) CloseHandle(logf);
    if (!ok) {
        fail_ = "the engine process could not be started (" + cfg.python + ")";
        return false;
    }
    CloseHandle(pi.hThread);
    process_ = pi.hProcess;
    return true;
#else
    (void)cfg;
    fail_ = "the bridge is Windows-only";
    return false;
#endif
}

void Bridge::stop() {
#ifdef _WIN32
    if (base_) set(OFF_CONTROL, 1);
    if (process_) {
        // A running server stops its emulator cleanly (it sees the flag
        // within ~4 ms); one still booting holds nothing worth saving (the
        // card lives in its memory), so it is not waited for.
        const bool running = base_ && (u64(OFF_FLAGS) & FLAG_RUNNING);
        if (!running || WaitForSingleObject((HANDLE)process_, 2000) != WAIT_OBJECT_0)
            TerminateProcess((HANDLE)process_, 1);
        WaitForSingleObject((HANDLE)process_, 1000);
        CloseHandle((HANDLE)process_);
        process_ = nullptr;
    }
    if (base_) { UnmapViewOfFile(base_); base_ = nullptr; }
    if (map_) { CloseHandle((HANDLE)map_); map_ = nullptr; }
#endif
}

Bridge::State Bridge::state() const {
    if (!base_) return fail_.empty() ? kNone : kFailed;
    const uint64_t f = u64(OFF_FLAGS);
    if (f & FLAG_FAILED) return kFailed;
    if (f & FLAG_RUNNING) return kRunning;
    if (f & FLAG_STOPPED) return kFailed;
#ifdef _WIN32
    if (process_ && WaitForSingleObject((HANDLE)process_, 0) == WAIT_OBJECT_0) return kFailed;
#endif
    return kBooting;
}

std::string Bridge::status() const {
    if (!base_) return fail_;
    char buf[STATUS_LEN + 1];
    std::memcpy(buf, base_ + OFF_STATUS, STATUS_LEN);
    buf[STATUS_LEN] = 0;
    return buf;
}

size_t Bridge::readFrames(float* dst, size_t frames) {
    if (!base_ || !frames) return 0;
    const uint64_t head = u64(OFF_HEAD);
    uint64_t tail = u64(OFF_TAIL);
    uint64_t avail = head - tail;
    if (avail > kMaxFill) {                 // the DAW stalled: catch up
        tail = head - kPrime;
        avail = kPrime;
    }
    if (!primed_) {
        if (avail < kPrime) return 0;
        primed_ = true;
    }
    const size_t n = (size_t)(avail < frames ? avail : frames);
    for (size_t i = 0; i < n; i++) {
        const uint8_t* p = base_ + OFF_AUDIO + ((tail + i) % cap_) * 4;
        int16_t l, r;
        std::memcpy(&l, p, 2);
        std::memcpy(&r, p + 2, 2);
        dst[i * 2] = (float)l / 32768.0f;
        dst[i * 2 + 1] = (float)r / 32768.0f;
    }
    set(OFF_TAIL, tail + n);
    if (n < frames) {                       // ran dry: build the cushion again
        primed_ = false;
        underruns_.fetch_add(1);
    }
    return n;
}

void Bridge::waitFrames(size_t frames, int timeout_ms) {
    if (!base_) return;
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (u64(OFF_HEAD) - u64(OFF_TAIL) < frames && state() != kFailed &&
           std::chrono::steady_clock::now() < end)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    primed_ = true;
}

bool Bridge::panelFrame(uint8_t* out1024, uint64_t* version) const {
    if (!base_) return false;
    for (int attempt = 0; attempt < 8; attempt++) {
        const uint64_t s1 = u64(OFF_FB_SEQ);
        if (s1 & 1) { std::this_thread::yield(); continue; }
        const uint64_t ver = u64(OFF_FB_VER);
        if (version && ver == *version) return false;
        std::memcpy(out1024, base_ + OFF_FB, FB_LEN);
        std::atomic_thread_fence(std::memory_order_acquire);
        if (u64(OFF_FB_SEQ) != s1) continue;
        if (s1 == 0) return false;          // nothing published yet
        if (version) *version = ver;
        return true;
    }
    return false;
}

void Bridge::push(const uint8_t rec[8]) {
    if (!base_) return;
    std::lock_guard<std::mutex> lock(in_mtx_);
    const uint64_t head = u64(OFF_IN_HEAD);
    if (head - u64(OFF_IN_TAIL) >= INPUT_SLOTS) return;     // server not reading
    std::memcpy(base_ + OFF_INPUT + (head % INPUT_SLOTS) * 8, rec, 8);
    std::atomic_thread_fence(std::memory_order_release);
    set(OFF_IN_HEAD, head + 1);
}

void Bridge::buttons(uint8_t channel, uint8_t mask) {
    const uint8_t r[8] = {1, channel, mask, 0, 0, 0, 0, 0};
    push(r);
}

void Bridge::encoder(uint8_t channel, int8_t counts) {
    const uint8_t r[8] = {2, channel, (uint8_t)counts, 0, 0, 0, 0, 0};
    push(r);
}

void Bridge::midi(const uint8_t* bytes, size_t n) {
    if (!n || n > 4) return;
    uint8_t r[8] = {3, 0, 0, (uint8_t)n, 0, 0, 0, 0};
    std::memcpy(r + 4, bytes, n);
    push(r);
}

void Bridge::releaseAll() {
    const uint8_t r[8] = {4, 0, 0, 0, 0, 0, 0, 0};
    push(r);
}

}  // namespace digiemu
