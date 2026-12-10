// THE HEADLESS's HOST's IMPLEMENTATION (Phase 11ci, M2).
//
// **THE **WORKER **AND **THE **AUDIO's THREAD **ARE **SEPARATE, **AND **THE
// **GUEST **IS **TOUCHED **ONLY **BY **THE **WORKER.** (THE **GUEST's MEMORY
// **IS **NOT **THREAD-SAFE** - **AND **THE **DOC's §4's RING **IS **THE
// **ONLY **THING **THE **AUDIO's THREAD **EVER **TOUCHES.**)

#include "cf_host.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace cf {

Host::Host(Machine& machine, const Options& o)
    : machine_(machine), opts_(o), ring_(o.ring_bytes) {}

Host::~Host() {
    stop();
}

// THE WORKER's THREAD: **THE **WORKER **RENDERS **AHEAD **UNTIL **STOPPED.**
bool raiseAudioThread() {
#ifdef _WIN32
    if (getenv("DIGIEMU_NO_MMCSS")) return false;
    using SetChar = HANDLE(WINAPI*)(LPCWSTR, LPDWORD);
    static SetChar set_char = [] {
        HMODULE m = LoadLibraryW(L"avrt.dll");
        return m ? (SetChar)GetProcAddress(m, "AvSetMmThreadCharacteristicsW") : nullptr;
    }();
    bool ok = false;
    if (set_char) {
        DWORD task = 0;
        ok = set_char(L"Pro Audio", &task) != nullptr;
    }
    // Out of EcoQoS (Windows 11 power throttling), per thread: the upstream
    // engine opts its whole process out (emu/portable.py
    // disable_power_throttling) - a plugin may not touch the DAW's process,
    // so only its own threads. THREAD_POWER_THROTTLING_EXECUTION_SPEED = 1.
    {
        struct { ULONG Version, ControlMask, StateMask; } st{1, 1, 0};
        SetThreadInformation(GetCurrentThread(), ThreadPowerThrottling, &st, sizeof(st));
    }
    // Without MMCSS (the service off) the plain priority still helps.
    if (!ok) SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    // Each engine thread prefers a physical core of its own (an ideal
    // processor: a hint, not an affinity). Two busy engine threads on one
    // core's two hyperthreads cost 96% of a core for a Digitone, on two cores
    // 76% (measured, view_host 96 kHz). Cores are taken from the top down,
    // away from core 0; DIGIEMU_NO_IDEAL_CORE=1 skips it.
    if (!getenv("DIGIEMU_NO_IDEAL_CORE")) {
        static std::vector<PROCESSOR_NUMBER> cores = [] {
            std::vector<PROCESSOR_NUMBER> v;
            DWORD len = 0;
            GetLogicalProcessorInformationEx(RelationProcessorCore, nullptr, &len);
            std::vector<uint8_t> buf(len);
            auto* p = (SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*)buf.data();
            if (len && GetLogicalProcessorInformationEx(RelationProcessorCore, p, &len)) {
                for (DWORD off = 0; off < len;) {
                    auto* e = (SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*)(buf.data() + off);
                    const GROUP_AFFINITY& g = e->Processor.GroupMask[0];
                    for (int b = 0; b < 64; b++)
                        if (g.Mask & (1ull << b)) {   // the core's first logical processor
                            PROCESSOR_NUMBER pn{g.Group, (BYTE)b, 0};
                            v.push_back(pn);
                            break;
                        }
                    off += e->Size;
                }
            }
            return v;
        }();
        static std::atomic<unsigned> next{0};
        if (cores.size() > 1) {
            const unsigned k = next.fetch_add(1) % (unsigned)(cores.size() - 1);
            PROCESSOR_NUMBER pn = cores[cores.size() - 1 - k];
            SetThreadIdealProcessorEx(GetCurrentThread(), &pn, nullptr);
        }
    }
    return ok;
#else
    return false;
#endif
}

// M16b2 held timeBeginPeriod(1) here while the engine ran; M16c removed it:
// measured, Digitone view_host 96 kHz/500 paired runs, it cost 4-5% of a core
// of real CPU (65.3/65.4% vs 60.3/61.5% in cycles - the engine's waits then
// wake every millisecond) and Windows' tick-sampled charge still swung
// (137%/44%). The plugin's log line keeps printing that charge beside the
// cycles, so a Task Manager reading can be checked against the real cost.
void Host::start() {
    if (running_.exchange(true)) return;  // already running
    worker_ = std::thread([this] { workerLoop(); });
}

void Host::stop() {
    if (!running_.exchange(false)) return;
    // THE **STOP's WAKE-UP (THE **HANG's FIX**): **THE **WORKER **MAY **BE
    // **WAITING **FOR **A **JOB** (**`cv_.wait(...)`** - **NO **TIMEOUT**) - **=>**
    // **THE **STOP **MUST **NOTIFY **IT** (**OTHERWISE **THE **JOIN **HANGS
    // **AND **THE **DAW's **SHUTDOWN **WAITS **FOREVER**).
    {
        std::lock_guard<std::mutex> lock(mtx_);
        cv_.notify_all();
    }
    if (worker_.joinable()) worker_.join();
}

// THE **WORKER's LOOP: **ONE **STEP **AT **A **TIME.**
//
// **THE **ORDER **OF **EVERY **ITERATION** (AND **IT **IS **THE **ORDER
// **THAT **MUST **NOT **CHANGE**):
//   1. **THE **INPUT's **EVENTS **ARE **APPLIED** (THE **PANEL **AND **THE
//      **MIDI**) - **THEY **ARE **THE **CALLER's **EVENTS, **AND **THEY
//      **MUST **LAND **ON **A **STEP's BOUNDARY** (**THE **GUEST **IS **NOT
//      **THREAD-SAFE**).
//   2. **THE **STEP **RUNS** (THE **DEADLINE's STEP **AND **THE **SERVICE
//      **AT **THE **BOUNDARY**).
//   3. **THE **RING **IS **DRAINED** (THE **NEW's PCM **GOES **TO **THE
//      **AUDIO's THREAD**).
// THE **AUDIO's INPUT (THE **VST3's **AUDIO **IN, **PHASE M4**): **THE
// **PUSH **IS **LOCK-FREE** (THE **AUDIO's THREAD **MUST **NEVER **BLOCK**)
// **AND **IT **NEVER **ALLOCATES** (THE **RING **IS **THE **SsiDma's **OWN**,
// **ALLOCATED **ONCE **AT **THE **CONSTRUCTION**).
// THE **RX's QUEUE (THE **RACE's FIX**): **THE **AUDIO's THREAD **MUST
// **NOT **WRITE **THE **GUEST's SSI's RX **DIRECTLY** - **THE **WORKER
// **DRAINS **THE **RX **AND **THE **WORKER **IS **RUNNING **THE **GUEST**
// (**IN **THE **LIVE's MODE **AT **1.5x **REAL's TIME**) - **=>** **THE **TWO's
// **THREADs **TOUCH **THE **SAME's BUFFER** - **AND **THE **RACE's **CRASH
// **IS **THE **STEINBERG's VALIDATOR's **THREADED's TEST**).
//
// **=>** **THE **AUDIO's THREAD **QUEUES **THE **WORDS** (**THE **MIDI's AND
// **THE **PANEL's **WAY**) **AND **THE **WORKER **WRITES **THEM** (**THE
// **ONLY's WRITER**).
void Host::pushAudioIn(const uint32_t* words, size_t count) {
    if (!words || count == 0) return;
    std::lock_guard<std::mutex> lock(mtx_);
    // a stamped batch starts here: the worker hands the words over only once
    // the guest's output reaches the stamp (see setInputStamping)
    rx_marks_.push_back({stampNow(), rx_queue_.size() + count});
    rx_queue_.insert(rx_queue_.end(), words, words + count);
}

uint64_t Host::stampNow() const {
    const uint64_t d = stamp_delay_.load(std::memory_order_relaxed);
    return d ? consumed_.load(std::memory_order_relaxed) + d : 0;
}

void Host::setInputStamping(size_t delay_bytes) {
    stamp_delay_.store(delay_bytes, std::memory_order_relaxed);
}

void Host::workerLoop() {
    raiseAudioThread();
    // THE **PANEL's **EVENTS **ARE **APPLIED **IN **THE **WORKER's THREAD.**
    // (THE **UPSTREAM's **PANEL **IS **A **MEMORY's WRITE **INTO **THE
    // **GUEST's RING** - **SO **IT **CANNOT **BE **DONE **FROM **THE
    // **AUDIO's THREAD**.)
    // THE **PCM's DRAIN's OFFSET (THE **WORKER's OWN**): **THE
    // **MACHINE's PCM **VECTOR **GROWS** (IT **IS **THE **WHOLE's
    // **HISTORY**) - **SO **THE **WORKER **TAKES **ONLY **THE **NEW's
    // **BYTES.** (THE **FIRST's VERSION **COPIED **THE **WHOLE's VECTOR
    // **ON **EVERY **STEP **AND **WROTE **IT **ALL **AGAIN** - **O(n^2)**,
    // **AND **THE **RUN **HUNG**.)
    size_t pcm_taken = 0;
    std::vector<uint8_t> scratch;
    const size_t ahead = (opts_.ahead_bytes && opts_.ahead_bytes < ring_.capacity())
                             ? opts_.ahead_bytes : ring_.capacity() / 2;
    auto fb_last = std::chrono::steady_clock::now();
    // DIGIEMU_PANEL_LOG=1: print each panel event with the uart8 consume
    // index and TCD34 DADDR, and every new panel frame (the input A/B).
    const bool panel_log = getenv("DIGIEMU_PANEL_LOG") != nullptr;
    uint64_t panel_log_steps = 0;
    while (running_.load(std::memory_order_acquire)) {
        serviceSave();      // M12a: between two steps
        serviceCall();      // M12e
        bool usb_has = false;   // M15: the device sent bytes (under the lock below)
        // 1. THE INPUT's EVENTS. A stamped event (at != 0, the offline
        // bounce) waits until the guest's output reaches its stamp, so it
        // lands on the same guest step on every run; at == 0 is now.
        {
            std::lock_guard<std::mutex> lock(mtx_);
            const uint64_t out_now = drained_.load(std::memory_order_relaxed);
            size_t panel_due = 0;
            while (panel_due < panel_queue_.size() && panel_queue_[panel_due].at <= out_now)
                panel_due++;
            for (size_t pi = 0; pi < panel_due; pi++) {
                const PanelEvent& e = panel_queue_[pi];
                if (panel_log) {
                    uint8_t ci[4] = {0, 0, 0, 0}, da[4] = {0, 0, 0, 0};
                    machine_.cores()->read(0x40528610, ci, 4);
                    machine_.cores()->read(0xFC045450, da, 4);
                    fprintf(stderr, "[panel-log] step %llu kind %u ch %u mask %02X delta %d"
                            " | consume %02X%02X%02X%02X daddr %02X%02X%02X%02X\n",
                            (unsigned long long)steps_.load(), e.kind, e.channel, e.mask,
                            (int)e.delta, ci[0], ci[1], ci[2], ci[3], da[0], da[1], da[2], da[3]);
                }
                if (e.kind == 1)
                    machine_.panelEncoder(*machine_.cores(), e.channel, e.delta);
                else
                    machine_.panelButton(*machine_.cores(), e.channel, e.mask);
            }
            panel_queue_.erase(panel_queue_.begin(), panel_queue_.begin() + panel_due);
            // M12e: the timed keys whose guest time has come.
            while (keys_next_ < keys_.size() &&
                   machine_.state().now_ms >= keys_[keys_next_].at_ms) {
                const TimedKey& k = keys_[keys_next_++];
                machine_.panelButton(*machine_.cores(), k.channel, k.mask);
            }
            // THE **RX's DRAIN (THE **ONLY's WRITER**): **THE **AUDIO's
            // **THREAD **QUEUES **THE **WORDS** (**ABOVE**) - **AND **THE
            // **WORKER **WRITES **THEM **INTO **THE **GUEST's SSI** (the
            // batches whose stamp is due; rx_marks_ ends hold word counts).
            {
                size_t mark_due = 0, words_due = 0;
                while (mark_due < rx_marks_.size() && rx_marks_[mark_due].first <= out_now)
                    words_due = rx_marks_[mark_due++].second;
                if (words_due) {
                    machine_.ssi().pushRxWords(rx_queue_.data(), words_due);
                    rx_queue_.erase(rx_queue_.begin(), rx_queue_.begin() + words_due);
                    rx_marks_.erase(rx_marks_.begin(), rx_marks_.begin() + mark_due);
                    for (auto& m : rx_marks_) m.second -= words_due;
                }
            }
            size_t midi_due = 0;
            while (midi_due < midi_queue_.size() && midi_queue_[midi_due].at <= out_now)
                midi_due++;
            for (size_t mi = 0; mi < midi_due; mi++) {
                const MidiEvent& e = midi_queue_[mi];
                // THE **MIDI's PATH **IS **MODELLED **NOW** (PHASE M4, THE
                // **VST3's **MIDI **IN**): **THE **UPSTREAM's `feed()`
                // (emu/midi.py:96-106) **VERBATIM** - **THE **BYTES **GO
                // **WHERE **eDMA **CHANNEL 36's **DADDR **POINTS **AND **THE
                // **VECTOR 156 **IS **RAISED**.
                //
                // **THE **EVENT **IS **A **STATUS **BYTE **PLUS **ITS **DATA
                // **BYTES** - **THE **WIRE's **FORMAT **IS **WHAT **THE
                // **FIRMWARE's **PARSER **EXPECTS** (THE **UPSTREAM's
                // **PANEL **FEEDS **A **WHOLE's CHANNEL's **STATE's
                // **BITMASK**, **BUT **THE **MIDI's PROTOCOL **IS **THE
                // **STANDARD's **RUNNING's STATUS**).
                uint8_t bytes[3];
                size_t n = 0;
                bytes[n++] = e.status;
                // THE **STATUS's **DATA's COUNT (THE **MIDI's PROTOCOL):
                // **0xC0/0xD0 **TAKE **ONE, **THE **REST **TAKE **TWO**.
                if (e.status < 0xF0) {
                    const uint8_t cmd = e.status & 0xF0;
                    if (cmd == 0xC0 || cmd == 0xD0) {
                        bytes[n++] = e.data1;
                    } else {
                        bytes[n++] = e.data1;
                        bytes[n++] = e.data2;
                    }
                }
                machine_.midiBytes(*machine_.cores(), bytes, n);
            }
            midi_queue_.erase(midi_queue_.begin(), midi_queue_.begin() + midi_due);
            if (UsbOtg* u = machine_.usb()) {
                if (!usb_in_.empty() && u->configured()) {
                    u->midiToDevice(usb_in_.data(), usb_in_.size());
                    usb_in_.clear();
                }
                u->takeMidiFromDevice(usb_out_);
                usb_configured_.store(u->configured(), std::memory_order_relaxed);
                usb_has = !usb_out_.empty();
            }
        }
        // M15: the device's USB output wakes its reader (no polling).
        if (usb_has) usb_cv_.notify_all();
        // 2. THE STEP.
        if (!machine_.runStep()) {
            finished_.store(true, std::memory_order_release);
            break;
        }
        steps_.fetch_add(1, std::memory_order_relaxed);
        if (panel_log && ++panel_log_steps % 4000 == 0) {
            uint8_t ci[4] = {0, 0, 0, 0}, da[4] = {0, 0, 0, 0};
            machine_.cores()->read(0x40528610, ci, 4);
            machine_.cores()->read(0xFC045450, da, 4);
            Timers& tm = machine_.timers();
            fprintf(stderr, "[panel-log] step %llu consume %02X%02X%02X%02X daddr %02X%02X%02X%02X"
                    " | PIT0 %llu PIT2 %llu PIT3 %llu DTIM3 %llu\n",
                    (unsigned long long)steps_.load(), ci[0], ci[1], ci[2], ci[3],
                    da[0], da[1], da[2], da[3],
                    (unsigned long long)tm.firedPits(0), (unsigned long long)tm.firedPits(2),
                    (unsigned long long)tm.firedPits(3), (unsigned long long)tm.firedDtims(3));
            fprintf(stderr, "[panel-log]   emu_start A counted %llu free %llu | B counted %llu free %llu\n",
                    (unsigned long long)machine_.cores()[0].countedCalls(), (unsigned long long)machine_.cores()[0].freeCalls(),
                    (unsigned long long)machine_.cores()[1].countedCalls(), (unsigned long long)machine_.cores()[1].freeCalls());
            uint8_t p3[4] = {0, 0, 0, 0}, p2[4] = {0, 0, 0, 0};
            machine_.cores()->read(0xFC08C000, p3, 4);
            machine_.cores()->read(0xFC088000, p2, 4);
            fprintf(stderr, "[panel-log]   PIT3 PCSR/PMR %02X%02X/%02X%02X armed %d pending %d period %.0f"
                    " | PIT2 PCSR/PMR %02X%02X/%02X%02X\n",
                    p3[0], p3[1], p3[2], p3[3], tm.pitArmedOf(3) ? 1 : 0,
                    tm.pitPendingOf(3) ? 1 : 0, tm.pitPeriodOf(3),
                    p2[0], p2[1], p2[2], p2[3]);
        }
        // The panel frame (~30 fps): a plain memory read, no hook, so it
        // cannot perturb the run (emu/panel.py `read`).
        if (opts_.fb_ptr_addr) {
            const auto now = std::chrono::steady_clock::now();
            if (now - fb_last >= std::chrono::milliseconds(33)) {
                fb_last = now;
                uint8_t p[4] = {0, 0, 0, 0};
                if (machine_.cores()->read(opts_.fb_ptr_addr, p, 4)) {
                    const uint32_t ptr = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                                         ((uint32_t)p[2] << 8) | p[3];
                    uint8_t buf[1024];
                    if (ptr && ptr != 0xFFFFFFFFu &&
                        machine_.cores()->read(ptr, buf, sizeof(buf))) {
                        std::lock_guard<std::mutex> lock(fb_mtx_);
                        if (memcmp(buf, fb_, sizeof(buf)) != 0 ||
                            fb_version_.load(std::memory_order_relaxed) == 0) {
                            memcpy(fb_, buf, sizeof(buf));
                            // Versions are unique across engines: each Host's
                            // first frame starts a fresh 2^32 block, so an
                            // editor that saw another engine's frames never
                            // mistakes this engine's first one for a frame it
                            // already has (a static screen after a reboot
                            // stayed blank until a key changed it).
                            if (fb_version_.load(std::memory_order_relaxed) == 0) {
                                static std::atomic<uint64_t> epochs{0};
                                fb_version_.store(((epochs.fetch_add(1) + 1) << 32) + 1,
                                                  std::memory_order_release);
                            } else {
                                fb_version_.fetch_add(1, std::memory_order_release);
                            }
                            if (panel_log)
                                fprintf(stderr, "[panel-log] frame v%llu ptr %08X step %llu\n",
                                        (unsigned long long)fb_version_.load(), ptr,
                                        (unsigned long long)steps_.load());
                        }
                    }
                }
            }
        }
        // THE **MIDI's STATUS (PHASE M11ct**): **THE **WORKER **IS **THE
        // **ONLY's THREAD **THAT **MAY **TOUCH **THE **GUEST** - **=>** **THE
        // **DADDR **IS **READ **HERE**.
        midi_pushed_.store(machine_.midiBytesIn(), std::memory_order_relaxed);
        midi_daddr_.store(machine_.midiDaddr(), std::memory_order_relaxed);
        // 3. THE RING.
        const std::vector<uint8_t>& pcm = machine_.ssi().pcm();
        if (pcm.size() > pcm_taken) {
            // THE **NEW's BYTES **ONLY** (THE **DRAIN's OFFSET**).
            const size_t n = pcm.size() - pcm_taken;
            scratch.assign(pcm.begin() + pcm_taken, pcm.end());
            // The capture vector is only ever appended to (the SSI's
            // service, on this thread): empty it once taken, or a plugin
            // left running grows it by 192 KB a second (~690 MB an hour).
            machine_.ssi().clearPcm();
            pcm_taken = 0;
            (void)n;
            drained_.fetch_add(scratch.size(), std::memory_order_relaxed);
            const size_t dropped = ring_.write(scratch.data(), scratch.size());
            // THE **OFFLINE's WAKE-UP (PHASE M4**): **THE **CONDITION's
            // VARIABLE **MUST **BE **NOTIFIED **AFTER **EVERY's WRITE** -
            // **=>** **THE **OFFLINE's AUDIO's THREAD **WAITS **FOR **THE
            // **WORKER **AND **IS **WOKEN **THE **MOMENT **THE **BYTES
            // **ARRIVE** (NOT **ON **A **TIMEOUT**).
            {
                std::lock_guard<std::mutex> lock(mtx_);
                cv_.notify_all();
            }
            if (dropped) {
                // THE **WORKER **COULD **NOT **KEEP **UP** - **AND **THE
                // **PLUGIN **MUST **SAY **SO** (THE **DOC's §4: "the plugin
                // must say so, because a silent gap in a Digitone's output
                // is a bug the user cannot see").
                overruns_.fetch_add(1, std::memory_order_relaxed);
            }
            // THE **PACING (THE **DAW's **FAIRNESS** - **THE **M5**): **THE
            // **WORKER **MUST **NOT **SATURATE **THE **CPU** - **THE **LIVE's
            // **MODE **RUNS **THE **GUEST **AT **1.5x **REAL's TIME**, **AND
            // **THE **UNTHROTTLED's WORKER **STARVES **THE **AUDIO's THREAD**
            // (**MEASURED: **THE **STEINBERG's VALIDATOR's **"Process
            // **function **running **in **another **thread**"** **TEST **STOPPED
            // **AT **THE **9,999's CALLs** - **THE **WORKER **TOOK **THE
            // **CPU**).
            //
            // **=>** **WHEN **THE **RING **IS **FULL **OR **OVERFULL**, **THE
            // **WORKER **WAITS **FOR **THE **AUDIO's THREAD **TO **CONSUME**
            // (**THE **GUEST **THEN **RUNS **AT **THE **AUDIO's RATE**).
            {
                std::unique_lock<std::mutex> lock(mtx_);
                cv_.wait_for(lock, std::chrono::milliseconds(5), [this, ahead] {
                    return !running_.load(std::memory_order_acquire) ||
                           save_req_ || ring_.available() < ahead;
                });
            }
        }
    }
}

// THE **AUDIO's THREAD: **READ **THE **RING.** **THE **UNDER-RUN's FILL
// **IS **THE **LAST's BYTE **REPEATED** (THE **DOC's §4: "the audio thread
// repeats or drops") - **AND **THE **REPEAT **IS **COUNTED**, **BECAUSE **A
// **SILENT's GAP **IS **A **BUG **THE **USER **CANNOT **SEE.**
// M12a: the worker's side of saveMachine.
void Host::serviceCall() {
    const std::function<void(Machine&)>* fn = nullptr;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!call_fn_ || call_taken_) return;
        fn = call_fn_;
        call_taken_ = true;
    }
    (*fn)(machine_);
    std::lock_guard<std::mutex> lock(mtx_);
    call_done_ = true;
    cv_.notify_all();
}

bool Host::runOnWorker(const std::function<void(Machine&)>& fn, int timeout_ms) {
    std::unique_lock<std::mutex> lock(mtx_);
    if (!running_.load(std::memory_order_acquire) || finished_.load(std::memory_order_acquire)) {
        lock.unlock();
        fn(machine_);
        return true;
    }
    if (call_fn_) return false;     // another call is in flight
    call_fn_ = &fn;
    call_taken_ = call_done_ = false;
    cv_.notify_all();
    cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this] {
        return call_taken_ || finished_.load() || !running_.load();
    });
    if (call_taken_) cv_.wait(lock, [this] { return call_done_; });
    const bool ok = call_done_;
    call_fn_ = nullptr;
    call_taken_ = call_done_ = false;
    return ok;
}

void Host::scheduleKeys(std::vector<TimedKey> keys) {
    std::lock_guard<std::mutex> lock(mtx_);
    keys_.swap(keys);
    keys_next_ = 0;
}

size_t Host::keysPending() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return keys_.size() - keys_next_;
}

void Host::serviceSave() {
    std::vector<uint8_t>* out = nullptr;
    std::vector<uint8_t>* pcm = nullptr;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!save_req_ || !save_out_) return;
        out = save_out_;
        pcm = save_pcm_;
        save_taken_ = true;   // from here the requester waits for the end
    }
    std::string why;
    const bool ok = machine_.saveState(*out, &why);
    // The machine's own PCM was drained into the ring after the last step,
    // so the ring's unread bytes are all the output made before the state.
    if (ok && pcm) *pcm = ring_.peekAll();
    std::lock_guard<std::mutex> lock(mtx_);
    save_req_ = false;
    save_taken_ = false;
    save_done_ = true;
    save_ok_ = ok;
    save_why_ = why;
    cv_.notify_all();
}

bool Host::saveMachine(std::vector<uint8_t>& out, std::vector<uint8_t>* pending_pcm,
                       std::string* why, int timeout_ms) {
    std::unique_lock<std::mutex> lock(mtx_);
    if (!running_.load(std::memory_order_acquire) || finished_.load(std::memory_order_acquire)) {
        // The worker is not stepping the machine (never started, stopped
        // and joined, or its loop has returned): the machine is ours.
        lock.unlock();
        const bool ok = machine_.saveState(out, why);
        if (ok && pending_pcm) *pending_pcm = ring_.peekAll();
        return ok;
    }
    if (save_req_) { if (why) *why = "a save is already in progress"; return false; }
    save_req_ = true;
    save_done_ = false;
    save_out_ = &out;
    save_pcm_ = pending_pcm;
    cv_.notify_all();
    cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this] {
        return save_done_ || finished_.load() || !running_.load();
    });
    // A save the worker has started is waited for to its end: it writes
    // into `out`.
    cv_.wait(lock, [this] { return !save_taken_; });
    const bool ok = save_done_ && save_ok_;
    if (why) *why = save_done_ ? save_why_ : std::string("the worker did not take the save");
    save_req_ = false;
    save_done_ = false;
    save_out_ = nullptr;
    save_pcm_ = nullptr;
    return ok;
}

void Host::prefill(const uint8_t* pcm, size_t n) {
    if (!n || running_.load(std::memory_order_acquire)) return;
    const size_t dropped = ring_.write(pcm, n);
    // drained_ counts the bytes made; the stamps (panel, MIDI, input) are
    // measured against it, so the prefill counts as made.
    drained_.fetch_add(n - dropped, std::memory_order_relaxed);
}

size_t Host::process(uint8_t* out, size_t bytes) {
    // THE **FRAGMENT's CARRY (THE **RING's **CONTENT's **ORDER**): **THE
    // **RING **GIVES **WHOLE's CHUNKS **OR **A **SHORT's ONE** - **AND **THE
    // **SHORT's ONE **MUST **BE **KEPT **FOR **THE **NEXT's CALL** (THE
    // **FIRST's VERSION **DROPPED **IT **AND **FILLED **THE **REST **WITH
    // **THE **FILL** - **=>** **THE **PLAYED's STREAM **WAS **THE **REAL's
    // **BYTES **WITH **GAPS **IN **THEM**.)
    //
    // **THE **FILL **IS **STILL **THE **UNDER-RUN's POLICY** - **BUT **ONLY
    // **WHEN **THE **RING **IS **EMPTY **AND **THE **CARRY **IS **EMPTY
    // **TOO** (THE **GENUINE's **STARVATION**).
    size_t got = carry_.size();
    if (got) {
        const size_t n = got < bytes ? got : bytes;
        memcpy(out, carry_.data(), n);
        carry_.erase(carry_.begin(), carry_.begin() + n);
        got = n;
    }
    const size_t from_ring = ring_.read(out + got, bytes - got);
    got += from_ring;
    consumed_.fetch_add(got, std::memory_order_relaxed);   // the stamps' clock
    if (got < bytes) {
        // THE **GENUINE's **STARVATION**: **THE **RING **IS **EMPTY **AND
        // **THE **CARRY **IS **EMPTY** - **=>** **THE **FILL** (THE **LAST's
        // **BYTE **REPEATED**: **A **DC's STEP, **NOT **A **CLICK**).
        if (bytes > 0) {
            const uint8_t fill = last_byte_;
            for (size_t i = got; i < bytes; i++) out[i] = fill;
        }
        underruns_.fetch_add(1, std::memory_order_relaxed);
    }
    if (bytes > 0) last_byte_ = out[bytes - 1];
    // THE **PACING's WAKE-UP (THE **M5**): **THE **AUDIO's THREAD **HAS
    // **CONSUMED **THE **RING** - **=>** **THE **WORKER **MAY **RESUME**.
    // (**WITHOUT **THIS **THE **WORKER **WAITS **THE **FULL's **5 **ms **ON
    // **EVERY's STEP** - **=>** **THE **LIVE's MODE **LOSES **THE **SPEED**.)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        cv_.notify_all();
    }
    return got;
}

void Host::pushPanel(const PanelEvent& e) {
    std::lock_guard<std::mutex> lock(mtx_);
    panel_queue_.push_back(e);
    panel_queue_.back().at = stampNow();
}

void Host::usbIn(const uint8_t* data, size_t n) {
    std::lock_guard<std::mutex> lock(mtx_);
    usb_in_.insert(usb_in_.end(), data, data + n);
}

void Host::usbOut(std::vector<uint8_t>& out) {
    std::lock_guard<std::mutex> lock(mtx_);
    out.insert(out.end(), usb_out_.begin(), usb_out_.end());
    usb_out_.clear();
}

void Host::usbWait(std::vector<uint8_t>& out, int timeout_ms) {
    std::unique_lock<std::mutex> lock(mtx_);
    usb_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this] { return !usb_out_.empty(); });
    out.insert(out.end(), usb_out_.begin(), usb_out_.end());
    usb_out_.clear();
}

void Host::pushMidi(const MidiEvent& e) {
    std::lock_guard<std::mutex> lock(mtx_);
    midi_queue_.push_back(e);
    midi_queue_.back().at = stampNow();
}

Host::Status Host::status() const {
    Status s;
    s.instructions = machine_.instructions();
    s.now_ms = machine_.state().now_ms;
    s.ring_available = ring_.available();
    s.underruns = underruns_.load(std::memory_order_relaxed);
    s.overruns = overruns_.load(std::memory_order_relaxed);
    s.steps = steps_.load(std::memory_order_relaxed);
    s.running = running_.load(std::memory_order_acquire);
    s.finished = finished_.load(std::memory_order_acquire);
    s.drained = drained_.load(std::memory_order_relaxed);
    s.midi_pushed = midi_pushed_.load(std::memory_order_relaxed);
    s.midi_daddr = midi_daddr_.load(std::memory_order_relaxed);
    return s;
}

// THE **OFFLINE's WAIT (PHASE M4**): **WAIT **FOR **THE **WORKER **TO
// **FILL **THE **RING**.
//
// **THE **CONDITION's VARIABLE **IS **NOTIFIED **BY **THE **WORKER** (THE
// **WORKER's LOOP **NOTIFIES **AFTER **EVERY's WRITE**) - **=>** **THE
// **WAIT **IS **A **PROPER's CONDITION's WAIT** (NOT **A **BUSY's LOOP**).
//
// **THE **BOUND (THE **NO's HANG's PROMISE**): **THE **`timeout_ms`** -
// **=>** **THE **CALLER **FALLS **BACK **TO **THE **SILENCE** (THE
// **HONEST's CHOICE**).
size_t Host::waitForBytes(size_t bytes, int timeout_ms) {
    if (bytes == 0) return 0;
    std::unique_lock<std::mutex> lock(mtx_);
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(timeout_ms);
    while (true) {
        const size_t avail = ring_.available();
        if (avail >= bytes) return avail;
        if (!running_.load(std::memory_order_acquire)) return avail;
        if (cv_.wait_until(lock, deadline) == std::cv_status::timeout) {
            return ring_.available();
        }
    }
}

bool Host::panelFrame(uint8_t* out1024, uint64_t* version) const {
    std::lock_guard<std::mutex> lock(fb_mtx_);
    const uint64_t v = fb_version_.load(std::memory_order_acquire);
    if (version) *version = v;
    if (!v) return false;
    memcpy(out1024, fb_, sizeof(fb_));
    return true;
}

}  // namespace cf
