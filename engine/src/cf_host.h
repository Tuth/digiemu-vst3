// THE HEADLESS's HOST: **THE **WORKER's LOOP, **THE **RING **AND **THE
// **INPUT's QUEUES** (Phase 11ci, M2).
//
// **WHY **THIS **EXISTS:** **THE **VST3's WRAPPER **MUST **NOT **LINK **A
// **`main()`** **AND **MUST **NOT **RUN **THE **ENGINE **ON **THE **AUDIO's
// THREAD** (THE **ENGINE **IS **5.9x SLOWER **THAN **REAL's TIME**). **SO:
// **THE **WORKER **RENDERS **AHEAD **INTO **A **RING, **AND **THE **AUDIO's
// THREAD **ONLY **EVER **READS **THE **RING.** **THE **RING **IS **THE
// **REAL-TIME's CONTRACT** (docs/VST3-ARCHITECTURE.md's §4): **IF **THE
// **WORKER **FALLS **BEHIND, **THE **AUDIO's THREAD **REPEATS **OR **DROPS
// - **AND **THE **PLUGIN **MUST **SAY **SO, **BECAUSE **A **SILENT's GAP
// **IN **A **DIGITONE's OUTPUT **IS **A **BUG **THE **USER **CANNOT **SEE.**)
//
// **THE **THREAD's RULES (AND **THEIR's GROUNDS**):**
//   * **THE **GUEST's MEMORY **IS **NOT **THREAD-SAFE** - **SO **EVERY
//     **TOUCH **OF **THE **MACHINE **HAPPENS **ON **THE **WORKER's THREAD**
//     (**THE **PANEL's AND **THE **MIDI's **EVENTS **ARE **QUEUED **AND
//     **APPLIED **AT **A **STEP's BOUNDARY**).
//   * **THE **RING **IS **LOCK-FREE** (THE **AUDIO's THREAD **MUST **NEVER
//     **BLOCK** - **A **MUTEX **BETWEEN **THE **AUDIO's CALLBACK **AND **THE
//     **WORKER **IS **A **PRIORITY's INVERSION's WAIT**).
//   * **THE **RING **CARRIES **THE **RAW **192 kHz **INTERLEAVED **STEREO
//     **BYTES** - **THE **DECIMATION **TO **48 kHz **IS **THE **WRAPPER's
//     **JOB** (AND **IT **MUST **BE **THE **EXACT's ONE** - **THE **DOC's §5:
//     **"THE **VST3's AUDIO PATH MUST NOT ADD ANY CONVERSION OF ITS OWN"**).

#ifndef CF_HOST_H
#define CF_HOST_H

#include <atomic>
#include <condition_variable>
#include <functional>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "cf_machine.h"

namespace cf {

// THE LOCK-FREE's RING: **THE **WORKER **WRITES, **THE **AUDIO's THREAD
// **READS.** **THE **SINGLE's PRODUCER **AND **THE **SINGLE's CONSUMER**.
//
// **THE **LAYOUT: **A **POWER-OF-TWO's CAPACITY **OF **int16_t's SAMPLES**
// (THE **RAW's STREAM **IS **16-bit's PCM**? **NO** - **IT **IS **BYTES**:
// **THE **TX's STREAM **IS **THE **RAW's BYTES**, **AND **THE **WAV **IS
// **WRITTEN **FROM **IT** AS **16-bit's LITTLE-ENDIAN's STEREO**).
// **=>** **THE **RING **CARRIES **BYTES.**
template <typename T>
class RingBuffer {
public:
    explicit RingBuffer(size_t capacity_pow2) {
        size_t c = 1;
        while (c < capacity_pow2) c <<= 1;
        buf_.resize(c);
        mask_ = c - 1;
    }

    // THE PRODUCER: **WRITE **WHAT **FITS, **RETURN **WHAT **DID **NOT.**
    size_t write(const T* src, size_t n) {
        const size_t w = write_pos_.load(std::memory_order_relaxed);
        const size_t r = read_pos_.load(std::memory_order_acquire);
        const size_t free_space = mask_ + 1 - (w - r);
        const size_t n_write = n < free_space ? n : free_space;
        for (size_t i = 0; i < n_write; i++)
            buf_[(w + i) & mask_] = src[i];
        write_pos_.store(w + n_write, std::memory_order_release);
        return n - n_write;
    }

    // THE CONSUMER: **READ **WHAT **IS **THERE **AND **RETURN **HOW **MANY
    // **BYTES **WERE **READ** (THE **CALLER **DECIDES **WHAT **TO **DO
    // **WITH **THE **SHORT's READ**: **REPEAT **OR **DROP**).
    //
    // **THE **FIRST's VERSION **RETURNED **THE **MISSING's COUNT** (`n -
    // n_read`) - **AND **THE **CALLER **COPIED **THAT **MANY's BYTES **OUT
    // **OF **THE **BUFFER** - **=>** **THE **PLAYED's STREAM **WAS
    // **GARBAGE **AND **THE **COUNT **WAS **WRONG** (THE **MISSING's COUNT
    // **IS **BIGGER **THAN **THE **REQUEST**). **THE **PRODUCER's WRITE
    // **RETURNS **THE **MISSING's COUNT** (CORRECT - **THE **WORKER
    // **COUNTS **ITS **OVER-RUNs** **WITH **IT**).**
    size_t read(T* dst, size_t n) {
        const size_t r = read_pos_.load(std::memory_order_relaxed);
        const size_t w = write_pos_.load(std::memory_order_acquire);
        const size_t avail = w - r;
        const size_t n_read = n < avail ? n : avail;
        for (size_t i = 0; i < n_read; i++)
            dst[i] = buf_[(r + i) & mask_];
        read_pos_.store(r + n_read, std::memory_order_release);
        return n_read;
    }

    // M12a: a copy of the unread bytes, the read position untouched (the
    // writer must not run meanwhile: the worker calls it between steps).
    std::vector<T> peekAll() const {
        const size_t r = read_pos_.load(std::memory_order_acquire);
        const size_t w = write_pos_.load(std::memory_order_acquire);
        std::vector<T> v;
        v.reserve(w - r);
        for (size_t i = r; i != w; i++) v.push_back(buf_[i & mask_]);
        return v;
    }
    size_t available() const {
        return write_pos_.load(std::memory_order_acquire) -
               read_pos_.load(std::memory_order_acquire);
    }
    size_t capacity() const { return mask_ + 1; }
    void clear() {
        write_pos_.store(0, std::memory_order_release);
        read_pos_.store(0, std::memory_order_release);
    }

private:
    std::vector<T> buf_;
    size_t mask_ = 0;
    std::atomic<size_t> write_pos_{0};
    std::atomic<size_t> read_pos_{0};
};

// THE PANEL's EVENT: **ONE **GROUP's WHOLE **STATE **BITMASK** (THE
// UPSTREAM's emu/panelin.py:97-110 - **THE **FIRMWARE XORs **IT, **SO **A
// **DROPPED's BIT **IS **A **RELEASE**).
struct PanelEvent {
    uint8_t channel = 0;
    uint8_t mask = 0;
    // kind 0: a button group's whole state (UART8 tag 0x2, `mask`).
    // kind 1: an encoder turn (UART8 tag 0x3, signed `delta` in wire counts;
    //         emu/panelin.py encode_encoder; Digitone A..H = 0..7, LEVEL = 8).
    uint8_t kind = 0;
    int8_t delta = 0;
    // Set by Host::pushPanel: the guest output byte it applies at (0 = now).
    uint64_t at = 0;
};

// THE MIDI's EVENT: **THE **NOTE's ON/OFF** (THE **MINIMUM **THE **VST3's
// **WRAPPER **NEEDS **FOR **THE **DIGITONE's **PLAY**).
struct MidiEvent {
    uint8_t status = 0;
    uint8_t data1 = 0;
    uint8_t data2 = 0;
    // Set by Host::pushMidi: the guest output byte it applies at (0 = now).
    uint64_t at = 0;
};

// THE HEADLESS's HOST: **THE **WORKER **AND **THE **RING **AND **THE
// **INPUT's QUEUES.**
class Host {
public:
    struct Options {
        // THE RING's CAPACITY **IN **BYTES** (THE RAW's STREAM). **THE
        // DEFAULT: **~0.5 s **OF **192 kHz **STEREO's **16-bit's **PCM**
        // (768,000 bytes) - **ENOUGH **FOR **THE **WORKER's **BLOCK-AHEAD
        // **AND **SHORT **ENOUGH **THAT **THE **LATENCY **IS **VISIBLE.**
        size_t ring_bytes = 768000;
        // THE WORKER's **PRIORITY** (THE **AUDIO's THREAD **MUST **WIN**).
        int thread_priority = 0;
        // How far the worker renders ahead before it waits, in ring bytes.
        // 0 = half the ring (the old behaviour). The ring is 48 kHz stereo
        // 16-bit (192,000 bytes/s), so half of 768,000 was ~2 s of latency
        // on every key and note; the plugin asks for ~100 ms.
        size_t ahead_bytes = 0;
        // The guest address that holds the pointer to the panel's displayed
        // 1024-byte buffer (emu/panel.py; resolved per firmware by
        // emu/symbols.py fb_back - Digitone OS 1.44: 0x40241e48). 0 = off.
        uint32_t fb_ptr_addr = 0;
    };

    Host(Machine& machine, const Options& o = Options());
    ~Host();

    // THE WORKER's THREAD: **RENDER **AHEAD **UNTIL **STOPPED.**
    void start();
    void stop();

    // THE AUDIO's THREAD: **READ **THE **RING.** **RETURNS **THE **NUMBER
    // **OF **BYTES **FILLED **INTO **`out`** (THE **RAW's STREAM**).
    //
    // **THE **UNDER-RUN's POLICY: **THE **MISSING's BYTES **ARE **FILLED
    // **WITH **THE **LAST's SAMPLE **REPEATED** (THE **DOC's §4: "the audio
    // thread repeats or drops"). **THE **REPEAT **IS **COUNTED** (THE
    // **PLUGIN **SHOWS **IT**) **AND **IT **IS **THE **HONEST's CHOICE:
    // **A **DROP **IS **A **CLICK, **A **REPEAT **IS **A **DC's STEP.**
    size_t process(uint8_t* out, size_t bytes);

    // THE INPUT's QUEUES (THE **CALLER'S **THREAD** - **THE **AUDIO's
    // THREAD **MAY **CALL **THESE**; **THE **WORKER **APPLIES **THEM**).
    void pushPanel(const PanelEvent& e);
    void pushMidi(const MidiEvent& e);
    // M15: the USB-MIDI cable (cf_usb.h) - any thread. usbIn queues MIDI
    // bytes for the device's USB-MIDI OUT endpoint; usbOut takes what the
    // device sent; usbConfigured says whether the host has enumerated it.
    void usbIn(const uint8_t* data, size_t n);
    void usbOut(std::vector<uint8_t>& out);
    bool usbConfigured() const { return usb_configured_.load(std::memory_order_relaxed); }
    // Waits up to timeout_ms for what the device sent and takes it (the
    // reader blocks here instead of polling).
    void usbWait(std::vector<uint8_t>& out, int timeout_ms);

    // Deterministic input for the offline bounce: with delay_bytes > 0 every
    // panel / MIDI event and audio-in batch is stamped "the bytes the caller
    // has read so far + delay_bytes" and the worker applies it at the first
    // step whose output reaches the stamp - the same guest step on every
    // run, whatever the threads do. The delay must exceed how far the worker
    // may run ahead (ahead_bytes). 0 (the default) = apply at once (live).
    void setInputStamping(size_t delay_bytes);

    // THE **AUDIO's INPUT (THE **VST3's **AUDIO **IN, **PHASE M4**):
    //
    // **THE **CALLER (THE **VST3's WRAPPER) **CONVERTS **THE **DAW's
    // **FLOAT32 **SAMPLES **INTO **THE **SSI's **32-bit's WORDS **AND
    // **PUSHES **THEM **HERE**. **THE **WORDS **ARE **THE **24-bit's
    // **SAMPLE **SHIFTED **LEFT **BY **8** (THE **DMA's FORMAT**).
    //
    // **THE **PUSH **IS **LOCK-FREE** (THE **AUDIO's THREAD **MUST **NEVER
    // **BLOCK**) **AND **IT **NEVER **ALLOCATES** (THE **RING **IS **THE
    // **SsiDma's **OWN**).
    void pushAudioIn(const uint32_t* words, size_t count);

    // THE **AUDIO's INPUT's **STATUS (THE **INSTRUMENT**).
    uint64_t audioInWords() const { return machine_.ssi().rxWordsIn(); }
    uint64_t audioInWordsOut() const { return machine_.ssi().rxWordsOut(); }
    uint64_t audioInOverruns() const { return machine_.ssi().rxOverruns(); }

    // THE STATUS: **THE **WORKER's PROGRESS **AND **THE **RING's HEALTH**
    // (**THE **PLUGIN's **LED**).
    struct Status {
        uint64_t instructions = 0;   // the guest's instruction's count
        double now_ms = 0.0;         // the guest's clock
        size_t ring_available = 0;   // the ring's bytes
        uint64_t underruns = 0;      // the audio's thread's short reads
        uint64_t overruns = 0;       // the worker could not keep up
        uint64_t steps = 0;          // the worker's step's count
        bool running = false;
        // THE **WORKER's **END (THE **RUN **IS **OVER**): **THE **BUDGET
        // **OR **THE **STEP's COUNT **RAN **OUT** - **THE **CLI's LOOP
        // **MUST **NOT **GUESS **THE **END** (THE **FIRST's VERSION
        // **LOOPED **ON **`steps < 400000`** **WHILE **THE **BUDGET **ENDED
        // **THE **RUN **AT **91,818's STEPS** - **AND **THE **CLI **HUNG
        // **FOREVER**).
        bool finished = false;
        // THE **WORKER's **DRAINED's COUNT (THE **BYTES **THE **WORKER
        // **WROTE **INTO **THE **RING** - **THE **GATE **COMPARES **IT
        // **WITH **THE **PLAYED's COUNT**).
        uint64_t drained = 0;
        // THE **MIDI's PATH (PHASE M11ct**): **THE **TWO's ENDS.
        //   **THE **`midi_pushed`** **IS **WHAT **THE **PLUGIN **WROTE
        //   **INTO **THE **GUEST's RING** (THE **`midiBytes()`**'s COUNT**).
        //   **THE **`midi_daddr`** **IS **THE **GUEST's OWN's RING's POINTER
        //   **- **AND **THE **FIRMWARE's ISR **ADVANCES **IT **AS **IT
        //   **DRAINS** - **=>** **THE **DADDR's MOVEMENT **IS **THE
        //   **GUEST's CONSUMPTION** (**THE **PROOF's OTHER's END**).
        //
        // **BOTH **ARE **FILLED **BY **THE **WORKER** (THE **GUEST's MEMORY
        // **IS **NOT **THREAD-SAFE**).
        uint64_t midi_pushed = 0;
        uint64_t midi_daddr = 0;
    };
    Status status() const;

    // THE **OFFLINE's WAIT (PHASE M4**): **THE **OFFLINE's MODE **MUST **BE
    // **DETERMINISTIC** - **THE **DAW's **BOUNCE **MUST **NOT **HAVE **A
    // **DROPOUT** - **=>** **THE **AUDIO's THREAD **WAITS **FOR **THE
    // **WORKER **TO **FILL **THE **RING**, **NOT **THE **OTHER's WAY
    // **AROUND**.
    //
    // **WHY **THIS **IS **SAFE **IN **THE **OFFLINE's MODE **ONLY:** **THE
    // **AUDIO's THREAD **MUST **NEVER **BLOCK **IN **THE **REALTIME's MODE
    // (**A **BLOCK **IN **THE **AUDIO's CALLBACK **IS **A **DROP-OUT**) -
    // **=>** **THIS **IS **CALLED **ONLY **WHEN **`offline_`** **IS **SET**.
    //
    // **THE **WAIT's **BOUND (THE **NO's HANG's PROMISE**): **THE
    // **`timeout_ms`** **RETURNS **FALSE **WHEN **THE **WORKER **COULD
    // **NOT **DELIVER **IN **TIME** - **THE **CALLER **THEN **FALLS **BACK
    // **TO **THE **SILENCE's FILL** (THE **HONEST's CHOICE**).
    //
    // **RETURNS **THE **AVAILABLE's BYTES **AFTER **THE **WAIT**.
    size_t waitForBytes(size_t bytes, int timeout_ms);

    // The panel's latest frame (1024 bytes, emu/panel.py layout: byte =
    // page + 8 * column, bit n = row 8 * (7 - page) + n). Copied by the
    // worker, the only thread that touches the guest. -> false before the
    // first frame. `version` changes when the bytes change.
    bool panelFrame(uint8_t* out1024, uint64_t* version) const;
    // M12a: the machine's state, taken by the worker between two steps (or
    // directly when the worker is not running). Blocks up to timeout_ms.
    // pending_pcm (optional): the output already made but not yet handed
    // out - the machine's state is AFTER it, so a restore that does not
    // replay it skips that audio.
    bool saveMachine(std::vector<uint8_t>& out, std::vector<uint8_t>* pending_pcm,
                     std::string* why, int timeout_ms = 5000);
    // M12a: the restored machine's pending output, before start().
    void prefill(const uint8_t* pcm, size_t n);
    // M12e: fn(machine) on the worker between two steps (or directly when
    // the worker is not running). Blocks; false = the worker did not take
    // it within timeout_ms (fn was not called).
    bool runOnWorker(const std::function<void(Machine&)>& fn, int timeout_ms = 5000);
    // M12e: a timed panel script, boot_clean --keys' way: each key sets its
    // channel's whole button mask once the guest's clock reaches at_ms,
    // applied by the worker before a step. Replaces any script still queued.
    struct TimedKey { double at_ms; uint8_t channel, mask; };
    void scheduleKeys(std::vector<TimedKey> keys);
    size_t keysPending() const;

private:
    // THE WORKER's LOOP: **ONE **STEP **AT **A **TIME, **THE **INPUT's
    // **EVENTS **APPLIED **AT **THE **BOUNDARY, **THE **RING's **DRAINED.**
    void workerLoop();

    Machine& machine_;
    Options opts_;
    RingBuffer<uint8_t> ring_;

    std::thread worker_;
    std::atomic<bool> running_{false};
    mutable std::mutex mtx_;
    std::condition_variable cv_;

    // THE INPUT's QUEUES (THE **WORKER **DRAINS **THEM**).
    std::vector<PanelEvent> panel_queue_;
    mutable std::mutex fb_mtx_;
    uint8_t fb_[1024] = {};
    std::atomic<uint64_t> fb_version_{0};
    // THE **RX's QUEUE (THE **RACE's FIX**): **THE **AUDIO's THREAD's WORDS
    // **WAIT **FOR **THE **WORKER** (THE **ONLY's WRITER**).
    std::vector<uint32_t> rx_queue_;
    // rx batches: (stamp, rx_queue_ size at the batch's end)
    std::vector<std::pair<uint64_t, size_t>> rx_marks_;
    std::atomic<uint64_t> consumed_{0};     // bytes process() has handed out
    std::atomic<size_t> stamp_delay_{0};
    uint64_t stampNow() const;
    std::vector<MidiEvent> midi_queue_;
    std::vector<uint8_t> usb_in_, usb_out_;      // under mtx_
    std::atomic<bool> usb_configured_{false};
    std::condition_variable usb_cv_;             // with mtx_: usb_out_ has bytes

    // THE STATUS's COUNTERS.
    std::atomic<uint64_t> underruns_{0};
    std::atomic<uint64_t> overruns_{0};
    std::atomic<uint64_t> steps_{0};
    // THE **WORKER's **END (THE **RUN **IS **OVER**).
    std::atomic<bool> finished_{false};
    // THE **WORKER's **DRAINED's COUNT.
    std::atomic<uint64_t> drained_{0};
    // THE **MIDI's STATUS's COUNTERS (THE **WORKER's **SIDE**).
    std::atomic<uint64_t> midi_pushed_{0};
    std::atomic<uint64_t> midi_daddr_{0};
    // THE **LAST's SAMPLE **REPEATED** (THE **UNDER-RUN's FILL**).
    uint8_t last_byte_ = 0;
    // THE **FRAGMENT's CARRY (THE **RING's **CONTENT's **ORDER**): **THE
    // **SHORT's CHUNK **THE **RING **GAVE **US, **KEPT **FOR **THE
    // **NEXT's CALL** - **WITHOUT **IT, **THE **PLAYED's STREAM **LOSES
    // **BYTES **AND **THE **GAPS **ARE **FILLED** (AND **THE **FILL **IS
    // **COUNTED **AS **AN **UNDER-RUN** - **A **FALSE's REPORT**).
    std::vector<uint8_t> carry_;
    // M12a: the save's hand-off (guarded by mtx_).
    bool save_req_ = false;
    bool save_done_ = false;
    bool save_taken_ = false;   // the worker is saving: the requester must wait
    bool save_ok_ = false;
    std::vector<uint8_t>* save_out_ = nullptr;
    std::vector<uint8_t>* save_pcm_ = nullptr;
    std::string save_why_;
    void serviceSave();
    // M12e: runOnWorker's hand-off and the timed keys (guarded by mtx_).
    const std::function<void(Machine&)>* call_fn_ = nullptr;
    bool call_taken_ = false, call_done_ = false;
    void serviceCall();
    std::vector<TimedKey> keys_;
    size_t keys_next_ = 0;
};

}  // namespace cf

#endif  // CF_HOST_H
