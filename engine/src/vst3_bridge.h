// The plugin's link to its engine process (tools/gui_server.py): the
// upstream standalone's own emulator, run headless in a child process.
//
// The plugin creates a named shared-memory block (layout: gui_server.py's
// docstring), starts the server with the block's name, then only reads audio
// and the panel frame from it and writes input records into it. The GPL
// engine never runs inside the plugin's process (decision D1).
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

namespace digiemu {

class Bridge {
public:
    struct Config {
        std::string python;     // the interpreter that has the patched Unicorn
        std::string server;     // tools/gui_server.py
        std::string src;        // the upstream digiemu checkout (emu/)
        std::string work;       // the firmware folder (sections, snapshots)
        std::string device = "Digitone";
        std::string os = "1.44";
        std::string log;        // the server's stdout/stderr, or empty
    };
    enum State { kNone = 0, kBooting = 1, kRunning = 2, kFailed = 3 };

    Bridge() = default;
    ~Bridge();
    Bridge(const Bridge&) = delete;
    Bridge& operator=(const Bridge&) = delete;

    // Create the block and start the server. False (and status() says why)
    // when the block or the process cannot be created.
    bool start(const Config& cfg);
    // Ask the server to quit, wait briefly, then make sure it is gone.
    void stop();

    State state() const;
    std::string status() const;

    // Audio: up to `frames` stereo frames as interleaved float [-1, 1).
    // Returns the frames written; the rest of the block is the caller's
    // (silence). Keeps ~50 ms of cushion and drops audio that piles up past
    // ~250 ms, so the latency stays bounded when the DAW stalls.
    size_t readFrames(float* dst, size_t frames);
    // Offline bounce: wait until `frames` are available (the engine runs in
    // real time, so a bounce takes real time), at most `timeout_ms`.
    void waitFrames(size_t frames, int timeout_ms);

    // The panel frame (1024 bytes, the firmware's layout) when it changed
    // since `*version` - the version is updated. False when nothing new.
    bool panelFrame(uint8_t* out1024, uint64_t* version) const;

    // Input. Thread-safe (the editor's thread and the audio thread).
    void buttons(uint8_t channel, uint8_t mask);
    void encoder(uint8_t channel, int8_t counts);
    void midi(const uint8_t* bytes, size_t n);
    void releaseAll();

    uint64_t underruns() const { return underruns_.load(); }

private:
    void push(const uint8_t rec[8]);
    uint64_t u64(size_t off) const;
    void set(size_t off, uint64_t v);

    void* map_ = nullptr;           // HANDLE
    uint8_t* base_ = nullptr;
    size_t size_ = 0;
    uint64_t cap_ = 0;
    void* process_ = nullptr;       // HANDLE
    mutable std::mutex in_mtx_;
    bool primed_ = false;
    std::atomic<uint64_t> underruns_{0};
    std::string fail_;
};

}  // namespace digiemu
