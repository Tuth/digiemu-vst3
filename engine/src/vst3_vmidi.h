// M15: a virtual MIDI port pair for the emulated machine's USB-MIDI, so that
// Elektron Transfer (and any MIDI app) sees "Elektron Digitakt" / "Elektron
// Digitone" as it sees the hardware on a USB cable.
//
// The ports come from Tobias Erichsen's teVirtualMIDI driver (installed with
// loopMIDI; teVirtualMIDI64.dll in System32), loaded at run time: without it
// the plugin runs as before, with no USB port. The port's input (what an app
// sends) goes to the machine's USB-MIDI OUT endpoint; what the machine sends
// on its IN endpoint goes out of the port, one whole MIDI message per call.
#ifndef VST3_VMIDI_H
#define VST3_VMIDI_H

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>
#include <vector>

namespace cf { class Host; }

namespace digiemu {

class VirtualMidiPort {
public:
    ~VirtualMidiPort() { close(); }
    // Opens the port pair `name` (or "name 2", "name 3"... if taken) and
    // starts pumping between it and the host. -> false (and why) without
    // the driver.
    bool open(const std::string& name, cf::Host* host, std::string* why);
    void close();
    const std::string& name() const { return name_; }
    uint64_t bytesIn() const { return in_.load(); }
    uint64_t bytesOut() const { return out_.load(); }

    // The driver's callback (public for the C thunk).
    void onData(const uint8_t* data, size_t n);

private:
    void pump();
    void sendMessages(const std::vector<uint8_t>& bytes);
    void* port_ = nullptr;
    cf::Host* host_ = nullptr;
    std::string name_;
    std::thread thread_;
    std::atomic<bool> running_{false};
    std::atomic<uint64_t> in_{0}, out_{0};
    std::vector<uint8_t> pending_;   // a message not yet complete
    bool in_sysex_ = false;
};

}  // namespace digiemu

#endif  // VST3_VMIDI_H
