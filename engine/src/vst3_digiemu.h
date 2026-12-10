// THE **DIGITONE's **VST3's WRAPPER (PHASE M4**).
//
// **THE **VST3's IDENTITY:**
//   * **THE **FACTORY: **ONE **PLUG-IN's CLASS **("Digiemu")** - **THE
//     **CONTROLLER **AND **THE **PROCESSOR **ARE **SEPARATE's CLASSES**
//     (**THE **VST3's **STANDARD**).
//   * **THE **BUSES: **ONE **STEREO's AUDIO's **OUTPUT** (BUS **1**), **ONE
//     **STEREO's AUDIO's **INPUT** (BUS **2**), **ONE **MIDI's **INPUT**
//     (BUS **1**).
//   * **THE **SUB-CATEGORIES: **"Instrument" **/ **"Stereo"** / **"Synth"**.
//
// **THE **REALTIME's CONTRACT (THE **AUDIO's THREAD**):
//   * **NEVER **ALLOCATE, **NEVER **TAKE **A **BLOCKING's MUTEX, **NEVER
//     **LOG, **AND **NEVER **RUN **`uc_emu_start`**.
//   * **THE **WORKER's THREAD (**cf::Host**) **DOES **ALL **THE
//     **EMULATION**; **THE **AUDIO's THREAD **ONLY **EVER **READS **THE
//     **RING**.
//
// **THE **TWO's MODES (THE **USER's **DECISION**):**
//   * **THE **COUNTED's MODE (**THE **DEFAULT**): **THE **UPSTREAM's
//     **COUNTED's STEPPER** - **THE **CRC's GATE **IS **`EAD117A7`** - **AND
//     **THE **DAW's **OFFLINE's BOUNCE **USES **IT** (**`kOffline`**),
//     **WHERE **BIT-EXACT's DETERMINISM **MATTERS **AND **REAL-TIME's
//     **WALL's SPEED **DOES **NOT**).
//   * **THE **LIVE's MODE: **THE **UPSTREAM's **FAST's STEPPER** - **A
//     **SEPARATE's RUNTIME's MODE**, **ISOLATED **FROM **THE **COUNTED's
//     **ONE** - **AND **THE **COUNTED's GATE **MUST **NEVER **TOUCH **IT**.
//
// **THE **PATH's RESOLUTION (THE **CWD's TRAP**):
//   **INSIDE **A **DAW **THE **CWD **IS **THE **HOST's **`.exe` **FOLDER**,
//   **NOT **THE **`.vst3` **FOLDER** - **=>** **THE **PLUGIN **RESOLVES
//   **ITS **OWN's DIRECTORY **FROM **ITS **OWN's MODULE's ADDRESS**
//   (**`GetModuleHandleExA` **+ **`GetModuleFileNameA`**) **AND **THE
//   **`unicorn.dll` **IS **LOADED **FROM **BESIDE **IT**.

#pragma once
#include <cstdlib>

#include "public.sdk/source/vst/vstaudioeffect.h"
#include "public.sdk/source/vst/vsteditcontroller.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "cf_host.h"
#include "cf_machine.h"
#include "vst3_vmidi.h"
#include "vst3_firmware.h"
#include "vst3_bridge.h"

namespace digiemu {

// The field log (%TEMP%/digiemu-plugin.log) and the plugin's measuring of
// itself. A release build (DIGIEMU_QUIET) writes and measures nothing unless
// DIGIEMU_LOG=1 is set, for a bug report; a developer's build always does.
inline bool fieldLogOn() {
#ifdef DIGIEMU_QUIET
    static const bool on = [] {
        const char* v = getenv("DIGIEMU_LOG");
        return v && v[0] == '1';
    }();
    return on;
#else
    return true;
#endif
}

// The processor <-> editor link. The processor registers its running
// cf::Host under its own id (sent to the controller as an IMessage on
// connect); the editor looks it up per call, under the registry's lock, so a
// teardown can never leave it holding a dead pointer.
//
// What the editor needs from a running engine, whichever it is: the native
// cf::Host, or the Bridge to the upstream engine process (M7).
// M12e: the "Load samples" job's line for the editor ("" = no job).
struct SampleJob {
    std::string text() {
        std::lock_guard<std::mutex> lock(m);
        return text_;
    }
    void set(const std::string& t) {
        std::lock_guard<std::mutex> lock(m);
        text_ = t;
    }
    std::atomic<bool> busy{false};
    std::mutex m;
    std::string text_;
};

struct EngineLink {
    enum State { kBooting = 1, kRunning = 2, kFailed = 3 };
    virtual ~EngineLink() = default;
    // The panel frame (1024 bytes, the firmware's layout); *version is set.
    virtual bool panelFrame(uint8_t* out1024, uint64_t* version) = 0;
    virtual void pushPanel(const cf::PanelEvent& e) = 0;
    virtual int linkState() = 0;
    virtual std::string linkStatus() { return std::string(); }
    // The firmware it runs (or failed to): the path and a display name.
    std::string firmware_ref, firmware_label;
    // Which front panel the editor draws (digiemu::Device: 0 Digitone, 1 Digitakt).
    int device = 0;
    // M12e: the processor's sample job (shared; may be null).
    std::shared_ptr<SampleJob> job;
    // M12i: how the machine treats its +Drive (written in place, or not and why).
    std::string card_note;
    std::string card_path;     // the card file it runs on ("" = none)
};
void registerHost(Steinberg::int64 id, EngineLink* link);
void unregisterHost(Steinberg::int64 id);
// Runs fn(link) under the registry lock if `id` has a running engine. -> found.
bool withHost(Steinberg::int64 id, void (*fn)(EngineLink&, void*), void* ctx);

// THE **PARAMETERS (THE **PANEL's CONTROLS **AND **THE **PATHS**):
//
//   0 **PLAY    (THE **WHOLE's CHANNEL's **STATE's BITMASK**)
//   1 **STOP    (THE **WHOLE's CHANNEL's **STATE's BITMASK**)
//   2 **TRIG 1  (THE **WHOLE's CHANNEL's **STATE's BITMASK**)
//   3 **PANIC   (THE **RESET**)
//   4 **THE **IMAGE's PATH **- **THE **SNAPSHOT **THE **MACHINE **BOOTS
//     **FROM**
//   5 **THE **FIRMWARE's PATH
//   6 **THE **COUNTED's MODE's **TOGGLE**
enum ParamId {
    kParamPlay = 0,
    kParamStop = 1,
    kParamTrig1 = 2,
    kParamPanic = 3,
    kParamImagePath = 4,
    kParamFirmwarePath = 5,
    kParamCounted = 6,
    // THE **LIVE's MODE's **TOGGLE (THE **M5**): **THE **UPSTREAM's LIVE's
    // **MODE**. **THE **DEFAULT **IS **THE **AUTO** (**-1.0** - **THE
    // **PLUGIN **CHOOSES **BY **THE **HOST's MODE**).
    kParamLive = 7,
    kParamCount = 8
};

// THE **CONTROLLER (THE **PARAMETERS **AND **THE **STATE**):
class DigiemuController : public Steinberg::Vst::EditController {
public:
    DigiemuController();
    ~DigiemuController() override = default;
    // THE **FACTORY's **ENTRY (THE **SDK's **STANDARD's **STATIC's METHOD** -
    // **THE **`registerClass`** **WANTS **A **`FUnknown* (**)(void*)`**).
    static Steinberg::FUnknown* newInstance(void*);

    // **THE **Vst3's **STATE's API **IS **`IBStream*`** (NOT
    // **`ISerializedVst*`** - **THE **Vst3's **STREAM's **BASED's STATE**).
    Steinberg::tresult PLUGIN_API initialize(Steinberg::FUnknown* context) override;
    Steinberg::tresult PLUGIN_API setComponentState(Steinberg::IBStream* state) override;

    // THE **PANEL's **BUTTONS **ARE **PARAMETERS** - **THE **VST3's
    // **STANDARD's **WAY **OF **DOING **A **TRANSPORT**. **THE
    // **AUTOMATION's FLAGS **ARE **THE **PARAMETER's OWN's FLAGS**
    // (**`kIsButton`**, **NOT **AN **OVERRIDE**).
    // THE **LIVE's PARAMETER's GETTER (THE **M5**).
    Steinberg::Vst::ParamValue PLUGIN_API getParamNormalized(
        Steinberg::Vst::ParamID tag) override;
    Steinberg::tresult PLUGIN_API setState(Steinberg::IBStream* state) override;
    Steinberg::tresult PLUGIN_API getState(Steinberg::IBStream* state) override;

    // THE **PARAMETER's STRING's ROUND's TRIP (THE **VALIDATOR's **CHECK**):
    // **THE **DEFAULT's **IMPLEMENTATION **PARSES **THE **NUMBERS **ONLY** -
    // **BUT **THE **DEFAULT's **`getParamStringByString`** **RETURNS
    // **"On"**/**"Off"** **FOR **A **TOGGLE** - **=>** **THE **MISMATCH**.
    Steinberg::tresult PLUGIN_API getParamValueByString(
        Steinberg::Vst::ParamID id, Steinberg::Vst::String128 string,
        Steinberg::Vst::ParamValue& valueNormalized) override;

    // The editor (the Digitone panel) and the processor's id.
    Steinberg::IPlugView* PLUGIN_API createView(Steinberg::FIDString name) override;
    Steinberg::tresult PLUGIN_API notify(Steinberg::Vst::IMessage* message) override;
    Steinberg::int64 processorId() const { return proc_id_.load(); }
    // Boot this firmware (a folder, .snap or .native) now; false if the host
    // gave no message (the choice is still saved for the next boot).
    bool chooseFirmware(const std::string& ref);
    // M12e: "Load samples": the WAVs (UTF-8 paths) to the processor's job.
    bool loadSamples(const std::vector<std::string>& wavs);
    // M12f: "Save snapshot": the running machine into this .dgsnap.
    bool saveSnapshot(const std::string& path);
    // M12i: run on this +Drive image ("" = a copy of the current one, made
    // in the cards folder).
    bool chooseCard(const std::string& path);
    // M12g: tell the DAW the project changed (IComponentHandler2::setDirty).
    void markDirty();

private:
    std::atomic<Steinberg::int64> proc_id_{0};
    std::atomic<bool> dirty_logged_{false};
};

// THE **PROCESSOR (THE **AUDIO's THREAD **AND **THE **WORKER**):
class DigiemuProcessor : public Steinberg::Vst::AudioEffect {
public:
    DigiemuProcessor();
    ~DigiemuProcessor() override;
    // THE **FACTORY's **ENTRY (THE **SDK's **STANDARD's **STATIC's METHOD** -
    // **THE **`registerClass`** **WANTS **A **`FUnknown* (**)(void*)`**).
    static Steinberg::FUnknown* newInstance(void*);

    Steinberg::tresult PLUGIN_API initialize(Steinberg::FUnknown* context) override;
    Steinberg::tresult PLUGIN_API terminate() override;
    Steinberg::tresult PLUGIN_API setActive(Steinberg::TBool state) override;
    Steinberg::tresult PLUGIN_API setupProcessing(Steinberg::Vst::ProcessSetup& setup) override;
    Steinberg::tresult PLUGIN_API setBusArrangements(Steinberg::Vst::SpeakerArrangement* inputs,
                                                     Steinberg::int32 numIns,
                                                     Steinberg::Vst::SpeakerArrangement* outputs,
                                                     Steinberg::int32 numOuts) override;
    Steinberg::tresult PLUGIN_API process(Steinberg::Vst::ProcessData& data) override;
    Steinberg::tresult PLUGIN_API connect(Steinberg::Vst::IConnectionPoint* other) override;
    // The editor's firmware choice (DigiemuController::chooseFirmware).
    Steinberg::tresult PLUGIN_API notify(Steinberg::Vst::IMessage* message) override;

    // THE **STATE's **SERIALIZATION (**THE **`IBStream*`**'s **API**).
    Steinberg::tresult PLUGIN_API setState(Steinberg::IBStream* state) override;
    Steinberg::tresult PLUGIN_API getState(Steinberg::IBStream* state) override;

private:
    // THE **PANEL's **BUTTONS (THE **PARAMETERS): **THE **PROCESSOR **READS
    // **THEM **FROM **`IParameterChanges`** (THE **VST3's **STANDARD's
    // **FLOW** - **THE **CONTROLLER's **`setParamNormalized`** **IS **THE
    // **OTHER's END**).
    void handleParameters(Steinberg::Vst::ProcessData& data);
    void applyPanelButton(Steinberg::Vst::ParamID id, bool pressed);
    // The booted firmware's device (digiemu::Device): its panel wires.
    int device_ = 0;
    // THE **PARAMETER's ID **AT **A **GIVEN's INDEX (THE **QUEUE **DOES
    // **NOT **CARRY **THE **ID** - **THE **INDEX **IS **THE **ID**).

    // THE **BOOT (THE **MACHINE **AND **THE **WORKER**).
    bool bootMachine(const std::string& image_path);
    // No engine: publish why (the editor shows it). Always false.
    bool failBoot(const std::string& ref, const std::string& why);
    void teardownMachine();
    // M12a: the running machine's state into machine_state_ (the native
    // engine only; the caller holds boot_mutex_).
    bool captureMachineState();
    // M12e: "Load samples" - the WAVs onto the +Drive, the native first boot
    // (cf_firstboot.h) on a worker thread while the old machine plays on,
    // then the rebuilt machine and LOAD TO PROJ driven on its panel.
    void startSampleJob(std::vector<std::string> wavs);
    void sampleJob(std::vector<std::string> wavs);
    void joinSampleJob();
    // M12f: "Save snapshot" (vst3_firmware.h's .dgsnap) on the job thread.
    void startSnapshotSave(std::string path);
    void snapshotSaveJob(std::string path);
    // M12i: another card (DigiemuController::chooseCard) on the job thread.
    void startCardJob(std::string path);
    void cardJob(std::string path);
    // M14b: the native first boot of a firmware folder the standalone has not
    // booted (vst3_firmware firstBootSnapshotFor), on the job thread; the
    // machine boots from its .dgsnap when it is done.
    bool startFirstBoot(const std::string& ref, const std::string& snap);
    void firstBootJob(std::string ref, std::string snap, std::string asked);
    std::atomic<bool> first_boot_running_{false};
    // M12f: the base of a machine booted from boot_image_ (no snapshot file
    // could be written): a Save snapshot needs the image its state is
    // against. Empty otherwise (the reference gives the base back).
    std::shared_ptr<const std::vector<uint8_t>> rebuilt_base_;
    std::vector<uint8_t> rebuilt_base_writes_;
    std::shared_ptr<SampleJob> job_ = std::make_shared<SampleJob>();
    std::thread job_thread_;
    std::atomic<bool> job_cancel_{false};
    std::string current_ref_;          // the firmware the engine runs
    // the next bootMachine boots this image with these card writes (once)
    std::shared_ptr<const std::vector<uint8_t>> boot_image_;
    std::vector<uint8_t> boot_card_writes_;
    CardStamp boot_card_stamp_;        // M12i: the card boot_image_ goes with
    bool env_samples_started_ = false;
    std::atomic<int> env_job_delay_ms_{0};         // the env-triggered job starts this much later

    // M12i: the +Drive written in place, as a real SD card (the user's choice,
    // 2026-12-04). One instance owns a card file at a time (<card>.lock,
    // held open, gone when the instance goes); its machine writes the card
    // itself only while the card is the one the machine read (card_bound_,
    // the card stamp). Otherwise the writes stay in the machine's state as
    // before (M12h) and the menu says why.
    std::string card_choice_;          // the project's own card ("" = the firmware's)
    std::string cardFor(const std::string& ref) const;
    std::string card_path_;            // the running machine's card ("" = none)
    void* card_lock_ = nullptr;        // HANDLE of card_lock_for_ + ".lock"
    std::string card_lock_for_;
    bool card_write_ = false;          // the machine writes its card in place
    CardStamp card_bound_;             // the card the running machine goes with
    CardStamp state_card_;             // the card machine_state_ goes with
    std::string card_note_;
    bool acquireCard(const std::string& card);
    void releaseCard();
    // The machine's card writes into the file (write mode; under boot_mutex_).
    bool flushCard(const char* when);
    // The card stamp a state taken now goes with.
    CardStamp cardStampForState() const { return card_bound_; }

    // THE **AUDIO's INPUT (THE **DAW -> THE **SSI's WORDS**).
    void pushAudioIn(Steinberg::Vst::ProcessData& data);

    // THE **MIDI's INPUT (THE **EVENTS -> THE **BYTES**).
    void handleMidi(Steinberg::Vst::ProcessData& data);

    // THE **OUTPUT (THE **RING -> THE **DAW**).
    void writeOutput(Steinberg::Vst::ProcessData& data);

    // Pull up to `frames` 48 kHz stereo frames from the host ring into src_
    // (only the bytes the ring really had; an under-run adds nothing).
    void fetchFrames(size_t frames);

    cf::Machine* machine_ = nullptr;
    cf::Host* host_ = nullptr;
    VirtualMidiPort* vmidi_ = nullptr;   // M15: the USB-MIDI port pair (Transfer)
    // The default engine (M7): the upstream standalone's emulator in its own
    // process. DIGIEMU_ENGINE=native (or engine=native in digiemu-bridge.ini)
    // runs the in-process cf::Host instead.
    Bridge* bridge_ = nullptr;
    EngineLink* link_ = nullptr;
    bool bootBridge();
    bool boot_attempted_ = false;
    bool active_ = false;       // setActive(true) and not yet false
    bool engineUp() const { return host_ != nullptr || bridge_ != nullptr; }
    void sendPanel(const cf::PanelEvent& e);
    void sendMidi(const uint8_t* bytes, size_t n);

    // THE **AUDIO's INPUT's **RING (THE **DAW's **FLOAT32 -> **THE **SSI's
    // **32-bit's WORDS**). **THE **WORDS **ARE **THE **24-bit's SAMPLE
    // **SHIFTED **LEFT **BY **8** (THE **DMA's FORMAT**).
    std::vector<uint32_t> rx_words_;
    std::vector<uint32_t> rx_scratch_;

    // The output path. MEASURED FORMAT (cf_periph.cpp:965-968, the same
    // bytes boot_clean writes as the 48 kHz gate WAV): the host ring carries
    // 48 kHz stereo 16-bit LE PCM, 4 bytes per frame, L then R.
    //   out_bytes_  - the bytes read from the ring this call (+ carry)
    //   src_        - interleaved float L/R frames at 48 kHz, not yet played
    //   resample_*  - linear-interpolation resampler 48 kHz -> host rate;
    //                 step = 48000 / host rate (1.0 at 48 kHz = plain copy)
    std::vector<uint8_t> out_bytes_;
    uint8_t byte_carry_[4] = {0, 0, 0, 0};
    size_t byte_carry_n_ = 0;
    std::vector<float> src_;
    size_t src_frames_ = 0;
    double resample_pos_ = 0.0;
    double resample_step_ = 1.0;

    // THE **PANEL's **STATE (THE **WHOLE's CHANNEL's **BITMASK**).
    uint8_t panel_state_ = 0;
    bool panel_dirty_ = false;

    std::string image_path_;
    // M12a: the machine's saved state (Machine::saveState): restored by
    // the next boot on the same firmware, written into the project.
    std::vector<uint8_t> machine_state_;
    std::vector<uint8_t> machine_pcm_;   // the output made before the state
    std::string firmware_path_;
    bool counted_ = true;

    // THE **OFFLINE's MODE's **COUNTERS.
    bool offline_ = false;
    // THE **RX's LOG's **LAST's VALUE (THE **ONLY's LOGGED's **CHANGES**).
    // THE **LIVE's MODE (THE **THREADED's DSP**): **THE **UPSTREAM's LIVE
    // **MODE **RUNS **THE **DSP **ON **ITS **OWN's THREAD** - **THE
    // **SEQUENTIAL's MODE **IS **THE **BIT-EXACT's ONE** **AND **THE
    // **COUNTED's MODE **IS **5.9x **SLOWER **THAN **REAL's TIME** (SO **THE
    // **PLUGIN **CANNOT **PLAY **LIVE **WITHOUT **THIS**).
    bool live_mode_ = false;
    // THE **BOOT's MUTEX (THE **SEGFAULT's **CAUSE**): **THE **BOOT **IS **ON
    // **THE **AUDIO's THREAD **AND **TWO's THREADS **CAN **CALL **`process()`
    // **AT **ONCE** (**THE **VALIDATOR's **REALTIME's TEST**).
    std::mutex boot_mutex_;
    // THE **LIVE's PARAMETER (THE **M5**): **-1.0 **= **THE **AUTO** (**THE
    // **HOST's MODE **DECIDES**), **0.0 **= **THE **COUNTED's MODE, **1.0 **=
    // **THE **LIVE's MODE**.
    double live_param_ = -1.0;
    // THE **LIVE's THROUGHPUT's MEASUREMENT (THE **WALL's START **AND **THE
    // **LAST's LOGGED's STEPS**).
    uint64_t live_wall_start_ = 0;
    uint64_t live_logged_steps_ = 0;
    // The field log (%TEMP%\digiemu-plugin.log): the DAW's setup and, every
    // 2 s, the engine's real-time ratio and under-runs - so a DAW's report
    // is a measurement, not a guess.
    void diag(const char* fmt, ...);
    int32_t diag_mode_ = -1;
    double diag_rate_ = 0.0;
    int32_t diag_max_block_ = 0;
    int32_t diag_last_block_ = 0;
    uint64_t diag_last_ms_ = 0;
    uint64_t diag_last_charged100ns_ = 0;   // M16b2: GetProcessTimes (tick-sampled)
    uint64_t diag_last_underruns_ = 0;
    uint64_t diag_last_steps_ = 0, diag_last_stops_ = 0, diag_last_cpu100ns_ = 0;   // M15f
    double diag_last_guest_ = 0.0;
    // THE **MIDI's LOG's **LAST's VALUE (THE **ONLY's LOGGED's **CHANGES**).
    uint64_t midi_logged_pushed_ = 0;
    uint64_t midi_logged_daddr_ = 0;
    uint64_t rx_logged_in_ = 0;
    uint64_t rx_logged_out_ = 0;
    // THE **OFFLINE's WAIT's BUDGET (THE **MILLISECONDS**): **THE **BOOT's
    // **TIME **IS **THE **WAIT's **BUDGET** (THE **SEQUENTIAL's GATE **RUNS
    // **13 **s **FOR **2.1 **s **OF **AUDIO** - **THE **EMULATED's BOOT **IS
    // **THE **SLOW's PART**).
    int offline_wait_ms_ = 30000;
};

}  // namespace digiemu
