// THE HEADLESS's MACHINE: **THE **TWO's CORES, **THE **SHARED's WINDOW,
// **THE **PERIPHERALS, **THE **PANEL's INPUT **AND **THE **RUN's LOOP -
// **EXTRACTED **OUT **OF **boot_harness.cpp** (Phase 11ch) **SO **THE
// VST3's WRAPPER **AND **THE **ENGINE's PROCESS **CAN **BOTH **LINK
// **IT**.
//
// **ZERO **GLOBAL **AND **MULTI-INSTANCE-SAFE: **THE **MACHINE's STATE
// **IS **THE **MEMBERS** (THE **TWO's CORES, **THE **SHARED's RAM, **THE
// SCHEDULER, **THE **PERIPHERALS, **THE **CLOCK).** THE **ONLY's
// FILE-SCOPE's STATE **IS **THE **GUEST's CLOCK (`cf::g_now_ms`), **WHICH
// **THE **PERIPHERALS **READ** - **A **SHARED's TIME's BASE, **NOT **THE
// MACHINE's.
//
// **THE **SERVICE's ORDER **IS **PART **OF **THE **CONTRACT** (THE
// UPSTREAM's: the sources, THEN the timers, AND `pits.service()` LAST) -
// **A **REORDERING **IS **A **BEHAVIOUR's CHANGE, **NOT **A **REFACTOR.
//
// **NO **DIAGNOSTIC **HOOK **LIVES **HERE.** THE LIBRARY **INSTALLS **NO
// UC_HOOK_CODE **AND **NO **UC_HOOK_MEM_*: **cf_engine.h:61's WARNING
// **IS **THE **REASON** - **A **MEMORY's HOOK **MARKS **THE **WHOLE's
// 1 MiB's PAGE **AS **A **TLB_WATCHPOINT **AND **KICKS **UNICORN **OFF
// **THE **FAST's PATH.** THE **INSTRUMENTS **ARE **THE **CALLER's
// BUSINESS (**`raise_cb_`, **`step_cb_`, **`log_cb_`**) - **THE **VST3
// **WILL **NOT **PAY **FOR **THE **DIAGNOSTIC's TAX.**

#ifndef CF_MACHINE_H
#define CF_MACHINE_H

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "cf_dsp.h"
#include "cf_state.h"
#include "cf_edma.h"
#include "cf_engine.h"
#include "cf_periph.h"
#include "cf_usb.h"
#include "cf_esdhc.h"

namespace cf {

struct Image {
    // THE TIMERS' COUNTDOWNS (THE IMAGE's "DGTM" SECTION): THE PITs' FOUR
    // REMAINING COUNTDOWNS, THEN THE DTIMs' FOUR.
    double timers[8] = {0};
    int timers_count = 0;
    uint32_t cores = 0;
    uint32_t pages = 0;
    // Per core: the mapped ranges, the pages (base + data), the registers,
    // the forced MMIO values and the MOVEC control registers.
    struct Core {
        std::vector<std::pair<uint64_t, uint64_t>> ranges;
        std::vector<std::pair<uint64_t, std::vector<uint8_t>>> pages;
        std::vector<std::pair<uint32_t, uint64_t>> regs;
        std::vector<std::pair<uint64_t, uint32_t>> mmio;
        std::vector<std::pair<uint32_t, uint32_t>> ctl;
    };
    std::vector<Core> core;
    // M12b: the UART8 TX channel's queued completions (the optional
    // "DGTX" trailer, snap_import.cpp).
    int tx_pending = 0;
};

class Machine {
public:
    struct Options {
        std::string dll;          // the patched Unicorn's DLL
        std::string snapshot;     // the DGNATIVE2's container
        // The DGNATIVE2 bytes themselves (snap_import.h): when set, they are
        // booted and `snapshot` is only a label for the logs.
        std::shared_ptr<const std::vector<uint8_t>> image;
        bool sr_last = false;     // the A/B: the SR's restore's order
        uint64_t ms = 0;          // the run's length (0 = the budget only)
        uint64_t budget = 0;      // the instruction's budget
        uint64_t quantum = 320000;
        uint64_t steps = 400000;  // the deadline's step's count
        // THE **CLOCK's RATE: **THE **INSTRUCTIONS **PER **EMULATED's
        // SECOND** (THE **TIMER's **DEADLINE's **DENSITY **AND **THE
        // SSI's **PERIOD**). **THE **DEFAULT: **64 **MHz** - **THE
        // **BIT-EXACT's **GATE's **RATE** (THE **UPSTREAM's **COUNTED
        // **MODE's **RATE**). **THE **UPSTREAM's LIVE **MODE **RUNS
        // **THE **GUEST **AT **18.72 **MHz** (emu/gui.py's post_intro_ips
        // = **4 **x **INSTR_PER_SEC**) - **=>** **THE **LIVE-MODE's
        // **RATE **IS **A **SEPARATE's **DECISION**, **AND **THE **GATE
        // **STAYS **AT **64 **MHz.**
        uint64_t ips = 64000000;
        // THE DIAGNOSTIC's MODE: **THE **v191's PHASE's HOOKs **AND **THEIR
        // PRINTS** (THE **INSTRUMENT's BUSINESS, **NOT **THE **ENGINE's**).
        bool diagnostic = false;
        // THE THREADED's DSP (THE UPSTREAM's `threaded`, emu/dsplink.py:291):
        // **THE **RENDER **RUNS **ON **ITS **OWN's THREAD** (THE **UPSTREAM's
        // **LIVE's MODE**). **THE **DEFAULT **IS **FALSE** - **THE
        // **BIT-EXACT's PATH **STAYS **SEQUENTIAL** (THE **UPSTREAM's OWN
        // **NOTE**: "every other run steps the DSP in line, so it is
        // deterministic").
        bool threaded_dsp = false;
        // THE **LIVE's MODE (THE **M5's MODE**): **THE **UPSTREAM's LIVE's
        // **MODE** - **THE **SPEED's OPTIONS **+ **THE **FAST's STEPPER **+
        // **THE **FAST's IDLE**. **THE **COUNTED's GATE **MUST **NOT **USE
        // **IT** (THE **GATE **IS **THE **BIT-EXACT's PATH**).
        bool live_mode = false;
        // The golden script: PLAY at 0 ms, TRIG 1 at 60-100 ms (the gate's
        // tools/phase1_boot_audio.py --play --trig 1). The plugin turns it off:
        // there the user presses PLAY (M8).
        bool script_panel = true;
        // The script's two keys as panel wires (channel, mask). Default: the
        // Digitone's measured ones (PLAY (3, 0x04), TRIG 1 (3, 0x02)); the
        // Digitakt's are PLAY (4, 0x10) and TRIG 1 (0, 0x01) (devices/
        // digitakt.toml [panel.exceptions]: code 10 = [4, 4], 24 = [0, 0]).
        uint8_t script_play_ch = 3, script_play_mask = 0x04;
        uint8_t script_trig_ch = 3, script_trig_mask = 0x02;
        // The sequencer's clock: the INTC0 software-forced sources (emu/
        // intfrc.py). The upstream GUI installs it; the Session that made
        // the golden gate does NOT - so the gate keeps it off and the
        // plugin turns it on (M8).
        bool forced_irqs = false;
        // The soft-float HLE (cf_softfloat.h): on, as in every upstream
        // session.
        bool softfloat = true;
        // M12b: the eSDHC + the +Drive card (the image file, opened
        // read-only; empty = a blank in-memory card).
        bool esdhc = true;
        std::string card;
        // M12e: writes already on that card (cf::SdCard::saveWrites, DGCW1)
        // - e.g. what a native first boot left (cf_firstboot.h).
        std::vector<uint8_t> card_writes;
        // M15: the USB OTG controller in device mode and a host on the
        // cable (cf_usb.h) - Elektron Transfer's way in. Off for the gates.
        bool usb = false;
    };

    Machine();
    ~Machine();

    // THE MACHINE's CONSTRUCTION: THE IMAGE, THE TWO's CORES, THE SHARED's
    // WINDOW, THE PERIPHERALS AND THE PANEL's INPUT.
    bool create(const Options& o);
    void destroy();

    // THE RUN: THE UPSTREAM'S LOOP (THE PANEL's SEQUENCE, THE DEADLINE's
    // STEP, THE SERVICE AT THE BOUNDARY).
    void run();

    // THE **STEP: **ONE **ITERATION **OF **THE **RUN's LOOP** (Phase 11ci,
    // M2: **THE **HOST's WORKER **NEEDS **THE **STEP **TO **BE
    // **INTERRUPTIBLE** - **THE **PANEL **AND **THE **MIDI **MUST **LAND
    // **ON **A **STEP's BOUNDARY**). **RETURNS **FALSE **WHEN **THE **RUN
    // **IS **OVER.** **THE **SEQUENCE **AND **THE **ORDER **ARE **THE
    // **SAME's **AS **`run()`** - **THE **CRC's GATE **PROVES **IT.**
    bool runStep();

    // THE CALLER's HOOKS (THE DIAGNOSTIC's LAYER's BUSINESS - **NOTHING
    // **IN **THE **LIBRARY **KNOWS **THAT **THEY **EXIST**).
    void setLogCallback(std::function<void(const std::string&)> cb) {
        log_cb_ = cb;
    }
    void setRaiseCallback(
        std::function<void(uint16_t, int, uint32_t, uint64_t)> cb) {
        raise_cb_ = cb;
    }
    void setStepCallback(std::function<void(uint64_t)> cb) {
        step_cb_ = cb;
    }
    // THE CLOCK's CALLBACK: THE GUEST's INSTRUCTION's COUNT, AFTER EVERY
    // STEP (THE DIAGNOSTIC's LAYER's GLOBALS SEE THE CLOCK WITHOUT THE
    // LIBRARY WRITING A GLOBAL).
    void setClockCallback(std::function<void(uint64_t)> cb) {
        clock_cb_ = cb;
    }

    // THE ACCESSORS (THE HARNESS's INSTRUMENTS AND THE VST3's WRAPPER).
    Core* cores() { return cores_; }
    Scheduler& scheduler() { return sched_; }
    SsiDma& ssi() { return ssi_; }
    Timers& timers() { return timers_; }
    DspLink& link() { return link_; }
    EdmaSsrt& ssrt() { return ssrt_; }
    IdleSpin& idle() { return idle_; }
    Image& image() { return img_; }
    std::vector<uint8_t>& sharedRam() { return shared_ram_; }
    uint64_t instructions() const { return executed_main_; }
    uint64_t steps() const { return steps_; }
    bool failed() const { return failed_; }
    uint64_t totalExecuted() const { return sched_.totalExecuted(); }

    // THE PANEL's BUTTON: ONE GROUP's WHOLE STATE BITMASK, **ON **THE
    // GROUP's OWN CHANNEL** (THE UPSTREAM'S emu/panelin.py:97-110).
    void panelButton(Core& main, uint8_t channel, uint8_t mask);
    // An encoder turn: UART8 tag 0x3 + a signed delta (emu/panelin.py
    // encode_encoder), delivered exactly like a button report.
    void panelEncoder(Core& main, uint8_t channel, int8_t delta);

    // THE **MIDI's INPUT (THE **VST3's **MIDI **IN, **PHASE M4**):
    //
    // **THE **UPSTREAM's `feed()` (emu/midi.py:96-106) **VERBATIM**: **THE
    // **BYTES **GO **WHERE **eDMA **CHANNEL 36's **DADDR **POINTS, **THE
    // **DADDR **ADVANCES **MODULO **THE **RING **THE **DESCRIPTOR's **DMOD
    // **SETS, **AND **THE **VECTOR 156 **IS **RAISED** (THE **UPSTREAM's
    // **`deliver`**) **SO **THE **FIRMWARE's OWN's ISR **DRAINS **THE
    // **RING **AND **HANDS **THE **BYTES **TO **THE **MIDI's PARSER**.
    //
    // **=>** **THE **MIDI's PATH **IS **THE **PANEL's PATH **WITH **ANOTHER's
    // **CHANNEL **AND **VECTOR** - **AND **THE **UPSTREAM **SAYS **SO**:
    // "**It **is **the **panel **link's **mechanism **on **UART8 **/
    // **channel 34 **/ **vector 154 **again, **so **it **is **fed **the
    // **same **way**."
    //
    // **THE **CALLER **MUST **BE **ON **THE **WORKER's THREAD** (THE
    // **GUEST's MEMORY **IS **NOT **THREAD-SAFE**).
    bool midiBytes(Core& main, const uint8_t* data, size_t count);
    uint64_t midiBytesIn() const { return midi_bytes_in_; }
    // THE **GUEST's SIDE (THE **MIDI's CONSUMPTION's PROOF**): **THE
    // **FIRMWARE's ISR **DRAINS **THE **RING **BY **ADVANCING **THE
    // **TCD36's DADDR** - **=>** **THE **DADDR's MOVEMENT **IS **THE
    // **GUEST's CONSUMPTION** (**AND **THE **PUSHED's COUNTER **IS **THE
    // **OTHER's END**).
    uint64_t midiDaddr();

    // THE LOG: THE LIBRARY'S OWN MESSAGES, ROUTED OUT (NO PRINTF IN THE
    // LIBRARY - **THE **VST3's WRAPPER **DECIDES **WHERE **THEY **GO**).
    void logf(const char* fmt, ...);

    // THE ENGINE's STATE: **THE **CLOCK **AND **THE **DIAGNOSTIC's
    // COUNTERS - **ONE **PER **cf::Machine** (THE **MULTI-INSTANCE's
    // SAFETY). **THE **MACHINE **OWNS **IT **AND **HANDS **IT **TO **THE
    // PERIPHERALS** - **SO **TWO **PLUGIN's INSTANCES **IN **ONE **DAW
    // **DO **NOT **SHARE **A **CLOCK.**
    // M12a: the live machine's save/restore (cf_save.h). saveState runs
    // between steps on the thread that runs the machine; restoreState runs
    // right after create() on the same base image, before the first step.
    // A state refused by its checks leaves the machine as create() made
    // it; a failure while applying (a map, a write) needs a fresh create().
    bool saveState(std::vector<uint8_t>& out, std::string* why = nullptr);
    bool restoreState(const uint8_t* data, size_t size,
                      std::string* why = nullptr);
    uint64_t imageFingerprint();
    Esdhc* esdhc() { return esdhc_.get(); }
    UsbOtg* usb() { return usb_.get(); }
    EngineState& state() { return state_; }
    const EngineState& state() const { return state_; }

private:
    // THE RAISE's THUNK: **`raise_hook` IS **A **PLAIN **FUNCTION's
    // POINTER** (cf_engine.h:354) - **SO **THE **CONTEXT **COMES
    // **THROUGH **THE **MACHINE's **OWN **STATE** (**THE **ONLY's ONE
    // **AND **IT **IS **PER-INSTANCE**).
    static void raise_thunk(uint16_t vec, int level, uint32_t sr,
                          void* ctx);

    // THE **STATE **MUST **BE **DECLARED **BEFORE **THE **PERIPHERALS
    // **THAT **TAKE **ITS **POINTER** (THE **C++'s **MEMBER's
    // INITIALISATION's ORDER).
    EngineState state_;
    Image img_;
    // THE **MIDI's **COUNTER (THE **INSTRUMENT**): **THE **BYTES **THE
    // **GUEST **RECEIVED**.
    uint64_t midi_bytes_in_ = 0;
    Core cores_[2];
    std::vector<uint8_t> shared_ram_;
    Scheduler sched_{cores_[0], cores_[1], &state_};
    bool has_dsp_ = true;       // the image has a second ColdFire (the Digitone's DSP)
    bool softfloat_ = true;
    std::vector<std::shared_ptr<void>> sf_hooks_;   // the soft-float hooks' contexts
    Timers timers_{cores_[0], 64000000, &state_};
    SsiDma ssi_{cores_[0], 48000, 64000000, &state_};
    ForcedIrqs forced_{cores_[0], &timers_};
    // THE **CLOCK's RATE **IS **A **MEMBER** (THE **PERIPHERALS' **CTORs
    // **GET **THE **DEFAULT**, **AND **THE **CREATE() **SETS **THE
    // **CHOSEN's ONE** - **THE **MACHINE **OWNS **IT**).
    uint64_t ips_ = 64000000;
    DspLink link_{cores_[0], cores_[1], &state_};
    EdmaSsrt ssrt_{cores_[0], &state_};
    IdleSpin idle_{cores_[0]};
    std::unique_ptr<Esdhc> esdhc_;   // M12b: null when the driver is not found
    std::unique_ptr<UsbOtg> usb_;    // M15: null unless Options::usb
    ForcedIrqs forced1_{cores_[0], &timers_, 0xFC04C000, 128, 1ull << 6};
    std::function<void(const std::string&)> log_cb_;
    std::function<void(uint16_t, int, uint32_t, uint64_t)> raise_cb_;
    std::function<void(uint64_t)> step_cb_;
    std::function<void(uint64_t)> clock_cb_;
    uint64_t executed_main_ = 0;
    uint64_t steps_ = 0;
    // THE **PANEL's **SEQUENCE's **STATE** (THE **PLAY's **DOWN, **THE
    // **PLAY's **UP, **THE **TRIG's **DOWN**): **IT **SURVIVES **THE
    // **STEP's **BOUNDARIES** (Phase 11ci, M2).
    int panel_done_ = 0;
    uint8_t script_play_ch_ = 3, script_play_mask_ = 0x04;
    uint8_t script_trig_ch_ = 3, script_trig_mask_ = 0x02;
    uint64_t budget_ = 0;
    uint64_t quantum_ = 320000;
    uint64_t ms_ = 0;
    uint64_t fingerprint_ = 0;
    bool failed_ = false;
};

}  // namespace cf

#endif  // CF_MACHINE_H
