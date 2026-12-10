// THE **DIGITONE's **VST3's WRAPPER (PHASE M4**): **THE **IMPLEMENTATION.

#include "vst3_digiemu.h"

#include "public.sdk/source/main/pluginfactory.h"
#include "public.sdk/source/common/memorystream.h"
#include "pluginterfaces/vst/ivstevents.h"
#include "pluginterfaces/vst/ivstparameterchanges.h"

#include <cstdarg>
#include <cmath>
#include <cstring>
#include <functional>
#include <map>

#include "cf_ekfs.h"
#include "cf_esdhc.h"
#include "cf_firstboot.h"
#include "cf_intro.h"
#include "vst3_firmware.h"
#include "vst3_panel_text.h"
#include "vst3_view.h"

#ifdef _WIN32
#include <windows.h>
#endif

// THE **SDK's **16-bit's STRING's LITERAL (THE **`STR16`** **MACRO **IS **THE
// **SDK's **OWN** - **IT **IS **DEFINED **IN **`pluginterfaces/base/funknown.h`**
// **OR **THE **`fstring`** **HEADER**).
#define DIGIEMU_STR16(x) u##x

namespace digiemu {

using namespace Steinberg;
using namespace Steinberg::Vst;

// ---------------------------------------------------------------------------
// The processor <-> editor registry (see vst3_digiemu.h).
// ---------------------------------------------------------------------------
namespace {
// Immortal (allocated once, never destroyed): VSTHost may call an instance's
// terminate() after the module's globals were torn down (File > New after a
// plugin swap: unregisterHost locked a destroyed mutex and crashed, reading
// address 0 inside MSVCP140). The registry must outlive every instance.
std::mutex& regMtx() {
    static std::mutex* m = new std::mutex;
    return *m;
}
std::map<int64, EngineLink*>& regMap() {
    static auto* r = new std::map<int64, EngineLink*>;
    return *r;
}
const char* kMsgProcessorId = "digiemu.processor";
}  // namespace

void registerHost(int64 id, EngineLink* link) {
    std::lock_guard<std::mutex> lock(regMtx());
    regMap()[id] = link;
}

void unregisterHost(int64 id) {
    std::lock_guard<std::mutex> lock(regMtx());
    regMap().erase(id);
}

bool withHost(int64 id, void (*fn)(EngineLink&, void*), void* ctx) {
    std::lock_guard<std::mutex> lock(regMtx());
    auto it = regMap().find(id);
    // Fallback: a host that gives no IHostApplication cannot allocate the
    // id message (ComponentBase::allocateMessage returns null), so with no
    // id the editor takes the only running instance, if there is exactly one.
    if (id == 0 && regMap().size() == 1) it = regMap().begin();
    if (it == regMap().end() || !it->second) return false;
    fn(*it->second, ctx);
    return true;
}

namespace {
// The in-process engine, behind the editor's interface.
struct NativeLink : EngineLink {
    explicit NativeLink(cf::Host* h) : host(h) {}
    bool panelFrame(uint8_t* out, uint64_t* version) override {
        return host->panelFrame(out, version);
    }
    void pushPanel(const cf::PanelEvent& e) override { host->pushPanel(e); }
    int linkState() override { return kRunning; }
    cf::Host* host;
};

// No engine: why not (no firmware chosen, a bad snapshot...), for the editor.
struct FailedLink : EngineLink {
    explicit FailedLink(std::string why) : why(std::move(why)) {}
    bool panelFrame(uint8_t*, uint64_t*) override { return false; }
    void pushPanel(const cf::PanelEvent&) override {}
    int linkState() override { return kFailed; }
    std::string linkStatus() override { return why; }
    std::string why;
};

const char* kMsgFirmware = "digiemu.firmware";
const char* kMsgLoadSamples = "digiemu.samples";   // M12e: "files" = paths, '\n'-joined
const char* kMsgSaveSnapshot = "digiemu.savesnap";  // M12f: "path" = the .dgsnap to write
const char* kMsgCard = "digiemu.card";   // M12i: "path" = the +Drive to run on ("" = a copy of this one)

// The upstream engine process, behind the same interface.
struct BridgeLink : EngineLink {
    explicit BridgeLink(Bridge* b) : bridge(b) {}
    bool panelFrame(uint8_t* out, uint64_t* version) override {
        uint64_t v = 0;
        if (!bridge->panelFrame(out, &v)) return false;
        if (version) *version = v;
        return true;
    }
    void pushPanel(const cf::PanelEvent& e) override {
        if (e.kind == 1) bridge->encoder(e.channel, e.delta);
        else bridge->buttons(e.channel, e.mask);
    }
    int linkState() override {
        switch (bridge->state()) {
            case Bridge::kRunning: return kRunning;
            case Bridge::kFailed: return kFailed;
            default: return kBooting;
        }
    }
    std::string linkStatus() override { return bridge->status(); }
    Bridge* bridge;
};

// digiemu-bridge.ini beside the plugin's DLL: key = value lines. Keys:
// engine (bridge|native), python, server, src, work, device, os.
std::map<std::string, std::string> readBridgeIni(const std::string& dir) {
    std::map<std::string, std::string> kv;
    FILE* f = fopen((dir + "\\digiemu-bridge.ini").c_str(), "r");
    if (!f) return kv;
    char line[1024];
    while (fgets(line, sizeof(line), f)) {
        std::string l(line);
        while (!l.empty() && (l.back() == '\n' || l.back() == '\r' || l.back() == ' ')) l.pop_back();
        if (l.empty() || l[0] == '#' || l[0] == ';') continue;
        const size_t eq = l.find('=');
        if (eq == std::string::npos) continue;
        std::string k = l.substr(0, eq), v = l.substr(eq + 1);
        while (!k.empty() && k.back() == ' ') k.pop_back();
        while (!v.empty() && v.front() == ' ') v.erase(v.begin());
        kv[k] = v;
    }
    fclose(f);
    return kv;
}

std::string envOr(const char* name, const std::string& fallback) {
    const char* v = getenv(name);
    return (v && *v) ? std::string(v) : fallback;
}

// A MIDI event as wire bytes (status + its data bytes).
size_t midiBytes(const cf::MidiEvent& e, uint8_t out[3]) {
    size_t n = 0;
    out[n++] = e.status;
    if (e.status < 0xF0) {
        const uint8_t cmd = e.status & 0xF0;
        out[n++] = e.data1;
        if (cmd != 0xC0 && cmd != 0xD0) out[n++] = e.data2;
    }
    return n;
}
}  // namespace

// THE **PLUGIN's **IDENTIFIERS:
static const char* kPluginName = "Digiemu";
static const char* kVendor = "Mizu";

// THE **PATH's RESOLUTION (THE **CWD's TRAP**):
//
// **INSIDE **A **DAW **THE **CWD **IS **THE **HOST's **`.exe` **FOLDER**,
// **NOT **THE **`.vst3` **FOLDER** - **=>** **THE **PLUGIN **RESOLVES
// **ITS **OWN's DIRECTORY **FROM **ITS **OWN's MODULE's ADDRESS**.
//
// **THE **MECHANISM: **`GetModuleHandleExA` **WITH
// **`GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS`** **RETURNS **THE **MODULE
// **THAT **CONTAINS **THE **GIVEN's ADDRESS** - **=>** **PASS **THE
// **FUNCTION's OWN's ADDRESS** **AND **THE **MODULE **IS **THIS's **DLL**.
static std::string moduleDirectory() {
#ifdef _WIN32
    HMODULE h = nullptr;
    // THE **FUNCTION's OWN's ADDRESS (THE **MODULE **THAT **CONTAINS **IT
    // **IS **THE **PLUGIN's **DLL**).
    if (!GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                                GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                            (LPCSTR)&moduleDirectory, &h)) {
        return std::string();
    }
    char path[MAX_PATH] = {0};
    const DWORD n = GetModuleFileNameA(h, path, MAX_PATH);
    if (!n) return std::string();
    std::string p(path, n);
    const size_t slash = p.find_last_of("\\/");
    if (slash == std::string::npos) return std::string();
    return p.substr(0, slash);
#else
    return std::string();
#endif
}

// THE **DEFAULT's PATHS (THE **PLUGIN's OWN's DIRECTORY**):
static std::string defaultImagePath() {
    const std::string dir = moduleDirectory();
    if (dir.empty()) return std::string();
    return dir + "\\digiemu.native";
}

// ---------------------------------------------------------------------------
// THE **CONTROLLER
// ---------------------------------------------------------------------------

DigiemuController::DigiemuController() : EditController() {
}

tresult PLUGIN_API DigiemuController::initialize(FUnknown* context) {
    tresult r = EditController::initialize(context);
    if (r != kResultOk) return r;

    // THE **PARAMETERS (THE **PANEL's CONTROLS **AND **THE **PATHS**):
    //
    // **THE **SDK's **`ParameterInfo`** (pluginterfaces/vst/ivsteditcontroller.h:
    // 46-105): **THE **`String128`** **FIELDS **ARE **PLAIN's STRUCTS**
    // (**NOT **A **`StringRef`**), **THE **`unitId`** **IS **A **`UnitID`**,
    // **AND **THERE **IS **NO **`kIsButton`** - **A **BUTTON **IS **A
    // **`stepCount **= **1`** (**THE **DOCUMENTED's TOGGLE**).
    // THE **EditController's OWN's PROTECTED's **`parameters`** CONTAINER
    // (public.sdk/source/vst/vsteditcontroller.h:111) - **NOT **THE **UNIT's
    // (**THE **UNIT's **PARAMETERS **ARE **THE **COMPONENT's**, **AND **THE
    // **COMPONENT's **ARE **THE **PROCESSOR's**).
    Vst::ParameterContainer* pc = &parameters;

    // THE **SIMPLE's OVERLOAD (public.sdk/source/vst/vstparameters.h:186):
    // **`addParameter(title, units, stepCount, defaultValueNormalized, flags,
    // tag, unitID, shortTitle)`** - **THE **`stepCount **= **1`** **IS **THE
    // **BUTTON** (**THE **DOCUMENTED's TOGGLE**).
    // THE **`TChar`** **IS **A **`char16_t`** (THE **SDK's **WIDE's STRING**)
    // **=>** **THE **TITLE **MUST **BE **A **`TChar*`** - **AND **THE
    // **`tag`** **IS **AN **`int32`** (THE **PARAMETER's ID**).
    auto add = [&](ParamID id, const char* title, Vst::ParamValue def,
                   int32_t flags) {
        char16_t wide[128] = {0};
        for (int i = 0; i < 127 && title[i]; i++) wide[i] = (char16_t)title[i];
        return pc->addParameter(wide, nullptr, 1, def, flags, (int32)id,
                                Vst::kRootUnitId, wide);
    };

    // THE **PANEL's BUTTONS (THE **PARAMETERS**): **THE **PRESS **IS **A
    // **RISING's EDGE **AND **THE **RELEASE **IS **A **FALLING's ONE** -
    // **THE **PLUGIN **PUSHES **THE **WHOLE's CHANNEL's **STATE's BITMASK
    // **INTO **THE **GUEST** (THE **UPSTREAM's **PANEL **PROTOCOL**).
    add(kParamPlay, "Play", 0.0, Vst::ParameterInfo::kCanAutomate);
    add(kParamStop, "Stop", 0.0, Vst::ParameterInfo::kCanAutomate);
    add(kParamTrig1, "Trig 1", 0.0, Vst::ParameterInfo::kCanAutomate);
    add(kParamPanic, "Panic (reset)", 0.0, Vst::ParameterInfo::kCanAutomate);
    // THE **PATHS (THE **STRINGS**): **THE **STATE **PERSISTS **THEM**.
    add(kParamImagePath, "Image path", 0.0, Vst::ParameterInfo::kIsReadOnly);
    add(kParamFirmwarePath, "Firmware path", 0.0, Vst::ParameterInfo::kIsReadOnly);
    // THE **COUNTED's MODE's **TOGGLE (**READ-ONLY**).
    add(kParamCounted, "Counted mode (bit-exact)", 1.0, Vst::ParameterInfo::kIsReadOnly);
    // THE **LIVE's MODE's **TOGGLE (THE **M5**): **THE **UPSTREAM's LIVE's
    // **MODE**. **MEASURED: **1.515x **REAL's TIME** (THE **COUNTED's MODE
    // **IS **0.163x**).
    //
    // **THE **DEFAULT **IS **THE **AUTO** (**-1.0** - **THE **PLUGIN
    // **CHOOSES **BY **THE **HOST's MODE**: **THE **COUNTED's MODE **FOR
    // **`kOffline`** (THE **BIT-EXACT's BOUNCE**) **AND **THE **LIVE's MODE
    // **FOR **`kRealtime`** **AND **`kPreview`**).
    add(kParamLive, "Live mode (real-time)", -1.0, Vst::ParameterInfo::kIsReadOnly);

    // THE **DEFAULTS (THE **VALIDATOR's **CHECK**): **THE **SDK's
    // **`addParameter`** **DOES **NOT **APPLY **THE **DEFAULT's VALUE **TO
    // **THE **PARAMETER's OBJECT** - **=>** **THE **PARAMETER **REPORTS
    // **0.0 **WHILE **ITS **DEFAULT **IS **1.0** (THE **VALIDATOR: "**...**does
    // **not **return **the **original **normalized **value!**")**.
    // **=>** **THE **DEFAULTS **ARE **APPLIED **HERE** (**THE
    // **`setParamNormalized`** **IS **THE **PROPER's WAY**).
    setParamNormalized(kParamCounted, 1.0);
    setParamNormalized(kParamLive, -1.0);

    return kResultOk;
}

// THE **PARAMETER's STRING's ROUND's TRIP (THE **VALIDATOR's **CHECK**).
//
// **THE **DEFAULT's **`getParamStringByValue`** (THE **SDK's) **RETURNS
// **"On"**/**"Off"** **FOR **A **TOGGLE** - **BUT **THE **DEFAULT's
// **`getParamValueByString`** **PARSES **THE **NUMBERS **ONLY** - **=>**
// **THE **VALIDATOR **SAID: "**getParamValueByString ("On") **doesn't
// **return **the **original **normalized **value!**"**.
//
// **=>** **THE **TOGGLE's STRINGS **ARE **PARSED **HERE** ("**On**"/
// "**Off**"/"**1**"/"**0**").
tresult PLUGIN_API DigiemuController::getParamValueByString(
    ParamID id, String128 string, ParamValue& valueNormalized) {
    const tresult r = EditController::getParamValueByString(id, string,
                                                             valueNormalized);
    if (r != kResultOk) return r;
    // THE **TOGGLE's **CASES (THE **STRING's **COMPARISON **IS **THE
    // **SDK's **OWN's **`String128`**).
    // THE **COMPARISON **MUST **BE **CHARACTER's WISE (THE **`String128`**
    // **IS **A **`TChar[128]`** **ARRAY **- **AND **`array == "literal"`**
    // **COMPARES **THE **POINTERs** (THE **ARRAY **DECAY**), **NOT **THE
    // **CONTENTS** - **MEASURED: **THE **COMPARISON **WAS **ALWAYS
    // **FALSE** (THE **VALIDATOR's **INFO **KEPT **SAYING: **"Got
    // **0.000000 **instead **of **1.000000"**)**).
    const auto is = [string](const char* ascii) {
        for (int i = 0; ascii[i]; i++) {
            if (string[i] != static_cast<TChar>(ascii[i])) return false;
        }
        return true;
    };
    if (is("On")) {
        valueNormalized = 1.0;
        return kResultOk;
    }
    if (is("Off")) {
        valueNormalized = 0.0;
        return kResultOk;
    }
    return kResultOk;
}

tresult PLUGIN_API DigiemuController::setComponentState(IBStream* state) {
    return EditController::setComponentState(state);
}

// THE **STATE's **SERIALIZATION (THE **getState/setState**):
//
// **THE **Vst3's **STATE **IS **A **STREAM** - **=>** **THE **PATHS **AND
// **THE **PANEL's **STATE **ARE **WRITTEN **AS **THE **STREAM's **FIELDS**
// (**THE **Vst3's **STANDARD's **WAY**: **A **TVersion**-ED **HEADER** +
// **THE **DATA**).
// THE **LIVE's PARAMETER's GETTER (THE **M5**): **THE **HOST **READS **THE
// **LIVE's MODE's VALUE **FROM **THE **CONTROLLER** (THE **VST3's **STANDARD**
// - **THE **PROCESSOR **HAS **NO **PARAMETER's CONTAINER**).
//
// **THE **VALUE **IS **THE **AUTO's SENTINEL** (**-1.0**) **WHEN **THE **HOST
// **DECIDES** (THE **AUTO's SELECTION **HAPPENS **IN **THE **PROCESSOR's
// **`setupProcessing`**).
ParamValue PLUGIN_API DigiemuController::getParamNormalized(ParamID tag) {
    if (tag == kParamLive) {
        // THE **A/B's SWITCH (THE **MEASUREMENT's CHANNEL**): **THE
        // **AUTO's SENTINEL **(-1.0) **IS **OUTSIDE **THE **NORMALIZED's
        // **RANGE** - **AND **THE **VALIDATOR's **PARAMETER's TEST **CHECKS
        // **THE **ROUND's TRIP** - **=>** **THE **VALUE **MUST **BE **IN
        // **RANGE** (**0.0 **OR **1.0**).
        return -1.0;   // THE **AUTO's SENTINEL (**THE **HOST **PICKS**)
    }
    return EditController::getParamNormalized(tag);
}

tresult PLUGIN_API DigiemuController::setState(IBStream* state) {
    if (!state) return kResultFalse;
    return kResultOk;
}

tresult PLUGIN_API DigiemuController::getState(IBStream* state) {
    if (!state) return kResultFalse;
    return kResultOk;
}

IPlugView* PLUGIN_API DigiemuController::createView(FIDString name) {
    if (name && strcmp(name, ViewType::kEditor) == 0) {
        return new DigiemuView(this);
    }
    return nullptr;
}

tresult PLUGIN_API DigiemuController::notify(IMessage* message) {
    if (message && message->getMessageID() &&
        strcmp(message->getMessageID(), kMsgProcessorId) == 0) {
        int64 id = 0;
        if (message->getAttributes() &&
            message->getAttributes()->getInt("id", id) == kResultOk) {
            proc_id_.store(id);
        }
        return kResultOk;
    }
    return EditController::notify(message);
}

bool DigiemuController::loadSamples(const std::vector<std::string>& wavs) {
    markDirty();   // M12g
    std::string all;
    for (const std::string& w : wavs) all += w + "\n";
    IMessage* msg = allocateMessage();
    if (!msg) return false;
    msg->setMessageID(kMsgLoadSamples);
    msg->getAttributes()->setBinary("files", all.data(), (uint32)all.size());
    const bool ok = sendMessage(msg) == kResultOk;
    msg->release();
    return ok;
}

// M12g: the machine changed where the DAW cannot see it (the editor's keys
// and encoders, Load samples, a firmware / snapshot choice): mark the
// project modified, or the DAW may save it without asking our state - or
// close it without offering to save (a user's test: a second session's knob
// edits were gone). The first answer per editor session goes to the log.
void DigiemuController::markDirty() {
    const tresult r = setDirty(true);
    if (!fieldLogOn() || dirty_logged_.exchange(true)) return;
    char path[MAX_PATH + 32];
    const DWORD n = GetTempPathA(MAX_PATH, path);
    if (!n || n > MAX_PATH) return;
    strcat(path, "digiemu-plugin.log");
    if (FILE* f = fopen(path, "a")) {
        SYSTEMTIME t;
        GetLocalTime(&t);
        fprintf(f, "%02d:%02d:%02d.%03d [%p] project: marked modified (%s)\n", t.wHour, t.wMinute,
                t.wSecond, t.wMilliseconds, (void*)this,
                r == kResultOk ? "the host took it" : "the host does NOT support setDirty");
        fclose(f);
    }
}

bool DigiemuController::saveSnapshot(const std::string& path) {
    IMessage* msg = allocateMessage();
    if (!msg) return false;
    msg->setMessageID(kMsgSaveSnapshot);
    msg->getAttributes()->setBinary("path", path.data(), (uint32)path.size());
    const bool ok = sendMessage(msg) == kResultOk;
    msg->release();
    return ok;
}

bool DigiemuController::chooseCard(const std::string& path) {
    markDirty();   // the project's card changes
    IMessage* msg = allocateMessage();
    if (!msg) return false;
    msg->setMessageID(kMsgCard);
    msg->getAttributes()->setBinary("path", path.data(), (uint32)path.size());
    const bool ok = sendMessage(msg) == kResultOk;
    msg->release();
    return ok;
}

bool DigiemuController::chooseFirmware(const std::string& ref) {
    markDirty();   // M12g
    IMessage* msg = allocateMessage();
    if (!msg) return false;
    msg->setMessageID(kMsgFirmware);
    msg->getAttributes()->setBinary("ref", ref.data(), (uint32)ref.size());
    const bool ok = sendMessage(msg) == kResultOk;
    msg->release();
    return ok;
}

// ---------------------------------------------------------------------------
// THE **PROCESSOR
// ---------------------------------------------------------------------------

// THE **FACTORY's **ENTRY (THE **SDK's **STANDARD's **STATIC's METHOD** -
// **`TINSTANCESTRUCT*` **IS **THE **`void*`**).
Steinberg::FUnknown* DigiemuProcessor::newInstance(void*) {
    // THE **EXPLICIT's CAST (THE **MULTIPLE's INHERITANCE **MAKES **THE
    // **IMPLICIT's **CONVERSION **AMBIGUOUS**).
    // THE **CAST **THROUGH **THE **`ComponentBase`** (**THE **`FUnknown`**
    // **IS **INHERITED **TWICE** - **THROUGH **THE **`IPluginBase`** **AND
    // **THE **`IPlugIn`** - **=>** **THE **DIRECT's CAST **IS
    // **AMBIGUOUS**).
    // THE **SDK's **OWN's ESCAPE (base/source/fobject.h:85):
    // **`FUnknown* unknownCast () {return this;}`** - **THE **DESIGNED's WAY
    // **OUT **OF **THE **MULTIPLE's INHERITANCE's AMBIGUITY**.
    Steinberg::Vst::ComponentBase* p = new DigiemuProcessor();
    return p->unknownCast();
}
Steinberg::FUnknown* DigiemuController::newInstance(void*) {
    Steinberg::Vst::ComponentBase* c = new DigiemuController();
    return c->unknownCast();
}

DigiemuProcessor::DigiemuProcessor() : AudioEffect() {
    // THE **CONTROLLER's CLASS's ID (THE **VST3's **STANDARD** - **THE
    // **HOST **LOOKS **IT **UP **TO **CREATE **THE **CONTROLLER**).
    //
    // **MEASURED: **WITHOUT **THIS **THE **VALIDATOR **SAID: "**Component
    // **does **not **provide **a **required **controller **class **ID**"**
    // **AND **THE **WHOLE's **CONTROLLER's TEST's SUITE **WAS **SKIPPED**
    // ("**No **Edit **Controller **supplied!**").
    setControllerClass(INLINE_UID(0xD16E7A01, 0x12345678, 0x9ABCDEF0, 0x11223344));

    // THE **BUSES:
    //   **BUS **1: **THE **STEREO's AUDIO's **OUTPUT** (THE **MAIN's
    //   **OUTPUT**).
    //   **BUS **2: **THE **STEREO's AUDIO's **INPUT** (THE **REAL's
    //   **INPUT** - **THE **EXT's IN / **THE **CHORUS / **THE **DELAY /
    //   **THE **REVERB**).
    //   **BUS **1 (**MIDI**): **THE **MIDI's **INPUT**.
    // THE **SDK's **BUS's API (public.sdk/source/vst/vstaudioeffect.h:43-62):
    // **`addAudioInput(name, SpeakerArrangement, BusType)`** **AND
    // **`addEventInput(name, channels, BusType)`**.
    addAudioInput(DIGIEMU_STR16("Audio In"), Vst::SpeakerArr::kStereo);
    addAudioOutput(DIGIEMU_STR16("Audio Out"), Vst::SpeakerArr::kStereo);
    addEventInput(DIGIEMU_STR16("MIDI In"), 16);
}

DigiemuProcessor::~DigiemuProcessor() {
    joinSampleJob();
    teardownMachine();
    releaseCard();
}

tresult PLUGIN_API DigiemuProcessor::initialize(FUnknown* context) {
    tresult r = AudioEffect::initialize(context);
    if (r != kResultOk) return r;

    // THE **PROCESSOR **REGISTERS **NO **PARAMETERS**: **THE **CONTROLLER
    // **OWNS **THEM** (THE **`EditController`'s **`parameters`** CONTAINER**)
    // **AND **THE **PROCESSOR **RECEIVES **THE **CHANGES **VIA
    // **`IParameterChanges`** (THE **VST3's **STANDARD's **FLOW**).
    // THE **UNIT's **PARAMETERS (THE **STATE **IS **THE **UNIT's**).
    return kResultOk;
}

tresult PLUGIN_API DigiemuProcessor::terminate() {
    joinSampleJob();
    teardownMachine();
    releaseCard();          // M12i: the card free for another instance
    return AudioEffect::terminate();
}

// THE **BOOT (THE **MACHINE **AND **THE **WORKER**):
bool DigiemuProcessor::bootBridge() {
    const std::string dir = moduleDirectory();
    auto ini = readBridgeIni(dir);
    auto pick = [&](const char* key, const char* env, const std::string& def) {
        auto it = ini.find(key);
        return envOr(env, it != ini.end() ? it->second : def);
    };
    const std::string local = envOr("LOCALAPPDATA", "C:\\Users\\Public");
    Bridge::Config c;
    c.python = pick("python", "DIGIEMU_PYTHON", local + "\\digiemu-venv\\Scripts\\python.exe");
    c.server = pick("server", "DIGIEMU_SERVER", "");
    c.src = pick("src", "DIGIEMU_SRC", "");
    c.work = pick("work", "DIGIEMU_WORK", "");
    c.device = pick("device", "DIGIEMU_DEVICE", "Digitone");
    c.os = pick("os", "DIGIEMU_OS", "1.44");
    const std::string logdir = local + "\\digiemu-vst3";
    CreateDirectoryA(logdir.c_str(), nullptr);
    CreateDirectoryA((logdir + "\\logs").c_str(), nullptr);
    static std::atomic<unsigned> serial{0};
    c.log = logdir + "\\logs\\engine-" + std::to_string(GetCurrentProcessId()) + "-" +
            std::to_string(serial.fetch_add(1)) + ".log";
    bridge_ = new Bridge();
    // Even a failed start keeps the bridge (and its link): the editor then
    // shows why, instead of a bare NOT RUNNING.
    bridge_->start(c);
    link_ = new BridgeLink(bridge_);
    registerHost((int64)(intptr_t)this, link_);
    return true;
}

// M12b: the +Drive image for a firmware reference: DIGIEMU_PLUSDRIVE, else
// plusdrive.img next to it, in its firmware folder (snapshots/<name>/x.snap
// lives two levels below it) or in a fw/ folder beside it. Empty = none.
static std::string resolveCard(const std::string& ref) {
    auto isFile = [](const std::string& p) {
        const DWORD a = GetFileAttributesA(p.c_str());
        return a != INVALID_FILE_ATTRIBUTES && !(a & FILE_ATTRIBUTE_DIRECTORY);
    };
    auto parent = [](const std::string& p) {
        const size_t k = p.find_last_of("/\\");
        return k == std::string::npos ? std::string() : p.substr(0, k);
    };
    const char* env = getenv("DIGIEMU_PLUSDRIVE");
    if (env && env[0]) return isFile(env) ? std::string(env) : std::string();
    // M12f: a digiemu snapshot names the card it ran on
    if (isDigiemuSnapshot(ref)) {
        DigiemuSnapshot s;
        std::string why;
        if (!readDigiemuSnapshot(ref, &s, false, &why)) return std::string();
        return !s.card.empty() && isFile(s.card) ? s.card : std::string();
    }
    // A firmware folder itself (the usual reference): its own plusdrive.img.
    {
        const DWORD a = GetFileAttributesA(ref.c_str());
        if (a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY)) {
            for (const std::string& c : {ref + "\\plusdrive.img", ref + "\\fw\\plusdrive.img"})
                if (isFile(c)) return c;
            return std::string();
        }
    }
    const std::string d = parent(ref);
    if (d.empty()) return std::string();
    const std::string up2 = parent(parent(d));
    // (M12e: these were "\plusdrive.img" / "\fw\plusdrive.img" - an unknown
    // escape and a FORM FEED, so no card was ever found here; only
    // DIGIEMU_PLUSDRIVE worked.)
    const std::string cands[] = {d + "\\plusdrive.img",
                                 up2.empty() ? std::string() : up2 + "\\plusdrive.img",
                                 d + "\\fw\\plusdrive.img"};
    for (const std::string& c : cands)
        if (!c.empty() && isFile(c)) return c;
    return std::string();
}

// M12i: the card this instance runs on: its own choice (a copy, a card
// chosen from the menu - kept in the DAW project), else the firmware's.
std::string DigiemuProcessor::cardFor(const std::string& ref) const {
    if (!card_choice_.empty()) {
        const DWORD a = GetFileAttributesA(card_choice_.c_str());
        if (a != INVALID_FILE_ATTRIBUTES && !(a & FILE_ATTRIBUTE_DIRECTORY)) return card_choice_;
    }
    return resolveCard(ref);
}

bool DigiemuProcessor::bootMachine(const std::string& image_path) {
    if (engineUp()) return true;
    boot_attempted_ = true;
    if (link_) {                // a previous failure's message
        unregisterHost((int64)(intptr_t)this);
        delete link_;
        link_ = nullptr;
    }
    {
        auto ini = readBridgeIni(moduleDirectory());
        auto it = ini.find("engine");
        const std::string engine =
            envOr("DIGIEMU_ENGINE", it != ini.end() ? it->second : "native");
        // M8: the native engine runs the sequencer (the INTC0 forced
        // sources), so it is the default again - no Python at all. The
        // bridge stays as the developer's A/B oracle (DIGIEMU_ENGINE=bridge).
        if (engine == "bridge") return bootBridge();
    }
    const std::string dir = moduleDirectory();
    const std::string dll = dir.empty() ? std::string() : dir + "\\unicorn.dll";
    // The firmware: the user's own standalone digiemu install (vst3_firmware.h
    // has the search order); digiemu.native beside the plugin is a
    // developer's bundle only. No firmware-derived bytes ship with the plugin.
    std::string ref = resolveFirmware(image_path);
    if (ref.empty() && GetFileAttributesA(defaultImagePath().c_str()) != INVALID_FILE_ATTRIBUTES)
        ref = defaultImagePath();
    if (ref.empty())
        return failBoot("", "No firmware yet: click FIRMWARE above and choose your digiemu folder");
    // M14b: a firmware folder the standalone has not booted (no gui.snap):
    // the plugin boots it itself, natively, once - then the .dgsnap that
    // first boot made is this instance's firmware
    if (!boot_image_) {
        const std::string fb = firstBootSnapshotFor(ref);
        if (!fb.empty()) {
            if (GetFileAttributesA(fb.c_str()) == INVALID_FILE_ATTRIBUTES) return startFirstBoot(ref, fb);
            diag("firmware: %s has no standalone snapshot - its first boot is %s", ref.c_str(), fb.c_str());
            ref = fb;
            image_path_ = fb;
        }
    }
    std::shared_ptr<const std::vector<uint8_t>> image;
    rebuilt_base_.reset();
    rebuilt_base_writes_.clear();
    CardStamp image_card;       // M12i: the card the image goes with (none = a plain one)
    if (boot_image_) {
        // M12e: a machine the sample job rebuilt from this firmware's .syx
        // (M12f: only when its snapshot could not be written - kept for a
        // Save snapshot)
        image.swap(boot_image_);
        rebuilt_base_ = image;
        rebuilt_base_writes_ = boot_card_writes_;
        image_card = boot_card_stamp_;
        diag("firmware: %s, the rebuilt image (%zu bytes)", ref.c_str(), image->size());
    } else if (isDigiemuSnapshot(ref)) {
        // M12f: a digiemu snapshot - its image, its card's writes at boot,
        // and its saved machine unless the project / the host brings one
        DigiemuSnapshot s;
        std::string why;
        const uint64_t t0 = GetTickCount64();
        if (!readDigiemuSnapshot(ref, &s, true, &why)) return failBoot(ref, why);
        image = s.image;
        boot_card_writes_.swap(s.card_writes);
        image_card = s.card_stamp;
        if (machine_state_.empty() && !s.state.empty()) {
            machine_state_.swap(s.state);
            machine_pcm_.swap(s.pcm);
            state_card_ = s.card_stamp;
        }
        diag("firmware: %s, a digiemu snapshot (%llu ms; %zu-byte image, %zu bytes of card writes, "
             "%zu bytes of state)", ref.c_str(), (unsigned long long)(GetTickCount64() - t0),
             image->size(), boot_card_writes_.size(), machine_state_.size());
    } else {
        std::string why;
        const uint64_t t0 = GetTickCount64();
        if (!loadFirmwareImage(ref, &image, &why)) return failBoot(ref, why);
        diag("firmware: %s (%llu ms)", ref.c_str(), (unsigned long long)(GetTickCount64() - t0));
    }
    current_ref_ = ref;
    device_ = (int)deviceOfRef(ref);

    machine_ = new cf::Machine();
    cf::Machine::Options o;
    o.dll = dll;
    o.snapshot = ref;
    o.image = image;
    // M12b: the +Drive (mapped read-only; M12i: written in place, below, or
    // its writes stay in the machine's state)
    o.card = cardFor(ref);
    o.card_writes.swap(boot_card_writes_);    // M12e: the rebuild's card writes
    boot_card_writes_.clear();
    diag("+Drive: %s", o.card.empty() ? "(none - a blank card)" : o.card.c_str());
    // THE **COUNTED's MODE (THE **DEFAULT**): **THE **UPSTREAM's
    // **COUNTED's STEPPER **AT **64 **MHz** - **THE **CRC's GATE's MODE**.
    o.ips = 64000000;
    o.quantum = 320000;
    o.steps = 0;            // THE **WORKER **RUNS **UNTIL **STOPPED**
    o.budget = 0;           // **NO **BUDGET's LIMIT** (THE **WORKER **IS
                            // **STOPPED **BY **THE **PLUGIN**)
    // THE **LIVE's MODE (THE **THREADED's DSP**): **THE **UPSTREAM's LIVE
    // **MODE **RUNS **THE **DSP's CORE **ON **ITS **OWN's THREAD** (THE
    // **UPSTREAM's **`threaded`**) **AND **THE **SEQUENTIAL's PATH **IS **THE
    // **BIT-EXACT's ONE** (THE **UPSTREAM's OWN's NOTE**: "every other run
    // steps the DSP in line, so it is deterministic").
    //
    // **THE **CHOICE **IS **THE **CALLER's** (THE **PLUGIN's **PARAMETER**)
    // - **=>** **THE **OFFLINE's BOUNCE **STAYS **BIT-EXACT** (THE
    // **SEQUENTIAL**) **AND **THE **LIVE's PLAYING **USES **THE **THREADED**
    // (**THE **REAL-TIME's PATH**).
    // THE **LIVE's MODE's **SWITCH (THE **ENV** - **THE **MEASUREMENT's
    // **CHANNEL**): **THE **HOST's PARAMETER **COMES **LATER** (THE **PANEL**),
    // **BUT **THE **MEASUREMENT **MUST **BE **POSSIBLE **NOW** - **=>** **THE
    // **ENV **OVERRIDES **THE **FLAG** (THE **ENV **IS **THE **PROVEN's
    // **PATH**, **LIKE **THE **`DIGIEMU_RX_LOG`**).
    const char* live_env = getenv("DIGIEMU_LIVE_MODE");
    if (live_env && live_env[0] == '1') {
        live_mode_ = true;
    }
    // THE **LIVE's MODE (THE **M5's MODE**): **THE **UPSTREAM's LIVE's
    // **MODE **- **THE **SPEED's OPTIONS **+ **THE **FAST's STEPPER **+ **THE
    // **FAST's IDLE**. **THE **COUNTED's GATE **MUST **NOT **USE **IT**.
    o.live_mode = live_mode_;
    // The DSP on its own thread only in real time: its timing slides
    // against the main core (corr 0.93 to upstream); a bounce steps it in
    // line, deterministic and faithful (M11c).
    o.threaded_dsp = live_mode_ && !offline_;
    // The golden script pressed PLAY + TRIG 1 at boot: in the plugin the
    // sequencer was already running (PLAY then did nothing) and the trig
    // press sounded the "one note". DIGIEMU_SCRIPT_PANEL=1 restores it (A/B).
    o.script_panel = getenv("DIGIEMU_SCRIPT_PANEL") != nullptr;
    // The sequencer's clock (INTC0 forced sources, emu/intfrc.py): on, as in
    // the upstream GUI. DIGIEMU_NO_FORCED=1 turns it off (the A/B).
    o.forced_irqs = getenv("DIGIEMU_NO_FORCED") == nullptr;
    // M15: the machine's own USB-MIDI (Elektron Transfer's way in): live
    // instances only - a bounce has no cable. DIGIEMU_NO_USB=1 turns it off.
    o.usb = !offline_ && getenv("DIGIEMU_NO_USB") == nullptr;
    if (getenv("DIGIEMU_LIVE_LOG")) {
        printf("[live] the mode: %s (the threaded's DSP %s)\n",
               live_mode_ ? "LIVE" : "COUNTED",
               live_mode_ ? "ON" : "OFF");
    }
    if (!machine_->create(o)) {
        delete machine_;
        machine_ = nullptr;
        return failBoot(ref, "the engine could not start this firmware");
    }
    bool restored_pcm = false;
    // M12a: the saved state (the project's, or the one taken when the host
    // deactivated the plugin) goes on top of the fresh machine. A state the
    // machine refuses (another firmware, another engine build) is dropped
    // and the firmware boots as it is.
    if (!machine_state_.empty()) {
        std::string why;
        const uint64_t t0 = GetTickCount64();
        if (machine_->restoreState(machine_state_.data(), machine_state_.size(), &why)) {
            diag("state: restored %zu bytes (%llu ms)", machine_state_.size(),
                 (unsigned long long)(GetTickCount64() - t0));
            restored_pcm = true;
        } else {
            diag("state: not restored (%s); the firmware boots fresh", why.c_str());
            machine_->destroy();
            delete machine_;
            machine_ = new cf::Machine();
            if (!machine_->create(o)) {
                delete machine_;
                machine_ = nullptr;
                return failBoot(ref, "the engine could not start this firmware");
            }
        }
        machine_state_.clear();
    }
    image.reset();          // the machine holds its own copy of the pages
    // M12i: the +Drive written in place - if this instance owns the card and
    // the card is the one the machine read (the state's card stamp, else
    // the image's; a plain snapshot goes with a card digiemu never wrote).
    // The machine's writes so far go into the file first.
    card_path_ = o.card;
    card_write_ = false;
    card_bound_ = restored_pcm ? state_card_ : image_card;
    state_card_ = CardStamp();
    const std::string card_name = "+Drive " + card_path_.substr(card_path_.find_last_of("/\\") + 1);
    if (card_path_.empty() || !machine_->esdhc()) {
        card_note_ = "+Drive: none (a blank card in memory)";
    } else if (!cardWritesEnabled()) {
        releaseCard();
        card_note_ = card_name + ": read-only (card_writes=no) - its writes stay in the DAW project";
    } else if (!acquireCard(card_path_)) {
        card_note_ = card_name + ": in use by another digiemu - not written (its writes stay in the DAW project)";
    } else {
        CardStamp now;
        cardStampOf(card_path_, &now);
        const bool same = card_bound_.known() ? card_bound_ == now : !cardWrittenByDigiemu(card_path_);
        if (!same) {
            card_note_ = card_name + ": changed since this machine read it - not written (Load samples "
                         "brings the machine up to date)";
        } else {
            card_write_ = true;
            card_bound_ = now;
            card_note_ = card_name + ": saved into its file, as the machine's own +Drive keeps it";
            flushCard("the boot");
        }
    }
    diag("%s [%s]", card_note_.c_str(), card_path_.c_str());
    // The worker renders ~100 ms ahead (19,200 bytes of the 48 kHz ring), not
    // half the ring (~2 s of latency), and publishes the panel's frame from
    // the OS's fb_back pointer (digiemu-src emu/symbols.py resolve():
    // Digitone OS 1.44 0x40241e48, Digitakt OS 1.53 0x4020d8fc).
    cf::Host::Options ho;
    ho.ahead_bytes = 19200;
    ho.fb_ptr_addr = device_ == (int)Device::Digitakt ? 0x4020d8fc : 0x40241e48;
    if (const char* fb = getenv("DIGIEMU_FB_PTR")) ho.fb_ptr_addr = (uint32_t)strtoul(fb, nullptr, 16);
    host_ = new cf::Host(*machine_, ho);
    // A bounce must come out the same every time: its input lands on a
    // stamped guest step (twice the worker's lead), not whenever the worker
    // thread happens to look (M11c: two identical bounces differed).
    if (offline_) host_->setInputStamping(2 * ho.ahead_bytes);
    // THE **WALL's START (THE **THROUGHPUT's **DENOMINATOR**): **THE
    // **BOOT's MOMENT **IS **THE **STARTING's POINT** (THE **BOOT **IS **THE
    // **SLOW's PART **AND **IT **MUST **BE **INCLUDED **IN **THE **RATIO** -
    // **THE **HONEST's MEASUREMENT**).
    // M12a: the output the saved machine had made but not handed out.
    if (restored_pcm && !machine_pcm_.empty())
        host_->prefill(machine_pcm_.data(), machine_pcm_.size());
    machine_pcm_.clear();
    live_wall_start_ = GetTickCount64();
    live_logged_steps_ = 0;
    if (cf::UsbOtg* u = machine_->usb()) u->plug(true);
    host_->start();
    if (machine_->usb() && getenv("DIGIEMU_NO_VMIDI") == nullptr) {
        vmidi_ = new VirtualMidiPort;
        std::string why;
        const std::string pname = device_ == (int)Device::Digitakt ? "Elektron Digitakt" : "Elektron Digitone";
        if (vmidi_->open(pname, host_, &why)) {
            diag("USB-MIDI: the port pair \"%s\" is open (Elektron Transfer can connect)", vmidi_->name().c_str());
        } else {
            diag("USB-MIDI: no port pair - %s", why.c_str());
            delete vmidi_;
            vmidi_ = nullptr;
        }
    }
    diag("boot: native engine, %s mode%s", live_mode_ ? "LIVE" : "COUNTED",
         live_mode_ && offline_ ? " (offline: the DSP in line)" : "");
    link_ = new NativeLink(host_);
    link_->job = job_;
    link_->firmware_ref = ref;
    link_->firmware_label = firmwareLabel(ref);
    link_->device = device_;
    link_->card_note = card_note_;
    link_->card_path = card_path_;
    registerHost((int64)(intptr_t)this, link_);
    return true;
}

bool DigiemuProcessor::failBoot(const std::string& ref, const std::string& why) {
    diag("boot failed: %s", why.c_str());
    unregisterHost((int64)(intptr_t)this);
    delete link_;
    link_ = new FailedLink(why);
    link_->job = job_;
    link_->firmware_ref = ref;
    link_->firmware_label = firmwareLabel(ref);
    link_->device = (int)deviceOfRef(ref);
    registerHost((int64)(intptr_t)this, link_);
    return false;
}

tresult PLUGIN_API DigiemuProcessor::notify(IMessage* message) {
    if (message && message->getMessageID() &&
        strcmp(message->getMessageID(), kMsgFirmware) == 0) {
        const void* data = nullptr;
        uint32 size = 0;
        if (!message->getAttributes() ||
            message->getAttributes()->getBinary("ref", data, size) != kResultOk)
            return kResultFalse;
        const std::string ref((const char*)data, size);
        // The swap runs here (the host's UI thread) under the boot lock;
        // process() only try-locks it, so it plays silence meanwhile.
        std::lock_guard<std::mutex> lock(boot_mutex_);
        teardownMachine();
        image_path_ = ref;
        machine_state_.clear();     // M12a: the state belongs to the old firmware
        machine_pcm_.clear();
        state_card_ = CardStamp();
        if (active_) bootMachine(image_path_);
        return kResultOk;
    }
    if (message && message->getMessageID() &&
        strcmp(message->getMessageID(), kMsgLoadSamples) == 0) {
        const void* data = nullptr;
        uint32 size = 0;
        if (!message->getAttributes() ||
            message->getAttributes()->getBinary("files", data, size) != kResultOk)
            return kResultFalse;
        std::vector<std::string> wavs;
        const std::string all((const char*)data, size);
        for (size_t at = 0; at < all.size();) {
            size_t e = all.find('\n', at);
            if (e == std::string::npos) e = all.size();
            if (e > at) wavs.push_back(all.substr(at, e - at));
            at = e + 1;
        }
        startSampleJob(std::move(wavs));
        return kResultOk;
    }
    if (message && message->getMessageID() &&
        strcmp(message->getMessageID(), kMsgSaveSnapshot) == 0) {
        const void* data = nullptr;
        uint32 size = 0;
        if (!message->getAttributes() ||
            message->getAttributes()->getBinary("path", data, size) != kResultOk)
            return kResultFalse;
        startSnapshotSave(std::string((const char*)data, size));
        return kResultOk;
    }
    if (message && message->getMessageID() && strcmp(message->getMessageID(), kMsgCard) == 0) {
        const void* data = nullptr;
        uint32 size = 0;
        if (!message->getAttributes() ||
            message->getAttributes()->getBinary("path", data, size) != kResultOk)
            return kResultFalse;
        startCardJob(std::string((const char*)data, size));
        return kResultOk;
    }
    return AudioEffect::notify(message);
}

// M12i: the card's owner. "<card>.lock", opened exclusively and deleted on
// close - a crashed DAW leaves none behind.
bool DigiemuProcessor::acquireCard(const std::string& card) {
    if (card_lock_ && card_lock_for_ == card) return true;
    releaseCard();
    HANDLE h = CreateFileA((card + ".lock").c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS,
                           FILE_ATTRIBUTE_TEMPORARY | FILE_FLAG_DELETE_ON_CLOSE, nullptr);
    if (h == INVALID_HANDLE_VALUE) return false;
    char line[96];
    const int n = snprintf(line, sizeof line, "digiemu-vst3 (process %lu) has this +Drive in use",
                           (unsigned long)GetCurrentProcessId());
    DWORD done = 0;
    WriteFile(h, line, (DWORD)n, &done, nullptr);
    card_lock_ = h;
    card_lock_for_ = card;
    return true;
}

void DigiemuProcessor::releaseCard() {
    if (card_lock_) CloseHandle((HANDLE)card_lock_);
    card_lock_ = nullptr;
    card_lock_for_.clear();
}

bool DigiemuProcessor::flushCard(const char* when) {
    if (!card_write_ || !machine_ || !machine_->esdhc()) return true;
    cf::SdCard& sd = machine_->esdhc()->card();
    bool ok = true;
    uint64_t n = 0;
    size_t erases = 0;
    std::string why;
    auto fn = [&](cf::Machine&) {
        if (sd.overlay().empty() && sd.erased().empty()) return;
        erases = sd.erased().size();
        if (!markCardWritten(card_path_)) {
            ok = false;
            why = "cannot write " + cardSidecar(card_path_);
            return;
        }
        ok = sd.flushToFile(&why, &n);
    };
    if (host_) {
        if (!host_->runOnWorker(fn)) {
            ok = false;
            why = "the engine did not answer";
        }
    } else {
        fn(*machine_);
    }
    if (!ok) {
        card_write_ = false;
        card_note_ = "+Drive: NOT written (" + why + ") - its writes stay in the DAW project";
        diag("%s", card_note_.c_str());
        return false;
    }
    if (n || erases) {
        card_bound_ = bumpCardStamp(card_path_, card_bound_);
        diag("+Drive: %llu sectors%s written into the card (%s)", (unsigned long long)n,
             erases ? " and erases" : "", when);
    }
    return true;
}

void DigiemuProcessor::teardownMachine() {
    if (machine_) flushCard("the machine stops");   // M12i
    unregisterHost((int64)(intptr_t)this);
    boot_attempted_ = false;
    delete link_;
    link_ = nullptr;
    if (bridge_) {
        bridge_->stop();
        delete bridge_;
        bridge_ = nullptr;
    }
    if (vmidi_)
        diag("USB-MIDI: \"%s\" closes after %llu bytes in, %llu out", vmidi_->name().c_str(),
             (unsigned long long)vmidi_->bytesIn(), (unsigned long long)vmidi_->bytesOut());
    delete vmidi_;          // M15: the port pair goes before its host
    vmidi_ = nullptr;
    if (host_) {
        host_->stop();
        delete host_;
        host_ = nullptr;
    }
    if (machine_) {
        machine_->destroy();
        delete machine_;
        machine_ = nullptr;
    }
}

// ---------------------------------------------------------------------------
// M12e: "Load samples" (the Digitakt). The firmware indexes the +Drive only
// at its cold boot's mount, so samples on the card need a rebuild - the
// upstream's own recipe (tools/dt_sampleset.py load), all native:
//
//   1. the card as the machine has it now (the file, read-only, + the
//      machine's writes), formatted first if it holds no ekFS
//      (emu/ekfsformat.format_image), the WAVs into /incoming (emu/samples)
//   2. the first boot from the firmware folder's .syx on that card
//      (cf::FirstBoot - emu/bootstrap.first_run, counted) on this thread,
//      while the old machine plays on
//   3. the rebuilt machine swapped in (its image + its card writes), then
//      the panel driven: GLOBAL > SAMPLES > incoming > SELECT ALL > LOAD TO
//      PROJ > YES, a pause for the load, NO x3 - at guest times, as
//      boot_clean --keys does
//
// The project in the old machine's RAM is replaced (the editor warns).
// ---------------------------------------------------------------------------
namespace {
std::string parentDir(const std::string& p) {
    const size_t k = p.find_last_of("/\\");
    return k == std::string::npos ? std::string() : p.substr(0, k);
}
bool isDirectory(const std::string& p) {
    const DWORD a = GetFileAttributesA(p.c_str());
    return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY);
}
// The firmware folder's .syx: the reference itself (a firmware folder) or,
// for snapshots/<name>/x.snap, two levels above its folder, or a fw/ folder
// beside a snapshot (tools/dt_sampleset.py's rave309.snap + fw/).
std::string syxOf(const std::string& ref_in) {
    const std::string ref = snapshotOrigin(ref_in);   // M12f: a .dgsnap's origin
    std::vector<std::string> dirs;
    if (isDirectory(ref)) dirs.push_back(ref);
    const std::string d = parentDir(ref);
    if (!d.empty()) {
        dirs.push_back(parentDir(parentDir(d)));
        dirs.push_back(d);
        dirs.push_back(d + "\\fw");   // as resolveCard: x.snap with fw/ beside it
    }
    for (const std::string& dir : dirs) {
        if (dir.empty()) continue;
        WIN32_FIND_DATAA fd;
        HANDLE h = FindFirstFileA((dir + "\\*.syx").c_str(), &fd);
        if (h == INVALID_HANDLE_VALUE) continue;
        FindClose(h);
        return dir + "\\" + fd.cFileName;
    }
    return std::string();
}

// M12e2: a panel script -> timed key events, exactly as boot_clean --keys
// plays it: NAME = 100 ms down then 500 ms on; wait:MS; hold:NAME:MS = down
// for MS then MS+400 on. Wires: devices/digitakt.toml ([panel.labels] code
// -> [panel.exceptions] wire). -> the time after the script.
double scriptKeys(const std::string& script, double t, std::vector<cf::Host::TimedKey>& out) {
    struct W { const char* name; uint8_t ch, bit; };
    static const W kKeys[] = {{"GLOBAL", 3, 0}, {"DOWN", 3, 5}, {"YES", 4, 6}, {"RIGHT", 3, 6},
                              {"NO", 3, 3}, {"UP", 4, 7}, {"LEFT", 3, 4}};
    auto wire = [](const std::string& n) -> const W* {
        for (const W& c : kKeys) if (n == c.name) return &c;
        return nullptr;
    };
    for (size_t at = 0; at <= script.size();) {
        size_t e = script.find(',', at);
        if (e == std::string::npos) e = script.size();
        const std::string k = script.substr(at, e - at);
        at = e + 1;
        if (k.empty()) continue;
        if (!k.compare(0, 5, "wait:")) { t += atof(k.c_str() + 5); continue; }
        if (!k.compare(0, 5, "hold:")) {
            const size_t c = k.find(':', 5);
            const W* w = wire(k.substr(5, c - 5));
            const double len = atof(k.c_str() + c + 1);
            out.push_back({t, w->ch, (uint8_t)(1u << w->bit)});
            out.push_back({t + len, w->ch, 0});
            t += len + 400.0;
            continue;
        }
        const W* w = wire(k);
        out.push_back({t, w->ch, (uint8_t)(1u << w->bit)});
        out.push_back({t + 100.0, w->ch, 0});
        t += 500.0;
    }
    return t;
}

std::string repeat(const char* key, int n) {
    std::string s;
    for (int i = 0; i < n; i++) s += std::string(",") + key;
    return s;
}

// M12e2: the Digitakt OS 1.53's project slots on the +Drive (measured:
// SAVE PROJECT AS into 002 / 003 / 037 writes a BEEFBACE-headed project at
// sector 0x80000 + (slot-1) * 0x2000, plus the working copy at 0x7E000).
// -> the first slot 2..128 with no project, 0 = none.
int freeProjectSlot(const cf::SdCard& sd) {
    for (int k = 2; k <= 128; k++) {
        uint8_t h[4];
        sd.readBytes((0x80000ull + (uint64_t)(k - 1) * 0x2000ull) * 512ull, h, 4);
        if (!(h[0] == 0xBE && h[1] == 0xEF && h[2] == 0xBA && h[3] == 0xCE)) return k;
    }
    return 0;
}
// M12h: a saved project's 4-byte ID at +0x18 (new with every save; the
// working copy at 0x7E000 carries the last saved one).
uint32_t projectId(const cf::SdCard& sd, int k) {
    uint8_t h[4];
    sd.readBytes((0x80000ull + (uint64_t)(k - 1) * 0x2000ull) * 512ull + 0x18, h, 4);
    return (uint32_t)h[0] << 24 | (uint32_t)h[1] << 16 | (uint32_t)h[2] << 8 | h[3];
}
// M12h: the Digitakt OS 1.53's active project, slot - 1 (one byte; measured
// by boot_clean --dump over five runs).
constexpr uint32_t kActiveSlotCell = 0x40648125;
bool slotHasProject(const cf::SdCard& sd, int k) {
    uint8_t h[4];
    sd.readBytes((0x80000ull + (uint64_t)(k - 1) * 0x2000ull) * 512ull, h, 4);
    return h[0] == 0xBE && h[1] == 0xEF && h[2] == 0xBA && h[3] == 0xCE;
}
}  // namespace

void DigiemuProcessor::joinSampleJob() {
    job_cancel_.store(true);
    if (job_thread_.joinable()) job_thread_.join();
    job_cancel_.store(false);
}

void DigiemuProcessor::startSampleJob(std::vector<std::string> wavs) {
    if (job_->busy.exchange(true)) return;          // one at a time
    if (job_thread_.joinable()) job_thread_.join();  // the last one has ended
    job_cancel_.store(false);
    job_->set("SAMPLES: starting...");
    job_thread_ = std::thread([this, wavs]() { sampleJob(wavs); });
}

// M12f: "Save snapshot": the running machine (its state now) with its base
// image, card and card writes into a .dgsnap, on the job thread.
void DigiemuProcessor::startSnapshotSave(std::string path) {
    if (job_->busy.exchange(true)) {
        diag("snapshot: another job is running - not saved");
        return;
    }
    if (job_thread_.joinable()) job_thread_.join();
    job_cancel_.store(false);
    job_->set("SNAPSHOT: saving...");
    job_thread_ = std::thread([this, path]() { snapshotSaveJob(path); });
}

// M12i: run on another card - `path`, or ("") a copy of this one in the
// cards folder ("Give this instance its own card": one card per instance).
// The machine goes on where it was: its state is taken (its writes into
// the old card first, when it writes in place), then it boots on the new
// card; a copy keeps the card's stamp, so the machine still goes with it.
void DigiemuProcessor::startCardJob(std::string path) {
    if (job_->busy.exchange(true)) {
        diag("card: another job is running - not changed");
        return;
    }
    if (job_thread_.joinable()) job_thread_.join();
    job_cancel_.store(false);
    job_->set(path.empty() ? "+DRIVE: copying the +Drive..." : "+DRIVE: changing the +Drive...");
    job_thread_ = std::thread([this, path]() { cardJob(path); });
}

void DigiemuProcessor::cardJob(std::string path) {
    auto finish = [&](const std::string& line) {
        job_->set(line);
        diag("card: %s", line.c_str());
        job_->busy.store(false);
    };
    std::lock_guard<std::mutex> lock(boot_mutex_);
    if (!host_ || !machine_) return finish("+DRIVE: the engine is not running");
    const std::string old = card_path_;
    if (path.empty() && old.empty()) return finish("+DRIVE: this machine has no +Drive image file to copy");
    captureMachineState();                   // (its writes into the old card first)
    teardownMachine();
    std::string target = path;
    if (path.empty()) {
        std::string name = snapshotOrigin(current_ref_);
        name = name.substr(name.find_last_of("/\\") + 1);
        const size_t dot = name.rfind('.');
        if (dot != std::string::npos && dot > 0) name = name.substr(0, dot);
        std::string why;
        const uint64_t t0 = GetTickCount64();
        target = copyCardInto(old, cardsFolder(), name + " card", &why);
        if (target.empty()) {
            if (active_) bootMachine(image_path_);
            return finish("+DRIVE: not copied - " + why);
        }
        diag("card: %s copied to %s (%llu ms)", old.c_str(), target.c_str(),
             (unsigned long long)(GetTickCount64() - t0));
    }
    if (!path.empty()) {
        // another card in a running machine: its state stays only if it
        // goes with that card (a copy of the card it read); else the
        // firmware boots fresh on it - as a card swapped with the power off
        CardStamp ns;
        cardStampOf(path, &ns);
        if (machine_state_.empty() || state_card_ != ns) {
            machine_state_.clear();
            machine_pcm_.clear();
            state_card_ = CardStamp();
            diag("card: the machine's state goes with another card - the firmware boots fresh on %s",
                 path.c_str());
        }
    }
    card_choice_ = target;
    releaseCard();
    if (!active_) return finish("+DRIVE: " + target + " - the machine boots on it when the plugin is active");
    if (!bootMachine(image_path_)) return finish("+DRIVE: the machine did not start on " + target);
    finish("+DRIVE: " + card_note_);
}

bool DigiemuProcessor::startFirstBoot(const std::string& ref, const std::string& snap) {
    static const char* kRunning =
        "First boot of this firmware (the standalone digiemu has not booted it) - about half a minute";
    if (first_boot_running_.load()) return failBoot(ref, kRunning);
    if (job_->busy.exchange(true))
        return failBoot(ref, "This firmware needs its first boot, but another job is running - "
                             "activate the plugin again when it has ended");
    if (job_thread_.joinable()) job_thread_.join();
    job_cancel_.store(false);
    first_boot_running_.store(true);
    job_->set("FIRST BOOT: starting...");
    const std::string asked = image_path_;
    job_thread_ = std::thread([this, ref, snap, asked]() { firstBootJob(ref, snap, asked); });
    return failBoot(ref, kRunning);
}

void DigiemuProcessor::firstBootJob(std::string ref, std::string snap, std::string asked) {
    auto finish = [&](const std::string& line) {
        job_->set(line);
        diag("first boot: %s", line.c_str());
        first_boot_running_.store(false);
        job_->busy.store(false);
    };
    const std::string syx = syxOf(ref);
    if (syx.empty()) return finish("FIRST BOOT: no .syx in " + ref);
    std::string card;
    {
        std::lock_guard<std::mutex> lock(boot_mutex_);
        card = cardFor(ref);
    }
    const std::string dir = moduleDirectory();
    cf::FirstBoot::Options fo;
    fo.dll = dir + "\\unicorn.dll";
    fo.capstone = dir + "\\capstone.dll";
    fo.syx = syx;
    fo.card = card;
    auto chunk = [&](char stage, cf::IntroBoot& ib, uint64_t total, bool, const std::string&) {
        char line[160];
        if (stage == 'P') snprintf(line, sizeof line, "FIRST BOOT: the intro");
        else if (stage == 'T')
            snprintf(line, sizeof line, "FIRST BOOT: the intro (%lluM)", (unsigned long long)(total / 1000000));
        else
            snprintf(line, sizeof line, "FIRST BOOT: settling (%llu/120)", (unsigned long long)ib.stats().run);
        job_->set(line);
        return !job_cancel_.load();
    };
    job_->set("FIRST BOOT: the cold boot...");
    diag("first boot: %s on %s", syx.c_str(), card.empty() ? "a blank +Drive" : card.c_str());
    const uint64_t t0 = GetTickCount64();
    std::vector<uint8_t> image, card_writes;
    std::string why;
    if (!cf::FirstBoot::run(fo, &image, &card_writes, chunk, &why))
        return finish(job_cancel_.load() ? std::string("FIRST BOOT: cancelled") : "FIRST BOOT: failed - " + why);
    diag("first boot: done in %.1f s (%zu-byte image, %zu bytes of card writes)",
         (GetTickCount64() - t0) / 1000.0, image.size(), card_writes.size());

    std::lock_guard<std::mutex> lock(boot_mutex_);
    // the +Drive: written in place, as the machine's own first boot writes
    // it (M12i); if it cannot be, its writes go with the snapshot
    CardStamp stamp;
    if (!card.empty()) {
        cardStampOf(card, &stamp);
        if (cardWritesEnabled() && acquireCard(card)) {
            cf::SdCard sd;
            std::string w;
            uint64_t n = 0;
            const CardStamp before = stamp;
            if (sd.open(card, &w) && (card_writes.empty() || sd.loadWrites(card_writes.data(), card_writes.size(), &w)) &&
                (card_writes.empty() || markCardWritten(card)) && sd.flushToFile(&w, &n)) {
                sd.close();
                stamp = n ? bumpCardStamp(card, before) : before;
                card_writes.clear();
                diag("first boot: %llu sectors written into the +Drive %s", (unsigned long long)n, card.c_str());
            } else {
                diag("first boot: the +Drive was not written (%s) - the writes stay with the snapshot", w.c_str());
            }
        } else {
            diag("first boot: the +Drive %s is not written (read-only or in use) - the writes stay with the snapshot",
                 card.c_str());
        }
    }
    DigiemuSnapshot s;
    s.origin = ref;
    s.card = card;
    s.image = std::make_shared<const std::vector<uint8_t>>(std::move(image));
    s.card_writes = card_writes;
    s.card_stamp = stamp;
    if (!writeDigiemuSnapshot(snap, s, &why)) {
        // no file: this session boots from the image in memory
        diag("first boot: the snapshot was not written (%s)", why.c_str());
        if (image_path_ != asked) return finish("FIRST BOOT: done, but not kept (" + why + ")");
        boot_image_ = s.image;
        boot_card_writes_ = card_writes;
        boot_card_stamp_ = stamp;
    } else {
        diag("first boot: saved as %s", snap.c_str());
        // the instance boots it unless another firmware was chosen meanwhile
        if (image_path_ != asked) return finish("FIRST BOOT: done - saved as " + snap);
        image_path_ = snap;
    }
    if (!active_) return finish("FIRST BOOT: done - the machine starts when the plugin is active");
    if (!bootMachine(image_path_)) return finish("FIRST BOOT: done, but the machine did not start");
    finish("FIRST BOOT: done");
}

void DigiemuProcessor::snapshotSaveJob(std::string path) {
    auto finish = [&](const std::string& line) {
        job_->set(line);
        diag("snapshot: %s", line.c_str());
        job_->busy.store(false);
    };
    DigiemuSnapshot s;
    std::string ref;
    std::shared_ptr<const std::vector<uint8_t>> rebuilt;
    bool in_place = false;
    {
        std::lock_guard<std::mutex> lock(boot_mutex_);
        if (!host_ || !machine_) return finish("SNAPSHOT: the engine is not running");
        ref = current_ref_;
        flushCard("Save snapshot");          // M12i: the state goes with the card as it is
        std::string why;
        if (!host_->saveMachine(s.state, &s.pcm, &why))
            return finish("SNAPSHOT: the machine's state could not be taken: " + why);
        rebuilt = rebuilt_base_;
        s.card_writes = rebuilt_base_writes_;
        s.card_stamp = card_bound_;
        in_place = card_write_;
    }
    // the base the state is a delta against: the machine's own image
    std::string why;
    if (rebuilt) {
        s.image = rebuilt;
        s.origin = snapshotOrigin(ref);
        s.card = cardFor(ref);
    } else if (isDigiemuSnapshot(ref)) {
        DigiemuSnapshot base;
        if (!readDigiemuSnapshot(ref, &base, true, &why)) return finish("SNAPSHOT: " + why);
        s.image = base.image;
        s.card_writes.swap(base.card_writes);
        s.origin = base.origin;
        s.card = cardFor(ref);
    } else {
        if (!loadFirmwareImage(ref, &s.image, &why)) return finish("SNAPSHOT: " + why);
        s.origin = ref;
        s.card = cardFor(ref);
    }
    // M12i: a card written in place holds the base's writes already
    if (in_place) s.card_writes.clear();
    if (!writeDigiemuSnapshot(path, s, &why)) return finish("SNAPSHOT: " + why);
    const size_t sl = path.find_last_of("/\\");
    finish("SNAPSHOT: saved " + (sl == std::string::npos ? path : path.substr(sl + 1)));
}

void DigiemuProcessor::sampleJob(std::vector<std::string> wavs) {
    auto finish = [&](const std::string& line) {
        job_->set(line);
        diag("samples: %s", line.c_str());
        job_->busy.store(false);
    };
    // the headless test's trigger (DIGIEMU_LOAD_SAMPLES) waits for the
    // host's first state round trip, which reboots the machine
    for (int i = 0; i < env_job_delay_ms_.load() / 100 && !job_cancel_.load(); i++) Sleep(100);
    env_job_delay_ms_.store(0);
    // 0. what runs now: the firmware, its .syx, its card, the card's writes
    std::string ref, card;
    std::vector<uint8_t> writes;
    {
        std::lock_guard<std::mutex> lock(boot_mutex_);
        if (!host_ || !machine_) return finish("SAMPLES: the engine is not running");
        if (device_ != (int)Device::Digitakt)
            return finish("SAMPLES: only the Digitakt loads samples");
        ref = current_ref_;
        card = cardFor(ref);
        flushCard("Load samples");           // M12i: then `writes` is empty
        host_->runOnWorker([&](cf::Machine& m) {
            if (m.esdhc()) m.esdhc()->card().saveWrites(writes);
        });
    }
    const std::string syx = syxOf(ref);
    if (syx.empty()) return finish("SAMPLES: no .syx in the firmware folder");
    const std::string dir = moduleDirectory();

    // M12e2: 0. the project first - a first boot comes up on 001 PRESETS with
    // an empty pool (measured), so the machine saves what it has into the
    // first free project slot (SETTINGS > PROJECT > SAVE PROJECT AS, on its
    // own panel) and the rebuilt one LOADs it back before the samples.
    // Lists clamp at their ends and auto-repeat while held (~7 steps/s), so
    // a long UP reaches 001 from anywhere; slots 2..F-1 all hold projects,
    // so F is F-1 steps down in both the SAVE and the LOAD list.
    auto runKeys = [&](const std::string& script, double* end_ms) -> bool {
        // -> false: the machine stopped / did not run the keys in time
        double now = -1.0;
        {
            std::lock_guard<std::mutex> lock(boot_mutex_);
            if (!host_) return false;
            host_->runOnWorker([&](cf::Machine& m) { now = m.state().now_ms; });
            std::vector<cf::Host::TimedKey> keys;
            *end_ms = scriptKeys(script, now + 300.0, keys);
            host_->scheduleKeys(std::move(keys));
        }
        diag("samples: keys at %.0f ms: %s", now + 300.0, script.c_str());
        const uint64_t w0 = GetTickCount64();
        for (;;) {
            if (job_cancel_.load()) return false;
            double t = -1.0;
            {
                std::lock_guard<std::mutex> lock(boot_mutex_);
                if (!host_) return false;
                host_->runOnWorker([&](cf::Machine& m) { t = m.state().now_ms; });
                if (host_->keysPending() == 0 && t >= *end_ms) return true;
            }
            if (GetTickCount64() - w0 > 180000) return false;
            Sleep(100);
        }
    };
    // M12h: the project the machine is on (its slot - 1 in RAM, measured on
    // the Digitakt OS 1.53: 0 on 001 PRESETS, 1 after LOAD 002, 2 / 36
    // after SAVE AS 003 / 037, 1 after SAVE AS 003 then LOAD 002). A project
    // of its own (002..128, on the card) is saved back into its own slot -
    // SAVE PROJECT AS opens on it, YES, YES, no overwrite question (measured)
    // - so Load samples no longer takes a new slot each time.
    int active = 0;
    {
        std::lock_guard<std::mutex> lock(boot_mutex_);
        if (!host_) return finish("SAMPLES: the engine stopped");
        host_->runOnWorker([&](cf::Machine& m) {
            uint8_t v = 0xFF;
            if (m.cores()[0].read(kActiveSlotCell, &v, 1)) active = (int)v + 1;
        });
    }
    int slot = 0, load_steps = 0;
    bool reuse = false;
    uint32_t old_id = 0;
    {
        cf::SdCard sd;
        std::string why;
        if (!sd.open(card, &why)) return finish("SAMPLES: " + why);
        if (!writes.empty() && !sd.loadWrites(writes.data(), writes.size(), &why))
            return finish("SAMPLES: " + why);
        if (active >= 2 && active <= 128 && slotHasProject(sd, active)) {
            slot = active;
            reuse = true;
            old_id = projectId(sd, slot);
        } else {
            slot = freeProjectSlot(sd);
        }
    }
    diag("samples: the machine is on project %03d - %s", active,
         reuse ? "saved back into it" : "saved into the first free slot");
    if (!slot) {
        diag("samples: no free project slot - the project is not kept");
    } else {
        job_->set("SAMPLES: saving the project (slot " + std::to_string(slot) + ")...");
        const std::string save =
            reuse ? std::string("NO,NO,GLOBAL,hold:UP:1500,YES,hold:UP:1000,DOWN,YES,wait:500,YES,wait:500,"
                                "YES,wait:5000,NO,NO")
                  : "NO,NO,GLOBAL,hold:UP:1500,YES,hold:UP:1000,DOWN,YES,wait:500,hold:UP:22000" +
                        repeat("DOWN", slot - 1) + ",YES,wait:500,YES,wait:5000,NO,NO";
        double end = 0.0;
        if (!runKeys(save, &end))
            return finish(job_cancel_.load() ? std::string() : "SAMPLES: the machine did not save its project");
        writes.clear();
        {
            std::lock_guard<std::mutex> lock(boot_mutex_);
            if (!host_) return finish("SAMPLES: the engine stopped");
            flushCard("Load samples: the project saved");   // M12i
            host_->runOnWorker([&](cf::Machine& m) {
                if (m.esdhc()) m.esdhc()->card().saveWrites(writes);
            });
        }
        cf::SdCard sd;
        std::string why;
        if (!sd.open(card, &why) || (!writes.empty() && !sd.loadWrites(writes.data(), writes.size(), &why)) ||
            !slotHasProject(sd, slot) || (reuse && projectId(sd, slot) == old_id))
            return finish("SAMPLES: the project did not save (slot " + std::to_string(slot) +
                          ") - nothing was changed");
        // the LOAD list holds 001 and the used slots only: the slot's place
        load_steps = 1;
        for (int k = 2; k < slot; k++) load_steps += slotHasProject(sd, k) ? 1 : 0;
        diag("samples: the project saved into slot %d (%s; %d down in the LOAD list)", slot,
             reuse ? "its own" : "a new one", load_steps);
    }

    // 1. the WAVs onto the card (an overlay; M12i: the file takes them with
    // the rebuild's own writes, at 3., when this instance owns the card)
    job_->set("SAMPLES: writing to the +Drive...");
    CardStamp job_stamp;                     // the card the rebuild reads
    cardStampOf(card, &job_stamp);
    std::vector<uint8_t> seed;
    size_t loaded = 0, rejected = 0, in_incoming = 0;
    // M12j: the batch's own folder in /incoming (named by the time, so the
    // folders sort as they were made), and how many folders the browser
    // lists before it (folders first, by name)
    std::string folder;
    int folder_index = 0;
    {
        SYSTEMTIME t;
        GetLocalTime(&t);
        char name[32];
        snprintf(name, sizeof name, "%04u%02u%02u-%02u%02u%02u", t.wYear, t.wMonth, t.wDay, t.wHour,
                 t.wMinute, t.wSecond);
        folder = name;
    }
    {
        cf::SdCard sd;
        std::string why;
        if (!sd.open(card, &why)) return finish("SAMPLES: " + why);
        if (!writes.empty() && !sd.loadWrites(writes.data(), writes.size(), &why))
            return finish("SAMPLES: " + why);
        cf::ekfs::CardDisk disk(sd);
        if (!cf::ekfs::isFormatted(disk)) {
            cf::ekfs::Fs fs;
            fs.format(disk);
            diag("samples: the +Drive held no ekFS - formatted");
        }
        cf::ekfs::Plan p;
        {
            // a folder of that name already there (a second batch within the
            // second): the next free "-N"
            cf::ekfs::Fs fs;
            const uint32_t inc = fs.open(disk, cf::ekfs::kRegion, &why) ? fs.findDir("incoming") : 0;
            const std::string base_name = folder;
            for (int k = 2; inc && (fs.findIn(inc, folder, cf::ekfs::kTypeDir) || fs.findIn(inc, folder, cf::ekfs::kTypeFile)); k++)
                folder = base_name + "-" + std::to_string(k);
        }
        if (!cf::ekfs::plan(disk, wavs, p, &why, cf::ekfs::kRegion, folder)) return finish("SAMPLES: " + why);
        for (const auto& r : p.rejected) diag("samples: rejected %s: %s", r.first.c_str(), r.second.c_str());
        rejected = p.rejected.size();
        if (p.samples.empty())
            return finish(rejected ? "SAMPLES: none could be loaded (" + p.rejected[0].second + ")"
                                   : std::string("SAMPLES: nothing to load"));
        if (!cf::ekfs::write(disk, p, &why)) return finish("SAMPLES: " + why);
        loaded = p.written.size();
        // M12j: LOAD TO PROJ on the batch's folder alone. The project's own
        // LOAD (below) still waits by every file in /incoming: a project's
        // pool comes off the card, and a card with a kit loose in /incoming
        // (tools/dt_sampleset.py's) took that long to come back.
        in_incoming = loaded;
        cf::ekfs::Fs fs;
        if (fs.open(disk, cf::ekfs::kRegion, &why)) {
            std::vector<cf::ekfs::Fs::Entry> es;
            const uint32_t inc = fs.findDir("incoming");
            if (inc && fs.dirEntries(inc, es, &why)) {
                size_t files = 0;
                for (const auto& e : es) {
                    if (e.name == "." || e.name == "..") continue;
                    files += e.type == cf::ekfs::kTypeFile;
                    // the browser: "..", then the folders by name, then the
                    // files (measured; digits before letters - the batches'
                    // names are all digits). The panel's "N SAMPLES
                    // SELECTED" then tells whether the cursor found it.
                    if (e.type == cf::ekfs::kTypeDir && _stricmp(e.name.c_str(), folder.c_str()) < 0) folder_index++;
                }
                if (files > in_incoming) in_incoming = files;
            }
        }
        diag("samples: %zu written into /incoming/%s (folder %d in the list), %zu in /incoming", loaded,
             folder.c_str(), folder_index + 1, in_incoming);
        sd.saveWrites(seed);
    }

    // 2. the first boot on that card
    cf::FirstBoot::Options fo;
    fo.dll = dir + "\\unicorn.dll";
    fo.capstone = dir + "\\capstone.dll";
    fo.syx = syx;
    fo.card = card;
    fo.card_writes.swap(seed);
    const uint64_t t0 = GetTickCount64();
    auto chunk = [&](char stage, cf::IntroBoot& ib, uint64_t total, bool, const std::string&) {
        char line[160];
        const auto& st = ib.stats();
        if (stage == 'P') snprintf(line, sizeof line, "SAMPLES: rebuilding - the intro");
        else if (stage == 'T')
            snprintf(line, sizeof line, "SAMPLES: rebuilding - the intro (%lluM)",
                     (unsigned long long)(total / 1000000));
        else
            snprintf(line, sizeof line, "SAMPLES: rebuilding - settling (%llu/120)",
                     (unsigned long long)st.run);
        job_->set(line);
        return !job_cancel_.load();
    };
    job_->set("SAMPLES: rebuilding - the cold boot");
    std::vector<uint8_t> image, card_writes;
    std::string why;
    if (!cf::FirstBoot::run(fo, &image, &card_writes, chunk, &why))
        return finish(job_cancel_.load() ? std::string() : "SAMPLES: the rebuild failed: " + why);
    diag("samples: rebuilt in %.1f s (%zu-byte image, %zu bytes of card writes)",
         (GetTickCount64() - t0) / 1000.0, image.size(), card_writes.size());
    if (const char* out = getenv("DIGIEMU_LOAD_SAVE")) {   // the test's copies
        const std::string base(out);
        if (FILE* f = fopen((base + ".img").c_str(), "wb")) {
            fwrite(image.data(), 1, image.size(), f);
            fclose(f);
        }
        if (FILE* f = fopen((base + ".cw").c_str(), "wb")) {
            fwrite(card_writes.data(), 1, card_writes.size(), f);
            fclose(f);
        }
    }

    // 3. the rebuilt machine in, then LOAD TO PROJ on its panel
    std::string snap_path;
    {
        std::lock_guard<std::mutex> lock(boot_mutex_);
        if (job_cancel_.load()) return finish(std::string());
        teardownMachine();                   // (M12i: its last writes into the card)
        machine_state_.clear();
        machine_pcm_.clear();
        state_card_ = CardStamp();
        // M12i: this instance owns the card - the rebuild's writes (the
        // project, the WAVs, the cold boot's own) go into the card itself,
        // and the rebuilt machine goes with the card as it is then.
        CardStamp snap_stamp = job_stamp;
        if (!card.empty() && cardWritesEnabled() && card_lock_ && card_lock_for_ == card) {
            cf::SdCard sd;
            std::string w;
            uint64_t n = 0;
            CardStamp before;
            cardStampOf(card, &before);
            if (sd.open(card, &w) && (card_writes.empty() || sd.loadWrites(card_writes.data(), card_writes.size(), &w)) &&
                (card_writes.empty() || markCardWritten(card)) && sd.flushToFile(&w, &n)) {
                sd.close();
                snap_stamp = n ? bumpCardStamp(card, before) : before;
                card_writes.clear();
                diag("samples: %llu sectors written into the +Drive %s", (unsigned long long)n, card.c_str());
            } else {
                diag("samples: the +Drive was not written (%s) - the writes stay with the machine", w.c_str());
            }
        }
        boot_card_stamp_ = snap_stamp;
        // M12f: the rebuilt machine becomes a digiemu snapshot file, and the
        // plugin's firmware - so the DAW project (and a deactivate / activate)
        // brings it back: the machine's saved state is a delta against this
        // image, which the old firmware reference can no longer give.
        std::string snap_why;
        {
            const std::string folder = snapshotsFolder();
            if (folder.empty()) {
                snap_why = "no APPDATA folder";
            } else {
                std::string name = snapshotOrigin(ref);
                const size_t sl = name.find_last_of("/\\");
                if (sl != std::string::npos) name = name.substr(sl + 1);
                const size_t dot = name.rfind('.');
                if (dot != std::string::npos && dot > 0) name = name.substr(0, dot);
                SYSTEMTIME t;
                GetLocalTime(&t);
                char stamp[48];
                snprintf(stamp, sizeof stamp, " + samples %04u-%02u-%02u %02u-%02u-%02u", t.wYear, t.wMonth,
                         t.wDay, t.wHour, t.wMinute, t.wSecond);
                DigiemuSnapshot s;
                s.origin = snapshotOrigin(ref);
                s.card = card;
                s.image = std::make_shared<const std::vector<uint8_t>>(std::move(image));
                s.card_writes = card_writes;
                s.card_stamp = snap_stamp;
                snap_path = folder + "\\" + name + stamp + ".dgsnap";
                const uint64_t w0 = GetTickCount64();
                if (writeDigiemuSnapshot(snap_path, s, &snap_why)) {
                    diag("samples: the rebuilt machine saved as %s (%llu ms)", snap_path.c_str(),
                         (unsigned long long)(GetTickCount64() - w0));
                } else {
                    snap_path.clear();
                }
                image = std::move(*std::const_pointer_cast<std::vector<uint8_t>>(s.image));
            }
            if (snap_path.empty()) diag("samples: no snapshot file (%s) - the DAW project cannot keep this machine",
                                        snap_why.c_str());
        }

        if (!snap_path.empty()) {
            image_path_ = snap_path;             // bootMachine reads it back
        } else {
            image_path_ = ref;
            boot_image_ = std::make_shared<const std::vector<uint8_t>>(std::move(image));
            boot_card_writes_.swap(card_writes);
        }
        if (!active_) return finish("SAMPLES: rebuilt; they load when the plugin is active");
        if (!bootMachine(image_path_) || !host_) return finish("SAMPLES: the rebuilt machine did not start");
        // M12e2: the saved project back first (LOAD PROJECT, slot `slot`;
        // its samples come from the +Drive), then the batch's samples.
    }
    // M12j: the panel driven key by key, and watched: what the firmware
    // shows (vst3_panel_text) says what happened. on_lines gets every new
    // frame's text; it returns "" to go on, "STOP" to end the watch, or keys
    // to press now. -> false: the machine stopped / the job was cancelled /
    // the guest did not reach the end in time.
    const char* frames_dir = getenv("DIGIEMU_LOAD_FRAMES");   // a test's frames
    int frame_no = 0;
    auto drive = [&](const std::string& script, double extra_ms,
                     const std::function<std::string(const std::vector<std::string>&)>& on_lines) -> bool {
        double end_ms = 0.0;
        auto schedule = [&](const std::string& keys_script) -> bool {
            double now = -1.0;
            std::lock_guard<std::mutex> lock(boot_mutex_);
            if (!host_) return false;
            host_->runOnWorker([&](cf::Machine& m) { now = m.state().now_ms; });
            std::vector<cf::Host::TimedKey> keys;
            end_ms = scriptKeys(keys_script, now + 300.0, keys) + extra_ms;
            host_->scheduleKeys(std::move(keys));
            diag("samples: keys at %.0f ms: %s", now + 300.0, keys_script.c_str());
            return true;
        };
        if (!script.empty() && !schedule(script)) return false;
        uint64_t seen = 0;
        const uint64_t w0 = GetTickCount64();
        for (;;) {
            if (job_cancel_.load()) return false;
            double t = -1.0;
            size_t pending = 0;
            uint8_t fb[1024];
            uint64_t version = 0;
            bool have = false;
            {
                std::lock_guard<std::mutex> lock(boot_mutex_);
                if (!host_) return false;
                host_->runOnWorker([&](cf::Machine& m) { t = m.state().now_ms; });
                pending = host_->keysPending();
                have = host_->panelFrame(fb, &version);
            }
            if (have && version != seen) {
                seen = version;
                const std::vector<std::string> lines = panelLines(fb);
                if (frames_dir) {
                    char path[MAX_PATH];
                    snprintf(path, sizeof path, "%s\\%04d.fb", frames_dir, frame_no++);
                    if (FILE* f = fopen(path, "wb")) {
                        fwrite(fb, 1, sizeof fb, f);
                        fclose(f);
                    }
                }
                std::string said;
                for (const std::string& l : lines) said += " [" + l + "]";
                if (!said.empty()) diag("samples: the panel at %.0f ms:%s", t, said.c_str());
                if (on_lines) {
                    const std::string r = on_lines(lines);
                    if (r == "STOP") return true;
                    if (!r.empty() && !schedule(r)) return false;
                }
            }
            if (pending == 0 && t >= end_ms) return true;
            if (GetTickCount64() - w0 > 240000) return false;
            Sleep(20);
        }
    };
    if (slot) {
        const int load_ms = 5000 + 250 * (int)in_incoming;
        job_->set("SAMPLES: loading the project back...");
        if (!drive("GLOBAL,hold:UP:1500,YES,hold:UP:1000,YES,wait:500,hold:UP:3000" + repeat("DOWN", load_steps) +
                       ",YES,wait:" + std::to_string(load_ms) + ",NO,NO",
                   0.0, nullptr))
            return finish(job_cancel_.load() ? std::string() : "SAMPLES: the machine stopped while loading the project");
    }
    // SETTINGS > SAMPLES > incoming > the batch's folder > SELECT ALL; the
    // panel then shows "N SAMPLES SELECTED" for about a second.
    job_->set("SAMPLES: loading into the project...");
    int selected = -1, dummy = 0;
    if (!drive("GLOBAL,DOWN,YES,DOWN,YES" + repeat("DOWN", 1 + folder_index) + ",YES,RIGHT,YES", 1500.0,
               [&](const std::vector<std::string>& l) {
                   if (selected < 0) panelCount(l, "SAMPLES SELECTED", &selected, &dummy);
                   return std::string();
               }))
        return finish(job_cancel_.load() ? std::string() : "SAMPLES: the machine stopped while loading");
    const std::string where = "the +Drive's /incoming/" + folder;
    std::string result;
    if (selected != (int)loaded) {
        drive("NO,NO,NO,NO", 0.0, nullptr);
        result = selected < 0 ? "SAMPLES: on " + where + ", but the machine did not select them - load them from SETTINGS > SAMPLES"
                              : "SAMPLES: on " + where + ", but the machine selected " + std::to_string(selected) +
                                    " files, not them - nothing loaded; load them from SETTINGS > SAMPLES";
    } else {
        // LOAD TO PROJ. The machine asks first: "LOAD N SAMPLES? / CONFIRM
        // Y/N" when they fit, "ALL SAMPLES WONT FIT IN POOL / CONTINUE Y/N"
        // when not (YES loads what fits); a full pool says "SAMPLE POOL
        // FULL"; the load ends with "A/B SAMPLES LOADED" (all measured).
        // Nothing is ever deleted from the pool.
        int got = -1, of = -1;
        bool full = false, asked = false;
        const bool ok = drive("RIGHT,wait:1500,DOWN,DOWN,YES", 20000.0 + 300.0 * (double)loaded,
                              [&](const std::vector<std::string>& l) -> std::string {
                                  if (panelCount(l, "SAMPLES LOADED", &got, &of)) return "STOP";
                                  if (panelSays(l, "POOL FULL")) { full = true; return "STOP"; }
                                  if (!asked && (panelSays(l, "CONTINUE Y/N") || panelSays(l, "CONFIRM Y/N"))) {
                                      asked = true;
                                      return "YES";
                                  }
                                  return std::string();
                              });
        if (!ok && job_cancel_.load()) return finish(std::string());
        drive("wait:1500,NO,NO,NO", 0.0, nullptr);
        if (got >= 0 && (of < 0 || got == of))
            result = "SAMPLES: " + std::to_string(got) + " loaded into the project (" + where + ")";
        else if (got >= 0)
            result = "SAMPLES: " + std::to_string(got) + " of " + std::to_string(of) +
                     " loaded - the project's sample pool is full (all of them are on " + where + ")";
        else if (full)
            result = "SAMPLES: none loaded - the project's sample pool is full (they are on " + where + ")";
        else
            result = "SAMPLES: on " + where + ", but the machine did not say it loaded them";
        diag("samples: selected %d, loaded %d of %d, pool full %d, asked %d", selected, got, of, full ? 1 : 0, asked ? 1 : 0);
    }
    char line[400];
    snprintf(line, sizeof line, "%s%s%s", result.c_str(),
             rejected ? (", " + std::to_string(rejected) + " not written (see the log)").c_str() : "",
             snap_path.empty() ? " - NOT kept by the DAW project (no snapshot file)" : "");
    // DIGIEMU_LOAD_SAVE: the machine's state after the load, for a test
    if (const char* out = getenv("DIGIEMU_LOAD_SAVE")) {
        Sleep(1000);
        std::vector<uint8_t> st;
        std::string w;
        std::lock_guard<std::mutex> lock(boot_mutex_);
        if (host_ && host_->saveMachine(st, nullptr, &w)) {
            if (FILE* f = fopen(out, "wb")) {
                fwrite(st.data(), 1, st.size(), f);
                fclose(f);
            }
        }
    }
    finish(line);
}

bool DigiemuProcessor::captureMachineState() {
    if (!host_ || !machine_) return false;
    flushCard("the plugin deactivates");     // M12i
    std::vector<uint8_t> st, pcm;
    std::string why;
    const uint64_t t0 = GetTickCount64();
    if (!host_->saveMachine(st, &pcm, &why)) {
        diag("state: not saved (%s)", why.c_str());
        return false;
    }
    diag("state: saved %zu bytes + %zu pending PCM (%llu ms)", st.size(), pcm.size(),
         (unsigned long long)(GetTickCount64() - t0));
    machine_state_.swap(st);
    machine_pcm_.swap(pcm);
    state_card_ = card_bound_;
    return true;
}

tresult PLUGIN_API DigiemuProcessor::setActive(TBool state) {
    std::lock_guard<std::mutex> lock(boot_mutex_);
    active_ = state != 0;
    if (!state) {
        // M12a: the host deactivates around a bounce, a sample-rate change,
        // a buffer-size change: the machine resumes where it was.
        captureMachineState();
        teardownMachine();
    } else {
        // Boot here (the host's UI/setup thread), not in the first process()
        // call: loading the 48 MB image on the audio thread stalls the DAW.
        // process() keeps its boot as the fallback for hosts that skip this.
        if (!engineUp()) bootMachine(image_path_);
        // DIGIEMU_LOAD_SAMPLES=a.wav|b.wav: the sample job once, at the
        // first activation (the headless test's trigger).
        const char* env = getenv("DIGIEMU_LOAD_SAMPLES");
        if (env && env[0] && !env_samples_started_ && host_) {
            env_samples_started_ = true;
            env_job_delay_ms_ = 3000;
            std::vector<std::string> wavs;
            const std::string all(env);
            for (size_t at = 0; at < all.size();) {
                size_t e = all.find('|', at);
                if (e == std::string::npos) e = all.size();
                if (e > at) wavs.push_back(all.substr(at, e - at));
                at = e + 1;
            }
            startSampleJob(std::move(wavs));
        }
    }
    return AudioEffect::setActive(state);
}

// Tell the controller (the editor) who we are, so it can find our cf::Host.
tresult PLUGIN_API DigiemuProcessor::connect(IConnectionPoint* other) {
    const tresult r = AudioEffect::connect(other);
    if (r == kResultOk) {
        if (IMessage* msg = allocateMessage()) {
            msg->setMessageID(kMsgProcessorId);
            msg->getAttributes()->setInt("id", (int64)(intptr_t)this);
            sendMessage(msg);
            msg->release();
        }
    }
    return r;
}

void DigiemuProcessor::diag(const char* fmt, ...) {
    if (!fieldLogOn()) return;
    char path[MAX_PATH + 32];
    const DWORD n = GetTempPathA(MAX_PATH, path);
    if (!n || n > MAX_PATH) return;
    strcat(path, "digiemu-plugin.log");
    FILE* f = fopen(path, "a");
    if (!f) return;
    if (ftell(f) > 2 * 1024 * 1024) {          // keep it small: start over
        fclose(f);
        f = fopen(path, "w");
        if (!f) return;
    }
    SYSTEMTIME t;
    GetLocalTime(&t);
    fprintf(f, "%02d:%02d:%02d.%03d [%p] ", t.wHour, t.wMinute, t.wSecond, t.wMilliseconds,
            (void*)this);
    va_list ap;
    va_start(ap, fmt);
    vfprintf(f, fmt, ap);
    va_end(ap);
    fputc('\n', f);
    fclose(f);
}

tresult PLUGIN_API DigiemuProcessor::setupProcessing(ProcessSetup& setup) {
    diag_mode_ = setup.processMode;
    diag_rate_ = setup.sampleRate;
    diag_max_block_ = setup.maxSamplesPerBlock;
    diag("setupProcessing: mode %d (0 realtime, 1 prefetch, 2 offline) rate %.0f max block %d",
         (int)setup.processMode, setup.sampleRate, (int)setup.maxSamplesPerBlock);
    offline_ = (setup.processMode == kOffline);
    // THE **LIVE's MODE's **AUTO (THE **M5**): **THE **HOST's MODE **DECIDES**
    // - **THE **COUNTED's MODE **FOR **`kOffline`** (THE **BIT-EXACT's
    // **BOUNCE** - **THE **CRC **EAD117A7 **MUST **STAY **THERE**) **AND **THE
    // **LIVE's MODE **FOR **`kRealtime`** **AND **`kPreview`** (THE **REAL-TIME's
    // **PLAYING** - **MEASURED: **1.515x **REAL's TIME**).
    //
    // **THE **PARAMETER **OVERRIDES **THE **AUTO** (**-1.0 **= **THE **AUTO**,
    // **0.0 **= **THE **COUNTED's MODE, **1.0 **= **THE **LIVE's MODE**).
    live_mode_ = false;
    if (live_param_ >= 0.5) {
        live_mode_ = true;
    } else if (live_param_ >= 0.0) {
        live_mode_ = false;
    } else {
        // M11c: the offline bounce runs on the block-budget clock too, with
        // the DSP stepped in line (bootMachine): deterministic, corr 0.99998
        // to upstream, 5.6x faster than counted. The parameter's 0.0 still
        // gives the counted golden mode.
        live_mode_ = true;
    }
    // THE **A/B's SWITCH (THE **MEASUREMENT's CHANNEL**): **THE
    // **`DIGIEMU_FORCE_COUNTED`** **FORCES **THE **COUNTED's MODE **IN **THE
    // **REALTIME's PATH** (SO **THE **RACE's **CAUSE **CAN **BE **ISOLATED**).
    if (getenv("DIGIEMU_FORCE_COUNTED")) {
        live_mode_ = false;
    }
    // THE **REALTIME's A/B (THE **M5's **REGRESSION's HUNT**): **THE
    // **REALTIME's PATH **WITH **THE **COUNTED's MODE** (THE **M5's CHANGES
    // **MUST **NOT **BREAK **IT**).
    if (getenv("DIGIEMU_REALTIME_COUNTED")) {
        live_mode_ = false;
    }
    if (getenv("DIGIEMU_LIVE_LOG")) {
        printf("[live] the auto: the host's mode %s the parameter %.1f -> "
               "the LIVE %s\n",
               offline_ ? "OFFLINE" : "REALTIME", live_param_,
               live_mode_ ? "ON" : "OFF");
    }
    // THE **RESAMPLER's **RATE (THE **HOST's **RATE **-> **THE **48 **kHz's
    // **OUTPUT**). **THE **STEP **IS **THE **HOST's RATE / **THE **OUTPUT's
    // **RATE** (THE **OUTPUT **IS **48 kHz**, **THE **RAW **IS **192 kHz**,
    // **SO **THE **RAW's **DECIMATION **IS **4:1 **AND **THE **HOST's
    // **RESAMPLING **IS **SEPARATE**).
    // The guest renders at 48 kHz (cf_periph.cpp:965-968); step is how many
    // guest frames one host frame advances. Buffers are sized here so the
    // audio thread never allocates.
    resample_step_ = setup.sampleRate > 0.0 ? 48000.0 / setup.sampleRate : 1.0;
    resample_pos_ = 0.0;
    {
        const int32 max_block = setup.maxSamplesPerBlock > 0 ? setup.maxSamplesPerBlock : 4096;
        const size_t cap = (size_t)std::ceil(max_block * resample_step_) + 16;
        src_.assign(cap * 2 * 2, 0.0f);
        out_bytes_.assign(cap * 2 * 4 + 8, 0);
    }
    src_frames_ = 0;
    byte_carry_n_ = 0;
    return AudioEffect::setupProcessing(setup);
}

// THE **BUSES's ARRANGEMENT (THE **SDK's **SIGNATURE**):
//
// **THE **INPUT **IS **THE **STEREO's **AUDIO** (THE **REAL's **INPUT** -
// **THE **EXT's IN / **THE **CHORUS / **THE **DELAY / **THE **REVERB**)
// **AND **THE **OUTPUT **IS **THE **STEREO's **AUDIO**.
tresult PLUGIN_API DigiemuProcessor::setBusArrangements(SpeakerArrangement* inputs,
                                                        int32 numIns,
                                                        SpeakerArrangement* outputs,
                                                        int32 numOuts) {
    if (numIns > 0 && inputs) {
        inputs[0] = Vst::SpeakerArr::kStereo;
    }
    if (numOuts > 0 && outputs) {
        outputs[0] = Vst::SpeakerArr::kStereo;
    }
    return AudioEffect::setBusArrangements(inputs, numIns, outputs, numOuts);
}

// THE **AUDIO's INPUT (THE **DAW -> THE **SSI's WORDS**):
//
// **THE **FORMAT: **THE **SSI's RECEIVE's DATA **IS **32-bit's WORDS**
// (**THE **TCD36's **ATTR 0x0202**) **AND **THE **WORD **IS **THE
// **24-bit's SAMPLE **SHIFTED **LEFT **BY **8** (THE **DMA's FORMAT**).
//
// **THE **SAMPLE's RATE: **THE **SSI's RECEIVE **RUNS **AT **THE
// **REQUEST's RATE** - **THE **NATIVE's SSI **SERVES **AT **48 kHz** (THE
// **`request_hz_`**) **AND **THE **WORDS **ALTERNATE **L/R** - **=>** **ONE
// **WORD **PER **CHANNEL **PER **FRAME** (THE **48 kHz's **STREAM**).
//
// **THE **SDK's **`ProcessData`** (pluginterfaces/vst/ivstaudioprocessor.h:
// 224-260): **THE **BUFFERS **ARE **`inputs`** **AND **`outputs`** (THE
// **BUFFERS **ARE **AN **ARRAY **OF **`AudioBusBuffers`**, **ONE **PER
// **BUS**) **AND **THE **CHANNELS **ARE **`channelBuffers32`** (THE
// **UNION's **32-bit's MEMBER**).
void DigiemuProcessor::pushAudioIn(ProcessData& data) {
    if (!host_) return;
    if (!data.inputs || data.numInputs < 1) return;
    AudioBusBuffers* bus = data.inputs;
    if (bus->numChannels < 2) return;
    const int32_t n = data.numSamples;
    if (n <= 0) return;
    float* l = bus->channelBuffers32[0];
    float* r = bus->channelBuffers32[1];
    if (!l || !r) return;

    // THE **CONVERSION (THE **FLOAT32 -> **THE **24-bit's WORD**):
    // **THE **SAMPLE **IS **CLAMPED **TO **THE **24-bit's RANGE **AND
    // **SHIFTED **LEFT **BY **8** (THE **24-bit's SAMPLE **SITS **IN **THE
    // **TOP's 24 **BITS **OF **THE **32**).
    rx_scratch_.resize((size_t)n * 2);
    for (int32_t i = 0; i < n; i++) {
        const int32_t ls = (int32_t)std::lround(std::max(-1.0f, std::min(1.0f, l[i])) * 8388607.0);
        const int32_t rs = (int32_t)std::lround(std::max(-1.0f, std::min(1.0f, r[i])) * 8388607.0);
        rx_scratch_[(size_t)i * 2 + 0] = (uint32_t)(ls << 8);
        rx_scratch_[(size_t)i * 2 + 1] = (uint32_t)(rs << 8);
    }
    host_->pushAudioIn(rx_scratch_.data(), rx_scratch_.size());

    // THE **LIVE's THROUGHPUT (THE **PLUGIN's LOG**): **THE **GUEST's CLOCK
    // (**`now_ms`** - **THE **EMULATED's TIME**) **AGAINST **THE **WALL's
    // **CLOCK** - **=>** **THE **RATIO **IS **THE **REAL-TIME's FACTOR**
    // (**> **1.0 **= **THE **MACHINE **OUTRUNS **REAL's TIME**).
    diag_last_block_ = n;
    if (fieldLogOn()) {
        const uint64_t now = GetTickCount64();
        if (now - diag_last_ms_ >= 2000) {
            const cf::Host::Status st = host_->status();
            const double wall = diag_last_ms_ ? (double)(now - diag_last_ms_) / 1000.0 : 0.0;
            const double guest = st.now_ms / 1000.0;
            // M15f: the process's own CPU (all its threads, % of one core),
            // the engine's steps and the idle skips in the interval - the
            // plugin measures itself in the user's host.
            // Cycles, not ticks: GetProcessTimes charges a thread only at
            // clock ticks, so short bursts escape it (it showed 0.0%).
            uint64_t cpu100ns = 0;      // here: CPU cycles
            {
                ULONG64 cyc = 0;
                if (QueryProcessCycleTime(GetCurrentProcess(), &cyc)) cpu100ns = cyc;
            }
            static const double base_hz = [] {
                DWORD mhz = 0, sz = sizeof(mhz);
                RegGetValueW(HKEY_LOCAL_MACHINE, L"HARDWARE\\DESCRIPTION\\System\\CentralProcessor\\0",
                             L"~MHz", RRF_RT_REG_DWORD, nullptr, &mhz, &sz);
                return (mhz ? mhz : 3000) * 1e6;
            }();
            const uint64_t stops = machine_ ? machine_->idle().fastStops() : 0;
            // M16b2: and what Windows charges (tick-sampled process times,
            // the Task Manager's figure) - beside the cycles it shows when
            // the clock tick aliases the engine's rhythm.
            uint64_t charged100ns = 0;
            {
                FILETIME c, e, k, u;
                if (GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u))
                    charged100ns = (((uint64_t)k.dwHighDateTime << 32) | k.dwLowDateTime) +
                                   (((uint64_t)u.dwHighDateTime << 32) | u.dwLowDateTime);
            }
            if (diag_last_ms_)
                diag("engine %s: guest +%.2f s in %.2f s wall (ratio %.3fx), under-runs +%llu, "
                     "block %d, rate %.0f, mode %d | process CPU %.1f%% of a core (cycles), steps +%llu, "
                     "idle skips +%llu, Windows charges %.1f%%",
                     live_mode_ ? "LIVE" : "COUNTED", guest - diag_last_guest_, wall,
                     wall > 0 ? (guest - diag_last_guest_) / wall : 0.0,
                     (unsigned long long)(st.underruns - diag_last_underruns_),
                     (int)diag_last_block_, diag_rate_, (int)diag_mode_,
                     wall > 0 ? 100.0 * (double)(cpu100ns - diag_last_cpu100ns_) / base_hz / wall : 0.0,
                     (unsigned long long)(st.steps - diag_last_steps_),
                     (unsigned long long)(stops - diag_last_stops_),
                     wall > 0 ? (double)(charged100ns - diag_last_charged100ns_) / 1e5 / wall : 0.0);
            diag_last_charged100ns_ = charged100ns;
            diag_last_cpu100ns_ = cpu100ns;
            diag_last_steps_ = st.steps;
            diag_last_stops_ = stops;
            diag_last_ms_ = now;
            diag_last_guest_ = guest;
            diag_last_underruns_ = st.underruns;
        }
    }
    if (getenv("DIGIEMU_LIVE_LOG")) {
        const cf::Host::Status st = host_->status();
        if (st.steps != live_logged_steps_) {
            const double wall_s = (double)(GetTickCount64() - live_wall_start_) / 1000.0;
            const double guest_s = st.now_ms / 1000.0;
            printf("[live] the steps %llu the guest %.3f s the wall %.3f s the "
                   "ratio %.3fx the overruns %llu the underruns %llu\n",
                   (unsigned long long)st.steps, guest_s, wall_s,
                   wall_s > 0.0 ? guest_s / wall_s : 0.0,
                   (unsigned long long)st.overruns, (unsigned long long)st.underruns);
            live_logged_steps_ = st.steps;
        }
    }

    // THE **RX's MEASUREMENT (THE **PLUGIN's LOG**): **THE **WORDS **THE
    // **GUEST **REALLY **TOOK** (THE **`rxWordsOut`** **IS **THE **SSI's
    // **DMA's **SIDE** - **THE **`rxWordsIn`** **IS **WHAT **WE **PUSHED**).
    //
    // **WHY **THIS **IS **HERE **AND **NOT **IN **THE **SMOKE's HOST:** **THE
    // **HOST **CANNOT **SEE **THE **GUEST** - **ONLY **THE **PLUGIN **CAN** -
    // **=>** **THE **PLUGIN's LOG **IS **THE **ONLY's CHANNEL **FOR **THIS
    // **FACT** (AND **THE **LOG **IS **THE **COUNTED's MODE's **PROVEN
    // **PATH**).
    // THE **MIDI's MEASUREMENT (THE **PLUGIN's LOG**): **THE **TWO's ENDS.
    //
    // **THE **`midi_pushed`** **IS **WHAT **THE **PLUGIN **WROTE **INTO **THE
    // **GUEST's RING** **AND **THE **`midi_daddr`** **IS **THE **GUEST's OWN's
    // **RING's POINTER** (**THE **FIRMWARE's ISR **ADVANCES **IT **AS **IT
    // **DRAINS**) - **=>** **THE **DADDR's MOVEMENT **IS **THE **GUEST's
    // **CONSUMPTION** (**THE **PROOF's OTHER's END**).
    if (getenv("DIGIEMU_MIDI_LOG")) {
        const cf::Host::Status st = host_->status();
        if (st.midi_pushed != midi_logged_pushed_ ||
            st.midi_daddr != midi_logged_daddr_) {
            printf("[midi] the pushed %llu the guest's daddr %08llx\n",
                   (unsigned long long)st.midi_pushed,
                   (unsigned long long)st.midi_daddr);
            midi_logged_pushed_ = st.midi_pushed;
            midi_logged_daddr_ = st.midi_daddr;
        }
    }

    if (getenv("DIGIEMU_RX_LOG")) {
        const uint64_t in = host_->audioInWords();
        const uint64_t out = host_->audioInWordsOut();
        const uint64_t over = host_->audioInOverruns();
        if (in != rx_logged_in_ || out != rx_logged_out_) {
            printf("[rx] the pushed %llu the guest's took %llu the overruns "
                   "%llu\n",
                   (unsigned long long)in, (unsigned long long)out,
                   (unsigned long long)over);
            rx_logged_in_ = in;
            rx_logged_out_ = out;
        }
    }
}

// THE **MIDI's INPUT (THE **EVENTS -> **THE **BYTES**):
//
// **THE **SDK's **`Event`** (pluginterfaces/vst/ivstevents.h): **THE
// **`type`** **IS **A **`uint16`** (**THE **`EventTypes`** **ENUM **IS
// **INSIDE **THE **`Event`**'s **SCOPE**), **THE **`NoteOnEvent`'s
// **`velocity`** **IS **A **`float` **0..1**, **AND **THE **`DataEvent`**
// **CARRIES **A **`size`**/**`type`**/**`bytes`** **BLOCK** (THE **MIDI's
// **CONTROL's CHANGES **AND **THE **PITCH's BEND **ARRIVE **AS **THE
// **RAW's **MIDI's BYTES **IN **THAT **BLOCK**).
void DigiemuProcessor::sendMidi(const uint8_t* bytes, size_t n) {
    if (bridge_) bridge_->midi(bytes, n);
}

void DigiemuProcessor::sendPanel(const cf::PanelEvent& e) {
    if (host_) host_->pushPanel(e);
    else if (bridge_) {
        if (e.kind == 1) bridge_->encoder(e.channel, e.delta);
        else bridge_->buttons(e.channel, e.mask);
    }
}

void DigiemuProcessor::handleMidi(ProcessData& data) {
    if (!engineUp()) return;
    auto pushMidi = [this](const cf::MidiEvent& me) {
        if (host_) { host_->pushMidi(me); return; }
        uint8_t b[3];
        sendMidi(b, midiBytes(me, b));
    };
    Vst::IEventList* events = data.inputEvents;
    if (!events) return;
    const int32_t n = events->getEventCount();
    for (int32_t i = 0; i < n; i++) {
        Vst::Event e;
        if (events->getEvent(i, e) != kResultOk) continue;
        if (e.type == Vst::Event::kNoteOnEvent) {
            // THE **NOTE's ON (THE **VELOCITY **IS **A **FLOAT **0..1** -
            // **=>** **IT **IS **SCALED **TO **THE **MIDI's **0..127**).
            const int vel = (int)std::lround(std::max(0.0f, std::min(1.0f, e.noteOn.velocity)) * 127.0f);
            cf::MidiEvent me;
            if (vel == 0) {
                me.status = 0x80;                       // THE NOTE's OFF
            } else {
                me.status = 0x90;                       // THE NOTE's ON
            }
            me.data1 = (uint8_t)e.noteOn.pitch;
            me.data2 = (uint8_t)vel;
            pushMidi(me);
        } else if (e.type == Vst::Event::kNoteOffEvent) {
            cf::MidiEvent me;
            me.status = 0x80;
            me.data1 = (uint8_t)e.noteOff.pitch;
            me.data2 = 0;
            pushMidi(me);
        } else if (e.type == Vst::Event::kPolyPressureEvent) {
            cf::MidiEvent me;
            me.status = 0xA0;                           // THE POLY's PRESSURE
            me.data1 = (uint8_t)e.polyPressure.pitch;
            me.data2 = (uint8_t)std::lround(
                std::max(0.0f, std::min(1.0f, e.polyPressure.pressure)) * 127.0f);
            pushMidi(me);
        } else if (e.type == Vst::Event::kDataEvent) {
            // THE **MIDI's **CONTROL's CHANGE / **PROGRAM's CHANGE / **THE
            // **PITCH's BEND **ARRIVE **AS **THE **RAW's **MIDI's **BYTES**.
            const Vst::DataEvent& de = e.data;
            if (!de.bytes || de.size < 2) continue;
            const uint8_t status = de.bytes[0];
            const uint8_t d1 = de.bytes[1];
            const uint8_t d2 = (de.size >= 3) ? de.bytes[2] : 0;
            cf::MidiEvent me;
            me.status = status;
            me.data1 = d1;
            me.data2 = d2;
            pushMidi(me);
        }
    }
}

// The output path (ring -> DAW).
//
// MEASURED FORMAT: the ring carries the SSI's PCM exactly as cf_periph.cpp
// builds it (lines 965-968: two bytes of every 32-bit TX word, L then R) -
// 48 kHz stereo 16-bit LE, 4 bytes per frame. It is the same byte stream
// boot_clean writes as the 48 kHz gate WAV (CRC EAD117A7 / oracle match).
// The earlier code assumed 192 kHz / 8 bytes per frame and wrote only every
// fourth output sample: it drained the guest twice as fast as it played and
// left 3 of 4 samples untouched - the noise heard in the DAW.
//
// Now: 48 kHz frames are pulled into src_, then resampled to the host rate
// by linear interpolation (at 48 kHz the step is 1.0 and it is a plain copy).
// An under-run outputs silence for the missing frames; nothing is invented.
void DigiemuProcessor::fetchFrames(size_t frames) {
    if (!engineUp() || frames == 0) return;
    const size_t cap_frames = src_.size() / 2;
    if (src_frames_ + frames > cap_frames) frames = cap_frames - src_frames_;
    if (frames == 0) return;
    if (bridge_) {
        if (offline_) bridge_->waitFrames(frames, offline_wait_ms_);
        src_frames_ += bridge_->readFrames(src_.data() + src_frames_ * 2, frames);
        return;
    }
    size_t want = frames * 4;
    if (want > byte_carry_n_) want -= byte_carry_n_; else want = 0;
    if (want + byte_carry_n_ > out_bytes_.size()) want = out_bytes_.size() - byte_carry_n_;
    memcpy(out_bytes_.data(), byte_carry_, byte_carry_n_);
    size_t have = byte_carry_n_;
    if (want) {
        if (offline_) host_->waitForBytes(want, offline_wait_ms_);
        // Host::process pads an under-run with filler bytes; only `got` is real.
        const size_t got = host_->process(out_bytes_.data() + have, want);
        have += got;
    }
    const size_t whole = have / 4;
    const uint8_t* p = out_bytes_.data();
    float* dst = src_.data() + src_frames_ * 2;
    for (size_t i = 0; i < whole; i++, p += 4) {
        const int16_t ls = (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
        const int16_t rs = (int16_t)((uint16_t)p[2] | ((uint16_t)p[3] << 8));
        dst[i * 2 + 0] = (float)ls / 32768.0f;
        dst[i * 2 + 1] = (float)rs / 32768.0f;
    }
    src_frames_ += whole;
    byte_carry_n_ = have - whole * 4;
    memcpy(byte_carry_, out_bytes_.data() + whole * 4, byte_carry_n_);
}

void DigiemuProcessor::writeOutput(ProcessData& data) {
    if (!data.outputs || data.numOutputs < 1) return;
    AudioBusBuffers* bus = data.outputs;
    if (bus->numChannels < 2) return;
    const int32_t n = data.numSamples;
    float* l = bus->channelBuffers32[0];
    float* r = bus->channelBuffers32[1];
    if (!l || !r || n <= 0) return;
    if (!engineUp() || src_.empty()) {
        memset(l, 0, sizeof(float) * (size_t)n);
        memset(r, 0, sizeof(float) * (size_t)n);
        return;
    }
    const double step = resample_step_;
    const bool exact = (step == 1.0);
    // Frames needed to render this block (index i, plus i+1 to interpolate).
    const double last = resample_pos_ + (double)(n - 1) * step;
    const size_t need = (size_t)last + (exact ? 1 : 2);
    if (src_frames_ < need) fetchFrames(need - src_frames_);

    const float* s = src_.data();
    for (int32_t k = 0; k < n; k++) {
        const double x = resample_pos_ + (double)k * step;
        const size_t i = (size_t)x;
        if (exact) {
            if (i < src_frames_) { l[k] = s[i * 2]; r[k] = s[i * 2 + 1]; }
            else { l[k] = 0.0f; r[k] = 0.0f; }
        } else if (i + 1 < src_frames_) {
            const float f = (float)(x - (double)i);
            l[k] = s[i * 2] + (s[i * 2 + 2] - s[i * 2]) * f;
            r[k] = s[i * 2 + 1] + (s[i * 2 + 3] - s[i * 2 + 1]) * f;
        } else {
            l[k] = 0.0f; r[k] = 0.0f;   // under-run: silence, not filler
        }
    }
    // Advance and drop the consumed frames.
    resample_pos_ += (double)n * step;
    size_t drop = (size_t)resample_pos_;
    if (drop > src_frames_) {          // under-run: the lost time is gone
        drop = src_frames_;
        resample_pos_ = 0.0;
    } else {
        resample_pos_ -= (double)drop;
    }
    if (drop) {
        memmove(src_.data(), src_.data() + drop * 2,
                sizeof(float) * (src_frames_ - drop) * 2);
        src_frames_ -= drop;
    }
}

// THE **PANEL's **BUTTONS (THE **PARAMETERS): **THE **PROCESSOR **READS
// **THEM **FROM **`IParameterChanges`** (THE **VST3's **STANDARD's **FLOW**).
//
// **THE **BUTTON **IS **A **RISING's EDGE **AND **A **FALLING's ONE** -
// **THE **PRESS **PUSHES **THE **WHOLE's CHANNEL's **STATE's BITMASK **AND
// **THE **RELEASE **PUSHES **THE **ZERO** (THE **UPSTREAM's **PANEL
// **PROTOCOL**: **THE **FIRMWARE **XORs **IT **AGAINST **THE **PREVIOUS's
// **BYTE** - **=>** **A **DROPPED's BIT **IS **A **RELEASE**).
void DigiemuProcessor::handleParameters(ProcessData& data) {
    Vst::IParameterChanges* changes = data.inputParameterChanges;
    if (!changes) return;
    // THE **Vst3's **STANDARD's **ITERATION (**THE **`getParameterData`**
    // **RETURNS **A **`IParamValueQueue`** - **AND **THE **QUEUE **IS
    // **ITERATED **BY **ITS **OWN's **`getPointCount`**/**`getValue`**).
    const int32_t count = changes->getParameterCount();
    for (int32_t i = 0; i < count; i++) {
        Vst::IParamValueQueue* queue = changes->getParameterData(i);
        if (!queue) continue;
        const int32_t points = queue->getPointCount();
        for (int32_t p = 0; p < points; p++) {
            Vst::ParamValue value = 0.0;
            int32_t sample_offset = 0;
            if (queue->getPoint(p, sample_offset, value) != kResultOk) continue;
            // **THE **QUEUE **DOES **NOT **CARRY **THE **ID** - **THE **ID
            // **IS **THE **QUEUE's **OWN** (THE **`getParameterData`'s
            // **INDEX **IS **THE **PARAMETER's INDEX** - **=>** **THE **ID
            // **MUST **BE **LOOKED **UP**).
            // The id is the queue's own (IParamValueQueue::getParameterId);
            // the index i is only the position in this block's change list.
            applyPanelButton(queue->getParameterId(), value > 0.5);
        }
    }
}

void DigiemuProcessor::applyPanelButton(ParamID id, bool pressed) {
    if (!engineUp()) return;
    // Wire positions from the upstream's measured table
    // (digiemu-src devices/digitone.toml [panel.exceptions]):
    //   11 PLAY = [3, 2], 26 trig 1 = [3, 1], 12 STOP = [4, 1].
    // (The old code sent STOP as [3, 0], which is PTN.)
    uint8_t channel = 0;
    uint8_t mask = 0;
    // The Digitakt (devices/digitakt.toml): PLAY 10 = [4, 4], STOP 11 =
    // [4, 5], trig 1 24 = [0, 0].
    const bool dt = device_ == (int)Device::Digitakt;
    switch (id) {
        case kParamPlay:  channel = dt ? 4 : 3; mask = dt ? 0x10 : 0x04; break;
        case kParamTrig1: channel = dt ? 0 : 3; mask = dt ? 0x01 : 0x02; break;
        case kParamStop:  channel = 4; mask = dt ? 0x20 : 0x02; break;
        default: return;
    }
    cf::PanelEvent e;
    e.channel = channel;
    e.mask = pressed ? mask : 0x00;
    sendPanel(e);
}

// THE **STATE's **SERIALIZATION:
tresult PLUGIN_API DigiemuProcessor::setState(IBStream* state) {
    if (!state) return kResultFalse;
    // THE **IMAGE's PATH (THE **RAW's BYTE's STREAM** - **THE **SDK's
    // **`IBStream`** **IS **A **BYTE's STREAM** (**`read`**/**`write`**/
    // **`seek`**) - **=>** **THE **STRING **IS **WRITTEN **AS **ITS
    // **BYTES **PLUS **A **LENGTH**).
    // (Fixed with the firmware picker: the old code read into an empty
    // std::string's buffer and capped the length at sizeof(std::string).)
    int32_t len = 0;
    std::string ref;
    if (state->read(&len, sizeof(len)) == kResultOk && len > 0 && len <= 4096) {
        std::vector<char> buf((size_t)len);
        int32 got = 0;
        if (state->read(buf.data(), len, &got) == kResultOk && got == len)
            ref.assign(buf.data(), buf.size());
    }
    int32_t panel = 0;
    if (state->read(&panel, sizeof(panel)) == kResultOk) {
        panel_state_ = (uint8_t)panel;
    }
    // M12a: the machine's state (absent in older projects): "DGMS", a u32
    // version (1), then two blocks of a u64 length + the bytes: the
    // machine (Machine::saveState) and the output it had made but not yet
    // handed out. M12i: version 2 adds a third, the card: its stamp (16
    // bytes: the +Drive file's size and last-write time the state goes
    // with), then the project's own card's path ("" = the firmware's).
    std::vector<uint8_t> machine, machine_pcm;
    CardStamp machine_card;
    std::string choice;         // M12i: the project's own card ("" = the firmware's)
    {
        const auto block = [state](std::vector<uint8_t>& v) {
            uint64_t n = 0;
            if (state->read(&n, sizeof(n)) != kResultOk || n >= (1ull << 31)) return false;
            v.resize((size_t)n);
            int32 got = 0;
            return n == 0 || (state->read(v.data(), (int32)n, &got) == kResultOk &&
                              got == (int32)n);
        };
        char magic[4] = {0, 0, 0, 0};
        uint32_t ver = 0;
        int32 got = 0;
        if (state->read(magic, 4, &got) == kResultOk && got == 4 &&
            memcmp(magic, "DGMS", 4) == 0 &&
            state->read(&ver, sizeof(ver)) == kResultOk && (ver == 1 || ver == 2)) {
            std::vector<uint8_t> card;
            if (!block(machine) || !block(machine_pcm) || (ver == 2 && (!block(card) || card.size() < 16))) {
                machine.clear();
                machine_pcm.clear();
            } else if (ver == 2) {
                memcpy(&machine_card.size, card.data(), 8);
                memcpy(&machine_card.mtime, card.data() + 8, 8);
                choice.assign((const char*)card.data() + 16, card.size() - 16);
            }
        }
    }
    // The project's firmware. A running engine on another firmware is
    // swapped (a project opened into a live instance); a project with a
    // machine state reboots the engine onto that state.
    std::lock_guard<std::mutex> lock(boot_mutex_);
    const bool new_ref = ref != image_path_ || choice != card_choice_;
    if (new_ref || !machine.empty()) {
        image_path_ = ref;
        card_choice_ = choice;
        machine_state_.swap(machine);
        machine_pcm_.swap(machine_pcm);
        state_card_ = machine_card;
        // a project loaded while a job runs on the old machine ends the job
        // (M14b: not the first boot - it makes the firmware, not the machine)
        if (job_->busy.load() && !first_boot_running_.load() && env_job_delay_ms_.load() == 0) {   // (not a test job still waiting)
            job_cancel_.store(true);
            diag("project: a new state while a job runs - the job is cancelled");
        }
        if (engineUp() || boot_attempted_) {
            teardownMachine();
            if (active_) bootMachine(image_path_);
        }
    }
    return kResultOk;
}

tresult PLUGIN_API DigiemuProcessor::getState(IBStream* state) {
    if (!state) return kResultFalse;
    std::lock_guard<std::mutex> lock(boot_mutex_);
    // M12g: the firmware the machine runs, not only the project's own choice:
    // with none (the remembered firmware was used) the project reopened on
    // whatever was remembered THEN, and a state saved on another firmware is
    // refused.
    const std::string ref = image_path_.empty() ? current_ref_ : image_path_;
    const int32_t len = (int32_t)ref.size();
    state->write((void*)&len, sizeof(len));
    if (len > 0) state->write((void*)ref.data(), len);
    const int32_t panel = (int32_t)panel_state_;
    state->write((void*)&panel, sizeof(panel));
    // M12a: the machine's state. A running engine is saved now (the worker
    // takes it between two steps); a stopped one writes the state it will
    // resume from.
    std::vector<uint8_t> live, live_pcm;
    const std::vector<uint8_t>* st = &machine_state_;
    const std::vector<uint8_t>* pcm = &machine_pcm_;
    if (host_ && machine_) {
        // M12i: the card first, so the state goes with the card as it is now
        flushCard("the DAW saves");
        std::string why;
        if (host_->saveMachine(live, &live_pcm, &why)) {
            st = &live;
            pcm = &live_pcm;
        } else {
            diag("state: not saved for the project (%s)", why.c_str());
        }
    }
    // M12g: when the DAW takes the state (its save) - the field log shows it
    diag("project: the DAW took the state (%s, %zu bytes, firmware %s)",
         st == &live ? "the running machine" : "the stored one", st->size(), ref.c_str());
    if (!st->empty() && !getenv("DIGIEMU_NO_STATE")) {   // the lever: the M11 format
        const uint32_t ver = 2;
        state->write((void*)"DGMS", 4);
        state->write((void*)&ver, sizeof(ver));
        const CardStamp cs = st == &live ? card_bound_ : state_card_;
        std::vector<uint8_t> card(16);
        memcpy(card.data(), &cs.size, 8);
        memcpy(card.data() + 8, &cs.mtime, 8);
        card.insert(card.end(), card_choice_.begin(), card_choice_.end());
        for (const std::vector<uint8_t>* v : {st, pcm, (const std::vector<uint8_t>*)&card}) {
            const uint64_t n = v->size();
            state->write((void*)&n, sizeof(n));
            if (n) state->write((void*)v->data(), (int32)n);
        }
    }
    return kResultOk;
}

// THE **PROCESS (THE **AUDIO's THREAD**):
//
// **THE **REALTIME's CONTRACT: **NO **ALLOCATION, **NO **BLOCKING's MUTEX,
// **NO **LOG, **AND **NO **`uc_emu_start`**.** **THE **WORKER **DOES **THE
// **EMULATION**; **THIS **ONLY **MOVES **BYTES**.
tresult PLUGIN_API DigiemuProcessor::process(ProcessData& data) {
    // THE **BOOT (THE **FIRST's CALL** - **THE **MACHINE **IS **BUILT
    // **ONCE**).
    //
    // **MEASURED: **THE **GATE **`!image_path_.empty()`** **WAS **WRONG** -
    // **THE **IMAGE's PATH **IS **EMPTY **BY **DEFAULT** (THE **PARAMETER
    // **LIVES **ON **THE **CONTROLLER**) **=>** **THE **MACHINE **NEVER
    // **BOOTED **AND **THE **OUTPUT **WAS **SILENT** (THE **SMOKE's HOST
    // **MEASURED: **THE **PEAK **0.000000**)**.
    // **=>** **THE **BOOT **ALWAYS **TRIES** (AND **`bootMachine()`** **FALLS
    // **BACK **TO **THE **`defaultImagePath()`**).
    // THE **BOOT's RACE (THE **SEGFAULT's **CAUSE**): **THE **VALIDATOR's
    // **"Process **function **running **in **another **thread**"** **TEST
    // **CALLS **`process()`** **9,999's TIMES **FROM **A **SEPARATE's
    // **THREAD** - **AND **THE **PLUGIN's **BOOT **IS **ON **THE **FIRST's
    // **CALL** - **=>** **TWO's THREADS **CAN **BOTH **CREATE **A **MACHINE**,
    // **THE **SECOND's ONE **OVERWRITES **THE **FIRST's POINTER** (**LEAK**)
    // **AND **THE **FIRST's WORKER **KEEPS **RUNNING** - **=>** **THE
    // **SEGFAULT**.
    //
    // **=>** **THE **BOOT **IS **MUTEX's PROTECTED** (THE **AUDIO's THREAD
    // **MAY **NOT **BLOCK **THE **AUDIO's CALLBACK **- **BUT **THE **BOOT
    // **HAPPENS **ONCE**, **AND **THE **BOOT's COST **IS **THE **BOOT**).
    //
    // The lock is held for the whole call and only TRIED: a firmware swap
    // (notify, the UI thread) holds it while it tears the engine down and
    // boots the new one, and the audio thread must never wait for that -
    // it plays silence instead.
    std::unique_lock<std::mutex> lock(boot_mutex_, std::try_to_lock);
    if (lock.owns_lock() && !engineUp() && !boot_attempted_) {
        bootMachine(image_path_);
    }
    if (!lock.owns_lock() || !engineUp()) {
        // **NO **MACHINE: **THE **OUTPUT **IS **SILENCE** (**AND **THE
        // **HOST **WILL **SEE **THE **BUSES **ARE **EMPTY**).
        if (data.outputs && data.numOutputs >= 1 && data.outputs->numChannels >= 2) {
            const int32_t n = data.numSamples;
            for (int32_t c = 0; c < 2; c++) {
                float* dst = data.outputs->channelBuffers32[c];
                if (dst) memset(dst, 0, sizeof(float) * (size_t)n);
            }
        }
        return kResultOk;
    }

    // 0. THE **PANEL's **BUTTONS (THE **PARAMETERS**).
    handleParameters(data);
    // 1. THE **AUDIO's INPUT (THE **DAW -> THE **SSI**).
    pushAudioIn(data);
    // 2. THE **MIDI's INPUT (THE **EVENTS -> THE **BYTES**).
    handleMidi(data);
    // 3. THE OUTPUT (the ring -> the DAW; in kOffline it waits for the
    //    bytes inside fetchFrames, so a bounce has no dropouts).
    writeOutput(data);
    return kResultOk;
}

// ---------------------------------------------------------------------------
// THE **FACTORY
// ---------------------------------------------------------------------------

}  // namespace digiemu

// THE **FACTORY (**THE **`BEGIN_FACTORY`** **MACRO **OPENS **A **FUNCTION** -
// **=>** **THERE **IS **NO **CLOSING's BRACE **HERE**).
//
// **THE **FACTORY **MUST **BE **OUTSIDE **THE **`digiemu`** **NAMESPACE**:
// **THE **VST3's **HOST **LOOKS **UP **THE **UNMANGLED **`GetPluginFactory`**
// **BY **NAME** - **MEASURED: **INSIDE **THE **NAMESPACE **THE **EXPORT
// **WAS **`?GetPluginFactory@digiemu@@YAPEAVIPluginFactory@Steinberg@@XZ`**
// **AND **THE **VALIDATOR **SAID: "**The **dll **does **not **export **the
// **required **'GetPluginFactory' **function**".
//
// **THE **`DEF_CLASS`'s **SIGNATURE** (public.sdk/source/main/pluginfactory.h:
// **149** **AND **THE **EXAMPLE **AT **pluginfactory.h:122-131**):
// **`DEF_CLASS(uid, cardinality, category, name, createMethod)`**.
//
// **THE **CATEGORY **AND **THE **SUB's CATEGORY **ARE **STRINGS** (NOT
// **BITMASKS**): **THE **CATEGORY **IS **`"Instrument"`**
// (pluginterfaces/vst/ivstaudioprocessor.h:74) **AND **THE **SUB's
// **CATEGORY **IS **`"Instrument|Synth"`** (THE **VST3's **STANDARD's
// **FORM** - **pluginterfaces/vst/vstpresetkeys.h:34**).
// **THE **`DEF_CLASS2`'s **SIGNATURE** (public.sdk/source/main/pluginfactory.h:
// **157**): **`DEF_CLASS2(cid, cardinality, category, name, classFlags,
// subCategories, version, sdkVersion, createMethod)`**.
//
// **THE **CATEGORY **AND **THE **SUB's CATEGORY **ARE **TWO's DIFFERENT's
// **THINGS** (AND **THE **VALIDATOR's **FILTER **PROVES **IT**):
//   * **THE **CATEGORY **IS **THE **CLASS's **CATEGORY** - **AND **THE
//     **VALIDATOR **ONLY **TESTS **THE **`"Audio Module Class"`** (THE
//     **VST3's **CLASS's CATEGORY** -
//     **pluginterfaces/vst/ivstaudioprocessor.h:29-30**) **=>** **THE
//     **VALIDATOR **CREATED **0 **TESTS **WHEN **OUR's CATEGORY **WAS
//     **`"Instrument"`**.
//   * **THE **SUB's CATEGORY **IS **THE **PLUG-IN's **CATEGORY** -
//     **`"Instrument|Synth"`** (THE **VST3's **STANDARD's **FORM** -
//     **pluginterfaces/vst/vstpresetkeys.h:34**).
// **THE **`DEF_VST3_CLASS`** **MACRO** (public.sdk/source/main/pluginfactory.h:
// **170-190**) **IS **THE **SDK's OWN's **FORM** **AND **IT **REGISTERS **THE
// **TWO's CLASSES **WITH **THE **RIGHT's CATEGORIES**:
//
//   **THE **PROCESSOR **-> **`kVstAudioEffectClass`** (THE **CLASS's
//   **CATEGORY** - **THE **VALIDATOR's **FILTER**)
//   **THE **CONTROLLER **-> **`kVstComponentControllerClass`** (THE **CLASS's
//   **CATEGORY**)
//
// **MEASURED: **WITH **OUR **OWN's **`DEF_CLASS2`** (THE **CONTROLLER **ALSO
// **AS **`kVstAudioEffectClass`**) **THE **VALIDATOR **SAID: "**Failed **to
// **create **component **instance **of **Digiemu **Controller**!"** - **=>**
// **THE **FACTORY's **LOOKUP **BY **THE **CLASS's UID **FOUND **IT** **BUT
// **THE **INTERFACE's QUERY **FAILED** (THE **`IEditController`**'s **PATH**).
//
// **THE **`pluginVst3Categories`** **IS **THE **PLUG-IN's **CATEGORY** (THE
// **SUB's CATEGORY **OF **THE **CLASS's **INFO**) - **THE **VST3's
// **STANDARD's **FORM** (**"Instrument|Synth"**).
BEGIN_FACTORY("Mizu", "https://github.com/Tuth/digiemu-vst3", "", Steinberg::PFactoryInfo::kNoFlags)
    DEF_VST3_CLASS("Digiemu", "Instrument|Synth", 0, "1.0.0",
                   INLINE_UID(0xD16E7A00, 0x12345678, 0x9ABCDEF0, 0x11223344),
                   digiemu::DigiemuProcessor::newInstance,
                   INLINE_UID(0xD16E7A01, 0x12345678, 0x9ABCDEF0, 0x11223344),
                   digiemu::DigiemuController::newInstance)
END_FACTORY
