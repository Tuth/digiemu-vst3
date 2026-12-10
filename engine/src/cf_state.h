// THE ENGINE's STATE: **THE **CLOCK **AND **THE **DIAGNOSTIC's COUNTERS -
// **ONE **PER **cf::Machine** (THE **MULTI-INSTANCE's SAFETY).
//
// **WHY **THIS **EXISTS:** **THE **FIRST's EXTRACTION **LEFT **THE
// **CLOCK **AS **TWO's FILE-SCOPE's GLOBALS** (`g_now_ms`,
// `g_main_instructions`) **AND **THE **HARNESS **WAS **THE **ONLY **THING
// **THAT **DEFINED **THEM** - **SO **THE **CLEAN's CLI **COULD **NOT **HAVE
// **LINKED **AT **ALL** (THE **UNRESOLVED's EXTERNAL**). **AND **A **GLOBAL's
// **CLOCK **IS **A **CORRUPTION's WAIT **IN **A **DAW:** **TWO **PLUGIN's
// INSTANCES **SHARE **ONE **PROCESS, **SO **ONE's **CLOCK **WOULD **DRIVE
// **THE **OTHER's **TIMERS** **AND **THE **OTHER's **MIXING's DEADLINE.**
//
// **=> **EVERY **MUTABLE's STATE **LIVES **HERE, **AND **THE **MACHINE
// **OWNS **ONE.** (THE **UPSTREAM's **STAND-INS **WORK **THE **SAME's WAY:
// **emu/longrun.py's `stand_ins` **IS **A **PER-MACHINE's OBJECT**.)
#ifndef CF_STATE_H
#define CF_STATE_H

#include <cstdint>

namespace cf {

struct EngineState {
    // ---- THE GUEST's CLOCK (THE **BEHAVIOUR's **STATE**) ----
    // THE GUEST's TIME **IN **MILLISECONDS** (THE **UPSTREAM's `now_ms`).
    double now_ms = 0.0;
    // THE MAIN's CPU's INSTRUCTION's COUNT.
    uint64_t main_instructions = 0;
    // THE MAIN's CPU's STEP's INDEX.
    uint64_t main_step_index = 0;
    // THE **LAST's SLICE's LENGTH **IN **MAIN's INSTRUCTIONS** (THE
    // DEADLINE-MIX's NUMBER - **THE **ALIGNED's TABLE's COLUMN**).
    uint64_t last_slice = 0;
    // THE **WHICH's SOURCE **WON **THE **MINIMUM**: 0 the timers, 1 the
    // SSI, 2 the render's window.
    uint64_t step_timers = 0;
    uint64_t step_ssi = 0;
    int step_winner = 2;
    // THE SSI's TX's RAISES (THE **COUNTER**).
    uint64_t ssi_tx_raises = 0;
    // THE DSP's RENDER's INDEX.
    uint64_t dsp_render_index = 0;

    // ---- THE DIAGNOSTIC's MODE **AND **ITS **COUNTERS** ----
    // THE **DIAGNOSTIC's MODE **IS **A **WHOLE-ENGINE's MODE** (THE HOOKs
    // AND THE PRINTS ARE IN DIFFERENT's FILES **AND **CLASSES**).
    bool diagnostic_mode = false;
    // THE eDMA's TRACE's COUNTERS (THE **INSTRUMENT's BUSINESS**).
    int trace_ssrt = 0;
    // THE **EVENT's SEQ (THE **ORDER's INSTRUMENT): **A **MONOTONIC's
    // **COUNTER **OVER **THE **TWO's CORES's EVENTS (THE **PA4's EDGE **AND
    // **THE **CHANNEL-47's TRANSFER) - **THE **TIMESTAMPS **ARE **QUANTIZED
    // **BY **THE **STEP's BOUNDARY **AND **CANNOT **ORDER **THE **EVENTS
    // **WITHIN **ONE's STEP.
    uint64_t event_seq = 0;
    int trace_force = 0;
    // THE v191's WINDOW: THE PER-PC's HIT's COUNTS BETWEEN THE HANDLER's
    // ENTRY **AND **ITS **RTE**.
    bool win191_open = false;
    uint64_t win191_pc[8] = {0};
    uint64_t win191_hits = 0;
    // THE TIMERS's INSTRUMENT's COUNTERS (THE **PER-CHANNEL's **STATE**).
    uint64_t tsvc = 0;
    uint64_t traised = 0;
    uint64_t tdue[4] = {0};
    uint64_t tipl[4] = {0};
    uint64_t thold[4] = {0};
    uint64_t tipl_at_service[8] = {0};

    // THE v191's RESOLVED's ADDRESSES (THE **THE **UPSTREAM's **THREE's
    // **ENTRY's POINTS** - **THE **RESOLVE **IS **PER-INSTANCE**).
    uint32_t v191_entry = 0;
    uint32_t v191_call1 = 0;
    uint32_t v191_call2 = 0;
    uint32_t v191_rte = 0;

    // THE OWNER: **THE **cf::Machine's POINTER** (THE **RAISE's THUNK's
    // CONTEXT** - **THE **HOOK **IS **A **PLAIN **FUNCTION's POINTER, **SO
    // **THE **CONTEXT **COMES **HERE**).
    void* owner = nullptr;

    // THE **emu_start's PER-CALL's COST (THE **M3's MEASUREMENT**): **THE
    // **TIME **INSIDE **THE **CALL **AND **THE **CALL's COUNT** - **THE
    // **SLOPE **IS **THE **PER-CALL's FIXED's OVERHEAD.**
    uint64_t emu_in_us = 0;
    uint64_t emu_calls = 0;
    // THE **TWO's CORES **SEPARATELY** (THE **SLOPE **IS **THE **PER-CALL's
    // **FIXED's OVERHEAD**: **THE **MAIN's CORE **RUNS **~965's
    // **INSTRUCTIONS **PER **CALL**, **THE **DSP's CORE **UP **TO
    // **2,000,000's**).
    uint64_t main_emu_us = 0, main_emu_calls = 0, main_emu_ins = 0;
    uint64_t dsp_emu_us = 0, dsp_emu_calls = 0, dsp_emu_ins = 0;

    // ---- THE PROFILE's TIMERS (THE **MEASUREMENT's INSTRUMENT**) ----
    double svc_ssi = 0.0, svc_tim = 0.0, svc_lnk = 0.0;
    double svc_main = 0.0, svc_dsp = 0.0;
    uint64_t emu_starts = 0;
    // THE **SPEED's OPTIONS (THE **M5's LEVER** - **WHAT **WAS **ASKED
    // **FOR**).
    uint32_t speed_options = 0;
    // THE **RENDER's COST (THE **DSP's **INSTRUCTIONS's COUNT** - **THE
    // **UPSTREAM's **SAYS "**ABOUT **HALF **A **BLOCK**"**).
    uint64_t dsp_render_ins = 0;
    // THE **BLOCK's REPORT (THE **INSTRUMENT**): **THE **LEFT **THAT **WAS
    // **SET **AND **THE **BLOCKS **THE **HOOK **REPORTED** - **THE **TWO's
    // **DIFFERENCE **IS **THE **HOOK's UNIT's **ANSWER**.
    bool diag_budget_report = false;
    int64_t diag_budget_left = 0;
    int64_t diag_budget_blocks = 0;
};

}  // namespace cf

#endif  // CF_STATE_H
