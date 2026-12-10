// THE DIAGNOSTIC's MODE: **THE **LIBRARY's **ALWAYS-ON's TRACE's PRINTS
// (THE **eDMA's, **THE **LINK's, **THE **SSI's) **ARE **THE
// **INSTRUMENT's BUSINESS, **NOT **THE **ENGINE's.** **THE **PRODUCTION's
// BUILD **LEAVES **THIS **OFF** - **AND **THE **PRINTS' COST **IS **A
// **MEASURED's PART **OF **THE **DIAGNOSTIC's BUILD's **SLOWDOWN.**
//
// **IT **IS **A **GLOBAL **AND **IT **IS **HONEST **ABOUT **IT:** **THE
// **DIAGNOSTIC's MODE **IS **A **WHOLE-ENGINE's MODE** (THE **HOOKs **AND
// **THE **PRINTS **ARE **IN **DIFFERENT's FILES **AND **CLASSES**), **AND
// **A **THREAD-LOCAL's OR **A **PER-OBJECT's FLAG **WOULD **HAVE **TO **BE
// **THREADED **THROUGH **EVERY **CALL **SITE** - **THE **UPSTREAM's **OWN
// **STAND-INS **WORK **THE **SAME's WAY** (emu/longrun.py's `stand_ins`).
#pragma once

#include <cstdio>
#include <cstdint>

namespace cf {

// THE PROFILE's TIMERS: **THE **MAIN's CPU's RUN **AND **THE **DSP's RUN
// (THE **TWO's emu_start's CALLS**) **+ **THE **emu_start's CALL's COUNT.
// (THE **DIAGNOSTIC's HEADER **IS **THE **RIGHT's PLACE: **THEY **ARE **THE
// **MEASUREMENT's INSTRUMENT** - **AND **THE **PRODUCTION's BUILD **CAN
// **LEAVE **THEM **AT **ZERO**.)
extern double g_svc_ssi, g_svc_tim, g_svc_lnk;
extern double g_svc_main, g_svc_dsp;
extern uint64_t g_emu_starts;

// THE DIAGNOSTIC's PRINT: **A **NO-OP **UNLESS **THE **DIAGNOSTIC's MODE
// **IS **ON.** (THE **PRODUCTION's BUILD **PRINTS **NOTHING**.)
//
// **THE **FLAG **IS **THE **FIRST's ARGUMENT** (THE **PER-INSTANCE's
// **STATE**) - **THE **OLD's GLOBAL **WOULD **HAVE **BEEN **SHARED **BY
// **TWO's PLUGIN's INSTANCES.**
#define DIAG_PRINTF(flag, ...) \
    do { if (flag) printf(__VA_ARGS__); } while (0)

}  // namespace cf
