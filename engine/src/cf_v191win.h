// THE v191's WINDOW: **THE **PER-PC's HIT's COUNTS **BETWEEN **THE
// **HANDLER's ENTRY **AND **ITS **RTE**.
//
// **THE **COUNTERS **LIVE **IN **THE **cf::EngineState** (THE
// **PER-INSTANCE's STATE** - **ONE **PER **cf::Machine**). **THE **OLD's
// **FILE-SCOPE's GLOBALS **WERE **A **MULTI-INSTANCE's HAZARD** (THE
// **HARNESS's **ANONYMOUS's NAMESPACE **IS **WHY **THE **DEFINITIONS
// **USED **TO **LIVE **IN **A **HEADER**).
#pragma once
#include <cstdint>

namespace cf {

// THE EIGHT's PCs: **THE **TWO's HOT's LOOPS **AND **THE **MIX's TWO, **WITH
// **THEIR's NEIGHBOURS**.
extern uint32_t k_win191_pcs[8];

}  // namespace cf
