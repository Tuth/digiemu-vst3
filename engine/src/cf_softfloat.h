// The firmware's soft-float routines, answered by the host (emu/softfloat.py).
//
// The ColdFire in these machines has no FPU: every float operation is a
// libgcc-style routine of hundreds of instructions. Upstream intercepts the
// seven entry points and returns the host's IEEE-754 answer on the FAST PATH
// only (finite, normal arguments; a finite, normal, non-zero result) and
// lets the firmware's own routine run otherwise, so program state evolves
// identically - only fewer guest instructions are spent. Upstream's sessions
// all run with it on (the snapshots' manifest says 'softfloat': True).
//
// The Digitakt mk1 renders its voices on the main CPU and calls these from
// the render: without the HLE the render took longer than an audio period,
// the main context never ran, and the sequencer's tick (INTC0 source 57,
// level 2) was never delivered - PLAY started the transport and nothing
// played.
//
// The entry points are resolved per image as upstream does (emu/symbols.py,
// the sf_* rules): an anchored search for a byte window whose fixed bytes
// hash to a recorded SHA-256 prefix, which must match exactly once.

#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace cf {

class Core;

struct SoftFloatEntries {
    // 0 = not found in this image (the firmware's routine runs).
    uint32_t mulsf3 = 0, subsf3 = 0, addsf3 = 0, divsf3 = 0;
    uint32_t abssf2 = 0, fixsfsi = 0, cmpsf2 = 0;
    int found() const;
};

// Resolve the entries in `img`, the main OS loaded at `load_addr`.
SoftFloatEntries resolveSoftFloat(const uint8_t* img, size_t len, uint32_t load_addr);

// Hook every resolved entry on `core`. The hook contexts go into `owner`,
// which must outlive the core's hooks (the machine keeps it). -> the number
// hooked; `why` gets a one-line description.
int installSoftFloat(Core& core, const SoftFloatEntries& e,
                     std::vector<std::shared_ptr<void>>& owner, std::string* why = nullptr);

// Hits per routine since install (mul, sub, add, div, abs, fix, cmp) and the
// deferrals to the firmware's own routine.
struct SoftFloatStats {
    uint64_t hits[7] = {0, 0, 0, 0, 0, 0, 0};
    uint64_t deferred = 0;
};
const SoftFloatStats& softFloatStats();

// SHA-256 (exposed for the signature check's self-test).
void sha256(const uint8_t* data, size_t len, uint8_t out[32]);

}  // namespace cf
