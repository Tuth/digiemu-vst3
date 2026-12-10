// M12d2: the upstream's emu/semscan.py (and the dt2/coldfire.py disassembly
// it walks with), natively.
//
// `unblock` force-satisfies a semaphore pend only when nothing in this
// emulator would ever post it. semscan decides which semaphores DO have a
// poster that runs here - ordinary task code, or an ISR of a vector this
// build delivers - by finding every write into the RAM vector table, walking
// each handler forward to its rte (and its literal jsr/bsr callees to their
// rts), and classifying every give/give_b call site with a literal `pea`
// semaphore. Those semaphores are never faked.
//
// The walk depends on the disassembler's exact instruction lengths and
// operand text, so the disassembler is the upstream's own: Capstone 5.0.7
// (68040 mode), loaded at run time from capstone.dll the way unicorn.dll is,
// with dt2/coldfire.py's MVS/MVZ/FF1 decodes in front of it.
// tools/semscan_diff.py checks the result against the upstream's on every
// firmware.
#pragma once
#include <cstdint>
#include <set>
#include <string>
#include <vector>

namespace cf {

class Capstone {
public:
    // false + *why: the DLL or one of its entry points is missing.
    static bool load(const std::string& dll, std::string* why);
    static bool loaded();
    struct Insn {
        uint64_t address;
        uint16_t size;
        uint8_t bytes[24];
        std::string mnemonic, op_str;
    };
    // cs_disasm(handle, code, size, address, 0): every instruction up to the
    // first undecodable one, 68040 big-endian, no detail.
    static std::vector<Insn> disasm(const uint8_t* code, size_t size, uint64_t address);
};

// never_fake_semaphores(image, load, modeled_vectors, give, give_b).
std::set<uint32_t> neverFakeSemaphores(const uint8_t* img, size_t n, uint32_t load,
                                       const std::set<int>& modeled_vectors,
                                       uint32_t give, uint32_t give_b);

// The scan's intermediate results as text, for tools/semscan_diff.py:
//   V <site> <handler> <vector>           every confirmed vector write, in order
//   R <vector> <pc> <pc>...               each vector's reachable pcs, ascending
//   C <target> <site> <imm32|None>        every give/give_b call site
std::string semscanDetail(const uint8_t* img, size_t n, uint32_t load, uint32_t give,
                          uint32_t give_b);

}  // namespace cf
