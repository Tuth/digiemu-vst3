// M12d: the firmware .syx, natively - the upstream's dt2/container.py (the
// SysEx transport and the ELE3 container), dt2/elz.py (the sections' LZ
// codec) and emu/extract.py's classify(), digiemu-src 6f2d619.
//
// The cold boot needs two things out of the .syx: the flash (the container
// at SLOT in a 16 MiB image, emu/dspboot.py build_flash) and the MAIN OS
// (section 3, depacked: emu/extract.py's section_3_MAIN_OS.bin). The
// firmware is the user's own file; nothing here writes anywhere.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace cf {
namespace syx {

constexpr uint32_t kFlashSize = 0x1000000;
constexpr uint32_t kSlot = 0x80000;          // the container's place in the flash

// decode_syx: the SysEx messages -> the 8-in-7-decoded byte stream.
bool decode(const std::vector<uint8_t>& file, std::vector<uint8_t>& out, std::string* why);
// container(): the decoded stream from its ELE3 magic on.
bool container(const std::string& path, std::vector<uint8_t>& out, std::string* why);

struct Section { uint32_t id, off, clen, dest; };
bool sections(const std::vector<uint8_t>& c, std::vector<Section>& out, std::string* why);

// elz.depack_section: a packed stream with its [u32 len][u32 sum] header.
bool depack(const uint8_t* stream, size_t n, std::vector<uint8_t>& out, std::string* why);
// extract.classify + the depack: one section's payload as extract writes it.
bool extract(const std::vector<uint8_t>& c, const Section& s, std::vector<uint8_t>& out,
             std::string* why);

// What the cold boot needs: the MAIN OS (section 3) and the 16 MiB flash.
bool mainOs(const std::vector<uint8_t>& c, std::vector<uint8_t>& out, std::string* why);
void flash(const std::vector<uint8_t>& c, std::vector<uint8_t>& out);
// M14: the Digitone DSP's program (section 7, emu/dsplink.find_section7):
// true with `out` filled only when the container has a section 7 whose
// first word (the entry) points into it at 0x40000400. No section 7 or
// any other payload: false, `out` empty (not an error).
bool section7(const std::vector<uint8_t>& c, std::vector<uint8_t>& out);

}  // namespace syx
}  // namespace cf
