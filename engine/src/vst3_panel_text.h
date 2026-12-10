// M12j: the text on the Digitakt's panel, read off its frame - so Load
// samples follows what the firmware itself says ("256 SAMPLES SELECTED",
// "ALL SAMPLES WONT FIT IN POOL / CONTINUE Y/N", "127/256 SAMPLES LOADED",
// "SAMPLE POOL FULL") instead of guessing from a timer.
//
// The popups use two 5-row fonts, a 3-wide and a 4-wide one. A glyph is a
// run of lit columns inside a 5-row band with a blank row above and below
// it; a gap of 3+ blank columns is a space. The glyphs this reader knows
// were measured off the panel's own frames (boot_clean --screens and the
// plugin's DIGIEMU_LOAD_FRAMES) as the firmware drew those messages. The
// fonts draw '0' as 'O' (both) and '5' as 'S' (3-wide): such a glyph next
// to a digit or a '/' reads as the digit.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace digiemu {

// Every text line on the frame (1024 bytes, emu/panel.py layout), top to
// bottom; unknown glyphs read '?'. Only lines of 4+ known characters, the
// '?'s at their ends (a popup's frame) trimmed off.
std::vector<std::string> panelLines(const uint8_t* fb1024);

// "N SAMPLES SELECTED" / "N/M SAMPLES LOADED" and the like: the number(s)
// in front of `tail` ("SAMPLES SELECTED", "SAMPLES LOADED"; the singular
// matches too). -> false: no such line. *b = -1 when there is no "/M".
bool panelCount(const std::vector<std::string>& lines, const char* tail, int* a, int* b);
// a line that contains `what`
bool panelSays(const std::vector<std::string>& lines, const char* what);

}  // namespace digiemu
