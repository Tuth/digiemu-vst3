// M12j: the panel's text (vst3_panel_text.h).
#include "vst3_panel_text.h"

#include <cctype>
#include <cstdlib>
#include <cstring>

namespace digiemu {
namespace {

constexpr int kW = 128, kH = 64;

// (width | the columns' 5 bits each, column i at bit 3 + 5 i) -> the glyph.
// Measured off the Digitakt OS 1.53's own frames (see the header).
struct Glyph { uint64_t key; char ch; };
const Glyph kGlyphs[] = {
    {0x64c3ull, '/'},
    {0x3a3174ull, 'O'},
    {0x21f93ull, '1'},
    {0x2f5ebull, '2'},
    {0x4ab5ccull, '2'},
    {0x3f5abull, '3'},
    {0x2ab58cull, '3'},
    {0x7c843cull, '4'},
    {0x26b5bcull, '5'},
    {0x3b5fbull, '6'},
    {0x26b574ull, '6'},
    {0xcb90cull, '7'},
    {0x2ab554ull, '8'},
    {0x3ab514ull, '9'},
    {0x550bull, '?'},
    {0x3e5fbull, 'A'},
    {0x78a5f4ull, 'A'},
    {0x371fbull, 'C'},
    {0x2a3174ull, 'C'},
    {0x1d1fbull, 'D'},
    {0x3a31fcull, 'D'},
    {0x2b5fbull, 'E'},
    {0x46b5fcull, 'E'},
    {0xa5fbull, 'F'},
    {0x4a5fcull, 'F'},
    {0x3b173ull, 'G'},
    {0x23f8bull, 'I'},
    {0x210fbull, 'L'},
    {0x3e2fbull, 'M'},
    {0xf8882fdull, 'M'},
    {0x3c1fbull, 'N'},
    {0x3f1fbull, 'O'},
    {0xe5fbull, 'P'},
    {0x1929fcull, 'P'},
    {0x365fbull, 'R'},
    {0x3b5bbull, 'S'},
    {0x26b594ull, 'S'},
    {0x3f0bull, 'T'},
    {0x3f0fbull, 'U'},
    {0x3e107cull, 'U'},
    {0x3e8fbull, 'W'},
    {0x3f4bbull, 'Y'},
};

bool lit(const uint8_t* fb, int x, int y) {
    if (x < 0 || x >= kW || y < 0 || y >= kH) return false;
    const int page = 7 - y / 8, n = y % 8;
    return (fb[page + 8 * x] >> n) & 1;
}

char glyphOf(uint64_t key) {
    for (const Glyph& g : kGlyphs) if (g.key == key) return g.ch;
    return '?';
}

std::string trimmed(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && (s[a] == '?' || s[a] == ' ')) a++;
    while (b > a && (s[b - 1] == '?' || s[b - 1] == ' ')) b--;
    return s.substr(a, b - a);
}

// "SAMPLES" -> "SAMPLE": one form for the singular and the plural
std::string folded(std::string s) {
    for (size_t at = 0; (at = s.find("SAMPLES", at)) != std::string::npos;) s.erase(at + 6, 1);
    return s;
}

}  // namespace

std::vector<std::string> panelLines(const uint8_t* fb) {
    std::vector<std::string> out;
    for (int y = 0; y + 5 <= kH; y++) {
        std::string line;
        int gap = 99, known = 0;
        for (int x = 0; x < kW;) {
            auto col = [&](int cx) {
                uint32_t c = 0;
                for (int r = 0; r < 5; r++) c |= (uint32_t)lit(fb, cx, y + r) << r;
                return c;
            };
            if (!col(x)) { gap++; x++; continue; }
            uint64_t key = 0;
            int w = 0;
            bool banded = true;
            while (x < kW && col(x)) {
                if (lit(fb, x, y - 1) || lit(fb, x, y + 5)) banded = false;
                if (w < 11) key |= (uint64_t)col(x) << (3 + 5 * w);
                w++;
                x++;
            }
            const char ch = banded && w <= 7 ? glyphOf(key | (uint64_t)w) : '?';
            if (gap >= 3 && !line.empty()) line += ' ';
            line += ch;
            known += ch != '?';
            gap = 0;
        }
        // the fonts draw '0' as 'O' (both) and '5' as 'S' (the 3-wide one):
        // next to a digit or a '/', they are the digits ("3O4" -> "304")
        auto numeric = [&](size_t i) {
            return i < line.size() && (isdigit((unsigned char)line[i]) || line[i] == '/');
        };
        for (bool again = true; again;) {
            again = false;
            for (size_t i = 0; i < line.size(); i++) {
                if (line[i] != 'O' && line[i] != 'S') continue;
                if ((i > 0 && numeric(i - 1)) || numeric(i + 1)) {
                    line[i] = line[i] == 'O' ? '0' : '5';
                    again = true;
                }
            }
        }
        line = trimmed(line);
        if (known >= 4 && line.size() >= 4 && line.find('?') == std::string::npos) out.push_back(line);
    }
    return out;
}

bool panelCount(const std::vector<std::string>& lines, const char* tail, int* a, int* b) {
    const std::string t = " " + folded(tail);
    for (const std::string& raw : lines) {
        const std::string s = folded(raw);
        const size_t at = s.find(t);
        if (at == std::string::npos || at + t.size() != s.size()) continue;
        // the number(s) right before it: N or N/M
        size_t st = at;
        while (st > 0 && (isdigit((unsigned char)s[st - 1]) || s[st - 1] == '/')) st--;
        const std::string num = s.substr(st, at - st);
        if (num.empty() || !isdigit((unsigned char)num[0])) continue;
        const size_t sl = num.find('/');
        *a = atoi(num.c_str());
        *b = sl == std::string::npos ? -1 : atoi(num.c_str() + sl + 1);
        return true;
    }
    return false;
}

bool panelSays(const std::vector<std::string>& lines, const char* what) {
    for (const std::string& s : lines)
        if (s.find(what) != std::string::npos) return true;
    return false;
}

}  // namespace digiemu
