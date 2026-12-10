// M12d: the .syx natively (cf_syx.h). Ports dt2/container.py, dt2/elz.py and
// emu/extract.py's classify() line for line.
#include "cf_syx.h"

#include <cstdio>
#include <cstring>

namespace cf {
namespace syx {

static uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

bool decode(const std::vector<uint8_t>& d, std::vector<uint8_t>& out, std::string* why) {
    out.clear();
    size_t i = 0;
    while (i < d.size()) {
        if (d[i] != 0xF0) {
            if (why) *why = "expected F0 at offset " + std::to_string(i);
            return false;
        }
        size_t j = i;
        while (j < d.size() && d[j] != 0xF7) j++;
        if (j >= d.size()) {
            if (why) *why = "a SysEx message without its F7";
            return false;
        }
        const uint8_t* body = d.data() + i + 1;
        const size_t blen = j - (i + 1);
        i = j + 1;
        if (blen != 126) continue;               // the start/end markers
        const uint8_t* payload = body + 9;       // 9-byte header, 116 payload, 1 checksum
        const size_t plen = 116;
        size_t k = 0;
        while (k < plen) {
            const uint8_t ms = payload[k++];
            for (int n = 0; n < 7; n++) {
                if (k >= plen) break;
                out.push_back((uint8_t)(payload[k] | (((ms >> (6 - n)) & 1) ? 0x80 : 0)));
                k++;
            }
        }
    }
    return true;
}

bool container(const std::string& path, std::vector<uint8_t>& out, std::string* why) {
    std::vector<uint8_t> file;
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) {
        if (why) *why = "cannot read SysEx file: " + path;
        return false;
    }
    uint8_t buf[1 << 16];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) file.insert(file.end(), buf, buf + n);
    fclose(f);
    std::vector<uint8_t> dec;
    if (!decode(file, dec, why)) return false;
    static const uint8_t kMagic[4] = {'E', 'L', 'E', '3'};
    for (size_t off = 0; off + 4 <= dec.size(); off++) {
        if (memcmp(dec.data() + off, kMagic, 4) == 0) {
            out.assign(dec.begin() + (ptrdiff_t)off, dec.end());
            return true;
        }
    }
    if (why) *why = "no ELE3 magic; unsupported container";
    return false;
}

bool sections(const std::vector<uint8_t>& c, std::vector<Section>& out, std::string* why) {
    out.clear();
    if (c.size() < 0x20) {
        if (why) *why = "the container is too short";
        return false;
    }
    const uint32_t n = be32(c.data() + 0x1C);
    for (uint32_t k = 0; k < n; k++) {
        const size_t at = 0x20 + 16 * (size_t)k;
        if (at + 16 > c.size()) {
            if (why) *why = "the section table runs past the container";
            return false;
        }
        out.push_back({be32(c.data() + at), be32(c.data() + at + 4), be32(c.data() + at + 8),
                       be32(c.data() + at + 12)});
    }
    return true;
}

namespace {
constexpr uint32_t kBias = 767, kReuse = 2, kFar = 3328;

struct Bits {
    const uint8_t* d;
    size_t p, end;
    uint32_t tag = 0;
    bool eof = false;
    int byte() {
        if (p >= end) { eof = true; return 0; }
        return d[p++];
    }
    int bit() {
        tag = (tag << 1) & 0x1FF;
        if ((tag & 0xFF) == 0) {
            const int b = byte();
            tag = ((uint32_t)b << 1) | 1;
            return b >> 7;
        }
        return (int)(tag >> 8);
    }
    bool gamma(uint32_t* out) {
        uint32_t v = 1;
        for (;;) {
            v = (v << 1) | (uint32_t)bit();
            if (eof) return false;
            if (bit()) { *out = v; return !eof; }
            if (eof) return false;
            if (v > 0x02000000) return false;
        }
    }
};
}  // namespace

bool depack(const uint8_t* stream, size_t n, std::vector<uint8_t>& out, std::string* why) {
    out.clear();
    if (n < 8) {
        if (why) *why = "a packed section without its header";
        return false;
    }
    const uint32_t length = be32(stream);
    Bits s{stream, 8, 8 + (size_t)length};
    if (s.end > n) s.end = n;                    // Python's slice stops at the data
    uint32_t last = 1;
    for (;;) {
        const int lit = s.bit();
        if (s.eof) break;
        if (lit) {
            const int b = s.byte();
            if (s.eof) break;
            out.push_back((uint8_t)b);
            continue;
        }
        uint32_t g;
        if (!s.gamma(&g)) {
            if (why) *why = s.eof ? "the stream ended inside a match" : "gamma overflow";
            return false;
        }
        uint32_t off;
        if (g == kReuse) {
            off = last;
        } else {
            const int b = s.byte();
            if (s.eof) break;
            const uint32_t raw = (g << 8) + (uint32_t)b;
            if (raw == kBias) {
                if (s.p != 8 + (size_t)length) {
                    if (why) *why = "end marker at " + std::to_string(s.p - 8) + " of " +
                                    std::to_string(length) + " stream bytes";
                    return false;
                }
                return true;
            }
            off = raw - kBias;
            last = off;
        }
        const int b1 = s.bit();
        const int b0 = s.bit();
        uint32_t len = (uint32_t)(2 * b1 + b0);
        if (!len) {
            uint32_t gg;
            if (!s.gamma(&gg)) {
                if (why) *why = s.eof ? "the stream ended inside a length" : "gamma overflow";
                return false;
            }
            len = gg + 2;
        }
        if (s.eof) break;
        if (off > kFar) len += 1;
        if (off == 0 || off > out.size()) {
            if (why) *why = "offset " + std::to_string(off) + " outside " +
                            std::to_string(out.size()) + " bytes of output";
            return false;
        }
        for (uint32_t k = 0; k < len + 1; k++) out.push_back(out[out.size() - off]);
    }
    if (why) *why = "the stream ended before its end marker";
    return false;
}

bool extract(const std::vector<uint8_t>& c, const Section& sec, std::vector<uint8_t>& out,
             std::string* why) {
    const size_t lo = sec.off < c.size() ? sec.off : c.size();
    const size_t hi = (size_t)sec.off + sec.clen < c.size() ? (size_t)sec.off + sec.clen : c.size();
    const uint8_t* st = c.data() + lo;
    const size_t n = hi > lo ? hi - lo : 0;
    if (n >= 8) {
        const uint32_t ln = be32(st), sm = be32(st + 4);
        if ((uint64_t)ln + 8 <= n) {
            uint32_t sum = 0;
            for (size_t k = 8; k < 8 + (size_t)ln; k++) sum += st[k];
            if (sum == sm) return depack(st, n, out, why);
        }
        if (sm == 0) {
            out.assign(st + 8, st + n);
            return true;
        }
    }
    out.assign(st, st + n);
    return true;
}

bool mainOs(const std::vector<uint8_t>& c, std::vector<uint8_t>& out, std::string* why) {
    std::vector<Section> secs;
    if (!sections(c, secs, why)) return false;
    for (const Section& s : secs)
        if (s.id == 3) return extract(c, s, out, why);
    if (why) *why = "no section 3 (MAIN OS) in the container";
    return false;
}

bool section7(const std::vector<uint8_t>& c, std::vector<uint8_t>& out) {
    out.clear();
    std::vector<Section> secs;
    if (!sections(c, secs, nullptr)) return false;
    for (const Section& s : secs) {
        if (s.id != 7) continue;
        std::vector<uint8_t> d;
        if (!extract(c, s, d, nullptr) || d.size() < 8) return false;
        const uint32_t entry = be32(d.data());
        const uint32_t load = 0x40000400;
        if (!(load <= entry && (uint64_t)entry < (uint64_t)load + d.size())) return false;
        out.swap(d);
        return true;
    }
    return false;
}

void flash(const std::vector<uint8_t>& c, std::vector<uint8_t>& out) {
    out.assign(kFlashSize, 0);
    const size_t n = c.size() < kFlashSize - kSlot ? c.size() : kFlashSize - kSlot;
    memcpy(out.data() + kSlot, c.data(), n);
}

}  // namespace syx
}  // namespace cf
