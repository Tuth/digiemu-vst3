// M12c: the ekFS writer - see cf_ekfs.h. Every routine names the upstream
// function it ports (emu/ekfsformat.py, emu/samples.py at 6f2d619).
#include "cf_ekfs.h"

#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

#include "cf_esdhc.h"

namespace cf {
namespace ekfs {

namespace {

uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
uint16_t be16(const uint8_t* p) { return (uint16_t)((p[0] << 8) | p[1]); }
void putBe32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
void putBe16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
uint32_t le32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
uint16_t le16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }

std::string fmt(const char* f, ...) {
    char b[512];
    va_list ap;
    va_start(ap, f);
    vsnprintf(b, sizeof b, f, ap);
    va_end(ap);
    return b;
}

bool fail(std::string* why, const std::string& s) {
    if (why) *why = s;
    return false;
}

uint32_t rot(uint32_t x, int k) { return (x << k) | (x >> (32 - k)); }

// _bit / _set_bit: object n is bit n & 31 of the big-endian word n >> 5
bool bitOf(const std::vector<uint8_t>& raw, uint32_t n) {
    const size_t w = (size_t)(n >> 5) * 4;
    if (w + 4 > raw.size()) return false;
    return (be32(raw.data() + w) >> (n & 31)) & 1;
}
void setBit(std::vector<uint8_t>& raw, uint32_t n) {
    const size_t w = (size_t)(n >> 5) * 4;
    if (w + 4 > raw.size()) return;
    putBe32(raw.data() + w, be32(raw.data() + w) | (1u << (n & 31)));
}

int popcount8(uint8_t v) {
    int c = 0;
    while (v) { c += v & 1; v >>= 1; }
    return c;
}

// the firmware's '.' / '..' name keys (ekfsformat.DOT_KEYS)
uint32_t nameKey(const std::string& name) {
    if (name == ".") return 0x2E00534F;
    if (name == "..") return 0x2E2E0053;
    uint8_t k[4] = {0, 0, 0, 0};
    for (size_t i = 0; i < 4 && i < name.size(); i++) k[i] = (uint8_t)name[i];
    return be32(k);
}

// physical(): the physical block holding `logical`, or -1
int64_t physical(const uint8_t* inode, uint32_t logical) {
    for (const Fs::Extent& e : Fs::extents(inode))
        if (e.first <= logical && (uint64_t)logical < (uint64_t)e.first + e.count)
            return (int64_t)e.phys + (logical - e.first);
    return -1;
}

// build_indexes: three blocks, hash / name / inode, replaying FUN_400cd04c's
// insertion one entry at a time (the name compare is not transitive).
bool buildIndexes(const std::vector<Fs::Entry>& entries, std::vector<std::vector<uint8_t>>& out,
                  std::string* why) {
    if (entries.size() > kMaxDirEntries)
        return fail(why, fmt("%zu entries; the firmware allows %u per directory", entries.size(),
                             kMaxDirEntries));
    struct KL { uint32_t key, loc; };
    struct NL { uint32_t key, loc; std::string name; uint8_t type; };
    std::vector<KL> by_hash, by_inode;
    std::vector<NL> by_name;
    for (const Fs::Entry& e : entries) {
        const uint32_t h = dxHackHash(e.name);
        size_t i = 0;
        while (i < by_hash.size() && by_hash[i].key <= h) i++;
        by_hash.insert(by_hash.begin() + i, KL{h, e.loc});

        i = by_name.size() < 2 ? 0 : 2;
        while (i < by_name.size()) {
            const NL& x = by_name[i];
            if (x.type != kTypeDir) {
                if (e.type == kTypeDir) break;          // directories go before files
            } else if (e.type != kTypeDir) {
                i++;                                    // a file goes after directories
                continue;
            }
            if (natcmp(x.name, e.name) > 0) break;
            i++;
        }
        by_name.insert(by_name.begin() + i, NL{nameKey(e.name), e.loc, e.name, e.type});

        i = 0;
        while (i < by_inode.size() && by_inode[i].key <= e.ino) i++;
        by_inode.insert(by_inode.begin() + i, KL{e.ino, e.loc});
    }
    out.assign(3, std::vector<uint8_t>(kBlockBytes, 0));
    auto emit = [](std::vector<uint8_t>& buf, size_t n, size_t k, uint32_t key, uint32_t loc) {
        putBe16(buf.data(), (uint16_t)n);
        putBe32(buf.data() + 8 + 8 * k, key);
        putBe32(buf.data() + 8 + 8 * k + 4, loc);
    };
    for (size_t k = 0; k < by_hash.size(); k++) emit(out[0], by_hash.size(), k, by_hash[k].key, by_hash[k].loc);
    for (size_t k = 0; k < by_name.size(); k++) emit(out[1], by_name.size(), k, by_name[k].key, by_name[k].loc);
    for (size_t k = 0; k < by_inode.size(); k++) emit(out[2], by_inode.size(), k, by_inode[k].key, by_inode[k].loc);
    return true;
}

bool readFile(const std::string& path, std::vector<uint8_t>& out, std::string* why) {
    FILE* f = nullptr;
#ifdef _WIN32
    const int n = MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, nullptr, 0);
    std::wstring w(n > 0 ? (size_t)n : 1, L'\0');
    if (n > 0) MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, &w[0], n);
    f = _wfopen(w.c_str(), L"rb");
#else
    f = fopen(path.c_str(), "rb");
#endif
    if (!f) return fail(why, strerror(errno));
    out.clear();
    uint8_t buf[1 << 16];
    size_t k;
    while ((k = fread(buf, 1, sizeof buf, f)) > 0) out.insert(out.end(), buf, buf + k);
    const bool bad = ferror(f) != 0;
    fclose(f);
    if (bad) return fail(why, strerror(EIO));
    return true;
}

}  // namespace

// ------------------------------------------------------------------- disks

void CardDisk::read(uint64_t off, uint8_t* out, size_t n) { card.readBytes(off, out, n); }
void CardDisk::write(uint64_t off, const uint8_t* p, size_t n) {
    card.writeData(25, (uint32_t)(off / kSector), p, n);     // WRITE_MULTIPLE_BLOCK
}

// ---------------------------------------------------------------- checksum

uint32_t hash(const uint8_t* p, size_t n, uint32_t seed) {
    // ekfs_hash: lookup3 hashbig; the length is not folded into the seed
    uint32_t a, b, c;
    a = b = c = 0xDEADBEEFu + seed;
    size_t i = 0;
    while (n - i > 12) {
        a += be32(p + i); b += be32(p + i + 4); c += be32(p + i + 8);
        a -= c; a ^= rot(c, 4);  c += b;
        b -= a; b ^= rot(a, 6);  a += c;
        c -= b; c ^= rot(b, 8);  b += a;
        a -= c; a ^= rot(c, 16); c += b;
        b -= a; b ^= rot(a, 19); a += c;
        c -= b; c ^= rot(b, 4);  b += a;
        i += 12;
    }
    const size_t left = n - i;
    if (left == 0) return c;
    // the tail, zero-padded: the masks of _TAIL only cut padding, so adding
    // the padded words is the same sum
    uint8_t pad[12] = {};
    memcpy(pad, p + i, left);
    a += be32(pad); b += be32(pad + 4); c += be32(pad + 8);
    c ^= b; c -= rot(b, 14);
    a ^= c; a -= rot(c, 11);
    b ^= a; b -= rot(a, 25);
    c ^= b; c -= rot(b, 16);
    a ^= c; a -= rot(c, 4);
    b ^= a; b -= rot(a, 14);
    c ^= b; c -= rot(b, 24);
    return c;
}

uint32_t dxHackHash(const std::string& name) {
    uint32_t h0 = 0x12A3FE2D, h1 = 0x37ABE8F9;
    for (unsigned char ch : name) {
        uint32_t h = h1 + (h0 ^ (uint32_t)((uint64_t)ch * 0x6D22F5u));
        if (h & 0x80000000u) h += 0x80000001u;
        h1 = h0;
        h0 = h;
    }
    return h0 << 1;
}

int natcmp(const std::string& as, const std::string& bs) {
    const unsigned char* a = (const unsigned char*)as.data();
    const unsigned char* b = (const unsigned char*)bs.data();
    const size_t na = as.size(), nb = bs.size();
    auto up = [](int c) { return (c >= 0x61 && c <= 0x7A) ? c - 0x20 : c; };
    auto sgn = [](int c) { return c >= 128 ? c - 256 : c; };
    auto dig = [](int c) { return c >= 0x30 && c <= 0x39; };
    size_t i = 0, j = 0;
    for (;;) {
        if (i >= na) return j < nb ? -1 : 0;
        if (j >= nb) return 1;
        const int ca = a[i], cb = b[j];
        if (dig(ca) && dig(cb)) {
            const size_t i0 = i, j0 = j;
            while (i < na && a[i] == 0x30) i++;
            while (j < nb && b[j] == 0x30) j++;
            const size_t za = i - i0, zb = j - j0;
            size_t ie = i, je = j;
            while (ie < na && dig(a[ie])) ie++;
            while (je < nb && dig(b[je])) je++;
            if ((ie - i) != (je - j)) return (ie - i) > (je - j) ? 1 : -1;
            while (i < ie) {
                if (a[i] != b[j]) return a[i] < b[j] ? -1 : 1;
                i++;
                j++;
            }
            if (za != zb) return za > zb ? 1 : -1;
            i++;            // the quirk: the byte after a number is never read
            j++;
            continue;
        }
        const int ua = sgn(up(ca)), ub = sgn(up(cb));
        if (ua != ub) return ua < ub ? -1 : 1;
        i++;
        j++;
    }
}

// ----------------------------------------------------------------- samples

bool wavInfo(const uint8_t* data, size_t n, WavInfo* out, std::string* why) {
    if (n < 12 || memcmp(data, "RIFF", 4) != 0 || memcmp(data + 8, "WAVE", 4) != 0)
        return fail(why, "not a RIFF/WAVE file");
    const uint8_t* fmtp = nullptr;
    size_t fmtn = 0;
    const uint8_t* pcm = nullptr;
    size_t pcmn = 0;
    bool have_fmt = false, have_pcm = false;
    uint64_t o = 12;
    while (o + 8 <= n) {
        const uint32_t size = le32(data + o + 4);
        const uint64_t b0 = o + 8;
        const uint64_t b1 = std::min<uint64_t>(b0 + size, n);   // a slice clips
        if (memcmp(data + o, "fmt ", 4) == 0) { fmtp = data + b0; fmtn = (size_t)(b1 - b0); have_fmt = true; }
        else if (memcmp(data + o, "data", 4) == 0) { pcm = data + b0; pcmn = (size_t)(b1 - b0); have_pcm = true; }
        o += 8 + (uint64_t)size + (size & 1);
    }
    if (!have_fmt || !have_pcm) return fail(why, "WAV has no fmt or data chunk");
    if (fmtn < 16) return fail(why, fmt("WAV fmt chunk is %zu bytes, not 16", fmtn));
    WavInfo w;
    w.tag = le16(fmtp);
    w.channels = le16(fmtp + 2);
    w.rate = le32(fmtp + 4);
    w.bits = le16(fmtp + 14);
    if (w.tag == 0xFFFE && fmtn >= 26) w.tag = le16(fmtp + 24);
    if ((w.tag != 1 && w.tag != 3) || w.channels < 1)
        return fail(why, fmt("unsupported WAV format tag %u, %u channel(s)", w.tag, w.channels));
    if ((w.tag == 3 && w.bits != 32) ||
        (w.tag == 1 && w.bits != 8 && w.bits != 16 && w.bits != 24 && w.bits != 32))
        return fail(why, fmt("unsupported %u-bit %s WAV", w.bits, w.tag == 3 ? "float" : "integer"));
    w.frames = pcmn / ((uint64_t)(w.bits / 8) * w.channels);
    if (w.frames * 2 > kMaxSamplePcm)
        return fail(why, fmt("%llu bytes of PCM; the loader takes at most %u",
                             (unsigned long long)(w.frames * 2), kMaxSamplePcm));
    w.pcm = pcm;
    w.pcm_len = pcmn;
    *out = w;
    return true;
}

bool wavToSample(const uint8_t* data, size_t n, std::vector<uint8_t>& out, uint32_t* rate,
                 uint64_t* frames, std::string* why) {
    WavInfo w;
    if (!wavInfo(data, n, &w, why)) return false;
    const size_t width = w.bits / 8;
    const size_t frame = width * w.channels;
    out.assign(kSampleHeader + (size_t)w.frames * 2 + kSampleTrailer, 0);
    uint8_t* pcm_out = out.data() + kSampleHeader;
    for (uint64_t i = 0; i < w.frames; i++) {
        double acc = 0.0;
        const size_t base = (size_t)i * frame;
        for (size_t ch = 0; ch < w.channels; ch++) {
            const uint8_t* p = w.pcm + base + ch * width;
            double v;
            if (w.tag == 3) {
                float f;
                const uint32_t u = le32(p);
                memcpy(&f, &u, 4);
                v = f;
            } else if (width == 1) {
                v = ((int)p[0] - 128) / 128.0;
            } else if (width == 2) {
                v = (int16_t)le16(p) / 32768.0;
            } else if (width == 3) {
                int32_t x = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16));
                if (x & 0x800000) x -= 0x1000000;
                v = x / 8388608.0;
            } else {
                v = (int32_t)le32(p) / 2147483648.0;
            }
            acc += v;
        }
        const double x = acc / w.channels * 32767.0;
        if (!std::isfinite(x))   // the upstream's round() raises here (see cf_ekfs.h)
            return fail(why, "a sample value is not a finite number");
        const double r = std::nearbyint(x);      // round half to even, as Python's round()
        const int s = r > 32767.0 ? 32767 : (r < -32768.0 ? -32768 : (int)r);
        pcm_out[2 * i] = (uint8_t)((uint16_t)s >> 8);
        pcm_out[2 * i + 1] = (uint8_t)s;
    }
    putBe32(out.data() + 0x04, (uint32_t)(w.frames * 2));
    putBe32(out.data() + 0x08, w.rate);
    putBe32(out.data() + 0x0C, 0);
    putBe32(out.data() + 0x10, 0);
    out[0x14] = 0x7F;
    if (rate) *rate = w.rate;
    if (frames) *frames = w.frames;
    return true;
}

namespace {

// ntpath.basename
std::string baseName(const std::string& path) {
    const size_t k = path.find_last_of("/\\");
    if (k != std::string::npos) return path.substr(k + 1);
    if (path.size() >= 2 && path[1] == ':') return path.substr(2);
    return path;
}

// genericpath._splitext on a base name: the extension starts at the last
// dot, unless everything before that dot is dots.
void splitExt(const std::string& base, std::string& stem, std::string& ext) {
    const size_t dot = base.rfind('.');
    stem = base;
    ext.clear();
    if (dot == std::string::npos) return;
    for (size_t i = 0; i < dot; i++)
        if (base[i] != '.') {
            stem = base.substr(0, dot);
            ext = base.substr(dot);
            return;
        }
}

}  // namespace

std::string sampleName(const std::string& path) {
    const std::string base = baseName(path);
    std::string stem, ext;
    splitExt(base, stem, ext);
    std::string low = ext;
    for (char& c : low) if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
    return (low == ".wav" || low == ".wave") ? stem : base;
}

std::string cardName(const std::string& path) {
    // every code point: printable ASCII but '/' stays, anything else is '_'
    const std::string stem = sampleName(path);
    std::string name;
    for (size_t i = 0; i < stem.size();) {
        const unsigned char c = (unsigned char)stem[i];
        size_t len = 1;
        if (c >= 0xC0 && c < 0xE0) len = 2;
        else if (c >= 0xE0 && c < 0xF0) len = 3;
        else if (c >= 0xF0 && c < 0xF8) len = 4;
        bool valid = i + len <= stem.size();
        for (size_t k = 1; valid && k < len; k++)
            if (((unsigned char)stem[i + k] & 0xC0) != 0x80) valid = false;
        if (!valid) len = 1;
        name += (len == 1 && c >= 0x20 && c <= 0x7E && c != '/') ? (char)c : '_';
        i += len;
    }
    // .strip()[:NAME_MAX].rstrip() - only ' ' is whitespace by now
    size_t a = 0, b = name.size();
    while (a < b && name[a] == ' ') a++;
    while (b > a && name[b - 1] == ' ') b--;
    name = name.substr(a, b - a).substr(0, kNameMax);
    while (!name.empty() && name.back() == ' ') name.pop_back();
    return (name.empty() || name == "." || name == "..") ? std::string("sample") : name;
}

// -------------------------------------------------------------- filesystem

bool Fs::open(Disk& d, uint32_t base, std::string* why) {
    d_ = &d;
    base_ = base;
    d.read((uint64_t)base * kSector, sb_, kSector);
    if (memcmp(sb_, "ekFS", 4) != 0) return fail(why, fmt("no ekFS superblock at sector 0x%x", base));
    bitmap_bytes_ = be32(sb_ + 0x08);
    inode_count_ = be32(sb_ + 0x0C);
    block_count_ = be32(sb_ + 0x10);
    inode_bitmap_off_ = be32(sb_ + 0x14);
    block_bitmap_off_ = be32(sb_ + 0x18);
    inode_table_off_ = be32(sb_ + 0x1C);
    data_off_ = be32(sb_ + 0x20);
    return true;
}

void Fs::sectors(uint64_t sector, uint32_t n, std::vector<uint8_t>& out) {
    out.assign((size_t)n * kSector, 0);
    d_->read(sector * kSector, out.data(), out.size());
}

// put_sectors - the sectors whose bytes change (the rest already read so)
void Fs::putSectors(uint64_t sector, const uint8_t* p, size_t n) {
    uint8_t cur[kSector];
    for (size_t k = 0; k < n / kSector; k++) {
        d_->read((sector + k) * kSector, cur, kSector);
        if (memcmp(cur, p + k * kSector, kSector) != 0)
            d_->write((sector + k) * kSector, p + k * kSector, kSector);
    }
}

std::vector<uint8_t> Fs::bitmap(bool inode_bitmap) {
    std::vector<uint8_t> raw;
    sectors((uint64_t)base_ + (inode_bitmap ? inode_bitmap_off_ : block_bitmap_off_),
            bitmap_bytes_ / kSector, raw);
    return raw;
}

void Fs::putBitmap(bool inode_bitmap, const std::vector<uint8_t>& raw) {
    putSectors((uint64_t)base_ + (inode_bitmap ? inode_bitmap_off_ : block_bitmap_off_),
               raw.data(), raw.size());
}

uint64_t Fs::used(bool inode_bitmap) {
    uint64_t n = 0;
    for (uint8_t v : bitmap(inode_bitmap)) n += popcount8(v);
    return n;
}

bool Fs::allocInode(uint32_t* out) {
    std::vector<uint8_t> raw = bitmap(true);
    for (uint32_t n = 2; n < inode_count_; n++) {
        if (!bitOf(raw, n)) {
            setBit(raw, n);
            putBitmap(true, raw);
            *out = n;
            return true;
        }
    }
    return false;
}

bool Fs::allocBlocks(uint32_t count, std::vector<std::pair<uint32_t, uint32_t>>& runs,
                     std::string* why) {
    std::vector<uint8_t> raw = bitmap(false);
    runs.clear();
    uint32_t need = count, n = 0;
    while (need && n < block_count_) {
        if (bitOf(raw, n)) { n++; continue; }
        const uint32_t start = n;
        uint32_t run = 0;
        while (run < need && n < block_count_ && !bitOf(raw, n)) {
            setBit(raw, n);
            n++;
            run++;
        }
        runs.push_back({start, run});
        need -= run;
    }
    if (need) return fail(why, fmt("no room: %u blocks short", need));
    putBitmap(false, raw);
    return true;
}

std::vector<uint8_t> Fs::inode(uint32_t n) {
    const uint64_t sector = (uint64_t)base_ + inode_table_off_ + (uint64_t)(n / kInodesPerChunk) * kChunkSectors;
    std::vector<uint8_t> raw(kInodeSize, 0);
    d_->read(sector * kSector + (uint64_t)(n % kInodesPerChunk) * kInodeSize, raw.data(), kInodeSize);
    return raw;
}

void Fs::putInode(uint32_t n, const std::vector<uint8_t>& raw) {
    const uint64_t sector = (uint64_t)base_ + inode_table_off_ + (uint64_t)(n / kInodesPerChunk) * kChunkSectors;
    const uint64_t at = sector * kSector + (uint64_t)(n % kInodesPerChunk) * kInodeSize;
    uint8_t s[kSector];
    d_->read(at / kSector * kSector, s, kSector);
    memcpy(s + at % kSector, raw.data(), kInodeSize);
    putSectors(at / kSector, s, kSector);
}

std::vector<Fs::Extent> Fs::extents(const uint8_t* raw) {
    std::vector<Extent> out;
    const uint32_t n = std::min<uint32_t>(be16(raw + 0x1E), kMaxInlineExtents);
    for (uint32_t i = 0; i < n; i++) {
        const uint8_t* e = raw + 0x20 + i * 12;
        out.push_back({be32(e), be32(e + 4), be32(e + 8)});
    }
    return out;
}

uint32_t Fs::nextSerial() {
    uint32_t best = 0;
    const std::vector<uint8_t> raw = bitmap(true);
    const uint32_t hi = std::min<uint32_t>(inode_count_, 4096);
    std::map<uint32_t, std::vector<uint8_t>> chunks;    // read each chunk once
    for (uint32_t n = 2; n < hi; n++) {
        if (!bitOf(raw, n)) continue;
        const uint32_t c = n / kInodesPerChunk;
        auto it = chunks.find(c);
        if (it == chunks.end()) {
            std::vector<uint8_t> buf;
            sectors((uint64_t)base_ + inode_table_off_ + (uint64_t)c * kChunkSectors, kChunkSectors, buf);
            it = chunks.emplace(c, std::move(buf)).first;
        }
        const uint32_t serial = be32(it->second.data() + (n % kInodesPerChunk) * kInodeSize + 0x10);
        if (serial > best) best = serial;
    }
    return best + 1;
}

std::vector<uint8_t> Fs::block(uint32_t n) {
    std::vector<uint8_t> buf;
    sectors((uint64_t)base_ + data_off_ + (uint64_t)n * kChunkSectors, kChunkSectors, buf);
    return buf;
}

void Fs::putBlock(uint32_t n, const uint8_t* data) {
    putSectors((uint64_t)base_ + data_off_ + (uint64_t)n * kChunkSectors, data, kBlockBytes);
}

std::vector<Fs::Rec> Fs::parseDir(const std::vector<uint8_t>& buf) {
    std::vector<Rec> out;
    size_t o = 0;
    while (o + 8 <= buf.size()) {
        const uint32_t ino = be32(buf.data() + o);
        const uint32_t rec = be16(buf.data() + o + 4);
        const uint32_t nlen = buf[o + 6];
        const uint8_t typ = buf[o + 7];
        if (rec < 8 || o + rec > buf.size()) break;
        const size_t ne = std::min(buf.size(), o + 8 + nlen);
        out.push_back({(uint32_t)o, rec, ino, std::string((const char*)buf.data() + o + 8, ne - (o + 8)), typ});
        o += rec;
    }
    return out;
}

bool Fs::dirEntries(uint32_t dir, std::vector<Entry>& out, std::string* why) {
    const std::vector<uint8_t> raw = inode(dir);
    if (raw[0] != kTypeDir) return fail(why, fmt("inode %u is not a directory", dir));
    const uint32_t size = be32(raw.data() + 4);
    out.clear();
    const uint32_t nlb = std::max<uint32_t>(1, size / kBlockBytes);
    for (uint32_t lb = 0; lb < nlb; lb++) {
        const int64_t phys = physical(raw.data(), lb);
        if (phys < 0) return fail(why, fmt("inode %u: no block for logical %u", dir, lb));
        for (const Rec& r : parseDir(block((uint32_t)phys)))
            if (r.ino) out.push_back({(lb << kLogBlockShift) | r.off, r.ino, r.name, r.type});
    }
    return true;
}

bool Fs::rebuildIndexes(uint32_t dir, std::string* why) {
    const std::vector<uint8_t> raw = inode(dir);
    int64_t blocks[3];
    for (int k = 0; k < 3; k++) {
        blocks[k] = physical(raw.data(), 0x20000u + k);
        if (blocks[k] < 0) return fail(why, fmt("inode %u has no index extent at logical 0x%x", dir, 0x20000u + k));
    }
    std::vector<Entry> entries;
    if (!dirEntries(dir, entries, why)) return false;
    std::vector<std::vector<uint8_t>> idx;
    if (!buildIndexes(entries, idx, why)) return false;
    for (int k = 0; k < 3; k++) putBlock((uint32_t)blocks[k], idx[k].data());
    return true;
}

bool Fs::addDirEntry(uint32_t dir, const std::string& name, uint32_t target, uint8_t type,
                     std::string* why) {
    const std::vector<uint8_t> raw = inode(dir);
    const std::vector<Extent> ext = extents(raw.data());
    if (ext.empty()) return fail(why, fmt("inode %u has no extents", dir));
    std::vector<Entry> all;
    if (!dirEntries(dir, all, why)) return false;
    if (all.size() >= kMaxDirEntries)
        return fail(why, fmt("inode %u already holds the %u entries the firmware allows", dir, kMaxDirEntries));
    const uint32_t blk = ext[0].phys;
    std::vector<uint8_t> buf = block(blk);
    const std::vector<Rec> entries = parseDir(buf);
    for (const Rec& r : entries)
        if (r.name == name) return fail(why, fmt("'%s' already exists in inode %u", name.c_str(), dir));
    if (entries.empty()) return fail(why, fmt("inode %u is not a directory", dir));
    const Rec& last = entries.back();
    const int64_t natural = reclen(last.name), need = reclen(name);
    if ((int64_t)last.rec - natural < need)
        return fail(why, fmt("no room in the directory block for '%s'", name.c_str()));
    putBe16(buf.data() + last.off + 4, (uint16_t)natural);
    const size_t o = last.off + (size_t)natural;
    putBe32(buf.data() + o, target);
    putBe16(buf.data() + o + 4, (uint16_t)(buf.size() - o));
    buf[o + 6] = (uint8_t)name.size();
    buf[o + 7] = type;
    memcpy(buf.data() + o + 8, name.data(), name.size());
    memset(buf.data() + o + 8 + name.size(), 0, buf.size() - (o + 8 + name.size()));
    putBlock(blk, buf.data());
    return rebuildIndexes(dir, why);
}

void Fs::setFileHash(uint32_t ino, const std::vector<uint8_t>& data) {
    const uint32_t h = hash(data.data(), data.size(), kSampleHashSeed) | 1;
    const uint32_t blk = kHashTableBlock + (ino >> 12);
    std::vector<uint8_t> table = block(blk);
    putBe32(table.data() + (ino & 0xFFF) * 4, h);
    putBlock(blk, table.data());
    std::vector<uint8_t> raw = inode(ino);
    putBe32(raw.data() + 0x0C, h);
    putInode(ino, raw);
}

void Fs::reseal() {
    putBe32(sb_ + 0x1FC, hash(sb_, 0x1FC, kSeed));
    putSectors(base_, sb_, kSector);
    std::vector<uint8_t> raw = bitmap(false);
    if (raw.size() >= kSbBackupOff + kSector) memcpy(raw.data() + kSbBackupOff, sb_, kSector);
    putBitmap(false, raw);
}

// format_image. The same writes in the same order; putSectors skips a sector
// that already reads so, which leaves the same bytes behind.
void Fs::format(Disk& d, uint32_t base, bool with_incoming) {
    static const uint32_t kSbDefaults[][2] = {
        {0x04, 2}, {0x08, 0x4000}, {0x0C, 0x10000}, {0x10, 0xEFE0}, {0x14, 0x10},
        {0x18, 0x30}, {0x1C, 0x50}, {0x20, 0x4050}, {0x24, 0x10}, {0x28, 0x40},
        {0x2C, 0x40}, {0x30, 0x50}};
    constexpr uint32_t kReservedBlocks = 96;   // the firmware's root lands on 96
    constexpr uint32_t kDirSize = 0x4000;
    d_ = &d;
    base_ = base;
    memset(sb_, 0, sizeof sb_);
    memcpy(sb_, "ekFS", 4);
    for (const auto& kv : kSbDefaults) putBe32(sb_ + kv[0], kv[1]);
    bitmap_bytes_ = be32(sb_ + 0x08);
    inode_count_ = be32(sb_ + 0x0C);
    block_count_ = be32(sb_ + 0x10);
    inode_bitmap_off_ = be32(sb_ + 0x14);
    block_bitmap_off_ = be32(sb_ + 0x18);
    inode_table_off_ = be32(sb_ + 0x1C);
    data_off_ = be32(sb_ + 0x20);

    putBitmap(true, std::vector<uint8_t>(bitmap_bytes_, 0));
    putBitmap(false, std::vector<uint8_t>(bitmap_bytes_, 0));
    const std::vector<uint8_t> blank((size_t)kChunkSectors * kSector, 0);
    for (uint32_t chunk = 0; chunk < 8; chunk++)
        putSectors((uint64_t)base + inode_table_off_ + chunk * kChunkSectors, blank.data(), blank.size());

    std::vector<uint8_t> ib = bitmap(true);
    setBit(ib, 0);
    setBit(ib, 1);
    std::vector<uint8_t> bb = bitmap(false);
    const std::vector<uint8_t> zero_block(kBlockBytes, 0);
    for (uint32_t b = 0; b < kReservedBlocks; b++) {
        setBit(bb, b);
        putBlock(b, zero_block.data());
    }

    struct E { uint32_t ino; std::string name; uint8_t type; };
    auto make_dir = [&](uint32_t ino, uint32_t parent, uint32_t first_block, uint32_t serial,
                        const std::vector<E>& entries, uint16_t links) {
        for (uint32_t b = first_block; b < first_block + 4; b++) setBit(bb, b);
        std::vector<uint8_t> raw(kInodeSize, 0);
        raw[0x00] = kTypeDir;
        raw[0x01] = 2;
        putBe16(raw.data() + 0x02, links);
        putBe32(raw.data() + 0x04, kDirSize);
        putBe32(raw.data() + 0x08, 3);
        putBe32(raw.data() + 0x10, serial);
        putBe32(raw.data() + 0x1C, parent);
        putBe16(raw.data() + 0x1E, 2);
        putBe32(raw.data() + 0x20, 0);
        putBe32(raw.data() + 0x24, 1);
        putBe32(raw.data() + 0x28, first_block);
        putBe32(raw.data() + 0x2C, 0x20000);   // DIR_EXTENT_LOGICAL_2
        putBe32(raw.data() + 0x30, 3);
        putBe32(raw.data() + 0x34, first_block + 1);
        setBit(ib, ino);
        putInode(ino, raw);
        // _dir_block: every record at its natural length, the last to the end
        std::vector<uint8_t> buf(kBlockBytes, 0);
        std::vector<Entry> located;
        uint32_t o = 0;
        for (size_t k = 0; k < entries.size(); k++) {
            const E& e = entries[k];
            const uint32_t rec = k + 1 == entries.size() ? kBlockBytes - o : reclen(e.name);
            putBe32(buf.data() + o, e.ino);
            putBe16(buf.data() + o + 4, (uint16_t)rec);
            buf[o + 6] = (uint8_t)e.name.size();
            buf[o + 7] = e.type;
            memcpy(buf.data() + o + 8, e.name.data(), e.name.size());
            located.push_back({o, e.ino, e.name, e.type});
            o += reclen(e.name);
        }
        putBlock(first_block, buf.data());
        std::vector<std::vector<uint8_t>> idx;
        buildIndexes(located, idx, nullptr);   // a handful of entries: cannot fail
        for (int k = 0; k < 3; k++) putBlock(first_block + 1 + k, idx[k].data());
    };
    std::vector<E> root = {{2, ".", kTypeDir}, {2, "..", kTypeDir}, {kRamInode, "factory", kTypeDir}};
    if (with_incoming) root.push_back({3, "incoming", kTypeDir});
    make_dir(2, 2, kReservedBlocks, 2, root, with_incoming ? 3 : 2);
    if (with_incoming)
        make_dir(3, 2, kReservedBlocks + 4, 3, {{3, ".", kTypeDir}, {2, "..", kTypeDir}}, 2);
    putBitmap(true, ib);
    putBitmap(false, bb);
    reseal();
}

bool isFormatted(Disk& d, uint32_t base) {
    uint8_t sb[kSector];
    d.read((uint64_t)base * kSector, sb, kSector);
    if (memcmp(sb, "ekFS", 4) != 0) return false;
    return hash(sb, 0x1FC, kSeed) == be32(sb + 0x1FC);
}

uint32_t Fs::findDir(const std::string& name) {
    for (uint32_t n = 2; n < 64; n++) {
        const std::vector<uint8_t> raw = inode(n);
        if (raw[0] != kTypeDir) continue;
        const std::vector<Extent> ext = extents(raw.data());
        if (ext.empty()) continue;
        for (const Rec& r : parseDir(block(ext[0].phys)))
            if (r.name == name && r.ino != n) return r.ino;
    }
    return 0;
}

uint32_t Fs::addFile(uint32_t parent, const std::string& name, const std::vector<uint8_t>& data,
                     std::string* why) {
    const uint32_t nblocks = std::max<uint32_t>(1, (uint32_t)((data.size() + kBlockBytes - 1) / kBlockBytes));
    uint32_t ino = 0;
    if (!allocInode(&ino)) { fail(why, "no free inode"); return 0; }
    std::vector<std::pair<uint32_t, uint32_t>> runs;
    if (!allocBlocks(nblocks, runs, why)) return 0;
    if (runs.size() > kMaxInlineExtents) {
        fail(why, fmt("needs %zu extents; only %u fit inline", runs.size(), kMaxInlineExtents));
        return 0;
    }
    std::vector<uint8_t> padded(data);
    padded.resize((size_t)nblocks * kBlockBytes, 0);
    std::vector<uint8_t> raw(kInodeSize, 0);
    raw[0x00] = kTypeFile;
    raw[0x01] = 2;
    putBe16(raw.data() + 0x02, 1);
    putBe32(raw.data() + 0x04, (uint32_t)data.size());
    putBe32(raw.data() + 0x08, parent);
    putBe32(raw.data() + 0x10, nextSerial());
    putBe16(raw.data() + 0x1E, (uint16_t)runs.size());
    uint32_t logical = 0;
    size_t i = 0;
    for (size_t k = 0; k < runs.size(); k++) {
        putBe32(raw.data() + 0x20 + k * 12, logical);
        putBe32(raw.data() + 0x24 + k * 12, runs[k].second);
        putBe32(raw.data() + 0x28 + k * 12, runs[k].first);
        for (uint32_t j = 0; j < runs[k].second; j++) {
            putBlock(runs[k].first + j, padded.data() + i);
            i += kBlockBytes;
        }
        logical += runs[k].second;
    }
    putInode(ino, raw);
    setFileHash(ino, data);
    if (!addDirEntry(parent, name, ino, kTypeFile, why)) return 0;
    reseal();
    return ino;
}

uint32_t Fs::findIn(uint32_t parent, const std::string& name, uint8_t type) {
    std::vector<Entry> es;
    std::string e;
    if (!dirEntries(parent, es, &e)) return 0;
    for (const Entry& x : es)
        if (x.name == name && x.type == type) return x.ino;
    return 0;
}

uint32_t Fs::addDir(uint32_t parent, const std::string& name, std::string* why) {
    constexpr uint32_t kDirSize = 0x4000;
    if (name.empty() || name.size() > kNameMax) { fail(why, "a folder name of 1.." + std::to_string(kNameMax) + " characters"); return 0; }
    if (findIn(parent, name, kTypeDir) || findIn(parent, name, kTypeFile)) {
        fail(why, fmt("'%s' already exists", name.c_str()));
        return 0;
    }
    std::vector<uint8_t> praw = inode(parent);
    if (praw[0] != kTypeDir) { fail(why, fmt("inode %u is not a directory", parent)); return 0; }
    // the four blocks in one run: the first free run of four
    uint32_t first = 0;
    {
        std::vector<uint8_t> bb = bitmap(false);
        uint32_t run = 0;
        for (uint32_t n = 0; n < block_count_; n++) {
            run = bitOf(bb, n) ? 0 : run + 1;
            if (run == 4) { first = n - 3; break; }
        }
        if (run < 4) { fail(why, "no room for a folder on the +Drive"); return 0; }
        for (uint32_t b = first; b < first + 4; b++) setBit(bb, b);
        putBitmap(false, bb);
    }
    uint32_t ino = 0;
    if (!allocInode(&ino)) { fail(why, "no free inode"); return 0; }
    std::vector<uint8_t> raw(kInodeSize, 0);
    raw[0x00] = kTypeDir;
    raw[0x01] = 2;
    putBe16(raw.data() + 0x02, 2);
    putBe32(raw.data() + 0x04, kDirSize);
    putBe32(raw.data() + 0x08, ino);
    putBe32(raw.data() + 0x10, 2);
    putBe16(raw.data() + 0x1E, 2);
    putBe32(raw.data() + 0x20, 0);
    putBe32(raw.data() + 0x24, 1);
    putBe32(raw.data() + 0x28, first);
    putBe32(raw.data() + 0x2C, 0x20000);   // DIR_EXTENT_LOGICAL_2
    putBe32(raw.data() + 0x30, 3);
    putBe32(raw.data() + 0x34, first + 1);
    putInode(ino, raw);
    // ".", "..": every record at its natural length, the last to the end
    std::vector<uint8_t> buf(kBlockBytes, 0);
    const std::vector<Entry> located = {{0, ino, ".", kTypeDir}, {12, parent, "..", kTypeDir}};
    putBe32(buf.data() + 0, ino);
    putBe16(buf.data() + 4, 12);
    buf[6] = 1;
    buf[7] = kTypeDir;
    buf[8] = '.';
    putBe32(buf.data() + 12, parent);
    putBe16(buf.data() + 16, (uint16_t)(kBlockBytes - 12));
    buf[18] = 2;
    buf[19] = kTypeDir;
    buf[20] = '.';
    buf[21] = '.';
    putBlock(first, buf.data());
    std::vector<std::vector<uint8_t>> idx;
    if (!buildIndexes(located, idx, why)) return 0;
    for (int k = 0; k < 3; k++) putBlock(first + 1 + k, idx[k].data());
    // the parent: one more link, its +0x08 the new folder
    praw = inode(parent);
    putBe16(praw.data() + 0x02, (uint16_t)(be16(praw.data() + 0x02) + 1));
    putBe32(praw.data() + 0x08, ino);
    putInode(parent, praw);
    if (!addDirEntry(parent, name, ino, kTypeDir, why)) return 0;
    reseal();
    return ino;
}

// ------------------------------------------------------------ samples.py

namespace {

bool clashes(const std::string& name, const std::vector<std::string>& taken) {
    for (const std::string& t : taken)
        if (natcmp(name, t) == 0) return true;
    return false;
}

// _free_name: a name nothing in `taken` compares equal to
std::string freeName(const std::string& name, const std::vector<std::string>& taken, bool* renamed) {
    std::string out = name;
    int k = 1;
    while (clashes(out, taken)) {
        k++;
        const std::string suffix = "-" + std::to_string(k);
        std::string head = name.substr(0, kNameMax > suffix.size() ? kNameMax - suffix.size() : 0);
        while (!head.empty() && (head.back() == ' ' || (head.back() >= '\t' && head.back() <= '\r')))
            head.pop_back();
        out = head + suffix;
    }
    *renamed = out != name;
    return out;
}

uint32_t sampleBlocks(uint64_t frames) {
    const uint64_t size = kSampleHeader + 2 * frames + kSampleTrailer;
    const uint64_t b = (size + kBlockBytes - 1) / kBlockBytes;
    return (uint32_t)std::max<uint64_t>(1, b);
}

}  // namespace

bool plan(Disk& d, const std::vector<std::string>& files, Plan& out, std::string* why, uint32_t base,
          const std::string& folder) {
    out = Plan();
    out.base = base;
    out.folder = folder;
    Fs fs;
    std::string e;
    if (!fs.open(d, base, &e)) return fail(why, "the +Drive image cannot be read: " + e);
    const uint32_t inc = fs.findDir("incoming");
    if (!inc) return fail(why, "the +Drive has no /incoming folder");
    // the files go into `dir`: /incoming, or the batch's folder in it
    auto roomIn = [&](uint32_t dir, int64_t* room, std::vector<Fs::Entry>* entries) {
        if (!fs.dirEntries(dir, *entries, &e)) return fail(why, "the +Drive image is not usable: " + e);
        const std::vector<uint8_t> inode = fs.inode(dir);
        const std::vector<Fs::Extent> ext = Fs::extents(inode.data());
        if (ext.empty()) return fail(why, "the +Drive image is not usable: a folder has no extents");
        *room = kBlockBytes;
        for (const Fs::Rec& r : Fs::parseDir(fs.block(ext[0].phys))) *room -= Fs::reclen(r.name);
        return true;
    };
    std::vector<Fs::Entry> entries;
    int64_t room = 0;
    if (!roomIn(inc, &room, &entries)) return false;
    int64_t inodes = (int64_t)fs.inodeCount() - (int64_t)fs.used(true);
    int64_t blocks = (int64_t)fs.blockCount() - (int64_t)fs.used(false);
    if (!folder.empty()) {
        if (folder.size() > kNameMax) return fail(why, "the batch folder's name is too long");
        if (fs.findIn(inc, folder, kTypeFile)) return fail(why, "/incoming/" + folder + " is a file");
        if (const uint32_t dir = fs.findIn(inc, folder, kTypeDir)) {
            if (!roomIn(dir, &room, &entries)) return false;
        } else {
            // a new folder: its entry in /incoming, an inode and four blocks,
            // then "." and ".." its only entries
            if ((int64_t)entries.size() >= (int64_t)kMaxDirEntries || room < (int64_t)Fs::reclen(folder))
                return fail(why, "the /incoming folder is full");
            if (inodes < 1 || blocks < 4) return fail(why, "not enough room left on the +Drive");
            inodes -= 1;
            blocks -= 4;
            entries = {{0, 0, ".", kTypeDir}, {12, inc, "..", kTypeDir}};
            room = (int64_t)kBlockBytes - (int64_t)Fs::reclen(".") - (int64_t)Fs::reclen("..");
            out.folder_new = true;
        }
    }
    const std::string where = folder.empty() ? std::string("/incoming") : "/incoming/" + folder;
    std::vector<std::string> taken;
    for (const Fs::Entry& x : entries) taken.push_back(x.name);
    int64_t slots = (int64_t)kMaxDirEntries - (int64_t)entries.size();
    for (const std::string& path : files) {
        std::vector<uint8_t> bytes;
        if (!readFile(path, bytes, &e)) { out.rejected.push_back({path, e}); continue; }
        WavInfo w;
        if (!wavInfo(bytes.data(), bytes.size(), &w, &e)) { out.rejected.push_back({path, e}); continue; }
        if (!w.frames) { out.rejected.push_back({path, "no audio in it"}); continue; }
        bool renamed = false;
        const std::string name = freeName(cardName(path), taken, &renamed);
        const uint32_t need = sampleBlocks(w.frames);
        if (slots < 1 || room < (int64_t)Fs::reclen(name)) {
            out.rejected.push_back({path, "the " + where + " folder is full"});
            continue;
        }
        if (inodes < 1 || blocks < (int64_t)need) {
            out.rejected.push_back({path, "not enough room left on the +Drive"});
            continue;
        }
        slots -= 1;
        room -= Fs::reclen(name);
        inodes -= 1;
        blocks -= need;
        taken.push_back(name);
        Sample s;
        s.path = path;
        s.name = name;
        s.rate = w.rate;
        s.frames = w.frames;
        s.blocks = need;
        s.renamed = renamed;
        out.samples.push_back(s);
    }
    return true;
}

bool write(Disk& d, Plan& p, std::string* why) {
    Fs fs;
    std::string e;
    if (!fs.open(d, p.base, &e)) return fail(why, e);
    uint32_t inc = fs.findDir("incoming");
    if (!inc) return fail(why, "the +Drive has no /incoming folder");
    if (!p.folder.empty()) {   // M12j: the batch's folder
        uint32_t dir = fs.findIn(inc, p.folder, kTypeDir);
        if (!dir) dir = fs.addDir(inc, p.folder, &e);
        if (!dir) return fail(why, "/incoming/" + p.folder + ": " + e);
        inc = dir;
    }
    std::vector<Fs::Entry> entries;
    if (!fs.dirEntries(inc, entries, &e)) return fail(why, e);
    std::vector<std::string> taken;
    for (const Fs::Entry& x : entries) taken.push_back(x.name);
    for (Sample& s : p.samples) {
        std::vector<uint8_t> bytes, content;
        if (!readFile(s.path, bytes, &e)) return fail(why, s.path + ": " + e);
        if (!wavToSample(bytes.data(), bytes.size(), content, nullptr, nullptr, &e))
            return fail(why, s.path + ": " + e);
        bool renamed = false;
        const std::string name = freeName(s.name, taken, &renamed);
        if (renamed) { s.name = name; s.renamed = true; }
        const uint32_t ino = fs.addFile(inc, name, content, &e);
        if (!ino) return fail(why, s.path + ": " + e);
        taken.push_back(name);
        p.written.push_back({name, ino});
    }
    return true;
}

}  // namespace ekfs
}  // namespace cf
