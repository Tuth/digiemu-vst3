// M12b: the eSDHC + eMMC model (see cf_esdhc.h). A line-for-line port of
// the upstream's emu/esdhc.py; the upstream's names are kept in comments.
#include "cf_esdhc.h"

#include <windows.h>

#include <algorithm>
#include <cstring>

namespace cf {

namespace {

// Registers (offsets from the controller's base).
constexpr uint32_t DSADDR = 0x00, BLKATTR = 0x04, CMDARG = 0x08, XFERTYP = 0x0C;
constexpr uint32_t CMDRSP0 = 0x10, CMDRSP1 = 0x14, CMDRSP2 = 0x18, CMDRSP3 = 0x1C;
constexpr uint32_t DATPORT = 0x20, PRSSTAT = 0x24, PROCTL = 0x28, SYSCTL = 0x2C;
constexpr uint32_t IRQSTAT = 0x30, IRQSTATEN = 0x34, IRQSIGEN = 0x38;
constexpr uint32_t AUTOC12ERR = 0x3C, HOSTCAPBLT = 0x40, WML = 0x44;
constexpr uint32_t ADMAESR = 0x54, ADMASAR = 0x58, VENDOR = 0xC0, HOSTVER = 0xFC;

// XFERTYP
constexpr uint32_t DTDSEL = 1u << 4, DPSEL = 1u << 21;
// PRSSTAT
constexpr uint32_t CIHB = 1u << 0, CDIHB = 1u << 1, DLA = 1u << 2;
constexpr uint32_t BWEN = 1u << 10, BREN = 1u << 11, CINS = 1u << 16;
// IRQSTAT
constexpr uint32_t CC = 1u << 0, TC = 1u << 1, BWR = 1u << 4, BRR = 1u << 5;
// SYSCTL's self-clearing bits
constexpr uint32_t RSTA = 1u << 24, RSTC = 1u << 25, RSTD = 1u << 26, INITA = 1u << 27;

// RM Table 25-2, PRSSTAT with CINS (a card IS inserted). The upstream's RESET.
const std::pair<uint32_t, uint32_t> kReset[] = {
    {DSADDR, 0}, {BLKATTR, 0x00010000}, {CMDARG, 0}, {XFERTYP, 0},
    {CMDRSP0, 0}, {CMDRSP1, 0}, {CMDRSP2, 0}, {CMDRSP3, 0}, {DATPORT, 0},
    {PRSSTAT, 0xFF8800F8u | CINS},
    {PROCTL, 0x00000020}, {SYSCTL, 0x00008008},
    {IRQSTAT, 0}, {IRQSTATEN, 0x117F013F}, {IRQSIGEN, 0},
    {AUTOC12ERR, 0}, {HOSTCAPBLT, 0x07F30000}, {WML, 0x08100810},
    {ADMAESR, 0}, {ADMASAR, 0}, {VENDOR, 1}, {HOSTVER, 0x00001201},
};

// The eDMA (emu/edma.py): the ColdFire TCD order, NOT the Kinetis one.
constexpr uint64_t SERQ_ADDR = 0xFC044018;
constexpr uint64_t TCD_BASE = 0xFC045000;
constexpr uint32_t T_SADDR = 0x00, T_SOFF = 0x06, T_NBYTES = 0x08, T_SLAST = 0x0C;
constexpr uint32_t T_DADDR = 0x10, T_CITER = 0x14, T_BITER = 0x1C, T_CSR = 0x1E;

// EXT_CSD offsets this firmware reads (emu/esdhc.py ext_csd()).
constexpr int SLC_OK = 0x98, PART_ID_MULT = 0x9C, PART_ID_B = 0xDE, PART_ID_C = 0xE3;
constexpr int SEC_COUNT = 0xD4, ERASE_GROUP_DEF = 0xAF, BUS_WIDTH = 0xB7, HS_TIMING = 0xB9;

uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
void putbe32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

}  // namespace

// ----------------------------------------------------------------- the card

SdCard::SdCard() {
    // ext_csd(sectors=PART['sectors_slc'], slc=True)
    ext_csd_[SLC_OK] = 1;
    putbe32(ext_csd_ + SEC_COUNT, blocks_);
    ext_csd_[ERASE_GROUP_DEF] = 1;
    ext_csd_[BUS_WIDTH] = 1;
    ext_csd_[HS_TIMING] = 1;
    ext_csd_[PART_ID_MULT + 0] = 0x00;     // PART id_mult 0x0001D8, 24-bit BE
    ext_csd_[PART_ID_MULT + 1] = 0x01;
    ext_csd_[PART_ID_MULT + 2] = 0xD8;
    ext_csd_[PART_ID_B] = 0x01;
    ext_csd_[PART_ID_C] = 0x08;
    // cid_words(0x11, b'004GE0'), rev/serial/date/oid 0, R2 order RSP0..RSP3
    const uint8_t n[6] = {'0', '0', '4', 'G', 'E', '0'};
    cid_[0] = 0;
    cid_[1] = ((uint32_t)n[4] << 24) | ((uint32_t)n[5] << 16);
    cid_[2] = ((uint32_t)n[0] << 24) | ((uint32_t)n[1] << 16) | ((uint32_t)n[2] << 8) | n[3];
    cid_[3] = 0x11u << 16;
}

SdCard::~SdCard() { close(); }

bool SdCard::open(const std::string& path, std::string* why) {
    close();
    path_ = path;
    if (path.empty()) return true;            // the in-memory card
    HANDLE f = CreateFileA(path.c_str(), GENERIC_READ,
                           FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                           nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (f == INVALID_HANDLE_VALUE) {
        if (why) *why = "the +Drive image cannot be opened: " + path;
        path_.clear();
        return false;
    }
    file_ = f;
    if (!remap(why)) {
        close();
        path_.clear();
        return false;
    }
    return true;
}

// The read-only view of the whole file, (re)made at its size now (M12i: a
// flush past the end grows the file).
bool SdCard::remap(std::string* why) {
    if (view_) UnmapViewOfFile(view_);
    if (mapping_) CloseHandle((HANDLE)mapping_);
    view_ = nullptr;
    mapping_ = nullptr;
    LARGE_INTEGER sz{};
    GetFileSizeEx((HANDLE)file_, &sz);
    size_ = (uint64_t)sz.QuadPart;
    if (!size_) return true;
    HANDLE m = CreateFileMappingA((HANDLE)file_, nullptr, PAGE_READONLY, 0, 0, nullptr);
    const void* v = m ? MapViewOfFile(m, FILE_MAP_READ, 0, 0, 0) : nullptr;
    if (!v) {
        if (m) CloseHandle(m);
        size_ = 0;
        if (why) *why = "the +Drive image cannot be mapped: " + path_;
        return false;
    }
    mapping_ = m;
    view_ = static_cast<const uint8_t*>(v);
    return true;
}

bool SdCard::flushToFile(std::string* why, uint64_t* sectors) {
    if (sectors) *sectors = 0;
    if (overlay_.empty() && erased_.empty()) return true;
    if (path_.empty() || !file_) {
        if (why) *why = "a blank card has no file";
        return false;
    }
    // its own handle, closed at the end: the file's last-write time is then
    // final (the plugin's card stamp reads it)
    HANDLE w = CreateFileA(path_.c_str(), GENERIC_WRITE,
                           FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                           nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (w == INVALID_HANDLE_VALUE) {
        if (why) *why = "the +Drive image cannot be written: " + path_;
        return false;
    }
    bool ok = true;
    auto put = [&](uint64_t at, const uint8_t* p, size_t n) {
        LARGE_INTEGER li;
        li.QuadPart = (LONGLONG)at;
        DWORD done = 0;
        ok = ok && SetFilePointerEx(w, li, nullptr, FILE_BEGIN) &&
             WriteFile(w, p, (DWORD)n, &done, nullptr) && done == (DWORD)n;
    };
    // the erases: zeros up to the file's end (past it the card reads zero)
    {
        std::vector<uint8_t> zero((size_t)1 << 20, 0);
        for (const auto& r : erased_) {
            const uint64_t hi = std::min(r.second, size_);
            for (uint64_t a = r.first; ok && a < hi; a += zero.size())
                put(a, zero.data(), (size_t)std::min<uint64_t>(zero.size(), hi - a));
        }
    }
    // the overlay, runs of consecutive sectors in one write each
    bool grew = false;
    uint64_t n = 0;
    std::vector<uint8_t> run;
    for (auto it = overlay_.begin(); ok && it != overlay_.end();) {
        const uint64_t first = it->first;
        uint64_t next = first;
        run.clear();
        for (; it != overlay_.end() && it->first == next && run.size() < ((size_t)4 << 20); ++it, ++next)
            run.insert(run.end(), it->second.begin(), it->second.end());
        put(first * 512, run.data(), run.size());
        if (next * 512 > size_) grew = true;
        n += next - first;
    }
    ok = FlushFileBuffers(w) && ok;
    ok = CloseHandle(w) && ok;
    if (!ok) {
        if (why) *why = "writing the +Drive image failed (is the disk full?): " + path_;
        if (grew) remap(nullptr);
        return false;
    }
    if (grew && !remap(why)) return false;
    overlay_.clear();
    erased_.clear();
    if (sectors) *sectors = n;
    return true;
}

void SdCard::close() {
    if (view_) UnmapViewOfFile(view_);
    if (mapping_) CloseHandle((HANDLE)mapping_);
    if (file_) CloseHandle((HANDLE)file_);
    view_ = nullptr;
    mapping_ = file_ = nullptr;
    size_ = 0;
}

void SdCard::command(uint32_t idx, uint32_t arg, uint32_t r[4]) {
    commands_++;
    const uint32_t r1 = 0x00000900;   // state=transfer(4), READY_FOR_DATA
    r[0] = r1; r[1] = r[2] = r[3] = 0;
    switch (idx) {
    case 0:                           // GO_IDLE_STATE, no response
        selected_ = false;
        r[0] = 0;
        return;
    case 1:                           // SEND_OP_COND -> OCR
        r[0] = ocr_;
        return;
    case 2: case 9: case 10: {        // ALL_SEND_CID / SEND_CSD / SEND_CID
        const uint32_t* src = idx == 9 ? csd_ : cid_;
        for (int i = 0; i < 4; i++) r[i] = src[i];
        return;
    }
    case 3:                           // SET_RELATIVE_ADDR (eMMC: host assigns)
        rca_ = (arg >> 16) & 0xFFFF;
        return;
    case 7:                           // SELECT/DESELECT_CARD
        selected_ = ((arg >> 16) & 0xFFFF) == rca_;
        return;
    case 35:                          // ERASE_GROUP_START (sector)
        erase_lo_ = (int64_t)arg * 512;
        return;
    case 36:                          // ERASE_GROUP_END (inclusive)
        erase_hi_ = ((int64_t)arg + 1) * 512;
        return;
    case 38:                          // ERASE
        if (erase_lo_ >= 0 && erase_hi_ >= 0) erase((uint64_t)erase_lo_, (uint64_t)erase_hi_);
        erase_lo_ = erase_hi_ = -1;
        return;
    default:
        return;
    }
}

void SdCard::erase(uint64_t lo, uint64_t hi) {
    if (hi <= lo) return;
    // the overlay inside [lo, hi) is dropped (byte for byte in the upstream;
    // the erase bounds are whole sectors, so whole sectors here)
    for (auto it = overlay_.begin(); it != overlay_.end();) {
        const uint64_t a = it->first * 512;
        if (a >= lo && a + 512 <= hi) {
            it = overlay_.erase(it);
        } else {
            if (a < hi && a + 512 > lo) {          // a partial sector: zero the part
                const uint64_t s = std::max(a, lo), e = std::min(a + 512, hi);
                memset(it->second.data() + (s - a), 0, (size_t)(e - s));
            }
            ++it;
        }
    }
    std::vector<std::pair<uint64_t, uint64_t>> all = erased_;
    all.push_back({lo, hi});
    std::sort(all.begin(), all.end());
    std::vector<std::pair<uint64_t, uint64_t>> merged;
    for (const auto& r : all) {
        if (!merged.empty() && r.first <= merged.back().second)
            merged.back().second = std::max(merged.back().second, r.second);
        else
            merged.push_back(r);
    }
    erased_.swap(merged);
}

void SdCard::saveWrites(std::vector<uint8_t>& out) const {
    auto put = [&](uint64_t v, int bytes) {
        for (int k = 0; k < bytes; k++) out.push_back((uint8_t)(v >> (8 * k)));
    };
    out.clear();
    out.insert(out.end(), {'D', 'G', 'C', 'W', '1'});
    put(erased_.size(), 4);
    for (const auto& r : erased_) { put(r.first, 8); put(r.second, 8); }
    put(overlay_.size(), 4);
    for (const auto& kv : overlay_) {
        put(kv.first, 8);
        out.insert(out.end(), kv.second.begin(), kv.second.end());
    }
}

bool SdCard::loadWrites(const uint8_t* p, size_t n, std::string* why) {
    size_t at = 5;
    auto get = [&](int bytes, uint64_t* v) {
        if (at + bytes > n) return false;
        *v = 0;
        for (int k = 0; k < bytes; k++) *v |= (uint64_t)p[at + k] << (8 * k);
        at += bytes;
        return true;
    };
    auto bad = [&]() { if (why) *why = "not a card-writes file (DGCW1)"; return false; };
    if (n < 5 || memcmp(p, "DGCW1", 5) != 0) return bad();
    uint64_t ne = 0, nw = 0;
    std::vector<std::pair<uint64_t, uint64_t>> erased;
    std::map<uint64_t, std::array<uint8_t, 512>> overlay;
    if (!get(4, &ne)) return bad();
    for (uint64_t k = 0; k < ne; k++) {
        uint64_t lo, hi;
        if (!get(8, &lo) || !get(8, &hi)) return bad();
        erased.push_back({lo, hi});
    }
    if (!get(4, &nw)) return bad();
    for (uint64_t k = 0; k < nw; k++) {
        uint64_t s;
        if (!get(8, &s) || at + 512 > n) return bad();
        std::array<uint8_t, 512> b;
        memcpy(b.data(), p + at, 512);
        at += 512;
        overlay[s] = b;
    }
    if (at != n) return bad();
    erased_.swap(erased);
    overlay_.swap(overlay);
    return true;
}

void SdCard::readBytes(uint64_t start, uint8_t* out, size_t n) const {
    // the image (zero past its end), then the erases, then the overlay
    memset(out, 0, n);
    if (view_ && start < size_) {
        const size_t k = (size_t)std::min<uint64_t>(n, size_ - start);
        memcpy(out, view_ + start, k);
    }
    for (const auto& r : erased_) {
        const uint64_t a = std::max(r.first, start), b = std::min(r.second, start + n);
        if (a < b) memset(out + (a - start), 0, (size_t)(b - a));
    }
    if (overlay_.empty()) return;
    auto it = overlay_.lower_bound(start / 512);
    for (; it != overlay_.end() && it->first * 512 < start + n; ++it) {
        const uint64_t a = std::max(it->first * 512, start);
        const uint64_t b = std::min(it->first * 512 + 512, start + n);
        if (a < b) memcpy(out + (a - start), it->second.data() + (a - it->first * 512), (size_t)(b - a));
    }
}

uint32_t SdCard::readWord(uint32_t idx, uint32_t pattern) const {
    return idx == 14 ? ~pattern : 0;      // BUSTEST_R: the inverse of the pattern
}

bool SdCard::dataFor(uint32_t idx, uint32_t arg, uint64_t length,
                     std::vector<uint8_t>& out) const {
    if (idx == 8) {                       // SEND_EXT_CSD
        out.assign(ext_csd_, ext_csd_ + 512);
        return true;
    }
    if (idx == 18) {                      // READ_MULTIPLE_BLOCK
        out.resize((size_t)length);
        if (length) readBytes((uint64_t)arg * 512, out.data(), (size_t)length);
        return true;
    }
    return false;
}

void SdCard::writeData(uint32_t idx, uint32_t arg, const uint8_t* p, size_t n) {
    if (idx != 25 || !n) return;          // WRITE_MULTIPLE_BLOCK
    const uint64_t start = (uint64_t)arg * 512;
    size_t done = 0;
    while (done < n) {
        const uint64_t at = start + done;
        const uint64_t sector = at / 512;
        const size_t off = (size_t)(at % 512);
        const size_t k = std::min(n - done, (size_t)512 - off);
        auto it = overlay_.find(sector);
        if (it == overlay_.end()) {
            std::array<uint8_t, 512> s;
            readBytes(sector * 512, s.data(), 512);
            it = overlay_.emplace(sector, s).first;
        }
        memcpy(it->second.data() + off, p + done, k);
        done += k;
    }
}

// --------------------------------------------------------- the driver scan

bool findSdDriver(const uint8_t* os, size_t size, uint32_t load, SdDriver* out,
                  int* matches) {
    static const uint8_t head[10] = {0x4f, 0xef, 0xff, 0xe8, 0x48, 0xd7, 0x0c, 0x3c, 0x42, 0xa7};
    int n = 0;
    SdDriver found;
    for (size_t i = 0; i + 32 <= size; i += 2) {
        const uint8_t* p = os + i;
        if (memcmp(p, head, 10) != 0 || p[10] != 0x76 || p[12] != 0x4e || p[13] != 0xb9 ||
            p[18] != 0x48 || p[19] != 0x79 || p[24] != 0x78 || p[26] != 0x42 || p[27] != 0xb9)
            continue;
        n++;
        found.bringup = load + (uint32_t)i;
        found.flag = be32(p + 28);
    }
    if (matches) *matches = n;
    if (n != 1) return false;
    *out = found;
    return true;
}

// ----------------------------------------------------------- the controller

uint32_t Esdhc::rd32(uint64_t a) {
    uint8_t b[4] = {0, 0, 0, 0};
    if (!core_.read(a, b, 4)) mem_failures_++;
    return be32(b);
}
uint16_t Esdhc::rd16(uint64_t a) {
    uint8_t b[2] = {0, 0};
    if (!core_.read(a, b, 2)) mem_failures_++;
    return (uint16_t)((b[0] << 8) | b[1]);
}
void Esdhc::wr32(uint64_t a, uint32_t v) {
    uint8_t b[4];
    putbe32(b, v);
    if (!core_.write(a, b, 4)) mem_failures_++;
}
void Esdhc::wr16(uint64_t a, uint16_t v) {
    const uint8_t b[2] = {(uint8_t)(v >> 8), (uint8_t)v};
    if (!core_.write(a, b, 2)) mem_failures_++;
}
uint32_t Esdhc::get(uint32_t off) { return rd32(kBase + off); }
void Esdhc::put(uint32_t off, uint32_t v) { wr32(kBase + off, v); }

bool Esdhc::install(bool write_reset) {
    if (write_reset)
        for (const auto& r : kReset) put(r.first, r.second);
    using CB = void*;
    return core_.installWriteHook(kBase + SYSCTL, kBase + SYSCTL + 3, UC_HOOK_MEM_READ,
                                  (CB)&Esdhc::sysctl_read, this) &&
           core_.installWriteHook(kBase + XFERTYP, kBase + XFERTYP + 3, UC_HOOK_MEM_WRITE,
                                  (CB)&Esdhc::xfertyp_write, this) &&
           core_.installWriteHook(kBase + DATPORT, kBase + DATPORT + 3, UC_HOOK_MEM_WRITE,
                                  (CB)&Esdhc::datport_write, this) &&
           core_.installWriteHook(SERQ_ADDR, SERQ_ADDR, UC_HOOK_MEM_WRITE,
                                  (CB)&Esdhc::serq_write, this);
}

bool Esdhc::reassertCapacity(uint32_t* was) {
    const uint32_t v = rd32(drv_.capacity());
    if (was) *was = v;
    if (v == card_.blocks()) return false;
    wr32(drv_.capacity(), card_.blocks());
    return true;
}

// The ISR's semaphore post: count <= 0 -> 1 (the upstream's _post).
// Guest RAM from inside the XFERTYP hook goes through the Core's poke/peek
// (the upstream's _read/_write over Machine.poke/peek): the semaphores, the
// status word and a DMA buffer may sit in a page nothing has mapped yet - on
// a cold boot the Digitone's EXT_CSD buffer does.
void Esdhc::post(uint32_t sem) {
    uint8_t b[4] = {0, 0, 0, 0};
    if (!core_.peek(sem, b, 4)) mem_failures_++;
    if ((int32_t)be32(b) <= 0) {
        putbe32(b, 1);
        if (!core_.poke(sem, b, 4)) mem_failures_++;
    }
}

void Esdhc::sysctl_read(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    Esdhc* self = static_cast<Esdhc*>(user);
    const uint32_t cur = self->get(SYSCTL);
    if (cur & (INITA | RSTA | RSTC | RSTD))
        self->put(SYSCTL, cur & ~(INITA | RSTA | RSTC | RSTD));
}

void Esdhc::datport_write(uc_engine*, uc_mem_type, uint64_t, int, int64_t value, void* user) {
    static_cast<Esdhc*>(user)->pattern_ = (uint32_t)value;
}

void Esdhc::serq_write(uc_engine*, uc_mem_type, uint64_t, int, int64_t value, void* user) {
    if (!(value & 0x40) && (value & 0x3F) == kDmaChan)
        static_cast<Esdhc*>(user)->armed_ = kDmaChan;
}

void Esdhc::xfertyp_write(uc_engine*, uc_mem_type, uint64_t, int size, int64_t value,
                          void* user) {
    static_cast<Esdhc*>(user)->onXfertyp(size, (uint32_t)value);
}

uint64_t Esdhc::dmaSize() {
    if (armed_ < 0) return 0;
    const uint64_t tcd = TCD_BASE + (uint64_t)armed_ * 0x20;
    return (uint64_t)(rd16(tcd + T_CITER) & 0x7FFF) * rd32(tcd + T_NBYTES);
}

uint64_t Esdhc::dmaOut(const std::vector<uint8_t>& payload) {
    if (armed_ < 0) return 0;
    const uint64_t tcd = TCD_BASE + (uint64_t)armed_ * 0x20;
    const uint64_t total = (uint64_t)(rd16(tcd + T_CITER) & 0x7FFF) * rd32(tcd + T_NBYTES);
    if (!total) return 0;
    const uint32_t dst = rd32(tcd + T_DADDR);
    std::vector<uint8_t> chunk((size_t)total, 0);
    memcpy(chunk.data(), payload.data(), (size_t)std::min<uint64_t>(total, payload.size()));
    if (!core_.poke(dst, chunk.data(), chunk.size())) mem_failures_++;
    wr32(tcd + T_DADDR, (uint32_t)(dst + total));
    wr16(tcd + T_CITER, (uint16_t)(rd16(tcd + T_BITER) & 0x7FFF));
    wr16(tcd + T_CSR, (uint16_t)(rd16(tcd + T_CSR) | 0x80));   // DONE
    dma_bytes_ += total;
    return total;
}

void Esdhc::dmaIn(std::vector<uint8_t>& payload) {
    payload.clear();
    if (armed_ < 0) return;
    const uint64_t tcd = TCD_BASE + (uint64_t)armed_ * 0x20;
    const uint32_t citer = rd16(tcd + T_CITER) & 0x7FFF;
    const uint32_t nbytes = rd32(tcd + T_NBYTES);
    uint32_t src = rd32(tcd + T_SADDR);
    const int16_t soff = (int16_t)rd16(tcd + T_SOFF);
    payload.resize((size_t)citer * nbytes);
    for (uint32_t i = 0; i < citer; i++) {
        if (nbytes && !core_.peek(src, payload.data() + (size_t)i * nbytes, nbytes))
            mem_failures_++;
        src += (uint32_t)(int32_t)soff;
    }
    src += rd32(tcd + T_SLAST);
    wr32(tcd + T_SADDR, src);
    wr16(tcd + T_CITER, (uint16_t)(rd16(tcd + T_BITER) & 0x7FFF));
    wr16(tcd + T_CSR, (uint16_t)(rd16(tcd + T_CSR) | 0x80));
    dma_bytes_ += payload.size();
}

void Esdhc::onXfertyp(int size, uint32_t value) {
    // the store has not landed yet: `value` is the command
    const uint32_t xfer = size == 4 ? value : get(XFERTYP);
    const uint32_t idx = (xfer >> 24) & 0x3F;
    const uint32_t arg = get(CMDARG);
    commands_++;
    last_idx_ = idx;
    if (log_on_) log_.push_back({idx, arg});
    uint32_t r[4];
    card_.command(idx, arg, r);
    put(CMDRSP0, r[0]);
    put(CMDRSP1, r[1]);
    put(CMDRSP2, r[2]);
    put(CMDRSP3, r[3]);
    put(PRSSTAT, get(PRSSTAT) & ~(CIHB | CDIHB | DLA));   // completes at once
    put(IRQSTAT, get(IRQSTAT) | CC | TC);
    if (xfer & DPSEL) {
        if (xfer & DTDSEL) {                              // card -> host
            put(PRSSTAT, get(PRSSTAT) | BREN);
            put(IRQSTAT, get(IRQSTAT) | BRR);
            put(DATPORT, card_.readWord(idx, pattern_));
            std::vector<uint8_t> payload;
            if (card_.dataFor(idx, arg, dmaSize(), payload) && armed_ >= 0) {
                dmaOut(payload);
                armed_ = -1;
                post(drv_.dmaSem());
            }
            post(drv_.dataSem());
        } else {                                          // host -> card
            put(PRSSTAT, get(PRSSTAT) | BWEN);
            put(IRQSTAT, get(IRQSTAT) | BWR);
            if (armed_ >= 0) {
                std::vector<uint8_t> payload;
                dmaIn(payload);
                card_.writeData(idx, arg, payload.data(), payload.size());
                armed_ = -1;
                post(drv_.dmaSem());
            }
            post(drv_.dataSem());
        }
    }
    {
        uint8_t z[4] = {0, 0, 0, 0};   // the ISR's status word
        if (!core_.poke(drv_.status(), z, 4)) mem_failures_++;
    }
    post(drv_.cmdSem());            // the command-completion half of the ISR
}

}  // namespace cf
