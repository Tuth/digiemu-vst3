// M12d2: emu/semscan.py + dt2/coldfire.py natively (cf_semscan.h).
#include "cf_semscan.h"

#include <cstring>
#include <map>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

#include <capstone/capstone.h>

namespace cf {

// ------------------------------------------------------------- Capstone
namespace {
struct CsApi {
    bool ok = false;
    csh h = 0;
    decltype(&cs_open) open = nullptr;
    decltype(&cs_disasm) dis = nullptr;
    decltype(&cs_free) free_ = nullptr;
};
CsApi g_cs;
}  // namespace

bool Capstone::load(const std::string& dll, std::string* why) {
    if (g_cs.ok) return true;
#if defined(DIGIEMU_STATIC_LIBS)
    (void)dll;
    g_cs.open = &cs_open;
    g_cs.dis = &cs_disasm;
    g_cs.free_ = &cs_free;
#elif defined(_WIN32)
    HMODULE mod = LoadLibraryA(dll.c_str());
    if (!mod) {
        if (why) *why = "cannot load " + dll;
        return false;
    }
    g_cs.open = reinterpret_cast<decltype(&cs_open)>(GetProcAddress(mod, "cs_open"));
    g_cs.dis = reinterpret_cast<decltype(&cs_disasm)>(GetProcAddress(mod, "cs_disasm"));
    g_cs.free_ = reinterpret_cast<decltype(&cs_free)>(GetProcAddress(mod, "cs_free"));
#endif
    if (!g_cs.open || !g_cs.dis || !g_cs.free_) {
        if (why) *why = dll + " lacks cs_open/cs_disasm/cs_free";
        return false;
    }
    // Cs(CS_ARCH_M68K, CS_MODE_BIG_ENDIAN | CS_MODE_M68K_040), detail off.
    if (g_cs.open(CS_ARCH_M68K, (cs_mode)(CS_MODE_BIG_ENDIAN | CS_MODE_M68K_040), &g_cs.h) !=
        CS_ERR_OK) {
        if (why) *why = "cs_open(M68K, 68040) failed";
        return false;
    }
    g_cs.ok = true;
    return true;
}

bool Capstone::loaded() { return g_cs.ok; }

std::vector<Capstone::Insn> Capstone::disasm(const uint8_t* code, size_t size, uint64_t address) {
    std::vector<Insn> out;
    if (!g_cs.ok || !size) return out;
    cs_insn* all = nullptr;
    const size_t n = g_cs.dis(g_cs.h, code, size, address, 0, &all);
    for (size_t i = 0; i < n; i++) {
        Insn k;
        k.address = all[i].address;
        k.size = all[i].size;
        memcpy(k.bytes, all[i].bytes, sizeof k.bytes);
        k.mnemonic = all[i].mnemonic;
        k.op_str = all[i].op_str;
        out.push_back(k);
    }
    if (n) g_cs.free_(all, n);
    return out;
}

// --------------------------------------------------- dt2/coldfire.py
namespace {

constexpr uint32_t kVbr = 0x40000000, kVbrEnd = kVbr + 0x400;
constexpr uint16_t kRte = 0x4e73, kRts = 0x4e75;
constexpr int kMaxIsrDepth = 3;
constexpr uint32_t kSpanMax = 0x4000, kGiveBackscan = 24, kVecRegBackscan = 64, kAnchorWindow = 4096;

struct Img {
    const uint8_t* d;
    size_t n;
    uint32_t base;
    bool has(long long off, size_t k) const { return off >= 0 && (size_t)off + k <= n; }
    uint16_t w16(size_t off) const { return (uint16_t)((d[off] << 8) | d[off + 1]); }
    uint32_t w32(size_t off) const {
        return ((uint32_t)d[off] << 24) | ((uint32_t)d[off + 1] << 16) | ((uint32_t)d[off + 2] << 8) | d[off + 3];
    }
};

struct Ins {
    uint64_t pc;
    uint16_t first;      // the first opcode word (int(hx[:4], 16))
    size_t len;
    std::string mn, ops;
};

// decode_mvsz / decode_ff1: -> size (0 = not one of them); the mnemonic
// and operands only matter as "not move.l / jsr / bsr".
size_t mvsz(const Img& im, long long off, std::string* mn) {
    if (!im.has(off, 2)) return 0;
    const uint16_t w = im.w16((size_t)off);
    if ((w & 0xF100) != 0x7100) return 0;
    const int ss = (w >> 6) & 3, mmm = (w >> 3) & 7, rrr = w & 7;
    static const char* names[4] = {"mvs.b", "mvs.w", "mvz.b", "mvz.w"};
    size_t sz = 0;
    if (mmm == 7 && rrr == 1) sz = 6;
    else if (mmm == 7 && rrr == 0) sz = 4;
    else if (mmm == 5 || mmm == 6) sz = 4;
    else if (mmm == 0 || mmm == 2 || mmm == 3 || mmm == 4) sz = 2;
    if (sz && mn) *mn = names[ss];
    return sz;
}
size_t ff1(const Img& im, long long off, std::string* mn) {
    if (!im.has(off, 2)) return 0;
    const uint16_t w = im.w16((size_t)off);
    if (w >= 0x04C0 && w <= 0x04C7) {
        if (mn) *mn = "ff1.l";
        return 2;
    }
    return 0;
}
size_t special(const Img& im, long long off, std::string* mn) {
    size_t s = mvsz(im, off, mn);
    return s ? s : ff1(im, off, mn);
}

// disasm(img, base, start, end): the callback returns false to stop.
template <class F>
void disasm(const Img& im, uint64_t start, uint64_t end, F&& yield) {
    uint64_t pc = start;
    while (pc < end) {
        const long long off = (long long)pc - im.base;
        std::string mn;
        const size_t sz = special(im, off, &mn);
        if (sz) {
            if (!yield(Ins{pc, im.w16((size_t)off), sz, mn, ""})) return;
            pc += sz;
            continue;
        }
        bool produced = false;
        const long long hi = (long long)end - im.base;
        const size_t a = off < 0 ? 0 : (size_t)off;
        const size_t b = hi < 0 ? 0 : ((size_t)hi > im.n ? im.n : (size_t)hi);
        std::vector<Capstone::Insn> insns;
        if (b > a) insns = Capstone::disasm(im.d + a, b - a, pc);
        for (const auto& ins : insns) {
            const long long nxt = (long long)ins.address - im.base;
            if (ins.address > pc && special(im, nxt, nullptr)) break;
            const uint16_t first = ins.size >= 2 ? (uint16_t)((ins.bytes[0] << 8) | ins.bytes[1]) : 0xFFFF;
            Ins k{ins.address, first, ins.size, ins.mnemonic, ins.op_str};
            if (ins.size < 2) k.first = 0xFFFF;   // len(hx) >= 4 fails: never a stop word
            if (!yield(k)) return;
            pc = ins.address + ins.size;
            produced = true;
            if (pc >= end) break;
            if (special(im, (long long)pc - im.base, nullptr)) break;
        }
        if (!produced) {
            const long long o = (long long)pc - im.base;
            const uint16_t w = im.has(o, 2) ? im.w16((size_t)o) : 0;
            if (!yield(Ins{pc, w, 2, ".word", ""})) return;
            pc += 2;
        }
    }
}

// ---------------------------------------------------- emu/semscan.py
long long prologueAnchor(const Img& im, uint32_t site) {
    const long long off = (long long)site - im.base;
    const long long lo = off - kAnchorWindow > 0 ? off - kAnchorWindow : 0;
    for (long long p = off - 2; p > lo - 1; p -= 2) {
        if (p + 4 > (long long)im.n || p < 0) continue;
        const uint16_t w = im.w16((size_t)p);
        if (w == 0x4fef && (im.w16((size_t)p + 2) & 0x8000)) return im.base + p;
        if (w == 0x48e7 || w == 0x48d7 || (w >= 0x4e50 && w <= 0x4e57)) return im.base + p;
    }
    return -1;
}

bool confirm(const Img& im, uint32_t site, const char* expect) {
    const long long anchor = prologueAnchor(im, site);
    if (anchor < 0) return false;
    int result = 0;   // 1 true, 2 false
    disasm(im, (uint64_t)anchor, (uint64_t)site + 12, [&](const Ins& k) {
        if (k.pc == site) { result = k.mn == expect ? 1 : 2; return false; }
        if (k.pc > site) { result = 2; return false; }
        return true;
    });
    return result == 1;
}

struct Vec { uint32_t site, handler; int vector; };

std::vector<size_t> findAll(const Img& im, const uint8_t* needle, size_t k, size_t from = 0,
                            size_t to = (size_t)-1) {
    std::vector<size_t> out;
    if (to > im.n) to = im.n;
    for (size_t i = from; i + k <= to; i++)
        if (memcmp(im.d + i, needle, k) == 0) out.push_back(i);
    return out;
}

std::vector<Vec> findVectors(const Img& im) {
    const uint64_t end = (uint64_t)im.base + im.n;
    std::vector<Vec> cand;
    static const uint8_t k23fc[2] = {0x23, 0xfc};
    for (size_t i : findAll(im, k23fc, 2)) {
        if (i + 10 <= im.n) {
            const uint32_t handler = im.w32(i + 2), slot = im.w32(i + 6);
            if (slot >= kVbr && slot < kVbrEnd && slot % 4 == 0 && handler >= im.base &&
                handler < end && handler % 2 == 0)
                cand.push_back({im.base + (uint32_t)i, handler, (int)((slot - kVbr) / 4)});
        }
    }
    for (int n = 0; n < 8; n++) {
        const uint16_t op = (uint16_t)(0x23c0 + n), load = (uint16_t)(0x203c + n * 0x200);
        const uint8_t opb[2] = {(uint8_t)(op >> 8), (uint8_t)op};
        const uint8_t ldb[2] = {(uint8_t)(load >> 8), (uint8_t)load};
        for (size_t i : findAll(im, opb, 2)) {
            if (i + 6 > im.n) continue;
            const uint32_t slot = im.w32(i + 2);
            if (!(slot >= kVbr && slot < kVbrEnd && slot % 4 == 0)) continue;
            const size_t lo = i > kVecRegBackscan ? i - kVecRegBackscan : 0;
            // window.rfind(load_op) over data[lo:i]
            long long j = -1;
            for (long long q = (long long)i - 2; q >= (long long)lo; q--)
                if (im.d[q] == ldb[0] && im.d[q + 1] == ldb[1]) { j = q - (long long)lo; break; }
            if (j >= 0 && (size_t)j + 6 <= i - lo) {
                const uint32_t handler = im.w32(lo + (size_t)j + 2);
                if (handler >= im.base && handler < end && handler % 2 == 0)
                    cand.push_back({im.base + (uint32_t)i, handler, (int)((slot - kVbr) / 4)});
            }
        }
    }
    std::vector<Vec> out;
    for (const Vec& c : cand)
        if (confirm(im, c.site, "move.l")) out.push_back(c);
    return out;
}

bool parseHex(const std::string& s, uint64_t* out) {
    if (s.empty()) return false;
    uint64_t v = 0;
    for (char ch : s) {
        int d;
        if (ch >= '0' && ch <= '9') d = ch - '0';
        else if (ch >= 'a' && ch <= 'f') d = ch - 'a' + 10;
        else if (ch >= 'A' && ch <= 'F') d = ch - 'A' + 10;
        else return false;
        v = v * 16 + (uint64_t)d;
    }
    *out = v;
    return true;
}

bool callTarget(std::string ops, uint64_t* out) {
    const size_t a = ops.find_first_not_of(" \t\n\r\f\v");
    const size_t b = ops.find_last_not_of(" \t\n\r\f\v");
    ops = a == std::string::npos ? std::string() : ops.substr(a, b - a + 1);
    auto ends = [&](const char* suf) {
        const size_t k = strlen(suf);
        return ops.size() >= k && ops.compare(ops.size() - k, k, suf) == 0;
    };
    if (!ops.empty() && ops[0] == '$' && ends(".l") && ops.size() >= 3)
        return parseHex(ops.substr(1, ops.size() - 3), out);
    if (!ops.empty() && ops[0] == '$' && ends("(pc)") && ops.size() >= 5)
        return parseHex(ops.substr(1, ops.size() - 5), out);
    return false;
}

void scanSpan(const Img& im, uint64_t start, uint16_t stop, std::set<uint64_t>& pcs,
              std::vector<uint64_t>& calls) {
    const uint64_t end = std::min<uint64_t>((uint64_t)im.base + im.n, start + kSpanMax);
    disasm(im, start, end, [&](const Ins& k) {
        pcs.insert(k.pc);
        if (k.mn == "jsr" || k.mn.compare(0, 3, "bsr") == 0) {
            uint64_t t;
            if (callTarget(k.ops, &t)) calls.push_back(t);
        }
        return k.first != stop;
    });
}

std::set<uint64_t> walk(const Img& im, uint64_t addr, int depth, uint16_t stop,
                        std::set<uint64_t>& visited) {
    if (visited.count(addr) || depth > kMaxIsrDepth) return {};
    visited.insert(addr);
    std::set<uint64_t> pcs;
    std::vector<uint64_t> calls;
    scanSpan(im, addr, stop, pcs, calls);
    for (uint64_t t : calls)
        if (t >= im.base && t < (uint64_t)im.base + im.n) {
            const std::set<uint64_t> sub = walk(im, t, depth + 1, kRts, visited);
            pcs.insert(sub.begin(), sub.end());
        }
    return pcs;
}

std::vector<uint32_t> callSites(const Img& im, uint32_t target) {
    std::set<uint32_t> out;
    const uint8_t t[4] = {(uint8_t)(target >> 24), (uint8_t)(target >> 16), (uint8_t)(target >> 8), (uint8_t)target};
    for (uint16_t op : {(uint16_t)0x4eb9, (uint16_t)0x4ef9}) {
        const uint8_t nd[6] = {(uint8_t)(op >> 8), (uint8_t)op, t[0], t[1], t[2], t[3]};
        for (size_t i : findAll(im, nd, 6)) out.insert(im.base + (uint32_t)i);
    }
    for (int an = 0; an < 8; an++) {
        const uint16_t lea = (uint16_t)(0x41f9 + an * 0x0200);
        const uint8_t nd[6] = {(uint8_t)(lea >> 8), (uint8_t)lea, t[0], t[1], t[2], t[3]};
        for (size_t i : findAll(im, nd, 6)) {
            const size_t ws = i + 6, we = std::min(im.n, i + 6 + 0x300);
            for (uint16_t op2 : {(uint16_t)(0x4e90 + an), (uint16_t)(0x4ec0 + an)}) {
                const uint8_t nd2[2] = {(uint8_t)(op2 >> 8), (uint8_t)op2};
                for (size_t j : findAll(im, nd2, 2, ws, we)) out.insert(im.base + (uint32_t)j);
            }
        }
    }
    return std::vector<uint32_t>(out.begin(), out.end());
}

bool immediateArg(const Img& im, uint32_t site, uint32_t* out) {
    const long long off = (long long)site - im.base;
    const long long lo = off - kGiveBackscan > 0 ? off - kGiveBackscan : 0;
    const long long len = off - lo;
    bool found = false;
    for (long long w = 0; w < len - 5; w++) {
        const size_t p = (size_t)(lo + w);
        if (im.d[p] == 0x48 && im.d[p + 1] == 0x79) { *out = im.w32(p + 2); found = true; }
    }
    return found;
}

}  // namespace

std::set<uint32_t> neverFakeSemaphores(const uint8_t* img, size_t n, uint32_t load,
                                       const std::set<int>& modeled, uint32_t give,
                                       uint32_t give_b) {
    const Img im{img, n, load};
    const std::vector<Vec> vectors = findVectors(im);
    std::map<uint32_t, std::set<uint64_t>> by_handler;
    std::map<int, std::set<uint64_t>> reach;
    for (const Vec& v : vectors) {
        auto it = by_handler.find(v.handler);
        if (it == by_handler.end()) {
            std::set<uint64_t> visited;
            it = by_handler.emplace(v.handler, walk(im, v.handler, 0, kRte, visited)).first;
        }
        reach[v.vector].insert(it->second.begin(), it->second.end());
    }
    std::set<uint64_t> all_isr, modeled_isr;
    for (const auto& kv : reach) {
        all_isr.insert(kv.second.begin(), kv.second.end());
        if (modeled.count(kv.first)) modeled_isr.insert(kv.second.begin(), kv.second.end());
    }
    std::set<uint32_t> never;
    for (uint32_t target : {give, give_b})
        for (uint32_t site : callSites(im, target)) {
            uint32_t sem;
            if (!immediateArg(im, site, &sem)) continue;
            if (!all_isr.count(site) || modeled_isr.count(site)) never.insert(sem);
        }
    return never;
}

std::string semscanDetail(const uint8_t* img, size_t n, uint32_t load, uint32_t give,
                          uint32_t give_b) {
    const Img im{img, n, load};
    std::string out;
    char b[64];
    const std::vector<Vec> vectors = findVectors(im);
    std::map<uint32_t, std::set<uint64_t>> by_handler;
    std::map<int, std::set<uint64_t>> reach;
    for (const Vec& v : vectors) {
        snprintf(b, sizeof b, "V %x %x %d\n", v.site, v.handler, v.vector);
        out += b;
        auto it = by_handler.find(v.handler);
        if (it == by_handler.end()) {
            std::set<uint64_t> visited;
            it = by_handler.emplace(v.handler, walk(im, v.handler, 0, kRte, visited)).first;
        }
        reach[v.vector].insert(it->second.begin(), it->second.end());
    }
    for (const auto& kv : reach) {
        snprintf(b, sizeof b, "R %d", kv.first);
        out += b;
        for (uint64_t pc : kv.second) {
            snprintf(b, sizeof b, " %llx", (unsigned long long)pc);
            out += b;
        }
        out += "\n";
    }
    for (uint32_t target : {give, give_b})
        for (uint32_t site : callSites(im, target)) {
            uint32_t sem;
            if (immediateArg(im, site, &sem)) snprintf(b, sizeof b, "C %x %x %x\n", target, site, sem);
            else snprintf(b, sizeof b, "C %x %x None\n", target, site);
            out += b;
        }
    return out;
}

}  // namespace cf
