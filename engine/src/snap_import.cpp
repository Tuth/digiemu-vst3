#include "snap_import.h"

#include <unicorn/unicorn.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>

namespace cf {

// ---------------------------------------------------------------------------
// inflate (RFC 1951), after zlib's own puff.c: small, not fast, exact.
// ---------------------------------------------------------------------------
namespace {

struct InState {
    const uint8_t* in;
    size_t inlen, incnt = 0;
    uint32_t bitbuf = 0;
    int bitcnt = 0;
    bool err = false;
    std::vector<uint8_t>* out;
};

int bits(InState& s, int need) {
    uint32_t val = s.bitbuf;
    while (s.bitcnt < need) {
        if (s.incnt == s.inlen) { s.err = true; return 0; }
        val |= (uint32_t)s.in[s.incnt++] << s.bitcnt;
        s.bitcnt += 8;
    }
    s.bitbuf = val >> need;
    s.bitcnt -= need;
    return (int)(val & ((1u << need) - 1));
}

struct Huffman {
    short count[16];
    short symbol[288];
};

// -> 0 complete, >0 incomplete, <0 over-subscribed (both legal in places).
int construct(Huffman& h, const short* length, int n) {
    for (int len = 0; len < 16; len++) h.count[len] = 0;
    for (int sym = 0; sym < n; sym++) h.count[length[sym]]++;
    if (h.count[0] == n) return 0;
    int left = 1;
    for (int len = 1; len < 16; len++) {
        left <<= 1;
        left -= h.count[len];
        if (left < 0) return left;
    }
    short offs[16];
    offs[1] = 0;
    for (int len = 1; len < 15; len++) offs[len + 1] = offs[len] + h.count[len];
    for (int sym = 0; sym < n; sym++)
        if (length[sym] != 0) h.symbol[offs[length[sym]]++] = (short)sym;
    return left;
}

int decode(InState& s, const Huffman& h) {
    int code = 0, first = 0, index = 0;
    for (int len = 1; len < 16; len++) {
        code |= bits(s, 1);
        if (s.err) return -1;
        const int count = h.count[len];
        if (code - count < first) return h.symbol[index + (code - first)];
        index += count;
        first += count;
        first <<= 1;
        code <<= 1;
    }
    return -10;
}

const short kLBase[29] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27,
                          31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
const short kLExt[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                         2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
const short kDBase[30] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129,
                          193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097,
                          6145, 8193, 12289, 16385, 24577};
const short kDExt[30] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6,
                         6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

bool codes(InState& s, const Huffman& lencode, const Huffman& distcode) {
    std::vector<uint8_t>& out = *s.out;
    for (;;) {
        int sym = decode(s, lencode);
        if (sym < 0) return false;
        if (sym < 256) {
            out.push_back((uint8_t)sym);
        } else if (sym == 256) {
            return true;
        } else {
            sym -= 257;
            if (sym >= 29) return false;
            const int len = kLBase[sym] + bits(s, kLExt[sym]);
            const int dsym = decode(s, distcode);
            if (dsym < 0 || dsym >= 30) return false;
            const size_t dist = (size_t)(kDBase[dsym] + bits(s, kDExt[dsym]));
            if (s.err || dist > out.size()) return false;
            const size_t from = out.size() - dist;
            for (int i = 0; i < len; i++) out.push_back(out[from + i]);
        }
    }
}

bool stored(InState& s) {
    s.bitbuf = 0;
    s.bitcnt = 0;
    if (s.incnt + 4 > s.inlen) return false;
    const unsigned len = s.in[s.incnt] | (s.in[s.incnt + 1] << 8);
    const unsigned nlen = s.in[s.incnt + 2] | (s.in[s.incnt + 3] << 8);
    s.incnt += 4;
    if (len != (~nlen & 0xffff)) return false;
    if (s.incnt + len > s.inlen) return false;
    s.out->insert(s.out->end(), s.in + s.incnt, s.in + s.incnt + len);
    s.incnt += len;
    return true;
}

bool fixedBlock(InState& s) {
    static Huffman lencode, distcode;
    static bool built = false;
    if (!built) {
        short lengths[288];
        int sym = 0;
        for (; sym < 144; sym++) lengths[sym] = 8;
        for (; sym < 256; sym++) lengths[sym] = 9;
        for (; sym < 280; sym++) lengths[sym] = 7;
        for (; sym < 288; sym++) lengths[sym] = 8;
        construct(lencode, lengths, 288);
        for (sym = 0; sym < 30; sym++) lengths[sym] = 5;
        construct(distcode, lengths, 30);
        built = true;
    }
    return codes(s, lencode, distcode);
}

bool dynamicBlock(InState& s) {
    static const short order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5,
                                    11, 4, 12, 3, 13, 2, 14, 1, 15};
    short lengths[320];
    const int nlen = bits(s, 5) + 257;
    const int ndist = bits(s, 5) + 1;
    const int ncode = bits(s, 4) + 4;
    if (s.err || nlen > 286 || ndist > 30) return false;
    int index = 0;
    for (; index < ncode; index++) lengths[order[index]] = (short)bits(s, 3);
    for (; index < 19; index++) lengths[order[index]] = 0;
    Huffman lencode, distcode;
    if (construct(lencode, lengths, 19) != 0) return false;
    index = 0;
    while (index < nlen + ndist) {
        int sym = decode(s, lencode);
        if (sym < 0) return false;
        if (sym < 16) {
            lengths[index++] = (short)sym;
        } else {
            short len = 0;
            if (sym == 16) {
                if (index == 0) return false;
                len = lengths[index - 1];
                sym = 3 + bits(s, 2);
            } else if (sym == 17) {
                sym = 3 + bits(s, 3);
            } else {
                sym = 11 + bits(s, 7);
            }
            if (s.err || index + sym > nlen + ndist) return false;
            while (sym--) lengths[index++] = len;
        }
    }
    if (lengths[256] == 0) return false;
    int err = construct(lencode, lengths, nlen);
    if (err < 0 || (err > 0 && nlen - lencode.count[0] != 1)) return false;
    err = construct(distcode, lengths + nlen, ndist);
    if (err < 0 || (err > 0 && ndist - distcode.count[0] != 1)) return false;
    return codes(s, lencode, distcode);
}

}  // namespace

bool zlibInflate(const uint8_t* src, size_t n, std::vector<uint8_t>& out) {
    out.clear();
    if (n < 6) return false;
    const unsigned cmf = src[0], flg = src[1];
    if ((cmf & 0x0F) != 8 || (cmf >> 4) > 7 || ((cmf << 8) | flg) % 31 != 0 || (flg & 0x20))
        return false;
    InState s{src + 2, n - 2};
    s.out = &out;
    int last;
    do {
        last = bits(s, 1);
        const int type = bits(s, 2);
        if (s.err) return false;
        bool ok;
        if (type == 0) ok = stored(s);
        else if (type == 1) ok = fixedBlock(s);
        else if (type == 2) ok = dynamicBlock(s);
        else ok = false;
        if (!ok || s.err) return false;
    } while (!last);
    // the Adler-32 trailer, big endian, on the next byte boundary
    const size_t at = 2 + s.incnt;
    if (at + 4 > n) return false;
    const uint32_t want = ((uint32_t)src[at] << 24) | ((uint32_t)src[at + 1] << 16) |
                          ((uint32_t)src[at + 2] << 8) | src[at + 3];
    uint32_t a = 1, b = 0;
    for (size_t i = 0; i < out.size(); i++) {
        a = (a + out[i]) % 65521;
        b = (b + a) % 65521;
    }
    return ((b << 16) | a) == want;
}

// ---------------------------------------------------------------------------
// The pickle subset: what the upstream's snapshots use (protocol 2..5, plain
// containers and scalars). Anything else is an error, never a guess.
// ---------------------------------------------------------------------------
namespace {

struct PV;
using PVP = std::shared_ptr<PV>;
struct PV {
    enum Type { None, Bool, Int, Float, Str, Bytes, List, Tuple, Dict, Mark } t = None;
    int64_t i = 0;
    double f = 0;
    std::string s;   // Str (UTF-8) or Bytes
    std::vector<PVP> items;
    std::vector<std::pair<PVP, PVP>> kv;
};

PVP mk(PV::Type t) {
    auto p = std::make_shared<PV>();
    p->t = t;
    return p;
}

struct Unpickler {
    const uint8_t* p;
    size_t n, pos = 0;
    std::string err;
    std::vector<PVP> stack;
    std::map<uint64_t, PVP> memo;

    bool need(size_t k) {
        if (pos + k > n) { err = "the snapshot is truncated"; return false; }
        return true;
    }
    uint64_t le(size_t k) {
        uint64_t v = 0;
        for (size_t j = 0; j < k; j++) v |= (uint64_t)p[pos + j] << (8 * j);
        pos += k;
        return v;
    }
    size_t markIndex() {
        for (size_t j = stack.size(); j-- > 0;)
            if (stack[j]->t == PV::Mark) return j;
        return (size_t)-1;
    }
    PVP pop() {
        if (stack.empty()) { err = "pickle stack underflow"; return nullptr; }
        PVP v = stack.back();
        stack.pop_back();
        return v;
    }

    PVP run() {
        while (pos < n) {
            const uint8_t op = p[pos++];
            switch (op) {
                case 0x80: if (!need(1)) return nullptr; pos += 1; break;     // PROTO
                case 0x95: if (!need(8)) return nullptr; pos += 8; break;     // FRAME
                case '(': stack.push_back(mk(PV::Mark)); break;
                case '.': {                                                   // STOP
                    if (stack.size() != 1) { err = "pickle ended with a bad stack"; return nullptr; }
                    return stack.back();
                }
                case '}': stack.push_back(mk(PV::Dict)); break;
                case ']': stack.push_back(mk(PV::List)); break;
                case ')': stack.push_back(mk(PV::Tuple)); break;
                case 0x8f: stack.push_back(mk(PV::List)); break;              // EMPTY_SET
                case 'N': stack.push_back(mk(PV::None)); break;
                case 0x88: case 0x89: {                                       // NEWTRUE/NEWFALSE
                    auto v = mk(PV::Bool);
                    v->i = op == 0x88;
                    stack.push_back(v);
                    break;
                }
                case 'J': case 'K': case 'M': {                               // BININT*
                    const size_t k = op == 'J' ? 4 : op == 'K' ? 1 : 2;
                    if (!need(k)) return nullptr;
                    auto v = mk(PV::Int);
                    const uint64_t u = le(k);
                    v->i = op == 'J' ? (int64_t)(int32_t)(uint32_t)u : (int64_t)u;
                    stack.push_back(v);
                    break;
                }
                case 0x8a: case 0x8b: {                                       // LONG1/LONG4
                    const size_t lk = op == 0x8a ? 1 : 4;
                    if (!need(lk)) return nullptr;
                    const size_t k = (size_t)le(lk);
                    if (k > 8) { err = "a pickle integer wider than 64 bits"; return nullptr; }
                    if (!need(k)) return nullptr;
                    uint64_t u = le(k);
                    if (k > 0 && k < 8 && (u >> (8 * k - 1)) & 1) u |= ~0ull << (8 * k);
                    auto v = mk(PV::Int);
                    v->i = (int64_t)u;
                    stack.push_back(v);
                    break;
                }
                case 'G': {                                                   // BINFLOAT (BE)
                    if (!need(8)) return nullptr;
                    uint64_t u = 0;
                    for (int j = 0; j < 8; j++) u = (u << 8) | p[pos + j];
                    pos += 8;
                    auto v = mk(PV::Float);
                    memcpy(&v->f, &u, 8);
                    stack.push_back(v);
                    break;
                }
                case 0x8c: case 'X': case 0x8d:                               // str
                case 'C': case 'B': case 0x8e: case 0x96: {                   // bytes
                    const size_t lk = (op == 0x8c || op == 'C') ? 1
                                      : (op == 'X' || op == 'B') ? 4 : 8;
                    if (!need(lk)) return nullptr;
                    const uint64_t k = le(lk);
                    if (k > n || !need((size_t)k)) return nullptr;
                    const bool is_str = op == 0x8c || op == 'X' || op == 0x8d;
                    auto v = mk(is_str ? PV::Str : PV::Bytes);
                    v->s.assign((const char*)p + pos, (size_t)k);
                    pos += (size_t)k;
                    stack.push_back(v);
                    break;
                }
                case 0x94:                                                    // MEMOIZE
                    if (stack.empty()) { err = "MEMOIZE on an empty stack"; return nullptr; }
                    memo[memo.size()] = stack.back();
                    break;
                case 'q': case 'r': {                                         // BINPUT
                    const size_t k = op == 'q' ? 1 : 4;
                    if (!need(k) || stack.empty()) { err = "bad BINPUT"; return nullptr; }
                    memo[le(k)] = stack.back();
                    break;
                }
                case 'h': case 'j': {                                         // BINGET
                    const size_t k = op == 'h' ? 1 : 4;
                    if (!need(k)) return nullptr;
                    auto it = memo.find(le(k));
                    if (it == memo.end()) { err = "BINGET of an unknown memo"; return nullptr; }
                    stack.push_back(it->second);
                    break;
                }
                case '0': if (!pop()) return nullptr; break;                  // POP
                case '2':                                                     // DUP
                    if (stack.empty()) { err = "DUP on an empty stack"; return nullptr; }
                    stack.push_back(stack.back());
                    break;
                case '1': {                                                   // POP_MARK
                    const size_t m = markIndex();
                    if (m == (size_t)-1) { err = "POP_MARK without a mark"; return nullptr; }
                    stack.resize(m);
                    break;
                }
                case 0x85: case 0x86: case 0x87: {                            // TUPLE1..3
                    const size_t k = (size_t)(op - 0x84);
                    if (stack.size() < k) { err = "pickle stack underflow"; return nullptr; }
                    auto v = mk(PV::Tuple);
                    v->items.assign(stack.end() - k, stack.end());
                    stack.resize(stack.size() - k);
                    stack.push_back(v);
                    break;
                }
                case 't': case 'l': case 'd': case 0x91: {                    // TUPLE LIST DICT FROZENSET
                    const size_t m = markIndex();
                    if (m == (size_t)-1) { err = "a container without a mark"; return nullptr; }
                    auto v = mk(op == 'd' ? PV::Dict : op == 't' ? PV::Tuple : PV::List);
                    if (op == 'd') {
                        if ((stack.size() - m - 1) % 2) { err = "an odd DICT"; return nullptr; }
                        for (size_t j = m + 1; j < stack.size(); j += 2)
                            v->kv.push_back({stack[j], stack[j + 1]});
                    } else {
                        v->items.assign(stack.begin() + m + 1, stack.end());
                    }
                    stack.resize(m);
                    stack.push_back(v);
                    break;
                }
                case 'a': {                                                   // APPEND
                    PVP x = pop();
                    if (!x || stack.empty() || stack.back()->t != PV::List) { err = "bad APPEND"; return nullptr; }
                    stack.back()->items.push_back(x);
                    break;
                }
                case 'e': case 0x90: {                                        // APPENDS ADDITEMS
                    const size_t m = markIndex();
                    if (m == (size_t)-1 || m == 0 || stack[m - 1]->t != PV::List) { err = "bad APPENDS"; return nullptr; }
                    auto& dst = stack[m - 1]->items;
                    dst.insert(dst.end(), stack.begin() + m + 1, stack.end());
                    stack.resize(m);
                    break;
                }
                case 's': {                                                   // SETITEM
                    PVP val = pop(), key = pop();
                    if (!val || !key || stack.empty() || stack.back()->t != PV::Dict) { err = "bad SETITEM"; return nullptr; }
                    stack.back()->kv.push_back({key, val});
                    break;
                }
                case 'u': {                                                   // SETITEMS
                    const size_t m = markIndex();
                    if (m == (size_t)-1 || m == 0 || stack[m - 1]->t != PV::Dict ||
                        (stack.size() - m - 1) % 2) { err = "bad SETITEMS"; return nullptr; }
                    auto& dst = stack[m - 1]->kv;
                    for (size_t j = m + 1; j < stack.size(); j += 2) dst.push_back({stack[j], stack[j + 1]});
                    stack.resize(m);
                    break;
                }
                default: {
                    char b[64];
                    snprintf(b, sizeof(b), "unsupported pickle opcode 0x%02X at %zu", op, pos - 1);
                    err = b;
                    return nullptr;
                }
            }
            if (!err.empty()) return nullptr;
        }
        err = "the snapshot has no STOP";
        return nullptr;
    }
};

// Python truthiness, for the exporter's `x or default`.
bool truthy(const PVP& v) {
    if (!v) return false;
    switch (v->t) {
        case PV::None: return false;
        case PV::Bool: case PV::Int: return v->i != 0;
        case PV::Float: return v->f != 0.0;
        case PV::Str: case PV::Bytes: return !v->s.empty();
        case PV::List: case PV::Tuple: return !v->items.empty();
        case PV::Dict: return !v->kv.empty();
        default: return true;
    }
}

PVP get(const PVP& d, const char* key) {
    if (!d || d->t != PV::Dict) return nullptr;
    PVP found;
    for (const auto& e : d->kv)          // the last assignment wins, as in Python
        if (e.first->t == PV::Str && e.first->s == key) found = e.second;
    return found;
}

// Python int(v).
bool toInt(const PVP& v, int64_t& out) {
    if (!v) return false;
    switch (v->t) {
        case PV::Int: case PV::Bool: out = v->i; return true;
        case PV::Float: out = (int64_t)v->f; return true;
        case PV::Str: {
            const std::string& s = v->s;
            if (s.empty()) return false;
            size_t j = 0;
            bool neg = false;
            if (s[0] == '-' || s[0] == '+') { neg = s[0] == '-'; j = 1; }
            if (j == s.size()) return false;
            int64_t x = 0;
            for (; j < s.size(); j++) {
                if (s[j] < '0' || s[j] > '9') return false;
                x = x * 10 + (s[j] - '0');
            }
            out = neg ? -x : x;
            return true;
        }
        default: return false;
    }
}

// Python float(v).
bool toFloat(const PVP& v, double& out) {
    if (!v) return false;
    if (v->t == PV::Float) { out = v->f; return true; }
    if (v->t == PV::Int || v->t == PV::Bool) { out = (double)v->i; return true; }
    return false;
}

constexpr size_t kPage = 0x100000;

void put32(std::vector<uint8_t>& o, uint32_t v) {
    for (int j = 0; j < 4; j++) o.push_back((uint8_t)(v >> (8 * j)));
}
void put64(std::vector<uint8_t>& o, uint64_t v) {
    for (int j = 0; j < 8; j++) o.push_back((uint8_t)(v >> (8 * j)));
}

// snap_export2.decode_page: zlib if it inflates, else the raw bytes.
bool decodePage(const PVP& v, std::vector<uint8_t>& out, std::string* err) {
    if (!v || (v->t != PV::Bytes && v->t != PV::Str)) {
        if (err) *err = "a page is not bytes";
        return false;
    }
    std::string raw;
    if (v->t == PV::Str) {                       // str -> latin-1
        const std::string& s = v->s;
        for (size_t j = 0; j < s.size();) {
            const uint8_t c = (uint8_t)s[j];
            if (c < 0x80) { raw.push_back((char)c); j++; }
            else if ((c & 0xE0) == 0xC0 && j + 1 < s.size() && c <= 0xC3) {
                raw.push_back((char)(((c & 0x1F) << 6) | ((uint8_t)s[j + 1] & 0x3F)));
                j += 2;
            } else { if (err) *err = "a page string is not latin-1"; return false; }
        }
    }
    const std::string& b = v->t == PV::Str ? raw : v->s;
    if (!zlibInflate((const uint8_t*)b.data(), b.size(), out))
        out.assign(b.begin(), b.end());
    if (out.size() != kPage) {
        if (err) *err = "a page is " + std::to_string(out.size()) + " bytes, not 1 MiB";
        return false;
    }
    return true;
}

struct CoreIn {
    PVP ranges, pages, regs, mmio, ctl;
};

bool writeCore(std::vector<uint8_t>& o, const CoreIn& c, std::string* err) {
    static const char* kRegs[] = {"d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7",
                                  "a0", "a1", "a2", "a3", "a4", "a5", "a6", "a7",
                                  "pc", "sr"};
    auto fail = [&](const std::string& m) { if (err) *err = m; return false; };
    // ranges: [(int(base), PAGE) for base in all_mapped or []], in order
    std::vector<int64_t> ranges;
    if (truthy(c.ranges)) {
        if (c.ranges->t != PV::List && c.ranges->t != PV::Tuple) return fail("the mapped ranges are not a list");
        for (const auto& b : c.ranges->items) {
            int64_t x;
            if (!toInt(b, x)) return fail("a mapped range is not an int");
            ranges.push_back(x);
        }
    }
    // pages: sorted by base
    if (!c.pages || c.pages->t != PV::Dict) return fail("the pages are missing");
    std::vector<std::pair<int64_t, PVP>> pages;
    for (const auto& e : c.pages->kv) {
        int64_t base;
        if (e.first->t != PV::Int || !toInt(e.first, base)) return fail("a page base is not an int");
        pages.push_back({base, e.second});
    }
    std::stable_sort(pages.begin(), pages.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });
    // registers, in the exporter's order, as Unicorn's m68k ids
    if (!c.regs || c.regs->t != PV::Dict) return fail("the registers are missing");
    std::vector<std::pair<uint32_t, uint64_t>> regs;
    for (int j = 0; j < 18; j++) {
        int64_t v;
        if (!toInt(get(c.regs, kRegs[j]), v)) return fail(std::string("the register ") + kRegs[j] + " is missing");
        uint32_t id = j < 8 ? UC_M68K_REG_D0 + j : j < 16 ? UC_M68K_REG_A0 + (j - 8)
                      : j == 16 ? UC_M68K_REG_PC : UC_M68K_REG_SR;
        regs.push_back({id, (uint64_t)v & 0xFFFFFFFFull});
    }
    // {int(a): int(v) & 0xFFFFFFFF}, sorted
    auto intMap = [&](const PVP& d, std::vector<std::pair<int64_t, uint32_t>>& out,
                      const char* what) {
        if (!truthy(d)) return true;
        if (d->t != PV::Dict) return fail(std::string("the ") + what + " is not a dict");
        std::map<int64_t, uint32_t> m;     // later keys overwrite, as a dict does
        for (const auto& e : d->kv) {
            int64_t a, v;
            if (!toInt(e.first, a) || !toInt(e.second, v)) return fail(std::string("a bad ") + what + " entry");
            m[a] = (uint32_t)((uint64_t)v & 0xFFFFFFFFull);
        }
        out.assign(m.begin(), m.end());
        return true;
    };
    std::vector<std::pair<int64_t, uint32_t>> mmio, ctl;
    if (!intMap(c.mmio, mmio, "mmio") || !intMap(c.ctl, ctl, "ctlregs")) return false;

    put32(o, (uint32_t)ranges.size());
    put32(o, (uint32_t)pages.size());
    put32(o, (uint32_t)regs.size());
    put32(o, (uint32_t)mmio.size());
    put32(o, (uint32_t)ctl.size());
    for (int64_t b : ranges) { put64(o, (uint64_t)b); put64(o, kPage); }
    std::vector<uint8_t> page;
    for (const auto& pg : pages) {
        if (!decodePage(pg.second, page, err)) return false;
        put64(o, (uint64_t)pg.first);
        o.insert(o.end(), page.begin(), page.end());
    }
    for (const auto& r : regs) { put32(o, r.first); put64(o, r.second); }
    for (const auto& m : mmio) { put64(o, (uint64_t)m.first); put32(o, m.second); }
    for (const auto& m : ctl) { put32(o, (uint32_t)m.first); put32(o, m.second); }
    return true;
}

}  // namespace

bool importSnapshot(const std::vector<uint8_t>& snap, std::vector<uint8_t>& out,
                    std::string* err) {
    out.clear();
    Unpickler u{snap.data(), snap.size()};
    PVP blob = u.run();
    if (!blob) {
        if (err) *err = u.err;
        return false;
    }
    if (blob->t != PV::Dict) {
        if (err) *err = "the snapshot is not a dict";
        return false;
    }
    {
        // emu/snapshot.py refuses another checkpoint version; so do we.
        int64_t ver = 0;
        PVP v = get(blob, "checkpoint_version");
        if (v && (!toInt(v, ver) || ver != 2)) {
            if (err) *err = "the snapshot's checkpoint version is " + std::to_string(ver) + ", not 2";
            return false;
        }
    }
    std::vector<CoreIn> cores;
    cores.push_back({get(blob, "all_mapped"), get(blob, "pages"), get(blob, "regs"),
                     get(blob, "mmio"), get(blob, "ctlregs")});
    PVP comps = truthy(get(blob, "components")) ? get(blob, "components") : nullptr;
    PVP dsp = get(comps, "dsplink");
    if (truthy(dsp))
        cores.push_back({get(dsp, "mapped"), get(dsp, "pages"), get(dsp, "regs"),
                         get(dsp, "mmio"), get(dsp, "ctlregs")});
    uint32_t total_pages = 0;
    for (const auto& c : cores) {
        if (!c.pages || c.pages->t != PV::Dict) {
            if (err) *err = "a core has no pages";
            return false;
        }
        total_pages += (uint32_t)c.pages->kv.size();
    }

    // the timers' countdowns (snap_export2.timers_state)
    std::vector<double> timers;
    {
        PVP found = comps && comps->t == PV::Dict ? get(comps, "timers") : nullptr;
        if (!truthy(found)) {
            found = nullptr;
            PVP extra = get(blob, "extra");
            if (truthy(extra) && extra->t == PV::Dict) {
                for (const auto& e : extra->kv) {
                    const PVP& v = e.second;
                    PVP type = get(v, "type");
                    bool has_sources = false;
                    if (v->t == PV::Dict)
                        for (const auto& k : v->kv)
                            if (k.first->t == PV::Str && k.first->s == "sources") has_sources = true;
                    if (v->t == PV::Dict && type && type->t == PV::Str && type->s == "Timers" && has_sources) {
                        found = v;
                        break;
                    }
                }
            }
        }
        if (truthy(found)) {
            PVP sources = get(found, "sources");
            if (truthy(sources)) {
                for (const auto& src : sources->items) {
                    double now = 0.0;
                    PVP nv = get(src, "now");
                    if (truthy(nv) && !toFloat(nv, now)) {
                        if (err) *err = "a timer's clock is not a number";
                        return false;
                    }
                    PVP nxt = get(src, "next");
                    const size_t len = truthy(nxt) ? nxt->items.size() : 0;
                    for (size_t j = 0; j < 4; j++) {
                        PVP v = j < len ? nxt->items[j] : nullptr;
                        if (!v || v->t == PV::None) {
                            timers.push_back(-1.0);
                        } else {
                            double d;
                            if (!toFloat(v, d)) {
                                if (err) *err = "a timer's deadline is not a number";
                                return false;
                            }
                            timers.push_back(d - now);
                        }
                    }
                }
            }
        }
    }

    out.reserve((size_t)total_pages * (kPage + 8) + 4096);
    const char magic[] = "DGNATIVE2";
    out.insert(out.end(), magic, magic + 9);
    put32(out, (uint32_t)cores.size());
    put32(out, total_pages);
    out.insert(out.end(), {'D', 'G', 'T', 'M'});
    put32(out, (uint32_t)timers.size());
    for (double d : timers) {
        uint64_t u;
        memcpy(&u, &d, 8);
        put64(out, u);
    }
    for (const auto& c : cores)
        if (!writeCore(out, c, err)) return false;
    // M12b: the UART8 TX channel's queued completions (the upstream's
    // TxChannel.pending, restored by restore_checkpoint_state). A snapshot
    // saved with one queued leaves the firmware waiting for that vector
    // 155 before it starts channel 35 again; dropping it starves every
    // task behind the console's free-space loop. Only written when
    // non-zero: other images stay byte-identical to snap_export2.py.
    {
        PVP tx = comps && comps->t == PV::Dict ? get(comps, "edma_tx") : nullptr;
        int64_t pending = 0;
        if (truthy(tx)) {
            PVP pv = get(tx, "pending");
            if (truthy(pv) && !toInt(pv, pending)) {
                if (err) *err = "the TX channel's pending count is not a number";
                return false;
            }
        }
        if (pending > 0) {
            out.insert(out.end(), {'D', 'G', 'T', 'X'});
            put32(out, (uint32_t)pending);
        }
    }
    return true;
}

bool importSnapshotFile(const std::string& path, std::vector<uint8_t>& out,
                        std::string* err) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) {
        if (err) *err = "cannot open " + path;
        return false;
    }
    std::vector<uint8_t> snap;
    uint8_t buf[65536];
    size_t k;
    while ((k = fread(buf, 1, sizeof(buf), f)) > 0) snap.insert(snap.end(), buf, buf + k);
    fclose(f);
    return importSnapshot(snap, out, err);
}

}  // namespace cf
