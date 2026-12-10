// The soft-float HLE (emu/softfloat.py) and its per-image resolution
// (emu/symbols.py, the sf_* rules). See cf_softfloat.h.

#include "cf_softfloat.h"

#include "cf_engine.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace cf {

// ---------------------------------------------------------------------------
// SHA-256 (FIPS 180-4), for the signatures' digests.
// ---------------------------------------------------------------------------

namespace {

const uint32_t kK[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

inline uint32_t rotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }

void sha256Block(uint32_t h[8], const uint8_t* p) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++)
        w[i] = ((uint32_t)p[4 * i] << 24) | ((uint32_t)p[4 * i + 1] << 16) |
               ((uint32_t)p[4 * i + 2] << 8) | p[4 * i + 3];
    for (int i = 16; i < 64; i++) {
        const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
        const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; i++) {
        const uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
        const uint32_t ch = (e & f) ^ (~e & g);
        const uint32_t t1 = hh + S1 + ch + kK[i] + w[i];
        const uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
        const uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
        const uint32_t t2 = S0 + mj;
        hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
}

}  // namespace

void sha256(const uint8_t* data, size_t len, uint8_t out[32]) {
    uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                     0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    size_t i = 0;
    for (; i + 64 <= len; i += 64) sha256Block(h, data + i);
    uint8_t tail[128] = {0};
    const size_t rem = len - i;
    std::memcpy(tail, data + i, rem);
    tail[rem] = 0x80;
    const size_t blocks = (rem + 9 <= 64) ? 1 : 2;
    const uint64_t bits = (uint64_t)len * 8;
    for (int k = 0; k < 8; k++) tail[blocks * 64 - 1 - k] = (uint8_t)(bits >> (8 * k));
    for (size_t b = 0; b < blocks; b++) sha256Block(h, tail + 64 * b);
    for (int k = 0; k < 8; k++) {
        out[4 * k] = (uint8_t)(h[k] >> 24);
        out[4 * k + 1] = (uint8_t)(h[k] >> 16);
        out[4 * k + 2] = (uint8_t)(h[k] >> 8);
        out[4 * k + 3] = (uint8_t)h[k];
    }
}

// ---------------------------------------------------------------------------
// The signatures (emu/symbols.py's H: `n` bytes, wildcard offsets, a fixed
// anchor 'OFF:HEX', and the first 128 bits of SHA-256 over the fixed bytes in
// order). A Sig must match exactly once; AnyOf takes the first that does.
// ---------------------------------------------------------------------------

namespace {

struct Hsig {
    int n;
    const char* wild;      // "20-23,34-37" or ""
    int anchor_off;
    const char* anchor;    // hex
    const char* digest;    // 32 hex digits
};

int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

std::vector<uint8_t> fromHex(const char* s) {
    std::vector<uint8_t> out;
    for (; s[0] && s[1]; s += 2) out.push_back((uint8_t)(hexval(s[0]) * 16 + hexval(s[1])));
    return out;
}

std::vector<bool> wildMask(int n, const char* text) {
    std::vector<bool> w((size_t)n, false);
    const char* p = text;
    while (*p) {
        int a = (int)strtol(p, (char**)&p, 10), b = a;
        if (*p == '-') b = (int)strtol(p + 1, (char**)&p, 10);
        for (int k = a; k <= b && k < n; k++) if (k >= 0) w[(size_t)k] = true;
        if (*p == ',') p++;
        else if (*p) break;
    }
    return w;
}

// -> every offset where `sig` matches in img.
std::vector<size_t> positions(const uint8_t* img, size_t len, const Hsig& sig) {
    std::vector<size_t> out;
    const std::vector<uint8_t> anchor = fromHex(sig.anchor);
    const std::vector<uint8_t> want = fromHex(sig.digest);
    const std::vector<bool> wild = wildMask(sig.n, sig.wild);
    if (anchor.empty() || len < (size_t)sig.n) return out;
    std::vector<uint8_t> fixed;
    fixed.reserve((size_t)sig.n);
    for (size_t i = 0; i + anchor.size() <= len; i++) {
        if (img[i] != anchor[0] || std::memcmp(img + i, anchor.data(), anchor.size()) != 0) continue;
        if (i < (size_t)sig.anchor_off) continue;
        const size_t p = i - (size_t)sig.anchor_off;
        if (p + (size_t)sig.n > len) continue;
        fixed.clear();
        for (int k = 0; k < sig.n; k++)
            if (!wild[(size_t)k]) fixed.push_back(img[p + (size_t)k]);
        uint8_t d[32];
        sha256(fixed.data(), fixed.size(), d);
        if (std::memcmp(d, want.data(), want.size()) == 0) out.push_back(p);
    }
    return out;
}

// The first alternative with exactly one match. -> its guest address, or 0.
uint32_t resolveAny(const uint8_t* img, size_t len, uint32_t load, const Hsig* alts, int n_alts) {
    for (int a = 0; a < n_alts; a++) {
        const std::vector<size_t> hits = positions(img, len, alts[a]);
        if (hits.size() == 1) return load + (uint32_t)hits[0];
    }
    return 0;
}

// emu/symbols.py, verbatim.
const Hsig kMul[] = {{64, "", 49, "0000c208", "65dc2cddd0bb852a361287e2caca5ef0"}};
const Hsig kSub[] = {{64, "", 2, "001f0008", "0c8c629129804137e8eae8243e121acf"}};
const Hsig kAdd[] = {{64, "", 15, "0c2040d0", "e3300e2146aed7566d19e94df97f3e20"}};
const Hsig kDiv[] = {{64, "", 50, "00b00881", "0ec8962845eceb70528bf5fd71606fa0"}};
const Hsig kAbs[] = {{64, "", 5, "80001f4e", "c03e5c8ced5365e71f858e7689fee2d5"}};
const Hsig kFix[] = {{64, "20-23,34-37,58-61", 9, "082f3c4f", "b48571c2b875caf1c9d7a717765ba77c"},
                     {32, "", 9, "bafdac2e", "e9adf5475ce29ed2ee2d7bd7bfae80ce"}};
const Hsig kCmp[] = {{64, "", 18, "fffffd46", "83b3b9032ee430cbaec26f2c09c4e7e0"},
                     {48, "", 17, "0c2c0002", "dd800cd77b9f7a22451918d0246263c5"}};

}  // namespace

int SoftFloatEntries::found() const {
    return (mulsf3 != 0) + (subsf3 != 0) + (addsf3 != 0) + (divsf3 != 0) + (abssf2 != 0) +
           (fixsfsi != 0) + (cmpsf2 != 0);
}

SoftFloatEntries resolveSoftFloat(const uint8_t* img, size_t len, uint32_t load) {
    SoftFloatEntries e;
    e.mulsf3 = resolveAny(img, len, load, kMul, 1);
    e.subsf3 = resolveAny(img, len, load, kSub, 1);
    e.addsf3 = resolveAny(img, len, load, kAdd, 1);
    e.divsf3 = resolveAny(img, len, load, kDiv, 1);
    e.abssf2 = resolveAny(img, len, load, kAbs, 1);
    e.fixsfsi = resolveAny(img, len, load, kFix, 2);
    e.cmpsf2 = resolveAny(img, len, load, kCmp, 2);
    return e;
}

// ---------------------------------------------------------------------------
// The handlers (emu/softfloat.py's install/make, rule for rule).
// ---------------------------------------------------------------------------

namespace {

SoftFloatStats g_stats;

enum Op { kOpMul, kOpSub, kOpAdd, kOpDiv, kOpAbs, kOpFix, kOpCmp };

struct Hook {
    Core* core;
    Op op;
};

const double kTiny = 1.1754943508222875e-38;   // 2.0 ** -126
const double kMax = 3.4028235e38;              // the Python literal, as a double

// _fast: finite (within the literal's bound) and zero or normal.
inline bool fast(double x) {
    return -kMax <= x && x <= kMax && (x == 0.0 || std::fabs(x) >= kTiny);
}

inline double asFloat(uint32_t bits) {
    float f;
    std::memcpy(&f, &bits, 4);
    return (double)f;
}

void onEntry(uc_engine*, uint64_t, uint32_t, void* user) {
    Hook* h = static_cast<Hook*>(user);
    Core& core = *h->core;
    const int arity = (h->op == kOpAbs || h->op == kOpFix) ? 1 : 2;
    const uint32_t sp = core.reg(UC_M68K_REG_A7);
    uint8_t raw[12] = {0};
    if (!core.read(sp, raw, (size_t)(4 + 4 * arity))) return;
    auto be = [&](int o) {
        return ((uint32_t)raw[o] << 24) | ((uint32_t)raw[o + 1] << 16) |
               ((uint32_t)raw[o + 2] << 8) | raw[o + 3];
    };
    const uint32_t ret = be(0);
    const double a = asFloat(be(4));
    const double b = arity == 2 ? asFloat(be(8)) : 0.0;
    if (!fast(a) || (arity == 2 && !fast(b))) {
        g_stats.deferred++;
        return;                       // the real routine runs
    }
    uint32_t out = 0;
    bool is_float = true;
    double r = 0.0;
    switch (h->op) {
        case kOpMul: r = a * b; break;
        case kOpSub: r = a - b; break;
        case kOpAdd: r = a + b; break;
        case kOpDiv:
            if (b == 0.0) {
                // _div: 0/0 is nan; x/0 is a signed infinity - neither is
                // fast, so both defer below.
                r = (a == 0.0) ? std::nan("") : std::copysign(INFINITY, a) * std::copysign(1.0, b);
            } else {
                r = a / b;
            }
            break;
        case kOpAbs: r = std::fabs(a); break;
        case kOpFix:
            is_float = false;
            if (!(-2147483648.0 <= a && a < 2147483648.0)) {
                g_stats.deferred++;
                return;
            }
            out = (uint32_t)(int64_t)a;    // truncation toward zero
            break;
        case kOpCmp:
            is_float = false;
            out = (uint32_t)((a > b) - (a < b));
            break;
    }
    if (is_float) {
        if (!(fast(r) && r != 0.0)) {
            g_stats.deferred++;
            return;                   // signed zero / overflow: the firmware decides
        }
        const float f = (float)r;     // struct.pack('>f'): one rounding to binary32
        if (std::isinf(f)) {          // Python raises there; the routine runs instead
            g_stats.deferred++;
            return;
        }
        std::memcpy(&out, &f, 4);
    }
    core.setReg(UC_M68K_REG_D0, out);
    core.setReg(UC_M68K_REG_A7, sp + 4);
    core.setReg(UC_M68K_REG_PC, ret);
    g_stats.hits[h->op]++;
}

}  // namespace

const SoftFloatStats& softFloatStats() { return g_stats; }

int installSoftFloat(Core& core, const SoftFloatEntries& e,
                     std::vector<std::shared_ptr<void>>& owner, std::string* why) {
    const struct {
        uint32_t addr;
        Op op;
        const char* name;
    } table[] = {{e.mulsf3, kOpMul, "mulsf3"}, {e.subsf3, kOpSub, "subsf3"},
                 {e.addsf3, kOpAdd, "addsf3"}, {e.divsf3, kOpDiv, "divsf3"},
                 {e.abssf2, kOpAbs, "abssf2"}, {e.fixsfsi, kOpFix, "fixsfsi"},
                 {e.cmpsf2, kOpCmp, "cmpsf2"}};
    int n = 0;
    std::string text;
    for (const auto& t : table) {
        char buf[48];
        if (!t.addr) {
            snprintf(buf, sizeof buf, " %s=-", t.name);
            text += buf;
            continue;
        }
        // One hook context per routine, owned by the machine.
        auto h = std::make_shared<Hook>(Hook{&core, t.op});
        if (!core.installCodeHook(t.addr, t.addr, onEntry, h.get())) continue;
        owner.push_back(h);
        snprintf(buf, sizeof buf, " %s=0x%08X", t.name, t.addr);
        text += buf;
        n++;
    }
    if (why) *why = text;
    return n;
}

}  // namespace cf
