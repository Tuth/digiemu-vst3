// M12d: emu/symbols.py's rules, natively (cf_symbols.h). Each rule below is
// the upstream class of the same name; the table is cf_symbols_table.inc.
#include "cf_symbols.h"

#include <cstring>
#include <set>
#include <sstream>

#include "cf_softfloat.h"   // cf::sha256

namespace cf {

#include "cf_symbols_table.inc"

namespace {

using Bytes = std::vector<uint8_t>;
using Got = std::map<std::string, Profile::Value>;

Bytes unhex(const std::string& s) {
    Bytes b;
    for (size_t i = 0; i + 1 < s.size(); i += 2)
        b.push_back((uint8_t)std::stoul(s.substr(i, 2), nullptr, 16));
    return b;
}

std::vector<size_t> findAll(const uint8_t* img, size_t n, const Bytes& needle) {
    std::vector<size_t> out;
    if (needle.empty() || needle.size() > n) return out;
    const size_t last = n - needle.size();
    const uint8_t first = needle[0];
    for (size_t i = 0; i <= last;) {
        const void* p = memchr(img + i, first, last - i + 1);
        if (!p) break;
        const size_t k = (size_t)((const uint8_t*)p - img);
        if (memcmp(img + k, needle.data(), needle.size()) == 0) out.push_back(k);
        i = k + 1;
    }
    return out;
}

uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

Bytes pack32(int64_t v) {
    const uint32_t u = (uint32_t)v;
    return {(uint8_t)(u >> 24), (uint8_t)(u >> 16), (uint8_t)(u >> 8), (uint8_t)u};
}

// The upstream's H: n bytes, wildcards, an anchor, 128 bits of SHA-256.
struct H {
    size_t n = 0;
    std::vector<std::pair<size_t, size_t>> runs;
    long anchor_off = -1;
    Bytes anchor;
    Bytes digest;   // 16 bytes

    bool matchesAt(const uint8_t* img, size_t len, long long p) const {
        if (p < 0 || (size_t)p + n > len) return false;
        if (anchor_off >= 0 &&
            memcmp(img + p + anchor_off, anchor.data(), anchor.size()) != 0)
            return false;
        Bytes fixed;
        for (const auto& r : runs) fixed.insert(fixed.end(), img + p + r.first, img + p + r.second);
        uint8_t h[32];
        sha256(fixed.data(), fixed.size(), h);
        return memcmp(h, digest.data(), 16) == 0;
    }
    std::vector<size_t> positions(const uint8_t* img, size_t len) const {
        std::vector<size_t> out;
        for (size_t i : findAll(img, len, anchor)) {
            const long long p = (long long)i - anchor_off;
            if (matchesAt(img, len, p)) out.push_back((size_t)p);
        }
        return out;
    }
};

struct Ctx {
    const uint8_t* img;
    size_t n;
    int64_t load;
    const Got& got;
};

class Tokens {
public:
    explicit Tokens(const char* s) { std::istringstream is(s); std::string t; while (is >> t) v_.push_back(t); }
    std::string next() { return i_ < v_.size() ? v_[i_++] : std::string(); }
    long long num() { return std::stoll(next(), nullptr, 0); }
private:
    std::vector<std::string> v_;
    size_t i_ = 0;
};

H readH(Tokens& t) {
    H h;
    h.n = (size_t)t.num();
    std::set<size_t> wild;
    const std::string w = t.next();
    if (w != "-") {
        std::istringstream is(w);
        std::string part;
        while (std::getline(is, part, ',')) {
            const size_t dash = part.find('-');
            const size_t a = std::stoul(part.substr(0, dash));
            const size_t b = dash == std::string::npos ? a : std::stoul(part.substr(dash + 1));
            for (size_t k = a; k <= b; k++) wild.insert(k);
        }
    }
    size_t start = (size_t)-1;
    for (size_t k = 0; k <= h.n; k++) {
        const bool fixed = k < h.n && !wild.count(k);
        if (fixed && start == (size_t)-1) start = k;
        else if (!fixed && start != (size_t)-1) { h.runs.push_back({start, k}); start = (size_t)-1; }
    }
    h.anchor_off = (long)t.num();
    const std::string a = t.next();
    if (a != "-") h.anchor = unhex(a);
    h.digest = unhex(t.next());
    return h;
}

using Val = Profile::Value;

Val scalar(int64_t v) { Val r; r.ok = true; r.v = {v}; return r; }
Val tupleOf(const std::vector<int64_t>& v) { Val r; r.ok = true; r.tuple = true; r.v = v; return r; }

const Val& lookup(const Ctx& c, const std::string& name) {
    static const Val none;
    auto it = c.got.find(name);
    return it == c.got.end() ? none : it->second;
}

bool shapeMatch(const uint8_t* d, const std::string& shape) {
    for (size_t k = 0; k + 1 < shape.size(); k += 2) {
        const std::string pair = shape.substr(k, 2);
        if (pair == "..") continue;
        if (d[k / 2] != (uint8_t)std::stoul(pair, nullptr, 16)) return false;
    }
    return true;
}

// Python slicing of img[a:b] for a possibly negative a (the Operand edge).
Bytes pyslice(const Ctx& c, long long a, long long b) {
    const long long n = (long long)c.n;
    if (a < 0) a = n + a < 0 ? 0 : n + a;
    if (b < 0) b = n + b < 0 ? 0 : n + b;
    if (a > n) a = n;
    if (b > n) b = n;
    if (b <= a) return {};
    return Bytes(c.img + a, c.img + b);
}

Val rule(Tokens& t, const Ctx& c, std::string& why);

Val ruleBody(const std::string& kind, Tokens& t, const Ctx& c, std::string& why) {
    if (kind == "ANY") {
        const long long k = t.num();
        Val out;
        bool done = false;
        std::string whys;
        for (long long i = 0; i < k; i++) {
            std::string w;
            Val v = rule(t, c, w);         // every sub-rule is parsed, first wins
            if (done) continue;
            if (v.ok) { out = v; why = w; done = true; continue; }
            whys += (whys.empty() ? "" : " / ") + w;
        }
        if (!done) why = whys;
        return out;
    }
    if (kind == "SIG" || kind == "OPCODE") {
        const H h = readH(t);
        const auto hits = h.positions(c.img, c.n);
        if (hits.size() != 1) { why = std::to_string(hits.size()) + " match(es), need exactly 1"; return {}; }
        why = "unique match";
        return scalar(c.load + (int64_t)hits[0]);
    }
    if (kind == "FIXED") {
        const int64_t addr = t.num();
        const bool verify = t.num() != 0;
        H h;
        if (verify) h = readH(t);
        const int64_t off = addr - c.load;
        if (off < 0 || off >= (int64_t)c.n) { why = "outside the image"; return {}; }
        if (verify && !h.matchesAt(c.img, c.n, off)) { why = "verify digest mismatch"; return {}; }
        why = "fixed";
        return scalar(addr);
    }
    if (kind == "XREFS") {
        const Val& target = lookup(c, t.next());
        if (!target.ok) { why = "depends on unresolved"; return {}; }
        Bytes needle = {0x4E, 0xB9};
        const Bytes p = pack32(target.v[0]);
        needle.insert(needle.end(), p.begin(), p.end());
        const auto sites = findAll(c.img, c.n, needle);
        if (sites.empty()) { why = "no jsr call sites"; return {}; }
        std::vector<int64_t> v;
        for (size_t s : sites) v.push_back(c.load + (int64_t)s);
        why = "call sites";
        return tupleOf(v);
    }
    if (kind == "XSHAPE") {
        const Val& target = lookup(c, t.next());
        const std::string shape = t.next();
        if (!target.ok) { why = "depends on unresolved"; return {}; }
        Bytes needle = {0x4E, 0xB9};
        const Bytes p = pack32(target.v[0]);
        needle.insert(needle.end(), p.begin(), p.end());
        const size_t n = shape.size() / 2;
        std::vector<size_t> hits;
        for (size_t i : findAll(c.img, c.n, needle))
            if (i + 6 + n <= c.n && shapeMatch(c.img + i + 6, shape)) hits.push_back(i);
        if (hits.size() != 1) { why = std::to_string(hits.size()) + " shaped call sites, need 1"; return {}; }
        why = "unique shaped call site";
        return scalar(c.load + (int64_t)hits[0]);
    }
    if (kind == "OPER") {
        const Val& base = lookup(c, t.next());
        const long long at = t.num(), width = t.num(), adjust = t.num();
        if (!base.ok) { why = "depends on unresolved"; return {}; }
        const long long off = base.v[0] + at - c.load;
        if (!(0 <= off + width && off + width <= (long long)c.n)) { why = "operand outside the image"; return {}; }
        const Bytes raw = pyslice(c, off, off + width);
        int64_t lit = 0;
        for (uint8_t b : raw) lit = (lit << 8) | b;
        why = "operand";
        return scalar(lit + adjust);
    }
    if (kind == "OFFS") {
        const Val& base = lookup(c, t.next());
        const long long delta = t.num();
        if (!base.ok) { why = "unresolved"; return {}; }
        why = "offset";
        return scalar(base.v[0] + delta);
    }
    if (kind == "SIGW") {
        const H h = readH(t);
        const long long at = t.num();
        const Val& want = lookup(c, t.next());
        const long long adjust = t.num();
        if (!want.ok) { why = "unresolved"; return {}; }
        std::vector<size_t> hits;
        for (size_t start : h.positions(c.img, c.n)) {
            const size_t off = start + (size_t)at;
            if (off + 4 > c.n) continue;
            if ((int64_t)be32(c.img + off) + adjust == want.v[0]) hits.push_back(start);
        }
        if (hits.size() != 1) { why = std::to_string(hits.size()) + " selected matches, need 1"; return {}; }
        why = "selected match";
        return scalar(c.load + (int64_t)hits[0]);
    }
    if (kind == "SIGAT") {
        const H h = readH(t);
        const Val& base = lookup(c, t.next());
        const long long delta = t.num();
        if (!base.ok) { why = "unresolved"; return {}; }
        const int64_t addr = base.v[0] + delta;
        const int64_t off = addr - c.load;
        if (off < 0 || off > (int64_t)c.n - (int64_t)h.n) { why = "outside the image"; return {}; }
        if (!h.matchesAt(c.img, c.n, off)) { why = "no match at the distance"; return {}; }
        why = "match at the distance";
        return scalar(addr);
    }
    if (kind == "OGROUP") {
        const Val& base = lookup(c, t.next());
        const long long span = t.num(), lo = t.num(), hi = t.num(), take = t.num();
        if (!base.ok) { why = "depends on unresolved"; return {}; }
        const long long off = base.v[0] - c.load;
        const Bytes w = pyslice(c, off, off + span);
        std::vector<int64_t> found;
        size_t i = 0;
        while (i + 4 <= w.size() && (long long)found.size() < take) {
            const int64_t val = be32(w.data() + i);
            if (lo <= val && val < hi) {
                bool seen = false;
                for (int64_t f : found) seen |= f == val;
                if (!seen) found.push_back(val);
                i += 4;
            } else {
                i += 1;
            }
        }
        if (found.empty()) { why = "no operands"; return {}; }
        why = "operand group";
        return tupleOf(found);
    }
    if (kind == "PICK") {
        const Val& g = lookup(c, t.next());
        const long long index = t.num();
        if (!g.ok || (long long)g.v.size() <= index) { why = "too short"; return {}; }
        why = "pick";
        return scalar(g.v[(size_t)index]);
    }
    if (kind == "SCAN") {
        const Bytes pat = unhex(t.next());
        const long long step = t.num();
        std::vector<int64_t> hits;
        if (pat.size() <= c.n)
            for (size_t off = 0; off + pat.size() <= c.n; off += (size_t)step)
                if (memcmp(c.img + off, pat.data(), pat.size()) == 0) hits.push_back(c.load + (int64_t)off);
        why = "scan";
        return tupleOf(hits);
    }
    if (kind == "STAB") {
        const long long skip = t.num(), k = t.num();
        std::vector<std::string> strs;
        for (long long i = 0; i < k; i++) {
            const Bytes b = unhex(t.next());
            strs.push_back(std::string(b.begin(), b.end()));
        }
        auto cstr = [&](int64_t addr, std::string* out) {
            const int64_t off = addr - c.load;
            if (off < 0 || off >= (int64_t)c.n) return false;
            const void* z = memchr(c.img + off, 0, c.n - (size_t)off);
            if (!z) return false;
            const int64_t end = (const uint8_t*)z - c.img;
            if (end - off > 64) return false;
            for (int64_t q = off; q < end; q++) if (c.img[q] >= 0x80) return false;
            out->assign((const char*)c.img + off, (size_t)(end - off));
            return true;
        };
        Bytes first(strs[0].begin(), strs[0].end());
        first.push_back(0);
        std::set<size_t> found;
        for (size_t off : findAll(c.img, c.n, first)) {
            const int64_t ptr = c.load + (int64_t)off;
            for (size_t base : findAll(c.img, c.n, pack32(ptr))) {
                if (base % 4) continue;
                if (base + 4 * strs.size() > c.n) continue;
                bool all = true;
                for (size_t i = 0; i < strs.size() && all; i++) {
                    std::string s;
                    all = cstr(be32(c.img + base + 4 * i), &s) && s == strs[i];
                }
                if (all) found.insert(base);
            }
        }
        if (found.size() != 1) { why = std::to_string(found.size()) + " tables, need 1"; return {}; }
        why = "string table";
        return scalar(c.load + (int64_t)*found.begin() - 4 * skip);
    }
    why = "unknown rule " + kind;
    return {};
}

Val rule(Tokens& t, const Ctx& c, std::string& why) {
    const std::string kind = t.next();
    return ruleBody(kind, t, c, why);
}

}  // namespace

bool Profile::resolve(const uint8_t* img, size_t n, uint32_t load, std::string* why) {
    got_.clear();
    why_.clear();
    names_.clear();
    std::vector<std::string> required;
    for (const char* const* row = kSymbolTable; *row; row++) {
        Tokens t(*row);
        t.next();   // SYM
        const std::string name = t.next();
        const bool req = t.num() != 0;
        Ctx c{img, n, (int64_t)load, got_};
        std::string w;
        Value v = rule(t, c, w);
        got_[name] = v;
        why_[name] = w;
        names_.push_back(name);
        if (req && !v.ok) required.push_back(name + ": " + w);
    }
    if (!required.empty()) {
        if (why) {
            *why = std::to_string(required.size()) + " REQUIRED symbol(s) failed to resolve:";
            for (const auto& r : required) *why += "\n  " + r;
        }
        return false;
    }
    return true;
}

const Profile::Value& Profile::get(const std::string& name) const {
    static const Value none;
    auto it = got_.find(name);
    return it == got_.end() ? none : it->second;
}

uint32_t Profile::addr(const std::string& name) const {
    const Value& v = get(name);
    return v.ok && !v.tuple && !v.v.empty() ? (uint32_t)v.v[0] : 0;
}

const std::string& Profile::detail(const std::string& name) const {
    static const std::string none;
    auto it = why_.find(name);
    return it == why_.end() ? none : it->second;
}

}  // namespace cf
