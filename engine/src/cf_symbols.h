// M12d: the upstream's symbol resolver (emu/symbols.py), natively.
//
// Every address the cold boot hooks - and the intro and settle stages after
// it - is resolved from the MAIN OS image itself by the upstream's SYMBOLS
// table: masked signatures checked against SHA-256 digests, operands read
// out of the instruction stream, call-site shapes, string tables. The table
// is generated from the upstream (tools/gen_symbols.py ->
// cf_symbols_table.inc) and run by the same rules in the same order;
// tools/symbols_diff.py checks every symbol on every firmware against the
// upstream's own resolve().
#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace cf {

class Profile {
public:
    struct Value {
        bool ok = false;          // resolved (the upstream's "not None")
        bool tuple = false;       // a tuple (Xrefs, ScanAll, OperandGroup)
        std::vector<int64_t> v;   // one value, or the tuple's
    };

    // false + *why: a REQUIRED symbol is unresolved (the upstream's
    // SymbolResolutionError). The optional ones may stay unresolved.
    bool resolve(const uint8_t* img, size_t n, uint32_t load, std::string* why);

    const Value& get(const std::string& name) const;
    // A resolved scalar symbol, or 0.
    uint32_t addr(const std::string& name) const;
    bool has(const std::string& name) const { return get(name).ok; }
    const std::vector<std::string>& names() const { return names_; }
    const std::string& detail(const std::string& name) const;

private:
    std::map<std::string, Value> got_;
    std::map<std::string, std::string> why_;
    std::vector<std::string> names_;
};

}  // namespace cf
