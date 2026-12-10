// M12a: the machine's save/restore - the byte streams and the visitor.
//
// Every engine object that has run-time state exposes ONE field list:
//
//     template <class A> void stateIo(A& a) { a(x_); a(y_); ... }
//
// and the same list is walked by SaveOut (writes) and by SaveIn (reads),
// so the save and the load can never disagree on the order or the set.
// The stream is length-prefixed per section (a 4-character tag + a u32
// length); a section whose payload is not consumed exactly refuses the
// whole restore, and the caller boots the base image fresh instead.
#pragma once
#include <atomic>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <type_traits>
#include <vector>

namespace cf {

class SaveOut {
public:
    std::vector<uint8_t> b;

    void bytes(const void* p, size_t n) {
        const uint8_t* s = static_cast<const uint8_t*>(p);
        b.insert(b.end(), s, s + n);
    }
    template <class T>
    void pod(const T& v) {
        static_assert(std::is_trivially_copyable<T>::value, "pod only");
        bytes(&v, sizeof(T));
    }
    // The visitor's entry points.
    template <class T>
    void operator()(const T& v) { pod(v); }
    template <class T>
    void operator()(const std::atomic<T>& v) { pod(v.load()); }
    template <class T>
    void operator()(const std::vector<T>& v) {
        pod((uint64_t)v.size());
        if (!v.empty()) bytes(v.data(), v.size() * sizeof(T));
    }
    template <class K, class V>
    void operator()(const std::map<K, V>& m) {
        pod((uint64_t)m.size());
        for (const auto& kv : m) { pod(kv.first); pod(kv.second); }
    }

    // A section: begin() returns the offset of its length word.
    size_t begin(const char tag[4]) {
        bytes(tag, 4);
        const size_t at = b.size();
        pod((uint32_t)0);
        return at;
    }
    void end(size_t at) {
        const uint32_t n = (uint32_t)(b.size() - at - 4);
        memcpy(b.data() + at, &n, 4);
    }
};

class SaveIn {
public:
    SaveIn(const uint8_t* p, size_t n) : p_(p), n_(n) {}
    bool ok = true;

    bool bytes(void* d, size_t n) {
        if (!ok || n > n_) { ok = false; return false; }
        memcpy(d, p_, n);
        p_ += n; n_ -= n;
        return true;
    }
    const uint8_t* take(size_t n) {
        if (!ok || n > n_) { ok = false; return nullptr; }
        const uint8_t* r = p_;
        p_ += n; n_ -= n;
        return r;
    }
    template <class T>
    T pod() { T v{}; bytes(&v, sizeof(T)); return v; }
    template <class T>
    void operator()(T& v) {
        static_assert(std::is_trivially_copyable<T>::value, "pod only");
        bytes(&v, sizeof(T));
    }
    template <class T>
    void operator()(std::atomic<T>& v) { v.store(pod<T>()); }
    template <class T>
    void operator()(std::vector<T>& v) {
        const uint64_t n = pod<uint64_t>();
        if (!ok || n > n_ / (sizeof(T) ? sizeof(T) : 1)) { ok = false; return; }
        v.resize((size_t)n);
        if (n) bytes(v.data(), (size_t)n * sizeof(T));
    }
    template <class K, class V>
    void operator()(std::map<K, V>& m) {
        const uint64_t n = pod<uint64_t>();
        m.clear();
        for (uint64_t i = 0; i < n && ok; i++) {
            K k = pod<K>();
            m[k] = pod<V>();
        }
    }

    // A section: checks the tag, returns a reader over its payload.
    SaveIn section(const char tag[4]) {
        char t[4] = {0, 0, 0, 0};
        bytes(t, 4);
        const uint32_t n = pod<uint32_t>();
        if (!ok || memcmp(t, tag, 4) != 0 || n > n_) {
            ok = false;
            return SaveIn(nullptr, 0).fail();
        }
        SaveIn s(p_, n);
        p_ += n; n_ -= n;
        return s;
    }
    // The section was read to its end (and nothing failed).
    bool done() const { return ok && n_ == 0; }
    size_t left() const { return n_; }

private:
    SaveIn fail() { ok = false; return *this; }
    const uint8_t* p_;
    size_t n_;
};

}  // namespace cf
