// The engine's debug switches (CF_*), read ONCE per call site.
//
// MEASURED (a PC sampler over a 6 s Digitone bounce): getenv() on the hot
// paths (the PA4 edge, the eDMA starts, the DSP service, the SSI) cost
// 12% of the main thread - the CRT scans the whole environment block on
// every call. The switches are set before the process starts, so each
// call site reads its variable the first time it runs and keeps the value
// (a private copy, so a later putenv cannot invalidate it).
#pragma once
#include <cstdlib>
#include <cstring>

namespace cf {
inline const char* envDup(const char* name) {
    const char* v = std::getenv(name);
    return v ? _strdup(v) : nullptr;
}
}  // namespace cf

#define CF_ENV(name) \
    ([]() -> const char* { static const char* const v_ = ::cf::envDup(name); return v_; }())
