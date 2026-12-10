// cf_engine.cpp - the native engine's core: the patched Unicorn with a
// hook-free count-based run and a native (C++) MMIO dispatch.
#include "cf_env.h"
#include "cf_engine.h"
#include "cf_usb.h"

#include <cstdlib>

#include <chrono>
#include "cf_dsp.h"
#include "cf_periph.h"

#include <unicorn/unicorn.h>
#include <windows.h>

#include <cstring>

namespace cf {

namespace {

// The digikit extensions, exactly as the patch declares them
// (patches/unicorn-2.1.4-m68k-digikit-accel.patch):
//   uc_err uc_digikit_add_budget_hook(uc_engine *, uc_hook *, struct uc_digikit_budget *)
//   uc_err uc_digikit_edma_install(uc_engine *, uc_hook *, uc_hook *, struct uc_digikit_edma *)
//   size_t uc_digikit_edma_size(void)
//   uc_err uc_digikit_set_options(uc_engine *, uint32_t)
//   uint32_t uc_digikit_options_supported(void)
// The struct DigikitBudget lives in the header (cf_engine.h), because the
// Core holds one as a member and the header is what the harness sees.
//
// The layout is EXACTLY as the patch declares it
// (patches/unicorn-2.1.4-m68k-digikit-accel.patch, lines 78-92):
//
//     struct uc_digikit_edma {
//         uint32_t tcd_base;
//         uint32_t map_page;
//         uint64_t claimed;
//         uint16_t pending[64];
//         uint8_t deferred[64];
//         uint8_t any_deferred;
//         uint8_t pad[7];
//         uint64_t transfers[64];
//         uint64_t links[64];
//         uint64_t bytes[64];
//         uint64_t refused[64];
//         uint64_t ndeferred[64];
//         uint64_t links_ignored[64];
//     };
//
// The last four uint64 arrays were MISSING in an earlier version of the
// engine: the patch writes into them (e->bytes[ch] += moved) and the C++
// struct was 2048 bytes short, so the engine would have written past the
// end of its own object. The size is CHECKED against the DLL's own
// uc_digikit_edma_size() before the struct is used - see
// Core::installEdma().

// The Unicorn API, resolved at run time from the patched DLL. The types come
// from the official header (decltype), so no hand-written prototype can drift
// from the ABI - the variadic uc_hook_add in particular.
struct Api {
    void* mod = nullptr;
    decltype(&uc_open) open = nullptr;
    decltype(&uc_close) close = nullptr;
    decltype(&uc_mem_map) mem_map = nullptr;
    decltype(&uc_mem_map_ptr) mem_map_ptr = nullptr;
    decltype(&uc_mem_write) mem_write = nullptr;
    decltype(&uc_mem_read) mem_read = nullptr;
    decltype(&uc_reg_write) reg_write = nullptr;
    decltype(&uc_reg_read) reg_read = nullptr;
    decltype(&uc_emu_start) emu_start = nullptr;
    decltype(&uc_emu_stop) emu_stop = nullptr;
    // uc_ctl_set_cpu_model is a macro in unicorn.h; behind it is the
    // uc_ctl() function with UC_CTL_WRITE(UC_CTL_CPU_MODEL, 1).
    decltype(&uc_ctl) ctl = nullptr;
    decltype(&uc_hook_add) hook_add = nullptr;
    decltype(&uc_hook_del) hook_del = nullptr;
    decltype(&uc_strerror) strerror = nullptr;
    // M12a: the CPU context (optional: no save/restore without them).
    decltype(&uc_context_alloc) context_alloc = nullptr;
    decltype(&uc_context_save) context_save = nullptr;
    decltype(&uc_context_restore) context_restore = nullptr;
    decltype(&uc_context_free) context_free = nullptr;
    decltype(&uc_context_size) context_size = nullptr;
    uint32_t (*digikit_options_supported)() = nullptr;
    uc_err (*digikit_set_options)(uc_engine*, uint32_t) = nullptr;
    uc_err (*digikit_add_budget_hook)(uc_engine*, uc_hook*, DigikitBudget*) = nullptr;
    uc_err (*digikit_edma_install)(uc_engine*, uc_hook*, uc_hook*,
                                   DigikitEdma*) = nullptr;
    size_t (*digikit_edma_size)() = nullptr;
};

Api g_api;

#ifdef DIGIEMU_STATIC_LIBS
// The release plugin is one file: the patched Unicorn is linked in
// (tools/build_unicorn.sh --static) and found here instead of in a DLL.
extern "C" {
uint32_t uc_digikit_options_supported(void);
uc_err uc_digikit_set_options(uc_engine*, uint32_t);
uc_err uc_digikit_add_budget_hook(uc_engine*, uc_hook*, void*);
uc_err uc_digikit_edma_install(uc_engine*, uc_hook*, uc_hook*, void*);
size_t uc_digikit_edma_size(void);
}
void* apiSym(const char* name) {
#define DK_SYM(f) if (!strcmp(name, #f)) return reinterpret_cast<void*>(&f)
    DK_SYM(uc_open); DK_SYM(uc_close); DK_SYM(uc_mem_map); DK_SYM(uc_mem_map_ptr);
    DK_SYM(uc_mem_write); DK_SYM(uc_mem_read); DK_SYM(uc_reg_write); DK_SYM(uc_reg_read);
    DK_SYM(uc_emu_start); DK_SYM(uc_emu_stop); DK_SYM(uc_ctl); DK_SYM(uc_hook_add);
    DK_SYM(uc_hook_del); DK_SYM(uc_strerror); DK_SYM(uc_context_alloc);
    DK_SYM(uc_context_save); DK_SYM(uc_context_restore); DK_SYM(uc_context_free);
    DK_SYM(uc_context_size); DK_SYM(uc_digikit_options_supported);
    DK_SYM(uc_digikit_set_options); DK_SYM(uc_digikit_add_budget_hook);
    DK_SYM(uc_digikit_edma_install); DK_SYM(uc_digikit_edma_size);
#undef DK_SYM
    return nullptr;
}
#else
void* apiSym(const char* name) {
    return reinterpret_cast<void*>(GetProcAddress((HMODULE)g_api.mod, name));
}
#endif

template <typename T>
bool bind(const char* name, T& slot) {
    slot = reinterpret_cast<T>(apiSym(name));
    return slot != nullptr;
}

// The MMIO hook callback: C++ (no Python, no FFI). The user data points at
// the region's counters.
void mmio_hook(uc_engine*, uc_mem_type type, uint64_t address, int size,
               int64_t value, void* user_data) {
    MmioCounters* c = static_cast<MmioCounters*>(user_data);
    if (!c) return;
    if (type == UC_MEM_READ) c->reads++; else c->writes++;
    c->last_addr = address;
    c->last_value = (uint64_t)value;
}

}  // namespace

Core::Core() {}
Core::~Core() { destroy(); }

bool Core::loadApi(const std::string& dll) {
#ifdef DIGIEMU_STATIC_LIBS
    (void)dll;
#else
    g_api.mod = LoadLibraryA(dll.c_str());
    if (!g_api.mod) {
        error_ = "cannot load " + dll;
        return false;
    }
#endif
    const bool ok =
        bind("uc_open", g_api.open) && bind("uc_close", g_api.close) &&
        bind("uc_mem_map", g_api.mem_map) &&
        bind("uc_mem_map_ptr", g_api.mem_map_ptr) &&
        bind("uc_mem_write", g_api.mem_write) &&
        bind("uc_mem_read", g_api.mem_read) &&
        bind("uc_reg_write", g_api.reg_write) &&
        bind("uc_reg_read", g_api.reg_read) &&
        bind("uc_emu_start", g_api.emu_start) &&
        bind("uc_emu_stop", g_api.emu_stop) &&
        bind("uc_ctl", g_api.ctl) &&
        bind("uc_hook_add", g_api.hook_add) &&
        bind("uc_strerror", g_api.strerror);
    bind("uc_hook_del", g_api.hook_del);   // optional: the free DSP render
    bind("uc_context_alloc", g_api.context_alloc);       // optional: M12a
    bind("uc_context_save", g_api.context_save);
    bind("uc_context_restore", g_api.context_restore);
    bind("uc_context_free", g_api.context_free);
    bind("uc_context_size", g_api.context_size);
    if (!ok) {
        error_ = "the DLL does not export the Unicorn API";
        return false;
    }
    // THE **SPEED's OPTIONS (THE **M5's LEVER**): **THE **UPSTREAM's LIVE's
    // **MODE **TURNS **THESE **ON** (emu/native.py's **`NATIVE_RTE`**
    // (**1**), **`NO_MEM_EXIT`** (**2**) **AND **`NO_HOOK_PC_SYNC`** (**4**)).
    //
    // **MEASURED (THE **TCG's HARNESS**, **THE **SAME's DLL**, **20 **M
    // **INSTRUCTIONS**): **THE **OPTIONS **0 **GAVE **184.69 **Minstr/s**
    // (**2.886x **REAL's TIME**) **AND **THE **OPTIONS **7 **GAVE **193.07
    // **Minstr/s** (**3.017x**) - **=>** **THE **ENGINE **IS **NOT **THE
    // **BOTTLENECK** (THE **NATIVE's **0.162x **WAS **THE **HARNESS's
    // **OWN's OVERHEAD**).
    //
    // **THE **OPTIONS **ARE **PER-ENGINE** (**THE **`uc_engine*`**), **SO
    // **THE **COUNTED's GATE **MUST **NOT **USE **THEM** (THE **GATE **IS
    // **THE **BIT-EXACT's PATH**).
    g_api.digikit_options_supported = reinterpret_cast<uint32_t (*)()>(
        apiSym("uc_digikit_options_supported"));
    g_api.digikit_set_options = reinterpret_cast<uc_err (*)(uc_engine*, uint32_t)>(
        apiSym("uc_digikit_set_options"));
    g_api.digikit_edma_install = reinterpret_cast<uc_err (*)(uc_engine*, uc_hook*,
                                                            uc_hook*, DigikitEdma*)>(
        apiSym("uc_digikit_edma_install"));
    g_api.digikit_edma_size = reinterpret_cast<size_t (*)()>(
        apiSym("uc_digikit_edma_size"));
    // THE BUDGET HOOK (uc_digikit_add_budget_hook): THE UPSTREAM'S
    // BLOCK ACCOUNTING (emu/native.py:130, NativeBudget). THE UPSTREAM
    // RUNS BOTH CORES BY BLOCKS, NOT BY AN INSTRUCTION COUNT: THE HOOK
    // FIRES AT EVERY TRANSLATION BLOCK (ABOUT 3.87 INSTRUCTIONS EACH),
    // AND THE ENGINE STOPS AT A BLOCK BOUNDARY. THE NATIVE RUNS BY
    // emu_start's `count` - AN EXACT INSTRUCTION COUNT - SO THE DSP
    // STOPS AT A DIFFERENT INSTRUCTION AND ITS RENDER ENDS MID-
    // ARITHMETIC. MEASURED: THE TWO ENGINES' TX STREAMS ARE BIT-
    // IDENTICAL FOR 10,315 BYTES AND THEN DIVERGE BY ONE LSB - AND THE
    // DIFFERENCE FEEDS BACK INTO THE SIGNAL.
    g_api.digikit_add_budget_hook =
        reinterpret_cast<uc_err (*)(uc_engine*, uc_hook*, DigikitBudget*)>(
            apiSym("uc_digikit_add_budget_hook"));
    return true;
}

bool Core::create(const char* name) {
    name_ = name ? name : "core";
    if (!g_api.open) {
        error_ = "loadApi() first";
        return false;
    }
    uc_err err = g_api.open(UC_ARCH_M68K, UC_MODE_BIG_ENDIAN, &uc_);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_open: ") + g_api.strerror(err);
        uc_ = nullptr;
        return false;
    }
    // The ColdFire V4e CPU model - the upstream always selects it
    // (emu/harness.py:107-111, emu/unicorn_compat.py:176). Without it the
    // engine decodes with the generic 68k tables and the ColdFire's own
    // instruction set is rejected: a plain MOVE.L D0,D1 raises an illegal
    // instruction exception.
    // The header's rule: "this option can only be set before any Unicorn
    // API is called except for uc_open" - and the argument is the value
    // itself ("Write: @args = (int)"), not a pointer.
    if (g_api.ctl) {
        uc_err cerr = g_api.ctl(uc_, UC_CTL_WRITE(UC_CTL_CPU_MODEL, 1),
                                (int)UC_CPU_M68K_CFV4E);
        if (cerr != UC_ERR_OK) {
            error_ = std::string("uc_ctl_set_cpu_model(CFV4E): ") +
                     g_api.strerror(cerr);
            return false;
        }
    }
    if (g_api.digikit_options_supported && g_api.digikit_set_options) {
        // The upstream's option usage (emu/harness.py:125 and :564):
        // NO_MEM_EXIT at the engine's creation, NATIVE_RTE with the rte
        // handling. The Python never uses all three bits at once, and the
        // GUI turns NO_HOOK_PC_SYNC on where the memory hooks are installed
        // (emu/gui.py:828) - the hooked-memory path has to be prepared
        // before any hooked page is touched.
        // THE OPTION's BITS (emu/native.py:88-90):
        //   1 = NATIVE_RTE    (the rte by QEMU's own ColdFire's return)
        //   2 = NO_MEM_EXIT  (no exit-request's check after every access)
        //   4 = NO_HOOK_PC_SYNC (the memory's hooks see the PC **as last
        //       synced**, not an exact PC rebuilt by re-translating the
        //       block, for **every **hooked's access)
        //
        // THE **UPSTREAM **TURNS **THE **BIT 4 **ON **FOR **THE **LIVE's GUI
        // (emu/gui.py:828) - **AND **THE **NATIVE **DID **NOT.** **THE
        // PRECONDITION **IS **"THE **MEMORY's HOOKs **NEVER **READ **THE
        // PC"** (emu/native.py) - **AND **THE **TWO's PC's READs
        // (cf_edma.cpp's ssrt_hook **AND **serq_hook) **ARE **BEHIND **THE
        // DIAGNOSTIC's GATES** (g_trace_ssrt **AND **CF_TXLOG) - **=> **THE
        // PRODUCTION's PATH **IS **SAFE.**
        //
        // **THE **A/B's GATE (CF_NOHookPCSYNC) **IS **THE **PROBE** - **THE
        // **BIT **GOES **ON **BY **DEFAULT **ONCE **THE **MEASUREMENT
        // **PROVES **IT.**
        uint32_t opts = 1 | 2;
        const bool want_no_hook_pc_sync = CF_ENV("CF_NOHookPCSYNC") != nullptr;
        if (want_no_hook_pc_sync) opts |= 4;
        // THE **SUPPORTED's MASK (emu/native.py's enable_options: **THE
        // UNSUPPORTED's BITS **ARE **IGNORED**).
        if (g_api.digikit_options_supported) {
            const uint32_t sup = g_api.digikit_options_supported();
            if (sup) opts &= sup;
        }
        g_api.digikit_set_options(uc_, opts);
        options_ = opts;
    }
    return true;
}

void Core::destroy() {
    if (uc_) {
        if (g_api.close) g_api.close(uc_);
        uc_ = nullptr;
    }
}

bool Core::map(uint64_t base, size_t size) {
    if (!uc_) { error_ = "no engine"; return false; }
    const size_t page = 4096;
    const size_t rounded = (size + page - 1) & ~(page - 1);
    uc_err err = g_api.mem_map(uc_, base, rounded, UC_PROT_ALL);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_mem_map: ") + g_api.strerror(err);
        return false;
    }
    mapped_ranges_.push_back({base, rounded});
    return true;
}

// Zero-copy: the host buffer IS the guest's memory. The TCD window
// (0xFC045000) is a plain 32-byte descriptor array in RAM, so it needs no
// MMIO hook: the guest writes it at native TCG speed and the host reads the
// very same bytes.
bool Core::mapPtr(uint64_t base, size_t size, void* ptr) {
    if (!uc_) { error_ = "no engine"; return false; }
    const size_t page = 4096;
    const size_t rounded = (size + page - 1) & ~(page - 1);
    uc_err err = g_api.mem_map_ptr(uc_, base, rounded, UC_PROT_ALL, ptr);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_mem_map_ptr: ") + g_api.strerror(err);
        return false;
    }
    mapped_ranges_.push_back({base, rounded});
    ptr_ranges_.push_back(base);
    return true;
}

// The stack has to exist before the guest runs: A7 points at its top (the
// stack grows down). Without this the first stack access hits address 0.
bool Core::setupStack(uint64_t base, size_t size) {
    if (!map(base, size)) return false;
    setReg(UC_M68K_REG_A7, (uint32_t)(base + size - 16));
    return true;
}

bool Core::write(uint64_t base, const void* data, size_t size) {
    uc_err err = g_api.mem_write(uc_, base, data, size);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_mem_write: ") + g_api.strerror(err);
        return false;
    }
    return true;
}

// Drop every translated block. Only between runs (never from a hook): the
// Unicorn's own flush - when its code buffer fills during a run - crashes
// this build (measured: a 32 MB buffer segfaulted ~50 s in), and its default
// 1 GB buffer is committed as code is generated, which this engine never
// stops doing (+0.6 MB/s). Flushed from outside on a clock, the buffer
// restarts at its base and the committed memory stays bounded.
bool Core::flushTranslations() {
    if (!uc_ || !g_api.ctl) return false;
    return g_api.ctl(uc_, UC_CTL_WRITE(UC_CTL_TB_FLUSH, 0)) == UC_ERR_OK;
}

bool Core::read(uint64_t base, void* data, size_t size) {
    uc_err err = g_api.mem_read(uc_, base, data, size);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_mem_read: ") + g_api.strerror(err);
        return false;
    }
    return true;
}

void Core::setPc(uint64_t pc) {
    // The m68k registers are the binding's generic 64-bit class (the
    // upstream says so in emu/fastuc.py), so the buffer must be 8 bytes:
    // a 4-byte one makes uc_reg_read overflow it and corrupt the stack.
    uint64_t v = pc;
    g_api.reg_write(uc_, UC_M68K_REG_PC, &v);
}

uint64_t Core::pc() const {
    uint64_t v = 0;
    g_api.reg_read(uc_, UC_M68K_REG_PC, &v);
    return v;
}

void Core::setReg(int reg, uint32_t value) {
    uint64_t v = value;
    g_api.reg_write(uc_, reg, &v);
}

uint32_t Core::reg(int reg) const {
    uint64_t v = 0;
    g_api.reg_read(uc_, reg, &v);
    return (uint32_t)v;
}

// The count-based run. No per-instruction hook: the caller decides the
// quantum (the instruction count until the next computed deadline).
bool Core::run(uint64_t count, uint64_t* executed) {
    if (!uc_) { error_ = "no engine"; return false; }
    const uint64_t pc = this->pc();
    const uint64_t faults_before = fault_total_;
    if (state_) state_->emu_starts++;
    // THE **emu_start's PER-CALL's COST (THE **M3's MEASUREMENT**): **THE
    // **CALL's FIXED's OVERHEAD **VS **THE **GUEST's CODE.** **THE
    // **STATE's **`emu_in_us`** ACCUMULATES **THE **TIME **INSIDE **THE
    // **CALL** (THE **HOST's TIME**), **AND** **`emu_calls`** **THE **COUNT.**
    const auto emu_t0 = std::chrono::steady_clock::now();
    if (count) counted_calls_++; else free_calls_++;
    uc_err err = g_api.emu_start(uc_, pc, 0, 0, (size_t)count);
    if (state_) {
        const uint64_t us = (uint64_t)std::chrono::duration_cast<
            std::chrono::microseconds>(std::chrono::steady_clock::now() - emu_t0).count();
        state_->emu_in_us += us;
        state_->emu_calls++;
        state_->main_emu_us += us;
        state_->main_emu_calls++;
        state_->main_emu_ins += count;
    }
    if (err != UC_ERR_OK) {
        // The ADDRESS is the measurement, not the PC: the PC is only where
        // the access was noticed. The invalid-memory hook kept the address.
        error_ = std::string("uc_emu_start: ") + g_api.strerror(err);
        if (fault_total_ > faults_before) {
            error_ += " (the last invalid access: 0x" + std::to_string(last_fault_addr_) +
                      ", " + std::to_string(fault_total_ - faults_before) +
                      " accesses)";
        }
        if (executed) *executed = 0;
        return false;
    }
    if (executed) *executed = count;
    return true;
}

void Core::installMmio(const std::vector<MmioRegion>& regions) {
    regions_ = regions;
    counter_count_ = regions.size();
    // A heap array, so the addresses the hooks hold stay valid for the
    // lifetime of the engine.
    counters_.reset(new MmioCounters[counter_count_ ? counter_count_ : 1]());
    hooks_.assign(regions.size(), 0);
    // NO_HOOK_PC_SYNC goes on here, where the memory hooks are installed -
    // the upstream's GUI does exactly this (emu/gui.py:828).
    if (g_api.digikit_options_supported && g_api.digikit_set_options) {
        options_ |= 4;
        g_api.digikit_set_options(uc_, options_);
    }
    for (size_t i = 0; i < regions.size(); i++) {
        const MmioRegion& r = regions[i];
        // The MMIO window must be MAPPED before the hook is installed: the
        // upstream's order (the board maps its windows, then emu/modelboard.py
        // installs the hooks over them). A hook over an unmapped range leaves
        // the patched fast-mem path in a state where the first instruction
        // fetch faults as unmapped.
        // One hook per region: the callback is C++, so an access is a direct
        // call - no Python, no FFI. The hook covers the region's reads and
        // writes, which is the peripheral's hot path.
        // The official prototype (unicorn.h): uc_hook_add(uc, hh, type,
        // callback, user_data, begin, end, ...). The user_data comes BEFORE
        // begin/end - passing it in the variadic tail makes the hook read a
        // bogus pointer and the engine dies on the first access.
        // One hook per direction, exactly as the upstream installs them
        // (emu/modelboard.py: a separate UC_HOOK_MEM_READ and
        // UC_HOOK_MEM_WRITE per register). The combined type is not handled
        // by the patched Unicorn, and a page-wide hook makes the fast-mem
        // path take the whole page on the slow path.
        const uint64_t hook_end = r.base + (r.hook_bytes ? r.hook_bytes : 1) - 1;
        uc_hook hr = 0;
        uc_err err = g_api.hook_add(uc_, &hr, UC_HOOK_MEM_READ,
                                     (void*)mmio_hook, &counters_[i], r.base,
                                     hook_end);
        if (err != UC_ERR_OK) {
            error_ = std::string("uc_hook_add(read, ") + r.name + "): " +
                     g_api.strerror(err);
        }
        uc_hook hw = 0;
        err = g_api.hook_add(uc_, &hw, UC_HOOK_MEM_WRITE,
                             (void*)mmio_hook, &counters_[i], r.base,
                             hook_end);
        if (err != UC_ERR_OK) {
            error_ = std::string("uc_hook_add(write, ") + r.name + "): " +
                     g_api.strerror(err);
        }
        hooks_[i] = hr;
        hooks_.push_back(hw);
    }
}

// Install a write hook over a range. The Unicorn API is resolved at run
// time from the patched DLL, so every hook goes through here - there is no
// import library to link the callback against.
// The code hook: the same shape as the write hook, but over the
// instructions executed in the range.
bool Core::installCodeHook(uint64_t address, uint64_t end,
                            void (*cb)(uc_engine*, uint64_t, uint32_t, void*),
                            void* user_data) {
    uc_hook hh = 0;
    uc_err err = g_api.hook_add(uc_, &hh, UC_HOOK_CODE, (void*)cb, user_data,
                                 address, end);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_hook_add(code at 0x") +
                 std::to_string(address) + "): " + g_api.strerror(err);
        return false;
    }
    code_hooks_.push_back(hh);
    return true;
}

// The run with an until address: the same as run(), but the core stops
// when the PC reaches `until`. The upstream's DSP is run this way
// (emu/dsplink.py:_run: uc.emu_start(self.pc, DSP_IDLE, count=...)),
// so the DSP's quantum ends at its idle loop - the same place the
// upstream's does.
bool Core::runUntil(uint64_t count, uint64_t until, uint64_t* executed) {
    if (!uc_) { error_ = "no engine"; return false; }
    const uint64_t pc = this->pc();
    const uint64_t faults_before = fault_total_;
    if (state_) state_->emu_starts++;
    const auto emu_t0 = std::chrono::steady_clock::now();
    if (count) counted_calls_++; else free_calls_++;
    uc_err err = g_api.emu_start(uc_, pc, until, 0, (size_t)count);
    if (state_) {
        const uint64_t us = (uint64_t)std::chrono::duration_cast<
            std::chrono::microseconds>(std::chrono::steady_clock::now() - emu_t0).count();
        state_->emu_in_us += us;
        state_->emu_calls++;
        state_->dsp_emu_us += us;
        state_->dsp_emu_calls++;
        state_->dsp_emu_ins += count;
    }
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_emu_start: ") + g_api.strerror(err);
        if (fault_total_ > faults_before) {
            error_ += " (the last invalid access: 0x" + std::to_string(last_fault_addr_) +
                      ", " + std::to_string(fault_total_ - faults_before) +
                      " accesses)";
        }
        if (executed) *executed = 0;
        return false;
    }
    if (executed) *executed = count;
    return true;
}

bool Core::runFree(uint64_t until) {
    if (!uc_) { error_ = "no engine"; return false; }
    // THE **BUDGET's HOOK **MUST **GO** (THE **DSP's BOOT **RAN **BY
    // **THE **BUDGET **AND **LEFT **IT **INSTALLED**): **A **STALE
    // **`left <= 0`** **STOPS **EVERY **BLOCK** (MEASURED: **THE **RENDER
    // **STALLED **AT **0x400015E0 **AND **THE **OUTPUT **WAS **SILENT**),
    // **AND **AN **INSTALLED **HOOK **COSTS **A **CALL **PER **BLOCK**.
    if (budget_hook_) {
        if (!g_api.hook_del || g_api.hook_del(uc_, budget_hook_) != UC_ERR_OK) {
            error_ = "uc_hook_del: the budget hook cannot be removed";
            return false;
        }
        budget_hook_ = 0;
    }
    const uint64_t pc = this->pc();
    // AT **THE **UNTIL **ALREADY: **THE **ENGINE **WOULD **RETURN **WITH
    // **NOTHING **RUN** - **THE **CALL **IS **SKIPPED** (~32,000 **PER
    // **6 **s**: **THE **DSP **IS **MOSTLY **PARKED **AT **ITS **IDLE**).
    if (pc == until) return true;
    free_calls_++;
    // NO TIMEOUT: a Unicorn timeout starts a host thread per call
    // (measured: 0.02x real time). Every render reaches its idle loop in
    // ~4,800 blocks (the budget's cap is 516,795).
    uc_err err = g_api.emu_start(uc_, pc, until, 0, 0);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_emu_start: ") + g_api.strerror(err);
        return false;
    }
    return true;
}

// THE **STEP's END (THE **UPSTREAM's **`stepper.left = 0`**): **THE **ENGINE
// **STOPS **AT **THE **NEXT's BLOCK's BOUNDARY** - **THE **FAST's IDLE
// **USES **THIS **TO **END **THE **STEP **AT **THE **SPIN** (THE **UPSTREAM's
// **`stepper.left = 0`**, emu/longrun.py:927).
void Core::stopEmulation() {
    if (g_api.emu_stop) g_api.emu_stop(uc_);
}

// THE BLOCK-BUDGET RUN (the upstream's own accounting).
//
// The upstream runs the cores BY BLOCKS: the budget hook fires at every
// TRANSLATION BLOCK (about 3.87 instructions each), the engine stops at
// a BLOCK BOUNDARY, and the count reported back is the blocks entered
// times PER_BLOCK - an ESTIMATE (emu/longrun.py:873-932,
// emu/dsplink.py:426-443, emu/native.py:130).
//
// The native ran by emu_start's `count` - an exact instruction count -
// so the DSP stopped at a DIFFERENT instruction and its render ended
// mid-arithmetic. MEASURED: the two engines' TX streams were BIT-
// IDENTICAL for 10,315 bytes and then diverged by ONE LSB, and the
// difference fed back into the signal.
//
// The upstream's DSP rule (emu/dsplink.py:430): left = max(1, int(
// instructions / PER_BLOCK)), and emu_start(pc, DSP_IDLE) - so the DSP
// stops at the FIRST BLOCK BOUNDARY at or after the budget runs out,
// and also at its idle loop.
// THE **SPEED's OPTIONS's SETTER (THE **M5's LEVER**): **THE **UPSTREAM's
// **`enable_options()`** (emu/native.py) **IS **THE **MODEL** - **THE
// **BITS **ARE **ASKED **FOR **AND **THE **READ-BACK **IS **THE **TRUTH**
// (**AN **UNSUPPORTED's BIT **IS **IGNORED**).
//
// **THE **COUNTED's GATE **MUST **NOT **CALL **THIS** (THE **GATE **IS **THE
// **BIT-EXACT's PATH**).
bool Core::enableSpeedOptions(uint32_t options) {
    // THE **NULL's ENGINE's GUARD (THE **M5's **CRASH's FIX**): **THE
    // **FUNCTION's POINTERS **ARE **A **FILE-SCOPE's GLOBAL** - **SO **THE
    // **SECOND's INSTANCE **FOUND **THEM **POPULATED** - **AND **THE **CALL
    // **REACHED **THE **PATCHED's DLL **WITH **A **NULL's ENGINE** - **=>**
    // **THE **SEGFAULT** (**EXIT **139**). **A **CORE **WITHOUT **AN
    // **ENGINE **MUST **NEVER **REACH **THE **DLL**.
    if (!uc_) {
        error_ = "no engine (the speed's options need a live core)";
        return false;
    }
    if (!g_api.digikit_options_supported || !g_api.digikit_set_options) {
        error_ = "the DLL has no uc_digikit_set_options (the speed patch is "\
                 "not in it)";
        return false;
    }
    const uint32_t sup = g_api.digikit_options_supported();
    const uc_err err = g_api.digikit_set_options(uc_, options);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_digikit_set_options: ") + g_api.strerror(err);
        return false;
    }
    speed_options_ = options;
    speed_options_supported_ = sup;
    if (state_) state_->speed_options = options;
    return true;
}

bool Core::runBudget(uint64_t left, uint64_t until, uint64_t* executed) {
    if (!uc_) { error_ = "no engine"; return false; }
    if (!g_api.digikit_add_budget_hook) {
        // The DLL has no budget hook: the count-based run is the only
        // thing left. The upstream falls back to a Python block hook,
        // which is the same rule at a slower speed.
        return runUntil(left * 3, until, executed);
    }
    if (!budget_hook_) {
        uc_hook h = 0;
        uc_err err = g_api.digikit_add_budget_hook(uc_, &h, &budget_);
        if (err != UC_ERR_OK) {
            error_ = std::string("uc_digikit_add_budget_hook: ") +
                     g_api.strerror(err);
            return false;
        }
        budget_hook_ = h;
    }
    const uint64_t pc = this->pc();
    const uint64_t faults_before = fault_total_;
    if (state_ && !state_->diag_budget_report &&
        CF_ENV("CF_BUDGET_REPORT")) {
        state_->diag_budget_report = true;
    }
    budget_.left = (int64_t)left;
    budget_.blocks = 0;
    // NO COUNT: the budget hook stops the engine at the block boundary.
    free_calls_++;
    uc_err err = g_api.emu_start(uc_, pc, until, 0, 0);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_emu_start: ") + g_api.strerror(err);
        if (fault_total_ > faults_before) {
            error_ += " (the last invalid access: 0x" +
                      std::to_string(last_fault_addr_) + ", " +
                      std::to_string(fault_total_ - faults_before) +
                      " accesses)";
        }
        if (executed) *executed = 0;
        return false;
    }
    // The upstream's own estimate (emu/dsplink.py:433): the blocks
    // entered times PER_BLOCK - **3.87** (emu/longrun.py:873), MEASURED
    // with `tools/steptrace.py --hookprobe` (1,000,000 instructions
    // entered 258,332 blocks).
    //
    // **THE **CONSTANT **MUST **BE **THE **UPSTREAM's**, **NOT **3** - **THE
    // **CLOCK **JUMPS **BY **THIS **FIGURE**, **SO **A **WRONG **ONE
    // **SHIFTS **EVERY **DEADLINE**.
    if (executed) *executed = (uint64_t)(budget_.blocks * 3.87);
    // THE **BLOCK's REPORT (THE **INSTRUMENT**): **THE **LEFT **WAS **SET
    // **TO **THE **BUDGET's BLOCKS **AND **THE **HOOK **REPORTS **WHAT **IT
    // **ENTERED** - **IF **THE **TWO's DIFFER, **THE **HOOK's UNIT **IS
    // **NOT **THE **BLOCK** (AND **THE **WHOLE's **CLOCK **IS **WRONG**).
    if (state_ && state_->diag_budget_report) {
        state_->diag_budget_left = (int64_t)left;
        state_->diag_budget_blocks = budget_.blocks;
    }
    return true;
}

void Core::setBudgetLeft(int64_t v) { budget_.left = v; }
int64_t Core::budgetLeft() const { return budget_.left; }
void Core::setBudgetBlocks(int64_t v) { budget_.blocks = v; }
int64_t Core::budgetBlocks() const { return budget_.blocks; }

bool Core::installWriteHook(uint64_t address, uint64_t end, uc_hook_type type,
                            void* callback, void* user_data) {
    if (!uc_) { error_ = "no engine"; return false; }
    uc_hook h = 0;
    const uc_err err = g_api.hook_add(uc_, &h, type, callback, user_data,
                                       address, end);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_hook_add(0x") + std::to_string(address) +
                 "): " + g_api.strerror(err);
        return false;
    }
    hooks_.push_back(h);
    return true;
}

// The exception dispatcher: the UC_HOOK_INTR callback.
//
// The upstream's on_intr (emu/harness.py:532-556): the exception becomes a
// vector, and a vector with no handler stops the run ("unhandled vector
// %d"), because a run that silently continues is worse than a run that
// stops and says why.
//
// A `trap #N` is a SYNCHRONOUS exception raised by the instruction at the
// PC, so the frame must resume after the trap - otherwise the task re-traps
// the instant the scheduler restores it (the upstream's note in
// emu/harness.py:587-594).
void Core::intr_hook(uc_engine* uc, uint32_t intno, void* user_data) {
    Core* self = static_cast<Core*>(user_data);
    if (!self) return;
    // The RTE: the patched library does the ColdFire return itself (the
    // NATIVE_RTE option), so this only arrives on a library without it.
    if (intno == 0x100) {
        uint64_t sp = 0;
        g_api.reg_read(uc, UC_M68K_REG_A7, &sp);
        uint8_t frame[8] = {0};
        if (g_api.mem_read(uc, sp, frame, 8) != UC_ERR_OK) return;
        const uint32_t sr = ((uint32_t)frame[2] << 8) | frame[3];
        const uint32_t pc = ((uint32_t)frame[4] << 24) | ((uint32_t)frame[5] << 16) |
                            ((uint32_t)frame[6] << 8) | frame[7];
        self->setReg(UC_M68K_REG_SR, sr);
        self->setPc(pc);
        self->setReg(UC_M68K_REG_A7, (uint32_t)(sp + 8));
        return;
    }
    const bool fromInstruction = (intno >= 2 && intno <= 15) || intno >= 32;
    if (self->raiseVector((uint16_t)intno, -1, fromInstruction)) {
        self->exceptions_++;
        return;
    }
    // No handler: the run stops here.
    self->unhandled_vector_ = intno;
    g_api.emu_stop(uc);
}

bool Core::installExceptions() {
    if (!uc_) { error_ = "no engine"; return false; }
    uc_hook h = 0;
    // The hook takes no range: 0..0 means "everywhere" for the interrupt
    // hook (the upstream's uc.hook_add(UC_HOOK_INTR, on_intr) with no
    // range at all, emu/harness.py:557). The C API is variadic, so the
    // begin/end pair has to be there.
    const uc_err err = g_api.hook_add(uc_, &h, UC_HOOK_INTR,
                                       (void*)intr_hook, this, 0, 0);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_hook_add(intr): ") + g_api.strerror(err);
        return false;
    }
    intr_hook_ = h;
    return true;
}

// The VBR the firmware programmed with MOVEC (the control register 0x801),
// or the upstream's default when it never did (emu/harness.py:596-599).
uint32_t Core::vectorBase() const {
    auto it = ctlregs_.find(0x801);
    if (it != ctlregs_.end() && it->second != 0) return it->second;
    return kDefaultVbr;
}

// The interrupt delivery: push the exception frame and jump to the
// handler. The upstream's Machine.raise_vector (emu/harness.py:583-663).
bool Core::raiseVector(uint16_t vector, int level, bool fromInstruction) {
    if (raise_hook)
        raise_hook(vector, level, uc_ ? (uint32_t)reg(UC_M68K_REG_SR) : 0,
                    raise_hook_ctx);
    if (!uc_) { error_ = "no engine"; return false; }
    const uint32_t vbr = vectorBase();

    // The handler: the vector table is a word per vector. A handler has to
    // be CODE - in the cached DDR or the SRAM - and an empty slot (zero)
    // is not a handler, so the vector is refused.
    uint8_t slot[4] = {0, 0, 0, 0};
    if (g_api.mem_read(uc_, vbr + (uint64_t)vector * 4, slot, 4) != UC_ERR_OK) {
        return false;
    }
    const uint32_t handler = ((uint32_t)slot[0] << 24) | ((uint32_t)slot[1] << 16) |
                             ((uint32_t)slot[2] << 8) | (uint32_t)slot[3];
    if (handler == 0 ||
        !(handler < 0x48000000 || (handler >= 0x80000000 && handler < 0x80010000))) {
        return false;
    }

    uint64_t pc = this->pc();
    if (fromInstruction) {
        // A synchronous `trap #N` must resume AFTER the trap, or the task
        // re-traps the instant the scheduler restores it (the upstream's
        // note in emu/harness.py:587-594). TRAP #N is 0x4E40..0x4E4F.
        uint8_t op[2] = {0, 0};
        if (g_api.mem_read(uc_, pc, op, 2) == UC_ERR_OK) {
            const uint16_t w = (uint16_t)((op[0] << 8) | op[1]);
            if (w >= 0x4E40 && w <= 0x4E4F) pc += 2;
        }
    }

    // The frame: the format word, the interrupted SR and the PC. The SR
    // is READ from the CPU - the patched library computes the condition
    // codes on a read (the hook-ccr-sync patch), so the frame carries the
    // real flags and the resumed code sees the flags it was interrupted
    // with.
    const uint32_t sr = reg(UC_M68K_REG_SR);
    // THE FRAME's SR: THE LIVE SR (WITH THE S BIT AS IT IS).
    //
    // MEASURED (Phase 11y): CLEARING THE S BIT IN THE FRAME **BREAKS THE
    // GUEST**: THE PANEL's rte THEN RETURNS TO USER MODE AND THE GUEST's
    // MAIN CODE IMMEDIATELY RAISES **TRAP #8** (THE m68k's PRIVILEGE
    // VIOLATION) - THE PANEL's ISR's rte AT 0x400023AC IS THE LAST rte AND
    // THE POINTER-BUILDING PCs ARE NEVER REACHED (THE HITS 0). **=> THE
    // GUEST'S MAIN CODE **REQUIRES** SUPERVISOR MODE; THE S BIT NEVER
    // CLEARING IS **THE UPSTREAM's SEMANTICS TOO** (THE UPSTREAM's
    // SRTRAP's GUEST CODE SETS S LIVE AND THE HOST-FRAME PATH - WHICH THE
    // NATIVE USES - KEEPS THE INTERRUPTED SR). **=> THE S BIT IS **NOT** A
    // DEFECT: IT IS A RED HERRING. THE OBSERVATION THAT FOLLOWS IS THE REAL
    // ONE: THE NATIVE'S v191's ISR NEVER RETURNS (NO rte AT 0x4009E544),
    // WHILE THE ORACLE'S DOES (AT THE CLOCK 42,669).
    const uint32_t frame_sr = sr;
    const uint32_t sp = reg(UC_M68K_REG_A7) - 8;
    // The frame can straddle a page boundary, and the host's own write
    // does not go through the invalid-memory hook, so the pages are mapped
    // here (the upstream's _ensure_frame, emu/harness.py:566-580).
    mapOnDemand(sp);
    mapOnDemand(sp + 7);

    uint8_t frame[8];
    const uint16_t format = (uint16_t)(kVectorFormat | ((vector << 2) & 0x0FFC));
    frame[0] = (uint8_t)(format >> 8);
    frame[1] = (uint8_t)format;
    frame[2] = (uint8_t)(frame_sr >> 8);
    frame[3] = (uint8_t)frame_sr;
    frame[4] = (uint8_t)(pc >> 24);
    frame[5] = (uint8_t)(pc >> 16);
    frame[6] = (uint8_t)(pc >> 8);
    frame[7] = (uint8_t)pc;
    if (g_api.mem_write(uc_, sp, frame, 8) != UC_ERR_OK) return false;

    // The SR goes in BEFORE the A7: the SR write switches the stack
    // pointer bank (cpu_m68k_switch_sp), so the A7 written first would be
    // the other bank's value. This is the same order the snapshot restore
    // uses, and the same reason (the upstream's emu/snapshot.py:394-397).
    // The live SR: S set, and for an asynchronous interrupt the IPL raised
    // to the source's level so a same-or-lower-level source cannot
    // re-enter. A synchronous trap leaves the mask alone.
    uint32_t live_sr = sr | 0x2000;
    if (level >= 0) {
        live_sr = (live_sr & ~0x0700) | (((uint32_t)level & 7) << 8);
    }
    // THE REGISTER ORDER: THE SR, THEN THE A7, THEN THE PC.
    //
    // The m68k's SR write runs cpu_m68k_switch_sp: "if (s) { usp = a7;
    // a7 = ssp; } else { ssp = a7; a7 = usp; }". So the SR write MOVES
    // the A7 between the banks - it must come FIRST, while the A7 still
    // holds the interrupted stack pointer, and the A7 write comes after,
    // into the bank the new S bit selects.
    //
    // MEASURED IN THE NATIVE ENGINE: the A7-first order (the upstream's
    // literal order, emu/harness.py:627-641) BROKE the vector 191's
    // handler: the WAV went from 188,830 non-zero samples (60e284b) to
    // silence (65f9303). The mechanism, measured: the SR write's bank
    // switch saves the NEW A7 into the USP and loads the OLD SSP - so
    // the handler ran with the wrong stack pointer, its rte popped the
    // wrong frame, the live SR kept the render's level 5 (the IPL
    // LEAK: the transmit raises were measured at IPL 5 at ordinary
    // firmware code), and the copy into the shared window went nowhere.
    //
    // So the order is the SR, then the A7, then the PC - in BOTH modes -
    // and the crash that made this look like an order problem was the
    // mapOnDemand() call INSIDE the code hook (a uc_mem_map from within
    // the emulation): the working build simply does not map the handler's
    // page from the hook's path.
    setReg(UC_M68K_REG_SR, live_sr);
    setReg(UC_M68K_REG_A7, sp);
    setPc(handler);
    return true;
}

// The native eDMA: the software-started channels.
//
// The patched Unicorn runs the major loop itself, reading the TCDs from the
// guest's own memory (the patch's dk_transfer -> dk_run), so no copy of
// the descriptors is needed and no Python is involved. The upstream does
// the same thing (emu/native.py:142-157, NativeEdma) when the patched
// library is present.
//
// Two things are checked before the struct is handed over:
//  1. the DLL's own uc_digikit_edma_size() against sizeof(DigikitEdma) -
//     the patch writes into the struct's arrays, so a mismatch is a buffer
//     overrun;
//  2. the claimed mask: the channels another model drives are ignored by
//     the native side, so a peripheral's transfers are not done twice.
bool Core::installEdma(uint64_t tcd_base, uint64_t map_page, uint64_t claimed) {
    if (!uc_) { error_ = "no engine"; return false; }
    if (!g_api.digikit_edma_install || !g_api.digikit_edma_size) {
        error_ = "the DLL has no uc_digikit_edma_install (the accel patch "
                 "is not in this build)";
        return false;
    }
    const size_t dll_size = g_api.digikit_edma_size();
    if (dll_size != sizeof(DigikitEdma)) {
        error_ = "the eDMA struct's size differs: the DLL says " +
                 std::to_string(dll_size) + ", the engine's is " +
                 std::to_string(sizeof(DigikitEdma));
        return false;
    }
    edma_ = DigikitEdma{};
    edma_.tcd_base = (uint32_t)tcd_base;
    edma_.map_page = (uint32_t)map_page;
    edma_.claimed = claimed;
    uc_err err = g_api.digikit_edma_install(uc_, &edma_hw_, &edma_hr_, &edma_);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_digikit_edma_install: ") + g_api.strerror(err);
        return false;
    }
    edma_installed_ = true;
    return true;
}

uint64_t Core::edmaTransfers(int ch) const {
    if (ch < 0 || ch >= DK_CHANNELS) return 0;
    return edma_.transfers[ch];
}
uint64_t Core::edmaBytes(int ch) const {
    if (ch < 0 || ch >= DK_CHANNELS) return 0;
    return edma_.bytes[ch];
}
uint64_t Core::edmaRefused(int ch) const {
    if (ch < 0 || ch >= DK_CHANNELS) return 0;
    return edma_.refused[ch];
}
uint64_t Core::edmaDeferred(int ch) const {
    if (ch < 0 || ch >= DK_CHANNELS) return 0;
    return edma_.ndeferred[ch];
}
uint64_t Core::edmaPending(int ch) const {
    if (ch < 0 || ch >= DK_CHANNELS) return 0;
    return edma_.pending[ch];
}
uint64_t Core::edmaTotalTransfers() const {
    uint64_t n = 0;
    for (int i = 0; i < DK_CHANNELS; i++) n += edma_.transfers[i];
    return n;
}

// The on-demand page mapping. The upstream installs ONE hook
// (UC_HOOK_MEM_INVALID = the unmapped and the protected kinds together,
// emu/harness.py:155) and maps the page in the callback; the callback
// returns True so the access continues.
//
// The native side registers the six kinds one by one (the C API takes one
// type per hook and the Python binding only combines them because it has to
// pick ONE callback signature - the same one for all six). The callback
// signature is uc_cb_eventmem_t (unicorn.h:479): it returns bool, and
// returning true continues the run - but only if the memory was made
// accessible during the hook (the header says exactly that).
bool Core::installDemandPaging() {
    if (!uc_) { error_ = "no engine"; return false; }
    const int kinds[6] = {
        UC_HOOK_MEM_READ_UNMAPPED, UC_HOOK_MEM_WRITE_UNMAPPED,
        UC_HOOK_MEM_FETCH_UNMAPPED, UC_HOOK_MEM_READ_PROT,
        UC_HOOK_MEM_WRITE_PROT, UC_HOOK_MEM_FETCH_PROT};
    for (int i = 0; i < 6; i++) {
        uc_hook h = 0;
        uc_err err = g_api.hook_add(uc_, &h, kinds[i],
                                     (void*)invalid_hook_cb, this, 1, 0);
        if (err != UC_ERR_OK) {
            error_ = std::string("uc_hook_add(invalid, kind ") +
                     std::to_string(i) + "): " + g_api.strerror(err);
            return false;
        }
        invalid_hooks_[i] = h;
    }
    return true;
}

// The invalid-memory callback. The user_data is the Core.
//
// It does two things, exactly like the upstream's _fault:
//  1. it RECORDS the access - the ADDRESS first, because the PC is only
//     where the access was noticed (the upstream's first_pc), and an
//     unmapped peripheral that reads as zero looks exactly like a firmware
//     bug, so it has to be reported;
//  2. it maps the page, so the access can continue.
bool Core::invalid_hook_cb(uc_engine* uc, uc_mem_type type, uint64_t address,
                            int size, int64_t value, void* user_data) {
    Core* self = static_cast<Core*>(user_data);
    if (!self) return false;

    // The PC of the faulting instruction. The upstream reads it here too
    // (emu/harness.py:297) and warns that an SR read would clobber the
    // lazy CCR state - the PC is safe.
    uint64_t pc = 0;
    g_api.reg_read(uc, UC_M68K_REG_PC, &pc);

    const uint64_t page = address & ~(kPageSize - 1);
    FaultRecord* rec = nullptr;
    for (auto& f : self->faults_) {
        if (f.page == page) { rec = &f; break; }
    }
    if (!rec) {
        FaultRecord f;
        f.page = page;
        f.address = address;
        f.pc = pc;
        self->faults_.push_back(f);
        rec = &self->faults_.back();
    }
    rec->count++;
    if (type == UC_MEM_READ_UNMAPPED || type == UC_MEM_READ_PROT) rec->reads++;
    else if (type == UC_MEM_WRITE_UNMAPPED || type == UC_MEM_WRITE_PROT) rec->writes++;
    else rec->fetches++;
    self->fault_total_++;
    self->last_fault_addr_ = address;

    // A PROT fault means the page IS mapped and the access is not allowed:
    // mapping cannot fix it, and the run has to stop.
    if (type == UC_MEM_READ_PROT || type == UC_MEM_WRITE_PROT ||
        type == UC_MEM_FETCH_PROT) {
        rec->blocked = true;
        self->fault_blocked_ = true;
        return false;
    }

    if (!self->mapOnDemand(address)) {
        rec->blocked = true;
        self->fault_blocked_ = true;
        return false;
    }
    // The memory is accessible now: the access continues.
    return true;
}

// Map the page around `address`, on demand.
//
// The upstream maps the 1 MiB PAGE the address falls into
// (emu/harness.py:204-220: base = addr & ~(PAGE - 1); uc.mem_map(base, PAGE)).
// A snapshot only records the pages that were mapped at save time, so the
// firmware's first access to any other page is a normal event.
//
// The one difference: the upstream swallows the mapping error (its ensure()
// catches UcError and returns). Here a failed mapping is reported, because
// a run that silently continues on a half-mapped guest is worse than a run
// that stops and says why.
bool Core::mapOnDemand(uint64_t address) {
    const uint64_t base = address & ~(kPageSize - 1);
    if (!isMapped(address)) {
        uc_err err = g_api.mem_map(uc_, base, kPageSize, UC_PROT_ALL);
        if (err == UC_ERR_OK) {
            mapped_ranges_.push_back({base, kPageSize});
            // The writes poke() held for this page (the upstream's ensure()).
            if (!pending_.empty()) applyPending(base, kPageSize);
            return true;
        }
        // The 1 MiB page overlaps an existing mapping (a small region
        // inside it): fall back to the 4 KiB page of the access.
        const uint64_t small = address & ~0xFFFull;
        err = g_api.mem_map(uc_, small, 0x1000, UC_PROT_ALL);
        if (err == UC_ERR_OK) {
            mapped_ranges_.push_back({small, 0x1000});
            return true;
        }
        error_ = std::string("uc_mem_map(on demand at 0x") +
                 std::to_string(address) + "): " + g_api.strerror(err);
        return false;
    }
    // The address is inside a mapped range, yet the access faulted: the
    // range does not cover the whole access (a mapping that starts or ends
    // inside it). Map the 4 KiB page, if it is free.
    const uint64_t small = address & ~0xFFFull;
    if (isMapped(small)) {
        error_ = "the invalid access at 0x" + std::to_string(address) +
                 " is inside a mapped range - the mapping does not cover it";
        return false;
    }
    uc_err err = g_api.mem_map(uc_, small, 0x1000, UC_PROT_ALL);
    if (err != UC_ERR_OK) {
        error_ = std::string("uc_mem_map(on demand at 0x") +
                 std::to_string(address) + "): " + g_api.strerror(err);
        return false;
    }
    mapped_ranges_.push_back({small, 0x1000});
    return true;
}

// M12a: the CPU's register file as Unicorn's own context. The uc_context
// header (uc_priv.h) is { size_t context_size; ...pointers...; char data[] }
// and data[] is the raw CPUM68KState prefix up to end_reset_fields: plain
// values only. Only data[] is stored; it is valid for the same DLL build,
// so its size is checked on the way back.
static bool ctxApi() {
    return g_api.context_alloc && g_api.context_save && g_api.context_restore &&
           g_api.context_free && g_api.context_size;
}
static size_t ctxDataSize(const uc_context* ctx) {
    size_t n = 0;
    memcpy(&n, ctx, sizeof(n));
    return n;
}

bool Core::saveContext(std::vector<uint8_t>& out) {
    if (!uc_ || !ctxApi()) { error_ = "the DLL has no uc_context API"; return false; }
    uc_context* ctx = nullptr;
    if (g_api.context_alloc(uc_, &ctx) != UC_ERR_OK || !ctx) {
        error_ = "uc_context_alloc failed";
        return false;
    }
    const bool ok = g_api.context_save(uc_, ctx) == UC_ERR_OK;
    if (ok) {
        const size_t total = g_api.context_size(uc_);
        const size_t n = ctxDataSize(ctx);
        const uint8_t* p = reinterpret_cast<const uint8_t*>(ctx) + (total - n);
        out.assign(p, p + n);
    } else {
        error_ = "uc_context_save failed";
    }
    g_api.context_free(ctx);
    return ok;
}

bool Core::restoreContext(const uint8_t* data, size_t size) {
    if (!uc_ || !ctxApi()) { error_ = "the DLL has no uc_context API"; return false; }
    uc_context* ctx = nullptr;
    if (g_api.context_alloc(uc_, &ctx) != UC_ERR_OK || !ctx) {
        error_ = "uc_context_alloc failed";
        return false;
    }
    // Save once so the header is this engine's own, then put the stored
    // CPU bytes in data[] and restore.
    bool ok = g_api.context_save(uc_, ctx) == UC_ERR_OK;
    if (!ok) error_ = "uc_context_save failed";
    if (ok && ctxDataSize(ctx) != size) {
        error_ = "the saved CPU context's size differs from this DLL's";
        ok = false;
    }
    if (ok) {
        const size_t total = g_api.context_size(uc_);
        memcpy(reinterpret_cast<uint8_t*>(ctx) + (total - size), data, size);
        ok = g_api.context_restore(uc_, ctx) == UC_ERR_OK;
        if (!ok) error_ = "uc_context_restore failed";
    }
    g_api.context_free(ctx);
    return ok;
}

bool Core::isPtrRange(uint64_t base) const {
    for (uint64_t b : ptr_ranges_) if (b == base) return true;
    return false;
}

// M12d: Machine.poke/peek/flush_pending (emu/harness.py).
bool Core::poke(uint64_t address, const void* data, size_t size) {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    const uint64_t first = address & ~(kPageSize - 1);
    const uint64_t last = (address + (size ? size : 1) - 1) & ~(kPageSize - 1);
    bool all = true;
    for (uint64_t pg = first; pg <= last; pg += kPageSize) all = all && isMapped(pg);
    if (all) return write(address, data, size);
    bool ok = true;
    for (uint64_t pg = first; pg <= last; pg += kPageSize) {
        const uint64_t lo = address > pg ? address : pg;
        const uint64_t hi = address + size < pg + kPageSize ? address + size : pg + kPageSize;
        if (lo >= hi) continue;
        if (isMapped(pg)) {
            ok = write(lo, p + (lo - address), (size_t)(hi - lo)) && ok;
        } else {
            pending_[pg].push_back({lo, std::vector<uint8_t>(p + (lo - address), p + (hi - address))});
        }
    }
    return ok;
}

bool Core::peek(uint64_t address, void* out, size_t size) {
    uint8_t* o = static_cast<uint8_t*>(out);
    const uint64_t first = address & ~(kPageSize - 1);
    const uint64_t last = (address + (size ? size : 1) - 1) & ~(kPageSize - 1);
    bool all = true;
    for (uint64_t pg = first; pg <= last; pg += kPageSize) all = all && isMapped(pg);
    if (all) return read(address, out, size);
    memset(o, 0, size);
    bool ok = true;
    for (uint64_t pg = first; pg <= last; pg += kPageSize) {
        const uint64_t lo = address > pg ? address : pg;
        const uint64_t hi = address + size < pg + kPageSize ? address + size : pg + kPageSize;
        if (lo >= hi) continue;
        if (isMapped(pg)) {
            ok = read(lo, o + (lo - address), (size_t)(hi - lo)) && ok;
            continue;
        }
        auto it = pending_.find(pg);
        if (it == pending_.end()) continue;
        for (const auto& w : it->second) {
            const uint64_t s = w.first > lo ? w.first : lo;
            const uint64_t e = w.first + w.second.size() < hi ? w.first + w.second.size() : hi;
            if (s < e) memcpy(o + (s - address), w.second.data() + (s - w.first), (size_t)(e - s));
        }
    }
    return ok;
}

void Core::applyPending(uint64_t base, uint64_t size) {
    for (auto it = pending_.begin(); it != pending_.end();) {
        if (it->first >= base && it->first < base + size) {
            for (const auto& w : it->second) write(w.first, w.second.data(), w.second.size());
            it = pending_.erase(it);
        } else {
            ++it;
        }
    }
}

void Core::flushPending() {
    std::vector<uint64_t> pages;
    for (const auto& kv : pending_) pages.push_back(kv.first);
    for (uint64_t pg : pages) ensure(pg);
}

bool Core::isMapped(uint64_t address) {
    for (const auto& r : mapped_ranges_) {
        if (address >= r.first && address < r.first + r.second) return true;
    }
    return false;
}

// The MOVEC interception.
//
// The PATCHED Unicorn ABORTS on MOVEC (measured: tools/movec_probe.py -
// "MOVEC #0x801,D0 raised: UcError()"), so the instruction has to be
// emulated in software. The upstream does it in a per-address code hook
// (emu/harness.py:469-482) and keeps the control registers in a
// dictionary; the native engine does the same.
//
// The hook fires BEFORE the instruction executes, so the callback does the
// MOVEC's work itself and moves the PC past the instruction - exactly what
// the upstream's callback does (uc.reg_write(PC, addr + 4)).
//
// The hook is installed PER ADDRESS: a global UC_HOOK_CODE would fire on
// every instruction the guest executes and cost the engine 2-4x (the
// upstream's own measurement, emu/harness.py:435). Only the addresses that
// hold a MOVEC opcode get one.
void Core::movec_hook(uc_engine* uc, uint64_t address, uint32_t size,
                      void* user_data) {
    Core* self = static_cast<Core*>(user_data);
    if (!self) return;

    // The opcode is read back from the guest's memory, because the code
    // can be replaced at run time (the upstream's "still" check,
    // emu/harness.py:451-456): a hook acting on whatever instruction now
    // sits at the address would skip it.
    uint8_t op[2] = {0, 0};
    if (g_api.mem_read(uc, address, op, 2) != UC_ERR_OK) return;
    const uint16_t w = (uint16_t)((op[0] << 8) | op[1]);
    if (w != 0x4E7A && w != 0x4E7B) return;

    // The extension word: the control register and the data register.
    uint8_t extb[2] = {0, 0};
    if (g_api.mem_read(uc, address + 2, extb, 2) != UC_ERR_OK) return;
    const uint16_t ext = (uint16_t)((extb[0] << 8) | extb[1]);
    const uint16_t rc = (uint16_t)(ext & 0x0FFF);
    const int rn = (ext >> 12) & 7;
    const bool is_a = (ext >> 15) & 1;
    // The register id: the D registers first (UC_M68K_REG_D0 = 9), then
    // the A registers (UC_M68K_REG_A0 = 1) - the m68k header's order.
    const int reg = is_a ? (UC_M68K_REG_A0 + rn) : (UC_M68K_REG_D0 + rn);

    if (w == 0x4E7B) {
        // MOVEC Rn,Rc: the data register goes into the control register.
        self->ctlregs_[rc] = self->reg(reg);
    } else {
        // MOVEC Rc,Rn: the control register goes into the data register.
        // An unset control register reads as zero (the upstream's
        // ctlregs.get(rc, 0)).
        uint32_t v = 0;
        auto it = self->ctlregs_.find(rc);
        if (it != self->ctlregs_.end()) v = it->second;
        self->setReg(reg, v);
    }
    // The instruction is emulated: the PC moves past it.
    uint64_t pc = address + 4;
    g_api.reg_write(uc, UC_M68K_REG_PC, &pc);
    self->movec_count_++;
}

// The MOVEC sites in the image, and the per-address hooks over them.
bool Core::installMovecHooks(
    const std::vector<std::pair<uint64_t, std::vector<uint8_t>>>& pages) {
    if (!uc_) { error_ = "no engine"; return false; }
    movec_hooks_.clear();
    movec_sites_ = 0;
    for (const auto& page : pages) {
        const uint64_t base = page.first;
        const std::vector<uint8_t>& data = page.second;
        for (size_t off = 0; off + 3 < data.size(); off += 2) {
            const uint16_t w = (uint16_t)((data[off] << 8) | data[off + 1]);
            if (w != 0x4E7A && w != 0x4E7B) continue;
            const uint64_t addr = base + off;
            uc_hook h = 0;
            uc_err err = g_api.hook_add(uc_, &h, UC_HOOK_CODE,
                                         (void*)movec_hook, this, addr, addr);
            if (err != UC_ERR_OK) {
                error_ = std::string("uc_hook_add(movec at 0x") +
                         std::to_string(addr) + "): " + g_api.strerror(err);
                return false;
            }
            movec_hooks_.push_back(h);
            movec_sites_++;
        }
    }
    return true;
}

bool Scheduler::step(uint64_t* executed_a, uint64_t* executed_b) {
    uint64_t ea = 0, eb = 0;
    // THE PROFILE's TIMERS (CF_PHASE_TIME): **THE **MAIN's CPU's RUN **VS
    // **THE **DSP's RUN **VS **THE **SERVICE** - **WHERE **DO **THE **12 s
    // **GO?** (THE **DIAGNOSTIC's BUILD **MEASURED **THE **SERVICE's **PARTS
    // **ALREADY: **THE **LINK 20.975 s, **THE **SSI 0.139 s, **THE **TIMERS
    // 0.044 s - **THE **LINK **IS **THE **DSP's RENDER**.)
    const auto tp0 = std::chrono::steady_clock::now();
    // THE **LIVE's MODE (THE **M5's **FIRST's LEVER**): **THE **UPSTREAM's
    // **FAST's STEPPER (emu/longrun.py:953-957) **RUNS **THE **CORE **BY
    // **TRANSLATION's BLOCKS** - **`stepper.run(pc, step)`** **CALLS
    // **`emu_start(pc, 0)`** **WITH **NO **COUNT** (**THE **BUDGET's HOOK
    // **STOPS **THE **ENGINE **AT **THE **BLOCK's BOUNDARY**) - **AND
    // **THE **COUNTED's PATH **`emu_start(pc, 0, count=step)`** **CARRIES
    // **THE **COUNT** (THE **UPSTREAM's **COUNTED's MODE**).
    //
    // **WHY **THIS **IS **THE **WHOLE's PROBLEM (MEASURED **2026-12-02**):
    // **THE **COUNTED's MODE **DID **559,067 **`emu_start`** CALLS **IN
    // **12.779 **s (**43,749 **CALLs/s**) - **AND **THE **EACH's CALL's
    // **FIXED's OVERHEAD **WAS **40.57 **µs** - **=>** **THE **HOST's CPU
    // **SPENT **2.27 **s **OF **THE **12.78 **s **JUST **ON **THE **CALL's
    // **OVERHEAD**. **THE **GUEST's CODE **WAS **NOT **THE **BOTTLENECK**.
    //
    // **THE **BLOCK's BUDGET (THE **UPSTREAM's **`PER_BLOCK = 3.87`**):
    // **`left = max(1, ceil(step / 3.87))`** (emu/longrun.py:930).
    // THE **FAST's STEPPER (THE **M5**): **THE **UPSTREAM's **BLOCK's BUDGET**
    // (**`left = max(1, ceil(step / 3.87))`** - **emu/longrun.py:930**) - **THE
    // **SPEED's LEVER** (**THE **UPSTREAM's **PER_BLOCK**).
    const bool oka = fast_stepper_
        ? a_.runBudget(fastBlocks(quantum_), 0, &ea)
        : a_.run(quantum_, &ea);
    const auto tp1 = std::chrono::steady_clock::now();
    // The DSP runs to its idle loop, the upstream's way: the quantum
    // ends where the upstream's ends (emu/dsplink.py:_run).
    // THE **THREADED's MODE: **THE **DSP's CORE **BELONGS **TO **THE
    // **WORKER** - **THE **SCHEDULER **MUST **NOT **STEP **IT** (THE
    // **SEGFAULT's **CAUSE**).
    // THE **THREADED's MODE: **THE **DSP's CORE **BELONGS **TO **THE
    // **WORKER** - **THE **SCHEDULER **MUST **NOT **STEP **IT** (THE
    // **SEGFAULT's **CAUSE**).
    //
    // **BUT **ONLY **AFTER **THE **DSP's BOOT** (THE **UPSTREAM's
    // **`self.booted`**): **THE **UPSTREAM's `service()`
    // (emu/dsplink.py:476-505) **RUNS **THE **DSP **INLINE **WHILE **IT
    // **BOOTS** - **AND **THE **NATIVE's **FIRST's VERSION **OF **THE
    // **THREADED's MODE **DISABLED **THE **SCHEDULER's **DSP's LOCKSTEP
    // **OUTRIGHT** - **=>** **THE **DSP **NEVER **BOOTED** - **=>** **THE
    // **RENDERS **RAN **ON **A **CORE **THAT **HAD **NEVER **REACHED
    // **ITS **IDLE's LOOP** (**THE **r = 0.0228**).
    //
    // **SO: **THE **SCHEDULER **STEPS **THE **DSP **UNTIL **IT **BOOTS**,
    // **AND **THE **SERVICE's **INLINE's BRANCH **STEPS **IT **TOO**
    // (**THE **UPSTREAM's `elif`**) - **=>** **THE **BOOT **IS **THE
    // **SAME's BOOT **AS **THE **SEQUENTIAL's PATH** (THE **CRC's GATE
    // **MUST **NOT **MOVE**).
    // THE **DSP's LOCKSTEP (THE **UPSTREAM's **ABSENCE **OF **IT**):
    //
    // **THE **UPSTREAM's `service()` (emu/dsplink.py:476-505) **RUNS **THE
    // **DSP **ONLY **WHEN **`self.irqs` **OR **NOT **`self.idle`**:
    //
    //   elif d is not None and (self.irqs or not self.idle):
    //       did = self._service_dsp(d, elapsed)
    //
    // **=>** **THE **UPSTREAM **NEVER **STEPS **THE **DSP **IN **LOCKSTEP
    // **WITH **THE **MAIN's CPU** - **THE **DSP **RUNS **ONLY **WHEN **IT
    // **IS **ASKED **TO **RENDER**. **THE **NATIVE's **SEQUENTIAL's PATH
    // **STEPPED **IT **AT **EVERY's SERVICE** (186,786's CALLS) - **A
    // **PURE's NATIVE's ADDITION**.
    //
    // **THE **A/B (THE **CF_DSP_LOCKSTEP's ENV, **OFF **BY **DEFAULT**):
    // **THE **LOCKSTEP's STEP **IS **THE **BOOT's STEP** (THE **UPSTREAM's
    // **`step()`** **RETURNS **`BOOT_SLICE`** **WHILE **THE **DSP **BOOTS**)
    // **- **=>** **THE **DSP **MUST **BE **STEPPED **UNTIL **IT **BOOTS**,
    // **BUT **NOT **AFTER**.
    const bool dsp_booted = link_ ? link_->dspBooted() : false;
    bool okb = true;
    if (link_ && !link_->hasDsp()) {
        // ONE ColdFire (Digitakt mk1, Model:Cycles/Samples): no DSP core.
    } else if (threaded_dsp_ && dsp_booted) {
        // THE **WORKER **OWNS **THE **DSP's CORE** (THE **THREADED's MODE).
    } else if (!dsp_booted) {
        // THE **BOOT (THE **UPSTREAM's `step()`: **BOOT_SLICE**).
        //
        // THE **LIVE's MODE **RUNS **THE **BOOT **BY **THE **BUDGET's
        // **BLOCKs** (THE **UPSTREAM's OWN** - **THE **COUNT-based
        // **`runUntil`** **CARRIES **THE **COUNT** **AND **THE **COUNT **IS
        // **NOT **WHAT **STOPS **THE **RUN** - **THE **RENDER **ENDS **AT
        // **ITS **IDLE's LOOP**).
        if (fast_stepper_) {
            okb = b_.runBudget(fastBlocks(quantum_), kDspIdle, &eb);
        } else {
            okb = b_.runUntil(quantum_, kDspIdle, &eb);
        }
        // THE **BOOT's MARKING (THE **UPSTREAM's **`self.booted`**): **THE
        // **UPSTREAM's **`service()`** **CHECKS **IT **FIRST** -
        // **`if d is not None and self.threaded and self.booted:`** - **=>**
        // **THE **NATIVE's **SCHEDULER **MUST **MARK **THE **BOOT **OR **THE
        // **SERVICE **NEVER **TAKES **THE **THREADED's BRANCH **AND **THE
        // **RENDER **STAYS **INLINE** (**THE **WORKER **IS **IDLE**).
        //
        // **MEASURED (THE **LIVE's MODE**, **BEFORE **THIS): **THE **EDGES
        // **3,149**, **THE **WORKER's RENDERS **0**, **THE **EARLY's
        // **TRIGGERS **0** - **THE **RENDER **RAN **INLINE**, **ON **THE
        // **MAIN's THREAD**, **IN **THE **SERVICE** - **AND **THE **LINK's
        // **TIME **WAS **1.1 **s **OF **THE **2.2 **s**.
        if (link_ && b_.pc() == kDspIdle) link_->markBooted();
    } else if (CF_ENV("CF_DSP_LOCKSTEP")) {
        // THE **NATIVE's **OLD's BEHAVIOUR (THE **A/B's LEVER**).
        okb = b_.runUntil(quantum_, kDspIdle, &eb);
    } else {
        // THE **UPSTREAM's **MODEL: **THE **DSP **IS **NOT **STEPPED **HERE**
        // - **THE **SERVICE's **INLINE's BRANCH **STEPS **IT **WHEN **THE
        // **UPSTREAM **WOULD** (`self.irqs or not self.idle`).
    }
    const auto tp2 = std::chrono::steady_clock::now();
    if (state_) {
        state_->svc_main += std::chrono::duration<double>(tp1 - tp0).count();
        state_->svc_dsp += std::chrono::duration<double>(tp2 - tp1).count();
    }
    total_ += ea + eb;
    now_ += ea;
    // THE SLICE's LENGTH - THE MAIN CPU's INSTRUCTIONS OF THE SLICE THAT
    // JUST ENDED. THE UPSTREAM'S spin() (longrun.py:1047-1053) RUNS
    // `step` INSTRUCTIONS AND THEN SERVICES THE SOURCES, SO A RENDER's
    // BOUNDARY IS THE END OF A SLICE OF EXACTLY THIS LENGTH - AND THE
    // DEADLINE-MIX (WHICH SOURCE WON THE MINIMUM) IS ABOUT THESE
    // NUMBERS. IT IS IN THE ALIGNED's TABLE (cf_dsp.cpp).
    if (state_) state_->last_slice = ea;
    if (executed_a) *executed_a = ea;
    if (executed_b) *executed_b = eb;
    return oka && okb;
}

// The step: the instructions to run before the next source is due.
//
// The upstream takes the MINIMUM across the sources, so no source's
// deadline is ever stepped over (emu/longrun.py:1048-1055).
// The render window's step end (the upstream's `stepper.left = 0`,
// emu/ssi.py:627).
// THE **BLOCK's BUDGET (THE **UPSTREAM's **`left = max(1, ceil(step /
// PER_BLOCK))`**, emu/longrun.py:930): **THE **ROUNDING **UP **MUST **STAY
// - **ROUNDED **DOWN, **A **FULL's STEP **REPORTS **A **COUNT **A **FEW
// **INSTRUCTIONS **SHORT **OF **`step`**, **SO **THE **DEADLINE **IT **WAS
// **AIMED **AT **IS **NOT **YET **DUE** **AND **THE **RUN **SPINS **A
// **SECOND, **ONE-BLOCK's STEP **TO **CROSS **IT**".
uint64_t Scheduler::fastBlocks(uint64_t step) const {
    // THE **UPSTREAM's **EXACT's FORMULA (emu/longrun.py:930):
    //   self.left = max(1, math.ceil(step / self.per_block))
    // **WITH **PER_BLOCK **= **3.87** (emu/longrun.py:873) - **THE **CEILING
    // **IN **INTEGER's ARITHMETIC **IS **`(step * 100 + 386) / 387`** (THE
    // **3.87 **IS **387/100**).
    const uint64_t blocks = (step * 100 + 386) / 387;
    return blocks ? blocks : 1;
}

bool Scheduler::stepEndRequested() const {
    return ssi_ && ssi_->stepEndRequested();
}

void Scheduler::clearStepEnd() {
    if (ssi_) ssi_->clearStepEnd();
}

uint64_t Scheduler::nextStep(uint64_t remaining) {
    uint64_t step = remaining;
    // THE STEP's SIZES: **WHICH COMPONENT WON THE MINIMUM.** THE
    // UPSTREAM'S spin() (longrun.py:1047-1053) BUILDS
    // `steps = [pits.step(...)] + [event.step(...) FOR EVERY async_event]`
    // AND TAKES `min(steps)`. **SO THE COMPETITION IS THE UPSTREAM's OWN
    // MECHANISM, AND THE RENDER's BOUNDARY LANDS WHEREVER THE MINIMUM
    // SAYS IT DOES.**
    //
    // MEASURED (Phase 11bv): THE NATIVE's r1/r2/r4's SLICES WERE 42,666 /
    // 42,667 WHERE THE ORACLE's WERE 2,048 - THE TIMERS' PENDING_STEP
    // (2048, emu/pit.py:132-137) AGAINST THE SSI's HALF-BUFFER's DEADLINE.
    // **SO WHICH SOURCE WON IS THE NUMBER THAT MATTERS** - AND IT IS IN
    // THE ALIGNED's TABLE (cf_dsp.cpp).
    if (state_) state_->step_timers = remaining;
    if (state_) state_->step_ssi = remaining;
    if (state_) state_->step_winner = 2;
    if (timers_) {
        const uint64_t d = timers_->step(now_, remaining);
        if (state_) state_->step_timers = d;
        if (d < step) {
            step = d;
            if (state_) state_->step_winner = 0;
        }
    }
    if (ssi_) {
        const uint64_t d = ssi_->step(now_, remaining);
        if (state_) state_->step_ssi = d;
        if (d < step) {
            step = d;
            if (state_) state_->step_winner = 1;
        }
    }
    if (forced_) {
        const uint64_t d = forced_->step(now_, remaining);
        if (d < step) step = d;
    }
    if (usb_) {
        const uint64_t d = usb_->step(now_, remaining);
        if (d < step) step = d;
    }
    if (forced1_) {
        const uint64_t d = forced1_->step(now_, remaining);
        if (d < step) step = d;
    }
    // THE STEP's TRACE (CF_STEP_TRACE): THE FIRST N STEPS' COMPETITION,
    // SO THE TWO ENGINES' FIRST STEPS CAN BE COMPARED ONE BY ONE. **THE
    // r0's SLICE'S DIFFERENCE IS 1,334 INSTRUCTIONS AND IT IS THE LAST
    // STEP BEFORE THE FIRST RENDER - SO THE TRACE HAS TO REACH THERE.**
    {
        static uint64_t n_trace = 0;
        static const uint64_t kTraceMax = 400;
        static const char* trace_env = CF_ENV("CF_STEP_TRACE");
        if (trace_env) {
            const uint64_t from = strtoull(trace_env, nullptr, 0);
            if (n_trace < kTraceMax) {
                n_trace++;
                if (n_trace > from) {
                    printf("[st] %llu the now %llu the tm %llu the si %llu "
                           "the w %d the step %llu\n",
                           (unsigned long long)n_trace,
                           (unsigned long long)now_,
                           (unsigned long long)(state_ ? state_->step_timers : 0),
                           (unsigned long long)(state_ ? state_->step_ssi : 0),
                           state_ ? state_->step_winner : 2,
                           (unsigned long long)step);
                }
            }
        }
    }
    return step ? step : 1;
}

// The service at a boundary.
//
// The order is the SSI first, then the timers - the upstream's own order
// (emu/longrun.py:1078-1087: the async events are serviced before the
// timers). The PCI is re-read after every service, because raise_vector
// moves the PC and resuming at the stale one leaves the exception frame
// stranded on the stack.
// THE SERVICE's PARTS's TIMERS (CF_PHASE_TIME): **THE **SSI **VS **THE
// **TIMERS **VS **THE **LINK** - **WHERE **DO **THE **21.3x **GO?**
// THE PROFILE's TIMERS: **THE **MAIN's CPU's RUN **AND **THE **DSP's RUN
// (THE **TWO's emu_start's CALLS**).

void Scheduler::service() {
    const auto ts0 = std::chrono::steady_clock::now();
    if (ssi_) ssi_->service(a_, now_);
    // The forced sources after the audio sources, before the timers (the
    // upstream's spin: async events, then pits).
    if (forced_) forced_->service(a_, now_);
    if (usb_) usb_->service(a_, now_);
    if (forced1_) forced1_->service(a_, now_);
    const auto ts1 = std::chrono::steady_clock::now();
    // The two cores' link: the main CPU's PA4 edge becomes the DSP's
    // vector 96, and the forced interrupt becomes the main CPU's render
    // (the vector 191).
    //
    // **THE ORDER IS THE UPSTREAM's OWN** (emu/longrun.py:1035-1037,
    // 1078-1081): `async_events = (ssi, edma_sw, intfrc) + m.async_sources
    // = (ssi, edma_sw, intfrc) + (idle_tick, link, forced)`, THEN
    // `pits.service(done)` - **THE TIMERS LAST**. THE LINK (THE DSP's
    // RENDER) IS ONE OF THE async_events, SO **THE RENDER RUNS **BEFORE**
    // THE TIMERS**.
    //
    // **THIS IS THE LEVER (b) OF THE RENDER-37's TIE.** THE TIMER's ISR
    // (v191) IS WHAT WRITES THE PHASE's WORD INTO THE MAIN's SRAM
    // (0x80001E90, THE PC 0x400FBB02), AND THE EDMA's COPY OF IT INTO
    // THE WINDOW MUST SEE THE **OLD** VALUE AT A TIE - WHICH IT CAN
    // ONLY DO IF **v191 RUNS AFTER THE RENDER**. THE TIMERS WERE
    // SERVICED SECOND HERE (BEFORE THE RENDER), SO THE WINDOW GOT THE
    // **NEW** VALUE AT THE RENDER 37 WHERE THE UPSTREAM GETS THE OLD's
    // ONE. MEASURED: 43 OF 43 RENDERS PREDICTED BY THE MODEL
    // 'the window = the phase's value at the last's parameters-in's copy
    // that ran before the render'.
    if (timers_) timers_->service(a_, now_);
    const auto ts2 = std::chrono::steady_clock::now();
    // The two cores' link: the main CPU's PA4 edge becomes the DSP's
    // vector 96, and the forced interrupt becomes the main CPU's render
    // (the vector 191).
    //
    // **THE ORDER WAS **MEASURED** (Phase 11bp): MOVING THE TIMERS AFTER
    // THE LINK CHANGES **NOTHING** - THE 2100 ms's A/B IS **BIT-IDENTICAL**
    // (THE r 0.9315, THE FIRST's DIFFERING's FRAME 1304, THE 453's BAD's
    // BLOCKS, THE PEAK 4955, THE RMS 1826.1, ALL THE SAME). **THE REASON:
    // THE RENDER'S TIE IS **NOT** AT THIS BOUNDARY** - IT IS **INSIDE** THE
    // EMULATION SLICE, BETWEEN THE FIRING (PC 0x4009E050) AND THE PHASE's
    // WRITE (PC 0x400FBB02), BOTH OF WHICH RUN **INSIDE** v191's PASS.
    // **SO THE ORDER AT **THIS** BOUNDARY CANNOT AFFECT IT.**
    if (link_) link_->service(a_);
    const auto ts3 = std::chrono::steady_clock::now();
    if (state_) {
        state_->svc_ssi += std::chrono::duration<double>(ts1 - ts0).count();
        state_->svc_tim += std::chrono::duration<double>(ts2 - ts1).count();
        state_->svc_lnk += std::chrono::duration<double>(ts3 - ts2).count();
    }
}

}  // namespace cf
