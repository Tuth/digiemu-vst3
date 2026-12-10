// M12d: the native cold boot, stage 1 (cf_coldboot.h) - emu/dspboot.run,
// emu/gpio.py and emu/harness.py's Machine, in the upstream's order.
#include "cf_coldboot.h"

#include <cstring>

#include "cf_syx.h"

namespace cf {

namespace {
constexpr uint32_t kGpio = 0xEC094000;
constexpr uint32_t kPpdsdrC = kGpio + 0x18 + 2;   // 0xEC09401A: the pins (read)
constexpr uint32_t kPpdsdrD = kGpio + 0x18 + 3;   // 0xEC09401B: write 1 sets
constexpr uint32_t kPclrrD = kGpio + 0x24 + 3;    // 0xEC094027: write 0 clears
constexpr uint8_t kDriveBit = 0x10, kSenseBit = 0x08;
constexpr uint32_t kStackTop = 0x40800000;

uint32_t be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
void put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
}  // namespace

ColdBoot::ColdBoot() {}
ColdBoot::~ColdBoot() { esdhc_.reset(); core_.destroy(); }

// do_flash_read: the stack holds (ret, off, len, dest); copy, d0 = 0, return.
void ColdBoot::onFlashRead(uc_engine*, uint64_t, uint32_t, void* user) {
    ColdBoot* s = static_cast<ColdBoot*>(user);
    Core& c = s->core_;
    const uint32_t sp = c.reg(UC_M68K_REG_A7);
    uint8_t a[16];
    c.read(sp, a, 16);
    const uint32_t ret = be32(a), off = be32(a + 4), ln = be32(a + 8), dest = be32(a + 12);
    if (ln && dest && (uint64_t)off + ln <= s->flash_.size()) {
        for (uint64_t p = 0; p < (uint64_t)ln + 0x100000; p += 0x100000)
            c.ensure((uint32_t)(dest + p));
        c.write(dest, s->flash_.data() + off, ln);
        s->st_.reads++;
    }
    c.setReg(UC_M68K_REG_D0, 0);
    c.setReg(UC_M68K_REG_A7, sp + 4);
    c.setPc(ret);
}

// do_depack_copy: a runaway copy length is clamped to 1.
void ColdBoot::onDepack(uc_engine*, uint64_t, uint32_t, void* user) {
    ColdBoot* s = static_cast<ColdBoot*>(user);
    if (s->core_.reg(UC_M68K_REG_D2) > kDepackCap) {
        s->st_.clamps++;
        s->core_.setReg(UC_M68K_REG_D2, 1);
    }
}

// do_pend_call: the completion semaphore's count = 1, so the pend returns.
void ColdBoot::onPend(uc_engine*, uint64_t, uint32_t, void* user) {
    ColdBoot* s = static_cast<ColdBoot*>(user);
    uint8_t one[4];
    put32(one, 1);
    s->core_.write(s->completion_sem_, one, 4);
    s->st_.kicks++;
}

// do_task_create: diagnostic upstream, but the park rule counts the sites.
void ColdBoot::onTaskCreate(uc_engine*, uint64_t addr, uint32_t, void* user) {
    ColdBoot* s = static_cast<ColdBoot*>(user);
    for (uint64_t a : s->task_sites_hit_)
        if (a == addr) return;
    s->task_sites_hit_.push_back(addr);
    s->st_.tasks++;
}

// do_halt: every 20000th idle-spin pass raises the scheduler's tick.
void ColdBoot::onHalt(uc_engine*, uint64_t, uint32_t, void* user) {
    ColdBoot* s = static_cast<ColdBoot*>(user);
    s->st_.spin++;
    if (s->st_.spin % kTickEvery == 0) s->core_.raiseVector(kTickVec, -1, false);
}

// emu/gpio.py SdGate: port C bit 3 follows port D bit 4.
void ColdBoot::onGateSet(uc_engine*, uc_mem_type, uint64_t, int, int64_t v, void* user) {
    ColdBoot* s = static_cast<ColdBoot*>(user);
    if (v & kDriveBit) { s->st_.driven = 1; s->st_.gate_sets++; }
}
void ColdBoot::onGateClear(uc_engine*, uc_mem_type, uint64_t, int, int64_t v, void* user) {
    ColdBoot* s = static_cast<ColdBoot*>(user);
    if (!(v & kDriveBit)) { s->st_.driven = 0; s->st_.gate_clears++; }
}
void ColdBoot::onGateSense(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    ColdBoot* s = static_cast<ColdBoot*>(user);
    s->st_.gate_senses++;
    uint8_t cur = 0;
    s->core_.read(kPpdsdrC, &cur, 1);
    cur = (uint8_t)((cur & ~kSenseBit) | (s->st_.driven ? kSenseBit : 0));
    s->core_.write(kPpdsdrC, &cur, 1);
}

// Machine.install_mmio: the forced value written over the register on read.
void ColdBoot::onForced(uc_engine*, uc_mem_type, uint64_t, int, int64_t, void* user) {
    Forced* f = static_cast<Forced*>(user);
    uint8_t b[4];
    put32(b, f->value);
    f->self->core_.write(f->addr, b, 4);
}

bool ColdBoot::create(const Options& o, std::string* why) {
    std::vector<uint8_t> c;
    if (!syx::container(o.syx, c, why) || !syx::mainOs(c, img_, why)) return false;
    syx::flash(c, flash_);
    syx::section7(c, s7_);
    if (!prof_.resolve(img_.data(), img_.size(), kMainLoad, why)) return false;
    entry_ = prof_.addr("entry");
    completion_sem_ = prof_.addr("completion_sem");

    // Machine(): the engine (CFV4E, NO_MEM_EXIT) and the on-demand paging.
    if (!core_.loadApi(o.dll) || !core_.create("main") || !core_.installDemandPaging()) {
        if (why) *why = core_.error();
        return false;
    }
    // install_isa_patches_scoped: the MOVEC sites of the MAIN OS (FF1 is
    // the patched library's own).
    std::vector<std::pair<uint64_t, std::vector<uint8_t>>> pages = {{kMainLoad, img_}};
    bool ok = core_.installMovecHooks(pages);
    // The scoped side effects, in dspboot.run's order. The transport call
    // sites and task_start are diagnostic-only and left out; task_create's
    // sites stay, because cold_boot's park rule counts them.
    using CB = void (*)(uc_engine*, uint64_t, uint32_t, void*);
    auto at = [&](uint32_t a, CB cb) { ok = ok && core_.installCodeHook(a, a, cb, this); };
    at(prof_.addr("flash_read"), &ColdBoot::onFlashRead);
    at(prof_.addr("depack_copy"), &ColdBoot::onDepack);
    at(prof_.addr("pend_call"), &ColdBoot::onPend);
    for (int64_t site : prof_.get("task_create_sites").v) at((uint32_t)site, &ColdBoot::onTaskCreate);
    // find_idle_spins: every `bra.b *` (60 FE) at an even offset.
    for (size_t off = 0; off + 1 < img_.size(); off += 2)
        if (img_[off] == 0x60 && img_[off + 1] == 0xFE) at(kMainLoad + (uint32_t)off, &ColdBoot::onHalt);
    if (!ok) {
        if (why) *why = "the code hooks: " + core_.error();
        return false;
    }
    using MB = void*;
    if (o.sdgate) {
        ok = core_.installWriteHook(kPpdsdrD, kPpdsdrD, UC_HOOK_MEM_WRITE, (MB)&ColdBoot::onGateSet, this) &&
             core_.installWriteHook(kPclrrD, kPclrrD, UC_HOOK_MEM_WRITE, (MB)&ColdBoot::onGateClear, this) &&
             core_.installWriteHook(kPpdsdrC, kPpdsdrC, UC_HOOK_MEM_READ, (MB)&ColdBoot::onGateSense, this);
        if (!ok) {
            if (why) *why = "the SdGate hooks: " + core_.error();
            return false;
        }
    }
    if (o.esdhc) {
        SdDriver drv;
        drv.bringup = prof_.addr("sd_bringup");
        drv.flag = prof_.addr("sd_flag");
        if (!drv.flag) {
            if (why) *why = "the SD driver is not resolved in this image";
            return false;
        }
        core_.ensure(Esdhc::kBase);
        esdhc_.reset(new Esdhc(core_, drv));
        std::string w;
        if (!esdhc_->card().open(o.card, &w)) {
            if (why) *why = "the +Drive: " + w;
            return false;
        }
        if (!o.card_writes.empty() &&
            !esdhc_->card().loadWrites(o.card_writes.data(), o.card_writes.size(), &w)) {
            if (why) *why = "the +Drive's writes: " + w;
            return false;
        }
        if (!esdhc_->install(true)) {
            if (why) *why = "the eSDHC hooks: " + core_.error();
            return false;
        }
    }
    // m.mmio + install_mmio (scoped): EC070004, DSPI0 SR, the serial TX done.
    static const uint32_t kForced[3][2] = {
        {0xEC070004, 0x0D000000}, {0xFC05C02C, 0x100000F0}, {0xEC03802C, 0x80000000}};
    for (const auto& f : kForced) {
        forced_.emplace_back(new Forced{this, f[0], f[1]});
        if (!core_.installWriteHook(f[0], f[0] + 3, UC_HOOK_MEM_READ, (MB)&ColdBoot::onForced,
                                    forced_.back().get())) {
            if (why) *why = "the forced MMIO hooks: " + core_.error();
            return false;
        }
    }
    if (!core_.installExceptions()) {
        if (why) *why = core_.error();
        return false;
    }
    // m.load(main_img, MAIN_LOAD); m.ensure(0x40800000); SR, A7, the entry.
    for (size_t off = 0; off < img_.size(); off += kPageSize) core_.ensure(kMainLoad + off);
    core_.ensure(kMainLoad);
    if (!core_.write(kMainLoad, img_.data(), img_.size())) {
        if (why) *why = "the MAIN OS load: " + core_.error();
        return false;
    }
    core_.ensure(kStackTop);
    core_.setReg(UC_M68K_REG_SR, 0x2700);
    core_.setReg(UC_M68K_REG_A7, kStackTop);
    core_.setPc(entry_);
    return true;
}

bool ColdBoot::run(uint64_t count, uint64_t* executed) {
    uint64_t ex = 0;
    const bool ok = core_.run(count, &ex);
    done_ += ex;
    if (executed) *executed = ex;
    return ok;
}

uint64_t ColdBoot::runToPark(uint64_t chunk, uint64_t limit, uint64_t idle_fraction) {
    uint64_t done = 0;
    while (done < limit) {
        const uint64_t spins = st_.spin, tasks = st_.tasks;
        run(chunk);
        if (core_.unhandledVector()) return 0;
        done += chunk;
        if (st_.spin - spins > chunk / idle_fraction && st_.tasks == tasks) return done;
    }
    return 0;
}

}  // namespace cf
