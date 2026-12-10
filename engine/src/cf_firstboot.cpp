// M12e: the native first boot (see cf_firstboot.h).
#include "cf_firstboot.h"

#include "cf_coldboot.h"
#include "cf_intro.h"
#include "cf_semscan.h"

namespace cf {

bool FirstBoot::run(const Options& o, std::vector<uint8_t>* image,
                    std::vector<uint8_t>* card_writes, const ChunkFn& chunk, std::string* why) {
    std::string w;
    auto fail = [&](const std::string& m) { if (why) *why = m; return false; };
    if (!Capstone::load(o.capstone, &w)) return fail(w);
    ColdBoot cb;
    ColdBoot::Options co;
    co.dll = o.dll;
    co.syx = o.syx;
    co.card = o.card;
    co.card_writes = o.card_writes;
    if (!cb.create(co, &w)) return fail(w);
    const uint64_t parked = cb.runToPark();
    if (!parked) return fail("the cold boot never parked");
    IntroBoot ib;
    IntroBoot::Options io;
    io.dll = o.dll;
    io.card = o.card;
    if (!ib.create(cb, io, &w)) return fail(w);
    if (chunk && !chunk('P', ib, parked, true, std::string())) return fail("cancelled");

    // boot_to_ui: 20M chunks until the UI is up.
    bool up = false;
    for (uint64_t total = 0; total < o.intro_budget && !up;) {
        uint64_t ex = 0;
        std::string stop;
        const bool ok = ib.spin(20000000, &ex, &stop);
        total += 20000000;
        if (chunk && !chunk('T', ib, total, ok, stop)) return fail("cancelled");
        if (!ok) return fail("the intro stopped: " + stop);
        up = ib.stats().mainloop > 100 && ib.lit() > 1200;
    }
    if (!up) return fail("the UI never came up");
    if (!o.settle) return true;

    // settle_ui: 50M chunks until 120 untorn main-UI frames in a row.
    IntroBoot sb;
    if (!sb.createSettle(ib, io, &w)) return fail(w);
    bool settled = false;
    for (uint64_t total = 0; total < o.settle_budget && !settled;) {
        uint64_t ex = 0;
        std::string stop;
        const bool ok = sb.spin(50000000, &ex, &stop);
        total += 50000000;
        if (chunk && !chunk('S', sb, total, ok, stop)) return fail("cancelled");
        if (!ok) return fail("the settle stopped: " + stop);
        settled = sb.stats().run >= 120;
    }
    if (!settled) return fail("the UI never settled");
    // accept_settled's dsp_running_u32 (emu/bootstrap.py _intro_policy): on
    // a Digitone the second CPU must have come up (2; 1 is DSP BOOT FAILURE).
    const int64_t dsp = sb.dspStatus();
    if (dsp >= 0 && dsp != 2)
        return fail("the DSP did not come up (dsp_status = " + std::to_string(dsp) +
                    "; 1 is DSP BOOT FAILURE)");
    if (image && !sb.saveImage(*image, &w)) return fail("the image: " + w);
    if (card_writes) {
        if (sb.esdhc()) sb.esdhc()->card().saveWrites(*card_writes);
        else card_writes->clear();
    }
    return true;
}

}  // namespace cf
