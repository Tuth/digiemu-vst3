// The plugin's editor: a Digitone or Digitakt mk1 front panel (Win32 / GDI). See
// vst3_view.h for what it shows and how it talks to the guest.
#include "vst3_view.h"

#include "vst3_digiemu.h"
#include "vst3_firmware.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <windowsx.h>

namespace digiemu {

using namespace Steinberg;

// One front-panel key: its rectangle, its wire (channel, bit) and caption colour.
struct Key {
    const char* label;
    int x, y, w, h;
    int ch, bit;          // devices/<device>.toml [panel.exceptions]
    unsigned long text;   // COLORREF
};

namespace {

constexpr int kW = 1000;
constexpr int kH = 650;
constexpr int kOledX = 150, kOledY = 56, kOledScale = 4;
// The header's FIRMWARE button (click = the firmware menu; so is a right click).
const RECT kFirmwareBtn = {440, 12, 690, 40};
constexpr UINT kMenuFolder = 1, kMenuSnapshot = 2, kMenuSamples = 3, kMenuSaveSnapshot = 4,
               kMenuCleanup = 5, kMenuOwnCard = 6, kMenuChooseCard = 7, kMenuCardsFolder = 8,
               kMenuFirst = 100;

// Colours (the standalone's dark faceplate).
const COLORREF kBg = RGB(15, 17, 21);
const COLORREF kKey = RGB(28, 32, 39);
const COLORREF kEdge = RGB(60, 68, 79);
const COLORREF kText = RGB(208, 212, 218);
const COLORREF kDim = RGB(120, 128, 138);
const COLORREF kHeld = RGB(176, 24, 24);
const COLORREF kAmber = RGB(240, 170, 40);
const COLORREF kGreen = RGB(90, 200, 110);
const COLORREF kRed = RGB(230, 70, 60);
const COLORREF kPixel = RGB(240, 240, 240);

// The Digitone mk1 keys. Wire positions are the upstream's measured table.
const Key kKeys[] = {
    // the row under the screen
    {"FUNC", 20, 330, 80, 36, 0, 2, kAmber},
    {"SONG", 110, 330, 68, 36, 1, 0, kText},
    {"GLOBAL", 184, 330, 68, 36, 1, 1, kText},
    {"VOICE", 258, 330, 68, 36, 2, 1, kText},
    {"TEMPO", 332, 330, 68, 36, 3, 3, kText},
    {"TRIG", 406, 330, 68, 36, 2, 2, kText},
    {"SYN1", 480, 330, 68, 36, 2, 3, kText},
    {"SYN2", 554, 330, 68, 36, 2, 4, kText},
    {"FLTR", 628, 330, 68, 36, 2, 5, kText},
    {"AMP", 702, 330, 68, 36, 2, 6, kText},
    {"LFO", 776, 330, 68, 36, 2, 7, kText},
    {"PAGE", 850, 330, 68, 36, 3, 7, kText},
    // tracks and MIDI
    {"T1", 20, 380, 80, 36, 4, 6, kText},
    {"T2", 20, 424, 80, 36, 4, 7, kText},
    {"T3", 20, 468, 80, 36, 6, 6, kText},
    {"T4", 20, 512, 80, 36, 6, 7, kText},
    {"MIDI", 20, 564, 80, 36, 0, 1, kText},
    // transport
    {"STOP", 120, 380, 66, 40, 4, 1, kText},
    {"PLAY", 192, 380, 66, 40, 3, 2, kGreen},
    {"RECORD", 264, 380, 66, 40, 2, 0, kRed},
    {"BANK", 346, 380, 66, 40, 5, 0, kText},
    {"PTN", 418, 380, 66, 40, 3, 0, kText},
    {"KEYBOARD", 120, 428, 120, 30, 0, 0, kText},
    // confirm and cursor
    {"YES", 520, 380, 66, 36, 3, 4, kText},
    {"NO", 520, 424, 66, 36, 4, 2, kText},
    {"UP", 700, 380, 66, 36, 3, 5, kText},
    {"LEFT", 630, 424, 66, 36, 4, 3, kText},
    {"DOWN", 700, 424, 66, 36, 4, 4, kText},
    {"RIGHT", 770, 424, 66, 36, 3, 6, kText},
    // the encoders' push switches (labelled with the knob's name)
    {"A", 692, 150, 56, 20, 0, 4, kText},
    {"B", 762, 150, 56, 20, 0, 5, kText},
    {"C", 832, 150, 56, 20, 0, 6, kText},
    {"D", 902, 150, 56, 20, 0, 7, kText},
    {"E", 692, 266, 56, 20, 1, 4, kText},
    {"F", 762, 266, 56, 20, 1, 5, kText},
    {"G", 832, 266, 56, 20, 1, 6, kText},
    {"H", 902, 266, 56, 20, 1, 7, kText},
    {"LEVEL/DATA", 30, 240, 90, 20, 0, 3, kText},
    // the sixteen trigs
    {"1", 120, 476, 96, 76, 3, 1, kText},
    {"2", 224, 476, 96, 76, 4, 0, kText},
    {"3", 328, 476, 96, 76, 5, 3, kText},
    {"4", 432, 476, 96, 76, 5, 4, kText},
    {"5", 536, 476, 96, 76, 5, 5, kText},
    {"6", 640, 476, 96, 76, 5, 6, kText},
    {"7", 744, 476, 96, 76, 5, 7, kText},
    {"8", 848, 476, 96, 76, 4, 5, kText},
    {"9", 120, 560, 96, 76, 5, 1, kText},
    {"10", 224, 560, 96, 76, 5, 2, kText},
    {"11", 328, 560, 96, 76, 6, 0, kText},
    {"12", 432, 560, 96, 76, 6, 1, kText},
    {"13", 536, 560, 96, 76, 6, 2, kText},
    {"14", 640, 560, 96, 76, 6, 3, kText},
    {"15", 744, 560, 96, 76, 6, 4, kText},
    {"16", 848, 560, 96, 76, 6, 5, kText},
};
constexpr int kDnKeyCount = (int)(sizeof(kKeys) / sizeof(kKeys[0]));
static_assert(kDnKeyCount <= 64, "latched_[] holds 64 keys");

// The Digitakt mk1 (OS 1.53). Wire positions: digiemu-src
// devices/digitakt.toml - [panel.labels] names a code, [panel.exceptions]
// gives its (channel, bit); every name there was measured by pressing it.
// The same chassis as the Digitone, so the same places on the faceplate.
const Key kDtKeys[] = {
    // the row under the screen
    {"FUNC", 20, 330, 80, 36, 2, 1, kAmber},
    {"SONG", 110, 330, 68, 36, 4, 2, kText},
    {"GLOBAL", 184, 330, 68, 36, 3, 0, kText},
    {"SAMPLE", 258, 330, 68, 36, 3, 1, kText},
    {"TEMPO", 332, 330, 68, 36, 3, 2, kText},
    {"TRIG", 406, 330, 68, 36, 2, 2, kText},
    {"SRC", 480, 330, 68, 36, 2, 3, kText},
    {"FLTR", 554, 330, 68, 36, 2, 5, kText},
    {"AMP", 628, 330, 68, 36, 2, 6, kText},
    {"LFO", 702, 330, 68, 36, 2, 7, kText},
    {"PAGE", 850, 330, 68, 36, 3, 7, kText},
    // track, bank, pattern
    {"TRK", 20, 380, 80, 36, 2, 0, kText},
    {"BANK", 20, 424, 80, 36, 4, 0, kText},
    {"PTN", 20, 468, 80, 36, 4, 1, kText},
    // transport
    {"STOP", 120, 380, 66, 40, 4, 5, kText},
    {"PLAY", 192, 380, 66, 40, 4, 4, kGreen},
    {"RECORD", 264, 380, 66, 40, 4, 3, kRed},
    // confirm and cursor
    {"YES", 520, 380, 66, 36, 4, 6, kText},
    {"NO", 520, 424, 66, 36, 3, 3, kText},
    {"UP", 700, 380, 66, 36, 4, 7, kText},
    {"LEFT", 630, 424, 66, 36, 3, 4, kText},
    {"DOWN", 700, 424, 66, 36, 3, 5, kText},
    {"RIGHT", 770, 424, 66, 36, 3, 6, kText},
    // the encoders' push switches (A..H; LEVEL/DATA's push has no wire here)
    {"A", 692, 150, 56, 20, 5, 4, kText},
    {"B", 762, 150, 56, 20, 5, 3, kText},
    {"C", 832, 150, 56, 20, 5, 6, kText},
    {"D", 902, 150, 56, 20, 5, 5, kText},
    {"E", 692, 266, 56, 20, 5, 2, kText},
    {"F", 762, 266, 56, 20, 5, 1, kText},
    {"G", 832, 266, 56, 20, 5, 0, kText},
    {"H", 902, 266, 56, 20, 5, 7, kText},
    // the sixteen trigs: codes 24..39 = channel 0 bits 0..7, channel 1 bits 0..7
    {"1", 120, 476, 96, 76, 0, 0, kText},
    {"2", 224, 476, 96, 76, 0, 1, kText},
    {"3", 328, 476, 96, 76, 0, 2, kText},
    {"4", 432, 476, 96, 76, 0, 3, kText},
    {"5", 536, 476, 96, 76, 0, 4, kText},
    {"6", 640, 476, 96, 76, 0, 5, kText},
    {"7", 744, 476, 96, 76, 0, 6, kText},
    {"8", 848, 476, 96, 76, 0, 7, kText},
    {"9", 120, 560, 96, 76, 1, 0, kText},
    {"10", 224, 560, 96, 76, 1, 1, kText},
    {"11", 328, 560, 96, 76, 1, 2, kText},
    {"12", 432, 560, 96, 76, 1, 3, kText},
    {"13", 536, 560, 96, 76, 1, 4, kText},
    {"14", 640, 560, 96, 76, 1, 5, kText},
    {"15", 744, 560, 96, 76, 1, 6, kText},
    {"16", 848, 560, 96, 76, 1, 7, kText},
};
constexpr int kDtKeyCount = (int)(sizeof(kDtKeys) / sizeof(kDtKeys[0]));
static_assert(kDtKeyCount <= 64, "latched_[] holds 64 keys");

const Key* keysOf(int device, int* count) {
    if (device == (int)Device::Digitakt) {
        *count = kDtKeyCount;
        return kDtKeys;
    }
    *count = kDnKeyCount;
    return kKeys;
}

struct Encoder {
    int cx, cy, r;
    int ch;               // rotation wire channel: A..H = 0..7, LEVEL = 8
    const char* push;     // the label of its push switch in the key table
};
// The rotation channels are the firmware's own encoder table (Digitone OS
// 1.44 @0x401a835c, Digitakt OS 1.53 @0x4018e2ec: code 1 'A' .. 8 'H',
// 9 'LEVEL/DATA'; channel = code - 1) - the same on both.
const Encoder kEncoders[] = {
    {720, 112, 28, 0, "A"}, {790, 112, 28, 1, "B"}, {860, 112, 28, 2, "C"},
    {930, 112, 28, 3, "D"}, {720, 228, 28, 4, "E"}, {790, 228, 28, 5, "F"},
    {860, 228, 28, 6, "G"}, {930, 228, 28, 7, "H"}, {75, 200, 30, 8, "LEVEL/DATA"},
};
constexpr int kEncoderCount = (int)(sizeof(kEncoders) / sizeof(kEncoders[0]));
// Wire counts per detent (devices/digitone.toml encoder_counts = 4).
constexpr int kCountsPerDetent = 4;
constexpr int kDragPixelsPerDetent = 6;
constexpr UINT_PTR kTimerFrame = 1;
constexpr UINT_PTR kTimerPushRelease = 2;

const wchar_t* kClassName = L"DigiemuPanelView";

HINSTANCE moduleInstance() {
    HMODULE h = nullptr;
    GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                           GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                       (LPCWSTR)&moduleInstance, &h);
    return (HINSTANCE)h;
}

LRESULT CALLBACK wndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    if (msg == WM_NCCREATE) {
        auto* cs = reinterpret_cast<CREATESTRUCTW*>(lp);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, (LONG_PTR)cs->lpCreateParams);
    }
    auto* view = reinterpret_cast<DigiemuView*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    if (view) return (LRESULT)view->handleMessage(hwnd, msg, wp, lp);
    return DefWindowProcW(hwnd, msg, wp, lp);
}

void ensureClass() {
    static bool done = false;
    if (done) return;
    WNDCLASSEXW wc = {};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = wndProc;
    wc.hInstance = moduleInstance();
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = kClassName;
    RegisterClassExW(&wc);   // a second registration fails harmlessly
    done = true;
}

void drawText(HDC dc, const char* s, RECT r, COLORREF c, UINT fmt) {
    SetTextColor(dc, c);
    DrawTextA(dc, s, -1, &r, fmt | DT_NOPREFIX);
}

}  // namespace

DigiemuView::DigiemuView(DigiemuController* controller)
    : CPluginView(nullptr), controller_(controller) {
    keys_ = keysOf(device_, &nkeys_);
    ViewRect r(0, 0, kW, kH);
    setRect(r);
}

DigiemuView::~DigiemuView() {
    if (hwnd_) DestroyWindow((HWND)hwnd_);
}

tresult PLUGIN_API DigiemuView::isPlatformTypeSupported(FIDString type) {
    return (type && strcmp(type, kPlatformTypeHWND) == 0) ? kResultTrue : kResultFalse;
}

tresult PLUGIN_API DigiemuView::attached(void* parent, FIDString type) {
    if (isPlatformTypeSupported(type) != kResultTrue || !parent) return kResultFalse;
    ensureClass();
    HWND h = CreateWindowExW(0, kClassName, L"digiemu", WS_CHILD | WS_VISIBLE,
                             0, 0, kW, kH, (HWND)parent, nullptr,
                             moduleInstance(), this);
    if (!h) return kResultFalse;
    hwnd_ = h;
    SetTimer(h, kTimerFrame, 33, nullptr);
    return CPluginView::attached(parent, type);
}

tresult PLUGIN_API DigiemuView::removed() {
    if (hwnd_) {
        releaseAll();
        KillTimer((HWND)hwnd_, kTimerFrame);
        DestroyWindow((HWND)hwnd_);
        hwnd_ = nullptr;
    }
    return CPluginView::removed();
}

// --- the guest link --------------------------------------------------------

namespace {
struct FrameCtx {
    uint8_t* fb;
    uint64_t version;
    bool got;
    int state;
    std::string status;
    std::string fw_ref, fw_label;
    int device;
    std::string job;          // M12e: the sample job's line
    bool job_busy;
    std::string card_note;    // M12i: the +Drive's line
    std::string card_path;    // M12i: the card file
};
void readFrame(EngineLink& link, void* p) {
    auto* c = static_cast<FrameCtx*>(p);
    c->state = link.linkState();
    c->device = link.device;
    c->fw_ref = link.firmware_ref;
    c->fw_label = link.firmware_label;
    c->card_note = link.card_note;
    c->card_path = link.card_path;
    if (c->state == EngineLink::kFailed) c->status = link.linkStatus();
    if (link.job) {
        c->job = link.job->text();
        c->job_busy = link.job->busy.load();
    }
    c->got = link.panelFrame(c->fb, &c->version);
}
void pushEvent(EngineLink& link, void* p) {
    link.pushPanel(*static_cast<cf::PanelEvent*>(p));
}
}  // namespace

void DigiemuView::tick() {
    uint8_t buf[1024];
    FrameCtx c{buf, 0, false, 0, std::string(), std::string(), std::string(), device_,
               std::string(), false};
    host_live_ = withHost(controller_->processorId(), readFrame, &c);
    card_note_ = c.card_note;
    card_path_ = c.card_path;
    if (host_live_ && c.device != device_) {     // another device's panel
        releaseAll();
        device_ = c.device;
        keys_ = keysOf(device_, &nkeys_);
        InvalidateRect((HWND)hwnd_, nullptr, FALSE);
    }
    if (c.job != job_text_ || c.job_busy != job_busy_) {
        job_text_ = c.job;
        job_busy_ = c.job_busy;
        RECT r{560, 8, 1000, 44};
        InvalidateRect((HWND)hwnd_, &r, FALSE);
    }
    if (c.state != link_state_ || c.status != link_status_ || c.fw_ref != fw_ref_ ||
        c.fw_label != fw_label_) {
        if (c.fw_ref != fw_ref_) {                      // a new firmware boots
            have_frame_ = false;
            fb_version_ = 0;                            // take its first frame
            memset(fb_, 0, sizeof(fb_));
        }
        link_state_ = c.state;
        link_status_ = c.status;
        fw_ref_ = c.fw_ref;
        fw_label_ = c.fw_label;
        InvalidateRect((HWND)hwnd_, nullptr, FALSE);
    }
    if (c.got && c.version != fb_version_) {
        memcpy(fb_, buf, sizeof(fb_));
        fb_version_ = c.version;
        if (!have_frame_) {                 // BOOTING... -> LIVE: repaint the status too
            RECT s{700, 8, 980, 44};        // (it stuck on BOOTING while the screen ran)
            InvalidateRect((HWND)hwnd_, &s, FALSE);
        }
        have_frame_ = true;
        RECT r{kOledX - 4, kOledY - 4, kOledX + 128 * kOledScale + 4,
               kOledY + 64 * kOledScale + 4};
        InvalidateRect((HWND)hwnd_, &r, FALSE);
    }
    static bool last_live = false;
    if (host_live_ != last_live) {
        last_live = host_live_;
        InvalidateRect((HWND)hwnd_, nullptr, FALSE);
    }
}

void DigiemuView::sendButtons(int channel) {
    uint8_t mask = 0;
    for (int i = 0; i < nkeys_; i++) {
        if (keys_[i].ch != channel) continue;
        if (latched_[i] || pressed_button_ == i) mask |= (uint8_t)(1u << keys_[i].bit);
    }
    held_[channel] = mask;
    cf::PanelEvent e;
    e.kind = 0;
    e.channel = (uint8_t)channel;
    e.mask = mask;
    withHost(controller_->processorId(), pushEvent, &e);
    controller_->markDirty();   // M12g: the DAW cannot see a panel edit
}

void DigiemuView::sendEncoder(int channel, int detents) {
    int counts = detents * kCountsPerDetent;
    if (counts > 120) counts = 120;
    if (counts < -120) counts = -120;
    cf::PanelEvent e;
    e.kind = 1;
    e.channel = (uint8_t)channel;
    e.delta = (int8_t)counts;
    withHost(controller_->processorId(), pushEvent, &e);
    controller_->markDirty();   // M12g: the DAW cannot see a panel edit
    enc_angle_[channel] += 0.26f * (float)detents;
}

void DigiemuView::pressButton(int index, bool latch_toggle) {
    if (index < 0) return;
    if (latch_toggle) {
        latched_[index] = !latched_[index];
    } else {
        pressed_button_ = index;
    }
    sendButtons(keys_[index].ch);
    InvalidateRect((HWND)hwnd_, nullptr, FALSE);
}

void DigiemuView::releaseButton(int index) {
    if (index < 0) return;
    if (pressed_button_ == index) pressed_button_ = -1;
    sendButtons(keys_[index].ch);
    InvalidateRect((HWND)hwnd_, nullptr, FALSE);
}

void DigiemuView::releaseAll() {
    bool any[16] = {};
    for (int i = 0; i < nkeys_; i++) {
        if (latched_[i] || pressed_button_ == i) any[keys_[i].ch] = true;
        latched_[i] = false;
    }
    pressed_button_ = -1;
    for (int ch = 0; ch < 16; ch++)
        if (any[ch] || held_[ch]) sendButtons(ch);
    if (hwnd_) InvalidateRect((HWND)hwnd_, nullptr, FALSE);
}

int DigiemuView::keyIndex(const char* label) const {
    for (int i = 0; i < nkeys_; i++)
        if (strcmp(keys_[i].label, label) == 0) return i;
    return -1;                      // this device has no such key
}

int DigiemuView::hitButton(int x, int y) const {
    for (int i = 0; i < nkeys_; i++) {
        const Key& k = keys_[i];
        if (x >= k.x && x < k.x + k.w && y >= k.y && y < k.y + k.h) return i;
    }
    return -1;
}

int DigiemuView::hitEncoder(int x, int y) const {
    for (int i = 0; i < kEncoderCount; i++) {
        const Encoder& e = kEncoders[i];
        const int dx = x - e.cx, dy = y - e.cy;
        if (dx * dx + dy * dy <= e.r * e.r) return i;
    }
    return -1;
}

// --- painting --------------------------------------------------------------

void DigiemuView::paint(void* hdc_in) {
    HDC out = (HDC)hdc_in;
    HDC dc = CreateCompatibleDC(out);
    HBITMAP bmp = CreateCompatibleBitmap(out, kW, kH);
    HGDIOBJ old_bmp = SelectObject(dc, bmp);
    HFONT font = CreateFontW(-13, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET,
                             0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    HFONT big = CreateFontW(-26, 0, 0, 0, FW_BOLD, 0, 0, 0, DEFAULT_CHARSET,
                            0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
    HGDIOBJ old_font = SelectObject(dc, font);
    SetBkMode(dc, TRANSPARENT);

    HBRUSH bg = CreateSolidBrush(kBg);
    RECT all{0, 0, kW, kH};
    FillRect(dc, &all, bg);

    // header
    SelectObject(dc, big);
    drawText(dc, "digiemu", RECT{20, 8, 200, 44}, kText, DT_LEFT | DT_VCENTER | DT_SINGLELINE);
    SelectObject(dc, font);
    drawText(dc, "unofficial \xB7 not affiliated with Elektron",
             RECT{150, 8, 430, 44}, kDim, DT_LEFT | DT_VCENTER | DT_SINGLELINE);
    {
        // the FIRMWARE button
        HBRUSH face = CreateSolidBrush(kKey);
        HPEN pen = CreatePen(PS_SOLID, 1, kEdge);
        HGDIOBJ op = SelectObject(dc, pen), ob = SelectObject(dc, face);
        RoundRect(dc, kFirmwareBtn.left, kFirmwareBtn.top, kFirmwareBtn.right,
                  kFirmwareBtn.bottom, 8, 8);
        SelectObject(dc, op);
        SelectObject(dc, ob);
        DeleteObject(pen);
        DeleteObject(face);
        wchar_t label[160];
        const std::string name = fw_label_.empty() ? std::string("choose...") : fw_label_;
        MultiByteToWideChar(CP_ACP, 0, ("FIRMWARE: " + name).c_str(), -1, label, 150);
        wcscat(label, L"  \x25BE");
        RECT r = kFirmwareBtn;
        r.left += 10;
        r.right -= 8;
        SetTextColor(dc, fw_label_.empty() ? kAmber : kText);
        DrawTextW(dc, label, -1, &r, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS | DT_NOPREFIX);
    }
    const bool failed = host_live_ && link_state_ == EngineLink::kFailed;
    const char* status = !host_live_ ? "NOT RUNNING"
                         : failed && fw_ref_.empty() ? "NO FIRMWARE"
                         : failed ? "ENGINE FAILED"
                         : !have_frame_ ? "BOOTING..." : "LIVE";
    if (!job_text_.empty())         // M12e: the sample job's progress instead
        drawText(dc, job_text_.c_str(), RECT{700, 8, 980, 44}, kAmber,
                 DT_RIGHT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS);
    else
        drawText(dc, status, RECT{700, 8, 980, 44}, host_live_ && !failed ? kGreen : kAmber,
                 DT_RIGHT | DT_VCENTER | DT_SINGLELINE);

    // the OLED: page layout, inverted page order (emu/panel.py)
    {
        HBRUSH frame = CreateSolidBrush(kEdge);
        RECT fr{kOledX - 4, kOledY - 4, kOledX + 128 * kOledScale + 4,
                kOledY + 64 * kOledScale + 4};
        FillRect(dc, &fr, frame);
        DeleteObject(frame);
        static uint32_t px[64 * 128];
        for (int page = 0; page < 8; page++) {
            for (int col = 0; col < 128; col++) {
                const uint8_t b = fb_[page + 8 * col];
                for (int n = 0; n < 8; n++) {
                    const int row = 8 * (7 - page) + n;
                    px[row * 128 + col] = (b >> n) & 1 ? 0x00F0F0F0u : 0x00000000u;
                }
            }
        }
        BITMAPINFO bi = {};
        bi.bmiHeader.biSize = sizeof(bi.bmiHeader);
        bi.bmiHeader.biWidth = 128;
        bi.bmiHeader.biHeight = -64;   // top-down
        bi.bmiHeader.biPlanes = 1;
        bi.bmiHeader.biBitCount = 32;
        bi.bmiHeader.biCompression = BI_RGB;
        StretchDIBits(dc, kOledX, kOledY, 128 * kOledScale, 64 * kOledScale, 0, 0,
                      128, 64, px, &bi, DIB_RGB_COLORS, SRCCOPY);
        if (!have_frame_) {
            const std::string why = failed ? (link_status_.empty() ? std::string("the engine failed")
                                                                   : link_status_)
                                           : std::string(host_live_ ? "booting the firmware..."
                                                                    : "the engine is not running");
            drawText(dc, why.c_str(),
                     RECT{kOledX, kOledY, kOledX + 512, kOledY + 256}, kDim,
                     DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        }
    }

    // encoders
    HPEN edge_pen = CreatePen(PS_SOLID, 2, kEdge);
    HPEN mark_pen = CreatePen(PS_SOLID, 3, kText);
    HBRUSH knob = CreateSolidBrush(RGB(23, 27, 33));
    for (int i = 0; i < kEncoderCount; i++) {
        const Encoder& e = kEncoders[i];
        SelectObject(dc, edge_pen);
        SelectObject(dc, knob);
        Ellipse(dc, e.cx - e.r, e.cy - e.r, e.cx + e.r, e.cy + e.r);
        const float a = enc_angle_[e.ch];
        SelectObject(dc, mark_pen);
        MoveToEx(dc, e.cx + (int)(4 * sinf(a)), e.cy - (int)(4 * cosf(a)), nullptr);
        LineTo(dc, e.cx + (int)((e.r - 6) * sinf(a)), e.cy - (int)((e.r - 6) * cosf(a)));
    }
    DeleteObject(edge_pen);
    DeleteObject(mark_pen);
    DeleteObject(knob);

    // keys
    HBRUSH key_b = CreateSolidBrush(kKey);
    HBRUSH held_b = CreateSolidBrush(kHeld);
    HBRUSH edge_b = CreateSolidBrush(kEdge);
    for (int i = 0; i < nkeys_; i++) {
        const Key& k = keys_[i];
        const bool on = latched_[i] || pressed_button_ == i;
        RECT r{k.x, k.y, k.x + k.w, k.y + k.h};
        FillRect(dc, &r, edge_b);
        RECT in{r.left + 1, r.top + 1, r.right - 1, r.bottom - 1};
        FillRect(dc, &in, on ? held_b : key_b);
        drawText(dc, k.label, r, on ? RGB(255, 255, 255) : k.text,
                 DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    }
    DeleteObject(key_b);
    DeleteObject(held_b);
    DeleteObject(edge_b);

    drawText(dc, "click = press   shift+click = latch   Esc = release all   "
                 "encoders: wheel / drag = turn, click = push",
             RECT{120, 636, 980, 650}, kDim, DT_LEFT | DT_VCENTER | DT_SINGLELINE);

    BitBlt(out, 0, 0, kW, kH, dc, 0, 0, SRCCOPY);
    SelectObject(dc, old_font);
    SelectObject(dc, old_bmp);
    DeleteObject(font);
    DeleteObject(big);
    DeleteObject(bg);
    DeleteObject(bmp);
    DeleteDC(dc);
}

// --- the firmware menu -----------------------------------------------------

namespace {
std::string lowerPath(std::string s) {
    for (char& c : s) c = (char)tolower((unsigned char)c);
    while (!s.empty() && (s.back() == '\\' || s.back() == '/')) s.pop_back();
    return s;
}
}  // namespace

void DigiemuView::applyFirmware(const std::string& ref) {
    settingsSet("firmware", ref);          // the next instance's default too
    have_frame_ = false;
    memset(fb_, 0, sizeof(fb_));
    InvalidateRect((HWND)hwnd_, nullptr, FALSE);
    if (!controller_->chooseFirmware(ref)) {
        MessageBoxA((HWND)hwnd_,
                    "The firmware is saved; the host could not reach the engine now.\n"
                    "It boots the next time the plugin is loaded.",
                    "digiemu", MB_OK | MB_ICONINFORMATION);
    }
}

void DigiemuView::firmwareMenu() {
    HWND hwnd = (HWND)hwnd_;
    const std::vector<FirmwareEntry> found = discoverFirmware();
    HMENU menu = CreatePopupMenu();
    for (size_t i = 0; i < found.size(); i++) {
        const FirmwareEntry& e = found[i];
        std::string text = e.label + "   (" + e.slug + ")";
        if (!e.supported) text += "  - not supported yet";
        UINT flags = MF_STRING;
        if (!e.supported) flags |= MF_GRAYED;
        if (lowerPath(e.dir) == lowerPath(fw_ref_)) flags |= MF_CHECKED;
        AppendMenuA(menu, flags, kMenuFirst + (UINT)i, text.c_str());
    }
    if (found.empty())
        AppendMenuA(menu, MF_STRING | MF_GRAYED, 0, "No Digitone / Digitakt firmware found yet");
    AppendMenuA(menu, MF_SEPARATOR, 0, nullptr);
    AppendMenuA(menu, MF_STRING, kMenuFolder, "Choose the standalone digiemu folder...");
    AppendMenuA(menu, MF_STRING, kMenuSnapshot, "Open a snapshot file (.dgsnap / .snap)...");
    // M12f: the running machine into a .dgsnap (its image, +Drive writes, state)
    AppendMenuA(menu,
                MF_STRING | (host_live_ && link_state_ == EngineLink::kRunning && !job_busy_ ? 0 : MF_GRAYED),
                kMenuSaveSnapshot, "Save a snapshot file (.dgsnap)...");
    // M12i: the +Drive - written in place, or not and why; one card per
    // instance (a copy in the cards folder), another card, the folder
    const std::string cards = cardsFolder();
    uint64_t card_bytes = 0;
    {
        WIN32_FILE_ATTRIBUTE_DATA fa;
        if (!card_path_.empty() && GetFileAttributesExA(card_path_.c_str(), GetFileExInfoStandard, &fa))
            card_bytes = ((uint64_t)fa.nFileSizeHigh << 32) | fa.nFileSizeLow;
    }
    const bool running = host_live_ && link_state_ == EngineLink::kRunning && !job_busy_;
    AppendMenuA(menu, MF_SEPARATOR, 0, nullptr);
    if (host_live_ && !card_note_.empty())
        AppendMenuA(menu, MF_STRING | MF_GRAYED, 0, card_note_.c_str());
    {
        char text[200];
        snprintf(text, sizeof text, "Give this instance its own +Drive (a copy, %.0f MB)...", card_bytes / 1048576.0);
        AppendMenuA(menu, MF_STRING | (running && card_bytes ? 0 : MF_GRAYED), kMenuOwnCard, text);
    }
    AppendMenuA(menu, MF_STRING | (running ? 0 : MF_GRAYED), kMenuChooseCard, "Run on another +Drive image (.img)...");
    AppendMenuA(menu, MF_STRING, kMenuCardsFolder,
                ("+Drive images folder: " + (cards.empty() ? std::string("(none)") : cards) + "  (change...)").c_str());
    // M12e: the Digitakt's samples, natively (a rebuild + LOAD TO PROJ)
    {
        const bool can = host_live_ && link_state_ == EngineLink::kRunning && device_ == 1 &&
                         !job_busy_;
        AppendMenuA(menu, MF_SEPARATOR, 0, nullptr);
        AppendMenuA(menu, MF_STRING | (can ? 0 : MF_GRAYED), kMenuSamples,
                    job_busy_ ? "Load samples (WAV)...  - loading now"
                    : device_ == 1 ? "Load samples (WAV)..."
                                   : "Load samples (WAV)...  - Digitakt only");
    }
    // M12h: the snapshots earlier Load samples left (not the one running here)
    std::vector<SnapshotFileInfo> old_snaps;
    uint64_t old_bytes = 0;
    for (const SnapshotFileInfo& s : autoSnapshots()) {
        if (lowerPath(s.path) == lowerPath(fw_ref_)) continue;
        old_snaps.push_back(s);
        old_bytes += s.bytes;
    }
    {
        char text[160];
        snprintf(text, sizeof text, "Clean up old Load samples snapshots...  (%zu, %.0f MB)", old_snaps.size(),
                 old_bytes / 1048576.0);
        AppendMenuA(menu, MF_STRING | (old_snaps.empty() || job_busy_ ? MF_GRAYED : 0), kMenuCleanup, text);
    }
    POINT pt{kFirmwareBtn.left, kFirmwareBtn.bottom};
    ClientToScreen(hwnd, &pt);
    const UINT cmd = (UINT)TrackPopupMenu(menu, TPM_RETURNCMD | TPM_NONOTIFY | TPM_LEFTALIGN,
                                          pt.x, pt.y, 0, hwnd, nullptr);
    DestroyMenu(menu);
    if (cmd >= kMenuFirst && cmd - kMenuFirst < found.size()) {
        applyFirmware(found[cmd - kMenuFirst].dir);
        return;
    }
    if (cmd == kMenuSamples) {
        const std::vector<std::string> wavs =
            pickWavFiles(hwnd, "Load samples onto the Digitakt's +Drive (WAV)");
        if (wavs.empty()) return;
        char text[900];
        snprintf(text, sizeof text,
                 "Load %zu sample%s into the Digitakt?\n\n"
                 "First the machine saves its project (patterns, songs, sounds, pool)\n"
                 "into its slot on the +Drive - you will see its menus move. Then the\n"
                 "samples go onto its +Drive, into a folder of their own in /incoming,\n"
                 "and the machine is rebuilt from its firmware (it reads the +Drive\n"
                 "only when it boots) - 1-3 minutes, the plugin keeps playing meanwhile.\n"
                 "The rebuilt machine loads that project back, then only the new\n"
                 "samples into its pool (LOAD TO PROJ). If the pool has no room, the\n"
                 "status line says so; nothing is deleted from it.\n\n"
                 "Do not touch its panel until the status line says done.",
                 wavs.size(), wavs.size() == 1 ? "" : "s");
        if (MessageBoxA(hwnd, text, "digiemu - Load samples", MB_OKCANCEL | MB_ICONWARNING) != IDOK)
            return;
        if (!controller_->loadSamples(wavs))
            MessageBoxA(hwnd, "The host could not reach the engine now.", "digiemu",
                        MB_OK | MB_ICONINFORMATION);
        return;
    }
    if (cmd == kMenuCleanup) {
        char text[900];
        snprintf(text, sizeof text,
                 "Move %zu snapshot file%s (%.0f MB) to the Recycle Bin?\n\n"
                 "Each Load samples leaves one in\n%s\n"
                 "The one this plugin runs now is kept. A DAW project saved while it ran on\n"
                 "one of these needs that file: restore it from the Recycle Bin then.",
                 old_snaps.size(), old_snaps.size() == 1 ? "" : "s", old_bytes / 1048576.0,
                 snapshotsFolder().c_str());
        if (MessageBoxA(hwnd, text, "digiemu - Clean up snapshots", MB_OKCANCEL | MB_ICONQUESTION) != IDOK)
            return;
        std::vector<std::string> paths;
        for (const SnapshotFileInfo& s : old_snaps) paths.push_back(s.path);
        const size_t gone = recycleFiles(paths);
        snprintf(text, sizeof text, "%zu of %zu moved to the Recycle Bin.", gone, paths.size());
        MessageBoxA(hwnd, text, "digiemu - Clean up snapshots", MB_OK | MB_ICONINFORMATION);
        return;
    }
    if (cmd == kMenuOwnCard) {
        char text[1024];
        snprintf(text, sizeof text,
                 "A copy of this +Drive (%.0f MB) goes into the +Drive images folder:\n%s\n\n"
                 "This instance then runs on the copy and saves into it, as the machine\n"
                 "keeps its own +Drive; the DAW project remembers it. The image it runs\n"
                 "on now stays as it is, for the other instances.",
                 card_bytes / 1048576.0, cards.c_str());
        if (MessageBoxA(hwnd, text, "digiemu - Its own +Drive", MB_OKCANCEL | MB_ICONQUESTION) != IDOK) return;
        if (!controller_->chooseCard(std::string()))
            MessageBoxA(hwnd, "The host could not reach the engine now.", "digiemu", MB_OK | MB_ICONINFORMATION);
        return;
    }
    if (cmd == kMenuChooseCard) {
        const std::string img = pickCardFile(hwnd, "Run on this +Drive image (.img)", cards);
        if (img.empty()) return;
        if (!controller_->chooseCard(img))
            MessageBoxA(hwnd, "The host could not reach the engine now.", "digiemu", MB_OK | MB_ICONINFORMATION);
        return;
    }
    if (cmd == kMenuCardsFolder) {
        const std::string f = pickFolder(hwnd, "The folder for new +Drive images");
        if (!f.empty()) settingsSet("cards_folder", f);
        return;
    }
    if (cmd == kMenuSaveSnapshot) {
        std::string name = fw_ref_;
        const size_t sl = name.find_last_of("/\\");
        if (sl != std::string::npos) name = name.substr(sl + 1);
        const size_t dot = name.rfind('.');
        if (dot != std::string::npos && dot > 0) name = name.substr(0, dot);
        const std::string path =
            pickSaveSnapshotFile(hwnd, "Save the machine as a digiemu snapshot (.dgsnap)", name + ".dgsnap");
        if (path.empty()) return;
        if (!controller_->saveSnapshot(path))
            MessageBoxA(hwnd, "The host could not reach the engine now.", "digiemu",
                        MB_OK | MB_ICONINFORMATION);
        return;
    }
    if (cmd == kMenuSnapshot) {
        // a custom snapshot, e.g. a Digitakt with a sample kit loaded
        // (tools/dt_sampleset.py); its device is read from its path
        const std::string snap =
            pickSnapshotFile(hwnd, "Open a digiemu snapshot (.snap)");
        if (!snap.empty()) applyFirmware(snap);
        return;
    }
    if (cmd != kMenuFolder) return;
    const std::string picked =
        pickFolder(hwnd, "Choose the standalone digiemu folder (the one with digiemu.exe)");
    if (picked.empty()) return;
    std::string home, fwdir;
    if (!interpretPickedFolder(picked, &home, &fwdir)) {
        MessageBoxA(hwnd,
                    "This is not a digiemu folder: it has no 'firmware' folder inside.\n\n"
                    "Choose the folder of the standalone digiemu (where digiemu.exe is),\n"
                    "or one of its firmware\\<name> folders.",
                    "digiemu", MB_OK | MB_ICONWARNING);
        return;
    }
    if (!home.empty()) settingsSet("digiemu_home", home);
    if (fwdir.empty() || !firmwareSupported(fwdir)) {
        MessageBoxA(hwnd,
                    "No supported firmware there yet.\n\n"
                    "Install the Digitone OS 1.44 or the Digitakt OS 1.53 .syx in the\n"
                    "standalone digiemu; then choose it from this menu (if the standalone\n"
                    "has not booted it yet, the plugin does its first boot itself).",
                    "digiemu", MB_OK | MB_ICONINFORMATION);
        return;
    }
    applyFirmware(fwdir);
}

// --- input -----------------------------------------------------------------

intptr_t DigiemuView::handleMessage(void* hwnd_v, unsigned msg, uintptr_t wp, intptr_t lp) {
    HWND hwnd = (HWND)hwnd_v;
    switch (msg) {
        case WM_PAINT: {
            PAINTSTRUCT ps;
            HDC dc = BeginPaint(hwnd, &ps);
            paint(dc);
            EndPaint(hwnd, &ps);
            return 0;
        }
        case WM_ERASEBKGND:
            return 1;
        case WM_TIMER:
            if (wp == kTimerFrame) {
                tick();
            } else if (wp == kTimerPushRelease) {
                KillTimer(hwnd, kTimerPushRelease);
                if (pressed_button_ >= 0) releaseButton(pressed_button_);
            }
            return 0;
        case WM_GETDLGCODE:
            return DLGC_WANTALLKEYS;
        case WM_KEYDOWN:
            if (wp == VK_ESCAPE) releaseAll();
            return 0;
        case WM_LBUTTONDOWN: {
            SetFocus(hwnd);
            SetCapture(hwnd);
            const int x = GET_X_LPARAM(lp), y = GET_Y_LPARAM(lp);
            const int enc = hitEncoder(x, y);
            if (enc >= 0) {
                drag_encoder_ = enc;
                drag_last_y_ = y;
                drag_accum_ = 0;
                drag_moved_ = false;
                return 0;
            }
            POINT pt{x, y};
            if (PtInRect(&kFirmwareBtn, pt)) {
                ReleaseCapture();
                firmwareMenu();
                return 0;
            }
            const int key = hitButton(x, y);
            if (key >= 0) pressButton(key, (wp & MK_SHIFT) != 0);
            return 0;
        }
        case WM_RBUTTONUP:
            firmwareMenu();
            return 0;
        case WM_MOUSEMOVE:
            if (drag_encoder_ >= 0) {
                const int y = GET_Y_LPARAM(lp);
                drag_accum_ += drag_last_y_ - y;
                drag_last_y_ = y;
                int detents = 0;
                while (drag_accum_ >= kDragPixelsPerDetent) { detents++; drag_accum_ -= kDragPixelsPerDetent; }
                while (drag_accum_ <= -kDragPixelsPerDetent) { detents--; drag_accum_ += kDragPixelsPerDetent; }
                if (detents) {
                    drag_moved_ = true;
                    sendEncoder(kEncoders[drag_encoder_].ch, detents);
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;
        case WM_LBUTTONUP:
            ReleaseCapture();
            if (drag_encoder_ >= 0) {
                if (!drag_moved_) {
                    // a click on the knob = its push switch, held ~100 ms
                    pressButton(keyIndex(kEncoders[drag_encoder_].push), false);
                    SetTimer(hwnd, kTimerPushRelease, 100, nullptr);
                }
                drag_encoder_ = -1;
                return 0;
            }
            if (pressed_button_ >= 0) releaseButton(pressed_button_);
            return 0;
        case WM_MOUSEWHEEL: {
            POINT pt{GET_X_LPARAM(lp), GET_Y_LPARAM(lp)};
            ScreenToClient(hwnd, &pt);
            const int enc = hitEncoder(pt.x, pt.y);
            if (enc >= 0) {
                const int notches = GET_WHEEL_DELTA_WPARAM(wp) / WHEEL_DELTA;
                if (notches) {
                    sendEncoder(kEncoders[enc].ch, notches);
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;
        }
        case WM_CAPTURECHANGED:
            if (drag_encoder_ >= 0) drag_encoder_ = -1;
            return 0;
        default:
            break;
    }
    return DefWindowProcW(hwnd, msg, (WPARAM)wp, (LPARAM)lp);
}

}  // namespace digiemu
