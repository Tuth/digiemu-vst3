// The editor's test host: open the plugin's GUI the way a DAW does, run the
// audio like a DAW does (real-time paced process() calls on their own
// thread), click a panel key through the window, and save screenshots.
//
//   view_host [out_dir] [seconds_before_click] [seconds_after_click] [key_x key_y]
//
// It writes <out_dir>/view_before.bmp, <out_dir>/view_after.bmp and
// <out_dir>/view_audio.wav (the plugin's output across the whole run), and
// prints the RMS before and after the click. Defaults click PLAY (225, 400).
#include "public.sdk/source/vst/hosting/module.h"
#include "public.sdk/source/vst/hosting/plugprovider.h"
#include "public.sdk/source/vst/hosting/hostclasses.h"
#include "public.sdk/source/vst/utility/stringconvert.h"
#include "public.sdk/source/vst/hosting/pluginterfacesupport.h"
#include "public.sdk/source/vst/hosting/eventlist.h"
#include "public.sdk/source/vst/hosting/parameterchanges.h"
#include "pluginterfaces/vst/ivstaudioprocessor.h"
#include "pluginterfaces/gui/iplugview.h"
#include "pluginterfaces/vst/ivsteditcontroller.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <windows.h>

using namespace Steinberg;
using namespace Steinberg::Vst;

static const char* kBundle = "vst3/bundle/digiemu.vst3";
static const VST3::UID kProcessorUID(0xD16E7A00, 0x12345678, 0x9ABCDEF0, 0x11223344);

static void saveBmp(HWND hwnd, const std::string& path) {
    RECT r;
    GetClientRect(hwnd, &r);
    const int w = r.right, h = r.bottom;
    HDC wdc = GetDC(hwnd);
    HDC mdc = CreateCompatibleDC(wdc);
    HBITMAP bmp = CreateCompatibleBitmap(wdc, w, h);
    HGDIOBJ old = SelectObject(mdc, bmp);
    PrintWindow(hwnd, mdc, PW_CLIENTONLY);
    BITMAPINFOHEADER bi = {};
    bi.biSize = sizeof(bi);
    bi.biWidth = w;
    bi.biHeight = h;
    bi.biPlanes = 1;
    bi.biBitCount = 24;
    bi.biCompression = BI_RGB;
    const int stride = ((w * 3 + 3) & ~3);
    std::vector<uint8_t> px((size_t)stride * h);
    GetDIBits(mdc, bmp, 0, h, px.data(), (BITMAPINFO*)&bi, DIB_RGB_COLORS);
    BITMAPFILEHEADER fh = {};
    fh.bfType = 0x4D42;
    fh.bfOffBits = sizeof(fh) + sizeof(bi);
    fh.bfSize = fh.bfOffBits + (DWORD)px.size();
    FILE* f = fopen(path.c_str(), "wb");
    if (f) {
        fwrite(&fh, sizeof(fh), 1, f);
        fwrite(&bi, sizeof(bi), 1, f);
        fwrite(px.data(), 1, px.size(), f);
        fclose(f);
    }
    SelectObject(mdc, old);
    DeleteObject(bmp);
    DeleteDC(mdc);
    ReleaseDC(hwnd, wdc);
}

// M12g: the DAW's component handler - counts the plugin's setDirty(true)
// (a panel edit must mark the project modified).
class DirtyHandler : public IComponentHandler, public IComponentHandler2 {
public:
    std::atomic<int> dirty{0};
    tresult PLUGIN_API beginEdit(ParamID) override { return kResultOk; }
    tresult PLUGIN_API performEdit(ParamID, ParamValue) override { return kResultOk; }
    tresult PLUGIN_API endEdit(ParamID) override { return kResultOk; }
    tresult PLUGIN_API restartComponent(int32) override { return kResultOk; }
    tresult PLUGIN_API setDirty(TBool state) override {
        if (state) dirty++;
        return kResultOk;
    }
    tresult PLUGIN_API requestOpenEditor(FIDString) override { return kResultOk; }
    tresult PLUGIN_API startGroupEdit() override { return kResultOk; }
    tresult PLUGIN_API finishGroupEdit() override { return kResultOk; }
    tresult PLUGIN_API queryInterface(const TUID iid, void** obj) override {
        QUERY_INTERFACE(iid, obj, FUnknown::iid, IComponentHandler)
        QUERY_INTERFACE(iid, obj, IComponentHandler::iid, IComponentHandler)
        QUERY_INTERFACE(iid, obj, IComponentHandler2::iid, IComponentHandler2)
        *obj = nullptr;
        return kNoInterface;
    }
    uint32 PLUGIN_API addRef() override { return 1; }
    uint32 PLUGIN_API release() override { return 1; }
};

static void pump(double seconds) {
    const auto end = std::chrono::steady_clock::now() +
                     std::chrono::milliseconds((int)(seconds * 1000));
    while (std::chrono::steady_clock::now() < end) {
        MSG m;
        while (PeekMessageW(&m, nullptr, 0, 0, PM_REMOVE)) {
            TranslateMessage(&m);
            DispatchMessageW(&m);
        }
        Sleep(5);
    }
}

int main(int argc, char** argv) {
    const std::string out = argc > 1 ? argv[1] : ".";
    const double before = argc > 2 ? atof(argv[2]) : 6.0;
    const double after = argc > 3 ? atof(argv[3]) : 4.0;
    const int kx = argc > 5 ? atoi(argv[4]) : 225;
    const int ky = argc > 5 ? atoi(argv[5]) : 400;

    // A DAW gives the plugin an IHostApplication (message allocation needs it).
    static HostApplication host_app;
    PluginContextFactory::instance().setPluginContext(&host_app);

    std::string error;
    // VIEW_BUNDLE: another build of the plugin (an A/B of two versions)
    const char* bundle = getenv("VIEW_BUNDLE") ? getenv("VIEW_BUNDLE") : kBundle;
    auto module = VST3::Hosting::Module::create(bundle, error);
    if (!module) { printf("[view] module: %s\n", error.c_str()); return 1; }
    VST3::Hosting::ClassInfo info;
    bool found = false;
    for (const auto& ci : module->getFactory().classInfos())
        if (ci.ID() == kProcessorUID) { info = ci; found = true; }
    if (!found) { printf("[view] no processor class\n"); return 1; }
    PlugProvider::setErrorStream(&std::cerr);
    PlugProvider provider(module->getFactory(), info, false);
    if (!provider.initialize()) { printf("[view] provider init failed\n"); return 1; }
    IPtr<IComponent> component = provider.getComponent();
    IPtr<IEditController> controller = provider.getController();
    if (!component || !controller) { printf("[view] no component/controller\n"); return 1; }
    FUnknownPtr<IAudioProcessor> processor(component);
    static DirtyHandler dirty_handler;
    controller->setComponentHandler(&dirty_handler);

    // A DAW's shape: VIEW_RATE (default 48000) and VIEW_BLOCK (default 512).
    const double rate = getenv("VIEW_RATE") ? atof(getenv("VIEW_RATE")) : 48000.0;
    const int blk = getenv("VIEW_BLOCK") ? atoi(getenv("VIEW_BLOCK")) : 512;
    ProcessSetup setup{kRealtime, kSample32, blk, rate};
    processor->setupProcessing(setup);
    component->setActive(true);
    processor->setProcessing(true);

    // the editor in a top-level window
    IPtr<IPlugView> view = owned(controller->createView(ViewType::kEditor));
    if (!view) { printf("[view] createView returned null\n"); return 1; }
    ViewRect vr;
    view->getSize(&vr);
    printf("[view] the editor: %d x %d\n", vr.getWidth(), vr.getHeight());
    RECT wr{0, 0, vr.getWidth(), vr.getHeight()};
    AdjustWindowRect(&wr, WS_OVERLAPPEDWINDOW, FALSE);
    HWND top = CreateWindowExW(0, L"STATIC", L"digiemu view_host", WS_OVERLAPPEDWINDOW | WS_VISIBLE,
                               40, 40, wr.right - wr.left, wr.bottom - wr.top,
                               nullptr, nullptr, GetModuleHandleW(nullptr), nullptr);
    if (view->attached(top, kPlatformTypeHWND) != kResultOk) {
        printf("[view] attached failed\n");
        return 1;
    }
    HWND child = GetWindow(top, GW_CHILD);
    printf("[view] the child window %p\n", (void*)child);

    // the audio thread: real-time paced 512-frame blocks
    std::atomic<bool> run{true};
    std::vector<float> wav;
    // Reserved up front: a growing vector doubles, which hid the plugin's own
    // memory curve behind the buffer's steps.
    wav.reserve((size_t)((before + after + 5.0) * rate) * 2);
    std::atomic<size_t> click_frame{0};
    std::thread audio([&] {
        std::vector<float> inL(blk, 0.f), inR(blk, 0.f), outL(blk), outR(blk);
        float* inCh[2] = {inL.data(), inR.data()};
        float* outCh[2] = {outL.data(), outR.data()};
        AudioBusBuffers inBus, outBus;
        inBus.numChannels = 2; inBus.channelBuffers32 = inCh;
        outBus.numChannels = 2; outBus.channelBuffers32 = outCh;
        EventList events;
        ParameterChanges params;
        ProcessData d;
        d.processMode = kRealtime;
        d.symbolicSampleSize = kSample32;
        d.numSamples = blk;
        d.numInputs = 1; d.numOutputs = 1;
        d.inputs = &inBus; d.outputs = &outBus;
        d.inputEvents = &events;
        d.inputParameterChanges = &params;
        const auto t0 = std::chrono::steady_clock::now();
        uint64_t blocks = 0;
        while (run.load()) {
            processor->process(d);
            for (int i = 0; i < blk; i++) { wav.push_back(outL[i]); wav.push_back(outR[i]); }
            blocks++;
            const auto due = t0 + std::chrono::microseconds((long long)(blocks * blk * 1e6 / rate));
            std::this_thread::sleep_until(due);
        }
    });

    pump(before);
    // VIEW_SWAP_FW=<ref>: swap the firmware live (the editor's menu message,
    // sent on this UI thread while the audio thread keeps calling process()).
    if (const char* swap = getenv("VIEW_SWAP_FW")) {
        saveBmp(child, out + "/view_preswap.bmp");
        FUnknownPtr<IConnectionPoint> cp(component);
        IPtr<IMessage> msg = owned(new HostMessage);
        msg->setMessageID("digiemu.firmware");
        msg->getAttributes()->setBinary("ref", swap, (uint32)strlen(swap));
        const auto t0 = std::chrono::steady_clock::now();
        const tresult r = cp ? cp->notify(msg) : kResultFalse;
        printf("[view] firmware swap -> %s: %s in %lld ms\n", swap, r == kResultOk ? "ok" : "FAILED",
               (long long)std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now() - t0).count());
        pump(before);
    }
    printf("[view] project marked modified before the click: %d\n", dirty_handler.dirty.load());
    saveBmp(child, out + "/view_before.bmp");
    click_frame = wav.size() / 2;
    PostMessageW(child, WM_LBUTTONDOWN, MK_LBUTTON, MAKELPARAM(kx, ky));
    pump(0.15);
    PostMessageW(child, WM_LBUTTONUP, 0, MAKELPARAM(kx, ky));
    pump(1.0);
    printf("[view] project marked modified after the key click: %d\n", dirty_handler.dirty.load());
    // then turn encoder A (centre 720,112) up three detents with the wheel:
    // on the SYN1 page A is ALGO, so the screen must change if input lands.
    {
        POINT pt{720, 112};
        ClientToScreen(child, &pt);
        SetFocus(child);
        PostMessageW(child, WM_MOUSEWHEEL, MAKEWPARAM(0, 12 * WHEEL_DELTA),
                     MAKELPARAM(pt.x, pt.y));
    }
    pump(after);
    printf("[view] project marked modified after the encoder: %d\n", dirty_handler.dirty.load());
    saveBmp(child, out + "/view_after.bmp");

    run = false;
    audio.join();
    view->removed();
    view = nullptr;
    processor->setProcessing(false);
    component->setActive(false);
    DestroyWindow(top);

    // RMS before / after the click
    const size_t split = click_frame.load();
    double a = 0, b = 0;
    size_t na = 0, nb = 0;
    for (size_t f = 0; f < wav.size() / 2; f++) {
        const double v = wav[f * 2];
        if (f < split) { a += v * v; na++; } else { b += v * v; nb++; }
    }
    printf("[view] the audio: %zu frames, the RMS before the click %.6f, after %.6f\n",
           wav.size() / 2, na ? std::sqrt(a / na) : 0.0, nb ? std::sqrt(b / nb) : 0.0);
    FILE* f = fopen((out + "/view_audio.wav").c_str(), "wb");
    if (f) {
        const uint32_t frames = (uint32_t)(wav.size() / 2), data = frames * 4, riff = 36 + data;
        const uint32_t wrate = (uint32_t)rate, brate = wrate * 4, fmt_len = 16;
        const uint16_t fmt = 1, ch = 2, align = 4, bits = 16;
        fwrite("RIFF", 1, 4, f); fwrite(&riff, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f);
        fwrite(&fmt_len, 4, 1, f); fwrite(&fmt, 2, 1, f); fwrite(&ch, 2, 1, f);
        fwrite(&wrate, 4, 1, f); fwrite(&brate, 4, 1, f); fwrite(&align, 2, 1, f);
        fwrite(&bits, 2, 1, f); fwrite("data", 1, 4, f); fwrite(&data, 4, 1, f);
        for (float v : wav) {
            const float c = v > 1.f ? 1.f : (v < -1.f ? -1.f : v);
            const int16_t s = (int16_t)(c * 32767.f);
            fwrite(&s, 2, 1, f);
        }
        fclose(f);
    }
    printf("[view] done\n");
    return 0;
}
