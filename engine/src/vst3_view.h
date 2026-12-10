// The plugin's editor: a Digitone or Digitakt mk1 front panel (Win32 / GDI).
//
// The same controls as the standalone's window (digiemu-src emu/dnpanel.py):
// the 128x64 OLED drawn from the firmware's own panel buffer, the eight data
// encoders A..H and LEVEL/DATA, the menu / page / track / transport / cursor
// keys and the sixteen trigs. Every key and encoder goes to the guest over
// the UART8 panel protocol (emu/panelin.py) through cf::Host::pushPanel; the
// wire positions are devices/digitone.toml [panel.exceptions].
//
//   click            press while held
//   shift + click    latch / unlatch (to hold FUNC or a trig)
//   encoder: wheel or vertical drag = turn, click = push
//   Esc              release every latched key
#pragma once

#include "public.sdk/source/common/pluginview.h"

#include <cstdint>
#include <string>

namespace digiemu {

class DigiemuController;
struct Key;

class DigiemuView : public Steinberg::CPluginView {
public:
    explicit DigiemuView(DigiemuController* controller);
    ~DigiemuView() override;

    Steinberg::tresult PLUGIN_API isPlatformTypeSupported(Steinberg::FIDString type) override;
    Steinberg::tresult PLUGIN_API attached(void* parent, Steinberg::FIDString type) override;
    Steinberg::tresult PLUGIN_API removed() override;
    Steinberg::tresult PLUGIN_API canResize() override { return Steinberg::kResultFalse; }

    // Window plumbing (public so the static window procedure can reach it).
    intptr_t handleMessage(void* hwnd, unsigned msg, uintptr_t wp, intptr_t lp);

private:
    void paint(void* hdc);
    void tick();
    int hitButton(int x, int y) const;
    int keyIndex(const char* label) const;
    int hitEncoder(int x, int y) const;
    void sendButtons(int channel);
    void sendEncoder(int channel, int detents);
    void pressButton(int index, bool latch_toggle);
    void releaseButton(int index);
    void releaseAll();
    void firmwareMenu();
    void applyFirmware(const std::string& ref);

    DigiemuController* controller_ = nullptr;
    void* hwnd_ = nullptr;

    // The guest's panel buffer (emu/panel.py layout) and its version.
    uint8_t fb_[1024] = {};
    uint64_t fb_version_ = 0;
    bool have_frame_ = false;
    bool host_live_ = false;
    int link_state_ = 0;            // EngineLink::State, 0 = no engine
    std::string link_status_;       // why it failed, when it did
    std::string fw_ref_, fw_label_; // the firmware the engine runs
    std::string job_text_;          // M12e: the sample job's line ("" = none)
    bool job_busy_ = false;
    std::string card_note_;         // M12i: the +Drive's line (the menu)
    std::string card_path_;         // M12i: the card file it runs on

    // The panel drawn: the booted firmware's device (digiemu::Device) and its keys.
    int device_ = 0;
    const Key* keys_ = nullptr;
    int nkeys_ = 0;
    // Button state: what the GUI holds per wire channel, and what is latched.
    uint8_t held_[16] = {};
    bool latched_[64] = {};
    int pressed_button_ = -1;   // the key held by the mouse
    // Encoder interaction.
    int drag_encoder_ = -1;
    int drag_last_y_ = 0;
    int drag_accum_ = 0;
    bool drag_moved_ = false;
    float enc_angle_[9] = {};
};

}  // namespace digiemu
