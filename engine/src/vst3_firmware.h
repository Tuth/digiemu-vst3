// The firmware the plugin boots: found in the user's own standalone digiemu.
//
// The plugin ships no firmware-derived bytes. The standalone digiemu (the
// upstream's portable app) installs each firmware into
// <app>/firmware/<slug>/ and boots it once into snapshots/<name>/gui.snap;
// the plugin reads that snapshot natively (snap_import.h) at boot.
//
// Where it looks, first hit wins:
//   1. DIGIEMU_FIRMWARE (a firmware folder, a .snap or a .native) - tests
//   2. the project's own choice (the processor's saved state)
//   3. the user's last choice (%APPDATA%\digiemu-vst3\settings.ini)
//   4. the one supported firmware under the known standalone folders
//      (settings' digiemu_home, %LOCALAPPDATA%\digiemu)
//   5. digiemu.native beside the plugin (a developer's bundle)
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace digiemu {

struct FirmwareEntry {
    std::string dir;      // <app>/firmware/<slug>
    std::string slug;     // dn1-1.44-d4f200d0
    std::string label;    // Digitone OS 1.44 (firmware.json), else the slug
    bool supported;       // this plugin knows the OS (its panel's addresses)
};

// settings.ini (key = value lines); "" when unset.
std::string settingsGet(const std::string& key);
void settingsSet(const std::string& key, const std::string& value);

// The device a reference runs, from its path: a dt1-* component (a firmware
// folder, or a work folder such as dt1-rave) is the Digitakt mk1, anything
// else the Digitone mk1.
enum class Device { Digitone = 0, Digitakt = 1 };
Device deviceOfRef(const std::string& ref);
const char* deviceName(Device d);

// The Digitone / Digitakt mk1 firmware folders under every known standalone
// folder.
std::vector<FirmwareEntry> discoverFirmware();

// A folder the user picked -> the standalone's home to remember and the
// firmware folder to boot ("" if it holds none). false if it is neither a
// standalone folder nor a firmware folder.
bool interpretPickedFolder(const std::string& picked, std::string* home,
                           std::string* firmware_dir);

// A firmware folder this plugin can run (Digitone OS 1.44, Digitakt OS 1.53).
bool firmwareSupported(const std::string& firmware_dir);

// The firmware reference to boot, by the order above ("" = none found).
// project_choice is the processor's saved path (may be "").
std::string resolveFirmware(const std::string& project_choice);

// A reference (firmware folder, .snap or .native) -> the DGNATIVE2 bytes.
bool loadFirmwareImage(const std::string& ref,
                       std::shared_ptr<const std::vector<uint8_t>>* image,
                       std::string* err);

// A short display name of a reference ("Digitone OS 1.44").
std::string firmwareLabel(const std::string& ref);

// M12f: the plugin's own snapshot file (.dgsnap) - all it takes to bring a
// machine back on any boot: its base image (DGNATIVE2: the firmware's own
// gui.snap, or the image Load samples rebuilt), the +Drive it ran on with
// that card's writes at boot, and optionally the machine's saved state on
// top (Machine::saveState, a delta against that very image). The origin is
// the firmware folder or .snap it came from (its .syx, its device).
//   "DGSNAP01", u32 version 1, then six blocks of a u64 length + bytes:
//   origin, card path, image, card writes (DGCW1), state, pending PCM.
//   M12i: version 2 adds a seventh block, the card stamp (16 bytes).
// M12i: a +Drive image file as a machine last saw it: its size and its
// last-write time. A machine's RAM holds what it read off its card (the
// project list, the sample pool's index), so it may write the card in
// place only while the card is still the one it read. All zero = the card
// as digiemu-vst3 never wrote it (a plain .snap / gui.snap was made on it).
struct CardStamp {
    uint64_t size = 0, mtime = 0;
    bool known() const { return size || mtime; }
    bool operator==(const CardStamp& o) const { return size == o.size && mtime == o.mtime; }
    bool operator!=(const CardStamp& o) const { return !(*this == o); }
};
// The card file's stamp now. -> false: no such file.
bool cardStampOf(const std::string& card, CardStamp* out);
// The stamp moved past `prev` (a write inside one clock tick keeps the
// time; the stamp must change with every write). -> the stamp now.
CardStamp bumpCardStamp(const std::string& card, const CardStamp& prev);
// "<card>.digiemu": made before digiemu-vst3 first writes a card. A card
// without one is as the plain snapshots knew it.
std::string cardSidecar(const std::string& card);
bool cardWrittenByDigiemu(const std::string& card);
bool markCardWritten(const std::string& card);
// M12i: settings.ini "card_writes=no" (or DIGIEMU_CARD_WRITES=0) keeps
// every card read-only, the writes in the machine's state (the M12h way).
bool cardWritesEnabled();
struct DigiemuSnapshot {
    std::string origin;
    std::string card;                                      // "" = a blank card
    std::shared_ptr<const std::vector<uint8_t>> image;     // DGNATIVE2
    std::vector<uint8_t> card_writes;                      // "" = none
    std::vector<uint8_t> state, pcm;                       // "" = boots fresh
    CardStamp card_stamp;      // M12i: the card the image and the writes go with
};
bool isDigiemuSnapshot(const std::string& ref);            // *.dgsnap
// with_image false reads the origin and the card only (cheap).
bool readDigiemuSnapshot(const std::string& path, DigiemuSnapshot* out, bool with_image,
                         std::string* err);
// Written to path.tmp first, then moved over path.
bool writeDigiemuSnapshot(const std::string& path, const DigiemuSnapshot& s, std::string* err);
// The firmware reference a ref stands for: a .dgsnap's origin, else ref.
std::string snapshotOrigin(const std::string& ref);
// %APPDATA%\digiemu-vst3\snapshots (created; "" if there is no APPDATA;
// DIGIEMU_SNAPSHOTS_FOLDER for the tests).
std::string snapshotsFolder();
// M14b: a firmware folder the standalone digiemu has not booted (no
// snapshots\<name>\gui.snap, but its .syx) is booted by the plugin itself -
// the native first boot (cf_firstboot) - and kept as this .dgsnap in
// snapshotsFolder(). "" = not such a folder (a snapshot, a booted folder).
std::string firstBootSnapshotFor(const std::string& ref);
// M12h: the snapshots Load samples made ("<name> + samples <date>.dgsnap" in
// snapshotsFolder()) - full paths and sizes.
struct SnapshotFileInfo {
    std::string path;
    uint64_t bytes;
};
std::vector<SnapshotFileInfo> autoSnapshots();
// M12h: these files to the Recycle Bin (restorable). -> how many went.
size_t recycleFiles(const std::vector<std::string>& paths);

// The Windows file picker for a snapshot (.snap or .dgsnap). "" if cancelled.
std::string pickSnapshotFile(void* owner_hwnd, const char* title);
// M12i: the same for a +Drive image (*.img), opened in `folder` if given.
std::string pickCardFile(void* owner_hwnd, const char* title, const std::string& folder);
std::string pickOneFile(void* owner_hwnd, const char* title, const wchar_t* filter_name,
                        const wchar_t* filter_spec, const std::string& folder);
// M12i: where new cards go ("Give this instance its own card"): settings.ini
// cards_folder, else %APPDATA%\digiemu-vst3\cards (created).
std::string cardsFolder();
// M12i: a copy of `card` (and its sidecar) as `<folder>\<name> <date time>.img`.
// The copy keeps the card's last-write time, so a machine that goes with the
// card goes with the copy. -> the new path, "" + *err on a failure.
std::string copyCardInto(const std::string& card, const std::string& folder, const std::string& name,
                         std::string* err);
// M12f: the Windows save picker for a .dgsnap. "" if cancelled.
std::string pickSaveSnapshotFile(void* owner_hwnd, const char* title, const std::string& suggested_name);

// M12e: the Windows multi-select picker for WAVs -> UTF-8 paths (empty if
// cancelled).
std::vector<std::string> pickWavFiles(void* owner_hwnd, const char* title);

// The Windows folder picker. "" if cancelled.
std::string pickFolder(void* owner_hwnd, const char* title);

}  // namespace digiemu
