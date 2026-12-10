#include "vst3_firmware.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>

#include "snap_import.h"

#ifdef _WIN32
#include <windows.h>
#include <shobjidl.h>
#include <shellapi.h>
#endif

namespace digiemu {

namespace {

bool exists(const std::string& p) {
#ifdef _WIN32
    return !p.empty() && GetFileAttributesA(p.c_str()) != INVALID_FILE_ATTRIBUTES;
#else
    return false;
#endif
}

bool isDir(const std::string& p) {
#ifdef _WIN32
    const DWORD a = p.empty() ? INVALID_FILE_ATTRIBUTES : GetFileAttributesA(p.c_str());
    return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY);
#else
    return false;
#endif
}

std::string lower(std::string s) {
    for (char& c : s) c = (char)tolower((unsigned char)c);
    return s;
}

bool endsWith(const std::string& s, const char* tail) {
    const size_t n = strlen(tail);
    return s.size() >= n && lower(s.substr(s.size() - n)) == tail;
}

std::string trimSlash(std::string p) {
    while (p.size() > 3 && (p.back() == '\\' || p.back() == '/')) p.pop_back();
    return p;
}

std::string parentOf(const std::string& p) {
    const std::string t = trimSlash(p);
    const size_t k = t.find_last_of("\\/");
    return k == std::string::npos ? std::string() : t.substr(0, k);
}

std::string baseName(const std::string& p) {
    const std::string t = trimSlash(p);
    const size_t k = t.find_last_of("\\/");
    return k == std::string::npos ? t : t.substr(k + 1);
}

std::string envDir(const char* name) {
    const char* v = getenv(name);
    return v && *v ? std::string(v) : std::string();
}

std::string settingsPath() {
    const std::string base = envDir("APPDATA");
    return base.empty() ? std::string() : base + "\\digiemu-vst3\\settings.ini";
}

std::map<std::string, std::string> readSettings() {
    std::map<std::string, std::string> kv;
    const std::string path = settingsPath();
    FILE* f = path.empty() ? nullptr : fopen(path.c_str(), "r");
    if (!f) return kv;
    char line[2048];
    while (fgets(line, sizeof(line), f)) {
        std::string l(line);
        while (!l.empty() && (l.back() == '\n' || l.back() == '\r')) l.pop_back();
        const size_t eq = l.find('=');
        if (l.empty() || l[0] == '#' || eq == std::string::npos) continue;
        kv[l.substr(0, eq)] = l.substr(eq + 1);
    }
    fclose(f);
    return kv;
}

// <fwdir>/snapshots/<name>/gui.snap, the first one found.
std::string guiSnapOf(const std::string& fwdir) {
#ifdef _WIN32
    WIN32_FIND_DATAA fd;
    const std::string snaps = fwdir + "\\snapshots";
    HANDLE h = FindFirstFileA((snaps + "\\*").c_str(), &fd);
    if (h == INVALID_HANDLE_VALUE) return std::string();
    std::string found;
    do {
        if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) || fd.cFileName[0] == '.') continue;
        const std::string cand = snaps + "\\" + fd.cFileName + "\\gui.snap";
        if (exists(cand)) { found = cand; break; }
    } while (FindNextFileA(h, &fd));
    FindClose(h);
    return found;
#else
    (void)fwdir;
    return std::string();
#endif
}

// M14b: the firmware's .syx in the folder (what the native first boot needs)
bool hasSyx(const std::string& dir) {
#ifdef _WIN32
    WIN32_FIND_DATAA fd;
    HANDLE h = FindFirstFileA((dir + "\\*.syx").c_str(), &fd);
    if (h == INVALID_HANDLE_VALUE) return false;
    FindClose(h);
    return true;
#else
    (void)dir;
    return false;
#endif
}

// firmware.json's release.label, without a JSON library: the first "label"
// after "release" (the file is the upstream's own, json.dump(indent=1)).
std::string jsonLabel(const std::string& fwdir) {
    FILE* f = fopen((fwdir + "\\firmware.json").c_str(), "rb");
    if (!f) return std::string();
    std::string s;
    char buf[4096];
    size_t k;
    while ((k = fread(buf, 1, sizeof(buf), f)) > 0 && s.size() < (1 << 20)) s.append(buf, k);
    fclose(f);
    size_t at = s.find("\"release\"");
    if (at == std::string::npos) return std::string();
    at = s.find("\"label\"", at);
    if (at == std::string::npos) return std::string();
    at = s.find('"', s.find(':', at));
    if (at == std::string::npos) return std::string();
    const size_t end = s.find('"', at + 1);
    if (end == std::string::npos || end - at > 80) return std::string();
    return s.substr(at + 1, end - at - 1);
}

// The OSes this plugin knows: the panel's frame pointer (vst3_digiemu.cpp)
// is measured per OS - the Digitone OS 1.44 and the Digitakt OS 1.53.
bool slugSupported(const std::string& slug) {
    const std::string s = lower(slug);
    return s.rfind("dn1-1.44-", 0) == 0 || s.rfind("dt1-1.53-", 0) == 0;
}

bool isDeviceSlug(const std::string& name) {
    const std::string s = lower(name);
    return s.rfind("dn1-", 0) == 0 || s.rfind("dt1-", 0) == 0;
}

bool isFirmwareDir(const std::string& d) {
    return isDir(d) && exists(d + "\\firmware.json");
}

std::vector<std::string> standaloneHomes() {
    std::vector<std::string> homes;
    const std::string chosen = settingsGet("digiemu_home");
    if (!chosen.empty()) homes.push_back(chosen);
    const std::string local = envDir("LOCALAPPDATA");
    if (!local.empty()) homes.push_back(local + "\\digiemu");
    return homes;
}

}  // namespace

std::string settingsGet(const std::string& key) {
    auto kv = readSettings();
    auto it = kv.find(key);
    return it == kv.end() ? std::string() : it->second;
}

void settingsSet(const std::string& key, const std::string& value) {
    const std::string path = settingsPath();
    if (path.empty()) return;
#ifdef _WIN32
    CreateDirectoryA(parentOf(path).c_str(), nullptr);
#endif
    auto kv = readSettings();
    kv[key] = value;
    const std::string tmp = path + ".tmp";
    FILE* f = fopen(tmp.c_str(), "w");
    if (!f) return;
    fprintf(f, "# digiemu VST3 settings (written by the plugin)\n");
    for (const auto& e : kv) fprintf(f, "%s=%s\n", e.first.c_str(), e.second.c_str());
    fclose(f);
#ifdef _WIN32
    MoveFileExA(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING);
#endif
}

namespace {
// The Digitone / Digitakt mk1 firmware folders directly under <root>
// (= <app>\firmware).
void scanRoot(const std::string& root, std::vector<FirmwareEntry>& out) {
#ifdef _WIN32
    WIN32_FIND_DATAA fd;
    HANDLE h = FindFirstFileA((root + "\\*").c_str(), &fd);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) continue;
        if (!isDeviceSlug(fd.cFileName)) continue;
        const std::string dir = root + "\\" + fd.cFileName;
        bool dup = false;
        for (const auto& e : out) dup = dup || lower(e.dir) == lower(dir);
        // M14b: a folder the standalone has not booted yet (no gui.snap) is
        // booted by the plugin itself, from its .syx
        if (dup || (guiSnapOf(dir).empty() && !hasSyx(dir))) continue;
        FirmwareEntry e;
        e.dir = dir;
        e.slug = fd.cFileName;
        e.label = jsonLabel(dir);
        if (e.label.empty()) e.label = e.slug;
        e.supported = slugSupported(e.slug);
        out.push_back(e);
    } while (FindNextFileA(h, &fd));
    FindClose(h);
#else
    (void)root;
    (void)out;
#endif
}
}  // namespace

std::vector<FirmwareEntry> discoverFirmware() {
    std::vector<FirmwareEntry> out;
    for (const std::string& home : standaloneHomes()) scanRoot(home + "\\firmware", out);
    return out;
}

bool interpretPickedFolder(const std::string& picked_in, std::string* home,
                           std::string* firmware_dir) {
    const std::string picked = trimSlash(picked_in);
    home->clear();
    firmware_dir->clear();
    if (isFirmwareDir(picked)) {                       // <app>\firmware\<slug>
        const std::string parent = parentOf(picked);
        if (lower(baseName(parent)) == "firmware") *home = parentOf(parent);
        *firmware_dir = picked;
        return true;
    }
    std::string root;
    if (isDir(picked + "\\firmware")) {                // <app>
        *home = picked;
        root = picked + "\\firmware";
    } else if (lower(baseName(picked)) == "firmware" && isDir(picked)) {
        *home = parentOf(picked);                      // <app>\firmware
        root = picked;
    } else {
        return false;
    }
    // the first supported firmware in it, if any
    std::vector<FirmwareEntry> found;
    scanRoot(root, found);
    for (const auto& e : found)
        if (e.supported) {
            *firmware_dir = e.dir;
            break;
        }
    return true;
}

bool firmwareSupported(const std::string& firmware_dir) {
    const std::string d = trimSlash(firmware_dir);
    return isFirmwareDir(d) && slugSupported(baseName(d)) && (!guiSnapOf(d).empty() || hasSyx(d));
}

std::string resolveFirmware(const std::string& project_choice) {
    // M12f: a project on a digiemu snapshot (one Load samples made, or one
    // the user saved) boots that snapshot, even under DIGIEMU_FIRMWARE - its
    // state was saved against that snapshot's image.
    if (isDigiemuSnapshot(project_choice) && exists(project_choice)) return project_choice;
    const std::string env = envDir("DIGIEMU_FIRMWARE");
    if (exists(env)) return env;
    if (exists(project_choice)) return project_choice;
    const std::string last = settingsGet("firmware");
    if (exists(last)) return last;
    for (const auto& e : discoverFirmware())
        if (e.supported) return e.dir;
    return std::string();
}

bool loadFirmwareImage(const std::string& ref,
                       std::shared_ptr<const std::vector<uint8_t>>* image,
                       std::string* err) {
    if (isDigiemuSnapshot(ref)) {
        DigiemuSnapshot s;
        if (!readDigiemuSnapshot(ref, &s, true, err)) return false;
        *image = s.image;
        return true;
    }
    auto bytes = std::make_shared<std::vector<uint8_t>>();
    std::string snap;
    if (isDir(ref)) {
        snap = guiSnapOf(ref);
        if (snap.empty()) {
            *err = "no snapshot in " + ref + " - boot it once in the standalone digiemu";
            return false;
        }
    } else if (endsWith(ref, ".snap")) {
        snap = ref;
    }
    if (!snap.empty()) {
        std::string why;
        if (!cf::importSnapshotFile(snap, *bytes, &why)) {
            *err = "cannot read the snapshot: " + why;
            return false;
        }
    } else {
        FILE* f = fopen(ref.c_str(), "rb");
        if (!f) {
            *err = "cannot open " + ref;
            return false;
        }
        char buf[65536];
        size_t k;
        while ((k = fread(buf, 1, sizeof(buf), f)) > 0) bytes->insert(bytes->end(), buf, buf + k);
        fclose(f);
    }
    *image = bytes;
    return true;
}

Device deviceOfRef(const std::string& ref_in) {
    // a path component named dt1-* (a firmware folder, or a work folder
    // such as dt1-rave holding a custom snapshot) is the Digitakt; a
    // .dgsnap is its origin's device
    const std::string ref = snapshotOrigin(ref_in);
    std::string s = lower(ref);
    for (char& c : s)
        if (c == '/') c = '\\';
    if (s.rfind("dt1-", 0) == 0 || s.find("\\dt1-") != std::string::npos) return Device::Digitakt;
    return Device::Digitone;
}

const char* deviceName(Device d) {
    return d == Device::Digitakt ? "Digitakt" : "Digitone";
}

std::string firmwareLabel(const std::string& ref) {
    if (ref.empty()) return std::string();
    if (isDigiemuSnapshot(ref)) return std::string(deviceName(deviceOfRef(ref))) + ": " + baseName(ref);
    std::string dir = ref;
    if (!isDir(dir)) {                    // ...\<slug>\snapshots\<name>\x.snap
        dir = parentOf(parentOf(parentOf(ref)));
        if (!isFirmwareDir(dir))          // a custom snapshot somewhere else
            return std::string(deviceName(deviceOfRef(ref))) + ": " + baseName(ref);
    }
    const std::string label = jsonLabel(dir);
    return label.empty() ? baseName(dir) : label;
}

// --- M12f: the digiemu snapshot (.dgsnap) ------------------------------------
static constexpr char kDgSnapMagic[8] = {'D', 'G', 'S', 'N', 'A', 'P', '0', '1'};

bool isDigiemuSnapshot(const std::string& ref) { return endsWith(ref, ".dgsnap"); }

bool readDigiemuSnapshot(const std::string& path, DigiemuSnapshot* out, bool with_image,
                         std::string* err) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) {
        *err = "cannot open " + path;
        return false;
    }
    const auto fail = [&](const std::string& m) {
        fclose(f);
        *err = baseName(path) + ": " + m;
        return false;
    };
    char magic[8];
    uint32_t ver = 0;
    if (fread(magic, 1, 8, f) != 8 || memcmp(magic, kDgSnapMagic, 8) != 0)
        return fail("not a digiemu snapshot");
    if (fread(&ver, 4, 1, f) != 1 || (ver != 1 && ver != 2)) return fail("an unknown snapshot version");
    const auto block = [f](std::vector<uint8_t>& v) {
        uint64_t n = 0;
        if (fread(&n, 8, 1, f) != 1 || n >= (1ull << 32)) return false;
        v.resize((size_t)n);
        return n == 0 || fread(v.data(), 1, (size_t)n, f) == (size_t)n;
    };
    std::vector<uint8_t> origin, card;
    if (!block(origin) || !block(card)) return fail("it is cut short");
    out->origin.assign(origin.begin(), origin.end());
    out->card.assign(card.begin(), card.end());
    if (with_image) {
        auto image = std::make_shared<std::vector<uint8_t>>();
        if (!block(*image) || image->empty() || !block(out->card_writes) || !block(out->state) ||
            !block(out->pcm))
            return fail("it is cut short");
        out->image = image;
        out->card_stamp = CardStamp();
        if (ver >= 2) {
            std::vector<uint8_t> st;
            if (!block(st) || st.size() != 16) return fail("it is cut short");
            memcpy(&out->card_stamp.size, st.data(), 8);
            memcpy(&out->card_stamp.mtime, st.data() + 8, 8);
        }
    }
    fclose(f);
    return true;
}

bool writeDigiemuSnapshot(const std::string& path, const DigiemuSnapshot& s, std::string* err) {
    if (!s.image || s.image->empty()) {
        *err = "no image to save";
        return false;
    }
    const std::string tmp = path + ".tmp";
    FILE* f = fopen(tmp.c_str(), "wb");
    if (!f) {
        *err = "cannot write " + tmp;
        return false;
    }
    bool ok = fwrite(kDgSnapMagic, 1, 8, f) == 8;
    const uint32_t ver = 2;
    ok = ok && fwrite(&ver, 4, 1, f) == 1;
    const auto block = [&](const void* p, size_t n) {
        const uint64_t len = n;
        ok = ok && fwrite(&len, 8, 1, f) == 1 && (n == 0 || fwrite(p, 1, n, f) == n);
    };
    block(s.origin.data(), s.origin.size());
    block(s.card.data(), s.card.size());
    block(s.image->data(), s.image->size());
    block(s.card_writes.data(), s.card_writes.size());
    block(s.state.data(), s.state.size());
    block(s.pcm.data(), s.pcm.size());
    {
        uint8_t st[16];
        memcpy(st, &s.card_stamp.size, 8);
        memcpy(st + 8, &s.card_stamp.mtime, 8);
        block(st, 16);
    }
    ok = (fclose(f) == 0) && ok;
#ifdef _WIN32
    if (ok) ok = MoveFileExA(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING) != 0;
#endif
    if (!ok) {
        remove(tmp.c_str());
        *err = "cannot write " + path + " (is the disk full?)";
    }
    return ok;
}

// --- M12i: the +Drive written in place ----------------------------------------
bool cardStampOf(const std::string& card, CardStamp* out) {
    *out = CardStamp();
#ifdef _WIN32
    // by a handle: the file's own times, not a directory entry's copy
    HANDLE h = CreateFileA(card.c_str(), FILE_READ_ATTRIBUTES,
                           FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
                           OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) return false;
    BY_HANDLE_FILE_INFORMATION fi;
    const bool ok = GetFileInformationByHandle(h, &fi) != 0;
    CloseHandle(h);
    if (!ok) return false;
    out->size = ((uint64_t)fi.nFileSizeHigh << 32) | fi.nFileSizeLow;
    out->mtime = ((uint64_t)fi.ftLastWriteTime.dwHighDateTime << 32) | fi.ftLastWriteTime.dwLowDateTime;
    return true;
#else
    return false;
#endif
}

CardStamp bumpCardStamp(const std::string& card, const CardStamp& prev) {
    CardStamp now;
    if (!cardStampOf(card, &now)) return now;
#ifdef _WIN32
    if (prev.known() && now.mtime <= prev.mtime) {
        HANDLE h = CreateFileA(card.c_str(), FILE_WRITE_ATTRIBUTES,
                               FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
                               OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (h != INVALID_HANDLE_VALUE) {
            const uint64_t t = prev.mtime + 1;
            FILETIME ft;
            ft.dwLowDateTime = (DWORD)t;
            ft.dwHighDateTime = (DWORD)(t >> 32);
            SetFileTime(h, nullptr, nullptr, &ft);
            CloseHandle(h);
        }
        cardStampOf(card, &now);
    }
#endif
    return now;
}

std::string cardSidecar(const std::string& card) { return card + ".digiemu"; }

bool cardWrittenByDigiemu(const std::string& card) { return exists(cardSidecar(card)); }

bool markCardWritten(const std::string& card) {
    if (cardWrittenByDigiemu(card)) return true;
    FILE* f = fopen(cardSidecar(card).c_str(), "w");
    if (!f) return false;
#ifdef _WIN32
    SYSTEMTIME t;
    GetLocalTime(&t);
    fprintf(f, "This +Drive image is written in place by digiemu-vst3 (first: %04u-%02u-%02u %02u:%02u).\n"
               "The plain snapshots (.snap) were made on the card as it was before; a machine\n"
               "booted from one runs this card without writing it.\n",
            t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute);
#endif
    return fclose(f) == 0;
}

bool cardWritesEnabled() {
    const char* env = getenv("DIGIEMU_CARD_WRITES");
    if (env && env[0]) return env[0] != '0';
    auto kv = readSettings();
    auto it = kv.find("card_writes");
    return it == kv.end() || (it->second != "no" && it->second != "0" && it->second != "off");
}

std::string snapshotOrigin(const std::string& ref) {
    if (!isDigiemuSnapshot(ref)) return ref;
    DigiemuSnapshot s;
    std::string why;
    return readDigiemuSnapshot(ref, &s, false, &why) ? s.origin : ref;
}

std::string firstBootSnapshotFor(const std::string& ref) {
    if (isDigiemuSnapshot(ref) || !isDir(ref)) return std::string();
    const std::string d = trimSlash(ref);
    if (!guiSnapOf(d).empty() || !hasSyx(d)) return std::string();
    const std::string folder = snapshotsFolder();
    if (folder.empty()) return std::string();
    // the folder's full path in the name: two homes may hold the same slug
    uint32_t h = 2166136261u;
    for (char c : lower(d)) h = (h ^ (uint8_t)(c == '/' ? '\\' : c)) * 16777619u;
    char tag[16];
    snprintf(tag, sizeof tag, "%08x", h);
    return folder + "\\" + baseName(d) + " first boot " + tag + ".dgsnap";
}

std::string snapshotsFolder() {
    const std::string env = envDir("DIGIEMU_SNAPSHOTS_FOLDER");   // (the tests)
    if (!env.empty()) {
#ifdef _WIN32
        CreateDirectoryA(env.c_str(), nullptr);
#endif
        return env;
    }
    const std::string base = envDir("APPDATA");
    if (base.empty()) return std::string();
#ifdef _WIN32
    CreateDirectoryA((base + "\\digiemu-vst3").c_str(), nullptr);
    CreateDirectoryA((base + "\\digiemu-vst3\\snapshots").c_str(), nullptr);
#endif
    return base + "\\digiemu-vst3\\snapshots";
}

std::string cardsFolder() {
    const std::string env = envDir("DIGIEMU_CARDS_FOLDER");    // (the tests)
    const std::string set = env.empty() ? settingsGet("cards_folder") : env;
#ifdef _WIN32
    if (!set.empty()) {
        CreateDirectoryA(set.c_str(), nullptr);
        const DWORD a = GetFileAttributesA(set.c_str());
        if (a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY)) return set;
    }
#endif
    const std::string base = envDir("APPDATA");
    if (base.empty()) return std::string();
#ifdef _WIN32
    CreateDirectoryA((base + "\\digiemu-vst3").c_str(), nullptr);
    CreateDirectoryA((base + "\\digiemu-vst3\\cards").c_str(), nullptr);
#endif
    return base + "\\digiemu-vst3\\cards";
}

std::string copyCardInto(const std::string& card, const std::string& folder, const std::string& name,
                         std::string* err) {
#ifdef _WIN32
    if (folder.empty()) {
        *err = "no cards folder";
        return std::string();
    }
    SYSTEMTIME t;
    GetLocalTime(&t);
    char stamp[48];
    snprintf(stamp, sizeof stamp, " %04u-%02u-%02u %02u-%02u-%02u", t.wYear, t.wMonth, t.wDay, t.wHour,
             t.wMinute, t.wSecond);
    const std::string path = folder + "\\" + name + stamp + ".img";
    const std::string tmp = path + ".tmp";
    // CopyFile keeps the last-write time (the card stamp)
    if (!CopyFileA(card.c_str(), tmp.c_str(), TRUE) || !MoveFileExA(tmp.c_str(), path.c_str(), 0)) {
        DeleteFileA(tmp.c_str());
        *err = "cannot copy the card into " + folder + " (is the disk full?)";
        return std::string();
    }
    if (cardWrittenByDigiemu(card)) CopyFileA(cardSidecar(card).c_str(), cardSidecar(path).c_str(), TRUE);
    return path;
#else
    (void)card; (void)folder; (void)name;
    *err = "not supported here";
    return std::string();
#endif
}

std::vector<SnapshotFileInfo> autoSnapshots() {
    std::vector<SnapshotFileInfo> out;
#ifdef _WIN32
    const std::string folder = snapshotsFolder();
    if (folder.empty()) return out;
    WIN32_FIND_DATAA fd;
    HANDLE h = FindFirstFileA((folder + "\\* + samples *.dgsnap").c_str(), &fd);
    if (h == INVALID_HANDLE_VALUE) return out;
    do {
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
        out.push_back({folder + "\\" + fd.cFileName,
                       ((uint64_t)fd.nFileSizeHigh << 32) | fd.nFileSizeLow});
    } while (FindNextFileA(h, &fd));
    FindClose(h);
#endif
    return out;
}

size_t recycleFiles(const std::vector<std::string>& paths) {
    size_t gone = 0;
#ifdef _WIN32
    for (const std::string& p : paths) {
        // SHFileOperation wants a double-NUL-terminated list
        std::string list = p;
        list.push_back('\0');
        list.push_back('\0');
        SHFILEOPSTRUCTA op = {};
        op.wFunc = FO_DELETE;
        op.pFrom = list.c_str();
        op.fFlags = FOF_ALLOWUNDO | FOF_NOCONFIRMATION | FOF_SILENT | FOF_NOERRORUI;
        if (SHFileOperationA(&op) == 0 && !op.fAnyOperationsAborted && !exists(p)) gone++;
    }
#else
    (void)paths;
#endif
    return gone;
}

std::string pickSaveSnapshotFile(void* owner, const char* title, const std::string& suggested) {
#ifdef _WIN32
    std::string result;
    const HRESULT init = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
    IFileSaveDialog* dlg = nullptr;
    if (SUCCEEDED(CoCreateInstance(__uuidof(FileSaveDialog), nullptr, CLSCTX_INPROC_SERVER,
                                   IID_PPV_ARGS(&dlg)))) {
        DWORD opts = 0;
        dlg->GetOptions(&opts);
        dlg->SetOptions(opts | FOS_FORCEFILESYSTEM | FOS_OVERWRITEPROMPT);
        const COMDLG_FILTERSPEC filter[] = {{L"digiemu snapshot (*.dgsnap)", L"*.dgsnap"}};
        dlg->SetFileTypes(1, filter);
        dlg->SetDefaultExtension(L"dgsnap");
        wchar_t wbuf[MAX_PATH];
        MultiByteToWideChar(CP_ACP, 0, title, -1, wbuf, MAX_PATH);
        dlg->SetTitle(wbuf);
        MultiByteToWideChar(CP_ACP, 0, suggested.c_str(), -1, wbuf, MAX_PATH);
        dlg->SetFileName(wbuf);
        const std::string folder = snapshotsFolder();
        IShellItem* where = nullptr;
        if (!folder.empty()) {
            MultiByteToWideChar(CP_ACP, 0, folder.c_str(), -1, wbuf, MAX_PATH);
            if (SUCCEEDED(SHCreateItemFromParsingName(wbuf, nullptr, IID_PPV_ARGS(&where)))) {
                dlg->SetFolder(where);
                where->Release();
            }
        }
        if (SUCCEEDED(dlg->Show((HWND)owner))) {
            IShellItem* item = nullptr;
            if (SUCCEEDED(dlg->GetResult(&item))) {
                PWSTR path = nullptr;
                if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &path))) {
                    char buf[MAX_PATH * 2];
                    if (WideCharToMultiByte(CP_ACP, 0, path, -1, buf, sizeof(buf), nullptr, nullptr))
                        result = buf;
                    CoTaskMemFree(path);
                }
                item->Release();
            }
        }
        dlg->Release();
    }
    if (SUCCEEDED(init)) CoUninitialize();
    return result;
#else
    (void)owner;
    (void)title;
    (void)suggested;
    return std::string();
#endif
}

std::string pickSnapshotFile(void* owner, const char* title) {
    return pickOneFile(owner, title, L"digiemu snapshot (*.dgsnap, *.snap)", L"*.dgsnap;*.snap", std::string());
}

std::string pickCardFile(void* owner, const char* title, const std::string& folder) {
    return pickOneFile(owner, title, L"+Drive image (*.img)", L"*.img", folder);
}

std::string pickOneFile(void* owner, const char* title, const wchar_t* filter_name,
                        const wchar_t* filter_spec, const std::string& folder) {
#ifdef _WIN32
    std::string result;
    const HRESULT init = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
    IFileOpenDialog* dlg = nullptr;
    if (SUCCEEDED(CoCreateInstance(__uuidof(FileOpenDialog), nullptr, CLSCTX_INPROC_SERVER,
                                   IID_PPV_ARGS(&dlg)))) {
        DWORD opts = 0;
        dlg->GetOptions(&opts);
        dlg->SetOptions(opts | FOS_FORCEFILESYSTEM | FOS_FILEMUSTEXIST);
        const COMDLG_FILTERSPEC filter[] = {{filter_name, filter_spec}};
        dlg->SetFileTypes(1, filter);
        if (!folder.empty()) {
            wchar_t wdir[MAX_PATH * 2];
            IShellItem* dir = nullptr;
            if (MultiByteToWideChar(CP_ACP, 0, folder.c_str(), -1, wdir, MAX_PATH * 2) &&
                SUCCEEDED(SHCreateItemFromParsingName(wdir, nullptr, IID_PPV_ARGS(&dir)))) {
                dlg->SetFolder(dir);
                dir->Release();
            }
        }
        wchar_t wtitle[256];
        MultiByteToWideChar(CP_ACP, 0, title, -1, wtitle, 256);
        dlg->SetTitle(wtitle);
        if (SUCCEEDED(dlg->Show((HWND)owner))) {
            IShellItem* item = nullptr;
            if (SUCCEEDED(dlg->GetResult(&item))) {
                PWSTR path = nullptr;
                if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &path))) {
                    char buf[MAX_PATH * 2];
                    if (WideCharToMultiByte(CP_ACP, 0, path, -1, buf, sizeof(buf), nullptr, nullptr))
                        result = buf;
                    CoTaskMemFree(path);
                }
                item->Release();
            }
        }
        dlg->Release();
    }
    if (SUCCEEDED(init)) CoUninitialize();
    return result;
#else
    (void)owner;
    (void)title;
    return std::string();
#endif
}

std::vector<std::string> pickWavFiles(void* owner, const char* title) {
    std::vector<std::string> out;
#ifdef _WIN32
    const HRESULT init = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
    IFileOpenDialog* dlg = nullptr;
    if (SUCCEEDED(CoCreateInstance(__uuidof(FileOpenDialog), nullptr, CLSCTX_INPROC_SERVER,
                                   IID_PPV_ARGS(&dlg)))) {
        DWORD opts = 0;
        dlg->GetOptions(&opts);
        dlg->SetOptions(opts | FOS_FORCEFILESYSTEM | FOS_FILEMUSTEXIST | FOS_ALLOWMULTISELECT);
        const COMDLG_FILTERSPEC filter[] = {{L"WAV audio (*.wav)", L"*.wav"}};
        dlg->SetFileTypes(1, filter);
        wchar_t wtitle[256];
        MultiByteToWideChar(CP_ACP, 0, title, -1, wtitle, 256);
        dlg->SetTitle(wtitle);
        if (SUCCEEDED(dlg->Show((HWND)owner))) {
            IShellItemArray* items = nullptr;
            if (SUCCEEDED(dlg->GetResults(&items))) {
                DWORD n = 0;
                items->GetCount(&n);
                for (DWORD i = 0; i < n; i++) {
                    IShellItem* item = nullptr;
                    if (FAILED(items->GetItemAt(i, &item))) continue;
                    PWSTR path = nullptr;
                    if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &path))) {
                        const int len = WideCharToMultiByte(CP_UTF8, 0, path, -1, nullptr, 0, nullptr, nullptr);
                        if (len > 1) {
                            std::string u((size_t)len - 1, '\0');
                            WideCharToMultiByte(CP_UTF8, 0, path, -1, &u[0], len, nullptr, nullptr);
                            out.push_back(u);
                        }
                        CoTaskMemFree(path);
                    }
                    item->Release();
                }
                items->Release();
            }
        }
        dlg->Release();
    }
    if (SUCCEEDED(init)) CoUninitialize();
#else
    (void)owner;
    (void)title;
#endif
    return out;
}

std::string pickFolder(void* owner, const char* title) {
#ifdef _WIN32
    std::string result;
    const HRESULT init = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
    IFileOpenDialog* dlg = nullptr;
    if (SUCCEEDED(CoCreateInstance(__uuidof(FileOpenDialog), nullptr, CLSCTX_INPROC_SERVER,
                                   IID_PPV_ARGS(&dlg)))) {
        DWORD opts = 0;
        dlg->GetOptions(&opts);
        dlg->SetOptions(opts | FOS_PICKFOLDERS | FOS_FORCEFILESYSTEM | FOS_PATHMUSTEXIST);
        wchar_t wtitle[256];
        MultiByteToWideChar(CP_ACP, 0, title, -1, wtitle, 256);
        dlg->SetTitle(wtitle);
        if (SUCCEEDED(dlg->Show((HWND)owner))) {
            IShellItem* item = nullptr;
            if (SUCCEEDED(dlg->GetResult(&item))) {
                PWSTR path = nullptr;
                if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &path))) {
                    char buf[MAX_PATH * 2];
                    if (WideCharToMultiByte(CP_ACP, 0, path, -1, buf, sizeof(buf), nullptr, nullptr))
                        result = buf;
                    CoTaskMemFree(path);
                }
                item->Release();
            }
        }
        dlg->Release();
    }
    if (SUCCEEDED(init)) CoUninitialize();
    return result;
#else
    (void)owner;
    (void)title;
    return std::string();
#endif
}

}  // namespace digiemu
