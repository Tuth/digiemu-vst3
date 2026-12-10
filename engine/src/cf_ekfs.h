// M12c: the +Drive's ekFS writer - samples into /incoming, natively.
//
// A port of the upstream's emu/ekfsformat.py (the reading and writing half:
// the lookup3 checksum, the directory indexes, the bitmaps, the inodes, the
// sample format) and emu/samples.py (plan() and write()), digiemu-src
// 6f2d619. Byte for byte: tools/ekfs_diff.py runs the same batches through
// the upstream and through this and compares every sector either touched.
//
// The card is reached through a Disk. The plugin's Disk is the native
// eSDHC's card (cf_esdhc.h): reads are the image + erases + overlay, writes
// go to the overlay - THE IMAGE FILE IS NEVER WRITTEN, the samples ride in
// the machine state (M12a/M12b) and so in the DAW project.
//
// M12d3: format_image (the cold boot's first-run format) and is_formatted.
// What is not ported: repair(). And one deliberate difference: a float WAV holding a NaN or
// an infinity is refused here; the upstream's round() raises a ValueError /
// OverflowError out of write() for it (a crash, not a rejection).
#pragma once
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace cf {

class SdCard;

namespace ekfs {

constexpr uint32_t kSector = 512;
constexpr uint32_t kRegion = 0x1C0000;          // the ekFS's first sector
constexpr uint32_t kInodeSize = 0x80;
constexpr uint32_t kInodesPerChunk = 128;
constexpr uint32_t kChunkSectors = 0x20;
constexpr uint32_t kBlockBytes = kChunkSectors * kSector;   // 16 KB
constexpr uint32_t kLogBlockShift = 14;
constexpr uint32_t kSeed = 0x31323334;
constexpr uint32_t kRootInode = 2;
constexpr uint32_t kRamInode = 0x01000000;
constexpr uint8_t kTypeDir = 1;
constexpr uint8_t kTypeFile = 0;
constexpr uint32_t kMaxInlineExtents = (kInodeSize - 0x20) / 12;
constexpr uint32_t kMaxDirEntries = 2000;
constexpr uint32_t kSampleHeader = 0x40;
constexpr uint32_t kSampleTrailer = 0x10;
constexpr uint32_t kMaxSamplePcm = 0x4000000;
constexpr uint32_t kSampleHashSeed = 0x654C654B;
constexpr uint32_t kHashTableBlock = 64;
constexpr uint32_t kSbBackupOff = 0x1E00;
constexpr size_t kNameMax = 64;

// The card, as bytes. Reads past the end are zeros; writes are whole sectors.
struct Disk {
    virtual ~Disk() {}
    virtual void read(uint64_t off, uint8_t* out, size_t n) = 0;
    virtual void write(uint64_t off, const uint8_t* p, size_t n) = 0;
};

// The native card: reads layered, writes into its overlay (never the file).
struct CardDisk : Disk {
    explicit CardDisk(SdCard& c) : card(c) {}
    void read(uint64_t off, uint8_t* out, size_t n) override;
    void write(uint64_t off, const uint8_t* p, size_t n) override;
    SdCard& card;
};

// lookup3 hashbig, seeded the firmware's way (the superblock, the files).
uint32_t hash(const uint8_t* p, size_t n, uint32_t seed);
// FUN_400cccb6 (ext3's legacy dx_hack_hash) and FUN_400e8606 (the
// natural-order compare, with its skipped-character quirk).
uint32_t dxHackHash(const std::string& name);
int natcmp(const std::string& a, const std::string& b);

struct WavInfo {
    uint16_t tag = 0, channels = 0, bits = 0;
    uint32_t rate = 0;
    uint64_t frames = 0;
    const uint8_t* pcm = nullptr;
    size_t pcm_len = 0;
};
bool wavInfo(const uint8_t* data, size_t n, WavInfo* out, std::string* why);
// -> the +Drive's sample file (64-byte header | BE16 mono | 16 zeros).
bool wavToSample(const uint8_t* data, size_t n, std::vector<uint8_t>& out,
                 uint32_t* rate, uint64_t* frames, std::string* why);

// Names (paths are UTF-8): the WAV's stem, then the card's printable form.
std::string sampleName(const std::string& path);
std::string cardName(const std::string& path);

class Fs {
public:
    // false + *why: no ekFS superblock at `base`.
    bool open(Disk& d, uint32_t base, std::string* why);
    // M12d3: emu/ekfsformat.py format_image - a fresh ekFS at `base` (root,
    // /factory's RAM link and an empty /incoming), the superblock written
    // last. Leaves this Fs open on it. (Growing a card FILE sparse to
    // formatBytes() is the caller's: the Disk reads zeros past its end.)
    void format(Disk& d, uint32_t base = kRegion, bool with_incoming = true);

    uint32_t inodeCount() const { return inode_count_; }
    uint32_t blockCount() const { return block_count_; }
    uint64_t used(bool inode_bitmap);

    struct Entry { uint32_t loc, ino; std::string name; uint8_t type; };
    struct Rec { uint32_t off, rec, ino; std::string name; uint8_t type; };
    static std::vector<Rec> parseDir(const std::vector<uint8_t>& buf);
    static uint32_t reclen(const std::string& name) { return 8 + ((uint32_t)name.size() + 3) / 4 * 4; }
    struct Extent { uint32_t first, count, phys; };
    static std::vector<Extent> extents(const uint8_t* inode);

    std::vector<uint8_t> inode(uint32_t n);
    std::vector<uint8_t> block(uint32_t n);
    // false + *why on what the upstream raises an Error for
    bool dirEntries(uint32_t dir, std::vector<Entry>& out, std::string* why);
    // emu/ekfsformat.py find_dir: 0 = not found
    uint32_t findDir(const std::string& name);
    // -> the new file's inode (0 + *why on failure)
    uint32_t addFile(uint32_t parent, const std::string& name,
                     const std::vector<uint8_t>& data, std::string* why);
    // M12j: a new folder in `parent` (what the firmware's CREATE DIR writes,
    // measured on the Digitakt OS 1.53: the folder's inode - its own number
    // at +0x08 - with one directory block and three index blocks in one
    // run, ".", ".."; the parent's link count + 1 and its +0x08 = the new
    // folder; the parent's entry and indexes). -> its inode (0 + *why).
    uint32_t addDir(uint32_t parent, const std::string& name, std::string* why);
    // M12j: the folder `name` inside `parent` (0 = none).
    uint32_t findIn(uint32_t parent, const std::string& name, uint8_t type);

private:
    void sectors(uint64_t sector, uint32_t n, std::vector<uint8_t>& out);
    void putSectors(uint64_t sector, const uint8_t* p, size_t n);
    std::vector<uint8_t> bitmap(bool inode_bitmap);
    void putBitmap(bool inode_bitmap, const std::vector<uint8_t>& raw);
    void putInode(uint32_t n, const std::vector<uint8_t>& raw);
    void putBlock(uint32_t n, const uint8_t* data);
    uint32_t nextSerial();
    bool allocInode(uint32_t* out);
    bool allocBlocks(uint32_t count, std::vector<std::pair<uint32_t, uint32_t>>& runs,
                     std::string* why);
    bool rebuildIndexes(uint32_t dir, std::string* why);
    bool addDirEntry(uint32_t dir, const std::string& name, uint32_t target,
                     uint8_t type, std::string* why);
    void setFileHash(uint32_t ino, const std::vector<uint8_t>& data);
    void reseal();

    Disk* d_ = nullptr;
    uint32_t base_ = kRegion;
    uint8_t sb_[kSector] = {};
    uint32_t bitmap_bytes_ = 0, inode_count_ = 0, block_count_ = 0;
    uint32_t inode_bitmap_off_ = 0, block_bitmap_off_ = 0, inode_table_off_ = 0, data_off_ = 0;
};

// emu/ekfsformat.py is_formatted: an ekFS whose superblock checksum is right
// (the firmware's own mount test).
bool isFormatted(Disk& d, uint32_t base = kRegion);
// format_image's `need`: the bytes a card file is extended to before it.
constexpr uint64_t formatBytes(uint32_t base = kRegion) {
    return ((uint64_t)base + 0x4050 + 8 * kChunkSectors) * kSector;
}

// emu/samples.py: plan() reads only; write() adds the planned samples.
struct Sample {
    std::string path, name;
    uint32_t rate = 0;
    uint64_t frames = 0;
    uint32_t blocks = 0;
    bool renamed = false;
};
struct Plan {
    uint32_t base = kRegion;
    // M12j: "" = /incoming itself; else a folder in /incoming (write() makes
    // it when it is not there) - one Load samples batch, LOAD TO PROJ on it
    // alone, so the samples already on the +Drive are not loaded again.
    std::string folder;
    bool folder_new = false;   // plan(): the folder is not there yet
    std::vector<Sample> samples;
    std::vector<std::pair<std::string, std::string>> rejected;   // (path, reason)
    std::vector<std::pair<std::string, uint32_t>> written;       // (name, inode)
};
// false + *why: the card as a whole cannot take samples.
bool plan(Disk& d, const std::vector<std::string>& files, Plan& out, std::string* why,
          uint32_t base = kRegion, const std::string& folder = std::string());
// false + *why: a failure part way (out.written holds what went on before it).
bool write(Disk& d, Plan& p, std::string* why);

}  // namespace ekfs
}  // namespace cf
