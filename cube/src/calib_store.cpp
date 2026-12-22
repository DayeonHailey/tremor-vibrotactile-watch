#include "calib_store.h"
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <string.h>

using namespace Adafruit_LittleFS_Namespace;

static const char* kFile = "/cube_cal.bin";
static const char* kTmp  = "/cube_cal.tmp";
struct __attribute__((packed)) Rec { uint32_t magic; Offsets o; uint16_t crc; };
static constexpr uint32_t kMagic = 0x32434C42;   // "BLC2"

static uint16_t crc16(const uint8_t* p, size_t n) {
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= (uint16_t)(*p++) << 8;
        for (int i = 0; i < 8; ++i) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1;
    }
    return c;
}

static bool readRec(const char* name, Offsets* out) {
    File f(InternalFS);
    if (!f.open(name, FILE_O_READ)) return false;
    Rec r;
    const bool ok = f.read(&r, sizeof r) == (int)sizeof r && r.magic == kMagic &&
                    r.crc == crc16((const uint8_t*)&r, sizeof r - 2);
    f.close();
    if (ok) *out = r.o;
    return ok;
}

bool calib_store::load(Offsets* out) {
    if (!InternalFS.begin()) return false;
    if (readRec(kFile, out) || readRec(kTmp, out)) return true;   // tmp: power lost between remove and rename
    // Original firmware: it appended every calibration to /calib.bin, so the newest is the last 22 bytes
    File f(InternalFS);
    if (!f.open("/calib.bin", FILE_O_READ)) return false;
    const uint32_t n = f.size();
    const bool ok = n >= sizeof out->b && n % sizeof out->b == 0 && f.seek(n - sizeof out->b) &&
                    f.read(out->b, sizeof out->b) == (int)sizeof out->b;
    f.close();
    return ok;
}

bool calib_store::save(const Offsets& o) {
    Rec r;
    r.magic = kMagic;
    r.o = o;
    r.crc = crc16((const uint8_t*)&r, sizeof r - 2);
    InternalFS.remove(kTmp);   // FILE_O_WRITE appends
    File f(InternalFS);
    if (!f.open(kTmp, FILE_O_WRITE)) return false;
    const bool ok = f.write((const uint8_t*)&r, sizeof r) == sizeof r;
    f.close();
    Offsets back;
    if (!ok || !readRec(kTmp, &back) || memcmp(&back, &o, sizeof o) != 0) return false;
    InternalFS.remove(kFile);
    return InternalFS.rename(kTmp, kFile);
}
