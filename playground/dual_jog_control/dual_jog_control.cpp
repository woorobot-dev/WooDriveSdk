// playground/ communication test -- interactive keyboard jog control for
// TWO WooDrive controllers at once, using an INCREMENTAL (relative)
// velocity motion mode. Live status feedback for both.
//
// Unlike ../jog_control (which accumulates a target in software and
// resends the running total every keypress), this tool relies on the
// controller's own relative-velocity motion mode (117 / 0x75 by default)
// to do the accumulation on the firmware side: every W/A/D/Q/E/Z/X/C
// keypress sends the SAME raw delta value every time -- never a running
// total -- and the controller adds it to whatever velocity it's already
// at. `S` (and the exit/fault stop sequence) is different: it doesn't
// send a delta at all -- it sends dir=0 (DIR_ZERO), the protocol's own
// dedicated stop direction, via the unsigned setMotorMotionAll() with
// dir passed explicitly. That is NOT the same as calling
// setMotorMotionAllSigned(..., 0.0f): that wrapper's sign check
// (mainTarget >= 0.0f) treats exactly-0 as the CCW branch, so it can
// only ever produce dir=1/magnitude=0 -- never dir=0. See
// sendDirZeroStop() below.
//
// Key -> (id1 delta, id2 delta), in rpm, sign = direction (CCW=+, CW=-).
// Laid out as a 3x3 grid matching the keys' physical QWERTY position.
// id1/id2 verified against a real robot -- the left/right axis (Q/E,
// A/D, Z/C) came out mirrored from the first derivation and was swapped;
// W/X/S are unaffected since both wheels get the same value there:
//
//   Q +step,+step/2    W +step,+step      E +step/2,+step
//   A +step,-step       S  0, 0 (STOP)    D -step,+step
//   Z -step,-step/2     X -step,-step     C -step/2,-step
//
// (fwd-left curve)  (forward)   (fwd-right curve)
// (turn left)        (STOP)      (turn right)
// (back-left curve) (backward)  (back-right curve)
//
//   R (outside the grid)  : setReset() software reset, BOTH ids, then
//                           re-enables both (a reset reboots them back
//                           to disabled) -- see sendSoftResetBoth().
//   F / G                 : setMotorBrake(0)/(1) on BOTH ids (brake /
//                           release brake, i.e. "drive" -- verified
//                           against hardware: 0=brake, 1=drive)
//   V / B                 : setMotorEnable(0)/(1) on BOTH ids (disable /
//                           enable)
//   Ctrl+C                : stop both and quit (no letter key -- S is
//                           STOP, not quit; R is reset, not quit either)
//
// Reuses core/WooDriveSdk.h as-is -- no protocol framing/CRC logic is
// reimplemented here. Structure copied from ../jog_control/jog_control.cpp
// (RawModeGuard, readKeyWithTimeout, the enable/stop sequence), extended
// to two device IDs. The two-devices-on-one-bus reachability-first
// pattern (name which ID failed) is the same one
// ros2/projects/amr_2wheel_robot/src/dual_motor_node.cpp uses.
//
// Aligned with WooDrive firmware V1.1.3 / protocol V1.1.x:
//   * sub-target of motion mode 116/117 is the MAX ACCELERATION in rpm/s
//     (raw 0.01 rpm/s) for firmware >= 1.1.1 -- NOT a current limit.
//   * start: enable=1, brake=1 (release), then dir=0.
//   * stop : dir=0 -> wait until ~0 rpm -> either brake=0 (--stop-mode
//     brake, default) or enable=0 (--stop-mode coast). Sending both is
//     pointless: the drive just acts on whichever was written last.
//   * firmware version and the comm watchdog (0x08) are READ at startup
//     (never written). If a watchdog is on, the status polling is what
//     keeps it fed.
//
// Usage:
//   dual_jog_control <port> [--id1 <n>] [--id2 <n>] [--baud <rate>]
//                     [--step <rpm>] [--max-rpm <rpm>] [--rate-hz <n>]
//                     [--accel-ms <n>] [--decel-ms <n>] [--sub-target <rpm/s>]
//                     [--motion-mode <mode>] [--stop-mode brake|coast] [--force]

#include "WooDriveSdk.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <string>
#include <thread>

#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

namespace {

constexpr uint32_t kDefaultBaudrate = 9600;
constexpr double kDefaultRateHz = 10.0;
constexpr uint16_t kDefaultAccelMs = 1000;
constexpr uint16_t kDefaultDecelMs = 1000;
// Max acceleration in rpm/s (firmware >= 1.1.1; raw unit 0.01 rpm/s). The
// ramp is mainly shaped by --accel-ms/--decel-ms; this is only a cap, so keep
// it high. (The old default 5.0 meant "5 A" to the pre-1.1.1 firmware but
// would be a crawling 5 rpm/s on current firmware.)
constexpr float kDefaultSubTarget = 500.0f;
constexpr uint8_t kDefaultMotionMode = 117;  // 0x75 -- relative/incremental velocity (accel-limited)
constexpr float kStandstillRpm = 0.5f;       // |rpm| below this counts as stopped
constexpr int kResetPollTimeoutMs = 5000;    // wait for a drive to answer again after R
constexpr int kResetForceWaitMs = 3000;      // --force has no replies: fixed wait
constexpr float kDefaultStep = 5.0f;         // W/S/A/D step; Q/E/Z/C use step/2
constexpr float kDefaultMaxRpm = 100.0f;     // 0 (or negative) disables the clamp
constexpr uint8_t kDefaultId1 = 1;
constexpr uint8_t kDefaultId2 = 2;

std::atomic<bool> g_stop{false};
std::atomic<int> g_sigints{0};  // 2nd Ctrl+C skips the "wait for standstill" step

void onSigint(int)
{
    g_stop = true;
    ++g_sigints;
}

enum class StopMode { Brake, Coast };

void printUsage(const char* argv0)
{
    std::fprintf(stderr,
        "Usage:\n"
        "  %s <port> [--id1 <n>] [--id2 <n>] [--baud <rate>]\n"
        "            [--step <rpm>] [--max-rpm <rpm>] [--rate-hz <n>]\n"
        "            [--accel-ms <n>] [--decel-ms <n>] [--sub-target <rpm/s>]\n"
        "            [--motion-mode <mode>] [--stop-mode brake|coast] [--force]\n"
        "\n"
        "--sub-target: max acceleration in rpm/s (firmware >= 1.1.1), default %.0f.\n"
        "--motion-mode: velocity family only (0x7_), default 117 (0x75, relative).\n"
        "--stop-mode (what the end of the run leaves the motors in):\n"
        "  brake (default)  dir=0, wait for ~0 rpm, then brake=0 (shorted/braked)\n"
        "  coast            dir=0, wait for ~0 rpm, then enable=0 (torque off, free)\n"
        "  Sending both is pointless -- the drive acts on whichever came last.\n"
        "  With a gravity load prefer brake.\n"
        "\n"
        "Example:\n"
        "  %s /dev/ttyUSB0 --baud 1000000\n"
        "  %s /dev/ttyUSB0 --force   # skip the getId() reachability check\n"
        "\n"
        "--force: skip the startup getId() check on both IDs and enable/command\n"
        "blind. Only meaningful because setMotorEnable/setMotorBrake/\n"
        "setMotorMotionAllSigned are fire-and-forget SET writes (sendOnly() in\n"
        "core/) that don't wait for a response at all -- getId() is the ONLY\n"
        "call in this tool that needs one back. Status feedback will just show\n"
        "READ FAIL the whole time if nothing is actually listening; the\n"
        "\"ok\"/\"FAILED\" the stop sequence prints likewise only means the write()\n"
        "succeeded, not that a controller received or acted on it.\n"
        "\n"
        "Controls -- 3x3 grid, id1/id2 delta rpm per press (CCW=+/CW=-):\n"
        "  Q fwd-left curve  +step / +step/2   W forward   +step / +step   E fwd-right curve  +step/2 / +step\n"
        "  A turn left       +step / -step     S STOP      0 / 0           D turn right       -step / +step\n"
        "  Z back-left curve -step / -step/2   X backward  -step / -step  C back-right curve -step/2 / -step\n"
        "  R (outside the grid) software reset both ids, then re-enable+re-zero both\n"
        "  F brake both  G release brake (drive) both   V disable both   B enable both\n"
        "  Ctrl+C  stop both and quit (no letter key for quit -- S is STOP, R is reset)\n"
        "\n"
        "Every key except S sends the SAME raw delta every press -- motion_mode\n"
        "117 (relative/incremental) accumulates it on the controller, not here.\n"
        "S sends dir=0 (the protocol's real stop signal) instead of a delta.\n"
        "Drives both motors -- always stops both on exit (see --stop-mode).\n",
        argv0, kDefaultSubTarget, argv0, argv0);
}

struct Args
{
    std::string port;
    uint8_t id1 = kDefaultId1;
    uint8_t id2 = kDefaultId2;
    uint32_t baudrate = kDefaultBaudrate;
    float step = kDefaultStep;
    float maxRpm = kDefaultMaxRpm;
    double rateHz = kDefaultRateHz;
    uint16_t accelMs = kDefaultAccelMs;
    uint16_t decelMs = kDefaultDecelMs;
    float subTarget = kDefaultSubTarget;
    uint8_t motionMode = kDefaultMotionMode;
    StopMode stopMode = StopMode::Brake;
    bool force = false;
};

bool parseArgs(int argc, char** argv, Args& out)
{
    if (argc < 2) {
        printUsage(argv[0]);
        return false;
    }
    out.port = argv[1];

    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--id1") == 0 && i + 1 < argc) {
            out.id1 = static_cast<uint8_t>(std::atoi(argv[i + 1])); ++i;
        } else if (std::strcmp(argv[i], "--id2") == 0 && i + 1 < argc) {
            out.id2 = static_cast<uint8_t>(std::atoi(argv[i + 1])); ++i;
        } else if (std::strcmp(argv[i], "--baud") == 0 && i + 1 < argc) {
            out.baudrate = static_cast<uint32_t>(std::atol(argv[i + 1])); ++i;
        } else if (std::strcmp(argv[i], "--step") == 0 && i + 1 < argc) {
            out.step = std::strtof(argv[i + 1], nullptr); ++i;
        } else if (std::strcmp(argv[i], "--max-rpm") == 0 && i + 1 < argc) {
            out.maxRpm = std::strtof(argv[i + 1], nullptr); ++i;
        } else if (std::strcmp(argv[i], "--rate-hz") == 0 && i + 1 < argc) {
            out.rateHz = std::atof(argv[i + 1]); ++i;
        } else if (std::strcmp(argv[i], "--accel-ms") == 0 && i + 1 < argc) {
            out.accelMs = static_cast<uint16_t>(std::atoi(argv[i + 1])); ++i;
        } else if (std::strcmp(argv[i], "--decel-ms") == 0 && i + 1 < argc) {
            out.decelMs = static_cast<uint16_t>(std::atoi(argv[i + 1])); ++i;
        } else if (std::strcmp(argv[i], "--sub-target") == 0 && i + 1 < argc) {
            out.subTarget = std::strtof(argv[i + 1], nullptr); ++i;
        } else if (std::strcmp(argv[i], "--stop-mode") == 0 && i + 1 < argc) {
            if (std::strcmp(argv[i + 1], "brake") == 0) {
                out.stopMode = StopMode::Brake;
            } else if (std::strcmp(argv[i + 1], "coast") == 0) {
                out.stopMode = StopMode::Coast;
            } else {
                std::fprintf(stderr, "Invalid --stop-mode: %s (use brake or coast)\n", argv[i + 1]);
                return false;
            }
            ++i;
        } else if (std::strcmp(argv[i], "--force") == 0) {
            out.force = true;
        } else if (std::strcmp(argv[i], "--motion-mode") == 0 && i + 1 < argc) {
            out.motionMode = static_cast<uint8_t>(std::atoi(argv[i + 1])); ++i;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            printUsage(argv[0]);
            return false;
        }
    }

    if (out.id1 < 1 || out.id2 < 1) {
        std::fprintf(stderr, "Invalid --id1/--id2 (must be 1..255)\n");
        return false;
    }
    if (out.id1 == out.id2) {
        std::fprintf(stderr, "--id1 and --id2 must be different (both %u)\n", out.id1);
        return false;
    }
    if (out.rateHz <= 0.0) {
        std::fprintf(stderr, "Invalid --rate-hz: %g (must be > 0)\n", out.rateHz);
        return false;
    }
    if (out.step <= 0.0f) {
        std::fprintf(stderr, "Invalid --step: %g (must be > 0)\n", out.step);
        return false;
    }
    // dir=0 only means "stop" in the velocity family (0x7_). In the position
    // family it means "go to the origin", so this tool refuses those modes.
    if ((out.motionMode & 0xF0) != 0x70) {
        std::fprintf(stderr,
            "Invalid --motion-mode: %u (0x%02X) -- only velocity modes (0x70..0x7D) are "
            "allowed; dir=0 would move a position-mode drive to its origin.\n",
            out.motionMode, out.motionMode);
        return false;
    }
    if (out.subTarget <= 0.0f) {
        std::fprintf(stderr, "Invalid --sub-target: %g (must be > 0; 0 is treated as the minimum)\n",
                     out.subTarget);
        return false;
    }
    return true;
}

bool requireOpen(const PosixSerialTransport& serial, const std::string& port)
{
    if (serial.isOpen()) return true;
    std::fprintf(stderr, "Failed to open serial port: %s\n", port.c_str());
    return false;
}

// Checks both IDs before anything is enabled -- names which one failed,
// same pattern as dual_motor_node.cpp's constructor.
bool requireReachableBoth(WooDrive& drive, uint8_t id1, uint8_t id2)
{
    uint8_t idRead = 0;
    if (!drive.getId(id1, idRead)) {
        std::fprintf(stderr, "No response from id1=%u -- check wiring/ID/baud. Nothing was commanded.\n", id1);
        return false;
    }
    if (!drive.getId(id2, idRead)) {
        std::fprintf(stderr, "No response from id2=%u -- check wiring/ID/baud. Nothing was commanded.\n", id2);
        return false;
    }
    return true;
}

void printStartupBanner(const Args& a)
{
    std::printf(
        "dual_jog_control -- port=%s id1=%u id2=%u baud=%u step=%.2f max_rpm=%s "
        "accel=%ums decel=%ums max_accel=%.2frpm/s motion_mode=%u rate=%.2fHz stop_mode=%s%s\n",
        a.port.c_str(), a.id1, a.id2, a.baudrate, a.step,
        (a.maxRpm > 0.0f) ? std::to_string(a.maxRpm).c_str() : "off",
        a.accelMs, a.decelMs, a.subTarget, a.motionMode, a.rateHz,
        (a.stopMode == StopMode::Brake) ? "brake" : "coast",
        a.force ? " [FORCE -- reachability check skipped]" : "");
}

// What the startup read-only probe learned about one drive. Everything here
// is a GET -- nothing is ever written to the drive's settings.
struct DriveInfo
{
    bool fwOk = false;
    uint8_t fwMajor = 0, fwMinor = 0, fwPatch = 0;
    bool wdOk = false;
    uint16_t watchdogMs = 0;  // 0 = off
};

DriveInfo readDriveInfo(WooDrive& drive, uint8_t id)
{
    DriveInfo info;
    info.fwOk = drive.getFirmwareVersion(id, info.fwMajor, info.fwMinor, info.fwPatch);
    info.wdOk = drive.getCommunicationWatchdog(id, info.watchdogMs);
    return info;
}

bool fwBefore(const DriveInfo& i, uint8_t maj, uint8_t min, uint8_t pat)
{
    if (i.fwMajor != maj) return i.fwMajor < maj;
    if (i.fwMinor != min) return i.fwMinor < min;
    return i.fwPatch < pat;
}

// Prints one drive's firmware/watchdog line plus any warning that follows.
void printDriveInfo(const char* label, uint8_t id, const DriveInfo& i, float subTarget)
{
    std::printf("%s=%u: ", label, id);
    if (i.fwOk) std::printf("FW %u.%u.%u", i.fwMajor, i.fwMinor, i.fwPatch);
    else        std::printf("FW unreadable");
    if (!i.wdOk)                std::printf(", watchdog unreadable\n");
    else if (i.watchdogMs == 0) std::printf(", watchdog OFF\n");
    else                        std::printf(", watchdog ON %ums\n", i.watchdogMs);

    if (!i.fwOk) {
        std::printf("  WARNING: firmware version unknown -- sub-target unit (rpm/s since 1.1.1) unverified.\n");
    } else if (fwBefore(i, 1, 1, 1)) {
        // Legacy unit: raw 1 = 0.1 rad/s^2, and the SDK sends value*100 as raw.
        std::printf("  WARNING: FW < 1.1.1 -- sub-target is a legacy value (raw 1 = 0.1 rad/s^2), so "
                    "%.2f means about %.0f rpm/s here.\n", subTarget, subTarget * 10.0f * 60.0f / 6.2831853f);
    }
}

// If a watchdog is on, the per-tick status GETs are what keep it fed. They
// must come at least 3x faster than the watchdog period.
void warnIfWatchdogTooSlow(const Args& a, const DriveInfo& i1, const DriveInfo& i2)
{
    uint16_t wd = 0;
    for (const DriveInfo* i : {&i1, &i2}) {
        if (i->wdOk && i->watchdogMs != 0 && (wd == 0 || i->watchdogMs < wd)) wd = i->watchdogMs;
    }
    if (wd == 0) return;
    const double tickMs = 1000.0 / a.rateHz;
    std::printf("Watchdog %ums is ON: status polling every %.0f ms keeps it fed. If it ever trips the drive "
                "brakes (brake=0); to resume press G (brake=1), then a movement key.\n", wd, tickMs);
    if (tickMs * 3.0 > wd) {
        std::printf("  WARNING: polling interval %.0f ms is more than 1/3 of the watchdog -- "
                    "use --rate-hz %.1f or higher.\n", tickMs, 3000.0 / wd);
    }
}

void printControlsHelp(const Args& a)
{
    const float half = a.step / 2.0f;
    std::printf(
        "Controls (id1=%u / id2=%u delta rpm per press) -- 3x3 grid:\n"
        "  Q +%.1f/+%.1f (fwd-left)   W +%.1f/+%.1f (forward)   E +%.1f/+%.1f (fwd-right)\n"
        "  A +%.1f/-%.1f (turn left)  S  0 / 0 (STOP)           D -%.1f/+%.1f (turn right)\n"
        "  Z -%.1f/-%.1f (back-left)  X -%.1f/-%.1f (backward)  C -%.1f/-%.1f (back-right)\n"
        "  R software reset both ids, then re-enable+re-zero both (outside the grid)\n"
        "  F brake both   G release brake (drive) both   V disable both   B enable both\n"
        "  Ctrl+C to stop both and quit (S is STOP, R is reset -- neither one quits)\n",
        a.id1, a.id2,
        a.step, half, a.step, a.step, half, a.step,
        a.step, a.step, a.step, a.step,
        a.step, half, a.step, a.step, half, a.step);
}

void printHeader()
{
    std::printf("%8s  %6s %10s %8s %8s  %6s %10s %8s %8s\n",
        "t(s)", "f1", "vel1", "iq1A", "busV1", "f2", "vel2", "iq2A", "busV2");
}

void printRow(double t, uint8_t f1, const WooDrive::MotorStatus& s1,
              uint8_t f2, const WooDrive::MotorStatus& s2)
{
    std::printf("%8.2f  %6u %10.2f %8.3f %8.2f  %6u %10.2f %8.3f %8.2f\n",
        t, static_cast<unsigned>(f1), s1.velocity, s1.iqCurrent, s1.busVoltage,
        static_cast<unsigned>(f2), s2.velocity, s2.iqCurrent, s2.busVoltage);
}

// Maps a key to its (id1, id2) delta pair -- 3x3 grid (Q/W/E, A/S/D,
// Z/X/C). Returns false for any other key. All values are raw deltas
// sent as-is every press -- see the file header comment for why
// (motion_mode 117).
// id1/id2 values were verified against a real robot and found mirrored on
// the left/right axis from the originally-derived table (Q/E, A/D, and
// Z/C each swapped) -- W/X/S are unaffected since both wheels get the
// same value there. See README.md "Verified against hardware" note.
bool lookupKeyDelta(char key, float step, float& d1, float& d2)
{
    const float half = step / 2.0f;
    switch (key) {
        case 'q': case 'Q': d1 = +step; d2 = +half; return true;  // fwd-left curve
        case 'w': case 'W': d1 = +step; d2 = +step; return true;  // forward
        case 'e': case 'E': d1 = +half; d2 = +step; return true;  // fwd-right curve
        case 'a': case 'A': d1 = +step; d2 = -step; return true;  // turn left in place
        case 's': case 'S': d1 = 0.0f;  d2 = 0.0f;  return true;  // STOP (absolute), see file header
        case 'd': case 'D': d1 = -step; d2 = +step; return true;  // turn right in place
        case 'z': case 'Z': d1 = -step; d2 = -half; return true;  // back-left curve
        case 'x': case 'X': d1 = -step; d2 = -step; return true;  // backward
        case 'c': case 'C': d1 = -half; d2 = -step; return true;  // back-right curve
        default: return false;
    }
}

// --- raw terminal mode (copied from ../jog_control/jog_control.cpp) ---
class RawModeGuard
{
public:
    RawModeGuard()
    {
        if (!isatty(STDIN_FILENO)) return;
        if (tcgetattr(STDIN_FILENO, &orig_) != 0) return;
        saved_ = true;
        struct termios raw = orig_;
        raw.c_lflag &= ~(ICANON | ECHO);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        ok_ = (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0);
    }
    ~RawModeGuard()
    {
        if (saved_) tcsetattr(STDIN_FILENO, TCSANOW, &orig_);
    }
    bool ok() const { return ok_; }

private:
    struct termios orig_{};
    bool saved_ = false;
    bool ok_ = false;
};

char readKeyWithTimeout(int timeoutMs)
{
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(STDIN_FILENO, &fds);
    struct timeval tv;
    tv.tv_sec = timeoutMs / 1000;
    tv.tv_usec = (timeoutMs % 1000) * 1000;

    const int ready = select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv);
    if (ready <= 0) return 0;
    char c = 0;
    const ssize_t n = read(STDIN_FILENO, &c, 1);
    return (n == 1) ? c : 0;
}

// Best-effort safety clamp: uses the most recently POLLED velocity (up to
// one tick stale, ~1/rateHz seconds) as a stand-in for "current velocity",
// since this tool never tracks a software target of its own (the
// controller accumulates it). Returns false (and the key is dropped,
// nothing sent) if either wheel's predicted result would exceed maxRpm.
bool withinLimit(float lastVel, float delta, float maxRpm)
{
    if (maxRpm <= 0.0f) return true;  // clamp disabled
    return std::fabs(lastVel + delta) <= maxRpm;
}

struct WheelLastKnown
{
    float velocity = 0.0f;
    uint8_t fault = 0;
    bool valid = false;
};

// Sends dir=0 (DIR_ZERO) directly to one wheel -- the protocol's actual
// dedicated "stop" direction value, distinct from dir=1(CCW)/magnitude=0.
// setMotorMotionAllSigned(id, ..., 0.0f) does NOT produce this: its sign
// check (mainTarget >= 0.0f) treats exactly-0 as the CCW branch, so it
// always sends dir=1/magnitude=0, never dir=0. Goes through the unsigned
// setMotorMotionAll(id, accelTime, decelTime, motionMode, subTarget,
// mainTarget, dir) instead, which lets dir be passed explicitly.
bool sendDirZeroStop(WooDrive& drive, uint8_t id, uint16_t accelMs, uint16_t decelMs,
                      uint8_t motionMode, float subTarget)
{
    return drive.setMotorMotionAll(id, accelMs, decelMs, motionMode, subTarget, 0.0f, /*dir=*/0);
}

// Enables both wheels and sends an initial dir=0 stop to each -- the same
// sequence main() runs once at startup, reused after `R` (software reset)
// since a reset reboots the controller back to disabled. Returns false if
// any step's write() itself failed (still fire-and-forget -- doesn't mean
// a controller actually received it).
bool enableAndZeroBoth(WooDrive& drive, const Args& a)
{
    // Firmware-recommended start order: enable=1, then brake=1 (= drive /
    // release brake -- see the `F`/`G` key comments in runDualJogLoop() for
    // the verified polarity), then a DIRECTION (here dir=0 below).
    const bool e1 = drive.setMotorEnable(a.id1, 1) && drive.setMotorBrake(a.id1, 1);
    const bool e2 = drive.setMotorEnable(a.id2, 1) && drive.setMotorBrake(a.id2, 1);
    const bool z1 = sendDirZeroStop(drive, a.id1, a.accelMs, a.decelMs, a.motionMode, a.subTarget);
    const bool z2 = sendDirZeroStop(drive, a.id2, a.accelMs, a.decelMs, a.motionMode, a.subTarget);
    return e1 && e2 && z1 && z2;
}

// `R` handler: software-resets (reboots) both controllers, then gives
// them a moment to come back up and re-enables + re-zeroes both --
// otherwise a reset leaves them disabled and every W/S/A/D/... key
// would silently do nothing until the tool was restarted.
void sendSoftResetBoth(WooDrive& drive, const Args& a, WheelLastKnown& w1, WheelLastKnown& w2)
{
    std::printf("Software reset -- id1=%u id2=%u, then re-enabling...\n", a.id1, a.id2);
    drive.setReset(a.id1, static_cast<uint8_t>(ResetCommand::SoftwareReset));
    drive.setReset(a.id2, static_cast<uint8_t>(ResetCommand::SoftwareReset));
    // Whatever velocity we last polled is meaningless the instant a
    // reboot is in flight -- don't let the --max-rpm clamp use it.
    w1.valid = false;
    w2.valid = false;
    // A command that lands mid-reboot is silently lost (SETs are
    // fire-and-forget), so wait until the drives really are back.
    if (a.force) {
        // --force has no replies to look at: fixed wait.
        std::printf("--force: no replies available, waiting %d ms for the reboot...\n", kResetForceWaitMs);
        std::this_thread::sleep_for(std::chrono::milliseconds(kResetForceWaitMs));
    } else {
        // Poll getId() on both until each answers again (up to 5 s).
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(kResetPollTimeoutMs);
        bool back1 = false, back2 = false;
        while (!(back1 && back2) && !g_stop && std::chrono::steady_clock::now() < deadline) {
            uint8_t idRead = 0;
            if (!back1) back1 = drive.getId(a.id1, idRead);
            if (!back2) back2 = drive.getId(a.id2, idRead);
            if (!(back1 && back2)) std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        if (!(back1 && back2)) {
            std::fprintf(stderr,
                "WARNING: id1=%s id2=%s did not answer again within %d ms after reset -- "
                "NOT re-enabling. Check the drives, then press B/G or restart.\n",
                back1 ? "back" : "silent", back2 ? "back" : "silent", kResetPollTimeoutMs);
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!enableAndZeroBoth(drive, a)) {
        std::fprintf(stderr, "WARNING: re-enable after reset may not have gone through.\n");
    }
}

// Interactive W/S/A/D/Q/E/Z/C/R loop for both wheels. Returns true if it
// stopped abnormally (fault on either wheel, or raw mode setup failed).
bool runDualJogLoop(WooDrive& drive, const Args& a)
{
    RawModeGuard raw;
    if (!raw.ok()) {
        std::fprintf(stderr,
            "Failed to set stdin to raw mode (not a terminal?) -- keys won't work. "
            "Use Ctrl+C to stop.\n");
        return true;
    }

    WheelLastKnown w1, w2;
    const int tickMs = static_cast<int>(1000.0 / a.rateHz);
    const auto startTime = std::chrono::steady_clock::now();

    printControlsHelp(a);
    if (a.force) {
        std::printf("--force: no status polling either -- each sent key prints its own confirmation line instead.\n");
    } else {
        printHeader();
    }

    while (!g_stop) {
        const char key = readKeyWithTimeout(tickMs);
        const double elapsedSec = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - startTime).count();

        float d1 = 0.0f, d2 = 0.0f;
        if (lookupKeyDelta(key, a.step, d1, d2)) {
            const bool isStopKey = (key == 's' || key == 'S');
            const bool ok1 = isStopKey || withinLimit(w1.velocity, d1, a.maxRpm);
            const bool ok2 = isStopKey || withinLimit(w2.velocity, d2, a.maxRpm);
            if (ok1 && ok2) {
                // === SET x2 -- the only place this loop commands the motors.
                if (isStopKey) {
                    // S: dir=0 direct, not a signed delta -- see
                    // sendDirZeroStop() for why setMotorMotionAllSigned(...,0)
                    // would NOT actually be the protocol's stop signal.
                    sendDirZeroStop(drive, a.id1, a.accelMs, a.decelMs, a.motionMode, a.subTarget);
                    sendDirZeroStop(drive, a.id2, a.accelMs, a.decelMs, a.motionMode, a.subTarget);
                } else {
                    // Raw deltas, sent as-is; the controller (motion_mode 117)
                    // accumulates them itself.
                    drive.setMotorMotionAllSigned(a.id1, a.accelMs, a.decelMs, a.motionMode, a.subTarget, d1);
                    drive.setMotorMotionAllSigned(a.id2, a.accelMs, a.decelMs, a.motionMode, a.subTarget, d2);
                }
                // --force skips status polling below entirely (no GET
                // traffic at all), so this is the only confirmation a
                // keypress actually sent anything in that mode.
                if (a.force) {
                    std::printf("%8.2f  sent '%c' -> id1 %+.2f  id2 %+.2f\n",
                        elapsedSec, key, d1, d2);
                }
            } else {
                std::printf("(--max-rpm %.1f limit -- key '%c' ignored)\n", a.maxRpm, key);
            }
        } else if (key == 'r' || key == 'R') {
            // === SOFT RESET x2 -- a different command entirely from the
            // delta table above (setReset(), not setMotorMotionAllSigned()).
            // See sendSoftResetBoth() -- also re-enables both wheels
            // afterward, since a reset reboots them back to disabled.
            sendSoftResetBoth(drive, a, w1, w2);
        } else if (key == 'f' || key == 'F') {
            // === BRAKE x2 -- setMotorBrake(id, 0) = brake (verified against
            // hardware: 0 = brake, 1 = drive -- opposite of what the name
            // alone suggests).
            drive.setMotorBrake(a.id1, 0);
            drive.setMotorBrake(a.id2, 0);
            if (a.force) std::printf("%8.2f  sent 'F' -> brake id1=0 id2=0\n", elapsedSec);
        } else if (key == 'g' || key == 'G') {
            // === DRIVE (release brake) x2 -- setMotorBrake(id, 1) = drive.
            drive.setMotorBrake(a.id1, 1);
            drive.setMotorBrake(a.id2, 1);
            if (a.force) std::printf("%8.2f  sent 'G' -> brake id1=1 id2=1\n", elapsedSec);
        } else if (key == 'v' || key == 'V') {
            // === DISABLE x2
            drive.setMotorEnable(a.id1, 0);
            drive.setMotorEnable(a.id2, 0);
            if (a.force) std::printf("%8.2f  sent 'V' -> enable id1=0 id2=0\n", elapsedSec);
        } else if (key == 'b' || key == 'B') {
            // === ENABLE x2
            drive.setMotorEnable(a.id1, 1);
            drive.setMotorEnable(a.id2, 1);
            if (a.force) std::printf("%8.2f  sent 'B' -> enable id1=1 id2=1\n", elapsedSec);
        }

        // --force: no GET traffic at all, not even status polling -- see
        // the file header / README for why. w1/w2 stay at their default
        // (0, invalid) the whole session, so the --max-rpm clamp above can
        // only check each raw delta on its own, not a real running speed.
        // Fault-triggers-stop can't work either with no feedback -- Ctrl+C
        // (or R) is the only way to intervene in this mode.
        if (a.force) {
            continue;
        }

        uint8_t fault1 = 0, fault2 = 0;
        WooDrive::MotorStatus s1{}, s2{};
        const bool ok1f = drive.getFault(a.id1, fault1);
        const bool ok1s = drive.getMotorStatusAll(a.id1, s1);
        const bool ok2f = drive.getFault(a.id2, fault2);
        const bool ok2s = drive.getMotorStatusAll(a.id2, s2);

        if (ok1s) { w1.velocity = s1.velocity; w1.valid = true; }
        if (ok2s) { w2.velocity = s2.velocity; w2.valid = true; }
        if (ok1f) w1.fault = fault1;
        if (ok2f) w2.fault = fault2;

        if (ok1f && ok1s && ok2f && ok2s) {
            printRow(elapsedSec, fault1, s1, fault2, s2);
            if (fault1 != 0 || fault2 != 0) {
                std::printf("Fault reported (id1=%u id2=%u) -- stopping both.\n", fault1, fault2);
                return true;
            }
        } else {
            std::printf("%8.2f  READ FAIL (id1 fault=%s status=%s | id2 fault=%s status=%s)\n",
                elapsedSec, ok1f ? "ok" : "fail", ok1s ? "ok" : "fail",
                ok2f ? "ok" : "fail", ok2s ? "ok" : "fail");
        }
    }
    return false;
}

// After dir=0 the drive still has to decelerate. Applying the brake or
// cutting torque at speed would be abrupt, so wait until both wheels read
// ~0 rpm (up to decel time + 1.5 s). With --force there are no replies, so
// just wait the decel time. A 2nd Ctrl+C skips the wait.
void waitForStandstill(WooDrive& drive, const Args& a)
{
    using Clock = std::chrono::steady_clock;
    if (a.force) {
        std::printf("Waiting %u ms for deceleration (--force: no feedback)... (Ctrl+C again to skip)\n",
                    static_cast<unsigned>(a.decelMs) + 200u);
        const auto end = Clock::now() + std::chrono::milliseconds(a.decelMs + 200);
        while (Clock::now() < end && g_sigints < 2) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        return;
    }

    const auto end = Clock::now() + std::chrono::milliseconds(a.decelMs + 1500);
    while (Clock::now() < end && g_sigints < 2) {
        float v1 = 0.0f, v2 = 0.0f;
        const bool r1 = drive.getVelocityNow(a.id1, v1);
        const bool r2 = drive.getVelocityNow(a.id2, v2);
        if (r1 && r2 && std::fabs(v1) <= kStandstillRpm && std::fabs(v2) <= kStandstillRpm) {
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (g_sigints < 2) {
        std::fprintf(stderr, "WARNING: standstill not confirmed in time -- applying the stop anyway.\n");
    }
}

// Stops BOTH wheels: dir=0, (optionally) wait for standstill, then the
// final action chosen by --stop-mode:
//   brake : setMotorBrake(id, 0)  -- 0 = brake (shorted); torque stays on
//   coast : setMotorEnable(id, 0) -- torque off, free-wheeling
// Only ONE of them is sent: enable=0 and brake=0 are not additive -- the
// drive acts on whichever was written last, so sending both just makes the
// first one meaningless. waitStandstill=false skips the wait (fault /
// startup failure: stop as fast as possible).
void safeStopBoth(WooDrive& drive, const Args& a, bool waitStandstill)
{
    const bool z1 = sendDirZeroStop(drive, a.id1, a.accelMs, a.decelMs, a.motionMode, a.subTarget);
    const bool z2 = sendDirZeroStop(drive, a.id2, a.accelMs, a.decelMs, a.motionMode, a.subTarget);
    if (waitStandstill) waitForStandstill(drive, a);

    const bool coast = (a.stopMode == StopMode::Coast);
    const bool f1 = coast ? drive.setMotorEnable(a.id1, 0) : drive.setMotorBrake(a.id1, 0);
    const bool f2 = coast ? drive.setMotorEnable(a.id2, 0) : drive.setMotorBrake(a.id2, 0);
    const char* what = coast ? "enable=0 (coast)" : "brake=0 (brake)";
    std::printf("Stop sequence -- id1: zero=%s %s=%s | id2: zero=%s %s=%s\n",
        z1 ? "ok" : "FAILED", what, f1 ? "ok" : "FAILED",
        z2 ? "ok" : "FAILED", what, f2 ? "ok" : "FAILED");
    if (!z1 || !z2 || !f1 || !f2) {
        std::fprintf(stderr,
            "WARNING: stop sequence did not fully succeed -- verify both motors "
            "are actually stopped (e.g. with ../read_status) before walking away.\n");
    }
}

}  // namespace

int main(int argc, char** argv)
{
    Args a;
    if (!parseArgs(argc, argv, a)) return 1;

    PosixSerialTransport serial(a.port.c_str(), a.baudrate);
    if (!requireOpen(serial, a.port)) return 1;

    StdClock clock;
    WooDrive drive(serial, clock);
    drive.setTimeout(200);

    std::signal(SIGINT, onSigint);
    printStartupBanner(a);

    if (a.force) {
        std::fprintf(stderr,
            "--force: skipping getId() reachability check and the firmware/watchdog read on "
            "id1=%u/id2=%u -- commanding blind. If a watchdog is enabled in the drives they "
            "will brake on their own whenever no key is pressed for that long.\n", a.id1, a.id2);
    } else {
        if (!requireReachableBoth(drive, a.id1, a.id2)) return 1;
        // Read-only: firmware version (decides the sub-target unit) and the
        // comm watchdog. Neither is ever written by this tool.
        const DriveInfo i1 = readDriveInfo(drive, a.id1);
        const DriveInfo i2 = readDriveInfo(drive, a.id2);
        printDriveInfo("id1", a.id1, i1, a.subTarget);
        printDriveInfo("id2", a.id2, i2, a.subTarget);
        warnIfWatchdogTooSlow(a, i1, i2);
    }

    // === 1) ENABLE BOTH -- enable=1 first, then brake=1 (release)
    if (!drive.setMotorEnable(a.id1, 1) || !drive.setMotorBrake(a.id1, 1)) {
        std::fprintf(stderr, "Failed to enable id1=%u -- nothing was commanded.\n", a.id1);
        return 1;
    }
    if (!drive.setMotorEnable(a.id2, 1) || !drive.setMotorBrake(a.id2, 1)) {
        std::fprintf(stderr, "Failed to enable id2=%u -- stopping both and exiting.\n", a.id2);
        safeStopBoth(drive, a, /*waitStandstill=*/false);
        return 1;
    }

    // === 2) START AT 0 -- dir=0 (the real stop signal, not dir=1/magnitude 0).
    // W/S/A/D/Q/E/Z/C/R inside runDualJogLoop() send the real deltas from
    // here on (see the "=== SET x2" comment there).
    if (!sendDirZeroStop(drive, a.id1, a.accelMs, a.decelMs, a.motionMode, a.subTarget) ||
        !sendDirZeroStop(drive, a.id2, a.accelMs, a.decelMs, a.motionMode, a.subTarget)) {
        std::fprintf(stderr, "Failed to send initial motion command -- stopping.\n");
        safeStopBoth(drive, a, /*waitStandstill=*/false);
        return 1;
    }

    const bool abnormal = runDualJogLoop(drive, a);

    std::printf(abnormal ? "\nStopping (fault or setup failure).\n" : "\nStopping (Ctrl+C).\n");
    // === 3) STOP SEQUENCE -- both wheels. After a fault, don't wait.
    safeStopBoth(drive, a, /*waitStandstill=*/!abnormal);
    return abnormal ? 1 : 0;
}
