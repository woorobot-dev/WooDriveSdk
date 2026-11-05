// playground/ communication test -- interactive keyboard jog control with
// live status feedback.
//
// Drives the motor: W adds +<step> rpm to the target, S subtracts
// <step> rpm, SPACE zeroes the target immediately, Q (or Ctrl+C) stops
// and quits. Every keypress that changes the target sends exactly one
// setMotorMotionAllSigned() call -- same "signed rpm" convention as
// ../velocity_control. Status feedback (fault + WooDrive::MotorStatus)
// prints once per tick the whole time, same as ../read_status.
//
// Reuses core/WooDriveSdk.h as-is -- no protocol framing/CRC logic is
// reimplemented here. Structure/enable/stop sequence copied from
// ../velocity_control/velocity_control.cpp, which itself copies
// dual_motor_node.cpp's onEnable()/finalStop(). Raw single-keypress
// reading uses POSIX <termios.h> -- Linux/macOS only, same platform
// restriction core/'s own PosixSerialTransport already has.
//
// Usage:
//   jog_control <port> <id> [--baud <rate>] [--step <rpm>] [--max-rpm <rpm>]
//               [--rate-hz <n>] [--accel-ms <n>] [--decel-ms <n>]
//               [--sub-target <rpm/s>] [--motion-mode <mode>] [--stop-mode brake|coast]
//
// Aligned with WooDrive firmware V1.1.3: the sub-target of motion mode
// 116/117 is the MAX ACCELERATION in rpm/s (firmware >= 1.1.1), not a
// current limit. Start = enable=1, brake=1 (release), dir=0. Stop = dir=0,
// wait for ~0 rpm, then ONE final action: brake=0 (--stop-mode brake,
// default) or enable=0 (--stop-mode coast) -- sending both is pointless,
// the drive acts on whichever was written last. Firmware version and the
// comm watchdog are READ at startup, never written; the per-tick status
// polling is what keeps an enabled watchdog fed.
//
// Like ../velocity_control, main() is kept to just the sequence of
// steps. Look for the "=== N)" comments for the 3 calls that actually
// touch the motor from main() -- W/S/SPACE inside runJogLoop() are a 4th,
// clearly marked "=== SET" where it happens.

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
constexpr double kDefaultRateHz = 10.0;   // faster than ../read_status's 2Hz -- this is interactive
constexpr uint16_t kDefaultAccelMs = 500;
constexpr uint16_t kDefaultDecelMs = 500;
// Max acceleration in rpm/s (firmware >= 1.1.1; raw unit 0.01 rpm/s). Only a
// cap -- the ramp is shaped by --accel-ms/--decel-ms -- so keep it high. (The
// old default 5.0 meant "5 A" to pre-1.1.1 firmware, but is a crawling
// 5 rpm/s on current firmware.)
constexpr float kDefaultSubTarget = 500.0f;
constexpr float kStandstillRpm = 0.5f;       // |rpm| below this counts as stopped
constexpr uint8_t kDefaultMotionMode = 116;  // 0x74, "Vel Curr Abs" -- see ../velocity_control/README.md
constexpr float kDefaultStep = 5.0f;
constexpr float kDefaultMaxRpm = 200.0f;     // 0 (or negative) disables the clamp -- see --max-rpm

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
        "  %s <port> <id> [--baud <rate>] [--step <rpm>] [--max-rpm <rpm>]\n"
        "              [--rate-hz <n>] [--accel-ms <n>] [--decel-ms <n>]\n"
        "              [--sub-target <rpm/s>] [--motion-mode <mode>] [--stop-mode brake|coast]\n"
        "\n"
        "--sub-target: max acceleration in rpm/s (firmware >= 1.1.1), default %.0f.\n"
        "--motion-mode: velocity family only (0x7_), default 116 (0x74, absolute).\n"
        "--stop-mode: how the run ends, after dir=0 and waiting for ~0 rpm:\n"
        "  brake (default)  brake=0 (shorted/braked)   coast  enable=0 (torque off, free)\n"
        "  Only one is sent -- the drive acts on whichever came last. With a\n"
        "  gravity load prefer brake.\n"
        "\n"
        "Example:\n"
        "  %s /dev/ttyUSB0 1 --baud 1000000\n"
        "\n"
        "Controls (while running):\n"
        "  W      target += step\n"
        "  S      target -= step\n"
        "  SPACE  target = 0 via dir=0 (immediate, stays running)\n"
        "  Q      stop and quit (same as Ctrl+C)\n"
        "\n"
        "Drives the motor -- always ramps to 0 and stops on exit (see --stop-mode).\n",
        argv0, kDefaultSubTarget, argv0);
}

struct Args
{
    std::string port;
    uint8_t id = 0;
    uint32_t baudrate = kDefaultBaudrate;
    float step = kDefaultStep;
    float maxRpm = kDefaultMaxRpm;
    double rateHz = kDefaultRateHz;
    uint16_t accelMs = kDefaultAccelMs;
    uint16_t decelMs = kDefaultDecelMs;
    float subTarget = kDefaultSubTarget;
    uint8_t motionMode = kDefaultMotionMode;
    StopMode stopMode = StopMode::Brake;
};

bool parseArgs(int argc, char** argv, Args& out)
{
    if (argc < 3) {
        printUsage(argv[0]);
        return false;
    }

    out.port = argv[1];
    const int idArg = std::atoi(argv[2]);

    for (int i = 3; i < argc; ++i) {
        if (std::strcmp(argv[i], "--baud") == 0 && i + 1 < argc) {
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
        } else if (std::strcmp(argv[i], "--motion-mode") == 0 && i + 1 < argc) {
            out.motionMode = static_cast<uint8_t>(std::atoi(argv[i + 1])); ++i;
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
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            printUsage(argv[0]);
            return false;
        }
    }

    if (idArg < 1 || idArg > 255) {
        std::fprintf(stderr, "Invalid device ID: %d (must be 1..255)\n", idArg);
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
    // dir=0 only means "stop" in the velocity family (0x7_); in the position
    // family it means "go to the origin", so those modes are refused.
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
    out.id = static_cast<uint8_t>(idArg);
    return true;
}

bool requireOpen(const PosixSerialTransport& serial, const std::string& port)
{
    if (serial.isOpen()) return true;
    std::fprintf(stderr, "Failed to open serial port: %s\n", port.c_str());
    return false;
}

bool requireReachable(WooDrive& drive, uint8_t id)
{
    uint8_t idRead = 0;
    if (drive.getId(id, idRead)) return true;
    std::fprintf(stderr, "No response from ID=%u -- check wiring/ID/baud. Nothing was commanded.\n", id);
    return false;
}

void printStartupBanner(const Args& a)
{
    std::printf(
        "jog_control -- port=%s id=%u baud=%u step=%.2f max_rpm=%s accel=%ums decel=%ums "
        "max_accel=%.2frpm/s motion_mode=%u rate=%.2fHz stop_mode=%s\n",
        a.port.c_str(), a.id, a.baudrate, a.step,
        (a.maxRpm > 0.0f) ? std::to_string(a.maxRpm).c_str() : "off",
        a.accelMs, a.decelMs, a.subTarget, a.motionMode, a.rateHz,
        (a.stopMode == StopMode::Brake) ? "brake" : "coast");
}

// Read-only startup probe: firmware version (decides the sub-target unit)
// and the comm watchdog. Nothing is ever written to the drive's settings.
void printDriveInfo(WooDrive& drive, const Args& a)
{
    uint8_t maj = 0, min = 0, pat = 0;
    uint16_t wd = 0;
    const bool fwOk = drive.getFirmwareVersion(a.id, maj, min, pat);
    const bool wdOk = drive.getCommunicationWatchdog(a.id, wd);
    std::printf("id=%u: ", a.id);
    if (fwOk) std::printf("FW %u.%u.%u", maj, min, pat); else std::printf("FW unreadable");
    if (!wdOk)         std::printf(", watchdog unreadable\n");
    else if (wd == 0)  std::printf(", watchdog OFF\n");
    else               std::printf(", watchdog ON %ums\n", wd);

    if (!fwOk) {
        std::printf("  WARNING: firmware version unknown -- sub-target unit (rpm/s since 1.1.1) unverified.\n");
    } else if (maj < 1 || (maj == 1 && (min < 1 || (min == 1 && pat < 1)))) {
        // Legacy unit: raw 1 = 0.1 rad/s^2, and the SDK sends value*100 as raw.
        std::printf("  WARNING: FW < 1.1.1 -- sub-target is a legacy value (raw 1 = 0.1 rad/s^2), so "
                    "%.2f means about %.0f rpm/s here.\n", a.subTarget,
                    a.subTarget * 10.0f * 60.0f / 6.2831853f);
    }
    if (wdOk && wd != 0) {
        const double tickMs = 1000.0 / a.rateHz;
        std::printf("  Watchdog is ON: status polling every %.0f ms keeps it fed. If it trips the drive "
                    "brakes (brake=0); to resume restart this tool.\n", tickMs);
        if (tickMs * 3.0 > wd) {
            std::printf("  WARNING: polling interval %.0f ms is more than 1/3 of the watchdog -- "
                        "use --rate-hz %.1f or higher.\n", tickMs, 3000.0 / wd);
        }
    }
}

// dir=0 (DIR_ZERO) is the protocol's real stop signal. Note that
// setMotorMotionAllSigned(..., 0.0f) can NOT produce it (exact 0 is treated
// as the CCW branch -> dir=1/magnitude 0), so go through the unsigned
// setMotorMotionAll() with dir passed explicitly.
bool sendDirZeroStop(WooDrive& drive, const Args& a)
{
    return drive.setMotorMotionAll(a.id, a.accelMs, a.decelMs, a.motionMode, a.subTarget, 0.0f, /*dir=*/0);
}

void printHeader()
{
    std::printf("%8s %8s %6s %12s %10s %8s %8s %8s %8s %8s\n",
        "t(s)", "target", "fault", "position", "velocity", "iqA", "idA",
        "busA", "busV", "tempC");
}

void printRow(double elapsedSec, float target, uint8_t fault, const WooDrive::MotorStatus& s)
{
    std::printf("%8.2f %8.2f %6u %12.2f %10.2f %8.3f %8.3f %8.3f %8.2f %8.2f\n",
        elapsedSec, target, static_cast<unsigned>(fault),
        s.position, s.velocity, s.iqCurrent, s.idCurrent, s.busCurrent,
        s.busVoltage, s.temperature);
}

// maxAbs <= 0 disables the clamp (matches ../velocity_control's --max-rpm-less
// design, just made explicit here since jog control can otherwise run away
// with repeated W presses).
float clampToMax(float value, float maxAbs)
{
    if (maxAbs <= 0.0f) return value;
    if (value > maxAbs) return maxAbs;
    if (value < -maxAbs) return -maxAbs;
    return value;
}

// --- raw terminal mode: read single keys without waiting for Enter, and
// without echoing them to the screen. Restored on destruction no matter
// how runJogLoop() returns (break, early return, fault, ...).
class RawModeGuard
{
public:
    RawModeGuard()
    {
        if (!isatty(STDIN_FILENO)) return;  // e.g. stdin redirected from a file -- leave it alone
        if (tcgetattr(STDIN_FILENO, &orig_) != 0) return;
        saved_ = true;
        struct termios raw = orig_;
        raw.c_lflag &= ~(ICANON | ECHO);  // no line buffering, no local echo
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

// Waits up to timeoutMs for a keypress; returns the key, or 0 if none
// arrived. This IS the loop's sleep -- select() blocks the thread (no
// busy-wait) for up to timeoutMs either way.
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

// Interactive W/S/SPACE/Q loop. Returns true if it stopped abnormally
// (fault, or raw mode couldn't be set up) -- main() treats that as an
// error exit code, same as ../velocity_control's `faulted`.
bool runJogLoop(WooDrive& drive, const Args& a)
{
    RawModeGuard raw;
    if (!raw.ok()) {
        std::fprintf(stderr,
            "Failed to set stdin to raw mode (not a terminal?) -- W/S/SPACE/Q won't work. "
            "Use Ctrl+C to stop.\n");
        return true;
    }

    float targetRpm = 0.0f;
    const int tickMs = static_cast<int>(1000.0 / a.rateHz);
    const auto startTime = std::chrono::steady_clock::now();

    std::printf("Controls: W=+%.1f  S=-%.1f  SPACE=zero  Q/Ctrl+C=stop & quit\n", a.step, a.step);
    printHeader();

    while (!g_stop) {
        const char key = readKeyWithTimeout(tickMs);

        bool changed = false;
        bool zeroKey = false;
        if (key == 'w' || key == 'W') {
            targetRpm = clampToMax(targetRpm + a.step, a.maxRpm);
            changed = true;
        } else if (key == 's' || key == 'S') {
            targetRpm = clampToMax(targetRpm - a.step, a.maxRpm);
            changed = true;
        } else if (key == ' ') {
            targetRpm = 0.0f;
            changed = true;
            zeroKey = true;
        } else if (key == 'q' || key == 'Q') {
            g_stop = true;
        }

        if (changed) {
            // === SET -- the only place in this loop that commands a new
            // speed. Fires once per W/S/SPACE press, not every tick.
            // SPACE sends dir=0 (the real stop); W/S send the signed target.
            if (zeroKey) sendDirZeroStop(drive, a);
            else drive.setMotorMotionAllSigned(a.id, a.accelMs, a.decelMs, a.motionMode, a.subTarget, targetRpm);
        }

        const double elapsedSec = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - startTime).count();

        uint8_t fault = 0;
        WooDrive::MotorStatus status{};
        const bool okFault = drive.getFault(a.id, fault);
        const bool okStatus = drive.getMotorStatusAll(a.id, status);

        if (okFault && okStatus) {
            printRow(elapsedSec, targetRpm, fault, status);
            if (fault != 0) {
                std::printf("Fault code %u reported -- stopping.\n", static_cast<unsigned>(fault));
                return true;
            }
        } else {
            std::printf("%8.2f  READ FAIL (getFault=%s getMotorStatusAll=%s)\n",
                elapsedSec, okFault ? "ok" : "fail", okStatus ? "ok" : "fail");
        }
    }
    return false;
}

// After dir=0 the drive still has to decelerate: wait until it reads ~0 rpm
// (up to decel time + 1.5 s) before the final brake / torque-off. A 2nd
// Ctrl+C skips the wait.
void waitForStandstill(WooDrive& drive, const Args& a)
{
    using Clock = std::chrono::steady_clock;
    const auto end = Clock::now() + std::chrono::milliseconds(a.decelMs + 1500);
    while (Clock::now() < end && g_sigints < 2) {
        float v = 0.0f;
        if (drive.getVelocityNow(a.id, v) && std::fabs(v) <= kStandstillRpm) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (g_sigints < 2) {
        std::fprintf(stderr, "WARNING: standstill not confirmed in time -- applying the stop anyway.\n");
    }
}

// dir=0, (optionally) wait for standstill, then ONE final action:
//   brake : setMotorBrake(id, 0)  -- 0 = brake (shorted); torque stays on
//   coast : setMotorEnable(id, 0) -- torque off, free-wheeling
// waitStandstill=false (fault / startup failure) stops as fast as possible.
void safeStop(WooDrive& drive, const Args& a, bool waitStandstill)
{
    const bool okZero = sendDirZeroStop(drive, a);
    if (waitStandstill) waitForStandstill(drive, a);
    const bool coast = (a.stopMode == StopMode::Coast);
    const bool okFinal = coast ? drive.setMotorEnable(a.id, 0) : drive.setMotorBrake(a.id, 0);
    std::printf("Stop sequence: dir=0 %s, %s %s\n", okZero ? "ok" : "FAILED",
        coast ? "enable=0 (coast)" : "brake=0 (brake)", okFinal ? "ok" : "FAILED");
    if (!okZero || !okFinal) {
        std::fprintf(stderr,
            "WARNING: stop sequence did not fully succeed -- verify the motor "
            "is actually stopped (e.g. with ../read_status) before walking away.\n");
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

    if (!requireReachable(drive, a.id)) return 1;

    std::signal(SIGINT, onSigint);
    printStartupBanner(a);
    printDriveInfo(drive, a);

    // === 1) ENABLE -- enable=1 first, then brake=1 (release).
    if (!drive.setMotorEnable(a.id, 1) || !drive.setMotorBrake(a.id, 1)) {
        std::fprintf(stderr, "Failed to enable ID=%u -- nothing was commanded.\n", a.id);
        return 1;
    }

    // === 2) START AT 0 RPM -- W/S/SPACE inside runJogLoop() send the real
    // targets from here on (see the "=== SET" comment in runJogLoop()).
    if (!sendDirZeroStop(drive, a)) {
        std::fprintf(stderr, "Failed to send initial motion command -- stopping.\n");
        safeStop(drive, a, /*waitStandstill=*/false);
        return 1;
    }

    const bool abnormal = runJogLoop(drive, a);

    std::printf(abnormal ? "\nStopping (fault or setup failure).\n" : "\nStopping (Q/Ctrl+C).\n");
    // === 3) STOP SEQUENCE
    safeStop(drive, a, /*waitStandstill=*/!abnormal);
    return abnormal ? 1 : 0;
}
