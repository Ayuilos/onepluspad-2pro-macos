// SPDX-License-Identifier: BSD-2-Clause-Patent
// The fixed refresh contract of NativeGopDisplay: the numbers the driver gives macOS 27.3 for the panel's one rate, so that every
// interface WindowServer reads tells the same rate.
//   - the timing element (TimingElements, raw +56 = Hz << 16): QuartzCore's mode refresh, CGDisplayModeGetRefreshRate;
//   - IOMobileFramebufferLegacy::get_timing_attributes_gated (27.3 vtable slot 423): the family's own one returns 1/60 s whatever the
//     mode (min interval 0x04444444 in 32.32 seconds, max the same or 1/24 s); its setDisplayRefreshProperties() publishes what the
//     slot returns as the registry dictionary IOMFBDisplayRefresh, whose displayMinRefreshInterval QuartzCore's
//     AppleDisplay::update_display_limits stores (+0x7a08) solely as AppleInternalDisplay::heartbeat_rate()'s pre-mode fallback
//     (current_mode == -1); once a TimingElements mode is active, heartbeat_rate() and IOMFBDisplay::{hardware_,}refresh_rate()
//     compute 65536.0 / mode_refresh_16_16 directly from the active mode;
//   - the VBL tick, on absolute deadlines one period apart (a relative re-arm drifts by the work loop's latency every tick).
// Portable (no kernel headers): NativeGopDisplay.cpp is the kernel side, tests/gop_host.cpp the host test.
#pragma once
#include <stdint.h>

namespace goprefresh {

// IOMFB::RefreshTimingAttributes as 27.3's IOMobileFramebufferLegacy::get_timing_attributes_gated (0xfffffe000ac32880) fills it:
// six 64-bit words, pairs of (32.32 fixed-point seconds, mach absolute time): the minimum interval, the maximum, the step.
enum : unsigned { kMinFixed, kMinAbs, kMaxFixed, kMaxAbs, kStepFixed, kStepAbs, kWords };

// One period in 32.32 seconds, rounded down as the family's constants are (60 Hz: 0x04444444, 24 Hz: 0x0aaaaaaa).
constexpr uint64_t periodFixed(uint32_t hz) { return hz ? (uint64_t(1) << 32) / hz : 0; }
// One period in nanoseconds (the family converts 1/60 s as 16666666 ns).
constexpr uint64_t periodNs(uint32_t hz) { return hz ? 1000000000ull / hz : 0; }

// A fixed rate: minimum = maximum = one period, no step (no adaptive sync, no ProMotion range: the panel's mode is fixed).
// nsToAbs converts nanoseconds to mach absolute time. False for a rate outside 30..240 (the driver's accepted range).
template <class NsToAbs> bool fixedAttributes(uint32_t hz, NsToAbs nsToAbs, uint64_t words[kWords])
{
    if (hz < 30 || hz > 240)
        return false;
    const uint64_t fixed = periodFixed(hz), abs = nsToAbs(periodNs(hz));
    words[kMinFixed] = fixed;
    words[kMinAbs] = abs;
    words[kMaxFixed] = fixed;
    words[kMaxAbs] = abs;
    words[kStepFixed] = 0;
    words[kStepAbs] = 0;
    return true;
}

// Refresh range [minHz, maxHz] with stepNs granularity (1 horizontal line period of the active mode family, or 0).
// Minimum interval corresponds to maxHz; maximum interval corresponds to minHz (IOMFB::RefreshTimingAttributes).
template <class NsToAbs>
bool rangeAttributes(uint32_t minHz, uint32_t maxHz, uint64_t stepNs, NsToAbs nsToAbs, uint64_t words[kWords])
{
    if (minHz < 24 || maxHz < minHz || maxHz > 240)
        return false;
    words[kMinFixed] = periodFixed(maxHz);
    words[kMinAbs] = nsToAbs(periodNs(maxHz));
    words[kMaxFixed] = periodFixed(minHz);
    words[kMaxAbs] = nsToAbs(periodNs(minHz));
    words[kStepFixed] = stepNs ? ((stepNs << 32) / 1000000000ull) : 0;
    words[kStepAbs] = stepNs ? nsToAbs(stepNs) : 0;
    return true;
}

// Content-driven variable refresh rate policy (issue #498 step 3, design issue #545 §3, DpuHw.h kModes).
constexpr uint32_t kVrrMinHz = 30u;
constexpr uint64_t kVrrIdleTimeoutNs = 2000000000ull;           // #498: static desktop drops to range floor after 2 s
constexpr uint64_t kVrrTouchHoldNs = 10ull * periodNs(25u);     // 400 ms ceiling hold across touch/cursor interaction
// Derived from GopRefresh.h periodNs(24u): 250 ms = 6 frames at 24 fps floor (wakes on frame 2, ignores 1/min ticks).
constexpr uint64_t kVrrIsolatedWakeWindowNs = 6ull * periodNs(24u);
constexpr unsigned kVrrCadenceWindow = 8u;

constexpr uint32_t vtotalForRate(uint32_t ceilingHz, uint32_t baseVtotal, uint32_t targetHz,
                                 uint32_t minHz = kVrrMinHz, bool allowOddVtotal = true)
{
    if (!ceilingHz || !baseVtotal || !targetHz || targetHz >= ceilingHz)
        return baseVtotal;
    const uint64_t linesPerSec = uint64_t(baseVtotal) * ceilingHz;
    for (uint32_t mult = 1u;; ++mult) {
        const uint64_t hz = uint64_t(targetHz) * mult;
        if (hz >= ceilingHz)
            break;
        if (hz < minHz)
            continue;
        if (linesPerSec % hz != 0)
            continue;
        const uint64_t vt = linesPerSec / hz;
        if (!allowOddVtotal && (vt & 1ull) != 0)
            continue;
        if (vt >= baseVtotal && vt <= 0x10000ull)
            return static_cast<uint32_t>(vt);
    }
    return baseVtotal;
}

enum class VrrState : uint8_t { ActiveCeiling = 0, VideoLocked = 1, IdleMin = 2 };

enum class VtotalDispatch : uint8_t { Noop = 0, Enqueue = 1, QueryThenDecide = 2 };

// Reconciles asynchronous VFP transitions with Sm8750Dpu's ticket counter so failed or dropped async requests
// (e.g. during transient panel pause or latch refusal) never wedge the display at a stale refresh rate.
struct VtotalRequestTracker {
    uint32_t inFlightVtotal = 0u;
    uint64_t inFlightTicket = 0ull;
    uint64_t inFlightSentNs = 0ull;

    // Derived from GopRefresh.h periodNs(60u) (one 60 Hz frame, ~16.67 ms) and Linux
    // drivers/gpu/drm/msm/disp/dpu1/dpu_encoder_phys.h KICKOFF_TIMEOUT_MS (84 ms < periodNs(10u) = 100 ms).
    static constexpr uint64_t kRecheckAfterNs = periodNs(60u);
    static constexpr uint64_t kStaleTimeoutNs = periodNs(10u);

    constexpr void reset()
    {
        inFlightVtotal = 0u;
        inFlightTicket = 0ull;
        inFlightSentNs = 0ull;
    }

    constexpr void observeActive(uint32_t hwActiveVt)
    {
        if (hwActiveVt && inFlightTicket && hwActiveVt == inFlightVtotal)
            reset();
    }

    constexpr void reconcileQuery(uint32_t hwActiveVt, uint64_t doneSeq)
    {
        if (inFlightTicket && int64_t(doneSeq - inFlightTicket) >= 0)
            reset();
        else
            observeActive(hwActiveVt);
    }

    constexpr void recordEnqueued(uint32_t vt, uint64_t ticket, uint64_t nowNs)
    {
        if (ticket) {
            inFlightVtotal = vt;
            inFlightTicket = ticket;
            inFlightSentNs = nowNs;
        } else {
            reset();
        }
    }

    constexpr VtotalDispatch evaluate(uint32_t wantVt, uint32_t hwActiveVt, uint64_t nowNs)
    {
        if (!wantVt)
            return VtotalDispatch::Noop;
        observeActive(hwActiveVt);
        if (!inFlightTicket)
            return wantVt != hwActiveVt ? VtotalDispatch::Enqueue : VtotalDispatch::Noop;
        if (wantVt != inFlightVtotal)
            return VtotalDispatch::Enqueue;
        if (nowNs >= inFlightSentNs && nowNs - inFlightSentNs < kRecheckAfterNs)
            return VtotalDispatch::Noop;
        if (nowNs >= inFlightSentNs && nowNs - inFlightSentNs >= kStaleTimeoutNs) {
            reset();
            return wantVt != hwActiveVt ? VtotalDispatch::Enqueue : VtotalDispatch::Noop;
        }
        return VtotalDispatch::QueryThenDecide;
    }
};

struct VrrController {
    uint32_t ceilingHz = 120u;
    uint32_t minHz = kVrrMinHz;
    uint32_t baseVtotal = 2658u;
    uint32_t minVtotal = 10632u;
    bool allowOddVtotal = true;

    VrrState state = VrrState::ActiveCeiling;
    uint32_t targetVtotal = 2658u;
    uint32_t lockedFps = 0u;
    uint64_t lockedIdealNs = 0ull;
    bool lockedTimed = false;

    uint64_t lastAnySwapNs = 0ull;
    uint64_t prevBaseSwapNs = 0ull;
    uint64_t prevRequestedNs = 0ull;
    uint64_t lastTimedSwapWallNs = 0ull;
    uint64_t touchBoostUntilNs = 0ull;
    uint64_t cursorBoostUntilNs = 0ull;

    uint64_t intervals[kVrrCadenceWindow] = {};
    unsigned sampleCount = 0u;
    unsigned sampleHead = 0u;
    uint64_t outlierDtNs = 0ull;
    unsigned outlierCount = 0u;
    uint8_t untimedStreak = 0u;

    static constexpr unsigned kVrrUnlockOutliers = 4u;
    static constexpr uint8_t kVrrMaxUntimedStraysLocked = 8u;
    static constexpr uint8_t kVrrMaxUntimedStraysLocking = 4u;
    // Derived from GopRefresh.h periodNs(4u): 250 ms gap resets stale requested-time delta and exits VideoLocked.
    static constexpr uint64_t kVrrMaxVideoGapNs = periodNs(4u);

    static constexpr uint64_t absDiff(uint64_t a, uint64_t b) { return a >= b ? (a - b) : (b - a); }

    constexpr void clearCadence()
    {
        sampleCount = 0u;
        sampleHead = 0u;
        outlierDtNs = 0ull;
        outlierCount = 0u;
        untimedStreak = 0u;
    }

    constexpr void configure(uint32_t newCeilingHz, uint32_t newBaseVtotal, uint32_t newMinHz = kVrrMinHz,
                             bool oddVtotalOk = true)
    {
        ceilingHz = newCeilingHz ? newCeilingHz : 60u;
        minHz = (newMinHz >= 24u && newMinHz <= ceilingHz) ? newMinHz : ceilingHz;
        baseVtotal = newBaseVtotal ? newBaseVtotal : 2480u;
        allowOddVtotal = oddVtotalOk;
        minVtotal = vtotalForRate(ceilingHz, baseVtotal, minHz, minHz, allowOddVtotal);
        state = VrrState::ActiveCeiling;
        targetVtotal = baseVtotal;
        lockedFps = 0u;
        lockedIdealNs = 0ull;
        lockedTimed = false;
        lastAnySwapNs = 0ull;
        prevBaseSwapNs = 0ull;
        prevRequestedNs = 0ull;
        lastTimedSwapWallNs = 0ull;
        touchBoostUntilNs = 0ull;
        cursorBoostUntilNs = 0ull;
        clearCadence();
    }

    constexpr uint32_t enterCeiling()
    {
        state = VrrState::ActiveCeiling;
        targetVtotal = baseVtotal;
        lockedFps = 0u;
        lockedIdealNs = 0ull;
        lockedTimed = false;
        clearCadence();
        return targetVtotal;
    }

    constexpr uint32_t onTouchBoost(uint64_t nowNs, uint64_t untilNs = 0ull)
    {
        const uint64_t hold = untilNs > nowNs ? untilNs : (nowNs + kVrrTouchHoldNs);
        if (hold > touchBoostUntilNs)
            touchBoostUntilNs = hold;
        if (nowNs > lastAnySwapNs)
            lastAnySwapNs = nowNs;
        return enterCeiling();
    }

    constexpr uint32_t onCursorSwap(uint64_t nowNs)
    {
        lastAnySwapNs = nowNs;
        const uint64_t hold = nowNs + kVrrTouchHoldNs;
        if (hold > cursorBoostUntilNs)
            cursorBoostUntilNs = hold;
        return enterCeiling();
    }

    constexpr void pushInterval(uint64_t dtNs)
    {
        intervals[sampleHead] = dtNs;
        sampleHead = (sampleHead + 1u) % kVrrCadenceWindow;
        if (sampleCount < kVrrCadenceWindow)
            ++sampleCount;
    }

    constexpr bool matchWindow(uint64_t idealNs, uint64_t meanTolNs, uint64_t activeScanPeriodNs) const
    {
        if (sampleCount < kVrrCadenceWindow)
            return false;
        const uint64_t pulldown = activeScanPeriodNs < idealNs ? activeScanPeriodNs : 0ull;
        const uint64_t sampleTol = pulldown + 3000000ull;
        uint64_t sum = 0ull;
        for (unsigned i = 0u; i < kVrrCadenceWindow; ++i) {
            const uint64_t dt = intervals[i];
            if (dt < 10000000ull || absDiff(dt, idealNs) > sampleTol)
                return false;
            sum += dt;
        }
        const uint64_t mean = (sum + kVrrCadenceWindow / 2u) / kVrrCadenceWindow;
        return absDiff(mean, idealNs) <= meanTolNs;
    }

    constexpr uint32_t onBaseSwap(uint64_t nowNs, uint64_t requestedNs, uint64_t activeScanPeriodNs,
                                  uint32_t hwActiveVtotal = 0u)
    {
        const uint64_t dtWall = (prevBaseSwapNs && nowNs > prevBaseSwapNs) ? (nowNs - prevBaseSwapNs) : 0ull;
        const uint64_t dtTimedWall =
            (lastTimedSwapWallNs && nowNs > lastTimedSwapWallNs) ? (nowNs - lastTimedSwapWallNs) : 0ull;
        if (lastTimedSwapWallNs && dtTimedWall > kVrrMaxVideoGapNs) {
            prevRequestedNs = 0ull;
            lastTimedSwapWallNs = 0ull;
        }
        const uint64_t dtReq = (requestedNs && prevRequestedNs && requestedNs > prevRequestedNs)
                                   ? (requestedNs - prevRequestedNs)
                                   : 0ull;
        prevBaseSwapNs = nowNs;
        if (requestedNs) {
            lastTimedSwapWallNs = nowNs;
            untimedStreak = 0u;
            if (!prevRequestedNs || requestedNs > prevRequestedNs ||
                prevRequestedNs - requestedNs > kVrrMaxVideoGapNs)
                prevRequestedNs = requestedNs;
        }
        lastAnySwapNs = nowNs;

        const bool boosted = nowNs < touchBoostUntilNs || nowNs < cursorBoostUntilNs;
        if (state == VrrState::IdleMin) {
            if (boosted)
                return enterCeiling();
            // Absorb isolated single swaps (e.g. once-per-minute menu-bar clock ticks) while static at minHz.
            if (!dtWall || dtWall > kVrrIsolatedWakeWindowNs)
                return targetVtotal;
            return enterCeiling();
        }

        const bool useTimed = (dtReq >= 2000000ull && dtReq <= 100000000ull && dtTimedWall <= 120000000ull);
        const uint64_t dtNs = useTimed ? dtReq : dtWall;

        if (state == VrrState::VideoLocked) {
            if (boosted)
                return enterCeiling();
            if (lockedTimed && !requestedNs) {
                if (!lastTimedSwapWallNs || ++untimedStreak >= kVrrMaxUntimedStraysLocked)
                    return enterCeiling();
                return targetVtotal;
            }
            const uint64_t checkDt = lockedTimed ? dtReq : dtNs;
            if (!checkDt || checkDt > kVrrMaxVideoGapNs)
                return enterCeiling();
            if (absDiff(checkDt, lockedIdealNs) <= 6000000ull) {
                outlierCount = 0u;
                outlierDtNs = 0ull;
                return targetVtotal;
            }
            // One late frame (> lockedIdealNs + 6 ms) + immediate catch-up frame whose pair sum matches 2 * lockedIdealNs.
            if (outlierCount == 1u && outlierDtNs > lockedIdealNs + 6000000ull &&
                absDiff(outlierDtNs + checkDt, 2ull * lockedIdealNs) <= 6000000ull) {
                outlierCount = 0u;
                outlierDtNs = 0ull;
                return targetVtotal;
            }
            ++outlierCount;
            outlierDtNs = checkDt;
            if (outlierCount >= kVrrUnlockOutliers)
                return enterCeiling();
            return targetVtotal;
        }

        // ActiveCeiling
        if (boosted) {
            clearCadence();
            return targetVtotal;
        }
        if (!requestedNs && prevRequestedNs && lastTimedSwapWallNs) {
            if (++untimedStreak < kVrrMaxUntimedStraysLocking)
                return targetVtotal;
            prevRequestedNs = 0ull;
            lastTimedSwapWallNs = 0ull;
            clearCadence();
        }
        // Do not accumulate cadence intervals until the hardware panel has actually latched baseVtotal:
        // while still stretched (e.g. 30 Hz), WindowServer VSYNC-throttles 60+ fps content to the stretched rate.
        if (hwActiveVtotal && hwActiveVtotal != baseVtotal) {
            clearCadence();
            return targetVtotal;
        }
        if (!dtNs || dtNs > 100000000ull) {
            clearCadence();
            return targetVtotal;
        }
        pushInterval(dtNs);
        if (sampleCount < kVrrCadenceWindow)
            return targetVtotal;

        struct Candidate { uint32_t fps; uint64_t idealNs; uint64_t meanTolNs; };
        constexpr Candidate kCandidates[3] = {
            {60u, 16666667ull, 1000000ull},
            {30u, 33333333ull, 1600000ull},
            {24u, 41666667ull, 2000000ull},
        };
        for (const Candidate &c : kCandidates) {
            if (matchWindow(c.idealNs, c.meanTolNs, activeScanPeriodNs)) {
                const uint32_t vt = vtotalForRate(ceilingHz, baseVtotal, c.fps, minHz, allowOddVtotal);
                state = VrrState::VideoLocked;
                targetVtotal = vt;
                lockedFps = c.fps;
                lockedIdealNs = c.idealNs;
                lockedTimed = (prevRequestedNs != 0ull && lastTimedSwapWallNs != 0ull);
                outlierCount = 0u;
                outlierDtNs = 0ull;
                untimedStreak = 0u;
                return targetVtotal;
            }
        }
        return targetVtotal;
    }

    constexpr uint32_t onIdleTimeout(uint64_t nowNs)
    {
        if (nowNs < touchBoostUntilNs || nowNs < cursorBoostUntilNs)
            return targetVtotal;
        if (lastAnySwapNs && (nowNs < lastAnySwapNs || nowNs - lastAnySwapNs < kVrrIdleTimeoutNs))
            return targetVtotal;
        state = VrrState::IdleMin;
        targetVtotal = minVtotal;
        lockedFps = 0u;
        lockedIdealNs = 0ull;
        clearCadence();
        return targetVtotal;
    }
};

// The VBL tick's next absolute deadline. due: the current one (0: none armed), now, period (all mach absolute time).
//   - none armed: one period from now;
//   - one still ahead (a swap submitted mid-period calls swap_begin_gated, which re-arms): kept, the phase does not move;
//   - one passed (the tick fired, or the work loop was late): the next on the same grid after now, skipping the missed ones (no
//     burst of catch-up ticks); more than 8 periods behind (a stop, a long stall): a fresh grid from now.
constexpr uint64_t nextDeadline(uint64_t due, uint64_t now, uint64_t period)
{
    if (!period)
        return now;
    if (!due || (now > due && now - due > 8 * period))
        return now + period;
    if (due > now)
        return due;
    return due + ((now - due) / period + 1) * period;
}

enum class VblSource : uint8_t { Stopped = 0, HardwareVsync = 1, SoftwareTimer = 2 };

struct VblDecision {
    VblSource source = VblSource::Stopped;
    bool armSoftTimer = false;
    bool keepHwVsync = false;
    bool idleStopped = false;
    bool darkStopped = false;
};

// Decide whether VBL ticks come from Sm8750Dpu's INTF1 vsync interrupt or fall back to the software timer.
// When hwIrqLive is true, the software timer never runs; otherwise
// the existing idle/dark software timer rules apply while preserving active VSync clients or held timed swaps.
constexpr VblDecision chooseVblSource(bool hwIrqLive, bool panelOff, bool idleStop, bool darkStop, unsigned refreshLeft, bool unfinished,
                                      bool waiting, bool queued, bool recentActivity,
                                      bool vsyncClients = false, bool timedHeld = false)
{
    VblDecision d;
    if (panelOff) {
        if (darkStop && !refreshLeft && !unfinished && !waiting && !queued) {
            d.source = VblSource::Stopped;
            d.darkStopped = true;
            return d;
        }
    }
    if (hwIrqLive && !panelOff) {
        d.keepHwVsync = queued || waiting || refreshLeft != 0 || unfinished || recentActivity || vsyncClients || timedHeld;
        d.source = d.keepHwVsync ? VblSource::HardwareVsync : VblSource::Stopped;
        d.idleStopped = !d.keepHwVsync;
        return d;
    }
    if (idleStop && !refreshLeft && !unfinished && !vsyncClients && !timedHeld && (waiting || !queued)) {
        d.source = VblSource::Stopped;
        d.idleStopped = true;
        return d;
    }
    if (darkStop && panelOff && !refreshLeft && !unfinished && !waiting && !queued) {
        d.source = VblSource::Stopped;
        d.darkStopped = true;
        return d;
    }
    d.source = VblSource::SoftwareTimer;
    d.armSoftTimer = true;
    return d;
}

// Compute the GPU fence deadline (mach absolute time) for a frame programmed at `nowAbs` so it catches the
// next hardware vsync grid tick, minus `marginAbs` for flip/flush overhead.
constexpr uint64_t fenceDeadlineAbs(uint64_t nowAbs, uint64_t lastVsyncAbs, uint64_t periodAbs, uint64_t marginAbs)
{
    if (!periodAbs)
        return nowAbs;
    uint64_t targetVsync = 0;
    if (lastVsyncAbs && nowAbs >= lastVsyncAbs && nowAbs - lastVsyncAbs <= 120 * periodAbs) {
        targetVsync = lastVsyncAbs + ((nowAbs - lastVsyncAbs) / periodAbs + 1) * periodAbs;
    } else {
        targetVsync = nowAbs + periodAbs;
    }
    return targetVsync > marginAbs ? targetVsync - marginAbs : 0;
}

// Track true panel VBlank period across a 64-frame span so intermediate interrupt latencies cancel out,
// smoothing successive spans with a 3:1 exponential moving average.
struct VblankPeriodTracker {
    static constexpr uint32_t kCalibrationWindow = 64;
    uint64_t windowStart = 0;
    uint64_t lastEdge = 0;
    uint32_t steps = 0;
    uint64_t periodAbs = 0;

    constexpr void breakRun()
    {
        windowStart = 0;
        lastEdge = 0;
        steps = 0;
    }

    constexpr void reset()
    {
        breakRun();
        periodAbs = 0;
    }

    constexpr bool record(uint64_t edgeAbs, uint64_t nominalAbs)
    {
        if (!nominalAbs || !edgeAbs) {
            breakRun();
            return false;
        }
        if (!lastEdge || edgeAbs <= lastEdge) {
            lastEdge = edgeAbs;
            windowStart = edgeAbs;
            steps = 0;
            return false;
        }
        const uint64_t delta = edgeAbs - lastEdge;
        if (delta < nominalAbs - nominalAbs / 8 || delta > nominalAbs + nominalAbs / 8) {
            lastEdge = edgeAbs;
            windowStart = edgeAbs;
            steps = 0;
            return false;
        }
        lastEdge = edgeAbs;
        if (++steps < kCalibrationWindow)
            return false;
        const uint64_t spanAvg = (edgeAbs - windowStart + kCalibrationWindow / 2) / kCalibrationWindow;
        periodAbs = periodAbs ? (periodAbs * 3 + spanAvg + 2) / 4 : spanAvg;
        windowStart = edgeAbs;
        steps = 0;
        return true;
    }

    constexpr uint64_t effective(uint64_t nominalAbs) const { return periodAbs ? periodAbs : nominalAbs; }
    constexpr bool calibrated() const { return periodAbs != 0; }
};

enum class PresentVerdict : uint8_t {
    Due = 0,
    DueUnphased = 1,
    EscapeLatchup = 2,
    HoldUntilEdge = 3,
    HoldForPhase = 4,
};

constexpr bool presentReady(PresentVerdict v)
{
    return v == PresentVerdict::Due || v == PresentVerdict::DueUnphased || v == PresentVerdict::EscapeLatchup;
}

struct PresentQuery {
    uint64_t nowAbs = 0;
    uint64_t nowCont = 0;
    uint64_t anchorAbs = 0;
    uint64_t periodAbs = 0;
    uint64_t horizonAbs = 0;
    uint64_t acceptedCont = 0;
    bool calibrated = false;
};

// Decide whether a swap's requested presentation timestamp is due for the upcoming VBlank edge.
// Defers explicit future targets (e.g. 60 fps video) while releasing 2-frame latch-up stamps early.
constexpr PresentVerdict evaluatePresent(uint64_t requestedCont, const PresentQuery &q)
{
    if (!requestedCont || !q.periodAbs || q.nowCont < q.nowAbs)
        return PresentVerdict::Due;
    const uint64_t sleepDelta = q.nowCont - q.nowAbs;
    if (requestedCont <= sleepDelta)
        return PresentVerdict::Due;
    const uint64_t targetAbs = requestedCont - sleepDelta;
    if (targetAbs <= q.nowAbs + q.periodAbs / 2 || targetAbs - q.nowAbs > q.horizonAbs)
        return PresentVerdict::Due;
    const uint64_t acceptedAbs = q.acceptedCont > sleepDelta ? (q.acceptedCont - sleepDelta) : 0;
    const bool singleFrame = acceptedAbs != 0 && targetAbs <= acceptedAbs + q.periodAbs + q.periodAbs / 16;

    constexpr uint64_t kMaxCalibratedAge = 120;
    constexpr uint64_t kMaxRawAge = 16;
    const uint64_t anchor = q.anchorAbs > q.nowAbs ? q.nowAbs : q.anchorAbs;
    const uint64_t elapsed = anchor ? (q.nowAbs - anchor) : 0;
    const uint64_t age = elapsed / q.periodAbs;
    if (!anchor || age >= (q.calibrated ? kMaxCalibratedAge : kMaxRawAge))
        return singleFrame ? PresentVerdict::DueUnphased : PresentVerdict::HoldForPhase;

    uint64_t nextEdge = anchor + q.periodAbs;
    if (age > 0) {
        const uint64_t grid = anchor + ((elapsed + q.periodAbs / 2) / q.periodAbs) * q.periodAbs;
        const uint64_t gap = grid > q.nowAbs ? (grid - q.nowAbs) : (q.nowAbs - grid);
        const uint64_t drift = age * (q.calibrated ? (q.periodAbs / 4096) : (q.periodAbs / 512));
        if (gap <= drift)
            return singleFrame ? PresentVerdict::DueUnphased : PresentVerdict::HoldForPhase;
        nextEdge = grid > q.nowAbs ? grid : (grid + q.periodAbs);
    }
    if (targetAbs <= nextEdge + q.periodAbs / 2)
        return PresentVerdict::Due;
    if (age <= 2 && targetAbs > nextEdge + (q.periodAbs * 3) / 4 && targetAbs < nextEdge + q.periodAbs - q.periodAbs / 16)
        return PresentVerdict::EscapeLatchup;
    return PresentVerdict::HoldUntilEdge;
}

// Pack swap_wait(swapID, options) results and kLastCompletedSwap into two 32-bit trace fields.
constexpr uint32_t packSwapWaitB(int32_t familyResult, int32_t ourResult)
{
    return (static_cast<uint32_t>(familyResult) & 0xffffu) |
           ((static_cast<uint32_t>(ourResult) & 0xffffu) << 16);
}

constexpr uint32_t packSwapWaitC(uint32_t lastCompleted, uint32_t options)
{
    return (lastCompleted & 0x00ffffffu) | ((options & 0x7fu) << 24) | (options & 0x80000000u);
}

// AppleParavirtDisplay IDs of the first color and timing elements published in ColorElements / TimingElements.
constexpr uint32_t kColorID = 100, kTimingID = 1000;

enum class TimingAction : uint8_t { BadColor, BadTiming, Unchanged, Change };

struct TimingSelection {
    TimingAction action = TimingAction::BadTiming;
    unsigned index = 0;
    uint32_t hz = 0;
};

constexpr TimingSelection selectTiming(uint32_t colorID, uint32_t timingID, uint32_t activeHz,
                                       const uint32_t *rates, unsigned count)
{
    if (colorID != kColorID)
        return {TimingAction::BadColor, 0, 0};
    if (!rates || !count)
        return {TimingAction::BadTiming, 0, 0};
    for (unsigned i = 0; i < count; ++i) {
        if (timingID == kTimingID + i) {
            const uint32_t hz = rates[i];
            return {hz == activeHz ? TimingAction::Unchanged : TimingAction::Change, i, hz};
        }
    }
    return {TimingAction::BadTiming, 0, 0};
}

// Prefer the panel's boot scanout rate on unconfigured WindowServer startup so cold boot never triggers an unsolicited
// switch (nor picks 90 Hz from ascending element IDs); remaining modes rank by refresh rate (144 Hz > 90 Hz).
constexpr uint32_t timingScore(uint32_t hz, uint32_t bootHz)
{
    return hz == bootHz ? 2000u : (1000u + hz);
}

constexpr uint64_t modeDeadline(uint64_t due, uint64_t now, uint64_t period)
{
    return due ? nextDeadline(0, now, period) : 0;
}

// IOMobileFramebufferGetDigitalOutMode (27.3 IOMobileFramebuffer.framework +0x29448) reads block 0x41 (44 bytes) via
// IOMobileFramebufferUserClient::s_get_block -> IOMobileFramebufferLegacy::get_block (slot 333) and unpacks two little-endian
// u32s at +4 (colorID) and +8 (timingID), which QuartzCore's IOMFBDisplay::fetch_current_iomfb_mode() matches against
// ColorElements / TimingElements on boot and display wake.
constexpr uint32_t kDigitalOutModeBlock = 0x41u;
constexpr uint32_t kDigitalOutModeBlockBytes = 0x2cu;

enum class BlockStatus : uint8_t { Ok, Unsupported, BadArgument };

constexpr void writeLe32(uint8_t *dst, uint32_t v)
{
    dst[0] = static_cast<uint8_t>(v & 0xffu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

constexpr BlockStatus digitalOutModeBlockSize(uint32_t blockId, uint32_t *outSize)
{
    if (blockId != kDigitalOutModeBlock)
        return BlockStatus::Unsupported;
    if (!outSize)
        return BlockStatus::BadArgument;
    *outSize = kDigitalOutModeBlockBytes;
    return BlockStatus::Ok;
}

constexpr BlockStatus digitalOutModeBlock(uint32_t blockId, uint32_t offset, const uint64_t *extraArgs,
                                          uint32_t extraArgsCount, uint8_t *outBuf, uint64_t outSize,
                                          uint32_t activeHz, const uint32_t *rates, unsigned count)
{
    (void)extraArgs;
    if (blockId != kDigitalOutModeBlock)
        return BlockStatus::Unsupported;
    if (offset != 0 || extraArgsCount != 0 || !outBuf || outSize != kDigitalOutModeBlockBytes)
        return BlockStatus::BadArgument;
    if (!rates || !count)
        return BlockStatus::Unsupported;
    uint32_t timingID = 0;
    for (unsigned i = 0; i < count; ++i) {
        if (rates[i] == activeHz) {
            timingID = kTimingID + i;
            break;
        }
    }
    if (!timingID)
        return BlockStatus::Unsupported;
    for (uint32_t i = 0; i < kDigitalOutModeBlockBytes; ++i)
        outBuf[i] = 0;
    writeLe32(outBuf + 4, kColorID);
    writeLe32(outBuf + 8, timingID);
    return BlockStatus::Ok;
}

}   // namespace goprefresh
