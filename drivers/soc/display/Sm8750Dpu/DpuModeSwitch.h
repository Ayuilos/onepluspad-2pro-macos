// SPDX-License-Identifier: BSD-2-Clause-Patent
// Single-path lit-panel refresh-rate switching for SM8750 DPU 12.0 + dual DSI 6G.
// Stock OPD2413 DTBO (qcom,mdss_dsi_panel_XN242_P_D_A0024_vid) shares one DSI bit clock (kPanelBitClockHz)
// across DFPS modes (dfps_immediate_porch_mode_both_hv_porch) with zero panel switch DCS commands.
// Hardware sequence: Qualcomm dsi_ctrl_hw_cmn.c:406-529 & dsi_ctrl.c:2584 (DSI0 master then DSI1 slave,
// DSI_TIMING_DB_MODE +0x1e8 = 1, 5 video timing words, DSI_TIMING_FLUSH +0x1e4 = 1), Linux dpu_hw_intf.c &
// dpu_encoder_phys_vid.c:176-255 (7 INTF words + pclk-preserving PROG_FETCH clamped to [1, vfp], CTL_INTF_FLUSH + CTL_FLUSH),
// and Linux drivers/interconnect/qcom/{sm8750.c,bcm-voter.c,icc-rpmh.c} + dpu_plane.c + dpu_core_perf.c for BCM MM0.
#pragma once
#include <stdint.h>
#include <Sm8750MmVotes.h>
#include "DpuColdLink.h"
#include "DpuFlip.h"
#include "DpuSlices.h"

namespace sm8750dpu {
namespace modes {

using namespace sm8750dpu::slices;

// Per-link compressed pixel clock derived from board.toml kPanelBitClockHz (DpuColdLink.h: bitHz * lanes / rgbBpp).
constexpr uint64_t kPanelPclkHz = (kPanelBitClockHz * cold::kLanes) / cold::kRgbBpp;

// Linux drivers/interconnect/qcom/sm8750.c:972-978,1094-1098 (qns_mem_noc_hf: 32 B x 2 ch),
// Linux drivers/gpu/drm/msm/disp/dpu1/catalog/dpu_12_0_sm8750.h:441-465
// (max_bw_high = 28500000 kB/s, min_dram_ib = 800000 kB/s, min_prefill_lines = 35, bw_inefficiency_factor = 120).
constexpr uint32_t kMm0BusWidth = 32, kMm0Channels = 2;
constexpr uint64_t kMaxBwHighKbps = 28500000ull, kMinDramIbKbps = 800000ull;
constexpr uint32_t kMinPrefillLines = 35, kBwInefficiencyPct = 120;
// Reuse flip::kLatchTimeoutMs (Linux dpu_encoder_phys.h KICKOFF_TIMEOUT_MS = 84 ms, DpuFlip.h:64).
constexpr uint32_t kLatchTimeoutUs = flip::kLatchTimeoutMs * 1000u;

// Reuse DpuPanel.h:512 measureRate(io, 100) window (100 ms = ~9-14 frames across 90-144 Hz).
constexpr uint32_t kVerifyWindowMs = 100u;
// Qualcomm dsi_ctrl.c:2548-2559 (dsi_ctrl_timing_db_update): with prefetch enabled, mdp_vsync precedes panel_vsync;
// wait 2000 us after kickoff latch so DSI shadow registers cross panel_vsync before dropping DSI_TIMING_DB_MODE.
constexpr uint32_t kDfpsDbDisableDelayUs = 2000u;

constexpr uint32_t maxModeHz()
{
  uint32_t mx = 60u;
  for (const Mode &m : kModes)
    if (m.hz > mx) mx = m.hz;
  return mx;
}

// Qualcomm sde_encoder_phys_vid.c:217-315 (programmable_fetch_get_num_lines + programmable_fetch_config with
// SM8750 delay_prg_fetch_start = true): scale default_prefill_lines (35 at 60 fps) by max_fps / 60 (84 lines at 144 Hz),
// subtract start_of_frame_lines (vbp + vsync), clamp to vfp, and apply delay_prg_fetch_start (+htotal -> -1 VFP line,
// minimum 1 line inside VFP so fetch starts no earlier than the second line after active video when vfp >= 2).
constexpr uint32_t qcomPrefetchLeadLines(const Mode &m, uint32_t defaultPrefillLines = kMinPrefillLines)
{
  if (!m.vfp) return 0;
  const uint32_t maxFps = maxModeHz();
  const uint32_t neededPrefill = maxFps > 60u ? (defaultPrefillLines * maxFps) / 60u : defaultPrefillLines;
  const uint32_t startOfFrame = m.vbp + m.vsync;
  uint32_t actualVfp = 0;
  if (startOfFrame >= neededPrefill) {
    actualVfp = 2u;   // delay_prg_fetch_start ? 2 : 1 before +htotal
  } else {
    const uint32_t neededVfp = neededPrefill - startOfFrame;
    actualVfp = m.vfp < neededVfp ? m.vfp : neededVfp;
  }
  if (actualVfp > m.vfp) actualVfp = m.vfp;
  return actualVfp > 1u ? (actualVfp - 1u) : 1u;
}

inline const Mode *findMode(unsigned hz)
{
  for (const Mode &m : kModes)
    if (m.hz == hz) return &m;
  return nullptr;
}

static_assert(kPanelPclkHz > 0 && kPanelHeight > 0, "board panel clock and height must be positive");

constexpr uint32_t lineNsFor(uint32_t htotal)
{
  return htotal ? uint32_t((uint64_t(htotal) * 1000000000ull + kPanelPclkHz / 2) / kPanelPclkHz) : 0;
}

constexpr uint64_t framePeriodNs(uint32_t htotal, uint32_t vtotal)
{
  return (htotal && vtotal) ? ((uint64_t(htotal) * uint64_t(vtotal) * 1000000000ull + kPanelPclkHz / 2) / kPanelPclkHz) : 0ull;
}

constexpr uint32_t scanHzRounded(uint32_t htotal, uint32_t vtotal)
{
  if (!htotal || !vtotal) return 0u;
  const uint64_t denom = uint64_t(htotal) * uint64_t(vtotal);
  const uint64_t hz = (kPanelPclkHz + denom / 2) / denom;
  return hz ? uint32_t(hz) : 1u;
}

// Minimum supported VRR scanout rate for VFP stretching (24 Hz allows Gate 0 probing; NativeGopDisplay clamps runtime to 30 Hz).
constexpr uint32_t kMinVrrHz = 24u;

struct Mm0Vote {
  bool ok = false;
  uint64_t abKbps = 0, ibKbps = 0;
  uint32_t x = 0, y = 0, word = 0;
};

// Coordinates SM8750_BANDWIDTH_DISPLAY DDR votes across scanout on/off transitions and lit-panel mode switches.
// All calls to vote() run under the caller's lock so SM8750_BANDWIDTH_DISPLAY calls never overlap (Sm8750Bandwidth.h).
struct ScanoutBandwidth {
  bool scanning = true;
  uint32_t kbps = [] {
    uint32_t most = 0;
    for (const Mode &m : kModes) most = scanoutKbps(m) > most ? scanoutKbps(m) : most;
    return most;
  }();

  template <class LockFn, class UnlockFn, class VoteFn>
  void setScanning(bool on, LockFn &&lock, UnlockFn &&unlock, VoteFn &&vote)
  {
    lock();
    scanning = on;
    vote(on ? kbps : 0u, on ? kScanoutPeakKbps : 0u);
    unlock();
  }

  template <class LockFn, class UnlockFn, class VoteFn>
  void refresh(LockFn &&lock, UnlockFn &&unlock, VoteFn &&vote)
  {
    lock();
    vote(scanning ? kbps : 0u, scanning ? kScanoutPeakKbps : 0u);
    unlock();
  }

  template <class LockFn, class UnlockFn, class VoteFn>
  void restoreKbps(uint32_t prevKbps, LockFn &&lock, UnlockFn &&unlock, VoteFn &&vote)
  {
    lock();
    kbps = prevKbps;
    if (scanning) vote(prevKbps, kScanoutPeakKbps);
    unlock();
  }

  // Prepare for a mode transition (or restore after one). Never re-enables a stopped scanout.
  // When settle && scanning, runs settleFn() outside the state lock; on settle failure, restores prevKbps and returns false.
  template <class LockFn, class UnlockFn, class VoteFn, class SettleFn>
  bool setMode(uint32_t hz, bool settle, LockFn &&lock, UnlockFn &&unlock, VoteFn &&vote, SettleFn &&settleFn,
               uint32_t *outPrevKbps = nullptr)
  {
    const Mode *found = findMode(hz);
    if (!found) return false;
    const uint32_t want = scanoutKbps(*found);
    lock();
    const uint32_t prev = kbps;
    const bool wasScanning = scanning;
    kbps = want;
    if (wasScanning) vote(want, kScanoutPeakKbps);
    unlock();
    if (outPrevKbps) *outPrevKbps = prev;
    if (!settle || !wasScanning) return true;
    if (settleFn() == 0) return true;
    lock();
    if (kbps == want) {
      kbps = prev;
      if (scanning) vote(prev, kScanoutPeakKbps);
    }
    unlock();
    return false;
  }
};

// Linux dpu_plane.c:116-158 (_dpu_plane_calc_bw) + dpu_core_perf.c:60-78,196-240 + bcm-voter.c:80-115 for MM0 (qns_mem_noc_hf).
// Sizes worst-case HiDPI downscaled base plane (kRenderMaxWidth x kRenderMaxHeight -> kPanelHeight) + DMA4/DMA5 hardware cursor
// (cursor::kMaxDim wide across vtotal lines) + Sm8750Camera's unvoted MM0 reserve (SM8750_MM_CAMERA_MM0_* in Sm8750MmVotes.h).
// For peak ibKbps, conservatively raise dpu_core_perf.c's min_dram_ib (800 MB/s) to at least perChAb (y >= x) so 4-pipe split
// scanout (> 2.19 GB/s/pipe at 144 Hz HiDPI) and camera traffic never under-vote the per-channel NoC peak clock.
inline Mm0Vote encodeMm0Bcm(const Mode &m, uint32_t auxUnit, uint16_t auxWidth)
{
  Mm0Vote v{};
  if (!auxUnit || !auxWidth || !m.hz) return v;
  const uint64_t vtotal = modeVtotal(m);
  const uint32_t vblank = m.vbp + m.vsync;
  const uint32_t vporch = vblank + m.vfp;
  // Verbatim Linux dpu_plane.c:146-151: divide by (vbp+vpw) when > hw_latency_lines, else (vbp+vpw+vfp) when < hw_latency_lines, else hw_latency_lines.
  const uint32_t prefillDiv = vblank > kMinPrefillLines ? vblank : (vporch < kMinPrefillLines ? vporch : kMinPrefillLines);
  auto withPrefill = [&](uint64_t planeBw) {
    if (!prefillDiv) return planeBw;
    const uint64_t prefillBw = (planeBw * kMinPrefillLines) / prefillDiv;
    return prefillBw > planeBw ? prefillBw : planeBw;
  };
  const uint64_t scaleNum = kRenderMaxHeight > kPanelHeight ? kRenderMaxHeight : kPanelHeight;
  const uint64_t priBw = withPrefill((uint64_t(kRenderMaxWidth) * vtotal * m.hz * 4ull * scaleNum) / kPanelHeight);
  const uint64_t curBw = withPrefill(uint64_t(cursor::kMaxDim) * vtotal * m.hz * 4ull);
  const uint64_t crtcBw = ((priBw + curBw) * kBwInefficiencyPct) / 100ull;
  uint64_t dpuAbKbps = (crtcBw + 999ull) / 1000ull;   // dpu_core_perf.c:196 DIV_ROUND_UP_ULL(perf.bw_ctl, 1000)
  if (dpuAbKbps > kMaxBwHighKbps) dpuAbKbps = kMaxBwHighKbps;
  v.abKbps = dpuAbKbps + SM8750_MM_CAMERA_MM0_AB_KBPS;
  const uint64_t perChAb = (v.abKbps + kMm0Channels - 1ull) / kMm0Channels;
  v.ibKbps = perChAb;
  if (v.ibKbps < kMinDramIbKbps) v.ibKbps = kMinDramIbKbps;
  if (v.ibKbps < SM8750_MM_CAMERA_MM0_IB_KBPS) v.ibKbps = SM8750_MM_CAMERA_MM0_IB_KBPS;

  const uint64_t aggAvg = sm8750_mm_bcm_div(v.abKbps * auxWidth, kMm0BusWidth * kMm0Channels);
  const uint64_t aggPeak = sm8750_mm_bcm_div(v.ibKbps * auxWidth, kMm0BusWidth);
  const uint64_t x = sm8750_mm_bcm_div(aggAvg * SM8750_MM_BCM_VOTE_SCALE, auxUnit);
  const uint64_t y = sm8750_mm_bcm_div(aggPeak * SM8750_MM_BCM_VOTE_SCALE, auxUnit);
  v.word = sm8750_mm_bcm_cmd(x, y);
  v.x = sm8750_mm_bcm_x(v.word);
  v.y = sm8750_mm_bcm_y(v.word);
  v.ok = (v.x != 0 || v.y != 0);
  return v;
}

// Coordinates DDR (SM8750_BANDWIDTH_DISPLAY) + MM0 BCM interconnect votes for lit-panel mode switches.
struct ModeBandwidthVoter {
  uint32_t mm0Addr = 0, mm0Unit = 0, mm0SentData = 0;
  uint16_t mm0Width = 0;
  bool mm0Ready = false;

  template <class SetScanoutModeFn, class RestoreScanoutKbpsFn, class RpmhWriteFn, class NoteFn>
  bool vote(const Mode &m, bool settle, SetScanoutModeFn &&setScanoutMode,
            RestoreScanoutKbpsFn &&restoreScanoutKbps, RpmhWriteFn &&rpmhWrite, NoteFn &&noteFn)
  {
    if (!mm0Ready) return false;
    const Mm0Vote v = encodeMm0Bcm(m, mm0Unit, mm0Width);
    if (!v.ok) return false;
    uint32_t prevKbps = 0;
    if (!setScanoutMode(m.hz, settle, &prevKbps)) return false;
    if (v.word == mm0SentData) return true;
    const int rc = rpmhWrite(mm0Addr, v.word);
    if (rc) {
      mm0SentData = 0;
      if (settle) restoreScanoutKbps(prevKbps);
      noteFn(false, v, m.hz, rc);
      return false;
    }
    mm0SentData = v.word;
    noteFn(true, v, m.hz, 0);
    return true;
  }
};

// Linux dpu_encoder_phys_vid.c:242-245: INTF_PROG_FETCH_START = (vtotal - vfp_fetch_lines) * htotal + 1 (hardware also accepts
// 0-origin (vtotal - vfp_fetch_lines) * htotal or arbitrary VFP starts strictly after INTF_DISPLAY_V_END_F0). Extract boot
// prefetch lead in pclk cycles (uint64_t), then map to any target mode preserving at least the same pclk lead when targetVfp allows (clamped to [1, targetVfp]).
constexpr bool extractPrefetchPclks(uint32_t vsyncPeriod, uint32_t dispVEnd, uint32_t progFetch, uint64_t *outPclks,
                                    uint32_t htotal = 0)
{
  if (!outPclks || vsyncPeriod <= dispVEnd || progFetch <= dispVEnd || progFetch > vsyncPeriod) return false;
  const uint64_t delta = uint64_t(vsyncPeriod) - uint64_t(progFetch);
  *outPclks = (htotal && delta && (delta % uint64_t(htotal)) == 0ull) ? delta : (delta + 1ull);
  return true;
}

constexpr bool progFetchForPclks(uint64_t prefetchPclks, uint32_t targetVtotal, uint32_t targetHtotal, uint32_t targetVfp,
                                 uint32_t *out)
{
  if (!out || !prefetchPclks || !targetHtotal || !targetVfp || targetVtotal <= targetVfp) return false;
  uint64_t lead = (prefetchPclks + uint64_t(targetHtotal) - 1ull) / uint64_t(targetHtotal);
  if (lead < 1ull) lead = 1ull;
  if (lead > targetVfp) lead = targetVfp;
  const uint64_t start = (uint64_t(targetVtotal) - lead) * uint64_t(targetHtotal) + 1ull;
  if (start > 0xffffffffull) return false;
  *out = uint32_t(start);
  return true;
}

// Qualcomm SM8750 DPU 12.0 DISPLAY.LA.5.10.r3-00600-pakala.0 sde_encoder_phys_vid.c:341-345
// (SDE_FEATURE_DELAY_PRG_FETCH + SDE_INTF_PROG_DYNREF):
// Align INTF_PROG_DR_START (+0x420) to the same vertical line as INTF_PROG_FETCH_START (progFetch / targetHtotal),
// clamped to [targetVtotal - targetVfp, targetVtotal - 1]. Setting dr = fetchLine - 1 finishes 2 pixel clocks before
// mdp_vsync (fetchLine * htotal + 1) dispatches CTL_INTF_FLUSH and defers INTF's latch by one frame relative to DSI.
constexpr uint32_t progDrStartForFetch(uint32_t progFetch, uint32_t targetHtotal, uint32_t targetVtotal,
                                       uint32_t targetVfp)
{
  if (!progFetch || !targetHtotal || !targetVtotal || targetVfp >= targetVtotal) return 0;
  const uint32_t fetchLine = progFetch / targetHtotal;
  const uint32_t firstVfpLine = targetVtotal - targetVfp;
  if (fetchLine <= firstVfpLine) return firstVfpLine;
  return fetchLine >= targetVtotal ? (targetVtotal - 1u) : fetchLine;
}

// Spin-poll CTL_FLUSH every 50 us so mdp_vsync latch is observed promptly without XNU IOSleep(1) timer coalescing.
struct SpinFlushPoll {
  template <class Io>
  void sample(Io &, PollRead = {}, PollRead = {}) const {}

  template <class Io>
  void pause(Io &io, uint32_t, bool, PollRead = {}, PollRead = {}) const
  {
    io.delayUs(50);
  }
};

struct SavedTiming {
  cold::DsiWords dsi[2] = {};
  cold::IntfWords intf[2] = {};
  uint32_t config[2] = {}, config2[2] = {}, progFetch[2] = {}, progDrStart[2] = {}, hsyncSkew[2] = {};
  uint32_t actVStart[2] = {}, actVEnd[2] = {}, actHctl[2] = {}, actDataHctl[2] = {};
  uint32_t htotal = 0, vtotal = 0;
  unsigned familyHz = 0;   // active horizontal-porch mode family (even when VFP-stretched)
  unsigned hz = 0;         // exact nominal mode rate (non-zero only when vtotal == base mode vtotal)
};

constexpr uint32_t wantConfig2(const SavedTiming &prev, unsigned l) { return prev.config2[l] | kIntfConfig2DfpsMask; }

constexpr bool hasActiveV(const SavedTiming &s, unsigned l)
{
  return ((s.config[l] & kIntfConfigActVEn) != 0) || s.actVStart[l] != 0 || s.actVEnd[l] != 0;
}

constexpr bool hasActiveH(const SavedTiming &s, unsigned l)
{
  return ((s.config[l] & kIntfConfigActHEn) != 0) || s.actHctl[l] != 0;
}

constexpr uint32_t wantActDataHctl(const SavedTiming &prev, const cold::IntfWords &intf, unsigned l)
{
  return (prev.actDataHctl[l] && prev.actDataHctl[l] == prev.intf[l].dataHctl) ? intf.dataHctl : 0u;
}

inline bool horizontalActiveMatches(const SavedTiming &have, const cold::Image &im, uint32_t *outVtotal = nullptr)
{
  const uint32_t htotal = im.timing.htotal;
  if (!htotal) return false;
  uint32_t vt = 0;
  for (unsigned l = 0; l < 2; ++l) {
    if (have.dsi[l].activeH != im.dsi.activeH || have.dsi[l].activeV != im.dsi.activeV ||
        have.dsi[l].activeHsync != im.dsi.activeHsync || have.dsi[l].vsyncVpos != im.dsi.vsyncVpos)
      return false;
    if ((have.dsi[l].total & 0xffffu) + 1u != htotal) return false;
    const uint32_t linkVt = (have.dsi[l].total >> 16) + 1u;
    if (linkVt < im.timing.vtotal || uint64_t(linkVt) * htotal != have.intf[l].vsyncPeriod) return false;
    if (l == 0) vt = linkVt;
    else if (linkVt != vt) return false;
    if (have.intf[l].hsyncCtl != im.intf.hsyncCtl || have.intf[l].vsyncWidth != im.intf.vsyncWidth ||
        have.intf[l].dispVStart != im.intf.dispVStart || have.intf[l].dispVEnd != im.intf.dispVEnd ||
        have.intf[l].dispHctl != im.intf.dispHctl || have.intf[l].dataHctl != im.intf.dataHctl)
      return false;
    if (hasActiveV(have, l) && (have.actVStart[l] != im.intf.dispVStart || have.actVEnd[l] != im.intf.dispVEnd))
      return false;
    if (hasActiveH(have, l) && have.actHctl[l] != im.intf.dispHctl)
      return false;
  }
  if (outVtotal) *outVtotal = vt;
  return true;
}

template <class Io>
SavedTiming readTiming(Io &io)
{
  SavedTiming s{};
  for (unsigned l = 0; l < 2; ++l) {
    s.dsi[l].activeH = io.rd(dsiReg(l, kDsiActiveH));
    s.dsi[l].activeV = io.rd(dsiReg(l, kDsiActiveV));
    s.dsi[l].total = io.rd(dsiReg(l, kDsiTotal));
    s.dsi[l].activeHsync = io.rd(dsiReg(l, kDsiActiveHsync));
    s.dsi[l].vsyncVpos = io.rd(dsiReg(l, kDsiVsyncVpos));
    const unsigned i = l + 1;
    s.config[l] = io.rd(intfReg(i, kIntfConfig));
    s.config2[l] = io.rd(intfReg(i, kIntfConfig2));
    s.intf[l].hsyncCtl = io.rd(intfReg(i, kIntfHsyncCtl));
    s.intf[l].vsyncPeriod = io.rd(intfReg(i, kIntfVsyncPeriod));
    s.intf[l].vsyncWidth = io.rd(intfReg(i, kIntfVsyncWidth));
    s.intf[l].dispVStart = io.rd(intfReg(i, kIntfDispVStart));
    s.intf[l].dispVEnd = io.rd(intfReg(i, kIntfDispVEnd));
    s.actVStart[l] = io.rd(intfReg(i, kIntfActVStart));
    s.actVEnd[l] = io.rd(intfReg(i, kIntfActVEnd));
    s.intf[l].dispHctl = io.rd(intfReg(i, kIntfDispHctl));
    s.actHctl[l] = io.rd(intfReg(i, kIntfActHctl));
    s.intf[l].dataHctl = io.rd(intfReg(i, kIntfDataHctl));
    s.actDataHctl[l] = io.rd(intfReg(i, kIntfActDataHctl));
    s.progFetch[l] = io.rd(intfReg(i, kIntfProgFetch));
    s.progDrStart[l] = io.rd(intfReg(i, kIntfProgDrStart));
    s.hsyncSkew[l] = io.rd(intfReg(i, kIntfHsyncSkew));
  }
  const uint32_t h0 = s.intf[0].hsyncCtl >> 16;
  if (h0 && s.intf[0].vsyncPeriod % h0 == 0) {
    s.htotal = h0;
    s.vtotal = s.intf[0].vsyncPeriod / h0;
  }
  for (const Mode &m : kModes) {
    cold::Image im{};
    if (!cold::image(m, &im)) continue;
    uint32_t vt = 0;
    if (horizontalActiveMatches(s, im, &vt)) {
      s.familyHz = m.hz;
      s.htotal = im.timing.htotal;
      s.vtotal = vt;
      if (vt == im.timing.vtotal) s.hz = m.hz;
      break;
    }
  }
  return s;
}

inline bool dsiIntfMatches(const SavedTiming &have, const cold::DsiWords dsi[2], const cold::IntfWords intf[2])
{
  for (unsigned l = 0; l < 2; ++l) {
    if (have.dsi[l].activeH != dsi[l].activeH || have.dsi[l].activeV != dsi[l].activeV ||
        have.dsi[l].total != dsi[l].total || have.dsi[l].activeHsync != dsi[l].activeHsync ||
        have.dsi[l].vsyncVpos != dsi[l].vsyncVpos)
      return false;
    if (have.intf[l].hsyncCtl != intf[l].hsyncCtl || have.intf[l].vsyncPeriod != intf[l].vsyncPeriod ||
        have.intf[l].vsyncWidth != intf[l].vsyncWidth || have.intf[l].dispVStart != intf[l].dispVStart ||
        have.intf[l].dispVEnd != intf[l].dispVEnd || have.intf[l].dispHctl != intf[l].dispHctl ||
        have.intf[l].dataHctl != intf[l].dataHctl)
      return false;
    if (hasActiveV(have, l) && (have.actVStart[l] != intf[l].dispVStart || have.actVEnd[l] != intf[l].dispVEnd))
      return false;
    if (hasActiveH(have, l) && have.actHctl[l] != intf[l].dispHctl)
      return false;
  }
  return true;
}

inline bool timingMatches(const SavedTiming &have, const SavedTiming &prev, const cold::DsiWords dsi[2],
                          const cold::IntfWords intf[2], const uint32_t progFetch[2], const uint32_t progDrStart[2])
{
  if (!dsiIntfMatches(have, dsi, intf)) return false;
  for (unsigned l = 0; l < 2; ++l) {
    if (prev.actDataHctl[l] && have.actDataHctl[l] != wantActDataHctl(prev, intf[l], l)) return false;
    if ((have.config2[l] & kIntfConfig2DfpsMask) != kIntfConfig2DfpsMask) return false;
    if ((have.config[l] & kIntfConfigProgFetch) &&
        (have.progFetch[l] != progFetch[l] || have.progDrStart[l] != progDrStart[l]))
      return false;
  }
  return true;
}

// Verify measured frame-edge span matches vsyncPeriod on kPanelPclkHz to within one frame period (derived from hardware
// timing alone: distinguishes 144/120/90 Hz by >2.2 frames over 100 ms while tolerating <1 frame of non-RT poll jitter).
inline bool rateMatchesPeriod(const Rate &r, uint32_t vsyncPeriod)
{
  if (!r.lockstep || !r.frames[0] || !r.us || !vsyncPeriod) return false;
  const uint64_t idealUs = (uint64_t(r.frames[0]) * uint64_t(vsyncPeriod) * 1000000ull + kPanelPclkHz / 2) / kPanelPclkHz;
  const uint64_t frameUs = (uint64_t(vsyncPeriod) * 1000000ull + kPanelPclkHz - 1) / kPanelPclkHz;
  const uint64_t diff = r.us >= idealUs ? r.us - idealUs : idealUs - r.us;
  return diff < frameUs;
}

struct SwitchResult {
  bool ok = false;
  bool alreadyActive = false;
  bool staged = false;
  unsigned activeHz = 0;      // hardware's confirmed active mode family rate (non-zero if latched/rolled back)
  uint32_t activeHtotal = 0;  // confirmed hardware htotal (matches activeVtotal)
  uint32_t activeVtotal = 0;  // confirmed hardware vtotal (preserves VFP-stretched value on rollback)
  uint64_t activePeriodNs = 0;
  uint64_t measuredMhz = 0;
  // Unlatched sentinel, matching DpuPcc.h Apply::latchUs and DpuPanel.h.
  int32_t latchUs = -1;
  int32_t armLatchUs = -1, fetchLatchUs = -1;
  uint32_t frmDelta = 0, mdpDelta = 0, urStage = 0, urLine = 0;
  uint32_t underruns = 0;
  uint32_t latchUnderruns = 0, steadyUnderruns = 0;
  uint32_t config2 = 0, progDrStart = 0;
  const char *why = "not run";
};

struct StageDiag {
  uint32_t frmDelta = 0, mdpDelta = 0, urStage = 0, urLine = 0;
};

template <class Io>
void disarmShadow(Io &io)
{
  for (unsigned l = 0; l < 2; ++l) {
    io.wrMode(dsiReg(l, kDsiShadow[0]), 0);
    io.wrMode(dsiReg(l, kDsiShadow[1]), 0);
  }
}

// Pre-arm SM8750 DPU 12.0 SDE_INTF_PROG_DYNREF + INTF_PROG_DR_START with a same-timing INTF flush when ABL
// left BIT(24)/BIT(28) clear or PROG_DR_START unaligned, so dynamic refresh is active before the first rate change.
template <class Io>
bool armProgDynref(Io &io, unsigned ctl, uint32_t curVtotal, uint32_t curHtotal, const SavedTiming &prev,
                   bool *outArmed, bool *outStaged, int32_t *armLatchUs, const char **why)
{
  *outArmed = false;
  bool need = false;
  uint32_t curDr[2] = {};
  uint32_t curFetch[2] = {prev.progFetch[0], prev.progFetch[1]};
  bool healFetch[2] = {false, false};
  for (unsigned l = 0; l < 2; ++l) {
    const uint32_t curFirstVfp = curHtotal ? (prev.intf[l].dispVEnd + 1u) / curHtotal : 0u;
    const uint32_t curVfp = curVtotal > curFirstVfp ? (curVtotal - curFirstVfp) : 0u;
    if ((prev.config[l] & kIntfConfigProgFetch) && curVfp &&
        (prev.progFetch[l] <= prev.intf[l].dispVEnd || prev.progFetch[l] > prev.intf[l].vsyncPeriod)) {
      const uint32_t healLead = curVfp > 1u ? (curVfp - 1u) : 1u;
      curFetch[l] = (curVtotal - healLead) * curHtotal + 1u;
      healFetch[l] = true;
      need = true;
    }
    curDr[l] = (prev.config[l] & kIntfConfigProgFetch)
                   ? progDrStartForFetch(curFetch[l], curHtotal, curVtotal, curVfp)
                   : 0u;
    if ((prev.config2[l] & kIntfConfig2DfpsMask) != kIntfConfig2DfpsMask) need = true;
    if ((prev.config[l] & kIntfConfigProgFetch) && prev.progDrStart[l] != curDr[l]) need = true;
  }
  if (!need) return true;

  const uint32_t lo = curHtotal ? prev.intf[0].dispVStart / curHtotal : 0u;
  const uint32_t endLine = curHtotal ? prev.intf[0].dispVEnd / curHtotal : 0u;
  const uint32_t hi = lo + (endLine >= lo ? (endLine - lo) / 2u : 0u);
  if (!curHtotal || lo >= hi || endLine >= curVtotal) {
    *why = "invalid active vertical raster window";
    return false;
  }
  const uint32_t lineNs = lineNsFor(curHtotal);
  const uint64_t deadline = io.nowUs() + kLatchTimeoutUs;
  bool wrote = false, entered = false;
  while (io.nowUs() <= deadline) {
    const uint64_t now = io.nowUs();
    const uint32_t rem = now < deadline ? uint32_t(deadline - now) : 0u;
    if (!waitLines(io, lo, hi, curVtotal, rem ? rem : 1u, lineNs)) break;
    const uintptr_t irq = io.irqOff();
    const uint32_t lineNow = io.rd(intfReg(1, kIntfLineCount));
    if (lineNow < lo || lineNow > hi) {
      io.irqRestore(irq);
      continue;
    }
    entered = true;
    *outStaged = true;
    wrote = true;
    for (unsigned l = 0; l < 2 && wrote; ++l) {
      const unsigned i = l + 1;
      wrote &= io.wrMode(intfReg(i, kIntfConfig2), wantConfig2(prev, l));
      if (healFetch[l]) wrote &= io.wrMode(intfReg(i, kIntfProgFetch), curFetch[l]);
      if (prev.config[l] & kIntfConfigProgFetch) wrote &= io.wrMode(intfReg(i, kIntfProgDrStart), curDr[l]);
    }
    if (wrote) {
      wrote = io.wrMode(ctlReg(ctl, kCtlIntfFlush), kIntfFlushDsi);
      if (wrote) wrote = io.wrMode(ctlReg(ctl, kCtlFlush), kFlushIntf);
    }
    io.irqRestore(irq);
    break;
  }
  if (!entered) {
    *why = "did not reach active vertical raster";
    return false;
  }
  if (!wrote) {
    *why = "a timing store was refused";
    return false;
  }
  const int32_t latched = waitFlush(io, ctl, kFlushIntf, kLatchTimeoutUs, SpinFlushPoll{});
  if (armLatchUs) *armLatchUs = latched;
  if (latched < 0) {
    *why = "CTL INTF flush did not latch";
    return false;
  }
  Frames edge{};
  if (!waitFrameEdge(io, kLatchTimeoutUs, &edge)) {
    *why = "INTF frame counter did not advance after latch";
    return false;
  }
  *outArmed = true;
  return true;
}

// Single-commit lit-panel transition aligned with SM8750 DPU 12.0 + dual-DSI 6G latch behavior and
// panel_vsync-double-buffered INTF_PROG_FETCH_START (+0x170) (verified against Qualcomm sde_encoder_phys_vid.c:695-718,
// pakala sde_encoder_phys_vid.c:308-355, msm_atomic.c:677-686, dsi_drm.c:1437-1484, and live OPD2413 silicon):
//   - Frame N (first half [lo, hi] of active video, INTF1_FRAME_COUNT == F, under irqOff()):
//       Stage DSI0 (clock master) then DSI1 (slave) double-buffered video timing (DB_MODE=1, 5 timing words,
//       TIMING_FLUSH=1) TOGETHER with INTF1/INTF2 shadow timing words, target INTF_PROG_FETCH_START (respecting
//       SDE_FEATURE_DELAY_PRG_FETCH, >= 2nd VFP line when vfp >= 2), target INTF_PROG_DR_START (== fetchLine),
//       CTL_INTF_FLUSH, and CTL_FLUSH (kFlushIntf). Frame N finishes scanning with its previous active PROG_FETCH
//       and PROG_DR_START; at panel_vsync #1 (F -> F + 1), DSI0/1, INTF1/2, PROG_FETCH_START, and PROG_DR_START
//       all latch target timing simultaneously while CTL_FLUSH[31] stays set until Frame N+1's mdp_vsync #2.
//   - Frame N+1 (after INTF1_FRAME_COUNT != F):
//       Wait kDfpsDbDisableDelayUs (2000 us) past panel_vsync #1 and disarm DSI shadow registers (TIMING_FLUSH=0,
//       DB_MODE=0 on DSI0 then DSI1, matching boot and DpuCold.h post-GDSC state) well before panel_vsync #2, then
//       waitFlush for CTL_FLUSH[31] == 0 at Frame N+1's target mdp_vsync #2 and confirm panel_vsync #2 via waitFrameEdge.
template <class Io>
bool stageAndLatch(Io &io, unsigned ctl, uint32_t curVtotal, uint32_t curHtotal, const SavedTiming &prev,
                   uint32_t newVtotal, uint32_t newHtotal, uint32_t newVfp,
                   const cold::DsiWords dsi[2], const cold::IntfWords intf[2], const uint32_t wantFetch[2],
                   const uint32_t wantDrStart[2], bool *outStaged, int32_t *latchUs, int32_t *fetchLatchUs,
                   const char **why, StageDiag *diag = nullptr,
                   Frames *outPv1 = nullptr, Frames *outPv2 = nullptr, bool allowVfpStage = false)
{
  // Unlatched sentinel matching DpuPcc.h Apply::latchUs (single-commit v15 uses no Phase 2 flush).
  if (fetchLatchUs) *fetchLatchUs = -1;
  const uint32_t lo = curHtotal ? prev.intf[0].dispVStart / curHtotal : 0u;
  const uint32_t endLine = curHtotal ? prev.intf[0].dispVEnd / curHtotal : 0u;
  const uint32_t baseHi = lo + (endLine >= lo ? (endLine - lo) / 2u : 0u);
  uint32_t hi = baseHi;
  // For same-htotal VFP stretching with PROG_DYNREF armed, keep >= 1200 lines (>= 3.36 ms at 144 Hz)
  // before active mdp_vsync so long-VFP wakeups (30 -> 144 Hz) stage in the current frame without waiting.
  if (allowVfpStage && (prev.config2[0] & kIntfConfig2DfpsMask) == kIntfConfig2DfpsMask &&
      (prev.config[0] & kIntfConfigProgFetch) && curHtotal) {
    constexpr uint32_t kStageGuardLines = 1200u;
    const uint32_t curFetchLine = prev.progFetch[0] / curHtotal;
    if (curFetchLine > lo + kStageGuardLines && curFetchLine - kStageGuardLines > hi)
      hi = curFetchLine - kStageGuardLines;
    if (hi >= curVtotal) hi = curVtotal - 1u;
  }
  if (!curHtotal || !newHtotal || !newVtotal || newVfp >= newVtotal || lo >= hi || endLine >= curVtotal) {
    *why = "invalid active vertical raster window";
    return false;
  }

  // Clock-master DSI0 first, then slave DSI1 (Qualcomm dsi_ctrl.c:2584, dsi_ctrl_hw_cmn.c:406-529).
  auto stageDsiWords = [&]() {
    bool ok = true;
    for (unsigned l = 0; l < 2 && ok; ++l) {
      ok &= io.wrMode(dsiReg(l, kDsiShadow[1]), 1);
      ok &= io.wrMode(dsiReg(l, kDsiActiveH), dsi[l].activeH);
      ok &= io.wrMode(dsiReg(l, kDsiActiveV), dsi[l].activeV);
      ok &= io.wrMode(dsiReg(l, kDsiTotal), dsi[l].total);
      ok &= io.wrMode(dsiReg(l, kDsiActiveHsync), dsi[l].activeHsync);
      ok &= io.wrMode(dsiReg(l, kDsiVsyncVpos), dsi[l].vsyncVpos);
      ok &= io.wrMode(dsiReg(l, kDsiShadow[0]), 1);
    }
    return ok;
  };

  const uint32_t lineNs = lineNsFor(curHtotal);
  const uint64_t deadline = io.nowUs() + kLatchTimeoutUs;
  bool wrote = false, entered = false;
  uint32_t frameBefore = 0, mdpBefore = 0;
  uint64_t tFlush0 = 0;
  while (io.nowUs() <= deadline) {
    const uint64_t now = io.nowUs();
    const uint32_t rem = now < deadline ? uint32_t(deadline - now) : 0u;
    if (!waitLines(io, lo, hi, curVtotal, rem ? rem : 1u, lineNs)) break;
    const uintptr_t irq = io.irqOff();
    const uint32_t lineNow = io.rd(intfReg(1, kIntfLineCount));
    if (lineNow < lo || lineNow > hi) {
      io.irqRestore(irq);
      continue;
    }
    entered = true;
    *outStaged = true;
    frameBefore = io.rd(intfReg(1, kIntfFrameCount));
    mdpBefore = io.rd(intfReg(1, kIntfMdpFrameCount));
    wrote = stageDsiWords();
    for (unsigned l = 0; l < 2 && wrote; ++l) {
      const unsigned i = l + 1;
      wrote &= io.wrMode(intfReg(i, kIntfHsyncCtl), intf[l].hsyncCtl);
      wrote &= io.wrMode(intfReg(i, kIntfVsyncPeriod), intf[l].vsyncPeriod);
      wrote &= io.wrMode(intfReg(i, kIntfVsyncWidth), intf[l].vsyncWidth);
      wrote &= io.wrMode(intfReg(i, kIntfDispVStart), intf[l].dispVStart);
      wrote &= io.wrMode(intfReg(i, kIntfDispVEnd), intf[l].dispVEnd);
      if (hasActiveV(prev, l)) {
        wrote &= io.wrMode(intfReg(i, kIntfActVStart), intf[l].dispVStart);
        wrote &= io.wrMode(intfReg(i, kIntfActVEnd), intf[l].dispVEnd);
      }
      wrote &= io.wrMode(intfReg(i, kIntfDispHctl), intf[l].dispHctl);
      if (hasActiveH(prev, l)) wrote &= io.wrMode(intfReg(i, kIntfActHctl), intf[l].dispHctl);
      wrote &= io.wrMode(intfReg(i, kIntfDataHctl), intf[l].dataHctl);
      if (prev.actDataHctl[l]) wrote &= io.wrMode(intfReg(i, kIntfActDataHctl), wantActDataHctl(prev, intf[l], l));
      wrote &= io.wrMode(intfReg(i, kIntfConfig2), wantConfig2(prev, l));
      if (prev.config[l] & kIntfConfigProgFetch) {
        wrote &= io.wrMode(intfReg(i, kIntfProgFetch), wantFetch[l]);
        wrote &= io.wrMode(intfReg(i, kIntfProgDrStart), wantDrStart[l]);
      }
    }
    if (wrote) {
      wrote = io.wrMode(ctlReg(ctl, kCtlIntfFlush), kIntfFlushDsi);
      if (wrote) wrote = io.wrMode(ctlReg(ctl, kCtlFlush), kFlushIntf);
      if (wrote) tFlush0 = io.nowUs();
    }
    if (!wrote) {
      // CTL_FLUSH did not commit: restore DSI0/1 + INTF1/2 shadow registers + PROG_FETCH/PROG_DR_START and disarm DSI shadow cleanly.
      for (unsigned l = 0; l < 2; ++l) {
        io.wrMode(dsiReg(l, kDsiShadow[0]), 0);
        io.wrMode(dsiReg(l, kDsiActiveH), prev.dsi[l].activeH);
        io.wrMode(dsiReg(l, kDsiActiveV), prev.dsi[l].activeV);
        io.wrMode(dsiReg(l, kDsiTotal), prev.dsi[l].total);
        io.wrMode(dsiReg(l, kDsiActiveHsync), prev.dsi[l].activeHsync);
        io.wrMode(dsiReg(l, kDsiVsyncVpos), prev.dsi[l].vsyncVpos);
      }
      for (unsigned l = 0; l < 2; ++l) {
        const unsigned i = l + 1;
        io.wrMode(intfReg(i, kIntfHsyncCtl), prev.intf[l].hsyncCtl);
        io.wrMode(intfReg(i, kIntfVsyncPeriod), prev.intf[l].vsyncPeriod);
        io.wrMode(intfReg(i, kIntfVsyncWidth), prev.intf[l].vsyncWidth);
        io.wrMode(intfReg(i, kIntfDispVStart), prev.intf[l].dispVStart);
        io.wrMode(intfReg(i, kIntfDispVEnd), prev.intf[l].dispVEnd);
        if (hasActiveV(prev, l)) {
          io.wrMode(intfReg(i, kIntfActVStart), prev.actVStart[l]);
          io.wrMode(intfReg(i, kIntfActVEnd), prev.actVEnd[l]);
        }
        io.wrMode(intfReg(i, kIntfDispHctl), prev.intf[l].dispHctl);
        if (hasActiveH(prev, l)) io.wrMode(intfReg(i, kIntfActHctl), prev.actHctl[l]);
        io.wrMode(intfReg(i, kIntfDataHctl), prev.intf[l].dataHctl);
        if (prev.actDataHctl[l]) io.wrMode(intfReg(i, kIntfActDataHctl), prev.actDataHctl[l]);
        io.wrMode(intfReg(i, kIntfConfig2), prev.config2[l]);
        if (prev.config[l] & kIntfConfigProgFetch) {
          io.wrMode(intfReg(i, kIntfProgFetch), prev.progFetch[l]);
          io.wrMode(intfReg(i, kIntfProgDrStart), prev.progDrStart[l]);
        }
      }
      io.wrMode(ctlReg(ctl, kCtlIntfFlush), 0);
      disarmShadow(io);
    }
    io.irqRestore(irq);
    break;
  }
  if (!entered) {
    *why = "did not reach active vertical raster";
    return false;
  }
  if (!wrote) {
    *why = "a timing store was refused";
    return false;
  }

  auto sampleUr = [&](uint32_t bit, uint32_t htotalForLine) {
    if (!diag || !io.modeUnderruns()) return;
    if (!diag->urStage && htotalForLine) diag->urLine = io.rd(intfReg(1, kIntfUnderrunCount)) / htotalForLine;
    diag->urStage |= bit;
  };

  // Wait for panel_vsync #1 (INTF1_FRAME_COUNT != frameBefore) BEFORE waitFlush: DSI0/1, INTF1/2, PROG_FETCH_START,
  // and PROG_DR_START all latch target timing simultaneously at panel_vsync #1 while CTL_FLUSH[31] stays set until
  // Frame N+1's target mdp_vsync #2.
  const uint64_t pvDeadline = io.nowUs() + kLatchTimeoutUs;
  bool crossedPanelVsync = false;
  uint64_t tPv1 = 0;
  Frames pv1{};
  while (io.nowUs() <= pvDeadline) {
    if (io.rd(intfReg(1, kIntfFrameCount)) != frameBefore) {
      crossedPanelVsync = true;
      pv1 = readFrames(io);
      tPv1 = pv1.us;
      break;
    }
    io.delayUs(10);
  }
  if (!crossedPanelVsync) {
    disarmShadow(io);
    if (diag) {
      diag->frmDelta = io.rd(intfReg(1, kIntfFrameCount)) - frameBefore;
      diag->mdpDelta = io.rd(intfReg(1, kIntfMdpFrameCount)) - mdpBefore;
    }
    sampleUr(0x1u, curHtotal);
    *why = "INTF frame counter did not cross panel VSYNC";
    return false;
  }
  sampleUr(0x1u, newHtotal);

  // Qualcomm dsi_ctrl_timing_db_update (dsi_ctrl.c:2548-2559) & dsi_drm.c:1437-1484: wait 2000 us after panel_vsync #1
  // inside Frame N+1 (well before panel_vsync #2) and disarm DSI shadow registers (TIMING_FLUSH=0, DB_MODE=0, DSI0 then DSI1).
  const uint64_t elapsed = io.nowUs() - tPv1;
  if (elapsed < kDfpsDbDisableDelayUs) io.delayUs(uint32_t(kDfpsDbDisableDelayUs - elapsed + 1u));
  disarmShadow(io);
  sampleUr(0x2u, newHtotal);

  const int32_t remFlush = waitFlush(io, ctl, kFlushIntf, kLatchTimeoutUs, SpinFlushPoll{});
  if (diag) {
    diag->frmDelta = io.rd(intfReg(1, kIntfFrameCount)) - frameBefore;
    diag->mdpDelta = io.rd(intfReg(1, kIntfMdpFrameCount)) - mdpBefore;
  }
  if (remFlush < 0) {
    disarmShadow(io);
    sampleUr(0x4u, newHtotal);
    *why = "CTL INTF flush did not latch";
    return false;
  }
  const uint64_t totalFlushUs = io.nowUs() - tFlush0;
  *latchUs = totalFlushUs <= INT32_MAX ? int32_t(totalFlushUs) : INT32_MAX;
  sampleUr(0x4u, newHtotal);

  Frames edge{};
  if (!waitFrameEdge(io, kLatchTimeoutUs, &edge)) {
    if (diag) {
      diag->frmDelta = io.rd(intfReg(1, kIntfFrameCount)) - frameBefore;
      diag->mdpDelta = io.rd(intfReg(1, kIntfMdpFrameCount)) - mdpBefore;
    }
    sampleUr(0x8u, newHtotal);
    *why = "INTF frame counter did not advance after latch";
    return false;
  }
  sampleUr(0x8u, newHtotal);
  if (outPv1) *outPv1 = pv1;
  if (outPv2) *outPv2 = edge;
  return true;
}

// Execute a single-path lit-panel mode switch to targetHz. Caller holds flipTransactionLock() with panel awake.
// bootPrefetchPclks (optional 2-element cache) preserves boot's PROG_FETCH pclk lead across arbitrary round trips.
template <class Io>
SwitchResult switchMode(Io &io, unsigned targetHz, bool hwGatedAhb = true, uint64_t *bootPrefetchPclks = nullptr)
{
  SwitchResult out{};
  const Mode *target = findMode(targetHz);
  if (!target) {
    out.why = "unsupported refresh rate";
    return out;
  }
  cold::Image im{};
  if (!cold::image(*target, &im)) {
    out.why = "failed to compute link timing image";
    return out;
  }
  LivePath p = readPath(io, hwGatedAhb);
  if (!p.ok) {
    out.why = p.why;
    return out;
  }
  // Drain any pending CTL flush (including non-blocking cursor-only flushes) before touching timing.
  if (waitFlush(io, unsigned(p.ctl), ~0u, kLatchTimeoutUs) < 0) {
    out.why = "pending CTL flush did not settle";
    return out;
  }
  const CounterInit ci = initCounters(io, p);
  if (!ci.moving) {
    out.why = "INTF frame/line counters not moving in lockstep";
    return out;
  }
  SavedTiming prev = readTiming(io);
  if (prev.hsyncSkew[0] || prev.hsyncSkew[1]) {
    out.why = "non-zero INTF HSYNC skew";
    return out;
  }
  const cold::DsiWords wantDsi[2] = {im.dsi, im.dsi};
  const cold::IntfWords wantIntf[2] = {im.intf, im.intf};
  uint32_t wantFetch[2] = {prev.progFetch[0], prev.progFetch[1]};
  uint32_t wantDrStart[2] = {prev.progDrStart[0], prev.progDrStart[1]};
  const uint32_t qcomLead = qcomPrefetchLeadLines(*target);
  const uint64_t qcomFetch64 =
      (qcomLead && im.timing.vtotal > qcomLead)
          ? (uint64_t(im.timing.vtotal) - uint64_t(qcomLead)) * uint64_t(im.timing.htotal) + 1ull
          : 0ull;
  if (qcomFetch64 > 0xffffffffull) {
    out.why = "failed to compute PROG_FETCH register";
    return out;
  }
  for (unsigned l = 0; l < 2; ++l) {
    if (prev.config[l] & kIntfConfigProgFetch) {
      uint64_t pclks = bootPrefetchPclks ? bootPrefetchPclks[l] : 0ull;
      if (!pclks) {
        if (!extractPrefetchPclks(prev.intf[l].vsyncPeriod, prev.intf[l].dispVEnd, prev.progFetch[l], &pclks,
                                  prev.intf[l].hsyncCtl >> 16)) {
          out.why = "invalid inherited PROG_FETCH register";
          return out;
        }
        if (bootPrefetchPclks) bootPrefetchPclks[l] = pclks;
      }
      // SM8750 SDE_FEATURE_DELAY_PRG_FETCH starts programmable fetch no earlier than the 2nd VFP line (vfp - 1)
      // while PROG_DR_START aligns to fetchLine.
      const uint32_t maxVfpLead = im.timing.vfp > 1u ? (im.timing.vfp - 1u) : im.timing.vfp;
      uint32_t pclkFetch = 0;
      if (!progFetchForPclks(pclks, im.timing.vtotal, im.timing.htotal, maxVfpLead, &pclkFetch)) {
        out.why = "failed to compute PROG_FETCH register";
        return out;
      }
      // Choose the earlier VSYNC counter (larger VFP prefetch lead) between boot's pclk lead and Qualcomm's
      // programmable_fetch_get_num_lines requirement for the target mode's vbp+vsync.
      wantFetch[l] = (qcomFetch64 && uint32_t(qcomFetch64) < pclkFetch) ? uint32_t(qcomFetch64) : pclkFetch;
      wantDrStart[l] = progDrStartForFetch(wantFetch[l], im.timing.htotal, im.timing.vtotal, im.timing.vfp);
    }
  }

  // Already active (all DSI/INTF words match and prev.progFetch already meets Qualcomm's required prefill lead
  // and SM8750 SDE_FEATURE_DELAY_PRG_FETCH 2nd-VFP-line floor when vfp >= 2): verify without mutating MM0 or
  // writing any timing register (clear stale sticky underrun bits if set).
  const uint64_t minDelayFetch64 =
      im.timing.vfp > 1u ? (uint64_t(im.timing.vtotal) - uint64_t(im.timing.vfp - 1u)) * uint64_t(im.timing.htotal) : 0ull;
  bool prefetchSufficient = true;
  for (unsigned l = 0; l < 2; ++l) {
    if (!(prev.config[l] & kIntfConfigProgFetch)) continue;
    if (qcomFetch64 && prev.progFetch[l] > uint32_t(qcomFetch64)) prefetchSufficient = false;
    if (minDelayFetch64 && prev.progFetch[l] < uint32_t(minDelayFetch64)) prefetchSufficient = false;
    if (prev.progDrStart[l] >= im.timing.vtotal) prefetchSufficient = false;
    if ((prev.config2[l] & kIntfConfig2ProgDynref) && prev.progDrStart[l] != wantDrStart[l]) prefetchSufficient = false;
  }
  if (dsiIntfMatches(prev, wantDsi, wantIntf) && prefetchSufficient) {
    if (io.modeUnderruns()) io.clearModeUnderruns();
    const Rate r = measureRate(io, kVerifyWindowMs);
    out.measuredMhz = r.milliHz;
    out.steadyUnderruns = out.underruns = io.modeUnderruns();
    out.config2 = prev.config2[0];
    out.progDrStart = prev.progDrStart[0];
    out.activeHz = target->hz;
    out.activeHtotal = im.timing.htotal;
    out.activeVtotal = im.timing.vtotal;
    out.activePeriodNs = framePeriodNs(im.timing.htotal, im.timing.vtotal);
    if (rateMatchesPeriod(r, im.intf.vsyncPeriod) && !out.underruns) {
      out.ok = true;
      out.alreadyActive = true;
      out.why = "already active";
    } else {
      out.why = out.underruns ? "underrun in active mode" : "active cadence out of band";
    }
    return out;
  }

  const uint32_t prevBwHz = prev.familyHz ? prev.familyHz : prev.hz;
  const bool raising = !prevBwHz || target->hz > prevBwHz;
  if (raising && !io.voteModeBandwidth(*target, true)) {
    out.why = "MM0 bandwidth vote failed";
    return out;
  }
  uint32_t rbBwHz = 0;
  const auto syncBandwidthToActual = [&] {
    const uint32_t actualHz = out.staged ? (rbBwHz ? rbBwHz : out.activeHz) : prevBwHz;
    const uint32_t votedHz = raising ? target->hz : prevBwHz;
    if (const Mode *stay = findMode(actualHz); stay && stay->hz != votedHz)
      (void)io.voteModeBandwidth(*stay, false);
  };

  bool armedDynref = false;
  if (!armProgDynref(io, unsigned(p.ctl), p.link[0].vtotal, p.link[0].htotal, prev,
                     &armedDynref, &out.staged, &out.armLatchUs, &out.why)) {
    if (out.staged) {
      const SavedTiming errRb = readTiming(io);
      // Defensive safety net: if hardware already latched target->hz but PROG_FETCH stayed outside its VFP
      // (e.g. > newVsyncPeriod), restore target PROG_FETCH so mdp_vsync stays alive for subsequent DpuFlip frames.
      if (errRb.hz == target->hz) {
        for (unsigned l = 0; l < 2; ++l) {
          if ((errRb.config[l] & kIntfConfigProgFetch) &&
              (errRb.progFetch[l] <= im.intf.dispVEnd || errRb.progFetch[l] > im.intf.vsyncPeriod))
            io.wrMode(intfReg(l + 1, kIntfProgFetch), wantFetch[l]);
        }
      }
      out.activeHz = errRb.familyHz ? errRb.familyHz : errRb.hz;
      out.activeHtotal = errRb.htotal;
      out.activeVtotal = errRb.vtotal;
      out.activePeriodNs = framePeriodNs(errRb.htotal, errRb.vtotal);
      rbBwHz = out.activeHz;
      out.config2 = errRb.config2[0];
      out.progDrStart = errRb.progDrStart[0];
      out.latchUnderruns = out.underruns = io.modeUnderruns();
      if (out.latchUnderruns && !out.urLine && im.timing.htotal)
        out.urLine = io.rd(intfReg(1, kIntfUnderrunCount)) / im.timing.htotal;
    }
    syncBandwidthToActual();
    return out;
  }
  if (armedDynref) prev = readTiming(io);

  io.clearModeUnderruns();
  StageDiag diag{};
  if (!stageAndLatch(io, unsigned(p.ctl), p.link[0].vtotal, p.link[0].htotal, prev,
                     im.timing.vtotal, im.timing.htotal, im.timing.vfp,
                     wantDsi, wantIntf, wantFetch, wantDrStart,
                     &out.staged, &out.latchUs, &out.fetchLatchUs, &out.why, &diag)) {
    out.frmDelta = diag.frmDelta;
    out.mdpDelta = diag.mdpDelta;
    out.urStage = diag.urStage;
    out.urLine = diag.urLine;
    if (out.staged) {
      const SavedTiming errRb = readTiming(io);
      // Defensive safety net: if hardware already latched target->hz but PROG_FETCH stayed outside its VFP
      // (e.g. > newVsyncPeriod), restore target PROG_FETCH so mdp_vsync stays alive for subsequent DpuFlip frames.
      if (errRb.hz == target->hz) {
        for (unsigned l = 0; l < 2; ++l) {
          if ((errRb.config[l] & kIntfConfigProgFetch) &&
              (errRb.progFetch[l] <= im.intf.dispVEnd || errRb.progFetch[l] > im.intf.vsyncPeriod))
            io.wrMode(intfReg(l + 1, kIntfProgFetch), wantFetch[l]);
        }
      }
      out.activeHz = errRb.familyHz ? errRb.familyHz : errRb.hz;
      out.activeHtotal = errRb.htotal;
      out.activeVtotal = errRb.vtotal;
      out.activePeriodNs = framePeriodNs(errRb.htotal, errRb.vtotal);
      rbBwHz = out.activeHz;
      out.config2 = errRb.config2[0];
      out.progDrStart = errRb.progDrStart[0];
      out.latchUnderruns = out.underruns = io.modeUnderruns();
      if (out.latchUnderruns && !out.urLine && im.timing.htotal)
        out.urLine = io.rd(intfReg(1, kIntfUnderrunCount)) / im.timing.htotal;
    }
    syncBandwidthToActual();
    return out;
  }

  out.frmDelta = diag.frmDelta;
  out.mdpDelta = diag.mdpDelta;
  out.urStage = diag.urStage;
  out.urLine = diag.urLine;
  out.latchUnderruns = io.modeUnderruns();
  if (out.latchUnderruns && !out.urLine && im.timing.htotal)
    out.urLine = io.rd(intfReg(1, kIntfUnderrunCount)) / im.timing.htotal;
  const SavedTiming rb = readTiming(io);
  rbBwHz = rb.familyHz ? rb.familyHz : rb.hz;
  out.config2 = rb.config2[0];
  out.progDrStart = rb.progDrStart[0];
  if (!timingMatches(rb, prev, wantDsi, wantIntf, wantFetch, wantDrStart)) {
    out.activeHz = rb.familyHz ? rb.familyHz : rb.hz;
    out.activeHtotal = rb.htotal;
    out.activeVtotal = rb.vtotal;
    out.activePeriodNs = framePeriodNs(rb.htotal, rb.vtotal);
    out.underruns = out.latchUnderruns;
    out.why = "timing readback mismatch";
    syncBandwidthToActual();
    return out;
  }
  // Hardware active registers now match target->hz; report activeHz truthfully even if post-latch verification fails.
  out.activeHz = target->hz;
  out.activeHtotal = im.timing.htotal;
  out.activeVtotal = im.timing.vtotal;
  out.activePeriodNs = framePeriodNs(im.timing.htotal, im.timing.vtotal);
  rbBwHz = target->hz;
  if (out.latchUnderruns) io.clearModeUnderruns();
  const Rate r = measureRate(io, kVerifyWindowMs);
  out.measuredMhz = r.milliHz;
  out.steadyUnderruns = io.modeUnderruns();
  out.underruns = out.latchUnderruns | out.steadyUnderruns;
  if (!rateMatchesPeriod(r, im.intf.vsyncPeriod)) {
    out.why = "target cadence out of band";
    syncBandwidthToActual();
    return out;
  }
  if (out.underruns) {
    out.why = "INTF underrun at target rate";
    syncBandwidthToActual();
    return out;
  }
  if (!raising && !io.voteModeBandwidth(*target, false)) {
    out.why = "MM0 bandwidth downgrade vote failed";
    return out;
  }
  out.ok = true;
  out.why = "ok";
  return out;
}

struct FramePeriodResult {
  bool ok = false;
  bool alreadyActive = false;
  bool staged = false;
  unsigned familyHz = 0;
  uint32_t htotal = 0, activeVtotal = 0;
  uint64_t activePeriodNs = 0, measuredMhz = 0;
  // Unlatched sentinels, matching DpuPcc.h Apply::latchUs and SwitchResult.
  int32_t latchUs = -1, armLatchUs = -1;
  uint32_t frmDelta = 0, mdpDelta = 0, urStage = 0, urLine = 0;
  uint32_t underruns = 0, latchUnderruns = 0;
  Frames pv2{};
  const char *why = "not run";
};

// Same-htotal VFP-only frame-period update within the active mode family (issue #498 step 3, sde_encoder_phys_vid.c).
// Preserves active line rate and MM0 vote; caller holds flipTransactionLock() with panel awake.
template <class Io>
FramePeriodResult switchFramePeriod(Io &io, uint32_t targetVtotal, bool hwGatedAhb = true,
                                    uint64_t *bootPrefetchPclks = nullptr, bool allowVfpStage = true)
{
  FramePeriodResult out{};
  LivePath p = readPath(io, hwGatedAhb);
  if (!p.ok) {
    out.why = p.why;
    return out;
  }
  if (waitFlush(io, unsigned(p.ctl), ~0u, kLatchTimeoutUs) < 0) {
    out.why = "pending CTL flush did not settle";
    return out;
  }
  countersOn(io, p);
  SavedTiming prev = readTiming(io);
  if (prev.hsyncSkew[0] || prev.hsyncSkew[1]) {
    out.why = "non-zero INTF HSYNC skew";
    return out;
  }
  const Mode *family = findMode(prev.familyHz);
  if (!family) {
    out.why = "unrecognized active horizontal family";
    return out;
  }
  cold::Image im{};
  if (!cold::image(*family, &im)) {
    out.why = "failed to compute family link timing image";
    return out;
  }
  const uint32_t htotal = im.timing.htotal;
  const uint32_t baseVtotal = im.timing.vtotal;
  const uint32_t wantVtotal = targetVtotal ? targetVtotal : baseVtotal;
  const uint64_t maxVtotal = (uint64_t(baseVtotal) * family->hz) / kMinVrrHz;
  if (wantVtotal < baseVtotal || wantVtotal > maxVtotal || wantVtotal > 0x10000u ||
      uint64_t(wantVtotal) * htotal > 0xffffffffull) {
    out.why = "target vtotal out of family range";
    return out;
  }

  out.familyHz = family->hz;
  out.htotal = htotal;
  out.activeVtotal = prev.vtotal;
  out.activePeriodNs = framePeriodNs(htotal, prev.vtotal);

  cold::DsiWords dsiWord = im.dsi;
  dsiWord.total = ((wantVtotal - 1u) << 16) | (htotal - 1u);
  cold::IntfWords intfWord = im.intf;
  intfWord.vsyncPeriod = wantVtotal * htotal;
  const uint32_t wantVfp = im.timing.vfp + (wantVtotal - baseVtotal);
  const cold::DsiWords wantDsi[2] = {dsiWord, dsiWord};
  const cold::IntfWords wantIntf[2] = {intfWord, intfWord};

  uint32_t wantFetch[2] = {prev.progFetch[0], prev.progFetch[1]};
  uint32_t wantDrStart[2] = {prev.progDrStart[0], prev.progDrStart[1]};
  const uint32_t qcomLead = qcomPrefetchLeadLines(*family);
  const uint32_t maxBaseLead = im.timing.vfp > 1u ? (im.timing.vfp - 1u) : im.timing.vfp;
  for (unsigned l = 0; l < 2; ++l) {
    if (prev.config[l] & kIntfConfigProgFetch) {
      uint64_t pclks = bootPrefetchPclks ? bootPrefetchPclks[l] : 0ull;
      if (!pclks) {
        if (!extractPrefetchPclks(prev.intf[l].vsyncPeriod, prev.intf[l].dispVEnd, prev.progFetch[l], &pclks,
                                  prev.intf[l].hsyncCtl >> 16)) {
          out.why = "invalid inherited PROG_FETCH register";
          return out;
        }
        if (bootPrefetchPclks) bootPrefetchPclks[l] = pclks;
      }
      uint64_t lead = (pclks + uint64_t(htotal) - 1ull) / uint64_t(htotal);
      if (lead < 1ull) lead = 1ull;
      if (lead > maxBaseLead) lead = maxBaseLead;
      if (qcomLead > lead) lead = qcomLead;
      if (lead >= wantVtotal) {
        out.why = "failed to compute PROG_FETCH register";
        return out;
      }
      const uint64_t fetch64 = (uint64_t(wantVtotal) - lead) * uint64_t(htotal) + 1ull;
      if (fetch64 > 0xffffffffull) {
        out.why = "failed to compute PROG_FETCH register";
        return out;
      }
      wantFetch[l] = uint32_t(fetch64);
      wantDrStart[l] = progDrStartForFetch(wantFetch[l], htotal, wantVtotal, wantVfp);
    }
  }

  if (timingMatches(prev, prev, wantDsi, wantIntf, wantFetch, wantDrStart)) {
    if (io.modeUnderruns()) io.clearModeUnderruns();
    out.activeVtotal = wantVtotal;
    out.activePeriodNs = framePeriodNs(htotal, wantVtotal);
    out.measuredMhz = (kPanelPclkHz * 1000ull + (uint64_t(htotal) * wantVtotal) / 2) / (uint64_t(htotal) * wantVtotal);
    out.pv2 = readFrames(io);
    out.ok = true;
    out.alreadyActive = true;
    out.why = "already active";
    return out;
  }

  bool armedDynref = false;
  if (!armProgDynref(io, unsigned(p.ctl), p.link[0].vtotal, p.link[0].htotal, prev,
                     &armedDynref, &out.staged, &out.armLatchUs, &out.why)) {
    if (out.staged) {
      const SavedTiming errRb = readTiming(io);
      if (errRb.vtotal) {
        out.activeVtotal = errRb.vtotal;
        out.activePeriodNs = framePeriodNs(errRb.htotal ? errRb.htotal : htotal, errRb.vtotal);
      }
      out.latchUnderruns = out.underruns = io.modeUnderruns();
    }
    return out;
  }
  if (armedDynref) prev = readTiming(io);

  io.clearModeUnderruns();
  StageDiag diag{};
  Frames pv1{}, pv2{};
  // Unlatched sentinel matching DpuPcc.h Apply::latchUs (single-commit stageAndLatch has no Phase 2 flush).
  int32_t unusedFetchUs = -1;
  if (!stageAndLatch(io, unsigned(p.ctl), p.link[0].vtotal, p.link[0].htotal, prev,
                     wantVtotal, htotal, wantVfp, wantDsi, wantIntf, wantFetch, wantDrStart,
                     &out.staged, &out.latchUs, &unusedFetchUs, &out.why, &diag, &pv1, &pv2, allowVfpStage)) {
    out.frmDelta = diag.frmDelta;
    out.mdpDelta = diag.mdpDelta;
    out.urStage = diag.urStage;
    out.urLine = diag.urLine;
    if (out.staged) {
      const SavedTiming errRb = readTiming(io);
      // Defensive safety net matching switchMode(): if a shorter vtotal latched while PROG_FETCH stayed
      // outside its VFP (e.g. > wantIntf.vsyncPeriod), restore target PROG_FETCH so mdp_vsync stays alive.
      if (errRb.vtotal == wantVtotal) {
        for (unsigned l = 0; l < 2; ++l) {
          if ((errRb.config[l] & kIntfConfigProgFetch) &&
              (errRb.progFetch[l] <= wantIntf[l].dispVEnd || errRb.progFetch[l] > wantIntf[l].vsyncPeriod))
            io.wrMode(intfReg(l + 1, kIntfProgFetch), wantFetch[l]);
        }
      }
      if (errRb.vtotal) {
        out.activeVtotal = errRb.vtotal;
        out.activePeriodNs = framePeriodNs(errRb.htotal ? errRb.htotal : htotal, errRb.vtotal);
      }
      out.latchUnderruns = out.underruns = io.modeUnderruns();
    }
    return out;
  }

  out.frmDelta = diag.frmDelta;
  out.mdpDelta = diag.mdpDelta;
  out.urStage = diag.urStage;
  out.urLine = diag.urLine;
  out.latchUnderruns = out.underruns = io.modeUnderruns();
  if (out.latchUnderruns && !out.urLine && htotal)
    out.urLine = io.rd(intfReg(1, kIntfUnderrunCount)) / htotal;
  const SavedTiming rb = readTiming(io);
  if (rb.vtotal) {
    out.activeVtotal = rb.vtotal;
    out.activePeriodNs = framePeriodNs(rb.htotal ? rb.htotal : htotal, rb.vtotal);
  }
  if (!timingMatches(rb, prev, wantDsi, wantIntf, wantFetch, wantDrStart)) {
    out.why = "timing readback mismatch";
    return out;
  }
  out.activeVtotal = wantVtotal;
  out.activePeriodNs = framePeriodNs(htotal, wantVtotal);
  out.pv2 = pv2;

  Rate oneFrame{};
  if (pv2.us > pv1.us) {
    oneFrame.frames[0] = pv2.f[0] - pv1.f[0];
    oneFrame.frames[1] = pv2.f[1] - pv1.f[1];
    oneFrame.us = pv2.us - pv1.us;
    oneFrame.milliHz = (uint64_t(oneFrame.frames[0]) * 1000000000ull + oneFrame.us / 2) / oneFrame.us;
    const int64_t d = int64_t(oneFrame.frames[0]) - int64_t(oneFrame.frames[1]);
    oneFrame.lockstep = oneFrame.frames[0] && oneFrame.frames[1] && d >= -1 && d <= 1;
  }
  out.measuredMhz = oneFrame.milliHz;
  if (!rateMatchesPeriod(oneFrame, wantIntf[0].vsyncPeriod)) {
    out.why = "target frame period out of band";
    return out;
  }
  if (out.underruns) {
    out.why = "INTF underrun at target frame period";
    return out;
  }
  out.ok = true;
  out.why = "ok";
  return out;
}

}  // namespace modes
}  // namespace sm8750dpu
