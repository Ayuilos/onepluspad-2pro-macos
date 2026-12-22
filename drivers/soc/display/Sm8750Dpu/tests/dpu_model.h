// SPDX-License-Identifier: BSD-2-Clause-Patent
// A timed register model of piano's panel path for the B1d/B1e host tests (dpu_pcc_host.cpp, dpu_panel_host.cpp): the Io of DpuSlices.h over simulated time. What it models, from the facts in DpuHw.h / DpuSlices.h:
//   - INTF1/INTF2 timing engines: frame length and line time at a fixed pixel clock, frame and line counters, INTF_STATUS;
//     INTF1 gates INTF2 while bonded. A handed-off slave latches EN = 0 at its own frame end.
//     VSYNC_PERIOD_F0 is a shadow taken at a CTL INTF flush;
//   - the CTL: FLUSH bits latch at INTF1's frame start. A stopped CTL consumes a route change after SW_RESET and START.
//   - the DSPPs' PCC words: shadows taken at a CTL DSPP flush (CTL_DSPP_n_FLUSH bit 4);
//   - each DSI controller's video TOTAL with its timing shadow (DB mode, flush) at one of the two candidate places (DbHw), latched at
//     its INTF's frame start; a frame whose DSI and INTF totals differ, or a TOTAL that changes inside a frame, is a glitch and sets
//     the INTF's underrun bit in DPU TOP0 (cleared by INTR_CLEAR);
//   - each DSI controller's command DMA from its FIFO: TRIG_DMA sends the FIFO's packet in the next vertical blanking (or at once when
//     the engine is stopped), sets INTR_CTRL bit 0; the panel halves follow the DCS commands they receive;
//   - the store guard: a store DpuSlices.h does not allow is refused and recorded.
// Fault injection: a DMA that never finishes, an engine that does not stop or start, a flush that never latches, counters off.
#pragma once
#include "DpuColdLink.h"
#include "DpuSlices.h"
#include <cstdint>
#include <cstdio>
#include <map>
#include <utility>
#include <vector>

namespace model {
using namespace sm8750dpu;
using namespace sm8750dpu::slices;

enum class DbHw : uint8_t { sunuefi, downstream };   // where the hardware's DSI timing DB mode / flush really are
constexpr uint32_t kHtotal = 576;

struct Store {
  uint64_t ns, pa;
  uint32_t v;
  uint32_t frame, line;   // INTF1's at the store
};
struct Dcs {
  uint64_t ns;
  unsigned link;
  uint8_t command;
  bool lowPower;
  uint8_t parameter;
};

struct Dpu {
  // ---- configuration (set before use)
  DbHw dbHw = DbHw::sunuefi;
  bool blockDma = true;                 // TRIG_CTRL bit 12 as the boot stages left it
  bool dmaHang[2] = {false, false};     // a link's command DMA never finishes
  bool retainBusyVideo[2] = {};         // losing the INTF input can strand the host video FSM
  int dmaBudget[2] = {-1, -1};          // >= 0: this many more transfers finish, then the link hangs
  bool engineStuck[2] = {false, false}; // EN = 0 does not stop INTF1 / INTF2
  bool engineDead[2] = {false, false};  // EN = 1 does not start it
  bool flushStuck = false;              // CTL_FLUSH never latches
  unsigned flushStuckAfter = 0;         // if > 0, latchCtl decrements and sets flushStuck = true on reaching 0
  uint64_t refusePa = 0;                // fault injection: refuse one store to refusePa when refuseArmed
  unsigned refuseAfterMatches = 0;
  bool refuseArmed = false;
  uint64_t dropStore = 0;               // an accepted store whose hardware read-back does not change
  uint32_t dropValue = 0;
  unsigned dropCount = 0;
  unsigned underrunAfterDma = 0;       // inject one underrun after this many bonded commands
  uint32_t minFetchLineNs = 0;          // inject recurring SSPP starvation below this line-time budget
  uint32_t minPrefillLines = 0;         // require (vbp + vsync + vfpFetchLead) >= minPrefillLines when PROG_FETCH is on
  bool requireProgDynrefOnHvChange = false;   // SM8750 DPU 12.0: H/V porch switch requires PROG_DYNREF + aligned PROG_DR_START
  bool requireCleanDsiFlush = false;          // SM8750 DSI 6G: require DSI_TIMING_FLUSH=0 before next switch and before panel_vsync #2
  bool requireDelayPrgFetch = false;          // SM8750 SDE_FEATURE_DELAY_PRG_FETCH: forbid 1st-VFP-line PROG_FETCH when vfp >= 2
  bool bandwidthVoteFails = false;
  uint32_t votedMinFetchLineNs = 0;    // model's service limit after a successful vote
  bool handleUnderrunIrq = false;
  uint32_t irqUnderruns = 0;
  bool resetPccOnTimingChange = false;
  unsigned lateDmas = 0;               // delay this many DMA completions past a short front porch
  bool countEnableIgnored[2] = {false, false};   // COUNT_EN writes do not change the readback or live counters
  bool ctlResetStuck = false;
  unsigned preemptIrqOffOnce = 0;       // if > 0, irqOff() jumps line counter to curVtotal - preemptIrqOffOnce once
  // ---- state
  uint64_t ns = 0;
  std::map<uint64_t, uint32_t> regs;
  std::vector<Store> stores;
  std::vector<uint64_t> refused;
  std::vector<Dcs> dcs;
  std::vector<size_t> bandwidthVotes; // store log position when the request completed
  std::vector<std::pair<size_t, unsigned>> bandwidthVoteModes;
  std::vector<bool> bandwidthVoteSettles;
  uint64_t pclkHz = 0;                // 0: legacy kLineNs/kHtotal model; >0: exact pclkHz model (XN242)
  unsigned glitches = 0, midFrameTotal = 0, commandsInFrame = 0, desync = 0, irqDepth = 0;
  struct Intf {
    bool on = true, stopPending = false, counting = true;
    uint64_t start = 0;
    uint32_t frames = 1000, mdpFrames = 1000, underrunCount = 0;
    uint32_t period = 2310 * kHtotal, shadow = 2310 * kHtotal, cur = 2310 * kHtotal;
    uint32_t htotal = kHtotal;
    uint32_t fetch = 0, shadowFetch = 0;
    uint32_t activeConfig2 = 0x1011, shadowConfig2 = 0x1011;
    uint32_t activeProgDrStart = 0, shadowProgDrStart = 0;
    uint32_t actVStart = 0, actVEnd = 0, actHctl = 0, actDataHctl = 0;
    uint32_t shadowActVStart = 0, shadowActVEnd = 0, shadowActHctl = 0, shadowActDataHctl = 0;
    cold::IntfWords shadowWords{}, activeWords{};
    bool mdpVsyncFired = false;
    bool deferFlushClear = false;
    bool timingPending = false;
    bool hasLastMdpVfpLead = false;
    uint32_t lastMdpVfpLead = 0;
    uint64_t underrunAt = UINT64_MAX;
  } intf[3];
  struct Dsi {
    uint32_t total = 2309u << 16 | 575, shadow = 2309u << 16 | 575;
    cold::DsiWords activeWords{0, 0, 2309u << 16 | 575, 0, 0, 0};
    cold::DsiWords shadowWords{0, 0, 2309u << 16 | 575, 0, 0, 0};
    bool db = false, armed = false, flushHigh = false, latchedInDb = false;
    std::vector<uint32_t> fifo;
    bool dmaPending = false;
    bool videoStuck = false;
    uint64_t dmaAt = 0;
    uint32_t intr = 0x00000002;   // the DMA done enable bit on, status clear
  } dsi[2];
  uint32_t ctlFlush = 0, ctlIntfFlush = 0, dsppFlush[4] = {0, 0, 0, 0};
  bool intfFlushDispatched = false;
  uint32_t dispatchedIntfMask = 0;
  uint32_t latchedMaster = kDsiIntfMaster;
  uint64_t ctlResetDoneNs = 0;
  uint32_t pccShadow[4][13] = {}, pccActive[4][13] = {};
  uint32_t topStatus = 0;
  struct Half {
    bool displayOn = true, sleeping = false;
    uint8_t page = 0x10, b2 = 0x91, b3 = 0x40;
    bool unlocked = true;
  } half[2];
  uint64_t startNs[3] = {0, 0, 0};

  Dpu()
  {
    regs[kGcc + kGccDispAhb] = 1;
    regs[kDispCc + kCcMdssGdsc] = 0x80000000u;
    regs[kDispCc + kCcAhb] = 1;
    regs[kDispCc + kCcMdp] = 1;
    regs[ctlReg(0, kCtlTop)] = 0xf0000000u;
    regs[ctlReg(0, kCtlIntfActive)] = 0x6;
    regs[ctlReg(0, kCtlIntfMaster)] = 0x2;
    regs[ctlReg(0, kCtlLayerActive)] = 0x3;
    for (unsigned i = 1; i <= 2; ++i) {
      regs[intfReg(i, kIntfEn)] = 1;
      regs[intfReg(i, kIntfHsyncCtl)] = kHtotal << 16 | 16;
      regs[intfReg(i, kIntfCountEn)] = 3;
      regs[intfReg(i, kIntfConfig2)] = 0x1011;
    }
    for (unsigned l = 0; l < 2; ++l) {
      regs[dsiReg(l, kDsiCtrl)] = 0x1f3;
      regs[dsiReg(l, kDsiCmdDmaCtrl)] = kDmaLowPowerFact | 0x10000000u;
      regs[dsiReg(l, kDsiDmaCtrl1)] = 0x2;
      regs[dsiReg(l, kDsiDmaLength)] = 0;
      regs[dsiReg(l, kDsiClkCtrl)] = 0x33fu;
    }
  }
  static constexpr uint32_t kDmaLowPowerFact = 1u << 26;

  void initFromMode(const Mode &m, uint64_t stockPclkHz, uint32_t fetchLead = 24)
  {
    dbHw = DbHw::downstream;
    pclkHz = stockPclkHz;
    intfFlushDispatched = false;
    dispatchedIntfMask = 0;
    cold::Image im{};
    cold::image(m, &im);
    for (unsigned l = 0; l < 2; ++l) {
      dsi[l].activeWords = dsi[l].shadowWords = im.dsi;
      dsi[l].total = dsi[l].shadow = im.dsi.total;
      dsi[l].db = dsi[l].armed = dsi[l].flushHigh = dsi[l].latchedInDb = false;
      const unsigned i = l + 1;
      intf[i].activeWords = intf[i].shadowWords = im.intf;
      intf[i].period = intf[i].shadow = intf[i].cur = im.intf.vsyncPeriod;
      intf[i].htotal = im.timing.htotal;
      intf[i].fetch = intf[i].shadowFetch = (im.timing.vtotal - fetchLead) * im.timing.htotal + 1;
      intf[i].activeConfig2 = intf[i].shadowConfig2 = 0x1011;
      intf[i].activeProgDrStart = intf[i].shadowProgDrStart = 0;
      intf[i].actVStart = intf[i].shadowActVStart = 0;
      intf[i].actVEnd = intf[i].shadowActVEnd = 0;
      intf[i].actHctl = intf[i].shadowActHctl = 0;
      intf[i].actDataHctl = intf[i].shadowActDataHctl = 0;
      intf[i].mdpFrames = intf[i].frames;
      intf[i].underrunCount = 0;
      intf[i].mdpVsyncFired = false;
      intf[i].deferFlushClear = false;
      intf[i].timingPending = false;
      intf[i].hasLastMdpVfpLead = false;
      intf[i].lastMdpVfpLead = 0;
      regs[intfReg(i, kIntfConfig)] = kIntfConfigProgFetch;
      regs[intfReg(i, kIntfConfig2)] = 0x1011;
      regs[intfReg(i, kIntfProgFetch)] = intf[i].fetch;
      regs[intfReg(i, kIntfProgDrStart)] = 0;
      regs[intfReg(i, kIntfHsyncCtl)] = im.intf.hsyncCtl;
      regs[intfReg(i, kIntfVsyncPeriod)] = im.intf.vsyncPeriod;
      regs[intfReg(i, kIntfVsyncWidth)] = im.intf.vsyncWidth;
      regs[intfReg(i, kIntfDispVStart)] = im.intf.dispVStart;
      regs[intfReg(i, kIntfDispVEnd)] = im.intf.dispVEnd;
      regs[intfReg(i, kIntfActVStart)] = 0;
      regs[intfReg(i, kIntfActVEnd)] = 0;
      regs[intfReg(i, kIntfDispHctl)] = im.intf.dispHctl;
      regs[intfReg(i, kIntfActHctl)] = 0;
      regs[intfReg(i, kIntfDataHctl)] = im.intf.dataHctl;
      regs[intfReg(i, kIntfActDataHctl)] = 0;
    }
  }

  void enableAblActiveWindow(const Mode &m)
  {
    cold::Image im{};
    cold::image(m, &im);
    for (unsigned i = 1; i <= 2; ++i) {
      regs[intfReg(i, kIntfConfig)] |= kIntfConfigActHEn | kIntfConfigActVEn;
      intf[i].actVStart = intf[i].shadowActVStart = regs[intfReg(i, kIntfActVStart)] = im.intf.dispVStart;
      intf[i].actVEnd = intf[i].shadowActVEnd = regs[intfReg(i, kIntfActVEnd)] = im.intf.dispVEnd;
      intf[i].actHctl = intf[i].shadowActHctl = regs[intfReg(i, kIntfActHctl)] = im.intf.dispHctl;
      intf[i].actDataHctl = intf[i].shadowActDataHctl = regs[intfReg(i, kIntfActDataHctl)] = 0;
    }
  }

  // ---- time
  uint64_t lineNs(unsigned i) const
  {
    return pclkHz ? (uint64_t(intf[i].htotal) * 1000000000ull + pclkHz / 2) / pclkHz
                  : uint64_t(intf[i].htotal) * kLineNs / kHtotal;
  }
  uint64_t frameNs(unsigned i) const
  {
    return pclkHz ? (uint64_t(intf[i].cur) * 1000000000ull + pclkHz / 2) / pclkHz
                  : uint64_t(intf[i].cur) * kLineNs / kHtotal;
  }
  uint32_t vtotal(unsigned i) const { return intf[i].cur / intf[i].htotal; }
  uint32_t activeEndLine(unsigned i) const
  {
    return pclkHz && intf[i].htotal ? (intf[i].activeWords.dispVEnd + 1) / intf[i].htotal : kVActiveEnd;
  }
  uint32_t line(unsigned i) const
  {
    if (!intf[i].on) return 0;
    if (pclkHz) return uint32_t(((ns - intf[i].start) * pclkHz / 1000000000ull) / intf[i].htotal);
    return uint32_t((ns - intf[i].start) * kHtotal / (intf[i].htotal * kLineNs));
  }
  uint64_t pclkNs(uint32_t pclks) const
  {
    return (uint64_t(pclks) * 1000000000ull + pclkHz / 2) / pclkHz;
  }
  uint32_t vfpLeadFor(uint32_t curPeriod, uint32_t fetch, uint32_t ht) const
  {
    if (!ht || fetch > curPeriod) return 0u;
    const uint32_t delta = curPeriod - fetch;
    return (delta && (delta % ht) == 0u) ? (delta / ht) : ((delta + 1u + ht - 1u) / ht);
  }
  bool dynrefArmedForFrame(unsigned i) const
  {
    const bool fetchOn = (regs.count(intfReg(i, kIntfConfig)) &&
                          (regs.at(intfReg(i, kIntfConfig)) & kIntfConfigProgFetch) != 0);
    if ((intf[i].activeConfig2 & kIntfConfig2DfpsMask) != kIntfConfig2DfpsMask) return false;
    if (!fetchOn || !intf[i].htotal) return true;
    const uint32_t firstVfp = (intf[i].activeWords.dispVEnd + 1u) / intf[i].htotal;
    const uint32_t fetchLine = intf[i].fetch / intf[i].htotal;
    const uint32_t minDrLine = fetchLine > firstVfp ? fetchLine : firstVfp;
    const uint32_t vt = intf[i].cur / intf[i].htotal;
    return intf[i].activeProgDrStart >= minDrLine && intf[i].activeProgDrStart < vt;
  }
  void recordUnderrun(unsigned i, uint32_t pclkPos)
  {
    const uint32_t bit = 1u << kIntrIntfUnderrun[i];
    if (!(topStatus & bit)) intf[i].underrunCount = pclkPos;
    topStatus |= bit;
  }
  void onCtlFlushChange()
  {
    if (!ctlFlush && flushStuckAfter && --flushStuckAfter == 0) flushStuck = true;
  }
  void applyIntfTiming(unsigned i)
  {
    const uint32_t newHtotal = regs[intfReg(i, kIntfHsyncCtl)] >> 16;
    const bool hvChanged = intf[i].htotal != newHtotal ||
                           intf[i].activeWords.dispVStart != intf[i].shadowWords.dispVStart;
    const bool hadDynref = dynrefArmedForFrame(i);
    const bool timingChanged = intf[i].period != intf[i].shadow || intf[i].htotal != newHtotal;
    intf[i].period = intf[i].shadow;
    intf[i].htotal = newHtotal;
    if (!pclkHz) intf[i].fetch = regs[intfReg(i, kIntfProgFetch)];
    intf[i].activeConfig2 = intf[i].shadowConfig2;
    intf[i].activeProgDrStart = intf[i].shadowProgDrStart;
    intf[i].activeWords = intf[i].shadowWords;
    intf[i].actVStart = intf[i].shadowActVStart;
    intf[i].actVEnd = intf[i].shadowActVEnd;
    intf[i].actHctl = intf[i].shadowActHctl;
    intf[i].actDataHctl = intf[i].shadowActDataHctl;
    const bool hasDynref = (intf[i].activeConfig2 & kIntfConfig2DfpsMask) == kIntfConfig2DfpsMask;
    if (requireProgDynrefOnHvChange && hvChanged && (!hadDynref || !hasDynref))
      recordUnderrun(i, 0u);
    if (timingChanged && resetPccOnTimingChange) {
      for (unsigned d = 0; d < 2; ++d)
        for (unsigned k = 0; k < 13; ++k) pccActive[d][k] = pccShadow[d][k] = 0;
    }
    intf[i].timingPending = false;
  }
  void latchCtl(bool deferIntfToPanelVsync = false)
  {
    if (!ctlFlush || flushStuck) return;
    if (ctlFlush & kFlushDspp) {
      for (unsigned d = 0; d < 4; ++d)
        if (dsppFlush[d] & kDsppFlushPcc)
          for (unsigned k = 0; k < 13; ++k) pccActive[d][k] = pccShadow[d][k];
      ctlFlush &= ~kFlushDspp;
      for (unsigned &f : dsppFlush) f = 0;
    }
    if (ctlFlush & kFlushIntf) {
      if (deferIntfToPanelVsync) {
        // SM8750 DPU 12.0 with PROG_FETCH:
        // - Without PROG_DYNREF active yet (e.g. armProgDynref), mdp_vsync dispatches CTL_INTF_FLUSH and clears
        //   CTL_FLUSH[31] immediately so INTF applies timing at panel_vsync #1.
        // - With PROG_DYNREF active, mdp_vsync #1 dispatches CTL_INTF_FLUSH at pixel 1 of fetchLine:
        //   if PROG_DR_START lies in [fetchLine, vtotal - 1], INTF latches at panel_vsync #1 alongside DSI while
        //   CTL_FLUSH[31] stays set until mdp_vsync #2; if PROG_DR_START < fetchLine or >= vtotal, INTF misses
        //   panel_vsync #1 (DSI != INTF underrun) and defers until the second mdp_vsync/panel_vsync boundary.
        const bool progDynref = (intf[1].activeConfig2 & kIntfConfig2ProgDynref) != 0;
        if (!progDynref) {
          for (unsigned i = 1; i <= 2; ++i)
            if ((ctlIntfFlush >> i) & 1u) intf[i].timingPending = true;
          ctlIntfFlush = 0;
          dispatchedIntfMask = 0;
          intfFlushDispatched = false;
          ctlFlush &= ~kFlushIntf;
        } else if (!intfFlushDispatched) {
          const uint32_t fetchLine = intf[1].htotal ? (intf[1].fetch / intf[1].htotal) : 0u;
          const uint32_t vt = vtotal(1);
          const bool drInWindow = (intf[1].fetch <= intf[1].activeWords.dispVEnd) ||
                                  (intf[1].activeProgDrStart >= fetchLine && intf[1].activeProgDrStart < vt);
          if (drInWindow) {
            for (unsigned i = 1; i <= 2; ++i)
              if ((ctlIntfFlush >> i) & 1u) intf[i].timingPending = true;
            dispatchedIntfMask = 0;
          } else {
            dispatchedIntfMask = ctlIntfFlush;
          }
          ctlIntfFlush = 0;
          intfFlushDispatched = true;
        } else {
          if (intf[1].deferFlushClear) {
            intf[1].deferFlushClear = false;
          } else {
            const uint32_t mask = dispatchedIntfMask | ctlIntfFlush;
            for (unsigned i = 1; i <= 2; ++i)
              if ((mask >> i) & 1u) intf[i].timingPending = true;
            ctlIntfFlush = 0;
            dispatchedIntfMask = 0;
            intfFlushDispatched = false;
            ctlFlush &= ~kFlushIntf;
          }
        }
      } else {
        for (unsigned i = 1; i <= 2; ++i)
          if ((ctlIntfFlush >> i) & 1u) applyIntfTiming(i);
        ctlFlush &= ~kFlushIntf;
        ctlIntfFlush = 0;
        dispatchedIntfMask = 0;
        intfFlushDispatched = false;
      }
    }
    ctlFlush &= kFlushIntf;
    onCtlFlushChange();
  }
  void checkFrame(unsigned i)
  {
    const Dsi &d = dsi[i - 1];
    const auto &f = intf[i];
    const bool fetchOn = (regs[intfReg(i, kIntfConfig)] & kIntfConfigProgFetch) != 0;
    const uint32_t vEnd = activeEndLine(i);
    const bool fetchInBlank = f.fetch > vEnd * f.htotal && f.fetch <= f.cur;
    bool mismatch = (d.total >> 16) + 1 != vtotal(i) || (d.total & 0xffffu) + 1 != f.htotal ||
                    (!pclkHz && fetchOn && !fetchInBlank);
    if (!mismatch && pclkHz) {
      const uint32_t dsiHStart = d.activeWords.activeH & 0xffffu, dsiHEnd = d.activeWords.activeH >> 16;
      const uint32_t intfHStart = f.activeWords.dispHctl & 0xffffu, intfHEnd = f.activeWords.dispHctl >> 16;
      const uint32_t dsiVStart = d.activeWords.activeV & 0xffffu, dsiVEnd = d.activeWords.activeV >> 16;
      const uint32_t intfVStart = f.activeWords.dispVStart / f.htotal, intfVEnd = (f.activeWords.dispVEnd + 1) / f.htotal;
      mismatch = dsiHStart != intfHStart || dsiHEnd != intfHEnd + 1 || dsiVStart != intfVStart || dsiVEnd != intfVEnd ||
                 (d.activeWords.activeHsync >> 16) != (f.activeWords.hsyncCtl & 0xffffu) ||
                 (d.activeWords.vsyncVpos >> 16) != (f.activeWords.vsyncWidth / f.htotal);
      const uint32_t cfg = regs[intfReg(i, kIntfConfig)];
      if (!mismatch && (cfg & kIntfConfigActVEn))
        mismatch = f.actVStart != f.activeWords.dispVStart || f.actVEnd != f.activeWords.dispVEnd;
      if (!mismatch && (cfg & kIntfConfigActHEn))
        mismatch = f.actHctl != f.activeWords.dispHctl;
      if (!mismatch && fetchOn && minPrefillLines && f.hasLastMdpVfpLead) {
        const uint32_t vbpVsync = f.activeWords.dispVStart / f.htotal;
        if (vbpVsync + f.lastMdpVfpLead < minPrefillLines) recordUnderrun(i, f.activeWords.dispVStart);
      }
    }
    if (mismatch) {
      ++glitches;
      recordUnderrun(i, 0u);
    }
  }
  void advanceTo(uint64_t t)
  {
    for (;;) {
      uint64_t next = UINT64_MAX;
      for (unsigned i = 1; i <= 2; ++i)
        if (intf[i].on && intf[i].start + frameNs(i) < next) next = intf[i].start + frameNs(i);
      if (pclkHz) {
        for (unsigned i = 1; i <= 2; ++i) {
          const bool fetchOn = (regs[intfReg(i, kIntfConfig)] & kIntfConfigProgFetch) != 0;
          if (intf[i].on && fetchOn && !intf[i].mdpVsyncFired && intf[i].fetch > 0 && intf[i].fetch < intf[i].cur) {
            const uint64_t mv = intf[i].start + pclkNs(intf[i].fetch);
            const uint64_t pv = intf[i].start + frameNs(i);
            if (mv >= ns && mv < pv && mv < next) next = mv;
          }
        }
      }
      for (unsigned i = 1; i <= 2; ++i)
        if (intf[i].underrunAt < next) next = intf[i].underrunAt;
      for (unsigned l = 0; l < 2; ++l)
        if (dsi[l].dmaPending && dsi[l].dmaAt < next) next = dsi[l].dmaAt;
      if (next > t) break;
      ns = next;
      for (unsigned i = 1; i <= 2; ++i) {
        if (intf[i].underrunAt != next) continue;
        intf[i].underrunAt = UINT64_MAX;
        const uint32_t bit = 1u << kIntrIntfUnderrun[i];
        if (handleUnderrunIrq) irqUnderruns |= bit;
        else topStatus |= bit;
      }
      for (unsigned l = 0; l < 2; ++l)
        if (dsi[l].dmaPending && dsi[l].dmaAt == next) finishDma(l);
      if (pclkHz) {
        for (unsigned i = 1; i <= 2; ++i) {
          const bool fetchOn = (regs[intfReg(i, kIntfConfig)] & kIntfConfigProgFetch) != 0;
          if (!intf[i].on || !fetchOn || intf[i].mdpVsyncFired || !intf[i].fetch || intf[i].fetch >= intf[i].cur)
            continue;
          const uint64_t mv = intf[i].start + pclkNs(intf[i].fetch);
          if (mv >= intf[i].start + frameNs(i) || mv != next) continue;
          intf[i].mdpVsyncFired = true;
          ++intf[i].mdpFrames;
          if (intf[i].fetch <= intf[i].activeWords.dispVEnd) {
            // Active PROG_FETCH_START inside active video fires mdp_vsync mid-frame -> underrun.
            ++glitches;
            recordUnderrun(i, intf[i].fetch);
            intf[i].lastMdpVfpLead = 0;
          } else {
            if (requireDelayPrgFetch && intf[i].htotal) {
              const uint32_t firstVfp = (intf[i].activeWords.dispVEnd + 1u) / intf[i].htotal;
              const uint32_t curVfp = vtotal(i) > firstVfp ? (vtotal(i) - firstVfp) : 0u;
              if (curVfp >= 2u && (intf[i].fetch / intf[i].htotal) < firstVfp + 1u) {
                ++glitches;
                recordUnderrun(i, intf[i].fetch);
              }
            }
            intf[i].lastMdpVfpLead = vfpLeadFor(intf[i].cur, intf[i].fetch, intf[i].htotal);
          }
          intf[i].hasLastMdpVfpLead = true;
          if (i == 1) latchCtl(true);
        }
      }
      bool started[3] = {false, false, false};
      for (unsigned i = 1; i <= 2; ++i) {
        if (!intf[i].on || intf[i].start + frameNs(i) != next) continue;
        if (intf[i].stopPending) {
          intf[i].on = false;
          dsi[i - 1].videoStuck |= retainBusyVideo[i - 1];
          intf[i].stopPending = false;
          if (i == 1 && latchedMaster == kDsiIntfMaster) {
            intf[2].on = false;
            dsi[1].videoStuck |= retainBusyVideo[1];
            intf[2].stopPending = false;
          }
          continue;
        }
        if (pclkHz) {
          const bool fetchOn = (regs[intfReg(i, kIntfConfig)] & kIntfConfigProgFetch) != 0;
          if (fetchOn && !intf[i].mdpVsyncFired && intf[i].fetch == intf[i].cur) {
            // Coincident mdp_vsync at exact panel_vsync (0-pclk lead): latch atomically before applying timing.
            intf[i].mdpVsyncFired = true;
            intf[i].lastMdpVfpLead = 0;
            intf[i].hasLastMdpVfpLead = true;
            ++intf[i].mdpFrames;
            if (i == 1) latchCtl(true);
          }
          if (fetchOn && !intf[i].mdpVsyncFired) {
            // Active PROG_FETCH_START > cur period skipped mdp_vsync: SSPPs miss VFP prefetch (0-line VFP lead);
            // checkFrame() raises an underrun when vbp+vsync < minPrefillLines (e.g. 144/90 Hz), while deep-VBP
            // modes (120 Hz, 232 lines) absorb the missed VFP prefill as observed on live silicon Run #8 #3.
            intf[i].lastMdpVfpLead = 0;
            intf[i].hasLastMdpVfpLead = true;
            if (i == 1 && (ctlFlush & kFlushIntf) && !flushStuck) {
              const uint32_t mask = intfFlushDispatched ? dispatchedIntfMask : ctlIntfFlush;
              for (unsigned j = 1; j <= 2; ++j)
                if ((mask >> j) & 1u) intf[j].timingPending = true;
              ctlIntfFlush = 0;
              dispatchedIntfMask = 0;
              intfFlushDispatched = true;
            }
          }
          if (intf[i].timingPending) applyIntfTiming(i);
          // SM8750 DPU 12.0: INTF_PROG_FETCH_START is panel_vsync-double-buffered (latches at frame start even
          // without CTL_INTF_FLUSH, proved by live silicon Run #8 #2/#3 and Run #2 144 -> 120 Hz).
          intf[i].fetch = intf[i].shadowFetch;
          intf[i].deferFlushClear = false;
          intf[i].mdpVsyncFired = false;
        }
        if (intf[i].counting) ++intf[i].frames;
        intf[i].start = next;
        started[i] = true;
      }
      if (started[1] && (!pclkHz || !(regs[intfReg(1, kIntfConfig)] & kIntfConfigProgFetch))) latchCtl(false);
      for (unsigned i = 1; i <= 2; ++i) {
        if (!started[i]) continue;
        intf[i].cur = intf[i].period;
        Dsi &d = dsi[i - 1];
        if (d.armed) {
          d.activeWords = d.shadowWords;
          d.total = d.shadow;
          d.armed = false;
          d.latchedInDb = true;
        } else if (requireCleanDsiFlush && d.db && d.flushHigh && d.latchedInDb) {
          // Holding DB_MODE=1 and TIMING_FLUSH=1 across a second panel_vsync (Run #2 10ccd5cd bug).
          ++glitches;
          recordUnderrun(i, 0u);
        }
        checkFrame(i);
        const uint64_t lns = lineNs(i);
        if (lns < minFetchLineNs)
          intf[i].underrunAt = next + (activeEndLine(i) - 1) * lns;
      }
    }
    ns = t;
  }
  void tick(uint64_t dns) { advanceTo(ns + dns); }

  bool voteModeBandwidth(const Mode &m, bool settle = false)
  {
    bandwidthVotes.push_back(stores.size());
    bandwidthVoteModes.push_back({stores.size(), m.hz});
    bandwidthVoteSettles.push_back(settle);
    if (bandwidthVoteFails) return false;
    if (votedMinFetchLineNs) minFetchLineNs = votedMinFetchLineNs;
    return true;
  }

  // ---- the DSI command DMA
  void finishDma(unsigned l)
  {
    Dsi &d = dsi[l];
    d.dmaPending = false;
    const unsigned words = regs[dsiReg(l, kDsiDmaLength)] / 4;
    for (unsigned index = 0; index < words && index < d.fifo.size(); ++index) {
      const uint32_t w = d.fifo[index];
      const uint8_t type = uint8_t((w >> 16) & 0x3fu), command = uint8_t(w & 0xffu);
      const uint8_t parameter = uint8_t(w >> 8);
      Half &h = half[l];
      const bool lp = (regs[dsiReg(l, kDsiCmdDmaCtrl)] & kDmaLowPowerFact) != 0;
      if (type == 0x05) {
        dcs.push_back({ns, l, command, lp, 0});
        if (command == 0x28) h.displayOn = false;
        if (command == 0x29) h.displayOn = true;
        if (command == 0x10) h.sleeping = true;
        if (command == 0x11) h.sleeping = false;
      }
      if (type == 0x15) {
        dcs.push_back({ns, l, command, lp, parameter});
        if (command == 0xff) { h.page = parameter; h.unlocked = false; }
        if (command == 0xfb && parameter == 1) h.unlocked = true;
        if (h.page == 0x10 && h.unlocked && command == 0xb2) h.b2 = parameter;
        if (h.page == 0x10 && h.unlocked && command == 0xb3) h.b3 = parameter;
      }
      if (w & (1u << 31)) break;
    }
    if (l == 1 && underrunAfterDma && --underrunAfterDma == 0) {
      if (handleUnderrunIrq) irqUnderruns |= kUnderrunBits;
      else topStatus |= kUnderrunBits;
    }
    d.fifo.clear();
    d.intr |= 1u;
  }
  void trigger(unsigned l)
  {
    Dsi &d = dsi[l];
    const uint32_t ctrl = regs[dsiReg(l, kDsiCtrl)], tpg = regs[dsiReg(l, kDsiTpgCtrl)], dma = regs[dsiReg(l, kDsiCmdDmaCtrl)];
    if (!(ctrl & 1u) || !(ctrl & 4u) || tpg != 0x30006u || !(dma & (1u << 28)) || !regs[dsiReg(l, kDsiDmaLength)] || d.fifo.empty())
      return;   // not a FIFO transfer the engine takes: nothing happens
    if (dmaBudget[l] == 0) dmaHang[l] = true;
    if (dmaBudget[l] > 0) --dmaBudget[l];
    if (dmaHang[l] || d.videoStuck) {   // the engine took it and cannot finish without a reset
      d.dmaPending = true;
      d.dmaAt = UINT64_MAX;
      return;
    }
    const unsigned i = l + 1;
    const uint64_t duration = lateDmas ? 300000 : 20000;
    if (lateDmas) --lateDmas;
    d.dmaPending = true;
    if (!intf[i].on) {
      d.dmaAt = ns + duration;
      return;
    }
    const uint32_t ln = line(i);
    if (blockDma) {
      d.dmaAt = ln >= kVActiveEnd ? ns + duration
                                 : intf[i].start + uint64_t(kVActiveEnd + 1) * intf[i].htotal * kLineNs / kHtotal;
    } else {
      if (ln < kVActiveEnd) ++commandsInFrame;   // a command inside the active frame: the picture tears
      d.dmaAt = ns + duration;
    }
  }

  // ---- the Io
  uint32_t rd(uint64_t pa)
  {
    tick(150);
    for (unsigned i = 1; i <= 2; ++i) {
      if (pa == intfReg(i, kIntfStatus)) return intf[i].on ? 1u : 0u;
      if (pa == intfReg(i, kIntfMdpFrameCount)) return intf[i].mdpFrames;
      if (pa == intfReg(i, kIntfFrameCount)) return intf[i].frames;
      if (pa == intfReg(i, kIntfLineCount)) return intf[i].counting ? line(i) : 0;
      if (pa == intfReg(i, kIntfUnderrunCount)) return intf[i].underrunCount;
      if (pa == intfReg(i, kIntfVsyncPeriod)) return intf[i].shadow;
      if (pa == intfReg(i, kIntfEn)) return regs[pa];
    }
    if (pa == ctlReg(0, kCtlFlush)) return ctlFlush;
    if (pa == ctlReg(0, kCtlIntfFlush)) return ctlIntfFlush;
    if (pa == ctlReg(0, kCtlSwReset)) return ns < ctlResetDoneNs ? 1 : 0;
    for (unsigned d = 0; d < 4; ++d) {
      if (pa == ctlReg(0, kCtlDspp0Flush + 4 * d)) return dsppFlush[d];
      if (pa >= pccReg(d, 0) && pa <= pccReg(d, 0x30)) return pccShadow[d][(pa - pccReg(d, 0)) / 4];
    }
    if (pa == kMdp + kTopIntrStatus) return topStatus;
    for (unsigned l = 0; l < 2; ++l) {
      if (pa == dsiReg(l, kDsiActiveH)) return dsi[l].db ? dsi[l].shadowWords.activeH : dsi[l].activeWords.activeH;
      if (pa == dsiReg(l, kDsiActiveV)) return dsi[l].db ? dsi[l].shadowWords.activeV : dsi[l].activeWords.activeV;
      if (pa == dsiReg(l, kDsiTotal)) return dsi[l].db ? dsi[l].shadow : dsi[l].total;
      if (pa == dsiReg(l, kDsiActiveHsync)) return dsi[l].db ? dsi[l].shadowWords.activeHsync : dsi[l].activeWords.activeHsync;
      if (pa == dsiReg(l, kDsiVsyncVpos)) return dsi[l].db ? dsi[l].shadowWords.vsyncVpos : dsi[l].activeWords.vsyncVpos;
      if (pa == dsiReg(l, kDsiIntrCtrl)) return dsi[l].intr;
      if (pa == dsiReg(l, kDsiStatus0)) {
        const bool video = (regs[dsiReg(l, kDsiCtrl)] & 2u) && intf[l + 1].on;
        return (dsi[l].dmaPending ? 2u : 0u) | (video || dsi[l].videoStuck ? 8u : 0u);
      }
      if (pa == dsiReg(l, kDsiTrigCtrl)) return 4u | (blockDma ? 1u << 12 : 0u);
      if (pa == dsiReg(l, dbModeWord())) return dsi[l].db ? 1u : 0u;
    }
    auto it = regs.find(pa);
    return it == regs.end() ? 0 : it->second;
  }
  uint32_t dbModeWord() const { return dbHw == DbHw::sunuefi ? kDsiShadow[2] : kDsiShadow[1]; }
  uint32_t dbFlushWord() const { return dbHw == DbHw::sunuefi ? kDsiShadow[1] : kDsiShadow[0]; }
  bool wrMode(uint64_t pa, uint32_t v) { return wr(pa, v, -1, true); }
  bool wr(uint64_t pa, uint32_t v, int panelCtl = -1, bool modeTiming = false)
  {
    tick(150);
    if (!storeAllowed(pa, v, panelCtl, modeTiming)) {
      refused.push_back(pa);
      return false;
    }
    if (refuseArmed && pa == refusePa) {
      if (refuseAfterMatches == 0) {
        refuseArmed = false;
        refused.push_back(pa);
        return false;
      }
      --refuseAfterMatches;
    }
    stores.push_back({ns, pa, v, intf[1].frames, line(1)});
    if (dropCount && pa == dropStore && v == dropValue) {
      --dropCount;
      return true;
    }
    for (unsigned i = 1; i <= 2; ++i) {
      if (pa == intfReg(i, kIntfHsyncCtl)) { intf[i].shadowWords.hsyncCtl = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfVsyncPeriod)) { intf[i].shadow = intf[i].shadowWords.vsyncPeriod = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfVsyncWidth)) { intf[i].shadowWords.vsyncWidth = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfDispVStart)) { intf[i].shadowWords.dispVStart = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfDispVEnd)) { intf[i].shadowWords.dispVEnd = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfActVStart)) { intf[i].shadowActVStart = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfActVEnd)) { intf[i].shadowActVEnd = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfDispHctl)) { intf[i].shadowWords.dispHctl = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfActHctl)) { intf[i].shadowActHctl = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfDataHctl)) { intf[i].shadowWords.dataHctl = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfActDataHctl)) { intf[i].shadowActDataHctl = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfConfig)) { regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfConfig2)) { intf[i].shadowConfig2 = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfProgDrStart)) { intf[i].shadowProgDrStart = v; regs[pa] = v; return true; }
      if (pa == intfReg(i, kIntfProgFetch)) {
        regs[pa] = v;
        if (pclkHz) {
          intf[i].shadowFetch = v;   // panel_vsync double-buffered on SM8750 DPU 12.0
          if ((ctlFlush & kFlushIntf) && intfFlushDispatched && !intf[i].mdpVsyncFired)
            intf[i].deferFlushClear = true;
        }
        return true;
      }
      if (pa == intfReg(i, kIntfCountEn)) {
        if (!countEnableIgnored[i - 1]) {
          regs[pa] = v;
          intf[i].counting = (v & 3u) == 3u;
        }
        return true;
      }
      if (pa == intfReg(i, kIntfEn)) {
        regs[pa] = v;
        const bool gatedSlave = i == 2 && latchedMaster == kDsiIntfMaster;
        if (!v && intf[i].on && !engineStuck[i - 1] && !gatedSlave) intf[i].stopPending = true;
        if (v && !intf[i].on && !engineDead[i - 1]) {
          intf[i].on = true;
          intf[i].stopPending = false;
          intf[i].start = ns;
          startNs[i] = ns;
          const unsigned other = 3 - i;
          if (intf[other].on) {   // started beside a running engine: in phase with its frame start, or the halves tear
            const uint64_t phase = (ns - intf[other].start) % frameNs(other);
            if (phase > 4 * kLineNs && phase + 4 * kLineNs < frameNs(other)) ++desync;
            if (i == 2 && ns - intf[1].start < 4 * kLineNs) {   // the pair started together: one frame start, one latch
              latchCtl();
              for (unsigned k = 1; k <= 2; ++k) intf[k].cur = intf[k].period;
              intf[2].start = intf[1].start;
            }
          }
        }
        if (v) intf[i].stopPending = false;
        return true;
      }
    }
    if (pa == ctlReg(0, kCtlSwReset)) {
      if (intf[1].on || intf[2].on || ctlFlush) ++glitches;
      intfFlushDispatched = false;
      dispatchedIntfMask = 0;
      ctlResetDoneNs = ctlResetStuck ? UINT64_MAX : ns + 30000;
      return true;
    }
    if (pa == ctlReg(0, kCtlStart)) {
      if (!ctlResetDoneNs || ns < ctlResetDoneNs || !ctlFlush || flushStuck) return true;
      ctlResetDoneNs = 0;
      intfFlushDispatched = false;
      dispatchedIntfMask = 0;
      const uint32_t active = regs[ctlReg(0, kCtlIntfActive)];
      latchedMaster = regs[ctlReg(0, kCtlIntfMaster)];
      latchCtl();
      if (active == kDsiIntfSlave && !latchedMaster && regs[intfReg(2, kIntfEn)]) {
        intf[2].on = true;
        intf[2].start = ns;
      }
      return true;
    }
    if (pa == ctlReg(0, kCtlFlush)) {
      if ((v & kFlushIntf) && !(ctlFlush & kFlushIntf)) {
        intfFlushDispatched = false;
        dispatchedIntfMask = 0;
      }
      ctlFlush |= v;
      return true;
    }
    if (pa == ctlReg(0, kCtlIntfFlush)) {
      ctlIntfFlush = v;
      return true;
    }
    for (unsigned d = 0; d < 4; ++d) {
      if (pa == ctlReg(0, kCtlDspp0Flush + 4 * d)) {
        dsppFlush[d] = v;
        return true;
      }
      if (pa >= pccReg(d, 0) && pa <= pccReg(d, 0x30)) {
        pccShadow[d][(pa - pccReg(d, 0)) / 4] = v;
        return true;
      }
    }
    if (pa == kMdp + kTopIntrClear) {
      topStatus &= ~v;
      return true;
    }
    for (unsigned l = 0; l < 2; ++l) {
      Dsi &d = dsi[l];
      const unsigned i = l + 1;
      if (pa == dsiReg(l, kDsiSwReset) && v) {
        if (intf[1].on || intf[2].on || (regs[dsiReg(l, kDsiCtrl)] & 7u) ||
            (regs[dsiReg(l, kDsiClkCtrl)] & kDsiResetClocks) != kDsiResetClocks) {
          ++glitches;
          return true;
        }
        d.dmaPending = d.videoStuck = false;
        d.fifo.clear();
        d.intr &= ~1u;
      }
      auto writeDsiTiming = [&](uint32_t &activeField, uint32_t &shadowField) {
        if (d.db) {
          if (requireCleanDsiFlush && d.flushHigh && v != shadowField) {
            // Writing DSI video timing while DSI_TIMING_FLUSH was left high from a prior switch (Run #2b / Run #5 bug).
            ++glitches;
            recordUnderrun(i, 0u);
          }
          shadowField = v;
        } else {
          if (v != activeField && intf[i].on) {   // video timing changed inside an active frame
            ++midFrameTotal;
            topStatus |= 1u << kIntrIntfUnderrun[i];
          }
          activeField = shadowField = v;
        }
      };
      if (pa == dsiReg(l, kDsiActiveH)) { writeDsiTiming(d.activeWords.activeH, d.shadowWords.activeH); return true; }
      if (pa == dsiReg(l, kDsiActiveV)) { writeDsiTiming(d.activeWords.activeV, d.shadowWords.activeV); return true; }
      if (pa == dsiReg(l, kDsiActiveHsync)) { writeDsiTiming(d.activeWords.activeHsync, d.shadowWords.activeHsync); return true; }
      if (pa == dsiReg(l, kDsiVsyncVpos)) { writeDsiTiming(d.activeWords.vsyncVpos, d.shadowWords.vsyncVpos); return true; }
      if (pa == dsiReg(l, kDsiTotal)) {
        writeDsiTiming(d.activeWords.total, d.shadowWords.total);
        d.total = d.activeWords.total;
        d.shadow = d.shadowWords.total;
        return true;
      }
      if (pa == dsiReg(l, dbModeWord())) {
        if (!v && d.armed) ++glitches;   // DB mode dropped before the latch
        d.db = v & 1u;
        if (!d.db) d.latchedInDb = false;
        return true;
      }
      if (pa == dsiReg(l, dbFlushWord())) {
        d.flushHigh = (v & 1u) != 0;
        if (v & 1u) {
          if (d.db) d.armed = true;
        } else {
          d.armed = false;
          d.latchedInDb = false;
        }
        return true;
      }
      if (pa == dsiReg(l, kDsiIntrCtrl)) {
        d.intr = (d.intr & ~(v & 1u)) | (v & ~1u);
        return true;
      }
      if (pa == dsiReg(l, kDsiTpgFifo)) {
        if (regs[dsiReg(l, kDsiTpgCtrl)] == 0x30006u) d.fifo.push_back(v);
        return true;
      }
      if (pa == dsiReg(l, kDsiTrigDma)) {
        if (v & 1u) trigger(l);
        return true;
      }
      if (dbHw == DbHw::downstream && pa == dsiReg(l, kDsiShadow[2])) {   // the TPG FIFO reset there
        if (v & 1u) d.fifo.clear();
        return true;
      }
    }
    regs[pa] = v;
    return true;
  }
  void delayUs(uint32_t us) { tick(uint64_t(us) * 1000); }
  void sleepMs(uint32_t ms) { tick(uint64_t(ms) * 1000000); }
  uint64_t pollDeadline(uint32_t us) const { return ns + uint64_t(us) * 1000; }
  void pollWait(uint64_t deadline, bool) { if (deadline > ns) tick(deadline - ns); }
  uint32_t modeUnderruns() { return (rd(kMdp + kTopIntrStatus) & kUnderrunBits) | irqUnderruns; }
  bool clearModeUnderruns()
  {
    irqUnderruns = 0;
    return wr(kMdp + kTopIntrClear, kUnderrunBits);
  }
  uint64_t nowUs() { return ns / 1000; }
  uintptr_t irqOff()
  {
    if (preemptIrqOffOnce && intf[1].on) {
      const uint32_t vt = vtotal(1);
      const uint32_t target = vt > preemptIrqOffOnce ? vt - preemptIrqOffOnce : vt - 1;
      const uint32_t curLine = line(1);
      const uint32_t delta = target >= curLine ? target - curLine : (vt - curLine) + target;
      preemptIrqOffOnce = 0;
      tick(uint64_t(delta) * lineNs(1));
    }
    return irqDepth++;
  }
  void irqRestore(uintptr_t) { --irqDepth; }

  // ---- helpers for the tests
  unsigned storesTo(uint64_t pa) const
  {
    unsigned n = 0;
    for (const Store &s : stores) n += s.pa == pa;
    return n;
  }
  int firstStore(uint64_t pa, uint32_t v) const
  {
    for (size_t k = 0; k < stores.size(); ++k)
      if (stores[k].pa == pa && stores[k].v == v) return int(k);
    return -1;
  }
  const Dcs *firstDcs(uint8_t command, unsigned link) const
  {
    for (const Dcs &d : dcs)
      if (d.command == command && d.link == link) return &d;
    return nullptr;
  }
  bool anyStoreIn(uint64_t base, uint64_t bytes) const
  {
    for (const Store &s : stores)
      if (s.pa >= base && s.pa < base + bytes) return true;
    return false;
  }
};

}  // namespace model
