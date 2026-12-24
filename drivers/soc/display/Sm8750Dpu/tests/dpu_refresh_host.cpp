// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for XN242 lit-panel 120 <-> 144 Hz refresh switching (DpuModeSwitch.h, DpuSlices.h store guard, dpu_model.h).
#include "DpuModeSwitch.h"
#include "DpuSliceArgs.h"
#include "DpuSlices.h"
#include "dpu_model.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <utility>

using namespace sm8750dpu;
using namespace sm8750dpu::slices;
using namespace sm8750dpu::modes;
static int failures;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

static void testGuard()
{
  // The INTF timing words a porch switch wrote: refused on both INTFs, with or without the panel slice's CTL.
  CHECK(!storeAllowed(intfReg(1, kIntfVsyncPeriod), 0x1000) && !storeAllowed(intfReg(1, kIntfVsyncPeriod), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(1, kIntfHsyncCtl), 0x1000) && !storeAllowed(intfReg(1, kIntfHsyncCtl), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(1, kIntfVsyncWidth), 0x1000) && !storeAllowed(intfReg(1, kIntfVsyncWidth), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(1, kIntfDispVStart), 0x1000) && !storeAllowed(intfReg(1, kIntfDispVStart), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(1, kIntfDispVEnd), 0x1000) && !storeAllowed(intfReg(1, kIntfDispVEnd), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(1, kIntfDispHctl), 0x1000) && !storeAllowed(intfReg(1, kIntfDispHctl), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(2, kIntfVsyncPeriod), 0x1000) && !storeAllowed(intfReg(2, kIntfVsyncPeriod), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(2, kIntfHsyncCtl), 0x1000) && !storeAllowed(intfReg(2, kIntfHsyncCtl), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(2, kIntfVsyncWidth), 0x1000) && !storeAllowed(intfReg(2, kIntfVsyncWidth), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(2, kIntfDispVStart), 0x1000) && !storeAllowed(intfReg(2, kIntfDispVStart), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(2, kIntfDispVEnd), 0x1000) && !storeAllowed(intfReg(2, kIntfDispVEnd), 0x1000, 0));
  CHECK(!storeAllowed(intfReg(2, kIntfDispHctl), 0x1000) && !storeAllowed(intfReg(2, kIntfDispHctl), 0x1000, 0));
  // The DSI video timing words: TOTAL and the first two shadow words refused; ACTIVE_H/V were never writable.
  CHECK(!storeAllowed(dsiReg(0, kDsiTotal), 1) && !storeAllowed(dsiReg(0, kDsiTotal), 1, 0));
  CHECK(!storeAllowed(dsiReg(0, kDsiShadow[0]), 1) && !storeAllowed(dsiReg(0, kDsiShadow[0]), 1, 0));
  CHECK(!storeAllowed(dsiReg(0, kDsiShadow[1]), 1) && !storeAllowed(dsiReg(0, kDsiShadow[1]), 1, 0));
  CHECK(!storeAllowed(dsiReg(0, kDsiActiveH), 1) && !storeAllowed(dsiReg(0, kDsiActiveH), 1, 0));
  CHECK(!storeAllowed(dsiReg(0, kDsiActiveV), 1) && !storeAllowed(dsiReg(0, kDsiActiveV), 1, 0));
  CHECK(!storeAllowed(dsiReg(1, kDsiTotal), 1) && !storeAllowed(dsiReg(1, kDsiTotal), 1, 0));
  CHECK(!storeAllowed(dsiReg(1, kDsiShadow[0]), 1) && !storeAllowed(dsiReg(1, kDsiShadow[0]), 1, 0));
  CHECK(!storeAllowed(dsiReg(1, kDsiShadow[1]), 1) && !storeAllowed(dsiReg(1, kDsiShadow[1]), 1, 0));
  CHECK(!storeAllowed(dsiReg(1, kDsiActiveH), 1) && !storeAllowed(dsiReg(1, kDsiActiveH), 1, 0));
  CHECK(!storeAllowed(dsiReg(1, kDsiActiveV), 1) && !storeAllowed(dsiReg(1, kDsiActiveV), 1, 0));
  // What the panel and colour slices still write.
  CHECK(storeAllowed(intfReg(1, kIntfEn), 1) && storeAllowed(intfReg(1, kIntfEn), 0) && !storeAllowed(intfReg(1, kIntfEn), 2));
  CHECK(storeAllowed(intfReg(1, kIntfConfig), 0x80800000) && storeAllowed(intfReg(1, kIntfProgFetch), 1));
  CHECK(storeAllowed(intfReg(1, kIntfCountEn), kCountersOn) && !storeAllowed(intfReg(1, kIntfCountEn), 0));
  CHECK(storeAllowed(intfReg(2, kIntfEn), 1) && storeAllowed(intfReg(2, kIntfEn), 0) && !storeAllowed(intfReg(2, kIntfEn), 2));
  CHECK(storeAllowed(intfReg(2, kIntfConfig), 0x80800000) && storeAllowed(intfReg(2, kIntfProgFetch), 1));
  CHECK(storeAllowed(intfReg(2, kIntfCountEn), kCountersOn) && !storeAllowed(intfReg(2, kIntfCountEn), 0));
  CHECK(storeAllowed(dsiReg(0, kDsiCtrl), 1));
  CHECK(storeAllowed(dsiReg(0, kDsiCmdDmaCtrl), 1));
  CHECK(storeAllowed(dsiReg(0, kDsiDmaLength), 1));
  CHECK(storeAllowed(dsiReg(0, kDsiTrigDma), 1));
  CHECK(storeAllowed(dsiReg(0, kDsiIntrCtrl), 1));
  CHECK(storeAllowed(dsiReg(0, kDsiTpgCtrl), 1));
  CHECK(storeAllowed(dsiReg(0, kDsiTpgFifo), 1));
  CHECK(storeAllowed(dsiReg(0, kDsiDmaCtrl1), 1));
  CHECK(storeAllowed(dsiReg(0, kDsiShadow[2]), 1));
  CHECK(storeAllowed(dsiReg(0, kDsiSwReset), 1, 0) && !storeAllowed(dsiReg(0, kDsiSwReset), 1));   // the panel CTL's only
  CHECK(storeAllowed(dsiReg(0, kDsiClkCtrl), 1, 0) && !storeAllowed(dsiReg(0, kDsiClkCtrl), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiCtrl), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiCmdDmaCtrl), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiDmaLength), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiTrigDma), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiIntrCtrl), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiTpgCtrl), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiTpgFifo), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiDmaCtrl1), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiShadow[2]), 1));
  CHECK(storeAllowed(dsiReg(1, kDsiSwReset), 1, 0) && !storeAllowed(dsiReg(1, kDsiSwReset), 1));   // the panel CTL's only
  CHECK(storeAllowed(dsiReg(1, kDsiClkCtrl), 1, 0) && !storeAllowed(dsiReg(1, kDsiClkCtrl), 1));
  CHECK(storeAllowed(ctlReg(0, kCtlFlush), 1) && storeAllowed(ctlReg(0, kCtlIntfFlush), 1));
  CHECK(storeAllowed(ctlReg(0, kCtlDspp0Flush), 1) && !storeAllowed(ctlReg(0, kCtlTop), 1));
  CHECK(storeAllowed(ctlReg(1, kCtlFlush), 1) && storeAllowed(ctlReg(1, kCtlIntfFlush), 1));
  CHECK(storeAllowed(ctlReg(1, kCtlDspp0Flush), 1) && !storeAllowed(ctlReg(1, kCtlTop), 1));
  CHECK(storeAllowed(ctlReg(2, kCtlFlush), 1) && storeAllowed(ctlReg(2, kCtlIntfFlush), 1));
  CHECK(storeAllowed(ctlReg(2, kCtlDspp0Flush), 1) && !storeAllowed(ctlReg(2, kCtlTop), 1));
  CHECK(storeAllowed(ctlReg(3, kCtlFlush), 1) && storeAllowed(ctlReg(3, kCtlIntfFlush), 1));
  CHECK(storeAllowed(ctlReg(3, kCtlDspp0Flush), 1) && !storeAllowed(ctlReg(3, kCtlTop), 1));
  CHECK(storeAllowed(ctlReg(4, kCtlFlush), 1) && storeAllowed(ctlReg(4, kCtlIntfFlush), 1));
  CHECK(storeAllowed(ctlReg(4, kCtlDspp0Flush), 1) && !storeAllowed(ctlReg(4, kCtlTop), 1));
  CHECK(storeAllowed(ctlReg(5, kCtlFlush), 1) && storeAllowed(ctlReg(5, kCtlIntfFlush), 1));
  CHECK(storeAllowed(ctlReg(5, kCtlDspp0Flush), 1) && !storeAllowed(ctlReg(5, kCtlTop), 1));
  CHECK(storeAllowed(ctlReg(0, kCtlStart), 1, 0) && !storeAllowed(ctlReg(0, kCtlStart), 1));
  CHECK(storeAllowed(pccReg(0, 0), 1) && storeAllowed(pccReg(0, 0x10), 1) && storeAllowed(pccReg(0, 0x30), 1));
  CHECK(!storeAllowed(pccReg(0, 0x4), 1) && !storeAllowed(pccReg(0, 0x34), 1));
  CHECK(storeAllowed(pccReg(1, 0), 1) && storeAllowed(pccReg(1, 0x10), 1) && storeAllowed(pccReg(1, 0x30), 1));
  CHECK(!storeAllowed(pccReg(1, 0x4), 1) && !storeAllowed(pccReg(1, 0x34), 1));
  CHECK(storeAllowed(pccReg(2, 0), 1) && storeAllowed(pccReg(2, 0x10), 1) && storeAllowed(pccReg(2, 0x30), 1));
  CHECK(!storeAllowed(pccReg(2, 0x4), 1) && !storeAllowed(pccReg(2, 0x34), 1));
  CHECK(storeAllowed(pccReg(3, 0), 1) && storeAllowed(pccReg(3, 0x10), 1) && storeAllowed(pccReg(3, 0x30), 1));
  CHECK(!storeAllowed(pccReg(3, 0x4), 1) && !storeAllowed(pccReg(3, 0x34), 1));
  CHECK(storeAllowed(kMdp + kTopIntrClear, kUnderrunBits) && !storeAllowed(kMdp + kTopIntrClear, 1u << 27));
  CHECK(!storeAllowed(intfReg(1, kIntfEn) + 2, 1));   // unaligned
  // With modeTiming=true, exact allowlist for DSI0/1 + INTF1/2 mode timing registers; unrelated registers still refused.
  for (unsigned l = 0; l < 2; ++l) {
    for (uint32_t off : {kDsiActiveH, kDsiActiveV, kDsiTotal, kDsiActiveHsync, kDsiVsyncVpos})
      CHECK(storeAllowed(dsiReg(l, off), 0x1234, -1, true));
    CHECK(storeAllowed(dsiReg(l, kDsiShadow[0]), 0, -1, true) && storeAllowed(dsiReg(l, kDsiShadow[0]), 1, -1, true) &&
          !storeAllowed(dsiReg(l, kDsiShadow[0]), 2, -1, true));
    CHECK(storeAllowed(dsiReg(l, kDsiShadow[1]), 0, -1, true) && storeAllowed(dsiReg(l, kDsiShadow[1]), 1, -1, true) &&
          !storeAllowed(dsiReg(l, kDsiShadow[1]), 2, -1, true));
    CHECK(!storeAllowed(dsiReg(l, kDsiSwReset), 1, -1, true));
  }
  for (unsigned i = 1; i <= 2; ++i) {
    for (uint32_t off : {kIntfActVStart, kIntfActVEnd, kIntfActHctl, kIntfActDataHctl, kIntfConfig2, kIntfProgDrStart}) {
      CHECK(!storeAllowed(intfReg(i, off), 0x1000) && !storeAllowed(intfReg(i, off), 0x1000, 0));
    }
    for (uint32_t off : {kIntfHsyncCtl, kIntfVsyncPeriod, kIntfVsyncWidth, kIntfDispVStart, kIntfDispVEnd,
                         kIntfActVStart, kIntfActVEnd, kIntfDispHctl, kIntfActHctl, kIntfConfig2, kIntfDataHctl,
                         kIntfActDataHctl, kIntfProgDrStart})
      CHECK(storeAllowed(intfReg(i, off), 0x1234, -1, true));
    CHECK(!storeAllowed(intfReg(i, kIntfStatus), 1, -1, true));
  }
}

static void testMm0AndProgFetch()
{
  const Mode *m144 = findMode(144), *m120 = findMode(120), *m90 = findMode(90);
  CHECK(m144 && m120 && m90 && findMode(75) == nullptr);
  // Real erhai AOP cmd-db MM0 aux: unit = 4,800,000 B/s, width = 32 B (tests/kernel/test_rpmh_cache.c:1109).
  // Independent hand-checked Linux dpu_plane.c + dpu_core_perf.c + bcm-voter.c values (HiDPI 4608x3200->2400 + 512 px cursor +
  // 120% inefficiency + 472/926 MB/s camera MM0 share):
  //   144 Hz: pri = 8,776,581,120, cur = 731,381,760 -> *1.20 = 11,409,555,456 -> +472,000 = 11,881,556 kB/s -> x=1237, y=1237
  //   120 Hz: pri = 7,838,760,960, cur = 653,230,080 -> *1.20 = 10,190,389,248 -> +472,000 = 10,662,390 kB/s -> x=1110, y=1110
  //    90 Hz: pri = 5,485,363,200, cur = 457,113,600 -> *1.20 =  7,130,972,160 -> +472,000 =  7,602,973 kB/s -> x= 791, y= 791
  const Mm0Vote v144 = encodeMm0Bcm(*m144, 4800000, 32);
  const Mm0Vote v120 = encodeMm0Bcm(*m120, 4800000, 32);
  const Mm0Vote v90 = encodeMm0Bcm(*m90, 4800000, 32);
  CHECK(v144.ok && v120.ok && v90.ok);
  CHECK(v144.abKbps == 11881556ull && v144.ibKbps == 5940778ull && v144.x == 1237u && v144.y == 1237u);
  CHECK(v120.abKbps == 10662390ull && v120.ibKbps == 5331195ull && v120.x == 1110u && v120.y == 1110u);
  CHECK(v90.abKbps == 7602973ull && v90.ibKbps == 3801487ull && v90.x == 791u && v90.y == 791u);
  CHECK(v144.x > v120.x && v120.x > v90.x);
  CHECK(v144.word == (SM8750_MM_BCM_COMMIT | SM8750_MM_BCM_VALID | (1237u << 14) | 1237u));
  const Mm0Vote sat = encodeMm0Bcm(*m144, 1000, 32);
  CHECK(sat.ok && sat.x == 0x3fffu && sat.y == 0x3fffu);
  CHECK(!encodeMm0Bcm(*m144, 0, 32).ok && !encodeMm0Bcm(*m144, 4800000, 0).ok);

  // pclk-preserving PROG_FETCH extraction & mapping across 120 <-> 144 <-> 90 round trips, plus non-+1 and active-region guards.
  cold::Image im120{}, im144{}, im90{};
  CHECK(cold::image(*m120, &im120) && cold::image(*m144, &im144) && cold::image(*m90, &im90));
  for (uint32_t lead : {1u, 12u, 24u, 26u}) {
    const uint32_t bootFetch = (im120.timing.vtotal - lead) * im120.timing.htotal + 1;
    uint64_t bootPclks = 0;
    CHECK(extractPrefetchPclks(im120.intf.vsyncPeriod, im120.intf.dispVEnd, bootFetch, &bootPclks));
    CHECK(bootPclks == uint64_t(lead) * im120.timing.htotal);
    uint32_t f144 = 0, f90 = 0, f120 = 0;
    CHECK(progFetchForPclks(bootPclks, im144.timing.vtotal, im144.timing.htotal, im144.timing.vfp, &f144));
    // Shrinking htotal (712 -> 636) scales lead lines up (ceil(lead * 712 / 636), clamped to vfp=26) to preserve prefetch time.
    uint64_t wantLead144 = (bootPclks + im144.timing.htotal - 1ull) / im144.timing.htotal;
    if (wantLead144 > im144.timing.vfp) wantLead144 = im144.timing.vfp;
    CHECK(f144 == uint32_t((im144.timing.vtotal - wantLead144) * im144.timing.htotal + 1));
    CHECK(progFetchForPclks(bootPclks, im90.timing.vtotal, im90.timing.htotal, im90.timing.vfp, &f90));
    CHECK(progFetchForPclks(bootPclks, im120.timing.vtotal, im120.timing.htotal, im120.timing.vfp, &f120));
    CHECK(f120 == bootFetch);
  }
  uint64_t pclks = 0;
  uint32_t out = 0;
  // Non-+1 (0-origin) hardware PROG_FETCH inside VFP is accepted without +1 line inflation when htotal is passed;
  // mid-line VFP starts are also accepted, while active-video values (<= dispVEnd) are rejected.
  const uint32_t noPlusOne = (im120.timing.vtotal - 24u) * im120.timing.htotal;
  CHECK(extractPrefetchPclks(im120.intf.vsyncPeriod, im120.intf.dispVEnd, noPlusOne, &pclks, im120.timing.htotal) &&
        pclks == 24ull * im120.timing.htotal);
  CHECK(extractPrefetchPclks(im120.intf.vsyncPeriod, im120.intf.dispVEnd, noPlusOne + 17u, &pclks, im120.timing.htotal) &&
        pclks == 24ull * im120.timing.htotal - 16ull);
  // Large uint32_t values must not overflow uint64_t extraction.
  CHECK(extractPrefetchPclks(0xffffffffu, 0xfffff000u, 0xffffffffu - 1024u + 1u, &pclks) && pclks == 1024ull);
  CHECK(!extractPrefetchPclks(im120.intf.vsyncPeriod, im120.intf.dispVEnd, 0, &pclks));
  CHECK(!extractPrefetchPclks(im120.intf.vsyncPeriod, im120.intf.dispVEnd, im120.intf.dispVEnd, &pclks));
  CHECK(!extractPrefetchPclks(im120.intf.vsyncPeriod, im120.intf.dispVEnd, im120.intf.vsyncPeriod + 1, &pclks));
  CHECK(!progFetchForPclks(0, im144.timing.vtotal, im144.timing.htotal, im144.timing.vfp, &out));
  CHECK(!progFetchForPclks(1024, im144.timing.vtotal, im144.timing.htotal, 0, &out));
  // Qualcomm sde_encoder_phys_vid.c:217-315 (delay_prg_fetch_start = true): 120 Hz (vbp+vsync=232 >= 84) needs 1 line;
  // 144 Hz and 90 Hz (vbp+vsync=54 < 84, vfp=26) expand to 25 lines (starting on line 2 of VFP -> 79 lines prefill).
  CHECK(maxModeHz() == 144u);
  CHECK(qcomPrefetchLeadLines(*m120) == 1u && qcomPrefetchLeadLines(*m144) == 25u && qcomPrefetchLeadLines(*m90) == 25u);
}

static bool nearMhz(uint64_t measuredMhz, uint64_t targetHz)
{
  const uint64_t nom = targetHz * 1000ull, tol = nom / 200ull;
  return measuredMhz >= nom - tol && measuredMhz <= nom + tol;
}

static void testRoundTripsAndOrdering()
{
  const Mode *m120 = findMode(120);
  model::Dpu hw;
  hw.initFromMode(*m120, kPanelPclkHz);
  hw.requireCleanDsiFlush = true;
  hw.requireDelayPrgFetch = true;
  const uint32_t bootFetch0 = hw.regs[intfReg(1, kIntfProgFetch)];
  uint64_t bootPrefetch[2] = {};
  // Start with a 120 Hz fetch floor that fails at 144 Hz until voteModeBandwidth raises it.
  hw.minFetchLineNs = 3000;
  hw.votedMinFetchLineNs = 2500;

  // Already-active 120 -> 120 must emit zero MM0 votes and zero timing stores.
  {
    const SwitchResult noop = switchMode(hw, 120, true, bootPrefetch);
    CHECK(noop.ok && noop.alreadyActive && !noop.staged && noop.activeHz == 120 && hw.stores.empty() &&
          hw.bandwidthVoteModes.empty());
  }
  // Stale sticky underrun before already-active check is cleared rather than poisoning a healthy scanout.
  {
    hw.topStatus = kUnderrunBits;
    const SwitchResult noop = switchMode(hw, 120, true, bootPrefetch);
    CHECK(noop.ok && noop.alreadyActive && !noop.staged && noop.underruns == 0 && hw.bandwidthVoteModes.empty());
  }

  // Non-+1 (0-origin) and mid-line boot PROG_FETCH must still hit the zero-vote/zero-store alreadyActive fast path
  // and must not inflate a 24-line boot lead to 25 lines after a 120 -> 144 -> 120 round trip.
  {
    cold::Image im120{};
    CHECK(cold::image(*m120, &im120));
    const uint32_t noPlusOne = (im120.timing.vtotal - 24u) * im120.timing.htotal;
    for (uint32_t startFetch : {noPlusOne, noPlusOne + 17u}) {
      model::Dpu hw0;
      hw0.initFromMode(*m120, kPanelPclkHz);
      hw0.requireCleanDsiFlush = true;
      hw0.requireDelayPrgFetch = true;
      for (unsigned i = 1; i <= 2; ++i)
        hw0.intf[i].fetch = hw0.intf[i].shadowFetch = hw0.regs[intfReg(i, kIntfProgFetch)] = startFetch;
      uint64_t boot0[2] = {};
      const SwitchResult noop0 = switchMode(hw0, 120, true, boot0);
      CHECK(noop0.ok && noop0.alreadyActive && !noop0.staged && noop0.activeHz == 120 && hw0.stores.empty() &&
            hw0.bandwidthVoteModes.empty());
      if (startFetch == noPlusOne) {
        CHECK(switchMode(hw0, 144, true, boot0).ok);
        CHECK(switchMode(hw0, 120, true, boot0).ok);
        const uint32_t want24 = (im120.timing.vtotal - 24u) * im120.timing.htotal + 1u;
        CHECK(hw0.regs[intfReg(1, kIntfProgFetch)] == want24 && hw0.regs[intfReg(2, kIntfProgFetch)] == want24);
      }
    }
  }

  // Even if boot 120 Hz had a 26-line full-VFP PROG_FETCH, SDE_FEATURE_DELAY_PRG_FETCH clamps target switches
  // to maxVfpLead = vfp - 1 (25 lines) so 144 Hz never programs 1st-VFP-line fetch.
  {
    const Mode *m144 = findMode(144);
    cold::Image im144{};
    CHECK(cold::image(*m144, &im144));
    model::Dpu hwFullVfp;
    hwFullVfp.initFromMode(*m120, kPanelPclkHz, 26u);
    hwFullVfp.requireCleanDsiFlush = true;
    uint64_t boot26[2] = {};
    const SwitchResult r144 = switchMode(hwFullVfp, 144, true, boot26);
    const uint32_t want25 = (im144.timing.vtotal - 25u) * im144.timing.htotal + 1u;
    CHECK(r144.ok && r144.activeHz == 144 && r144.underruns == 0);
    CHECK(hwFullVfp.regs[intfReg(1, kIntfProgFetch)] == want25 && hwFullVfp.regs[intfReg(2, kIntfProgFetch)] == want25);
  }

  for (unsigned round = 0; round < 50; ++round) {
    const size_t storesBeforeUp = hw.stores.size();
    const uint32_t loUp = hw.intf[1].activeWords.dispVStart / hw.intf[1].htotal;
    const uint32_t endUp = hw.intf[1].activeWords.dispVEnd / hw.intf[1].htotal;
    const uint32_t hiUp = loUp + (endUp - loUp) / 2u;
    const SwitchResult up = switchMode(hw, 144, true, bootPrefetch);
    CHECK(up.ok && up.staged && !up.alreadyActive && up.activeHz == 144 && up.underruns == 0);
    CHECK(up.fetchLatchUs == -1 && up.frmDelta == 1u && up.mdpDelta == 2u && up.urStage == 0u && up.urLine == 0u);
    CHECK(nearMhz(up.measuredMhz, 144));
    bool seenDsiTotal = false, seenDsiFlush = false, seenIntfStage = false, seenFetchStage = false;
    bool seenDrStage = false, seenCtlIntfFlush = false, seenCtlFlush = false, seenFlushOff = false, seenDbOff = false;
    uint32_t phase1Frame = 0;
    for (size_t k = storesBeforeUp; k < hw.stores.size(); ++k) {
      const auto &st = hw.stores[k];
      if (!seenDsiTotal && st.pa == dsiReg(0, kDsiTotal)) {
        CHECK(st.line >= loUp && st.line <= hiUp);
        seenDsiTotal = true;
        phase1Frame = st.frame;
      } else if (seenDsiTotal && !seenDsiFlush && st.pa == dsiReg(0, kDsiShadow[0]) && st.v == 1u) {
        CHECK(st.line >= loUp && st.line <= hiUp && st.frame == phase1Frame);
        seenDsiFlush = true;
      } else if (seenDsiFlush && !seenIntfStage && st.pa == intfReg(1, kIntfVsyncPeriod)) {
        CHECK(st.line >= loUp && st.line <= hiUp && st.frame == phase1Frame);
        seenIntfStage = true;
      } else if (seenIntfStage && !seenFetchStage && st.pa == intfReg(1, kIntfProgFetch)) {
        CHECK(st.line >= loUp && st.line <= hiUp && st.frame == phase1Frame);
        seenFetchStage = true;
      } else if (seenFetchStage && !seenDrStage && st.pa == intfReg(1, kIntfProgDrStart)) {
        CHECK(st.line >= loUp && st.line <= hiUp && st.frame == phase1Frame);
        seenDrStage = true;
      } else if (seenDrStage && !seenCtlIntfFlush && st.pa == ctlReg(0, kCtlIntfFlush) && st.v == kIntfFlushDsi) {
        CHECK(st.line >= loUp && st.line <= hiUp && st.frame == phase1Frame);
        seenCtlIntfFlush = true;
      } else if (seenCtlIntfFlush && !seenCtlFlush && st.pa == ctlReg(0, kCtlFlush) && st.v == kFlushIntf) {
        CHECK(st.line >= loUp && st.line <= hiUp && st.frame == phase1Frame);
        seenCtlFlush = true;
      } else if (seenCtlFlush && !seenFlushOff && st.pa == dsiReg(0, kDsiShadow[0]) && st.v == 0u) {
        CHECK(st.frame == phase1Frame + 1u);
        seenFlushOff = true;
      } else if (seenFlushOff && !seenDbOff && st.pa == dsiReg(0, kDsiShadow[1]) && st.v == 0u) {
        CHECK(st.frame == phase1Frame + 1u);
        seenDbOff = true;
      }
    }
    CHECK(seenDsiTotal && seenDsiFlush && seenIntfStage && seenFetchStage && seenDrStage && seenCtlIntfFlush &&
          seenCtlFlush && seenFlushOff && seenDbOff);
    // MM0 vote for 144 Hz must happen BEFORE any timing store of this switch (with settle = true).
    CHECK(!hw.bandwidthVoteModes.empty() && hw.bandwidthVoteModes.back().second == 144);
    CHECK(hw.bandwidthVoteModes.back().first == storesBeforeUp);
    CHECK(!hw.bandwidthVoteSettles.empty() && hw.bandwidthVoteSettles.back());
    CHECK(!hw.dsi[0].db && !hw.dsi[1].db && !hw.dsi[0].flushHigh && !hw.dsi[1].flushHigh);

    // Already-active 144 -> 144 performs zero timing stores and zero MM0 votes.
    const size_t storesIdle = hw.stores.size(), votesIdle = hw.bandwidthVoteModes.size();
    const SwitchResult same = switchMode(hw, 144, true, bootPrefetch);
    CHECK(same.ok && same.alreadyActive && !same.staged && same.activeHz == 144 && hw.stores.size() == storesIdle &&
          hw.bandwidthVoteModes.size() == votesIdle);

    // Also exercise 90 Hz stock DTBO mode in first round.
    if (round == 0) {
      const SwitchResult r90 = switchMode(hw, 90, true, bootPrefetch);
      CHECK(r90.ok && r90.staged && r90.activeHz == 90 && r90.underruns == 0 && nearMhz(r90.measuredMhz, 90));
      CHECK(!hw.dsi[0].db && !hw.dsi[1].db);
    }

    const size_t storesBeforeDown = hw.stores.size();
    const SwitchResult down = switchMode(hw, 120, true, bootPrefetch);
    CHECK(down.ok && down.staged && down.activeHz == 120 && down.underruns == 0);
    CHECK(nearMhz(down.measuredMhz, 120));
    // Returning to 120 Hz restores the exact original boot PROG_FETCH word without drift.
    CHECK(hw.regs[intfReg(1, kIntfProgFetch)] == bootFetch0 && hw.regs[intfReg(2, kIntfProgFetch)] == bootFetch0);
    // MM0 vote for 120 Hz must happen AFTER the slower timing latched (except when rising from 90 -> 120 on round 0).
    CHECK(!hw.bandwidthVoteModes.empty() && hw.bandwidthVoteModes.back().second == 120);
    if (round > 0) {
      CHECK(hw.bandwidthVoteModes.back().first > storesBeforeDown);
      CHECK(!hw.bandwidthVoteSettles.empty() && !hw.bandwidthVoteSettles.back());
    } else {
      CHECK(!hw.bandwidthVoteSettles.empty() && hw.bandwidthVoteSettles.back());
    }
    CHECK(!hw.dsi[0].db && !hw.dsi[1].db);
  }
  CHECK(hw.glitches == 0 && hw.midFrameTotal == 0 && hw.refused.empty());
  CHECK(hw.storesTo(intfReg(1, kIntfConfig)) == 0 && hw.storesTo(intfReg(2, kIntfConfig)) == 0);
}

static void testFailurePaths()
{
  const Mode *m120 = findMode(120);
  // 1. Failed MM0 vote leaves zero timing stores.
  {
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz);
    hw.bandwidthVoteFails = true;
    const SwitchResult r = switchMode(hw, 144);
    CHECK(!r.ok && !r.staged && hw.stores.empty() && hw.glitches == 0);
  }
  // 2. Non-zero INTF HSYNC skew is rejected with zero stores.
  {
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz);
    hw.regs[intfReg(1, kIntfHsyncSkew)] = 4;
    const SwitchResult r = switchMode(hw, 144);
    CHECK(!r.ok && !r.staged && hw.stores.empty() && hw.glitches == 0);
  }
  // 3. Underrun at 144 Hz reports failure AND truthfully reports latched activeHz == 144 so callers stay in sync.
  {
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz);
    hw.minFetchLineNs = 3000;
    hw.votedMinFetchLineNs = 3000;
    const SwitchResult r = switchMode(hw, 144);
    CHECK(!r.ok && r.staged && r.activeHz == 144 && r.underruns != 0 && !hw.dsi[0].db && !hw.dsi[1].db);
  }
  // 4. Stuck CTL_FLUSH disarms DSI_TIMING_FLUSH and drops DB_MODE back to 0 so DpuCold.h / readTiming() stay clean.
  {
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz);
    hw.flushStuck = true;
    const SwitchResult r = switchMode(hw, 144);
    CHECK(!r.ok && r.staged && r.latchUs < 0 && !hw.dsi[0].db && !hw.dsi[1].db && !hw.dsi[0].armed && !hw.dsi[1].armed);
  }
  // 5. Preemption jumping INTF1_LINE_COUNT near VSYNC or into the second half of active video just as irqOff() runs
  // is caught inside irqOff() (both via full switchMode and directly inside stageAndLatch Phase 1A/1B).
  for (unsigned jumpFromEnd : {4u, 100u}) {
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz);
    hw.preemptIrqOffOnce = jumpFromEnd;
    const SwitchResult r = switchMode(hw, 144);
    CHECK(r.ok && r.staged && r.activeHz == 144 && hw.preemptIrqOffOnce == 0 && hw.glitches == 0 && hw.midFrameTotal == 0);

    // Direct stageAndLatch preemption inside Phase 1A irqOff().
    model::Dpu hwDir;
    hwDir.initFromMode(*m120, kPanelPclkHz, 25u);
    const Mode *m144 = findMode(144);
    cold::Image im120{}, im144{};
    CHECK(cold::image(*m120, &im120) && cold::image(*m144, &im144));
    for (unsigned i = 1; i <= 2; ++i) {
      hwDir.intf[i].activeConfig2 = hwDir.intf[i].shadowConfig2 = hwDir.regs[intfReg(i, kIntfConfig2)] =
          0x1011u | kIntfConfig2DfpsMask;
      hwDir.intf[i].activeProgDrStart = hwDir.intf[i].shadowProgDrStart = hwDir.regs[intfReg(i, kIntfProgDrStart)] = 2633u;
    }
    const SavedTiming prevDir = readTiming(hwDir);
    const cold::DsiWords dsi144[2] = {im144.dsi, im144.dsi};
    const cold::IntfWords intf144[2] = {im144.intf, im144.intf};
    const uint32_t f144 = (im144.timing.vtotal - 25u) * im144.timing.htotal + 1u;
    const uint32_t fetch144[2] = {f144, f144}, dr144[2] = {2455u, 2455u};
    bool staged = false;
    int32_t lUs = -1, fUs = -1;
    const char *why = "";
    hwDir.preemptIrqOffOnce = jumpFromEnd;
    CHECK(stageAndLatch(hwDir, 0, im120.timing.vtotal, im120.timing.htotal, prevDir,
                        im144.timing.vtotal, im144.timing.htotal, im144.timing.vfp,
                        dsi144, intf144, fetch144, dr144, &staged, &lUs, &fUs, &why));
    CHECK(hwDir.preemptIrqOffOnce == 0 && hwDir.glitches == 0 && hwDir.midFrameTotal == 0 && hwDir.modeUnderruns() == 0);
  }
  // 6a. Frame N partial INTF PROG_FETCH store refusal on real-silicon 25-line boot (before CTL_FLUSH commits):
  // rolls both DSI and INTF links cleanly back to 120 Hz, clears CTL_INTF_FLUSH and DSI shadow, emits 0 glitches,
  // and recovers cleanly on subsequent switchMode(144).
  {
    cold::Image im120{};
    CHECK(cold::image(*m120, &im120));
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    hw.requireCleanDsiFlush = true;
    hw.requireDelayPrgFetch = true;
    uint64_t bootPrefetch[2] = {};
    const uint32_t origFetch = hw.regs[intfReg(1, kIntfProgFetch)];
    hw.refusePa = intfReg(2, kIntfProgFetch);
    hw.refuseAfterMatches = 0;
    hw.refuseArmed = true;
    const SwitchResult r = switchMode(hw, 144, true, bootPrefetch);
    CHECK(!r.ok && r.staged && r.activeHz == 120 && hw.ctlFlush == 0 && hw.ctlIntfFlush == 0 && hw.glitches == 0 &&
          !hw.dsi[0].db && !hw.dsi[1].db && !hw.dsi[0].armed && !hw.dsi[1].armed && !hw.dsi[0].flushHigh && !hw.dsi[1].flushHigh);
    for (unsigned l = 0; l < 2; ++l) {
      CHECK(hw.rd(dsiReg(l, kDsiTotal)) == im120.dsi.total);
      CHECK(hw.regs[intfReg(l + 1, kIntfProgFetch)] == origFetch);
      CHECK(hw.regs[intfReg(l + 1, kIntfProgDrStart)] == 2633u);
    }
    const SwitchResult rec144 = switchMode(hw, 144, true, bootPrefetch);
    CHECK(rec144.ok && rec144.activeHz == 144 && rec144.underruns == 0);
    const SwitchResult rec120 = switchMode(hw, 120, true, bootPrefetch);
    CHECK(rec120.ok && rec120.activeHz == 120 && rec120.underruns == 0);
  }
  // 6b. Frame N partial INTF PROG_FETCH store refusal on 1-line boot (armProgDynref does not touch PROG_FETCH,
  // so match 0 is Frame N of stageAndLatch): atomic rollback keeps hardware intact at 120 Hz and recovers cleanly.
  {
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz, 1u);
    hw.requireCleanDsiFlush = true;
    hw.requireDelayPrgFetch = true;
    uint64_t bootPrefetch[2] = {};
    const uint32_t origFetch = hw.regs[intfReg(1, kIntfProgFetch)];
    hw.refusePa = intfReg(2, kIntfProgFetch);
    hw.refuseAfterMatches = 0;
    hw.refuseArmed = true;
    const SwitchResult r = switchMode(hw, 144, true, bootPrefetch);
    CHECK(!r.ok && r.staged && r.activeHz == 120 && hw.ctlFlush == 0 && hw.ctlIntfFlush == 0 && hw.glitches == 0 &&
          !hw.dsi[0].db && !hw.dsi[1].db && !hw.dsi[0].armed && !hw.dsi[1].armed);
    CHECK(hw.regs[intfReg(1, kIntfProgFetch)] == origFetch && hw.regs[intfReg(2, kIntfProgFetch)] == origFetch);
    CHECK(hw.regs[intfReg(1, kIntfProgDrStart)] == hw.regs[intfReg(2, kIntfProgDrStart)]);
    const SwitchResult rec144 = switchMode(hw, 144, true, bootPrefetch);
    CHECK(rec144.ok && rec144.activeHz == 144 && rec144.underruns == 0);
  }
  // 6c. Frame N partial DSI store refusal (DSI1 TOTAL refused after DSI0 staged, before INTF/CTL_FLUSH):
  // restores both links' previous DSI words, disarms DSI shadow without touching CTL_FLUSH, keeps hardware
  // intact at 120 Hz (including cold-capture consistency), and recovers.
  {
    cold::Image im120{};
    CHECK(cold::image(*m120, &im120));
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    hw.requireCleanDsiFlush = true;
    hw.requireDelayPrgFetch = true;
    hw.refusePa = dsiReg(1, kDsiTotal);
    hw.refuseAfterMatches = 0;
    hw.refuseArmed = true;
    const SwitchResult r = switchMode(hw, 144, true);
    CHECK(!r.ok && r.staged && r.activeHz == 120 && hw.glitches == 0 && !hw.dsi[0].db && !hw.dsi[1].db &&
          !hw.dsi[0].armed && !hw.dsi[1].armed);
    CHECK(hw.ctlFlush == 0);
    for (unsigned l = 0; l < 2; ++l) {
      CHECK(hw.rd(dsiReg(l, kDsiActiveH)) == im120.dsi.activeH);
      CHECK(hw.rd(dsiReg(l, kDsiActiveV)) == im120.dsi.activeV);
      CHECK(hw.rd(dsiReg(l, kDsiTotal)) == im120.dsi.total);
      CHECK(hw.rd(dsiReg(l, kDsiActiveHsync)) == im120.dsi.activeHsync);
      CHECK(hw.rd(dsiReg(l, kDsiVsyncVpos)) == im120.dsi.vsyncVpos);
    }
    const SwitchResult rec = switchMode(hw, 144, true);
    CHECK(rec.ok && rec.activeHz == 144 && rec.underruns == 0);
  }
  // 6d. Frame N CTL_INTF_FLUSH and CTL_FLUSH store refusals (after armProgDynref match 0, refuse stageAndLatch match 1):
  // neither may commit CTL_FLUSH; both roll back DSI0/1 + INTF1/2 + PROG_FETCH + PROG_DR_START cleanly at 120 Hz.
  for (uint64_t refuseReg : {ctlReg(0, kCtlIntfFlush), ctlReg(0, kCtlFlush)}) {
    cold::Image im120{};
    CHECK(cold::image(*m120, &im120));
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    hw.requireCleanDsiFlush = true;
    hw.requireDelayPrgFetch = true;
    const uint32_t origFetch = hw.regs[intfReg(1, kIntfProgFetch)];
    hw.refusePa = refuseReg;
    hw.refuseAfterMatches = 1;
    hw.refuseArmed = true;
    const SwitchResult r = switchMode(hw, 144, true);
    CHECK(!r.ok && r.staged && r.activeHz == 120 && hw.ctlFlush == 0 && hw.ctlIntfFlush == 0 && hw.glitches == 0 &&
          !hw.dsi[0].db && !hw.dsi[1].db && !hw.dsi[0].armed && !hw.dsi[1].armed && !hw.dsi[0].flushHigh && !hw.dsi[1].flushHigh);
    for (unsigned l = 0; l < 2; ++l) {
      CHECK(hw.rd(dsiReg(l, kDsiTotal)) == im120.dsi.total);
      CHECK(hw.regs[intfReg(l + 1, kIntfVsyncPeriod)] == im120.intf.vsyncPeriod);
      CHECK(hw.regs[intfReg(l + 1, kIntfProgFetch)] == origFetch);
      CHECK(hw.regs[intfReg(l + 1, kIntfProgDrStart)] == 2633u);
    }
    const SwitchResult rec = switchMode(hw, 144, true);
    CHECK(rec.ok && rec.activeHz == 144 && rec.underruns == 0);
  }
  // 7. stageAndLatch CTL_FLUSH timeout after armProgDynref succeeds (flushStuckAfter = 1): drops DSI shadow cleanly,
  // recovers once un-stuck, and a misaligned PROG_DR_START with PROG_DYNREF active does not short-circuit via alreadyActive.
  {
    model::Dpu hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    hw.requireCleanDsiFlush = true;
    hw.requireDelayPrgFetch = true;
    hw.flushStuckAfter = 1;   // 1 = armProgDynref succeeds -> stuck on stageAndLatch CTL_FLUSH
    const SwitchResult r = switchMode(hw, 144);
    CHECK(!r.ok && r.staged && r.latchUs < 0 && !hw.dsi[0].db && !hw.dsi[1].db && !hw.dsi[0].armed && !hw.dsi[1].armed);
    hw.flushStuck = false;
    const SwitchResult drained = switchMode(hw, 144);
    CHECK(drained.ok && drained.activeHz == 144 && drained.progDrStart == 2455u &&
          hw.intf[1].activeProgDrStart == 2455u && drained.underruns == 0);
    for (unsigned i = 1; i <= 2; ++i)
      hw.intf[i].activeProgDrStart = hw.intf[i].shadowProgDrStart = hw.regs[intfReg(i, kIntfProgDrStart)] = 2454u;
    const SwitchResult healed = switchMode(hw, 144);
    CHECK(healed.ok && healed.staged && !healed.alreadyActive && healed.activeHz == 144 && healed.progDrStart == 2455u &&
          hw.intf[1].activeProgDrStart == 2455u && healed.underruns == 0);
  }
}

static void testAblActiveWindowAndShortVbpPrefill()
{
  // Reproduces real Qualcomm SM8750 ABL boot state at 120 Hz: 1-line PROG_FETCH (vbp+vsync = 232 >= 84),
  // INTF_CONFIG ACTIVE_H_ENABLE | ACTIVE_V_ENABLE enabled with 120 Hz active window registers, and a 79-line
  // prefill floor (which fails if 144/90 Hz only kept boot's 1-2 line lead or left stale 120 Hz INTF_ACTIVE_*).
  const Mode *m120 = findMode(120), *m144 = findMode(144), *m90 = findMode(90);
  cold::Image im120{}, im144{}, im90{};
  CHECK(cold::image(*m120, &im120) && cold::image(*m144, &im144) && cold::image(*m90, &im90));

  model::Dpu hw;
  hw.initFromMode(*m120, kPanelPclkHz, 1u);
  hw.enableAblActiveWindow(*m120);
  hw.minPrefillLines = 55u;
  hw.requireProgDynrefOnHvChange = true;
  hw.requireCleanDsiFlush = true;
  hw.requireDelayPrgFetch = true;
  const uint32_t bootFetch1 = hw.regs[intfReg(1, kIntfProgFetch)];
  uint64_t bootPrefetch[2] = {};

  // 120 -> 144 Hz: pre-arms PROG_DYNREF + PROG_DR_START=2657, expands PROG_FETCH to 25 lines (dr=2455),
  // updates INTF_ACTIVE_* to 144 Hz, waits >= 2000 us after latch before DB_MODE = 0.
  const size_t before144 = hw.stores.size();
  const SwitchResult r144 = switchMode(hw, 144, true, bootPrefetch);
  CHECK(r144.ok && r144.staged && r144.activeHz == 144 && r144.underruns == 0 && r144.latchUnderruns == 0 &&
        r144.steadyUnderruns == 0);
  const uint32_t wantFetch144 = (im144.timing.vtotal - 25u) * im144.timing.htotal + 1u;
  const uint32_t wantDr144 = progDrStartForFetch(wantFetch144, im144.timing.htotal, im144.timing.vtotal, im144.timing.vfp);
  const uint32_t wantDr120 = progDrStartForFetch(bootFetch1, im120.timing.htotal, im120.timing.vtotal, im120.timing.vfp);
  CHECK(wantDr144 == 2455u && wantDr120 == 2657u);
  for (unsigned i = 1; i <= 2; ++i) {
    CHECK(hw.regs[intfReg(i, kIntfProgFetch)] == wantFetch144);
    CHECK(hw.intf[i].lastMdpVfpLead == 25u);
    CHECK(hw.intf[i].activeConfig2 == (0x1011u | kIntfConfig2DfpsMask));
    CHECK(hw.intf[i].activeProgDrStart == wantDr144);
    CHECK(hw.intf[i].actVStart == im144.intf.dispVStart && hw.intf[i].actVEnd == im144.intf.dispVEnd);
    CHECK(hw.intf[i].actHctl == im144.intf.dispHctl);
  }
  uint64_t flushNs = 0, dbOff0Ns = 0, dbOff1Ns = 0;
  bool seenDsiFlush = false;
  for (size_t k = before144; k < hw.stores.size(); ++k) {
    if (hw.stores[k].pa == dsiReg(1, kDsiShadow[0]) && hw.stores[k].v == 1) seenDsiFlush = true;
    if (seenDsiFlush && !flushNs && hw.stores[k].pa == ctlReg(0, kCtlFlush) && hw.stores[k].v == kFlushIntf)
      flushNs = hw.stores[k].ns;
    if (hw.stores[k].pa == dsiReg(0, kDsiShadow[1]) && hw.stores[k].v == 0) dbOff0Ns = hw.stores[k].ns;
    if (hw.stores[k].pa == dsiReg(1, kDsiShadow[1]) && hw.stores[k].v == 0) dbOff1Ns = hw.stores[k].ns;
  }
  CHECK(flushNs > 0 && dbOff0Ns >= flushNs + uint64_t(kDfpsDbDisableDelayUs) * 1000ull && dbOff1Ns >= dbOff0Ns);

  // 144 -> 90 Hz: keeps 25-line PROG_FETCH (dr=2455, 79 lines prefill) and updates INTF_ACTIVE_* to 90 Hz.
  const SwitchResult r90 = switchMode(hw, 90, true, bootPrefetch);
  CHECK(r90.ok && r90.staged && r90.activeHz == 90 && r90.underruns == 0);
  const uint32_t wantFetch90 = (im90.timing.vtotal - 25u) * im90.timing.htotal + 1u;
  for (unsigned i = 1; i <= 2; ++i) {
    CHECK(hw.regs[intfReg(i, kIntfProgFetch)] == wantFetch90);
    CHECK(hw.intf[i].lastMdpVfpLead == 25u);
    CHECK(hw.intf[i].activeProgDrStart == 2455u);
    CHECK(hw.intf[i].actVStart == im90.intf.dispVStart && hw.intf[i].actVEnd == im90.intf.dispVEnd);
    CHECK(hw.intf[i].actHctl == im90.intf.dispHctl);
  }

  // 90 -> 120 Hz: restores exact 1-line boot PROG_FETCH (dr=2657) and 120 Hz INTF_ACTIVE_* registers.
  const SwitchResult r120 = switchMode(hw, 120, true, bootPrefetch);
  CHECK(r120.ok && r120.staged && r120.activeHz == 120 && r120.underruns == 0);
  for (unsigned i = 1; i <= 2; ++i) {
    CHECK(hw.regs[intfReg(i, kIntfProgFetch)] == bootFetch1);
    CHECK(hw.intf[i].activeProgDrStart == wantDr120);
    CHECK(hw.intf[i].actVStart == im120.intf.dispVStart && hw.intf[i].actVEnd == im120.intf.dispVEnd);
    CHECK(hw.intf[i].actHctl == im120.intf.dispHctl);
  }

  // 120 -> 144 Hz again: confirms repeatable round trips without drift or extra pre-arm flushes.
  const SwitchResult r144b = switchMode(hw, 144, true, bootPrefetch);
  CHECK(r144b.ok && r144b.staged && r144b.activeHz == 144 && r144b.underruns == 0);
  CHECK(hw.glitches == 0 && hw.midFrameTotal == 0 && hw.refused.empty());

  // Negative check: staging a 120 -> 144 Hz H/V change directly without pre-arming PROG_DYNREF trips the underrun model.
  {
    model::Dpu hwNoArm;
    hwNoArm.initFromMode(*m120, kPanelPclkHz, 1u);
    hwNoArm.enableAblActiveWindow(*m120);
    hwNoArm.requireProgDynrefOnHvChange = true;
    const SavedTiming prev = readTiming(hwNoArm);
    const cold::DsiWords dsi[2] = {im144.dsi, im144.dsi};
    const cold::IntfWords intf[2] = {im144.intf, im144.intf};
    const uint32_t fetch[2] = {wantFetch144, wantFetch144};
    const uint32_t dr[2] = {wantDr144, wantDr144};
    bool staged = false;
    int32_t latchUs = -1, fetchLatchUs = -1;
    const char *why = "";
    CHECK(stageAndLatch(hwNoArm, 0, im120.timing.vtotal, im120.timing.htotal, prev,
                        im144.timing.vtotal, im144.timing.htotal, im144.timing.vfp,
                        dsi, intf, fetch, dr, &staged, &latchUs, &fetchLatchUs, &why));
    CHECK(hwNoArm.modeUnderruns() == kUnderrunBits);
  }

  // Same-rate prefetch correction: if hardware is already at 144 Hz with an under-sized 1-line PROG_FETCH,
  // switchMode(144) must NOT short-circuit via alreadyActive — it stages 25-line PROG_FETCH (Frame N still finishes
  // with the old 1-line fetch under panel_vsync double-buffering, then steadyUnderruns drops to 0) and subsequent
  // switchMode(144) hits the zero-store alreadyActive fast path with 0 underruns.
  {
    model::Dpu hwUnder;
    hwUnder.initFromMode(*m144, kPanelPclkHz, 1u);
    hwUnder.enableAblActiveWindow(*m144);
    hwUnder.minPrefillLines = 79u;
    const SwitchResult healed = switchMode(hwUnder, 144, true);
    CHECK(!healed.ok && healed.staged && !healed.alreadyActive && healed.activeHz == 144 &&
          healed.latchUnderruns == kUnderrunBits && healed.steadyUnderruns == 0);
    for (unsigned i = 1; i <= 2; ++i) CHECK(hwUnder.regs[intfReg(i, kIntfProgFetch)] == wantFetch144);
    // Once healed, a repeat 144 -> 144 request hits the zero-store alreadyActive fast path.
    const size_t storesAfter = hwUnder.stores.size();
    const SwitchResult steady = switchMode(hwUnder, 144, true);
    CHECK(steady.ok && steady.alreadyActive && !steady.staged && steady.underruns == 0 && hwUnder.stores.size() == storesAfter);
    CHECK(hwUnder.glitches == 0 && hwUnder.midFrameTotal == 0 && hwUnder.refused.empty());
  }
}

static void testLiveSiliconAblBootAndSiliconRunRegressions()
{
  // Exact live OnePlus Pad 2 Pro ABL boot registers:
  // cfg = 0x80800000, cfg2 = 0x00001111, fetch = 0x001c9b09 (2633 * 712 + 1 = 25-line lead), dr = 0, actV = actH = 0.
  const Mode *m120 = findMode(120), *m144 = findMode(144), *m90 = findMode(90);
  cold::Image im120{}, im144{}, im90{};
  CHECK(cold::image(*m120, &im120) && cold::image(*m144, &im144) && cold::image(*m90, &im90));

  model::Dpu hw;
  hw.initFromMode(*m120, kPanelPclkHz, 25u);
  for (unsigned i = 1; i <= 2; ++i) {
    hw.regs[intfReg(i, kIntfConfig)] = 0x80800000u;
    hw.regs[intfReg(i, kIntfConfig2)] = 0x00001111u;
    hw.intf[i].activeConfig2 = hw.intf[i].shadowConfig2 = 0x00001111u;
  }
  CHECK(hw.regs[intfReg(1, kIntfProgFetch)] == 0x001c9b09u);
  hw.minPrefillLines = 79u;
  hw.requireProgDynrefOnHvChange = true;
  hw.requireCleanDsiFlush = true;
  hw.requireDelayPrgFetch = true;
  uint64_t bootPrefetch[2] = {};

  unsigned prevHz = 120u;
  for (unsigned hz : {144u, 90u, 144u, 120u, 90u, 120u}) {
    const int32_t prevBudgetUs = prevHz == 144u ? 7100 : (prevHz == 120u ? 8500 : 11200);
    const int32_t targetBudgetUs = hz == 144u ? 7100 : (hz == 120u ? 8500 : 11200);
    const int32_t minLatchUs = (prevBudgetUs / 2) + (targetBudgetUs * 3) / 4;
    const int32_t maxTwoFramesUs = prevBudgetUs + targetBudgetUs;
    const SwitchResult r = switchMode(hw, hz, true, bootPrefetch);
    CHECK(r.ok && r.staged && r.activeHz == hz && r.underruns == 0 && r.latchUnderruns == 0 && r.steadyUnderruns == 0);
    CHECK(r.fetchLatchUs == -1 && r.frmDelta == 1u && r.mdpDelta == 2u && r.urStage == 0u && r.urLine == 0u);
    CHECK(r.latchUs >= minLatchUs && r.latchUs < maxTwoFramesUs);
    CHECK(!hw.dsi[0].db && !hw.dsi[1].db && !hw.dsi[0].armed && !hw.dsi[1].armed &&
          !hw.dsi[0].flushHigh && !hw.dsi[1].flushHigh);
    if (hz == 144u) {
      CHECK(r.progDrStart == 2455u &&
            hw.regs[intfReg(1, kIntfProgFetch)] == (im144.timing.vtotal - 25u) * im144.timing.htotal + 1u);
    }
    if (hz == 120u) CHECK(r.progDrStart == 2633u && hw.regs[intfReg(1, kIntfProgFetch)] == 0x001c9b09u);
    if (hz == 90u) CHECK(r.progDrStart == 2455u);
    prevHz = hz;
  }
  CHECK(hw.glitches == 0 && hw.midFrameTotal == 0 && hw.refused.empty());

  // Negative regression 1 (Run #2a 10ccd5cd bug): programming 26-line full-VFP PROG_FETCH (1,560,745, line 2454 =
  // 1st VFP line) at 144 Hz violates SM8750 SDE_FEATURE_DELAY_PRG_FETCH and raises INTF1+INTF2 underrun (0x14000000);
  // same-rate switchMode(144) must NOT short-circuit via alreadyActive and must clamp it back to 25 lines.
  {
    model::Dpu badDelay;
    badDelay.initFromMode(*m144, kPanelPclkHz, 26u);
    badDelay.requireDelayPrgFetch = true;
    badDelay.clearModeUnderruns();
    Frames edge{};
    CHECK(waitFrameEdge(badDelay, kLatchTimeoutUs, &edge));
    CHECK(badDelay.glitches > 0 && badDelay.modeUnderruns() == kUnderrunBits);
    const SwitchResult clamp = switchMode(badDelay, 144, true);
    const uint32_t want25 = (im144.timing.vtotal - 25u) * im144.timing.htotal + 1u;
    CHECK(clamp.staged && !clamp.alreadyActive && clamp.steadyUnderruns == 0);
    CHECK(badDelay.regs[intfReg(1, kIntfProgFetch)] == want25 && badDelay.regs[intfReg(2, kIntfProgFetch)] == want25);
    const SwitchResult steady = switchMode(badDelay, 144, true);
    CHECK(steady.ok && steady.alreadyActive && steady.underruns == 0);
  }

  // Negative regression 2 (Run #2b 10ccd5cd & Run #5 v11 bug):
  // (a) omitting DSI_TIMING_FLUSH = 0 after switch #1 leaves flushHigh == true into switch #2 (0x14000000);
  // (b) holding both DB_MODE = 1 and DSI_TIMING_FLUSH = 1 across panel_vsync #2 (10ccd5cd bug) triggers 0x14000000.
  for (bool holdAcrossPv2 : {false, true}) {
    model::Dpu badFlush;
    badFlush.initFromMode(*m120, kPanelPclkHz, 25u);
    badFlush.requireCleanDsiFlush = true;
    for (unsigned i = 1; i <= 2; ++i) {
      badFlush.intf[i].activeConfig2 = badFlush.intf[i].shadowConfig2 = badFlush.regs[intfReg(i, kIntfConfig2)] =
          0x00001111u | kIntfConfig2DfpsMask;
      badFlush.intf[i].activeProgDrStart = badFlush.intf[i].shadowProgDrStart = badFlush.regs[intfReg(i, kIntfProgDrStart)] = 2633u;
    }
    CHECK(waitLines(badFlush, 232, 400, im120.timing.vtotal, kLatchTimeoutUs, lineNsFor(im120.timing.htotal)));
    badFlush.clearModeUnderruns();
    const uint32_t f144 = (im144.timing.vtotal - 25u) * im144.timing.htotal + 1u;
    for (unsigned l = 0; l < 2; ++l) {
      badFlush.wrMode(dsiReg(l, kDsiShadow[1]), 1);
      badFlush.wrMode(dsiReg(l, kDsiActiveH), im144.dsi.activeH);
      badFlush.wrMode(dsiReg(l, kDsiActiveV), im144.dsi.activeV);
      badFlush.wrMode(dsiReg(l, kDsiTotal), im144.dsi.total);
      badFlush.wrMode(dsiReg(l, kDsiActiveHsync), im144.dsi.activeHsync);
      badFlush.wrMode(dsiReg(l, kDsiVsyncVpos), im144.dsi.vsyncVpos);
      badFlush.wrMode(dsiReg(l, kDsiShadow[0]), 1);
      const unsigned i = l + 1;
      badFlush.wrMode(intfReg(i, kIntfHsyncCtl), im144.intf.hsyncCtl);
      badFlush.wrMode(intfReg(i, kIntfVsyncPeriod), im144.intf.vsyncPeriod);
      badFlush.wrMode(intfReg(i, kIntfVsyncWidth), im144.intf.vsyncWidth);
      badFlush.wrMode(intfReg(i, kIntfDispVStart), im144.intf.dispVStart);
      badFlush.wrMode(intfReg(i, kIntfDispVEnd), im144.intf.dispVEnd);
      badFlush.wrMode(intfReg(i, kIntfDispHctl), im144.intf.dispHctl);
      badFlush.wrMode(intfReg(i, kIntfDataHctl), im144.intf.dataHctl);
      badFlush.wrMode(intfReg(i, kIntfProgFetch), f144);
      badFlush.wrMode(intfReg(i, kIntfProgDrStart), 2455u);
    }
    badFlush.wrMode(ctlReg(0, kCtlIntfFlush), kIntfFlushDsi);
    badFlush.wrMode(ctlReg(0, kCtlFlush), kFlushIntf);
    Frames e1{};
    CHECK(waitFrameEdge(badFlush, kLatchTimeoutUs, &e1));
    if (holdAcrossPv2) {
      // Bug: wait for waitFlush + delayUs (past panel_vsync #2) with both DB_MODE=1 and TIMING_FLUSH=1 still high.
      CHECK(waitFlush(badFlush, 0, kFlushIntf, kLatchTimeoutUs, SpinFlushPoll{}) >= 0);
      badFlush.delayUs(kDfpsDbDisableDelayUs);
      CHECK(badFlush.glitches > 0 && badFlush.modeUnderruns() == kUnderrunBits);
    } else {
      // Bug: clear ONLY DB_MODE = 0, leaving DSI_TIMING_FLUSH = 1 (flushHigh == true).
      for (unsigned l = 0; l < 2; ++l) badFlush.wrMode(dsiReg(l, kDsiShadow[1]), 0);
      CHECK(waitFlush(badFlush, 0, kFlushIntf, kLatchTimeoutUs, SpinFlushPoll{}) >= 0);
      CHECK(badFlush.modeUnderruns() == 0 && badFlush.dsi[0].flushHigh && badFlush.dsi[1].flushHigh);
      // Switch #2 mutates DSI timing with DB_MODE = 1 while flushHigh is still 1 -> underrun.
      for (unsigned l = 0; l < 2; ++l) {
        badFlush.wrMode(dsiReg(l, kDsiShadow[1]), 1);
        badFlush.wrMode(dsiReg(l, kDsiTotal), im90.dsi.total);
      }
      CHECK(badFlush.glitches > 0 && badFlush.modeUnderruns() == kUnderrunBits);
    }
  }

  // Negative regression 3 (live silicon Run #4 bug): staging INTF1/2 + CTL_FLUSH in 120 Hz Frame N without staging
  // DSI0/1 switches INTF to 144 Hz at panel_vsync #1 while DSI stays at 120 Hz -> DSI/INTF mismatch glitch + underrun.
  {
    model::Dpu badSplit;
    badSplit.initFromMode(*m120, kPanelPclkHz, 25u);
    for (unsigned i = 1; i <= 2; ++i) {
      badSplit.intf[i].activeConfig2 = badSplit.intf[i].shadowConfig2 = badSplit.regs[intfReg(i, kIntfConfig2)] =
          0x00001111u | kIntfConfig2DfpsMask;
      badSplit.intf[i].activeProgDrStart = badSplit.intf[i].shadowProgDrStart = badSplit.regs[intfReg(i, kIntfProgDrStart)] = 2633u;
    }
    CHECK(waitLines(badSplit, 232, 400, im120.timing.vtotal, kLatchTimeoutUs, lineNsFor(im120.timing.htotal)));
    badSplit.clearModeUnderruns();
    for (unsigned l = 0; l < 2; ++l) {
      const unsigned i = l + 1;
      badSplit.wrMode(intfReg(i, kIntfHsyncCtl), im144.intf.hsyncCtl);
      badSplit.wrMode(intfReg(i, kIntfVsyncPeriod), im144.intf.vsyncPeriod);
      badSplit.wrMode(intfReg(i, kIntfVsyncWidth), im144.intf.vsyncWidth);
      badSplit.wrMode(intfReg(i, kIntfDispVStart), im144.intf.dispVStart);
      badSplit.wrMode(intfReg(i, kIntfDispVEnd), im144.intf.dispVEnd);
      badSplit.wrMode(intfReg(i, kIntfDispHctl), im144.intf.dispHctl);
      badSplit.wrMode(intfReg(i, kIntfDataHctl), im144.intf.dataHctl);
    }
    badSplit.wrMode(ctlReg(0, kCtlIntfFlush), kIntfFlushDsi);
    badSplit.wrMode(ctlReg(0, kCtlFlush), kFlushIntf);
    Frames eSplit{};
    CHECK(waitFrameEdge(badSplit, kLatchTimeoutUs, &eSplit));
    CHECK(badSplit.glitches > 0 && badSplit.modeUnderruns() == kUnderrunBits);
  }

  // Negative regression 4 (live silicon Run #5 bug): dr = fetchLine - 1 (2454 < 2455) on 144 -> 120 Hz defers INTF
  // by 1 frame relative to DSI (raising 0x14000000), whereas aligned dr = fetchLine (2455) latches cleanly at panel_vsync #1.
  for (uint32_t drVal : {2454u, 2455u}) {
    model::Dpu drCase;
    drCase.initFromMode(*m144, kPanelPclkHz, 25u);
    drCase.requireCleanDsiFlush = true;
    drCase.requireDelayPrgFetch = true;
    for (unsigned i = 1; i <= 2; ++i) {
      drCase.intf[i].activeConfig2 = drCase.intf[i].shadowConfig2 = drCase.regs[intfReg(i, kIntfConfig2)] =
          0x00001111u | kIntfConfig2DfpsMask;
      drCase.intf[i].activeProgDrStart = drCase.intf[i].shadowProgDrStart = drCase.regs[intfReg(i, kIntfProgDrStart)] = drVal;
    }
    const SavedTiming prev144 = readTiming(drCase);
    const cold::DsiWords dsi120[2] = {im120.dsi, im120.dsi};
    const cold::IntfWords intf120[2] = {im120.intf, im120.intf};
    const uint32_t fetch120[2] = {0x001c9b09u, 0x001c9b09u}, dr120[2] = {2633u, 2633u};
    bool staged = false;
    int32_t lUs = -1, fUs = -1;
    const char *why = "";
    drCase.clearModeUnderruns();
    CHECK(stageAndLatch(drCase, 0, im144.timing.vtotal, im144.timing.htotal, prev144,
                        im120.timing.vtotal, im120.timing.htotal, im120.timing.vfp,
                        dsi120, intf120, fetch120, dr120, &staged, &lUs, &fUs, &why));
    if (drVal == 2454u) {
      CHECK(drCase.glitches > 0 && drCase.modeUnderruns() == kUnderrunBits);
    } else {
      CHECK(drCase.glitches == 0 && drCase.modeUnderruns() == 0 && lUs > 8500 && lUs < 16000);
    }
  }

  // Negative regression 5 (live silicon Run #6 v12 bug): omitting PROG_FETCH in Frame N on 90 -> 120 Hz and waiting
  // for CTL_FLUSH[31] == 0 first leaves 90 Hz's 2,484,461 (> 120 Hz's 1,892,496) active after panel_vsync #1, so
  // mdp_vsync #2 never fires and waitFlush deadlocks (< 0) until PROG_FETCH is lowered and crosses panel_vsync.
  {
    model::Dpu dead90;
    dead90.initFromMode(*m90, kPanelPclkHz, 25u);
    for (unsigned i = 1; i <= 2; ++i) {
      dead90.intf[i].activeConfig2 = dead90.intf[i].shadowConfig2 = dead90.regs[intfReg(i, kIntfConfig2)] =
          0x00001111u | kIntfConfig2DfpsMask;
      dead90.intf[i].activeProgDrStart = dead90.intf[i].shadowProgDrStart = dead90.regs[intfReg(i, kIntfProgDrStart)] = 2455u;
    }
    CHECK(waitLines(dead90, 54, 400, im90.timing.vtotal, kLatchTimeoutUs, lineNsFor(im90.timing.htotal)));
    dead90.clearModeUnderruns();
    for (unsigned l = 0; l < 2; ++l) {
      dead90.wrMode(dsiReg(l, kDsiShadow[1]), 1);
      dead90.wrMode(dsiReg(l, kDsiActiveH), im120.dsi.activeH);
      dead90.wrMode(dsiReg(l, kDsiActiveV), im120.dsi.activeV);
      dead90.wrMode(dsiReg(l, kDsiTotal), im120.dsi.total);
      dead90.wrMode(dsiReg(l, kDsiActiveHsync), im120.dsi.activeHsync);
      dead90.wrMode(dsiReg(l, kDsiVsyncVpos), im120.dsi.vsyncVpos);
      dead90.wrMode(dsiReg(l, kDsiShadow[0]), 1);
      const unsigned i = l + 1;
      dead90.wrMode(intfReg(i, kIntfHsyncCtl), im120.intf.hsyncCtl);
      dead90.wrMode(intfReg(i, kIntfVsyncPeriod), im120.intf.vsyncPeriod);
      dead90.wrMode(intfReg(i, kIntfVsyncWidth), im120.intf.vsyncWidth);
      dead90.wrMode(intfReg(i, kIntfDispVStart), im120.intf.dispVStart);
      dead90.wrMode(intfReg(i, kIntfDispVEnd), im120.intf.dispVEnd);
      dead90.wrMode(intfReg(i, kIntfDispHctl), im120.intf.dispHctl);
      dead90.wrMode(intfReg(i, kIntfDataHctl), im120.intf.dataHctl);
    }
    dead90.wrMode(ctlReg(0, kCtlIntfFlush), kIntfFlushDsi);
    dead90.wrMode(ctlReg(0, kCtlFlush), kFlushIntf);
    CHECK(waitFlush(dead90, 0, kFlushIntf, kLatchTimeoutUs, SpinFlushPoll{}) < 0);
    for (unsigned i = 1; i <= 2; ++i) dead90.wrMode(intfReg(i, kIntfProgFetch), 0x001c9b09u);
    CHECK(waitFlush(dead90, 0, kFlushIntf, kLatchTimeoutUs, SpinFlushPoll{}) >= 0);
  }

  // Negative regression 6 (live silicon Run #8 v14 bug): deferring INTF_PROG_FETCH_START write to Frame N+1 active
  // video leaves panel_vsync-double-buffered PROG_FETCH at the previous mode's value throughout Frame N+1:
  //   - On 144 -> 90 Hz: old 1,561,381 fires mdp_vsync mid-active-video at line 1536 (df 2/3, ur 0x14000000, >24 ms);
  //   - On 90 -> 120 Hz: old 2,484,461 > 1,892,496 skips mdp_vsync in Frame N+1, then new 1,874,697 latches at
  //     panel_vsync #2 (df 2/2, >24 ms, 0 underruns because 120 Hz has 232 VBP+VSYNC lines >= 79 prefill lines).
  for (bool to90 : {true, false}) {
    const Mode *srcMode = to90 ? m144 : m90;
    const cold::Image &srcIm = to90 ? im144 : im90;
    const cold::Image &dstIm = to90 ? im90 : im120;
    const uint32_t wantFetchDst = (dstIm.timing.vtotal - 25u) * dstIm.timing.htotal + 1u;
    const uint32_t dstLo = dstIm.intf.dispVStart / dstIm.timing.htotal;
    model::Dpu v14;
    v14.initFromMode(*srcMode, kPanelPclkHz, 25u);
    v14.minPrefillLines = 79u;
    for (unsigned i = 1; i <= 2; ++i) {
      v14.regs[intfReg(i, kIntfConfig)] = 0x80800000u;
      v14.intf[i].activeConfig2 = v14.intf[i].shadowConfig2 = v14.regs[intfReg(i, kIntfConfig2)] =
          0x00001111u | kIntfConfig2DfpsMask;
      v14.intf[i].activeProgDrStart = v14.intf[i].shadowProgDrStart = v14.regs[intfReg(i, kIntfProgDrStart)] = 2455u;
    }
    CHECK(waitLines(v14, 54, 400, srcIm.timing.vtotal, kLatchTimeoutUs, lineNsFor(srcIm.timing.htotal)));
    v14.clearModeUnderruns();
    const uint32_t fBefore = v14.rd(intfReg(1, kIntfFrameCount));
    const uint32_t mBefore = v14.rd(intfReg(1, kIntfMdpFrameCount));
    const uint64_t t0 = v14.nowUs();
    for (unsigned l = 0; l < 2; ++l) {
      v14.wrMode(dsiReg(l, kDsiShadow[1]), 1);
      v14.wrMode(dsiReg(l, kDsiActiveH), dstIm.dsi.activeH);
      v14.wrMode(dsiReg(l, kDsiActiveV), dstIm.dsi.activeV);
      v14.wrMode(dsiReg(l, kDsiTotal), dstIm.dsi.total);
      v14.wrMode(dsiReg(l, kDsiActiveHsync), dstIm.dsi.activeHsync);
      v14.wrMode(dsiReg(l, kDsiVsyncVpos), dstIm.dsi.vsyncVpos);
      v14.wrMode(dsiReg(l, kDsiShadow[0]), 1);
      const unsigned i = l + 1;
      v14.wrMode(intfReg(i, kIntfHsyncCtl), dstIm.intf.hsyncCtl);
      v14.wrMode(intfReg(i, kIntfVsyncPeriod), dstIm.intf.vsyncPeriod);
      v14.wrMode(intfReg(i, kIntfVsyncWidth), dstIm.intf.vsyncWidth);
      v14.wrMode(intfReg(i, kIntfDispVStart), dstIm.intf.dispVStart);
      v14.wrMode(intfReg(i, kIntfDispVEnd), dstIm.intf.dispVEnd);
      v14.wrMode(intfReg(i, kIntfDispHctl), dstIm.intf.dispHctl);
      v14.wrMode(intfReg(i, kIntfDataHctl), dstIm.intf.dataHctl);
    }
    v14.wrMode(ctlReg(0, kCtlIntfFlush), kIntfFlushDsi);
    v14.wrMode(ctlReg(0, kCtlFlush), kFlushIntf);
    while (v14.rd(intfReg(1, kIntfFrameCount)) == fBefore) v14.delayUs(10);
    // Reproduce v14's Frame N+1 active-video PROG_FETCH write (line >= dstLo while CTL_FLUSH[31] == 1).
    CHECK(waitLines(v14, dstLo, dstLo + 100u, dstIm.timing.vtotal, kLatchTimeoutUs, lineNsFor(dstIm.timing.htotal), SpinFlushPoll{}));
    for (unsigned i = 1; i <= 2; ++i) v14.wrMode(intfReg(i, kIntfProgFetch), wantFetchDst);
    v14.delayUs(kDfpsDbDisableDelayUs);
    disarmShadow(v14);
    CHECK(waitFlush(v14, 0, kFlushIntf, kLatchTimeoutUs, SpinFlushPoll{}) >= 0);
    const uint64_t totalUs = v14.nowUs() - t0;
    CHECK(totalUs > 24000u);
    CHECK(v14.rd(intfReg(1, kIntfFrameCount)) - fBefore == 2u);
    if (to90) {
      CHECK(v14.rd(intfReg(1, kIntfMdpFrameCount)) - mBefore == 3u);
      CHECK(v14.modeUnderruns() == kUnderrunBits);
      CHECK(v14.rd(intfReg(1, kIntfUnderrunCount)) / dstIm.timing.htotal == 1536u);
      v14.clearModeUnderruns();
      Frames nextF{};
      CHECK(waitFrameEdge(v14, kLatchTimeoutUs, &nextF));
      CHECK(v14.modeUnderruns() == 0);
    } else {
      CHECK(v14.rd(intfReg(1, kIntfMdpFrameCount)) - mBefore == 2u);
      CHECK(v14.modeUnderruns() == 0);
    }
  }
}

static void testFramePeriodVrr()
{
  const Mode *m144 = findMode(144), *m120 = findMode(120), *m90 = findMode(90);
  CHECK(m144 && m120 && m90);
  cold::Image im144{}, im120{}, im90{};
  CHECK(cold::image(*m144, &im144) && cold::image(*m120, &im120) && cold::image(*m90, &im90));

  // 1. Live ABL 25-line boot state -> switch to 144 Hz, then VFP-stretch across 60/48/30/24/144 Hz.
  model::Dpu hw;
  hw.initFromMode(*m120, kPanelPclkHz, 25u);
  for (unsigned i = 1; i <= 2; ++i) {
    hw.regs[intfReg(i, kIntfConfig)] = 0x80800000u;
    hw.regs[intfReg(i, kIntfConfig2)] = 0x00001111u;
    hw.intf[i].activeConfig2 = hw.intf[i].shadowConfig2 = 0x00001111u;
  }
  hw.minPrefillLines = 79u;
  hw.requireProgDynrefOnHvChange = true;
  hw.requireCleanDsiFlush = true;
  hw.requireDelayPrgFetch = true;
  uint64_t bootPrefetch[2] = {};

  CHECK(switchMode(hw, 144, true, bootPrefetch).ok);
  const size_t votesAt144 = hw.bandwidthVoteModes.size();
  const std::pair<uint32_t, uint32_t> steps144[] = {
      {5952u, 60u}, {7440u, 48u}, {11904u, 30u}, {14880u, 24u}, {2480u, 144u},
  };
  for (const auto &st : steps144) {
    const FramePeriodResult r = switchFramePeriod(hw, st.first, true, bootPrefetch, true);
    CHECK(r.ok && r.staged && !r.alreadyActive && r.familyHz == 144u && r.htotal == 636u && r.activeVtotal == st.first);
    CHECK(r.underruns == 0u && r.latchUnderruns == 0u && nearMhz(r.measuredMhz, st.second));
    CHECK(!hw.dsi[0].db && !hw.dsi[1].db && !hw.dsi[0].flushHigh && !hw.dsi[1].flushHigh);
    CHECK(hw.regs[intfReg(1, kIntfProgFetch)] == (st.first - 25u) * 636u + 1u);
    CHECK(hw.regs[intfReg(1, kIntfProgDrStart)] == st.first - 25u);
    CHECK(hw.bandwidthVoteModes.size() == votesAt144);   // zero MM0 votes during same-family VFP stretching
    // Repeat same vtotal hits zero-store alreadyActive fast path.
    const size_t storesBefore = hw.stores.size();
    const FramePeriodResult noop = switchFramePeriod(hw, st.first, true, bootPrefetch, true);
    CHECK(noop.ok && noop.alreadyActive && !noop.staged && hw.stores.size() == storesBefore);
  }

  // 2. Mid-VFP touch-wakeup test: drop to 30 Hz (11904), advance raster to line ~4500 (> 2480), wake to 144 Hz (2480).
  CHECK(switchFramePeriod(hw, 11904u, true, bootPrefetch, true).ok);
  CHECK(waitLines(hw, 4400u, 4600u, 11904u, kLatchTimeoutUs, lineNsFor(636u)));
  {
    const FramePeriodResult wake = switchFramePeriod(hw, 2480u, true, bootPrefetch, true);
    CHECK(wake.ok && wake.staged && wake.activeVtotal == 2480u && wake.frmDelta == 1u && wake.mdpDelta == 2u);
    CHECK(wake.underruns == 0u && nearMhz(wake.measuredMhz, 144u));
  }

  // 3. Cross-mode MM0 ordering regression: while 144 Hz family is VRR-stretched at 30 Hz (11904), switchMode(120)
  // must recognize familyHz == 144 (raising == false) and downgrade MM0 only AFTER 120 Hz (htotal = 712) latches.
  CHECK(switchFramePeriod(hw, 11904u, true, bootPrefetch, true).ok);
  {
    const SavedTiming stretched = readTiming(hw);
    CHECK(stretched.familyHz == 144u && stretched.hz == 0u && stretched.vtotal == 11904u && stretched.htotal == 636u);
    const size_t storesBeforeDown = hw.stores.size();
    const SwitchResult down = switchMode(hw, 120, true, bootPrefetch);
    CHECK(down.ok && down.staged && down.activeHz == 120u && down.underruns == 0u);
    CHECK(!hw.bandwidthVoteModes.empty() && hw.bandwidthVoteModes.back().second == 120u);
    CHECK(hw.bandwidthVoteModes.back().first > storesBeforeDown);
  }

  // 4. 120 Hz family VFP stretching (60/48/30/120 Hz) restores exact ABL boot PROG_FETCH 0x001c9b09 at 2658.
  const std::pair<uint32_t, uint32_t> steps120[] = {
      {5316u, 60u}, {6645u, 48u}, {10632u, 30u}, {2658u, 120u},
  };
  for (const auto &st : steps120) {
    const FramePeriodResult r = switchFramePeriod(hw, st.first, true, bootPrefetch, true);
    CHECK(r.ok && r.staged && r.familyHz == 120u && r.htotal == 712u && r.activeVtotal == st.first && r.underruns == 0u);
    CHECK(nearMhz(r.measuredMhz, st.second));
  }
  CHECK(hw.regs[intfReg(1, kIntfProgFetch)] == 0x001c9b09u && hw.regs[intfReg(2, kIntfProgFetch)] == 0x001c9b09u);

  // 5. 90 Hz family VFP stretching (60/48/30/90 Hz).
  CHECK(switchMode(hw, 90, true, bootPrefetch).ok);
  const std::pair<uint32_t, uint32_t> steps90[] = {
      {3720u, 60u}, {4650u, 48u}, {7440u, 30u}, {2480u, 90u},
  };
  for (const auto &st : steps90) {
    const FramePeriodResult r = switchFramePeriod(hw, st.first, true, bootPrefetch, true);
    CHECK(r.ok && r.staged && r.familyHz == 90u && r.htotal == 1016u && r.activeVtotal == st.first && r.underruns == 0u);
    CHECK(nearMhz(r.measuredMhz, st.second));
  }

  // 6. Out-of-range vtotal rejected with zero stores.
  for (uint32_t badVt : {2000u, 20000u, 70000u}) {
    const size_t storesBefore = hw.stores.size();
    const FramePeriodResult bad = switchFramePeriod(hw, badVt, true, bootPrefetch, true);
    CHECK(!bad.ok && !bad.staged && hw.stores.size() == storesBefore);
  }
  CHECK(hw.glitches == 0 && hw.midFrameTotal == 0 && hw.refused.empty());
}

static void testArgs()
{
  const auto args = [](std::initializer_list<std::pair<const char *, const char *>> set) {
    return readStartupArgs(
        [&](const char *name, void *out, int) {
          for (auto &kv : set)
            if (!std::strcmp(kv.first, name)) {
              *static_cast<uint32_t *>(out) = uint32_t(std::atoi(kv.second));
              return true;
            }
          return false;
        },
        [&](const char *name, char *out, int size) {
          for (auto &kv : set)
            if (!std::strcmp(kv.first, name)) {
              std::snprintf(out, size_t(size), "%s", kv.second);
              return true;
            }
          return false;
        });
  };
  CHECK(!args({{"sm8750-dpu", "2"}, {"sm8750-dpu-refresh", "auto"}, {"sm8750-dpu-modes", "144"}}).wanted());
  CHECK(args({{"sm8750-dpu", "2"}, {"sm8750-dpu-pcc", "1"}}).wanted());
  CHECK(args({{"sm8750-dpu", "2"}, {"sm8750-dpu-modes", "144"}}).ahbVote == 0);   // no slice that writes: no vote
}

static void testBandwidthCoordinationAndRollbacks()
{
  const Mode *m144 = findMode(144);
  const Mode *m120 = findMode(120);
  const Mode *m90 = findMode(90);
  CHECK(m144 && m120 && m90);
  const uint32_t k144 = scanoutKbps(*m144), k120 = scanoutKbps(*m120), k90 = scanoutKbps(*m90);

  struct DdrRecorder {
    ScanoutBandwidth bw;
    std::vector<std::pair<uint32_t, uint32_t>> votes;
    unsigned settleCalls = 0;
    int settleRc = 0;
    bool locked = false;
    bool overlapDetected = false;

    void lock()
    {
      if (locked) overlapDetected = true;
      locked = true;
    }
    void unlock() { locked = false; }
    void vote(uint32_t avg, uint32_t peak)
    {
      if (!locked) overlapDetected = true;
      votes.push_back({avg, peak});
    }
    void setScanning(bool on)
    {
      bw.setScanning(on, [&] { lock(); }, [&] { unlock(); }, [&](uint32_t a, uint32_t p) { vote(a, p); });
    }
    bool setMode(uint32_t hz, bool settle, uint32_t *prev = nullptr)
    {
      return bw.setMode(
          hz, settle, [&] { lock(); }, [&] { unlock(); }, [&](uint32_t a, uint32_t p) { vote(a, p); },
          [&] {
            if (locked) overlapDetected = true;
            ++settleCalls;
            return settleRc;
          },
          prev);
    }
    void restore(uint32_t prevKbps)
    {
      bw.restoreKbps(prevKbps, [&] { lock(); }, [&] { unlock(); }, [&](uint32_t a, uint32_t p) { vote(a, p); });
    }
  };

  // 1. Stopped scanout (sleepScanoutPreSleep): setMode never votes non-zero or flips scanning back on.
  {
    DdrRecorder ddr;
    CHECK(ddr.setMode(120, false));
    CHECK(ddr.bw.kbps == k120 && ddr.votes.back().first == k120);
    ddr.setScanning(false);
    CHECK(!ddr.bw.scanning && ddr.votes.back().first == 0 && ddr.votes.back().second == 0);
    const size_t before = ddr.votes.size();
    CHECK(ddr.setMode(144, true));
    CHECK(!ddr.bw.scanning && ddr.bw.kbps == k144 && ddr.votes.size() == before && ddr.settleCalls == 0);
    ddr.setScanning(true);
    CHECK(ddr.bw.scanning && ddr.votes.back().first == k144 && ddr.votes.back().second == kScanoutPeakKbps);
    CHECK(!ddr.overlapDetected);
  }

  // Wrapper binding model::Dpu to the production ScanoutBandwidth + ModeBandwidthVoter state machine.
  struct WiredIo : model::Dpu {
    DdrRecorder ddr;
    ModeBandwidthVoter voter;
    std::vector<uint32_t> mm0Writes;
    int mm0Rc = 0;
    bool missRasterWindow = false;
    bool missRasterAfterVote = false;

    WiredIo()
    {
      voter.mm0Addr = 0x1000u;
      voter.mm0Unit = 4800000u;
      voter.mm0Width = 32u;
      voter.mm0Ready = true;
      (void)ddr.setMode(120, false);
      ddr.votes.clear();
    }

    uintptr_t irqOff()
    {
      if (missRasterWindow) preemptIrqOffOnce = 100u;
      return model::Dpu::irqOff();
    }

    bool voteModeBandwidth(const Mode &m, bool settle = false)
    {
      bandwidthVotes.push_back(stores.size());
      bandwidthVoteModes.push_back({stores.size(), m.hz});
      bandwidthVoteSettles.push_back(settle);
      const bool ok = voter.vote(
          m, settle,
          [&](uint32_t hz, bool s, uint32_t *prev) { return ddr.setMode(hz, s, prev); },
          [&](uint32_t prev) { ddr.restore(prev); },
          [&](uint32_t, uint32_t word) {
            mm0Writes.push_back(word);
            return mm0Rc;
          },
          [](bool, const Mm0Vote &, uint32_t, int) {});
      if (ok) {
        if (votedMinFetchLineNs) minFetchLineNs = votedMinFetchLineNs;
        if (settle && missRasterAfterVote) {
          missRasterWindow = true;
          missRasterAfterVote = false;
        } else if (!settle) {
          missRasterWindow = false;
        }
      }
      return ok;
    }
  };

  // 2. DDR settle() failure on 120 -> 144 Hz: zero timing stores, zero MM0 writes, DDR restored to 120 Hz,
  // and subsequent retry re-settles and succeeds.
  {
    WiredIo hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    hw.ddr.settleRc = -5;
    const SwitchResult fail = switchMode(hw, 144);
    CHECK(!fail.ok && !fail.staged && fail.activeHz == 0);
    CHECK(hw.stores.empty() && hw.mm0Writes.empty());
    CHECK(hw.ddr.settleCalls == 1 && hw.ddr.bw.kbps == k120 && !hw.ddr.votes.empty() && hw.ddr.votes.back().first == k120);
    hw.ddr.settleRc = 0;
    const SwitchResult ok = switchMode(hw, 144);
    CHECK(ok.ok && ok.staged && ok.activeHz == 144 && ok.underruns == 0);
    CHECK(hw.ddr.settleCalls == 2 && hw.ddr.bw.kbps == k144 && hw.ddr.votes.back().first == k144);
    CHECK(hw.mm0Writes.size() == 1 && hw.voter.mm0SentData == encodeMm0Bcm(*m144, 4800000u, 32u).word);
    CHECK(!hw.ddr.overlapDetected);
  }

  // 3. MM0 RPMh failure on 120 -> 144 Hz after DDR settled: zero timing stores, DDR restored to 120 Hz,
  // mm0SentData invalidated, and subsequent 120 -> 90 and 90 -> 144 do not skip MM0 writes.
  {
    WiredIo hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    hw.mm0Rc = -1;
    const SwitchResult fail = switchMode(hw, 144);
    CHECK(!fail.ok && !fail.staged && fail.activeHz == 0 && hw.stores.empty());
    CHECK(hw.ddr.bw.kbps == k120 && hw.ddr.votes.back().first == k120);
    CHECK(hw.voter.mm0SentData == 0 && hw.mm0Writes.size() == 1);
    hw.mm0Rc = 0;
    const SwitchResult r90 = switchMode(hw, 90);
    CHECK(r90.ok && r90.activeHz == 90 && hw.ddr.bw.kbps == k90 && hw.mm0Writes.size() == 2);
    const SwitchResult r144 = switchMode(hw, 144);
    CHECK(r144.ok && r144.activeHz == 144 && hw.ddr.bw.kbps == k144 && hw.mm0Writes.size() == 3);
    CHECK(!hw.ddr.overlapDetected);
  }

  // 4. MM0 failure on 144 -> 90 downgrade clears mm0SentData so subsequent 90 -> 144 raise retries MM0 instead of skipping.
  {
    WiredIo hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    CHECK(switchMode(hw, 144).ok);
    const size_t writesAt144 = hw.mm0Writes.size();
    hw.mm0Rc = -1;
    const SwitchResult downFail = switchMode(hw, 90);
    CHECK(!downFail.ok && downFail.staged && downFail.activeHz == 90);
    CHECK(hw.ddr.bw.kbps == k90 && hw.voter.mm0SentData == 0 && hw.mm0Writes.size() == writesAt144 + 1);
    hw.mm0Rc = 0;
    const SwitchResult upRetry = switchMode(hw, 144);
    CHECK(upRetry.ok && upRetry.activeHz == 144 && hw.ddr.bw.kbps == k144);
    CHECK(hw.mm0Writes.size() == writesAt144 + 2 && hw.voter.mm0SentData == encodeMm0Bcm(*m144, 4800000u, 32u).word);
  }

  // 5. Pre-stage raster-window timeout (!staged, activeHz == 0) AND post-stage rollback (staged, activeHz == 120)
  // both roll DDR and MM0 back from 144 Hz to 120 Hz.
  {
    WiredIo hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    hw.missRasterAfterVote = true;
    const SwitchResult pre = switchMode(hw, 144);
    CHECK(!pre.ok && !pre.staged && pre.activeHz == 0);
    CHECK(hw.ddr.bw.kbps == k120 && !hw.ddr.votes.empty() && hw.ddr.votes.back().first == k120);
    CHECK(hw.voter.mm0SentData == encodeMm0Bcm(*m120, 4800000u, 32u).word);
    CHECK(hw.bandwidthVoteModes.size() == 2 && hw.bandwidthVoteModes[0].second == 144 && hw.bandwidthVoteModes[1].second == 120);
    CHECK(hw.bandwidthVoteSettles.size() == 2 && hw.bandwidthVoteSettles[0] && !hw.bandwidthVoteSettles[1]);
  }
  {
    WiredIo hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    hw.refusePa = intfReg(2, kIntfProgFetch);
    hw.refuseAfterMatches = 0;
    hw.refuseArmed = true;
    const SwitchResult post = switchMode(hw, 144);
    CHECK(!post.ok && post.staged && post.activeHz == 120);
    CHECK(hw.ddr.bw.kbps == k120 && !hw.ddr.votes.empty() && hw.ddr.votes.back().first == k120);
    CHECK(hw.voter.mm0SentData == encodeMm0Bcm(*m120, 4800000u, 32u).word);
  }

  // 6. Post-latch verification failure where hardware already latched 144 Hz keeps 144 Hz DDR and MM0 votes.
  {
    WiredIo hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    hw.minFetchLineNs = 3000;
    hw.votedMinFetchLineNs = 3000;
    const SwitchResult ur = switchMode(hw, 144);
    CHECK(!ur.ok && ur.staged && ur.activeHz == 144 && ur.underruns != 0);
    CHECK(hw.ddr.bw.kbps == k144 && !hw.ddr.votes.empty() && hw.ddr.votes.back().first == k144);
    CHECK(hw.voter.mm0SentData == encodeMm0Bcm(*m144, 4800000u, 32u).word);
  }

  // 7. VFP-stretched 30 Hz idle (120 Hz family, vtotal = 10632, prev.hz == 0, prev.familyHz == 120):
  //    (a) switchFramePeriod keeps DDR & MM0 at the 120 Hz horizontal family (never scaled by 30/120);
  //    (b) failed 120(30 Hz idle) -> 144 Hz (both pre-stage and post-stage rollback) restores BOTH DDR & MM0 to 120 Hz.
  for (bool preStageFail : {true, false}) {
    WiredIo hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    const FramePeriodResult vfp30 = switchFramePeriod(hw, 10632u, true, nullptr, true);
    CHECK(vfp30.ok && vfp30.familyHz == 120u && vfp30.activeVtotal == 10632u);
    CHECK(hw.ddr.bw.kbps == k120 && hw.bandwidthVoteModes.empty());
    const SavedTiming st = readTiming(hw);
    CHECK(st.hz == 0u && st.familyHz == 120u && st.vtotal == 10632u);
    if (preStageFail) {
      hw.missRasterAfterVote = true;
    } else {
      hw.refusePa = intfReg(2, kIntfProgFetch);
      hw.refuseAfterMatches = 0;
      hw.refuseArmed = true;
    }
    const SwitchResult r = switchMode(hw, 144);
    CHECK(!r.ok && r.staged == !preStageFail);
    CHECK(hw.ddr.bw.kbps == k120 && !hw.ddr.votes.empty() && hw.ddr.votes.back().first == k120);
    CHECK(hw.voter.mm0SentData == encodeMm0Bcm(*m120, 4800000u, 32u).word);
    CHECK(hw.bandwidthVoteModes.size() == 2 && hw.bandwidthVoteModes[0].second == 144 && hw.bandwidthVoteModes[1].second == 120);
    CHECK(hw.bandwidthVoteSettles.size() == 2 && hw.bandwidthVoteSettles[0] && !hw.bandwidthVoteSettles[1]);
  }

  // 8. Post-stage rollback from stretched 144 Hz @ 30 Hz (vtotal = 11904) on failed 144 -> 120 Hz:
  //    preserves actual hardware (activeHz = 144, activeHtotal = 636, activeVtotal = 11904, activePeriodNs = 33.35 ms)
  //    instead of corrupting metadata with base 144 Hz (2480 / 6.94 ms) timing.
  {
    WiredIo hw;
    hw.initFromMode(*m120, kPanelPclkHz, 25u);
    CHECK(switchMode(hw, 144).ok);
    const FramePeriodResult vfp30 = switchFramePeriod(hw, 11904u, true, nullptr, true);
    CHECK(vfp30.ok && vfp30.familyHz == 144u && vfp30.activeVtotal == 11904u);
    hw.refusePa = intfReg(2, kIntfProgFetch);
    hw.refuseAfterMatches = 0;
    hw.refuseArmed = true;
    const SwitchResult fail = switchMode(hw, 120);
    CHECK(!fail.ok && fail.staged);
    CHECK(fail.activeHz == 144u && fail.activeHtotal == 636u && fail.activeVtotal == 11904u);
    CHECK(fail.activePeriodNs == framePeriodNs(636u, 11904u));
    CHECK(hw.ddr.bw.kbps == k144 && hw.voter.mm0SentData == encodeMm0Bcm(*m144, 4800000u, 32u).word);
  }
}

int main()
{
  testGuard();
  testArgs();
  testMm0AndProgFetch();
  testRoundTripsAndOrdering();
  testFailurePaths();
  testBandwidthCoordinationAndRollbacks();
  testAblActiveWindowAndShortVbpPrefill();
  testLiveSiliconAblBootAndSiliconRunRegressions();
  testFramePeriodVrr();
  std::printf(failures ? "Sm8750Dpu refresh host tests: %d failures\n" : "Sm8750Dpu refresh host tests: all passed\n", failures);
  return failures ? 1 : 0;
}
