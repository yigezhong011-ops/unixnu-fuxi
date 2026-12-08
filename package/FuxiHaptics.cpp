// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi 13 (fuxi, SM8550) PM8550B SPMI HV-Haptics driver (qcom,hv-haptics@f000, SID 7, 0xf000 CFG / 0xf100 PATTERN).
// Hardware parameters from fuxi-sm8550.dtsi: T_LRA = 5882 us (175 Hz), vmax = 1200 mV.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>

namespace {
constexpr uint64_t kSpmiCore = 0x0c400000ULL;
constexpr uint64_t kSpmiCnfg = 0x0c42d000ULL;
constexpr uint64_t kSpmiObs  = 0x0c440000ULL;
constexpr uint64_t kSpmiChn  = 0x0c500000ULL;

constexpr uint16_t kSidCfg  = 0x7f0u;  // PM8550B SID 7, HAPTICS_CFG (0xf000)
constexpr uint16_t kSidPtn  = 0x7f1u;  // PM8550B SID 7, HAPTICS_PATTERN (0xf100)
constexpr uint16_t kSidHbst = 0x7f2u;  // PM8550B SID 7, HAP_BOOST (0xf200)
constexpr uint16_t kSidSdam = 0x09du;  // PMK8550 SID 0, hap_cfg_sdam (0x9d00, PBS hBoost control)

// PMK8550 hap_cfg_sdam PBS registers (0x9d00)
constexpr uint8_t kPbsArgReg     = 0x42;
constexpr uint8_t kPbsTrigSetReg = 0xe5;
constexpr uint8_t kHapVregOnVal  = 0x01;
constexpr uint8_t kHapVregOffVal = 0x02;

// HAP_BOOST registers (0xf200)
constexpr uint8_t kHapHbstRev1         = 0x00;
constexpr uint8_t kHapHbstStatus4      = 0x0b;
constexpr uint8_t kHapHbstHwCtrlFollow = 0x41;
constexpr uint8_t kHapHbstVregEn       = 0x46;

// HAPTICS_CFG registers (0xf000)
constexpr uint8_t kHapCfgRev1        = 0x00;
constexpr uint8_t kHapCfgHpwrIntf    = 0x0b;
constexpr uint8_t kHapCfgFaultSts    = 0x0c;
constexpr uint8_t kHapCfgHwConfig    = 0x0d;
constexpr uint8_t kHapCfgEnCtl       = 0x46;
constexpr uint8_t kHapCfgVmax        = 0x48;
constexpr uint8_t kHapCfgDrvWfSel    = 0x49;
constexpr uint8_t kHapCfgSpmiPlay    = 0x4c;
constexpr uint8_t kHapCfgBrakeMode   = 0x50;
constexpr uint8_t kHapCfgTlraOlHigh  = 0x5c;
constexpr uint8_t kHapCfgTlraOlLow   = 0x5d;
constexpr uint8_t kHapCfgFaultClr    = 0x66;
constexpr uint8_t kHapCfgVsetCfg     = 0x68;

// HAPTICS_PATTERN registers (0xf100)
constexpr uint8_t kHapPtnDirectPlay  = 0x26;

// fuxi-sm8550.dtsi LRA parameters
constexpr uint32_t kFuxiTlraUs = 5882u;
constexpr uint32_t kFuxiVmaxMv = 1200u;

struct Region {
    IOMemoryMap *map = nullptr;
    volatile uint32_t *va = nullptr;
};

bool mapRegion(Region &r, uint64_t pa, uint64_t bytes) {
    IODeviceMemory *d = IODeviceMemory::withRange(pa, bytes);
    r.map = d ? d->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    OSSafeReleaseNULL(d);
    r.va = r.map ? reinterpret_cast<volatile uint32_t *>(r.map->getVirtualAddress()) : nullptr;
    return r.va != nullptr;
}

inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }
inline uint32_t spmiCmd(uint8_t op, uint8_t addr) { return (uint32_t)op << 27 | (uint32_t)addr << 4; }

bool spmiWait(volatile uint32_t *ch) {
    for (unsigned i = 0; i < 100; ++i) {
        const uint32_t status = ch[2];
        if (status) return status == 1;
        IODelay(10);
    }
    return false;
}

Region gObs, gChn;
int gApidCfg = -1, gApidPtn = -1, gApidHbst = -1, gApidSdam = -1;
bool gReady = false;
bool gPlaying = false;
uint32_t gCurAmp = 0;
uint64_t gStopDeadline = 0;
IOLock *gLock = nullptr;

bool spmiRead(int apid, uint8_t addr, uint8_t *out) {
    if (apid < 0 || !gObs.va) return false;
    volatile uint32_t *ch = gObs.va + (0x20u * (uint32_t)apid) / 4;
    ch[0] = spmiCmd(1, addr);
    if (!spmiWait(ch)) return false;
    *out = (uint8_t)ch[6];
    return true;
}

bool spmiWrite(int apid, uint8_t addr, uint8_t value) {
    if (apid < 0 || !gChn.va) return false;
    volatile uint32_t *ch = gChn.va + (0x1000u * (uint32_t)apid) / 4;
    ch[4] = value;
    barrier();
    ch[0] = spmiCmd(0, addr);
    return spmiWait(ch);
}

bool gBoostOn;

void hwStopLocked() {
    if (!gReady) return;
    (void)spmiWrite(gApidCfg, kHapCfgSpmiPlay, 0x00);
    gPlaying = false;
    gCurAmp = 0;
    gStopDeadline = 0;
}

void hwPlayLocked(uint32_t amp, uint32_t duration_ms) {
    if (!gReady) return;
    if (amp == 0) {
        hwStopLocked();
        return;
    }
    if (amp > 0x7fu) amp = 0x7fu;  // 2's complement positive max for WF_SINE
    if (duration_ms < 10) duration_ms = 10;
    if (duration_ms > 250) duration_ms = 250;

    if (!gPlaying) {
        (void)spmiWrite(gApidCfg, kHapCfgFaultClr, 0x07);
        // claude 12-08 (crisp): hBoost is never switched off by this driver (qcom-hv-haptics keeps it on for 2 s after a stop,
        // BOOST_VREG_OFF_DELAY_SECONDS). The PBS "on" request is still sent on every start (two SPMI writes, in case the PMIC
        // dropped it), but the 2 ms wait for the rail only before the first play, not on every tap.
        if (gApidSdam >= 0) {
            (void)spmiWrite(gApidSdam, kPbsArgReg, kHapVregOnVal);
            (void)spmiWrite(gApidSdam, kPbsTrigSetReg, 0x01);
            if (!gBoostOn) IODelay(2000);
            gBoostOn = true;
        } else if (gApidHbst >= 0) {
            (void)spmiWrite(gApidHbst, kHapHbstVregEn, 0x80);
        }
        (void)spmiWrite(gApidCfg, kHapCfgEnCtl, 0x80);
    }
    if (amp != gCurAmp || !gPlaying) {
        (void)spmiWrite(gApidPtn, kHapPtnDirectPlay, (uint8_t)amp);
        gCurAmp = amp;
    }
    if (!gPlaying) {
        // PLAY_EN (bit 7) | DIRECT_PLAY (src = 1)
        (void)spmiWrite(gApidCfg, kHapCfgSpmiPlay, 0x81);
        gPlaying = true;
    }
    clock_interval_to_deadline(duration_ms, kMillisecondScale, &gStopDeadline);
}

void watchdogThread(void *, wait_result_t) {
    IOLockLock(gLock);
    for (;;) {
        if (!gPlaying || gStopDeadline == 0) {
            IOLockSleep(gLock, &gStopDeadline, THREAD_UNINT);
            continue;
        }
        const uint64_t now = mach_absolute_time();
        if (now >= gStopDeadline) {
            hwStopLocked();
            continue;
        }
        IOLockSleepDeadline(gLock, &gStopDeadline, gStopDeadline, THREAD_UNINT);
    }
}

bool initHardware() {
    Region core = {}, cnfg = {};
    if (!mapRegion(core, kSpmiCore, 0x3000) || !mapRegion(cnfg, kSpmiCnfg, 0x2000)) {
        IOLog("[fuxi-haptics] spmi core/cnfg map failed\n");
        if (core.map) core.map->release();
        if (cnfg.map) cnfg.map->release();
        return false;
    }
    const uint32_t count = core.va[0x4 / 4] & 0x7ffu;
    int cfgApid = -1, ptnApid = -1, hbstApid = -1, sdamApid = -1;
    for (uint32_t i = 0; i < count && i < 1024; ++i) {
        const uint32_t map = core.va[(0x2000 + 4 * i) / 4];
        const uint16_t ppid = (uint16_t)((map >> 8) & 0xfffu);
        const int owner = (int)(cnfg.va[i] & 7u);
        if (ppid == kSidCfg && (cfgApid < 0 || owner == 0)) cfgApid = (int)i;
        if (ppid == kSidPtn && (ptnApid < 0 || owner == 0)) ptnApid = (int)i;
        if (ppid == kSidHbst && (hbstApid < 0 || owner == 0)) hbstApid = (int)i;
        if (ppid == kSidSdam && (sdamApid < 0 || owner == 0)) sdamApid = (int)i;
    }
    core.map->release();
    cnfg.map->release();

    if (cfgApid < 0 || ptnApid < 0) {
        IOLog("[fuxi-haptics] apid missing cfg=%d ptn=%d hbst=%d sdam=%d count=%u\n", cfgApid, ptnApid, hbstApid, sdamApid, count);
        return false;
    }
    int hi = cfgApid > ptnApid ? cfgApid : ptnApid;
    if (hbstApid > hi) hi = hbstApid;
    if (sdamApid > hi) hi = sdamApid;
    const uint32_t maxApid = (uint32_t)hi;
    if (!mapRegion(gObs, kSpmiObs, 0x20ull * (maxApid + 1)) ||
        !mapRegion(gChn, kSpmiChn, 0x1000ull * (maxApid + 1))) {
        IOLog("[fuxi-haptics] spmi obs/chn map failed maxApid=%u\n", maxApid);
        return false;
    }
    gApidCfg = cfgApid;
    gApidPtn = ptnApid;
    gApidHbst = hbstApid;
    gApidSdam = sdamApid;

    uint8_t rev1 = 0, hwCfg = 0, fault = 0, hpwr = 0;
    uint8_t hRev = 0, hFol = 0, hEn = 0, hSt4 = 0;
    (void)spmiRead(gApidCfg, kHapCfgRev1, &rev1);
    (void)spmiRead(gApidCfg, kHapCfgHwConfig, &hwCfg);
    (void)spmiRead(gApidCfg, kHapCfgFaultSts, &fault);
    (void)spmiRead(gApidCfg, kHapCfgHpwrIntf, &hpwr);
    if (gApidHbst >= 0) {
        (void)spmiRead(gApidHbst, kHapHbstRev1, &hRev);
        (void)spmiRead(gApidHbst, kHapHbstHwCtrlFollow, &hFol);
        (void)spmiRead(gApidHbst, kHapHbstVregEn, &hEn);
        (void)spmiRead(gApidHbst, kHapHbstStatus4, &hSt4);
    }

    const bool isHv = (hwCfg & 0x02u) != 0;
    // claude 12-08 (crisp): fuxi-hap-vmax-mv=<mV> for A/B on short taps; default the DT's 1200 mV, never above 2000 mV.
    unsigned vmaxMv = kFuxiVmaxMv;
    (void)PE_parse_boot_argn("fuxi-hap-vmax-mv", &vmaxMv, sizeof vmaxMv);
    if (vmaxMv < 600u) vmaxMv = 600u;
    if (vmaxMv > 2000u) vmaxMv = 2000u;
    const uint8_t vmaxReg = (uint8_t)(vmaxMv / (isHv ? 50u : 32u));
    const uint32_t tlraCode = kFuxiTlraUs / 5u;  // 1176 = 0x498

    bool ok = true;
    bool sdamOk = false;
    if (gApidSdam >= 0) {
        sdamOk = spmiWrite(gApidSdam, kPbsArgReg, kHapVregOnVal) &&
                 spmiWrite(gApidSdam, kPbsTrigSetReg, 0x01);
        IOSleep(5);
        gBoostOn = sdamOk;   // claude 12-08 (crisp): the first tap need not trigger it again
    }
    ok = ok && spmiWrite(gApidCfg, kHapCfgFaultClr, 0x07);
    ok = ok && spmiWrite(gApidCfg, kHapCfgVmax, vmaxReg);
    ok = ok && spmiWrite(gApidCfg, kHapCfgDrvWfSel, 0x01);      // WF_SINE = 1, 2's complement
    // claude 12-08 (crisp): BRAKE_MODE bits 7:6 (qcom-hv-haptics: OL 0, CL 1, PREDICT 2, AUTO 3; its DT default is AUTO), sine gain
    // x1, BRAKE_WF_SEL WF_SINE = 1. The old 0x41 was CL_BRAKE with no brake samples written: no braking, a soft tap with a tail.
    unsigned brake = 3;
    (void)PE_parse_boot_argn("fuxi-hap-brake", &brake, sizeof brake);
    if (brake > 3) brake = 3;
    ok = ok && spmiWrite(gApidCfg, kHapCfgBrakeMode, (uint8_t)(brake << 6 | 0x01u));
    ok = ok && spmiWrite(gApidCfg, kHapCfgTlraOlHigh, (uint8_t)((tlraCode >> 8) & 0x0fu));
    ok = ok && spmiWrite(gApidCfg, kHapCfgTlraOlLow, (uint8_t)(tlraCode & 0xffu));
    ok = ok && spmiWrite(gApidCfg, kHapCfgVsetCfg, 0x00);       // internal hBoost VREG_RDY
    ok = ok && spmiWrite(gApidCfg, kHapCfgEnCtl, 0x80);         // HAPTICS_EN

    IOLog("[fuxi-haptics] init=%d cfg=%d ptn=%d hbst=%d sdam=%d(ok=%d) rev=0x%x hw=0x%x hv=%d fault=0x%x hpwr=0x%x hbst(r=0x%x f=0x%x e=0x%x s=0x%x) vmax=%u\n",
          ok ? 1 : 0, cfgApid, ptnApid, hbstApid, sdamApid, sdamOk ? 1 : 0, rev1, hwCfg, isHv ? 1 : 0, fault, hpwr, hRev, hFol, hEn, hSt4, vmaxReg);
    return ok;
}

void initThread(void *, wait_result_t) {
    IOSleep(15000);  // after early-boot serial burst so [fuxi-haptics] logs are never dropped
    gLock = IOLockAlloc();
    if (!gLock) { thread_terminate(current_thread()); return; }
    if (!initHardware()) { thread_terminate(current_thread()); return; }
    gReady = true;
    thread_t wd = nullptr;
    if (kernel_thread_start(watchdogThread, nullptr, &wd) == KERN_SUCCESS) thread_deallocate(wd);
    // 250 ms boot pulse at 100% of fuxi 1200 mV vmax; sample hpwr/fault WHILE playing.
    IOLockLock(gLock);
    hwPlayLocked(0x7fu, 250u);
    IOLockWakeup(gLock, &gStopDeadline, false);
    IOLockUnlock(gLock);
    IOSleep(80);
    uint8_t faultMid = 0, hpwrMid = 0, playMid = 0, hEnMid = 0;
    (void)spmiRead(gApidCfg, kHapCfgFaultSts, &faultMid);
    (void)spmiRead(gApidCfg, kHapCfgHpwrIntf, &hpwrMid);
    (void)spmiRead(gApidCfg, kHapCfgSpmiPlay, &playMid);
    if (gApidHbst >= 0) (void)spmiRead(gApidHbst, kHapHbstVregEn, &hEnMid);
    IOSleep(250);
    uint8_t faultAfter = 0, hpwrAfter = 0;
    (void)spmiRead(gApidCfg, kHapCfgFaultSts, &faultAfter);
    (void)spmiRead(gApidCfg, kHapCfgHpwrIntf, &hpwrAfter);
    IOLog("[fuxi-haptics] boot-buzz mid(play=0x%x fault=0x%x hpwr=0x%x hEn=0x%x) after(fault=0x%x hpwr=0x%x)\n",
          playMid, faultMid, hpwrMid, hEnMid, faultAfter, hpwrAfter);
    thread_terminate(current_thread());
}
}  // namespace

static uint32_t gSetCalls = 0, gSetMaxAmp = 0;
// fuxi 2026-12-08 (Claude), stage 8 "no felt haptics": the HAL sends the Actuator stream's block peak (0..127) for 16 ms blocks.
// iOS UI taps are short transients, so most requests are one or two 16 ms blocks at a fraction of full scale (amp 14..83 seen);
// on the PM8550B LRA (175 Hz, 5.9 ms period, 1200 mV vmax) that is two or three cycles at a low level and is not felt, while the
// 250 ms full-scale boot pulse is. Shape each request: gain (fuxi-hap-gain, percent, default 200), a floor for any non-zero
// request (fuxi-hap-floor, default 64 = half scale) and a minimum duration (fuxi-hap-min-ms, default 15 ms since 12-08, was 30 ms, about five cycles,
// enough for the LRA to ring up). fuxi-hap-gain=100 fuxi-hap-floor=1 fuxi-hap-min-ms=10 gives the old behaviour.
static uint32_t hapArg(const char *name, uint32_t fallback) {
    uint32_t v = 0;
    return PE_parse_boot_argn(name, &v, sizeof v) ? v : fallback;
}
extern "C" int fuxi_haptics_set(uint32_t amp, uint32_t duration_ms) {
    if (!gReady || !gLock) return -1;
    static uint32_t gain = 0, floorAmp = 0, minMs = 0;
    if (!gain) {
        gain = hapArg("fuxi-hap-gain", 200); if (!gain) gain = 100;
        floorAmp = hapArg("fuxi-hap-floor", 64); if (floorAmp > 0x7fu) floorAmp = 0x7fu;
        minMs = hapArg("fuxi-hap-min-ms", 15); if (minMs > 250) minMs = 250;   // claude 12-08 (crisp): was 30
    }
    const uint32_t asked = amp;
    if (amp) {
        amp = amp * gain / 100u;
        if (amp < floorAmp) amp = floorAmp;
        if (amp > 0x7fu) amp = 0x7fu;
        if (duration_ms < minMs) duration_ms = minMs;
    }
    if (asked > gSetMaxAmp) gSetMaxAmp = asked;
    // The first 12 requests, then one line per 64 so later UI taps are visible without flooding the debug port.
    if (gSetCalls < 12 || (gSetCalls & 63) == 0)
        IOLog("[fuxi-haptics] set #%u amp=%u->%u dur=%u (max asked %u)\n", gSetCalls, asked, amp, duration_ms, gSetMaxAmp);
    ++gSetCalls;
    IOLockLock(gLock);
    hwPlayLocked(amp, duration_ms);
    IOLockWakeup(gLock, &gStopDeadline, false);
    IOLockUnlock(gLock);
    return 0;
}

extern "C" void fuxi_haptics_probe(void) {
    unsigned disable = 0;
    if (PE_parse_boot_argn("no-haptics", &disable, sizeof disable) && disable) return;
    thread_t th = nullptr;
    if (kernel_thread_start(initThread, nullptr, &th) == KERN_SUCCESS) thread_deallocate(th);
}
