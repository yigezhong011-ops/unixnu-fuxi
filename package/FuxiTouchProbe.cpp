// SPDX-License-Identifier: BSD-2-Clause-Patent
// Staged bring-up and runtime driver for the Xiaomi 13 (fuxi, SM8550) ST FingerTip FTM5 SPI touch controller.
// `fuxi-touch=<n>`:
//   1  read-only snapshot: GCC branches, S4 DFS levels, touch pins, RPMh cmd-db touch rails
//   2  vote ldob12/ldom6 through RPMh, enable QUP1 SE4 clocks, configure pins, read GENI SPI identity
//   3  GENI SPI init + 12 MHz clock + SMMU bypass DMA if FIFO disabled, reset FTM5, verify chip id (36 40)
//   4  start sensing, arm TLMM GPIO 25 falling-edge IRQ (GIC SPI 32+208), drain FIFO, publish contacts to NativeHidInput
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <string.h>
#include <libkern/libkern.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "GeniSpi.h"
#include "FtsProtocol.h"
#include "FtsTouchCore.h"
#include "TouchBoard.h"
#include "FuxiTouchBoard.h"
#include "QcomRpmh.h"
#include "SmmuBypass.h"
}
#include "AppsSmmuLock.h"

// NativeHidInput reads 12 slots and normalizes x from 0..30480 and y from 0..20320 to 0..32767.
constexpr unsigned kPublishSlots = 12;
constexpr int kHidXMax = 30480, kHidYMax = 20320;

extern "C" {
char native_touch_rows[4][120];
volatile uint32_t native_touch_loop_step;
volatile uint32_t native_touch_stage_req, native_touch_stage_done, native_touch_step, native_touch_frames,
    native_touch_valid, native_touch_contacts, native_touch_hid_reports;
volatile int native_touch_error;
volatile int native_touch_last_x = -1, native_touch_last_y = -1;
// Latest finger set for the HID digitizer source; sequence is odd while written.
volatile uint32_t native_touch_seq;
volatile uint32_t native_touch_count;
volatile int native_touch_xs[kPublishSlots], native_touch_ys[kPublishSlots], native_touch_ids[kPublishSlots];
// [0] 0 not armed, 1 armed, 2 attach failed, [1] interrupts, [2] spurious, [3] attach status
volatile uint32_t native_touch_irq_stats[4];
extern volatile uint32_t native_touch_hid_multi[3];
extern volatile uint32_t native_touch_edge_install[3];
extern volatile uint32_t native_touch_edge_stats[4];
extern IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                  uint32_t *readback, uint64_t *router);
extern void fuxi_cpufreq_wake(void);  // CpuFreqProbe.cpp: wake CPU governor immediately on touch-down
extern void fuxi_gpu_dcvs_wake(void); // GpuPowerProbe.cpp: wake GPU DCVS immediately on touch-down
}

namespace {
struct Region {OSSharedPtr<IOMemoryMap> keep; uintptr_t va = 0;};

bool mapRegion(uint64_t phys, uint64_t length, Region &region) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);
    if (!memory) return false;
    region.keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    memory->release();
    region.va = region.keep ? static_cast<uintptr_t>(region.keep->getVirtualAddress()) : 0;
    return region.va != 0;
}
uint32_t rd32(uintptr_t base, uint32_t reg) {return *reinterpret_cast<volatile uint32_t *>(base + reg);}
void wr32(uintptr_t base, uint32_t reg, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

constexpr size_t kDmaBytes = 64 * 1024;
void cacheRange(void *p, size_t len, int op) {   // 0 clean, 1 clean+invalidate, 2 invalidate
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    size_t line = 4u << ((ctr >> 16) & 15);
    uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~(line - 1), end = reinterpret_cast<uintptr_t>(p) + len;
    for (; a < end; a += line) {
        if (op == 0) __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
        else if (op == 1) __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
        else __asm__ volatile("dc ivac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}
void dmaClean(void *, void *p, size_t len) {cacheRange(p, len, 0);}
void dmaCleanInval(void *, void *p, size_t len) {cacheRange(p, len, 1);}
void dmaInval(void *, void *p, size_t len) {cacheRange(p, len, 2);}
uint32_t smmuRd(void *ctx, unsigned o) {return rd32(reinterpret_cast<uintptr_t>(ctx), o);}
void smmuWr(void *ctx, unsigned o, uint32_t v) {wr32(reinterpret_cast<uintptr_t>(ctx), o, v);}

uint32_t ioRd(void *ctx, uint32_t reg) {return rd32(reinterpret_cast<uintptr_t>(ctx), reg);}
void ioWr(void *ctx, uint32_t reg, uint32_t value) {wr32(reinterpret_cast<uintptr_t>(ctx), reg, value);}
void ioDelayUs(void *, unsigned us) {
    if (us > 50) {IODelay(us); return;}
    uint64_t frequency = 0, start = 0, now = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(start));
    const uint64_t ticks = (frequency ? frequency : 19200000) * us / 1000000 + 1;
    do {__asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(now));} while (now - start < ticks);
}

constexpr uint32_t kPullDown = 1, kPullUp = 3, kOutputEnable = 1u << 9, kOutHigh = 1u << 1;
constexpr uint32_t pinCfg(unsigned func, unsigned ma, uint32_t pull) {return pull | (func & 15u) << 2 | ((ma / 2 - 1) & 7u) << 6;}

constexpr uint64_t kCmdDbBase = 0x81c60000ULL, kCmdDbSize = 0x20000;
constexpr uint64_t kAppsRscDrv2 = 0x17a20000ULL;
constexpr uint32_t kTcsOffset = 0xd00;
constexpr unsigned kActiveTcs = 3;

struct Session {
    Region gccLow, gccS4, gccHalt, gccVote, tlmmIrq, tlmmReset, tlmmSpi, wrapper, se, smmu, rsc;
    IOBufferMemoryDescriptor *dmaMem;
    uint64_t dmaPhys;
    int smmuSlot, smmuBank, smmuErr;
    struct geni_spi spi;
    uint8_t *tx, *rx, *events;
    struct fts_bus bus;
    struct fts_chip chip;
    struct fts_touch_core core;
    struct fts_map map;
    uint32_t vals[32];
    uint32_t vddAddr, avddAddr;
    int rpmhRc, rpmhWait;
    unsigned tcs;
    int lastRc, idRc, resetRc, senseRc;
    uint32_t lastLen, xIrq, xGeni;
    uint64_t levelHz[TB_DFS_LEVELS];
    unsigned level, div;
    uint64_t actualHz;
    uint32_t reads, drained, idleWakes, rearms, loggedEvents;
};

int busXfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len) {
    Session *s = static_cast<Session *>(ctx);
    int rc = geni_spi_transfer(&s->spi, tx, rx, len, 0);
    if (rc && !s->lastRc) {
        s->lastRc = rc;
        s->lastLen = static_cast<uint32_t>(len);
        s->xIrq = s->spi.snap_irq;
        s->xGeni = s->spi.snap_status;
    }
    return rc;
}
void busDelay(void *, unsigned ms) {IOSleep(ms);}
void busReset(void *ctx, int level) {
    Session *s = static_cast<Session *>(ctx);
    wr32(s->tlmmReset.va, 4, level ? kOutHigh : 0);
}

void fail(unsigned step, int code) {
    if (!native_touch_error) {native_touch_step = step; native_touch_error = code ? code : -1;}
}

void rows(const Session &s) {
    const uint32_t *v = s.vals;
    snprintf(native_touch_rows[0], sizeof native_touch_rows[0],
        "FTS s%u/%u st%u e%d vote%08x h%08x %08x %08x %08x %08x gp%08x",
        native_touch_stage_done, native_touch_stage_req, native_touch_step, native_touch_error,
        v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
    snprintf(native_touch_rows[1], sizeof native_touch_rows[1],
        "FTS p%08x %08x %08x %08x rst%08x irq%08x hw%08x L%u/%u %uHz",
        v[9], v[10], v[11], v[12], v[13], v[14], v[17], s.level, s.div, (unsigned)s.actualHz);
    snprintf(native_touch_rows[2], sizeof native_touch_rows[2],
        "FTS pwr vdd%05x avdd%05x tcs%u rc%d w%d id%02x%02x rc%d rst%d/%u sp4%d ev%02x%02x%02x sense%d",
        s.vddAddr, s.avddAddr, s.tcs, s.rpmhRc, s.rpmhWait, s.chip.id[0], s.chip.id[1], s.idRc, s.resetRc,
        s.chip.reset_attempts, s.chip.spi4_fallback, s.chip.last_event[0], s.chip.last_event[1], s.chip.last_event[2], s.senseRc);
    snprintf(native_touch_rows[3], sizeof native_touch_rows[3],
        "FTS rd%u ev%u in%u mv%u up%u er%u/%02x rdy%u rearm%u c%u %d,%d hid%u irq%u/%u xf%d",
        s.reads, s.drained, s.core.enters, s.core.motions, s.core.leaves, s.core.errors, s.core.last_error[0],
        s.core.readies, s.rearms, native_touch_contacts, native_touch_last_x, native_touch_last_y, native_touch_hid_reports,
        native_touch_irq_stats[1], native_touch_irq_stats[2], s.lastRc);
}
void mark(const Session &s, unsigned step) {native_touch_step = step; rows(s);}

static void (*gTouchSink)(void *);
static void *gTouchSinkContext;

void publish(const Session &s, unsigned count, const fts_point *p) {
    native_touch_seq = native_touch_seq + 1;
    __asm__ volatile("dmb ish" ::: "memory");
    native_touch_count = count;
    for (unsigned i = 0; i < count && i < kPublishSlots; ++i) {
        int x, y;
        fts_map_point(&s.map, p[i].x, p[i].y, &x, &y);
        native_touch_xs[i] = x;
        native_touch_ys[i] = y;
        // HID Touch Screen Contact Identifier must be non-zero (1..10) so active finger 0 never collides with zeroed unused report slots.
        native_touch_ids[i] = p[i].id + 1;
    }
    __asm__ volatile("dmb ish" ::: "memory");
    native_touch_seq = native_touch_seq + 1;
    if (count > 0) {
        fuxi_cpufreq_wake();
        fuxi_gpu_dcvs_wake();
    }
    if (void (*sink)(void *) = __atomic_load_n(&gTouchSink, __ATOMIC_ACQUIRE)) sink(gTouchSinkContext);
}

bool snapshot(Session &s) {
    mark(s, 1);
    if (!mapRegion(TB_GCC_BASE + 0x0000, 0x1000, s.gccLow) || !mapRegion(TB_GCC_BASE + 0x18000, 0x1000, s.gccS4) ||
        !mapRegion(TB_GCC_BASE + 0x23000, 0x1000, s.gccHalt) || !mapRegion(TB_GCC_BASE + 0x52000, 0x1000, s.gccVote) ||
        !mapRegion(ftb_tlmm_ctl(FTB_GPIO_IRQ), 0x1000, s.tlmmIrq) || !mapRegion(ftb_tlmm_ctl(FTB_GPIO_RESET), 0x1000, s.tlmmReset) ||
        !mapRegion(ftb_tlmm_ctl(FTB_GPIO_SPI_MISO), 4 * FTB_GPIO_STRIDE, s.tlmmSpi)) {
        fail(1, -12);
        return false;
    }
    uint32_t *v = s.vals;
    v[0] = rd32(s.gccVote.va, TB_GCC_VOTE_ENABLE & 0xfff);
    v[1] = rd32(s.gccHalt.va, TB_HALT_M_AHB & 0xfff);
    v[2] = rd32(s.gccHalt.va, TB_HALT_S_AHB & 0xfff);
    v[3] = rd32(s.gccHalt.va, TB_HALT_CORE & 0xfff);
    v[4] = rd32(s.gccHalt.va, TB_HALT_CORE_2X & 0xfff);
    v[5] = rd32(s.gccS4.va, TB_HALT_S4 & 0xfff);
    v[6] = rd32(s.gccLow.va, TB_GCC_GPLL0_MODE);
    for (unsigned l = 0; l < TB_DFS_LEVELS; ++l) {
        uint32_t cfg = rd32(s.gccS4.va, (TB_S4_RCG + TB_RCG_PERF_CFG(l)) & 0xfff);
        uint32_t m = rd32(s.gccS4.va, (TB_S4_RCG + TB_RCG_PERF_M(l)) & 0xfff);
        uint32_t n = rd32(s.gccS4.va, (TB_S4_RCG + TB_RCG_PERF_N(l)) & 0xfff);
        s.levelHz[l] = tb_dfs_level_hz(cfg, m, n);
    }
    for (unsigned i = 0; i < 4; ++i) v[9 + i] = rd32(s.tlmmSpi.va, i * FTB_GPIO_STRIDE);
    v[13] = rd32(s.tlmmReset.va, 0) | rd32(s.tlmmReset.va, 4) << 16;
    v[14] = rd32(s.tlmmIrq.va, 0) | rd32(s.tlmmIrq.va, 4) << 16;
    // Dynamically allocate the 128 KiB AOP cmd-db scratch copy so kernel __DATA stays compact.
    s.vddAddr = s.avddAddr = 0;
    Region dbw;
    if (mapRegion(kCmdDbBase, kCmdDbSize, dbw)) {
        uint8_t *db = static_cast<uint8_t *>(IOMalloc(kCmdDbSize));
        if (db) {
            for (size_t i = 0; i < kCmdDbSize; i += 4) {
                const uint32_t w = rd32(dbw.va, static_cast<uint32_t>(i));
                memcpy(db + i, &w, 4);
            }
            QcomRpmhResource res;
            if (!qcom_cmd_db_find(db, kCmdDbSize, FTB_VDD_RPMH_RESOURCE, &res)) s.vddAddr = res.address;
            if (!qcom_cmd_db_find(db, kCmdDbSize, FTB_AVDD_RPMH_RESOURCE, &res)) s.avddAddr = res.address;
            IOFree(db, kCmdDbSize);
        }
    }
    return true;
}

int rpmhSend(Session &s, const QcomRscLayout &layout, const uint32_t *addresses, const uint32_t *values, unsigned count) {
    AppsSmmuLock tcsOwner;
    if (!tcsOwner.ready()) return -16;
    QcomRpmhWrite writes[24];
    const uint32_t base = layout.tcs_stride * s.tcs;
    unsigned i = 0;
    for (; i < 1000 && rd32(s.rsc.va, kTcsOffset + base + layout.status) == 0; ++i) IODelay(10);
    if (i == 1000) return -16;
    const unsigned n = qcom_rpmh_active_request(&layout, s.tcs, addresses, values, count, writes, 24);
    if (!n) return -22;
    for (unsigned k = 0; k < n; ++k) wr32(s.rsc.va, kTcsOffset + writes[k].offset, writes[k].value);
    for (i = 0; i < 1000 && !(rd32(s.rsc.va, kTcsOffset + layout.irq_status) & (1u << s.tcs)); ++i) IODelay(10);
    if (i == 1000) s.rpmhWait = -1;
    else if (s.rpmhWait >= 0 && s.rpmhWait < static_cast<int>(i)) s.rpmhWait = static_cast<int>(i);
    const unsigned m = qcom_rpmh_finish(&layout, s.tcs, writes, 24);
    for (unsigned k = 0; k < m; ++k) wr32(s.rsc.va, kTcsOffset + writes[k].offset, writes[k].value);
    return 0;
}

bool powerOn(Session &s) {
    mark(s, 20);
    const uint32_t vdd = s.vddAddr ? s.vddAddr : FTB_VDD_RPMH_ADDR, avdd = s.avddAddr ? s.avddAddr : FTB_AVDD_RPMH_ADDR;
    if (!mapRegion(kAppsRscDrv2, 0x10000, s.rsc)) {fail(20, -12); return false;}
    const QcomRscLayout layout = qcom_rsc_layout(rd32(s.rsc.va, 0));
    constexpr unsigned kCmds = sizeof ftb_power_on_cmds / sizeof ftb_power_on_cmds[0];
    for (unsigned first = 0; first < kCmds && !s.rpmhRc;) {
        const uint32_t rail = ftb_power_on_cmds[first].addr & ~0xffu;
        uint32_t addresses[4], values[4];
        unsigned n = 0;
        for (; first < kCmds && n < 4 && (ftb_power_on_cmds[first].addr & ~0xffu) == rail; ++first, ++n) {
            const uint32_t base = rail == FTB_VDD_RPMH_ADDR ? vdd : rail == FTB_AVDD_RPMH_ADDR ? avdd : rail;
            addresses[n] = base + (ftb_power_on_cmds[first].addr & 0xffu);
            values[n] = ftb_power_on_cmds[first].data;
        }
        s.rpmhRc = rpmhSend(s, layout, addresses, values, n);
    }
    if (s.rpmhRc) {fail(21, s.rpmhRc); return false;}
    IOSleep(FTB_POWER_SETTLE_MS);
    return true;
}

bool enable(Session &s, bool power) {
    mark(s, 2);
    if (power && !powerOn(s)) return false;
    wr32(s.gccVote.va, TB_GCC_GPLL0_ENABLE & 0xfff, rd32(s.gccVote.va, TB_GCC_GPLL0_ENABLE & 0xfff) | 1u);
    for (unsigned i = 0; i < 10000 && !(rd32(s.gccLow.va, TB_GCC_GPLL0_MODE) & (1u << 31)); ++i) IODelay(10);
    s.vals[6] = rd32(s.gccLow.va, TB_GCC_GPLL0_MODE);
    wr32(s.gccVote.va, TB_GCC_VOTE_ENABLE & 0xfff, rd32(s.gccVote.va, TB_GCC_VOTE_ENABLE & 0xfff) | TB_VOTE_ALL);
    auto running = [](uint32_t cbcr) {return !(cbcr & TB_CBCR_CLK_OFF) || (cbcr & 2u);};
    bool ok = false;
    for (unsigned i = 0; i < 2000 && !ok; ++i) {
        ok = running(rd32(s.gccHalt.va, TB_HALT_M_AHB & 0xfff)) && running(rd32(s.gccHalt.va, TB_HALT_S_AHB & 0xfff)) &&
             !(rd32(s.gccHalt.va, TB_HALT_CORE & 0xfff) & TB_CBCR_CLK_OFF) &&
             !(rd32(s.gccHalt.va, TB_HALT_CORE_2X & 0xfff) & TB_CBCR_CLK_OFF) &&
             !(rd32(s.gccS4.va, TB_HALT_S4 & 0xfff) & TB_CBCR_CLK_OFF);
        if (!ok) IODelay(10);
    }
    s.vals[0] = rd32(s.gccVote.va, TB_GCC_VOTE_ENABLE & 0xfff);
    s.vals[1] = rd32(s.gccHalt.va, TB_HALT_M_AHB & 0xfff);
    s.vals[2] = rd32(s.gccHalt.va, TB_HALT_S_AHB & 0xfff);
    s.vals[3] = rd32(s.gccHalt.va, TB_HALT_CORE & 0xfff);
    s.vals[4] = rd32(s.gccHalt.va, TB_HALT_CORE_2X & 0xfff);
    s.vals[5] = rd32(s.gccS4.va, TB_HALT_S4 & 0xfff);
    if (!ok) {fail(2, -110); return false;}
    for (unsigned i = 0; i < 3; ++i) wr32(s.tlmmSpi.va, i * FTB_GPIO_STRIDE, pinCfg(TB_FUNC_QUP1_SE4, 6, kPullDown));
    wr32(s.tlmmSpi.va, 3 * FTB_GPIO_STRIDE, pinCfg(TB_FUNC_QUP1_SE4, 6, kPullUp));
    wr32(s.tlmmReset.va, 4, kOutHigh);
    wr32(s.tlmmReset.va, 0, pinCfg(0, 8, kPullUp) | kOutputEnable);
    wr32(s.tlmmIrq.va, 0, pinCfg(0, 8, kPullUp));
    for (unsigned i = 0; i < 4; ++i) s.vals[9 + i] = rd32(s.tlmmSpi.va, i * FTB_GPIO_STRIDE);
    s.vals[13] = rd32(s.tlmmReset.va, 0) | rd32(s.tlmmReset.va, 4) << 16;
    s.vals[14] = rd32(s.tlmmIrq.va, 0) | rd32(s.tlmmIrq.va, 4) << 16;
    mark(s, 3);
    if (!mapRegion(TB_QUP_WRAPPER_BASE, 0x2000, s.wrapper) || !mapRegion(FTB_SE_BASE, FTB_SE_SIZE, s.se)) {fail(3, -12); return false;}
    s.spi.se = (struct geni_io){reinterpret_cast<void *>(s.se.va), ioRd, ioWr, ioDelayUs};
    s.spi.wrapper = (struct geni_io){reinterpret_cast<void *>(s.wrapper.va), ioRd, ioWr, ioDelayUs};
    int r = geni_spi_read_info(&s.spi);
    s.vals[17] = s.spi.info.qup_hw_version;
    if (r) {fail(3, r); return false;}
    return true;
}

bool prepareDma(Session &s) {
    mark(s, 41);
    s.dmaMem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        2 * kDmaBytes, 0xfffffff000ULL);
    if (!s.dmaMem || s.dmaMem->prepare() != kIOReturnSuccess) {fail(41, -12); return false;}
    addr64_t seg_len = 0;
    s.dmaPhys = s.dmaMem->getPhysicalSegment(0, &seg_len);
    uint8_t *virt = static_cast<uint8_t *>(s.dmaMem->getBytesNoCopy());
    if (!virt || !s.dmaPhys || seg_len < 2 * kDmaBytes) {fail(42, -14); return false;}
    memset(virt, 0, 2 * kDmaBytes);
    cacheRange(virt, 2 * kDmaBytes, 1);
    if (!mapRegion(TB_APPS_SMMU_BASE, TB_APPS_SMMU_SIZE, s.smmu)) {fail(43, -12); return false;}
    struct smmu_io io = {reinterpret_cast<void *>(s.smmu.va), smmuRd, smmuWr};
    struct smmu_plan plan = smmu_plan_bypass(&io, FTB_QUP_SMMU_SID, s.dmaPhys, 2 * kDmaBytes);
    s.smmuSlot = static_cast<int>(plan.slot);
    s.smmuBank = static_cast<int>(plan.bank);
    if (plan.error) {s.smmuErr = 1; fail(43, -101); return false;}
    if (smmu_configure_bypass(&io, &plan, FTB_QUP_SMMU_SID)) {s.smmuErr = 2; fail(44, -102); return false;}
    s.spi.use_dma = 1;
    s.spi.dma.ctx = nullptr;
    s.spi.dma.clean = dmaClean;
    s.spi.dma.clean_inval = dmaCleanInval;
    s.spi.dma.inval = dmaInval;
    s.spi.dma.tx_virt = virt;
    s.spi.dma.rx_virt = virt + kDmaBytes;
    s.spi.dma.tx_phys = s.dmaPhys;
    s.spi.dma.rx_phys = s.dmaPhys + kDmaBytes;
    s.spi.dma.size = kDmaBytes;
    return true;
}

bool openBus(Session &s, unsigned hz) {
    mark(s, 4);
    s.spi.poll_limit = 400000;
    s.spi.poll_only = 2;
    if (s.spi.info.fifo_disabled && !prepareDma(s)) return false;
    int r = geni_spi_init(&s.spi);
    if (r) {fail(4, r); return false;}
    struct tb_clock_choice choice = {};
    if (tb_choose_clock(s.levelHz, TB_DFS_LEVELS, s.spi.oversampling, hz, &choice)) {fail(5, -22); return false;}
    s.level = choice.level;
    s.div = choice.div;
    s.actualHz = choice.actual_hz;
    r = geni_spi_set_clock(&s.spi, hz, static_cast<unsigned>(choice.sclk_hz), choice.level);
    if (r) {fail(5, r); return false;}
    r = geni_spi_setup(&s.spi, FTB_SPI_MODE, 0);
    if (r) {fail(5, r); return false;}
    return true;
}
}  // namespace

extern "C" void native_touch_set_sink(void (*sink)(void *), void *context) {
    gTouchSinkContext = context;
    __atomic_store_n(&gTouchSink, sink, __ATOMIC_RELEASE);
}

static volatile uint32_t gTouchIrqEvents;
static volatile uint32_t *gTouchPin;
static void touchIrq(void *) {
    if (!(gTouchPin[0xc / 4] & 1)) {native_touch_irq_stats[2] = native_touch_irq_stats[2] + 1; return;}
    gTouchPin[0xc / 4] = 0;
    native_touch_irq_stats[1] = native_touch_irq_stats[1] + 1;
    __atomic_fetch_add(&gTouchIrqEvents, 1, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gTouchIrqEvents);
}
static bool armTouchIrq(Session &s) {
    gTouchPin = reinterpret_cast<volatile uint32_t *>(s.tlmmIrq.va);
    uint32_t cfg = gTouchPin[0x8 / 4];
    cfg &= ~((7u << 5) | (3u << 2) | (1u << 1) | 1u);
    cfg |= (3u << 5) | (2u << 2) | (1u << 1) | (1u << 4);
    gTouchPin[0x8 / 4] = cfg;
    gTouchPin[0xc / 4] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    const IOReturn rc = armcpu_spi_attach(32 + FTB_TLMM_SUMMARY_GIC_SPI, false, touchIrq, nullptr, nullptr, nullptr);
    native_touch_irq_stats[3] = static_cast<uint32_t>(rc);
    if (rc) {native_touch_irq_stats[0] = 2; return false;}
    gTouchPin[0x8 / 4] = cfg | 1u;
    native_touch_irq_stats[0] = 1;
    return true;
}
static bool lineLow(const Session &s) {return (rd32(s.tlmmIrq.va, 4) & 1) == 0;}

static void report(const Session &s) {
    rows(s);
    printf("[fuxi-touch] stage %u/%u | %s | %s | %s | %s\n",
           native_touch_stage_done, native_touch_stage_req,
           native_touch_rows[0], native_touch_rows[1], native_touch_rows[2], native_touch_rows[3]);
}

// fuxi 12-16 (user: the screen must follow the finger): the runtime touch commands of Xiaomi's fts_spi driver
// (xiaomi-8550-kernel/vendor_qcom_opensource_touch-drivers fts_spi/fts.c). touch-rate=1: fts_set_report_rate, C0 20 01.
// touch-follow=1..5: fts_update_touchmode_data, C0 17 <game> <active> <tap> <stability> <follow x3> <aim>, with the driver's own
// defaults and touch-follow-performance of fuxi-sm8550.dtsi (level 3 is the default there); C0 13 reads 8 bytes back.
// Both are off by default and last until the controller is reset; nothing is written to its flash.
static void touchTune(Session &s) {
    unsigned rate = 0, follow = 0;
    PE_parse_boot_argn("touch-rate", &rate, sizeof rate);
    PE_parse_boot_argn("touch-follow", &follow, sizeof follow);
    fts_chip &c = s.chip;
    if (rate == 1) {
        memset(c.tx, 0, 8); c.tx[0] = 0xC0; c.tx[1] = 0x20; c.tx[2] = 0x01;
        const int rc = c.bus->xfer(c.bus->ctx, c.tx, c.rx, 3);
        printf("[fuxi-touch] high report rate requested rc=%d\n", rc);
    }
    if (follow >= 1 && follow <= 5) {
        const uint8_t cmd[10] = {0xC0, 0x17, 0x01, 0x00, 0x78, 0x0F, (uint8_t)(12 - 2 * follow), 0x0F, 0x01, 0x06};
        memcpy(c.tx, cmd, sizeof cmd);
        const int rc = c.bus->xfer(c.bus->ctx, c.tx, c.rx, sizeof cmd);
        IOSleep(20);
        memset(c.tx, 0, 16); c.tx[0] = 0xC0; c.tx[1] = 0x13;
        const int rd = c.bus->xfer(c.bus->ctx, c.tx, c.rx, 2 + FTS_DUMMY_BYTES + 8);
        const uint8_t *v = c.rx + 2 + FTS_DUMMY_BYTES;
        printf("[fuxi-touch] follow level %u rc=%d read rc=%d %02x %02x %02x %02x %02x %02x %02x %02x\n", follow, rc, rd,
               v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
    }
}
// One line per real stroke: how often the panel reported while a finger moved.
static void strokeStat(unsigned contacts, unsigned before) {
    static uint64_t first, last, longest, longestAt; static unsigned reports, lines, over12, over20; static int lx, ly, gapMove;
    const uint64_t now = mach_absolute_time();
    if (contacts && !before) {first = last = now; longest = longestAt = 0; reports = over12 = over20 = 0; gapMove = 0; lx = native_touch_last_x; ly = native_touch_last_y; return;}
    if (!before) return;
    {
        uint64_t stepNs = 0; absolutetime_to_nanoseconds(now - last, &stepNs);
        if (stepNs > 12000000ull) ++over12;
        if (stepNs > 20000000ull) ++over20;
        const int dx = native_touch_last_x - lx, dy = native_touch_last_y - ly;
        if (now - last > longest) {longest = now - last; longestAt = last - first; gapMove = (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);}
        lx = native_touch_last_x; ly = native_touch_last_y;
    }
    last = now; ++reports;
    if (contacts) return;
    uint64_t ns = 0, gap = 0, at = 0;
    absolutetime_to_nanoseconds(longestAt, &at);
    absolutetime_to_nanoseconds(now - first, &ns); absolutetime_to_nanoseconds(longest, &gap);
    if (ns >= 100000000ull && lines < 200) {
        ++lines;
        printf("[fuxi-touch] stroke %llu ms, %u reports, %llu Hz, longest gap %llu us at %llu ms (moved %d), over 12 ms %u, over 20 ms %u\n", (unsigned long long)(ns / 1000000ull), reports,
               (unsigned long long)(reports * 1000000000ull / ns), (unsigned long long)(gap / 1000ull), (unsigned long long)(at / 1000000ull), gapMove, over12, over20);
    }
}
static bool drain(Session &s) {
    for (unsigned round = 0; round < 8; ++round) {
        unsigned count = 0;
        native_touch_loop_step = 2;
        if (fts_read_events(&s.chip, s.events, &count)) {fail(11, FTS_ERR_BUS); return false;}
        ++s.reads;
        if (!count) return true;
        s.drained += count;
        native_touch_valid = native_touch_valid + 1;
        native_touch_loop_step = 3;
        const uint32_t prevContacts = native_touch_contacts;
        if (fts_touch_apply_events(&s.core, s.events, count)) {
            fts_point pts[FTS_SLOTS];
            const unsigned n = fts_touch_contacts(&s.core, pts, FTS_SLOTS);
            native_touch_contacts = n;
            if (n) {native_touch_last_x = pts[0].x; native_touch_last_y = pts[0].y;}
            native_touch_frames = native_touch_frames + 1;
            publish(s, n, pts);
            strokeStat(n, prevContacts);
            if ((n != prevContacts) && (s.loggedEvents < 16 || (n >= 2 && s.loggedEvents < 32))) {
                ++s.loggedEvents;
                printf("[fuxi-touch] contact n=%u id0=%d raw=(%d,%d) px=(%d,%d) hid=%u irq=%u multi=%u/%u/%u edge=%u/%u/%u\n",
                       n, n ? (pts[0].id + 1) : 0, native_touch_last_x, native_touch_last_y,
                       ftb_to_pixel_x(native_touch_last_x), ftb_to_pixel_y(native_touch_last_y),
                       native_touch_hid_reports, native_touch_irq_stats[1],
                       native_touch_hid_multi[0], native_touch_hid_multi[1], native_touch_hid_multi[2],
                       native_touch_edge_install[0], native_touch_edge_stats[1], native_touch_edge_stats[2]);
            }
        }
        if (s.core.reset_needed) {
            ++s.rearms;
            s.core.reset_needed = 0;
            s.resetRc = fts_reset(&s.chip);
            s.senseRc = fts_start_sensing(&s.chip);
            if (!s.senseRc) touchTune(s);
        }
        if (!lineLow(s)) return true;
    }
    return true;
}

// fuxi-tsim=<s>: scripted touch for unattended smoothness runs (no finger on the panel). From <s> seconds after the touch loop starts, for 90 s
// it publishes, in controller units, two unlock swipes up from the bottom edge, then a horizontal home-screen page swipe every
// second (250 ms of contact, 8 ms steps, alternating direction), through the same publish() the FTM5 events take.
// Real touches are not read while it runs. [fuxi-tsim] lines say when it starts and ends and how many swipes it made.
static unsigned gSimStartS;
static bool gSimApps;
static bool gSimPull;    // claude 12-16: fuxi-tsim >= 3000: unlock, then pull the lock screen down and push it up again every 3 s
static bool gSimScene;   // claude 12-16: fuxi-tsim >= 4000: App Library, Today view, and a drag right after unlocking (simScene)
static bool gSimStore;   // claude 12-13: fuxi-tsim >= 2000: unlock, open App Store once and leave it open
// claude 12-11: per-tap samples of SpringBoard/backboardd and the GPU while an app opens (BootProcessProbe.c fuxi_tsim_probe).
extern "C" {
struct fuxi_tsim_proc { uint64_t main_cpu, proc_cpu, main_pc, main_lr; uint32_t main_state, running, slide; int32_t main_trap; int pid; };
void fuxi_tsim_probe(struct fuxi_tsim_proc out[2]);
struct fuxi_tsim_prev { int pid; uint64_t cpu; };
struct fuxi_tsim_busy { char name[18]; int pid; uint64_t delta, main_pc, main_lr; uint32_t main_state, running, slide; int32_t main_trap; int base; struct fuxi_tsim_prev *prev; };
void fuxi_tsim_busiest(struct fuxi_tsim_busy *out, int base, struct fuxi_tsim_prev *prev);
struct fuxi_stk_row { char name[18]; int pid; unsigned idx, slide; int32_t trap; uint64_t pc, lr, fp; };
struct fuxi_stk_ctx { unsigned n; fuxi_stk_row row[32]; };
void fuxi_tsim_stacks(unsigned app, struct fuxi_stk_ctx *ctx);
extern volatile uint32_t native_adreno_method_stats[20][4] __attribute__((weak_import));
}
static constexpr unsigned kStallSamples = 58, kStallStepMs = 24;   // 0..1392 ms after the tap: the whole opening (was 600 ms; most pauses > 100 ms start later)
struct StallSample { uint16_t t; uint16_t sbMain, sbProc, bbMain, bbProc; uint8_t sbSt, bbSt, sbRun, bbRun; int16_t sbTrap; uint16_t gpu, flips; uint64_t sbPc, sbLr; };
struct BusySample { char name[18]; int pid; uint16_t ms10; uint8_t st, run; int16_t trap; uint32_t slide; uint64_t pc; };
// Allocated at the first simulated tap, not static: kernel __DATA is full (the fileset layout refused ~20 KiB more).
struct StallStore { StallSample stall[kStallSamples]; BusySample busy[kStallSamples]; fuxi_tsim_prev prev[1024]; fuxi_stk_ctx stk; };
static StallStore *gStore;   // busy: same index as stall, filled only while no flip arrives
static bool gBusyBase;
static uint8_t gStillRun, gStkDumps;   // still samples in a row; stack dumps so far
static uint8_t gStkApp;   // the tap number in progress
static unsigned gStallN;
static uint32_t gStallSlide;
static uint64_t gStallPrevSb[2], gStallPrevBb[2];
static uint32_t gStallPrevGpu, gStallPrevFlips;
static uint32_t stallGpuCount() { return &native_adreno_method_stats ? native_adreno_method_stats[5][0] + native_adreno_method_stats[19][0] : 0; }
static uint16_t stallUs100(uint64_t now, uint64_t &prev) {   // CPU time since the previous sample, in 0.1 ms
    uint64_t ns = 0;
    if (prev && now >= prev) absolutetime_to_nanoseconds(now - prev, &ns);
    prev = now;
    const uint64_t v = ns / 100000ull;
    return (uint16_t)(v > 65535 ? 65535 : v);
}
static bool stackDumps() {
    static int on = -1;
    if (on < 0) {unsigned v = 0; PE_parse_boot_argn("tstk", &v, sizeof v); on = v != 0;}
    return on != 0;
}
static void stallSample(unsigned t, uint32_t flips) {
    if (!gStore && !(gStore = (StallStore *)IOMallocZeroData(sizeof(StallStore)))) return;
    fuxi_tsim_proc p[2];
    fuxi_tsim_probe(p);
    const uint32_t gpu = stallGpuCount();
    StallSample s = {};
    s.t = (uint16_t)t;
    s.sbMain = stallUs100(p[0].main_cpu, gStallPrevSb[0]); s.sbProc = stallUs100(p[0].proc_cpu, gStallPrevSb[1]);
    s.bbMain = stallUs100(p[1].main_cpu, gStallPrevBb[0]); s.bbProc = stallUs100(p[1].proc_cpu, gStallPrevBb[1]);
    s.sbSt = (uint8_t)p[0].main_state; s.bbSt = (uint8_t)p[1].main_state;
    s.sbRun = (uint8_t)p[0].running; s.bbRun = (uint8_t)p[1].running; s.sbTrap = (int16_t)p[0].main_trap;
    s.sbPc = p[0].main_pc; s.sbLr = p[0].main_lr;
    if (p[0].slide) gStallSlide = p[0].slide;
    s.gpu = (uint16_t)(gpu - gStallPrevGpu); s.flips = (uint16_t)(flips - gStallPrevFlips);
    gStallPrevGpu = gpu; gStallPrevFlips = flips;
    if (gStallN >= kStallSamples) return;
    BusySample &b = gStore->busy[gStallN];
    b = {};
    if (s.flips || !t) gStillRun = 0; else if (gStillRun < 255) ++gStillRun;
    if (gStillRun == 8 && t < 900 && gStkDumps < 10 && stackDumps()) {++gStkDumps; fuxi_tsim_stacks(gStkApp, &gStore->stk);}
    if (s.flips) gBusyBase = false;
    else {   // still screen: the first such sample only stores the times, the next ones name the busiest process since then
        fuxi_tsim_busy q;
        fuxi_tsim_busiest(&q, gBusyBase ? 0 : 1, gStore->prev);
        gBusyBase = true;
        if (q.pid) {
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(q.delta, &ns);
            strlcpy(b.name, q.name, sizeof b.name);
            b.pid = q.pid; b.ms10 = (uint16_t)(ns / 100000ull > 65535 ? 65535 : ns / 100000ull);
            b.st = (uint8_t)q.main_state; b.run = (uint8_t)q.running; b.trap = (int16_t)q.main_trap; b.slide = q.slide; b.pc = q.main_pc;
        }
    }
    gStore->stall[gStallN++] = s;
}
// One line per long pause: the samples inside it. Each sample: t ms | SpringBoard main ms (R runnable / W waiting, syscall) /
// all threads ms (runnable threads) | backboardd main / all | GPU submits | display flips, CPU in ms since the previous sample.
static void stallReport(unsigned k, unsigned gapAt, unsigned gap) {
    static unsigned reports;
    if (gap < (gSimScene || gSimPull ? 28u : 100u) || reports >= 60 || !gStore) return;
    ++reports;
    char line[1200];
    int at = snprintf(line, sizeof line, "[fuxi-tsim-stall] app %u pause %u ms at %u ms:", k, gap, gapAt);
    for (unsigned i = 0; i < gStallN && at < (int)sizeof line - 80; ++i) {
        const StallSample &s = gStore->stall[i];
        if (s.t < gapAt || s.t > gapAt + gap + kStallStepMs) continue;   // samples that end inside the pause, and the one after
        at += snprintf(line + at, sizeof line - (size_t)at, " %u|sb %u.%u%c%d/%u.%u(%u)|bb %u.%u%c/%u.%u(%u)|g%u|f%u", s.t,
                       s.sbMain / 10, s.sbMain % 10, (s.sbSt & 4) ? 'R' : 'W', s.sbTrap, s.sbProc / 10, s.sbProc % 10, s.sbRun,
                       s.bbMain / 10, s.bbMain % 10, (s.bbSt & 4) ? 'R' : 'W', s.bbProc / 10, s.bbProc % 10, s.bbRun, s.gpu, s.flips);
    }
    printf("%s\n", line);
    at = snprintf(line, sizeof line, "[fuxi-tsim-busy] app %u pause %u ms at %u ms:", k, gap, gapAt);
    for (unsigned i = 0; i < gStallN && at < (int)sizeof line - 90; ++i) {
        const StallSample &s = gStore->stall[i];
        const BusySample &b = gStore->busy[i];
        if (!b.pid || s.t < gapAt || s.t > gapAt + gap + kStallStepMs) continue;
        at += snprintf(line + at, sizeof line - (size_t)at, " %u|%s[%d] %u.%u ms (%u) %c%d %llx", s.t, b.name, b.pid, b.ms10 / 10, b.ms10 % 10,
                       b.run, (b.st & 4) ? 'R' : 'W', b.trap, (unsigned long long)(b.pc - b.slide));
    }
    printf("%s\n", line);
    char pcLine[1200];
    int pat = snprintf(pcLine, sizeof pcLine, "[fuxi-tsim-pc] app %u slide=0x%x:", k, gStallSlide);
    for (unsigned i = 0; i < gStallN && pat < (int)sizeof pcLine - 56; ++i) {
        const StallSample &s = gStore->stall[i];
        if (s.t < gapAt || s.t > gapAt + gap + kStallStepMs) continue;
        pat += snprintf(pcLine + pat, sizeof pcLine - (size_t)pat, " %u|%llx/%llx",
                        s.t, (unsigned long long)s.sbPc, (unsigned long long)s.sbLr);
    }
    printf("%s\n", pcLine);
}           // fuxi-tsim >= 1000: app open/close mode, starting at (value - 1000) s
extern "C" volatile uint32_t native_legacy_direct[14];   // LegacyDisplayProbe: [0] is the display flip count
static uint64_t gSimBaseAbs;   // the touch loop's start: the arch counter keeps running from power-on (fastboot time included)
extern "C" bool fuxi_buttons_click_power(void);   // FuxiButtonProbe: one 80 ms power press through the HID sink
// claude 12-16: pulling the lock screen down stops for 30-48 ms at about 150 ms, every time. Who is at work then: the user stacks of
// SpringBoard and the render server once the screen has been still for 17 ms, and again at 27 ms, while the finger moves.
static void stillDump(unsigned k, unsigned u, unsigned still) {
    // claude 12-16 evening: off unless tstk=1. The prints run in the thread that moves the finger, which then stands still: the 130 ms
    // "pause" at the start of today-in was this (24 ms in the one drag after the 48 dumps were used up).
    if (!stackDumps()) return;
    static unsigned dumps, n, lastK = ~0u;
    if (k != lastK) {lastK = k; n = 0;}
    if (!gStore || n >= 2 || dumps >= 48 || still < 17 + n * 10) return;
    ++n; ++dumps;
    printf("[fuxi-still] %u at %u ms, %u ms without a flip\n", k, u, still);
    fuxi_tsim_stacks(k, &gStore->stk);
}
// claude 12-16 (user: the App Library, the page left of the home screen, and dragging the home screen right after an unlock drop frames).
// Three scenes of 28 s. In each, one step is a 250 ms drag at an even speed and the time until the next; kind -1 only gets to the place.
// Reported per measured step: flips, steps longer than 12 ms (late) and 20 ms, the longest pause and where.
struct SceneStep {unsigned ms; int kind; int fromX, fromY, toX, toY;};
extern "C" volatile uint32_t native_legacy_late[24] __attribute__((weak_import));   // GopFramebuffer: why frames came late
static bool simScene(unsigned ms, fts_point &pt) {
    static uint32_t late0[24];
    static const SceneStep left = {800, -1, 9000, 14000, 1800, 14000}, right = {800, -1, 1800, 14000, 9000, 14000};
    static const SceneStep libOut = {1200, 0, 1800, 14000, 9000, 14000}, libIn = {1200, 1, 9000, 14000, 1800, 14000};
    static const SceneStep todayOut = {1200, 2, 9000, 14000, 1800, 14000}, todayIn = {1200, 3, 1800, 14000, 9000, 14000};
    static const SceneStep cover = {1300, 4, 3000, 100, 3000, 22100}, unlock = {350, 5, 5400, 23800, 5400, 12800};
    static const SceneStep dragL = {700, 6, 9000, 14000, 1800, 14000}, dragR = {900, 7, 1800, 14000, 9000, 14000};
    static const char *const names[] = {"library-out", "library-in", "today-out", "today-in", "cover-down", "unlock", "drag-after-unlock", "drag-back"};
    static unsigned n, startMs, flips0, last, lastMs, steps, late, late2, maxGap, maxGapAt, firstMs;
    static const SceneStep *cur;
    const unsigned scene = ms / 28000, at = ms % 28000, flips = native_legacy_direct[0];
    static unsigned curScene = ~0u, idx;
    if (scene > 2) return false;
    if (!cur || scene != curScene || ms - startMs >= cur->ms) {
        if (cur && cur->kind >= 0 && scene == curScene) {
            printf("[fuxi-tsim] scene %u %s: first flip %u ms, %u flips, %u steps, late>12ms %u >20ms %u, longest pause %u ms at %u ms\n",
                   n, names[cur->kind], firstMs, flips - flips0, steps, late, late2, maxGap, maxGapAt);
            if (&native_legacy_late[0]) {
                uint32_t d[24];
                for (unsigned i = 0; i < 24; ++i) d[i] = native_legacy_late[i] - late0[i];
                printf("[fuxi-why] %u %s: frames %u late %u = given late %u, given tight %u, gpu %u, panel %u | given->shown avg %u us, fence avg %u us\n",
                       n, names[cur->kind], d[7], d[0], d[1], d[2], d[3], d[4], d[0] ? d[5] / d[0] : 0, d[0] ? d[6] / d[0] : 0);
                printf("[fuxi-phase] %u %s: handed over by eighth of the period %u %u %u %u %u %u %u %u | refreshes to the panel 0: %u 1: %u 2: %u 3: %u more: %u\n",
                       n, names[cur->kind], d[8], d[9], d[10], d[11], d[12], d[13], d[14], d[15], d[16], d[17], d[18], d[19], d[20] + d[21] + d[22] + d[23]);
            }
            stallReport(n, maxGapAt, maxGap); ++n;
        }
        if (scene != curScene) {curScene = scene; idx = 0;}
        if (at > 26000) {cur = nullptr; return false;}   // a pause between the scenes
        const unsigned i = idx++;
        if (scene == 0) cur = i < 6 ? &left : (i & 1) ? &libIn : &libOut;          // six pages at most, then the App Library
        else if (scene == 1) cur = i < 9 ? &right : (i & 1) ? &todayOut : &todayIn;
        else if (i == 0) cur = &left;                                              // back to the first home page
        else cur = (i & 3) == 1 ? &cover : (i & 3) == 2 ? &unlock : (i & 3) == 3 ? &dragL : &dragR;
        if (&native_legacy_late[0]) for (unsigned i = 0; i < 24; ++i) late0[i] = native_legacy_late[i];
        startMs = ms; flips0 = last = flips; lastMs = steps = late = late2 = maxGap = maxGapAt = firstMs = 0;
        gStkApp = (uint8_t)n; gStallN = 0; stallSample(0, flips); gStallN = 0;
    }
    const unsigned u = ms - startMs;
    if (cur->kind >= 0 && gStallN < kStallSamples && u >= (gStallN + 1) * kStallStepMs) stallSample(u, flips);
    if (flips != last) {
        last = flips; ++steps;
        if (!firstMs) firstMs = u ? u : 1;
        else {
            const unsigned gap = u - lastMs;
            if (gap < 100) {late += gap > 12; late2 += gap > 20;}   // longer: the animation had ended, or a stall (longest pause)
            if (gap > maxGap) {maxGap = gap; maxGapAt = lastMs;}
        }
        lastMs = u;
    } else if (cur->kind >= 0 && firstMs && u < 400) stillDump(n, u, u - lastMs);
    if (u >= 250) return false;
    pt.x = cur->fromX + (cur->toX - cur->fromX) * (int)u / 250;
    pt.y = cur->fromY + (cur->toY - cur->fromY) * (int)u / 250;
    return true;
}
static bool simTick(Session &s) {
    if (!gSimStartS) return false;
    uint64_t nowNs = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - gSimBaseAbs, &nowNs);
    const uint64_t startNs = (uint64_t)gSimStartS * 1000000000ull;
    if (nowNs < startNs) return false;
    const uint64_t ms = (nowNs - startNs) / 1000000ull;
    static unsigned state, swipes;   // state 0 before, 1 running, 2 done
    static bool down;
    if (state == 2) return false;
    if (state == 0) {state = 1; printf("[fuxi-tsim] start at %u s: 2 unlock swipes, then %s for 90 s\n", gSimStartS,
                                       gSimScene ? "App Library, Today, unlock and drag" : gSimPull ? "lock screen pulls" : gSimStore ? "App Store tap" : gSimApps ? "dock app open/close" : "page swipes");}
    fts_point pt = {};
    bool touch = false;
    if (ms >= (gSimApps ? 150000u : 90000u)) {   // 12-12: app mode 150 s
        state = 2;
        if (down) {publish(s, 0, &pt); native_touch_contacts = 0; down = false;}
        printf("[fuxi-tsim] done: %u swipes, touch seq %u\n", swipes, native_touch_seq);
        return false;
    }
    // fuxi 12-16: Auto-Lock works since daily-v3, so the screen can be off when the simulation starts. If the two unlock swipes did
    // not move a single frame, press the (virtual) power button once, wait 4 s and unlock again. At most two tries.
    static unsigned wakeFlips, wakeTries;
    static bool wakeArmed;
    if (ms < 1000 && !wakeArmed) {wakeArmed = true; wakeFlips = native_legacy_direct[0];}
    if (wakeArmed && ms >= 1700 && ms < 2000) {
        wakeArmed = false;
        const unsigned moved = native_legacy_direct[0] - wakeFlips;
        if (moved < 3 && wakeTries < 2) {
            ++wakeTries;
            const bool sent = fuxi_buttons_click_power();
            printf("[fuxi-tsim] screen off (%u flips during the unlock swipes): power click sent=%d, try %u\n", moved, sent, wakeTries);
            gSimStartS += 6;
            return false;
        }
        printf("[fuxi-tsim] screen on: %u flips during the unlock swipes, power clicks %u\n", moved, wakeTries);
    }
    if (ms < 2000) {   // unlock: bottom edge up to mid screen in 250 ms, at 0 and at 1 s
        const unsigned t = ms % 1000;
        if (t < 250) {touch = true; pt.x = 5400; pt.y = 23800 - (int)(t * 11000 / 250);}
    } else if (gSimScene) {
        touch = simScene((unsigned)ms - 2000, pt);
    } else if (gSimPull) {
        // claude 12-16 (user: pulling the lock screen down stutters): every 3 s an even 500 ms drag from the top edge to the bottom,
        // and at 1500 ms the same drag back up. Reports on even deadlines, so unevenness seen here does not come from the panel. For each
        // drag: flips while the finger moves, flips after it, the longest pause and where; the stall samples say who was busy.
        static unsigned k, phase0 = 2, flips0, last, lastMs, during, after, maxGap, maxGapAt, firstMs;
        static bool open;
        const unsigned t = (unsigned)((ms - 2000) % 3000), half = t >= 1500, u = half ? t - 1500 : t, flips = native_legacy_direct[0];
        if (half != phase0) {
            if (open) {
                printf("[fuxi-tsim] pull %u %s: first flip %u ms, %u flip steps while dragging, %u after, longest pause %u ms at %u ms, %u frames\n",
                       k, phase0 ? "up" : "down", firstMs, during, after, maxGap, maxGapAt, flips - flips0);
                stallReport(k, maxGapAt, maxGap); ++k;
            }
            open = true; phase0 = half; flips0 = last = flips; lastMs = firstMs = during = after = maxGap = maxGapAt = 0;
            gStkApp = (uint8_t)k; gStallN = 0; stallSample(0, flips); gStallN = 0;
        }
        if (gStallN < kStallSamples && u >= (gStallN + 1) * kStallStepMs) stallSample(u, flips);
        if (flips != last) {
            last = flips; if (u < 500) ++during; else ++after;
            if (!firstMs) firstMs = u; else if (u - lastMs > maxGap && lastMs < 500) {maxGap = u - lastMs; maxGapAt = lastMs;}
            lastMs = u;
        } else if (firstMs && u < 500) stillDump(k, u, u - lastMs);
        if (u < 500) {
            touch = true; pt.x = 3000;
            const int dy = (int)(u * 22000 / 500);
            pt.y = half ? 23900 - dy : 100 + dy;
        }
    } else if (gSimStore) {
        // claude 12-13 (user: test App Store alone): home page 1, grid row 3 column 2 (App Store) at 3 s, 80 ms tap; then nothing,
        // the store stays open so the USB screenshot and the AMS / FairPlay log show whether it loads.
        if (ms >= 3000 && ms < 3080) {touch = true; pt.x = 4150; pt.y = 14130;}
        static bool said;
        if (ms >= 3080 && !said) {said = true; printf("[fuxi-tsim] App Store tapped at %u s\n", gSimStartS + 3);}
    } else if (gSimApps) {
        // claude 12-09, app mode (fuxi-tsim=1000+<s>): tap a dock icon (slots 2 and 3 in turn, 80 ms), at 1400 ms swipe up from the
        // bottom edge to close it (250 ms), then wait a gap before the next tap: 350 ms and 1500 ms in turn, so a quick
        // close-then-open can be compared with a relaxed one. For every tap: the first and the last display flip before the swipe
        // (ms after the tap) and how many flips there were; "last" is when the opening animation settled.
        static uint64_t cycleStart = 2000;
        // 12-10: a flip right after the tap can still be the previous close animation, so also report (a) when that close
        // animation last moved (ms after the swipe began) and whether it was still moving when this tap landed, (b) flips during
        // the 80 ms press, and (c) the longest pause between two flips while opening and where it started: a stall shows there.
        static unsigned k, gap = 350, flips0, flipsSeen, firstMs, lastMs, last, prevCycleLen, closeLastMs, pressFlips, maxGap, maxGapAt;
        static unsigned prevClose, prevMoving;
        static bool reported = true;
        const unsigned cycleLen = 1650 + gap;
        if (ms >= cycleStart + cycleLen) {cycleStart += cycleLen; prevCycleLen = cycleLen; ++k; gap = (k & 1) ? 1500 : 350;}
        const unsigned t = (unsigned)(ms - cycleStart);
        const unsigned flips = native_legacy_direct[0];
        if (t < 80) {
            // 12-12 (user): not only two dock apps. 10 targets in turn: the 4 dock icons, then home-grid rows 1 and 2;
            // after every 1500 ms-gap cycle a horizontal page swipe (below), so the grid taps land on alternating pages.
            static const int tx[10] = {1650, 4150, 6650, 9150, 1650, 4150, 6650, 9150, 1650, 4150};
            static const int ty[10] = {22100, 22100, 22100, 22100, 3300, 3300, 3300, 3300, 5900, 5900};
            touch = true; pt.x = tx[k % 10]; pt.y = ty[k % 10];
            if (reported) {
                reported = false;
                prevClose = closeLastMs ? closeLastMs - 1400 : 0;
                prevMoving = (k && closeLastMs + 40 >= prevCycleLen) ? 1 : 0;
                flips0 = last = flips; flipsSeen = firstMs = lastMs = pressFlips = maxGap = maxGapAt = closeLastMs = 0;
                gStkApp = (uint8_t)k; gStallN = 0; stallSample(0, flips);   // baseline only: sample i (t >= 24 * i ms) covers the 24 ms before it
                gStallN = 0;
            }
            if (gStallN < kStallSamples && t >= (gStallN + 1) * kStallStepMs) stallSample(t, flips);
            if (flips != last) {last = flips; ++pressFlips;}
        } else if (t < 1400) {
            if (gStallN < kStallSamples && t >= (gStallN + 1) * kStallStepMs) stallSample(t, flips);
            if (flips != last) {
                last = flips; ++flipsSeen;
                if (!firstMs) firstMs = t; else if (t - lastMs > maxGap) {maxGap = t - lastMs; maxGapAt = lastMs;}
                lastMs = t;
            }
        } else {
            if (!reported) {
                reported = true;
                printf("[fuxi-tsim] app %u slot %u gap-before %u ms: first flip %u ms, settled %u ms, %u flip steps (%u frames); "
                       "prev close moved until %u ms (moving at tap %u), press flips %u, longest pause %u ms at %u ms\n", k,
                       k % 10u, k ? ((k & 1) ? 350u : 1500u) : 0u, firstMs, lastMs, flipsSeen, flips - flips0,
                       prevClose, prevMoving, pressFlips, maxGap, maxGapAt);
                stallReport(k, maxGapAt, maxGap);
            }
            if (flips != last) {last = flips; closeLastMs = t;}
            if (t < 1650) {touch = true; pt.x = 5400; pt.y = 23800 - (int)((t - 1400) * 9000 / 250);}
            else if (gap == 1500 && t >= 1900 && t < 2150) {   // home page swipe, direction alternating
                touch = true; const int dx = (int)((t - 1900) * 7200 / 250);
                pt.x = (k & 2) ? 1800 + dx : 9000 - dx; pt.y = 14000;
            }
        }
    } else {
        const uint64_t k = (ms - 2000) / 1000, t = (ms - 2000) % 1000;
        if (t < 250) {
            touch = true;
            const int dx = (int)(t * 7200 / 250);
            pt.x = (k & 1) ? 1800 + dx : 9000 - dx;
            pt.y = 14000;
        }
    }
    if (touch) {
        pt.id = 0;
        if (!down) {down = true; ++swipes;}
        native_touch_contacts = 1;
        publish(s, 1, &pt);
    } else if (down) {
        down = false;
        native_touch_contacts = 0;
        publish(s, 0, &pt);
    }
    return true;
}

static void touchThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "fuxi-touch");
    Session *s = static_cast<Session *>(IOMallocType(Session));
    if (!s) {fail(0, -12); return;}
    bzero(static_cast<void *>(s), sizeof *s);
    s->idRc = s->resetRc = s->senseRc = 99;
    unsigned stage = native_touch_stage_req, hz = FTB_SPI_HZ, power = 1, tcs = 2, mapFlags = 0;
    PE_parse_boot_argn("fuxi-touch-hz", &hz, sizeof hz);
    if (hz < 100000 || hz > FTB_SPI_HZ) hz = FTB_SPI_HZ;
    PE_parse_boot_argn("fuxi-touch-power", &power, sizeof power);
    PE_parse_boot_argn("fuxi-touch-tcs", &tcs, sizeof tcs);
    s->tcs = tcs < kActiveTcs ? tcs : 2;
    PE_parse_boot_argn("fuxi-touch-map", &mapFlags, sizeof mapFlags);
    s->map = (struct fts_map){FTB_X_MAX, FTB_Y_MAX, kHidXMax, kHidYMax, mapFlags & 7u};
    fts_touch_init(&s->core, 1, FTB_X_MAX, FTB_Y_MAX);
    do {
        if (!snapshot(*s)) break;
        native_touch_stage_done = 1;
        if (stage < 2) break;
        if (!enable(*s, power != 0)) break;
        native_touch_stage_done = 2;
        if (stage < 3) break;
        if (!openBus(*s, hz)) break;
        s->tx = static_cast<uint8_t *>(IOMalloc(FTS_XFER_MAX));
        s->rx = static_cast<uint8_t *>(IOMalloc(FTS_XFER_MAX));
        s->events = static_cast<uint8_t *>(IOMalloc(FTS_FIFO_DEPTH * FTS_EVENT_SIZE));
        if (!s->tx || !s->rx || !s->events) {fail(6, -12); break;}
        s->bus = (struct fts_bus){s, busXfer, busDelay, busReset};
        s->chip = {};
        s->chip.bus = &s->bus;
        s->chip.tx = s->tx;
        s->chip.rx = s->rx;
        mark(*s, 7);
        s->resetRc = fts_reset(&s->chip);
        s->idRc = fts_read_chip_id(&s->chip);
        rows(*s);
        if (s->resetRc) {fail(7, s->resetRc); break;}
        if (s->idRc) {fail(8, s->idRc); break;}
        native_touch_stage_done = 3;
        if (stage < 4) break;
        mark(*s, 9);
        s->senseRc = fts_start_sensing(&s->chip);
        if (s->senseRc) {fail(9, s->senseRc); break;}
        touchTune(*s);
        native_touch_stage_done = 4;
        mark(*s, 10);
        unsigned pollOnly = 0;
        PE_parse_boot_argn("fuxi-touch-poll", &pollOnly, sizeof pollOnly);
        const bool irqArmed = !pollOnly && armTouchIrq(*s);
        report(*s);
        printf("[fuxi-touch] ready: irqArmed=%u dma=%d fifo_dis=%d smmu=%d/%d\n",
               irqArmed ? 1u : 0u, s->spi.use_dma, s->spi.info.fifo_disabled, s->smmuSlot, s->smmuBank);
        uint32_t seen = gTouchIrqEvents;
        unsigned tick = 0;
        PE_parse_boot_argn("fuxi-tsim", &gSimStartS, sizeof gSimStartS);
        if (gSimStartS >= 4000) {gSimScene = true; gSimStartS -= 4000;}
        else if (gSimStartS >= 3000) {gSimPull = true; gSimStartS -= 3000;}
        else if (gSimStartS >= 2000) {gSimStore = true; gSimStartS -= 2000;}
        else if (gSimStartS >= 1000) {gSimApps = true; gSimStartS -= 1000;}
        gSimBaseAbs = mach_absolute_time();
        for (;;) {
            native_touch_loop_step = 1;
            if (simTick(*s)) {
                // Kerfand/UniXNU-fuxi r387: reports on absolute deadlines. IOSleep(8) gave under 120 reports a second, so a 120 Hz
                // screen had frames without a move. Every 4 ms; tsim-ms=8 sends every 8 ms instead (what the panel can give at best).
                static uint64_t next, period;
                if (!period) {
                    unsigned stepMs = 4; PE_parse_boot_argn("tsim-ms", &stepMs, sizeof stepMs);
                    if (stepMs < 2 || stepMs > 20) stepMs = 4;
                    nanoseconds_to_absolutetime(stepMs * 1000000ull, &period);
                }
                const uint64_t now = mach_absolute_time();
                next = next + period > now ? next + period : now + period;
                assert_wait_deadline((event_t)&gSimBaseAbs, THREAD_UNINT, next);
                thread_block(THREAD_CONTINUE_NULL);
                continue;
            }
            if (irqArmed) {
                // FTM5 is delta-driven and stops asserting IRQ when a finger pauses mid-gesture;
                // emit 60 Hz (16 ms) keepalive reports while contacts are held so SpringBoard's
                // swipe-up-and-pause App Switcher recognizer sees velocity drop to zero promptly.
                const uint32_t waitMs = native_touch_contacts ? 16u : 100u;
                assert_wait_timeout((event_t)&gTouchIrqEvents, THREAD_UNINT, waitMs, kMillisecondScale);
                bool timedOut = false;
                if (gTouchIrqEvents != seen || lineLow(*s)) clear_wait(current_thread(), THREAD_AWAKENED);
                else if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT) {++s->idleWakes; timedOut = true;}
                seen = gTouchIrqEvents;
                if (!lineLow(*s)) {
                    if (timedOut && native_touch_contacts) {
                        fts_point pts[FTS_SLOTS];
                        const unsigned n = fts_touch_contacts(&s->core, pts, FTS_SLOTS);
                        if (n) publish(*s, n, pts);
                    }
                    if ((++tick & 63) == 0) rows(*s);
                    continue;
                }
            } else {
                IOSleep(pollOnly ? 8 : 10);
            }
            if (!drain(*s)) break;
            if ((++tick & 15) == 0) rows(*s);
        }
    } while (0);
    report(*s);
}

extern "C" void native_touch_probe(void) {
    unsigned stage = 0;
    if (!PE_parse_boot_argn("fuxi-touch", &stage, sizeof stage) || stage < 1 || native_touch_stage_req) return;
    if (stage > 4) stage = 4;
    native_touch_stage_req = stage;
    thread_t thread = nullptr;
    if (kernel_thread_start(touchThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else native_touch_error = -12;
}
