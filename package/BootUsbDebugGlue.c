/* SPDX-License-Identifier: MIT
 * Xiaomi 13 (fuxi, SM8550) board glue for QcomXnuUsbDebug.
 */
#include <stdint.h>
#include <stddef.h>
#include "BootResetCore.h"

extern uintptr_t ml_io_map(uint64_t phys_addr, uint64_t size);

int qcom_reset_request(int mode);
int fuxi_audio_diag_run(unsigned int step);
unsigned int fuxi_audio_diag_resources(void);
unsigned int fuxi_modem_diag_resources(void);

int
qcom_reset_request(int mode)
{
    if (mode == 1) {
        /* fuxi 2026-12-08: ee must be 0 (qcom,ee = <0>), as BootReset.c open_maps sets it. It was left as stack
         * garbage: br_find then matched owner against it, and br_read8 added 0x8000 * ee to the observer channel,
         * past the one mapped 4 KiB page. Whenever the garbage was not 0 the reboot-reason cell was never written
         * (or the read faulted), and REBOOT-FASTBOOT came back as a plain reset into boot_b: the "USB automation
         * works only sometimes" failure. The SPMI write is also retried, as one dropped/denied transaction
         * (status bits 1..3) must not cost the host its fastboot. */
        struct br_arbiter a = {0};
        struct br_found f;
        a.ee = 0;
        a.core = (volatile uint32_t *)ml_io_map(0xc400000ULL, 0x3000ULL);
        a.cnfg = (volatile uint32_t *)ml_io_map(0xc42d000ULL, 0x4000ULL);
        if (a.core && a.cnfg && br_find(&a, &f) == 0 && f.owner == 0) {
            unsigned off = BR_OBS_APID_STRIDE * (unsigned)f.apid;
            uintptr_t obs_page = ml_io_map(0xc440000ULL + (off & ~4095u), 4096ULL);
            volatile uint32_t *chn = (volatile uint32_t *)ml_io_map(0xc500000ULL + BR_CHNL_APID_STRIDE * (unsigned)f.apid, 4096ULL);
            if (obs_page && chn) {
                uint8_t before = 0xff, after = 0xff;
                /* Both pointers already select this APID (EE 0), so the core's apid argument is 0. */
                for (int tries = 0; tries < 3; ++tries)
                    if (br_set_bootloader((volatile uint32_t *)(obs_page + (off & 4095u)), chn, &a, 0, &before, &after) == 0) break;
            }
        }
    }
    __asm__ volatile(
        "msr daifset, #15\n"
        "movz w0, #9\n"
        "movk w0, #0x8400, lsl #16\n"
        "mov x1, xzr\n"
        "mov x2, xzr\n"
        "mov x3, xzr\n"
        "dsb sy\n"
        "smc #0\n"
        ::: "x0", "x1", "x2", "x3", "x4", "x5", "x6", "x7",
            "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15",
            "x16", "x17", "memory");
    for (;;) {
        __asm__ volatile("wfe" ::: "memory");
    }
}

int fuxi_audio_diag_run(unsigned int step) { (void)step; return -1; }
unsigned int fuxi_audio_diag_resources(void) { return 0u; }
__attribute__((weak)) unsigned int fuxi_modem_diag_resources(void) { return 0u; }
