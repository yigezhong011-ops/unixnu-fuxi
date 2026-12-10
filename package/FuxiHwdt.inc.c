// Ported verbatim from unixnu-ci f63b990 .github/fuxi/FuxiHwdt.inc.c (iOS 17), default-on change marked below.
// fuxi hardware watchdog (2026-11-16): a kernel-level hard hang (GPU freeze, USB gone, interrupts stuck) must still end in
// fastboot. fuxi-hwdt=<seconds> (5..32) first sets the PMIC SDAM reboot reason to "bootloader" (BootResetCore.h), then arms the
// Gunyah hypervisor watchdog with bark = bite = <seconds>; a hard timer_call ISR pings it every second so heavy thread load
// during boot can never starve the feeder into a false bite. fuxi-hwdt-test=<seconds> stops re-arming after that long, to prove
// the bite path. Without fuxi-hwdt nothing is touched.
// The APSS WDT registers at 0x17c10000 belong to Gunyah: the first EL1 write gave a synchronous external abort (run 43778207871,
// far = map + 8). The hypervisor's own watchdog service is used instead, as the Linux gunyah_wdt driver (v8, 2025-11) does it:
// SMCCC fast calls, SMC32, owner vendor hyp: CONTROL 0x86000005 (arg 3 enable, 2 disable), STATUS 0x86000006, PING 0x86000007,
// SET_TIME 0x86000008 (bark ms, bite ms), max 32 s; a0 = 0 ok, -1 not supported.
// Included at the end of BootWatchdogPolicy.c; fuxi_hwdt_start() runs once (from Ios17LegacyDisplayProbe or sheng_boot_watchdog_policy).
#include <kern/thread.h>
#include <kern/clock.h>
#include <kern/timer_call.h>
#include <kern/thread_call.h>
#include <kern/debug.h>
#include <machine/machine_routines.h>
#include "BootResetCore.h"
// The exported machine_routines.h this file is built against has no ml_io_map (run 43774594661: implicit declaration).
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
enum {FuxiGhControl = 0x86000005, FuxiGhStatus = 0x86000006, FuxiGhPing = 0x86000007, FuxiGhSetTime = 0x86000008,
      FuxiGhEnable = 3, FuxiGhDisable = 2};
static unsigned fuxi_hwdt_test;
static unsigned fuxi_hwdt_ticks;
static timer_call_data_t fuxi_hwdt_timer;
volatile uint32_t fuxi_hwdt_state[4];   // [0] stage/error, [1] pings, [2] SDAM before, [3] SDAM after
static unsigned fuxi_hwdt_bark;
// claude 12-02: fuxi-hwdt-boot=<s> - stop pinging if the launchd policy hook has not run <s> s after arming (soft boot hang).
static unsigned fuxi_hwdt_boot;
static volatile int fuxi_hwdt_launchd;
extern int armcpu_spi_attach(uint32_t, _Bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
// Bark (claude + Gemini 11-27): XNU prints only the panic title here, so print the state first.
extern volatile uint32_t armcpu_core_timer[8] __attribute__((weak_import));
extern volatile uint32_t armcpu_core_sgi[8] __attribute__((weak_import));
extern int cpu_number(void) __attribute__((weak_import));
extern int proc_selfpid(void);
extern void proc_selfname(char *, int);
static void fuxi_hwdt_bark_irq(void *arg) {
  (void)arg;
  uint64_t mpidr = 0;
  __asm__ volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
  int cpu = (&cpu_number) ? cpu_number() : (int)((mpidr >> 8) & 0xffu);
  char pname[24] = {};
  proc_selfname(pname, sizeof(pname));
  int pid = proc_selfpid();
  uint64_t last_pc = 0;   // boot_progress_last_pc does not exist in this kernel (CI 45951203109 link error)
  printf("\n!!! FUXI HWDT BARK cpu=%d mpidr=%#llx pid=%d(%s) pings=%u bp_pc=%#llx !!!\n",
         cpu, (unsigned long long)mpidr, pid, pname, (unsigned)fuxi_hwdt_state[1], (unsigned long long)last_pc);
  if (&armcpu_core_timer && &armcpu_core_sgi) {
    printf("  timers: %u %u %u %u %u %u %u %u | sgi: %u %u %u %u %u %u %u %u\n",
           (unsigned)armcpu_core_timer[0], (unsigned)armcpu_core_timer[1],
           (unsigned)armcpu_core_timer[2], (unsigned)armcpu_core_timer[3],
           (unsigned)armcpu_core_timer[4], (unsigned)armcpu_core_timer[5],
           (unsigned)armcpu_core_timer[6], (unsigned)armcpu_core_timer[7],
           (unsigned)armcpu_core_sgi[0], (unsigned)armcpu_core_sgi[1],
           (unsigned)armcpu_core_sgi[2], (unsigned)armcpu_core_sgi[3],
           (unsigned)armcpu_core_sgi[4], (unsigned)armcpu_core_sgi[5],
           (unsigned)armcpu_core_sgi[6], (unsigned)armcpu_core_sgi[7]);
  }
  // Walk up to 16 kernel stack frames from the bark ISR through the interrupted exception frame.
  uint64_t fp = (uint64_t)(uintptr_t)__builtin_frame_address(0);
  printf("  bt:");
  for (unsigned i = 0; i < 16 && fp >= 0xffff000000000000ull && !(fp & 15u); ++i) {
    const uint64_t *frame = (const uint64_t *)(uintptr_t)fp;
    uint64_t next = frame[0];
    uint64_t lr = frame[1];
    printf(" %#llx", (unsigned long long)lr);
    if (next <= fp || next - fp > 0x10000ull) break;
    fp = next;
  }
  printf("\n");
  panic("fuxi hwdt bark: cpu=%d pid=%d(%s) pings=%u bp_pc=%#llx",
        cpu, pid, pname, (unsigned)fuxi_hwdt_state[1], (unsigned long long)last_pc);
}

// One SMCCC 1.1 call (x4..x17 preserved by the callee). Returns a0 as a signed 32-bit result.
static int32_t fuxi_gh_call(uint32_t fn, uint64_t a1, uint64_t a2) {
  register uint64_t x0 __asm__("x0") = fn;
  register uint64_t x1 __asm__("x1") = a1;
  register uint64_t x2 __asm__("x2") = a2;
  register uint64_t x3 __asm__("x3") = 0;
  // Clobbers as upstream matejkoo217/UniXNU-fuxi package/BootReset.c smc2(): x4..x17 are not trusted across the call.
  __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : : "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                   "x12", "x13", "x14", "x15", "x16", "x17");
  return (int32_t)(uint32_t)x0;
}

// Claude+Gemini 11-28: timer_call runs in the hardware timer ISR, so heavy boot/scheduler load cannot starve pings into a
// false bite (qos1b, all3bb3 boot 1). Stops re-arming on panic_active()/debug_mode_active() or fuxi-hwdt-test so Gunyah bites.
// claude 12-02 night: fuxi-hwdt-stall=<s> - see the comment at the end of this file.
static unsigned fuxi_hwdt_stall;
static volatile uint32_t fuxi_hwdt_beat, fuxi_hwdt_beat_seen, fuxi_hwdt_beat_age;
static thread_call_t fuxi_hwdt_beat_call;
static void fuxi_hwdt_beat_fn(thread_call_param_t a0, thread_call_param_t a1) {
  (void)a0; (void)a1;
  fuxi_hwdt_beat = fuxi_hwdt_beat + 1;
  uint64_t d = 0;
  clock_interval_to_deadline(1000, 1000 * 1000, &d);
  (void)thread_call_enter_delayed(fuxi_hwdt_beat_call, d);
}
extern volatile int32_t native_adsp_stats[] __attribute__((weak_import));
static void fuxi_hwdt_stall_report(void) {
  uint32_t t[8] = {0}, g[8] = {0};
  if (&armcpu_core_timer && &armcpu_core_sgi)
    for (unsigned i = 0; i < 8; ++i) {t[i] = armcpu_core_timer[i]; g[i] = armcpu_core_sgi[i];}
  uint64_t lr[6] = {0};
  uint64_t fp = (uint64_t)(uintptr_t)__builtin_frame_address(0);
  for (unsigned i = 0; i < 6 && fp >= 0xffff000000000000ull && !(fp & 15u); ++i) {
    const uint64_t *frame = (const uint64_t *)(uintptr_t)fp;
    lr[i] = frame[1];
    if (frame[0] <= fp || frame[0] - fp > 0x10000ull) break;
    fp = frame[0];
  }
  char pname[24] = {};
  proc_selfname(pname, sizeof(pname));
  int cpu = (&cpu_number) ? cpu_number() : -1;
  int adsp_st = 0, adsp_irq = 0, adsp_rsc = 0;
  if (&native_adsp_stats) {adsp_st = native_adsp_stats[0]; adsp_irq = native_adsp_stats[2]; adsp_rsc = native_adsp_stats[15];}
  // claude 12-08: no printf here: a stalled CPU may hold the console lock and leave this ISR spinning; the panic title carries it all.
  panic("fuxi stall %us beat %u cpu%d %s adsp st %d irq %d rsc %#x t %u %u %u %u %u %u %u %u sgi %u %u %u %u %u %u %u %u lr %llx %llx %llx %llx %llx %llx",
        fuxi_hwdt_stall, (unsigned)fuxi_hwdt_beat, cpu, pname, adsp_st, adsp_irq, adsp_rsc, t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7],
        g[0], g[1], g[2], g[3], g[4], g[5], g[6], g[7], (unsigned long long)lr[0], (unsigned long long)lr[1],
        (unsigned long long)lr[2], (unsigned long long)lr[3], (unsigned long long)lr[4], (unsigned long long)lr[5]);
}
extern boolean_t debug_mode_active(void) __attribute__((weak_import));
static void fuxi_hwdt_tick(timer_call_param_t p0, timer_call_param_t p1) {
  (void)p0; (void)p1;
  if (fuxi_hwdt_test && fuxi_hwdt_ticks >= fuxi_hwdt_test) {
    fuxi_hwdt_state[0] = 0x7e57;
    return;
  }
  if (fuxi_hwdt_boot && !fuxi_hwdt_launchd && fuxi_hwdt_ticks >= fuxi_hwdt_boot) {
    fuxi_hwdt_state[0] = 0xb007;   // boot deadline passed before launchd: let Gunyah bite -> fastboot
    return;
  }
  if (fuxi_hwdt_stall && fuxi_hwdt_beat_call && !panic_active()) {
    if (fuxi_hwdt_beat != fuxi_hwdt_beat_seen) {fuxi_hwdt_beat_seen = fuxi_hwdt_beat; fuxi_hwdt_beat_age = 0;}
    else if (++fuxi_hwdt_beat_age == fuxi_hwdt_stall) {fuxi_hwdt_state[0] = 0x57a1; fuxi_hwdt_stall_report();}
  }
  if (panic_active() || (&debug_mode_active && debug_mode_active())) {
    fuxi_hwdt_state[0] = 0xdead;   // stop pinging: Gunyah bites after fuxi-hwdt seconds -> fastboot
    return;
  }
  (void)fuxi_gh_call(FuxiGhPing, 0, 0);
  fuxi_hwdt_ticks++;
  fuxi_hwdt_state[1] = fuxi_hwdt_state[1] + 1;
  uint64_t deadline = 0;
  clock_interval_to_deadline(1000, 1000 * 1000, &deadline);
  (void)timer_call_enter(&fuxi_hwdt_timer, deadline, TIMER_CALL_SYS_CRITICAL);
}

static void fuxi_hwdt_start(void) {
  static int started;
  unsigned secs = 0;
  if (started) return;
  started = 1;
  /* fuxi iOS 27 (Claude 2026-12-08): on by default at 20 s, because the command line has no room left (990 of 994 bytes)
   * and two stage 8 boots hung at ~52 s with nothing to bring the phone back. fuxi-hwdt=0 turns it off. */
  if (!PE_parse_boot_argn("fuxi-hwdt", &secs, sizeof(secs))) secs = 20;
  if (secs < 5) return;
  if (secs > 32) secs = 32;   // Gunyah reserves values above 0x8000 ms
  (void)PE_parse_boot_argn("fuxi-hwdt-test", &fuxi_hwdt_test, sizeof(fuxi_hwdt_test));
  // ios27 12-08: fuxi-auto-fb=<s> (HidInputProbe reboots to fastboot from a kernel thread) also gets an ISR backstop here: the
  // t=55 s hang stalls every thread, so 15 s after that deadline the timer ISR stops pinging and Gunyah bites into fastboot.
  if (!fuxi_hwdt_test) {
    unsigned auto_fb = 0;
    if (PE_parse_boot_argn("fuxi-auto-fb", &auto_fb, sizeof(auto_fb)) && auto_fb >= 30) fuxi_hwdt_test = auto_fb + 15;
  }
  if (!PE_parse_boot_argn("fuxi-hwdt-bark", &fuxi_hwdt_bark, sizeof(fuxi_hwdt_bark))) fuxi_hwdt_bark = 1;
  // claude 12-10: default 90 s now that the hwdt starts in bsd_init (fuxi_panic_fb_install): a panic or hang before launchd
  // (sheng_boot_watchdog_policy sets fuxi_hwdt_launchd) stops the pings, so Gunyah bites into fastboot. fuxi-hwdt-boot=0 = off.
  if (!PE_parse_boot_argn("fuxi-hwdt-boot", &fuxi_hwdt_boot, sizeof(fuxi_hwdt_boot))) fuxi_hwdt_boot = 90;
  // ios27 12-08: on by default (15 s, bark 1): the t=55 s hang keeps CPU0's timer ISR feeding Gunyah while every thread stalls,
  // so only the stall watch can panic and let Gunyah bite into fastboot. fuxi-hwdt-stall=0 / fuxi-hwdt-bark=0 turn them off.
  if (!PE_parse_boot_argn("fuxi-hwdt-stall", &fuxi_hwdt_stall, sizeof(fuxi_hwdt_stall))) fuxi_hwdt_stall = 15;
  if (fuxi_hwdt_stall && fuxi_hwdt_stall < 5) fuxi_hwdt_stall = 5;
  if (fuxi_hwdt_stall) {
    fuxi_hwdt_beat_call = thread_call_allocate(fuxi_hwdt_beat_fn, NULL);   // KPI; default group = HIGH
    if (fuxi_hwdt_beat_call) fuxi_hwdt_beat_fn(NULL, NULL);
    printf("fuxi hwdt: stall watch %u s (call %p)\n", fuxi_hwdt_stall, (void *)fuxi_hwdt_beat_call);
  }
  if (fuxi_hwdt_boot && fuxi_hwdt_boot < 60) fuxi_hwdt_boot = 60;
  int32_t st = fuxi_gh_call(FuxiGhStatus, 0, 0);
  if (st != 0) {
    fuxi_hwdt_state[0] = 0xe0;
    printf("fuxi hwdt: Gunyah watchdog status %d, not armed\n", st);
    return;
  }
  struct br_arbiter a;
  struct br_found f;
  bzero(&a, sizeof(a));
  bzero(&f, sizeof(f));
  a.core = (volatile uint32_t *)ml_io_map(0xc400000, 0x3000);
  a.cnfg = (volatile uint32_t *)ml_io_map(0xc42d000, 0x4000);
  if (!a.core || !a.cnfg || br_find(&a, &f) || f.owner != 0) {
    fuxi_hwdt_state[0] = 0xe1;
    printf("fuxi hwdt: SDAM not reachable, watchdog not armed\n");
    return;
  }
  unsigned off = BR_OBS_APID_STRIDE * (unsigned)f.apid;
  vm_offset_t obs_page = ml_io_map(0xc440000 + (off & ~4095u), 4096);
  volatile uint32_t *chn = (volatile uint32_t *)ml_io_map(0xc500000 + BR_CHNL_APID_STRIDE * (unsigned)f.apid, 4096);
  if (!obs_page || !chn) {fuxi_hwdt_state[0] = 0xe2; return;}
  uint8_t before = 0xff, after = 0xff;
  // Both pointers already select this APID (EE 0), so the APID argument is 0, as qcom_reset_request does it.
  int rc = br_set_bootloader((volatile uint32_t *)(obs_page + (off & 4095u)), chn, &a, 0, &before, &after);
  fuxi_hwdt_state[2] = before; fuxi_hwdt_state[3] = after;
  printf("fuxi hwdt: SDAM reboot reason %02x -> %02x rc %d\n", before, after, rc);
  if (rc) {fuxi_hwdt_state[0] = 0xe3; return;}
  const uint64_t ms = (uint64_t)secs * 1000;
  int32_t r1 = fuxi_gh_call(FuxiGhControl, FuxiGhDisable, 0);
  uint64_t bark_ms = ms;
  int bark_rc = -100;
  if (fuxi_hwdt_bark == 1 && secs >= 10 && armcpu_spi_attach) {
    bark_rc = armcpu_spi_attach(32, 0, fuxi_hwdt_bark_irq, NULL, NULL, NULL);
    if (bark_rc == 0) bark_ms = ms - 5000;
  }
  printf("fuxi hwdt: bark %llu ms bite %llu ms (attach rc %d)\n", (unsigned long long)bark_ms, (unsigned long long)ms, bark_rc);
  int32_t r2 = fuxi_gh_call(FuxiGhSetTime, bark_ms, ms);
  if (r2 != 0) {
    fuxi_hwdt_state[0] = 0xe4;
    printf("fuxi hwdt: SET_TIME %d (disable %d), not armed\n", r2, r1);
    return;
  }
  timer_call_setup(&fuxi_hwdt_timer, fuxi_hwdt_tick, NULL);
  int32_t r3 = fuxi_gh_call(FuxiGhControl, FuxiGhEnable, 0);
  (void)fuxi_gh_call(FuxiGhPing, 0, 0);
  fuxi_hwdt_ticks = 0;
  fuxi_hwdt_state[0] = r3 == 0 ? 1 : 0xe6;
  if (r3 == 0) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(1000, 1000 * 1000, &deadline);
    (void)timer_call_enter(&fuxi_hwdt_timer, deadline, TIMER_CALL_SYS_CRITICAL);
  }
  printf("fuxi hwdt: Gunyah watchdog %s (enable %d, timer_call), bite after %u s without pings (test %u, boot deadline %u)\n",
         r3 == 0 ? "armed" : "NOT armed", r3, secs, fuxi_hwdt_test, fuxi_hwdt_boot);
}
// claude 11-28: called from Ios17LegacyDisplayProbe.cpp before the modem probe (fuxi-hwdt-early.py); fuxi_hwdt_start is once-only.
void fuxi_hwdt_start_early(void);
void fuxi_hwdt_start_early(void) { fuxi_hwdt_start(); }
// claude 12-02 night: fuxi-hwdt-stall=<s> (5..; absent = off). A HIGH thread_call bumps fuxi_hwdt_beat every second; when the
// timer ISR sees no beat for <s> s (threads stalled while CPU0's interrupts still run: the bb117 boot hang), it prints and panics
// once with the ArmCpu per-CPU timer/SGI counters and its stack in the panic title; panic_active() then lets Gunyah bite.

// claude 12-10: panic -> fastboot. fuxi-panic-fb=<s> (default 10, 5..32; 0 = off). A panic before fuxi_hwdt_start (the Apple ID
// session's t1: "offline scratch Data mount failed", kern_exec.c load_init_program, just before sheng_boot_watchdog_policy) spun
// forever: debug=0x14e sets panicDebugging, so XNU never reaches PEHaltRestart, and PE_halt_restart is NULL on fuxi anyway.
// fuxi_panic_fb_install() (from native_legacy_display_probe in bsd_init, and again from sheng_boot_watchdog_policy) maps the SPMI
// pages now, so the panic path allocates nothing, and chains PE_arm_debug_panic_hook (writable on DEVELOPMENT kernels), which
// PE_panic_hook calls at the start of every panic. The hook writes the SDAM reboot reason "bootloader" (BootResetCore.h, as the
// hwdt does) and sets the Gunyah watchdog to bite in <s> s with no pings, so the panic text still reaches the serial log before
// the reset; if Gunyah refuses, it waits 3 s and resets through PSCI SYSTEM_RESET (qcom_reset_request(0), BootUsbDebugGlue.c).
// fuxi-panic-test=1 panics at the start of sheng_boot_watchdog_policy, before the hwdt arms, to prove the path.
volatile int32_t fuxi_panic_fb_state[4];   // [0] 1 armed+SDAM, 2 armed no SDAM, -1 off; [1] fired; [2] Gunyah rc; [3] SDAM rc
#if DEVELOPMENT || DEBUG
extern void delay(int usec);
extern int qcom_reset_request(int mode);
extern void (*PE_arm_debug_panic_hook)(const char *str);   // pexpert.h, DEVELOPMENT || DEBUG
static void (*fuxi_panic_prev_hook)(const char *);
static unsigned fuxi_panic_fb_secs;
static volatile int fuxi_panic_fb_fired;
static struct br_arbiter fuxi_panic_arb;
static volatile uint32_t *fuxi_panic_obs, *fuxi_panic_chn;
static void fuxi_panic_fb_hook(const char *str) {
  if (!__atomic_exchange_n(&fuxi_panic_fb_fired, 1, __ATOMIC_ACQ_REL)) {
    // claude 12-10 v2: arm Gunyah first, so a stall in the SPMI write below still ends in a bite.
    const uint64_t ms = (uint64_t)fuxi_panic_fb_secs * 1000;
    int32_t r = fuxi_gh_call(FuxiGhSetTime, ms, ms);   // bark = bite: no bark interrupt inside the panic
    if (!r) r = fuxi_gh_call(FuxiGhControl, FuxiGhEnable, 0);
    if (!r) (void)fuxi_gh_call(FuxiGhPing, 0, 0);
    fuxi_panic_fb_state[1] = 1; fuxi_panic_fb_state[2] = r;
    int sdam = -1;
    if (fuxi_panic_obs && fuxi_panic_chn) {
      uint8_t before = 0xff, after = 0xff;
      for (int tries = 0; tries < 3 && sdam; ++tries)
        sdam = br_set_bootloader(fuxi_panic_obs, fuxi_panic_chn, &fuxi_panic_arb, 0, &before, &after);
    }
    fuxi_panic_fb_state[3] = sdam;
    if (r) {
      delay(3000000);
      (void)qcom_reset_request(0);
    }
  }
  if (fuxi_panic_prev_hook) fuxi_panic_prev_hook(str);
}
#endif
void fuxi_panic_fb_install(void);
void fuxi_panic_fb_install(void) {
  static int done;
  if (done) return;
  done = 1;
  // claude 12-10 v2: v21 test (fuxi-panic-test=1) stopped before the hook could arm Gunyah; only the 60 s auto-fb brought the
  // phone back. fuxi_hwdt_start_early had no caller on iOS 27, so the hwdt armed only in sheng_boot_watchdog_policy, after the
  // scratch-mount panic site. Start it here (bsd_init): its boot deadline (fuxi-hwdt-boot, default 90 s) and the auto-fb + 15 s
  // backstop stop the pings whatever the panic path does.
  fuxi_hwdt_start();
#if DEVELOPMENT || DEBUG
  unsigned secs = 10;
  (void)PE_parse_boot_argn("fuxi-panic-fb", &secs, sizeof(secs));
  if (!secs) { fuxi_panic_fb_state[0] = -1; printf("fuxi panic-fb: off\n"); return; }
  if (secs < 5) secs = 5;
  if (secs > 32) secs = 32;
  fuxi_panic_fb_secs = secs;
  bzero(&fuxi_panic_arb, sizeof(fuxi_panic_arb));
  fuxi_panic_arb.core = (volatile uint32_t *)ml_io_map(0xc400000, 0x3000);
  fuxi_panic_arb.cnfg = (volatile uint32_t *)ml_io_map(0xc42d000, 0x4000);
  struct br_found f;
  bzero(&f, sizeof(f));
  if (fuxi_panic_arb.core && fuxi_panic_arb.cnfg && !br_find(&fuxi_panic_arb, &f) && f.owner == 0) {
    unsigned off = BR_OBS_APID_STRIDE * (unsigned)f.apid;
    vm_offset_t obs_page = ml_io_map(0xc440000 + (off & ~4095u), 4096);
    volatile uint32_t *chn = (volatile uint32_t *)ml_io_map(0xc500000 + BR_CHNL_APID_STRIDE * (unsigned)f.apid, 4096);
    if (obs_page && chn) {
      fuxi_panic_obs = (volatile uint32_t *)(obs_page + (off & 4095u));
      fuxi_panic_chn = chn;
    }
  }
  fuxi_panic_prev_hook = PE_arm_debug_panic_hook;
  PE_arm_debug_panic_hook = fuxi_panic_fb_hook;
  fuxi_panic_fb_state[0] = fuxi_panic_obs ? 1 : 2;
  printf("fuxi panic-fb: armed, bite %u s after a panic, SDAM %s\n", secs, fuxi_panic_obs ? "mapped" : "NOT mapped");
#else
  fuxi_panic_fb_state[0] = -2;
#endif
}
// claude 12-10 v2: nothing set fuxi_hwdt_launchd on iOS 27, so the boot deadline would also bite a healthy boot; the launchd
// policy hook marks it (after the fuxi-panic-test site).
void fuxi_hwdt_mark_launchd(void);
void fuxi_hwdt_mark_launchd(void) { fuxi_hwdt_launchd = 1; }
