// fuxi 12-12 (own code: no upstream or OneiOS equivalent found): SpringBoard's fluid animations faster and at 120 Hz.
// Appended to NativeAdrenoMetalPlugin.mm by build-fuxi-gpu-addon.py, after DisplayLinks.inc; acts in SpringBoard only.
//
// Why: the user wants an app to open the moment its icon is tapped. mix1..mix8 measured the first frame 85 ms after the
// tap but the open animation settling only after ~1100 ms (an iPhone settles in ~500 ms). SpringBoard drives app open
// and close, the switcher and folders with SBFFluidBehaviorSettings (24A446: -response, -settlingDuration,
// -frameRateRange, -preferredFrameRateRange; SpringBoardFoundation) and SBFAnimationSettings (-duration). This scales
// the times by fuxi-fluid-pct (default 60 %, 100 keeps iOS's values) and asks 120 Hz for every such animation.
//
// Switch: fuxi-fluid-pct=N (30..100) in the boot arguments; fuxi-fluid-pct=100 turns the time scaling off.
// fuxi-fluid-rate=1 adds the 120 Hz frame-rate getters (off by default: they crashed SpringBoard in mix9fl).
#include <QuartzCore/QuartzCore.h>
#include <mach-o/dyld.h>
#include <objc/runtime.h>
#include <os/log.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>

namespace fuxi_fluid {
static double scale = 0.6;
static IMP origResponse, origSettling, origDuration;
static double response(id self, SEL sel) { return ((double (*)(id, SEL))origResponse)(self, sel) * scale; }
static double settling(id self, SEL sel) { return ((double (*)(id, SEL))origSettling)(self, sel) * scale; }
static double duration(id self, SEL sel) { return ((double (*)(id, SEL))origDuration)(self, sel) * scale; }
// QuartzCore is not linked into the plugin: build the struct by hand ({minimum, maximum, preferred}).
static CAFrameRateRange full(id, SEL) { CAFrameRateRange r = {80, 120, 120}; return r; }
static bool hooked;
static bool wantRate;   // fuxi-fluid-rate=1: also the 120 Hz frame-rate getters (crashed SpringBoard in mix9fl)

static void swap(Class c, const char *name, IMP mine, IMP *orig) {
    Method m = c ? class_getInstanceMethod(c, sel_registerName(name)) : nullptr;
    if (!m) return;
    IMP old = method_setImplementation(m, mine);
    if (orig) *orig = old;
}

static bool hook() {
    if (hooked) return true;
    Class fluid = objc_getClass("SBFFluidBehaviorSettings");
    Class anim = objc_getClass("SBFAnimationSettings");
    if (!fluid) return false;
    if (scale < 0.999) {
        swap(fluid, "response", (IMP)response, &origResponse);
        swap(fluid, "settlingDuration", (IMP)settling, &origSettling);
        swap(anim, "duration", (IMP)duration, &origDuration);
    }
    // mix9fl (12-12): with the three frame-rate getters replaced as well SpringBoard crashed twice at boot and launchd
    // rebooted userspace (black screen). Frame rates are left to iOS until each getter is tried on its own.
    if (wantRate) {
        swap(fluid, "frameRateRange", (IMP)full, nullptr);
        swap(fluid, "preferredFrameRateRange", (IMP)full, nullptr);
        swap(anim, "preferredFrameRateRange", (IMP)full, nullptr);
    }
    hooked = true;
    os_log(OS_LOG_DEFAULT, "fuxi fluid: SpringBoard animations at %d %% time, 120 Hz (hooked)", (int)(scale * 100));
    return true;
}
static void added(const struct mach_header *, intptr_t) { (void)hook(); }
}   // namespace fuxi_fluid

__attribute__((constructor)) static void fuxiFluidSpeed() {
    if (strcmp(getprogname(), "SpringBoard")) return;
    char args[1024] = {};
    size_t size = sizeof(args) - 1;
    if (!sysctlbyname("kern.bootargs", args, &size, nullptr, 0)) {
        const char *p = strstr(args, "fuxi-fluid-pct=");
        if (p) {
            int pct = atoi(p + 15);
            if (pct >= 30 && pct <= 100) fuxi_fluid::scale = pct / 100.0;
        }
    }
    fuxi_fluid::wantRate = strstr(args, "fuxi-fluid-rate=1") != nullptr;
    if (fuxi_fluid::hook()) return;
    _dyld_register_func_for_add_image(fuxi_fluid::added);
}
