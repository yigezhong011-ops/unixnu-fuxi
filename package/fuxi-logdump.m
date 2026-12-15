// SPDX-License-Identifier: MIT
// fuxi iOS 27 log dump (2026-12-05), after the iOS 17 port's package/fuxi-logdump.m (ljhhkx529/unixnu-fuxi 99f33e2).
//
// The unified log is not persisted on this port, so its history cannot be read; the live stream can (what `log stream` uses:
// LoggingSupport's os_activity_stream). This daemon follows it and keeps the messages of the processes behind Apple's online
// services (App Store, accounts, FairPlay, activation, push, attestation, weather, location, trust), and prints them:
//   - to stdout, which the launchd job hands to /dev/console: the serial capture carries them as "FXLOG" lines (rate limited,
//     the console is a slow line; errors and faults go first);
//   - to /private/var/db/fuxi-logdump.log (capped), for a later look.
// Optional: /private/var/ngpu/etc/logdump/processes.txt, one process name (or path part) per line, replaces the built-in list.
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <sys/stat.h>
#include <sys/sysctl.h>

// The public ActivityStreamAPI.h entry, with the extra word the iOS 17 port found after proc_id; which of the two layouts this
// system uses is decided per entry from where the image path pointer is (see imagePath).
typedef struct fx_stream_entry {
    uint32_t type;
    int32_t pid;
    uint64_t proc_id;
    uint64_t word16;
    uint64_t word24;
    uint64_t word32;
    uint64_t word40;
    uint64_t word48;
    uint64_t word56;
    uint8_t rest[];
} fx_stream_entry;
typedef bool (^fx_stream_block)(fx_stream_entry *entry, int error);

static const char *const kDefaultProcesses[] = {
    "wifid", "WiFiPolicy", "wifianalyticsd", "wifip2pd", "configd", "ipconfig", "Preferences", "symptomsd",
    "appstored", "AppStore", "storekitd", "itunesstored", "akd", "adid", "fairplayd", "fairplayd.H2", "fairplaydeviceidentityd", "MobileGestaltHelper", "mobilegestalt-helper", "mobileactivationd", "apsd",
    "identityservicesd", "accountsd", "appattestd", "devicecheckd", "DeviceCheck", "trustd", "weatherd", "Weather",
    "WeatherKit", "locationd", "nsurlsessiond", "CommCenter", "networkserviceproxy", "AuthKit", "AppleIDAuth",
    "gamed", "cloudd", "itunescloudd", "searchpartyd", "softwareupdated", "mobileassetd", "nehelper", "nesessionmanager",
    "dmd", "remotemanagementd", "Setup", "lockdownd", "absd", "keybagd", "securityd", "coreauthd",
    "abm-helper", "CommCenterRootHelper",
};

// fuxi baseband (Claude 2026-12-09): ABM and BBUpdater say why a boot failed only in %s messages, which logd shows as <private>
// unless the subsystem's logging preferences allow private data. The same three files and contents as UniXNU/QcomBaseband
// platform/coachz/patches/coachz-prelink-baseband.patch (coachz_baseband_prepare); written here only when the kernel runs with
// fuxi-modem=N (N != 0). They live on Data: logd applies them from the next boot on, and they hold device identifiers (local only).
static int basebandPrivateLogging(void)
{
    char args[1024] = {0};
    size_t size = sizeof args - 1;
    if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) return -1;
    const char *at = strstr(args, "fuxi-modem=");
    if (!at || at[11] == '0') return 0;
    static const char *const paths[] = {   // (12-10: + com.apple.telephony.bb.abm)
        "/private/var/preferences/Logging/Subsystems/com.apple.telephony.abm.plist",
        "/private/var/preferences/Logging/Subsystems/com.apple.telephony.bb.plist",
        "/private/var/preferences/Logging/Subsystems/com.apple.CommCenter.plist",
        "/private/var/preferences/Logging/Subsystems/com.apple.telephony.bb.abm.plist",
    };
    static const char body[] = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<plist version=\"1.0\"><dict><key>DEFAULT-OPTIONS</key><dict>"
        "<key>Enable-Private-Data</key><true/><key>Privacy-Enable-Level</key><string>Private</string>"
        /* 12-10: BootModule state lines ("Registering event handlers", "transport is ready", "boot state changing") never reached the
         * stream at the default level; turn the subsystems up to Debug (the stream already asks for INFO|DEBUG). */
        "<key>Level</key><dict><key>Enable</key><string>Debug</string><key>Persist</key><string>Debug</string></dict></dict></dict></plist>\n";
    mkdir("/private/var/preferences/Logging", 0755);
    mkdir("/private/var/preferences/Logging/Subsystems", 0755);
    int written = 0;
    for (unsigned i = 0; i < sizeof paths / sizeof paths[0]; ++i) {
        FILE *f = fopen(paths[i], "w");
        if (!f) continue;
        if (fwrite(body, 1, sizeof body - 1, f) == sizeof body - 1) ++written;
        fclose(f);
        chmod(paths[i], 0644);
    }
    return written;
}
// claude 12-10: ABM keeps its own logs under /private/var/wireless/Library/Logs (dumpState wrote abm.workspace there). BootModule's
// state lines never reached the unified-log stream, so list that tree and print the lines of its text files that speak of the boot
// path. Serial console only (local); with fuxi-modem=N only.
static void abmFileLogs(const char *when)
{
    char args[1024] = {0};
    size_t size = sizeof args - 1;
    if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) return;
    const char *at = strstr(args, "fuxi-modem=");
    if (!at || at[11] == '0') return;
    @autoreleasepool {
        NSString *root = @"/private/var/wireless/Library/Logs";
        NSFileManager *fm = [NSFileManager defaultManager];
        NSDirectoryEnumerator *e = [fm enumeratorAtPath:root];
        unsigned files = 0, printed = 0;
        NSString *rel;
        while ((rel = [e nextObject]) && files < 400) {
            NSString *path = [root stringByAppendingPathComponent:rel];
            NSDictionary *attr = [e fileAttributes];
            if (![attr[NSFileType] isEqual:NSFileTypeRegular]) continue;
            ++files;
            const unsigned long long bytes = [attr fileSize];
            printf("FXABM %s file %s %llu\n", when, rel.UTF8String, bytes);
            NSString *ext = rel.pathExtension.lowercaseString;
            if (bytes == 0 || bytes > (8u << 20) || !([ext isEqual:@"log"] || [ext isEqual:@"txt"] || [ext isEqual:@""])) continue;
            NSString *text = [NSString stringWithContentsOfFile:path encoding:NSUTF8StringEncoding error:NULL];
            if (!text) continue;
            for (NSString *line in [text componentsSeparatedByString:@"\n"]) {
                if (printed >= 400) break;
                const char *c = line.UTF8String;
                if (!c) continue;
                if (strstr(c, "oot") || strstr(c, "ransport") || strstr(c, "state") || strstr(c, "State") || strstr(c, "irmware") ||
                    strstr(c, "odem") || strstr(c, "PCI") || strstr(c, "fail") || strstr(c, "Fail")) {
                    printf("FXABM %s %.40s: %.300s\n", when, rel.lastPathComponent.UTF8String, c);
                    ++printed;
                }
            }
        }
        printf("FXABM %s done: %u files, %u lines\n", when, files, printed);
    }
}
static char gProcesses[64][48];
static unsigned gProcessCount;
static FILE *gFile;
static size_t gFileBytes;
static const size_t kFileCap = 4u << 20;

static void loadProcesses(void)
{
    FILE *f = fopen("/private/var/ngpu/etc/logdump/processes.txt", "r");
    char line[64];
    while (f && fgets(line, sizeof line, f) && gProcessCount < 64) {
        line[strcspn(line, "\r\n#")] = 0;
        if (line[0]) strlcpy(gProcesses[gProcessCount++], line, sizeof gProcesses[0]);
    }
    if (f) fclose(f);
    if (gProcessCount) return;
    for (unsigned i = 0; i < sizeof kDefaultProcesses / sizeof kDefaultProcesses[0] && i < 64; ++i)
        strlcpy(gProcesses[gProcessCount++], kDefaultProcesses[i], sizeof gProcesses[0]);
}

static bool plausible(uint64_t p)
{
    return p >= 0x100000000ULL && p < 0x1000000000ULL;   // strings need not be aligned (round 19 kept nothing)
}

// The image path: at word40 in the layout with the extra word, else at word32. A pointer counts when it is plausible and
// points at "/". *messageOffset gets where the log message starts.
static const char *imagePath(const fx_stream_entry *e, size_t *messageOffset)
{
    // fuxi round 22: the iOS 27 entry is packed on 4 bytes (round 21 raw dump): pointers at 20 and 28. The message is taken
    // to follow the path pointer by 24 bytes, as in the older layouts (path +24 = message).
    static const size_t at[] = {28, 20, 40, 32};
    for (unsigned k = 0; k < 4; ++k) {
        uint64_t p;
        memcpy(&p, (const uint8_t *)e + at[k], 8);
        if (plausible(p) && *(const char *)(uintptr_t)p == '/') {*messageOffset = at[k] + 24; return (const char *)(uintptr_t)p;}
    }
    return NULL;
}

static bool wanted(const char *path)
{
    const char *name = strrchr(path, '/');
    name = name ? name + 1 : path;
    for (unsigned i = 0; i < gProcessCount; ++i) {
        if (!strcmp(name, gProcesses[i])) return true;
        if (strchr(gProcesses[i], '/') && strstr(path, gProcesses[i])) return true;
    }
    return false;
}

static bool urgent(const char *text)
{
    static const char *const words[] = {"rror", "ail", "fault", "ault", "denied", "Denied", "nvalid", "nable to", "annot",
                                        "imeout", "imed out", "rejected", "not allowed", "unsupported", "nsupported", "-1",
                                        // 12-11: baseband bring-up lines, kept whatever the rate (cc3 lost them at CommCenter start)
                                        "Fuxi", "Faking", "Fake Boot", "boot state", "bootstage", "Listening for PCI", "boot.mod",
                                        // 12-15: IMS / VoLTE bring-up (Gemini 12:46 keyword groups), kept whatever the rate
                                        "VoLTE", "VoLte", "VoPS", "Ims Voice", "IMS Pref", "ImsFeature", "ims_feature", "IPTelephony",
                                        "3GFaceTime", "SipStack", "SipRegistration", "ImsPrefs", "BambiCall",
                                        // 12-15: second PDN state (Gemini 13:38)
                                        "fImsPdpState", "fImsPdnNumberOfTries", "setup config", "ipcInterfaceConfig", "XcapTimer", "XCAP Result",
                                        // 12-15: VoLteControl / entitlement chain (Gemini 14:51)
                                        "Entitlement", "pdp_ip1", "IPv6Service", "DadRequired", "RTADV", "IPv6 is a must", "LinkLocal", "link-local", "autoconf", "ActivateFailed", "entitlement", "VoLTE feature", "VoLTEFeature", "IMS voice support", "LTE limited service",
                                        "LTE emergency", "VoLteControl", "VoLTE Network support", "fNetworkSupport"};
    for (unsigned i = 0; i < sizeof words / sizeof words[0]; ++i) if (strstr(text, words[i])) return true;
    return false;
}

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + t.tv_nsec / 1e9;
}

int main(void)
{
    @autoreleasepool {
        // fuxi round 19: launchd did not start the job with StandardOutPath /dev/console (no AMFI exec line in round 18);
        // the console is opened here instead.
        const int console = open("/dev/console", O_WRONLY | O_NOCTTY);
        if (console >= 0) {dup2(console, 1); dup2(console, 2); if (console > 2) close(console);}
        setvbuf(stdout, NULL, _IOLBF, 0);
        loadProcesses();
        printf("FXLOG baseband private logging: %d files\n", basebandPrivateLogging());
        gFile = fopen("/private/var/db/fuxi-logdump.log", "w");
        void *ls = dlopen("/System/Library/PrivateFrameworks/LoggingSupport.framework/LoggingSupport", RTLD_NOW);
        void *(*forPid)(pid_t, uint32_t, fx_stream_block) = ls ? (void *(*)(pid_t, uint32_t, fx_stream_block))dlsym(ls, "os_activity_stream_for_pid") : NULL;
        void (*resume)(void *) = ls ? (void (*)(void *))dlsym(ls, "os_activity_stream_resume") : NULL;
        char *(*formatted)(void *) = ls ? (char *(*)(void *))dlsym(ls, "os_log_copy_formatted_message") : NULL;
        printf("FXLOG start: LoggingSupport %d stream %d resume %d format %d file %d processes %u\n", ls != NULL, forPid != NULL,
               resume != NULL, formatted != NULL, gFile != NULL, gProcessCount);
        {   // fuxi round 79: MobileGestalt identity + activation answers for Apple ID / FairPlay / system-app networking diagnosis
            void *mg = dlopen("/usr/lib/libMobileGestalt.dylib", RTLD_NOW);
            CFTypeRef (*copyAnswer)(CFStringRef) = mg ? (CFTypeRef (*)(CFStringRef))dlsym(mg, "MGCopyAnswer") : NULL;
            NSArray *keys = @[@"ProductType", @"HWModelStr", @"DeviceClass", @"UniqueChipID", @"DieId",
                              @"SerialNumber", @"MLBSerialNumber", @"UniqueDeviceID", @"ActivationState",
                              @"WifiAddress", @"RegionCode", @"ProductVersion", @"BuildVersion"];
            for (NSString *key in keys) {
                CFTypeRef v = copyAnswer ? copyAnswer((__bridge CFStringRef)key) : NULL;
                printf("FXLOG mg %s = %s\n", key.UTF8String, v ? [[(__bridge id)v description] UTF8String] : "(null)");
                if (v) CFRelease(v);
            }
        }
        {   // Claude 12-10 (baseband): which product / radio / vendor libTelephonyUtilDynamic derives from the MobileGestalt model.
            // Read-only. The same lines from libFuxiAppleID.dylib never reached the console (its os_log format strings are outside
            // the shared cache, so formatted() drops them); this daemon prints to stdout, which launchd hands to /dev/console.
            void *tu = dlopen("/usr/lib/libTelephonyUtilDynamic.dylib", RTLD_NOW);
            struct HwModel { uint32_t a, b, c; };
            struct HwModel (*getModel)(void) = tu ? (struct HwModel (*)(void))dlsym(tu, "TelephonyCapabilitiesGetHardwareModel") : NULL;
            int (*getProduct)(void) = tu ? (int (*)(void))dlsym(tu, "TelephonyRadiosGetProduct") : NULL;
            int (*getRadio)(void) = tu ? (int (*)(void))dlsym(tu, "TelephonyRadiosGetRadio") : NULL;
            int (*getVendor)(void) = tu ? (int (*)(void))dlsym(tu, "TelephonyRadiosGetVendor") : NULL;
            struct HwModel m = getModel ? getModel() : (struct HwModel){0xffffffffu, 0xffffffffu, 0xffffffffu};
            printf("FXLOG FuxiRadio model %u %u %u product %d radio %d vendor %d (lib %d fns %d%d%d%d)\n", m.a, m.b, m.c,
                   getProduct ? getProduct() : -1, getRadio ? getRadio() : -1, getVendor ? getVendor() : -1, tu != NULL,
                   getModel != NULL, getProduct != NULL, getRadio != NULL, getVendor != NULL);
            // 12-10 d4: product 0 on d3. GetHardwareModel returns a pointer to the parsed 12-byte model info; print its bytes, the
            // hardware config, and the MobileGestalt answers the HardwareModel block may branch on (virtual device / model string).
            if (getModel) {
                const uint8_t *info = (const uint8_t *)(uintptr_t)(((uint64_t)m.b << 32) | m.a);
                printf("FXLOG FuxiRadio info %p:", info);
                for (int i = 0; info && i < 12; ++i) printf(" %02x", info[i]);
                printf("\n");
            }
            int (*getConfig)(void) = tu ? (int (*)(void))dlsym(tu, "TelephonyRadiosGetHardwareConfig") : NULL;
            printf("FXLOG FuxiRadio config %d\n", getConfig ? getConfig() : -1);
            void *mg2 = dlopen("/usr/lib/libMobileGestalt.dylib", RTLD_NOW);
            CFTypeRef (*copyAnswer2)(CFStringRef) = mg2 ? (CFTypeRef (*)(CFStringRef))dlsym(mg2, "MGCopyAnswer") : NULL;
            for (NSString *key in @[@"IsVirtualDevice", @"IsSimulator", @"HWModelStr", @"HardwarePlatform", @"BoardId", @"ChipID",
                                    @"ProductType", @"DeviceClassNumber", @"HasBaseband", @"BasebandChipId", @"ReleaseType"]) {
                CFTypeRef v = copyAnswer2 ? copyAnswer2((__bridge CFStringRef)key) : NULL;
                printf("FXLOG FuxiRadio mg %s = %s\n", key.UTF8String, v ? [[(__bridge id)v description] UTF8String] : "(null)");
                if (v) CFRelease(v);
            }
            fflush(stdout);
        }
        // Claude 12-10 night: libFuxiAppleID's baseband Fake Boot runs inside CommCenter (fuxi-cc=1) and writes its result to
        // CommCenter's home; its os_log text never reaches this stream. Print the file at 30 s and 90 s, then remove it.
        for (int round = 0; round < 2; ++round) {
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (round ? 90 : 30) * NSEC_PER_SEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
                const char *path = "/private/var/tmp/fuxi-fakeboot.txt";
                FILE *f = fopen(path, "r");
                char line[256];
                int n = 0;
                while (f && fgets(line, sizeof line, f)) { printf("FXLOG %s", line); ++n; }
                if (f) fclose(f);
                printf("FXLOG FuxiFakeBoot file: %d lines at %d s\n", n, round ? 90 : 30);
                fflush(stdout);
                if (round) unlink(path);
            });
        }
        if (!forPid || !resume || !formatted) {sleep(3600); return 1;}
        static double windowStart;
        static unsigned windowLines, dropped, layoutA, layoutB, seen, kept;
        const double started = now();
        // 0x100 | 0x20: process info and log messages (the iOS 17 port's flags)
        void *stream = forPid(-1, 0x100 | 0x20, ^bool(fx_stream_entry *entry, int error) {
            if (error || !entry) return true;
            static unsigned raw;
            if (raw < 3) {   // calibration: the first events raw, whatever their type
                ++raw;
                const uint64_t *w = (const uint64_t *)(const void *)entry;
                printf("FXLOG raw type %#x pid %d w", entry->type, entry->pid);
                for (unsigned k = 1; k < 16; ++k) printf(" %llx", (unsigned long long)w[k]);
                printf("\n");
            }
            if (entry->type != 0x400 && entry->type != 0x480) return true;
            size_t offset = 0;
            const char *path = imagePath(entry, &offset);
            if (!path) return true;
            ++seen;
            if (seen <= 15) printf("FXLOG path @%zu %.80s\n", offset - 24, path);
            if (!wanted(path)) return true;
            if (offset == 52) ++layoutA; else ++layoutB;
            char *text = formatted((uint8_t *)entry + offset);
            if (!text) return true;
            ++kept;
            const char *name = strrchr(path, '/');
            name = name ? name + 1 : path;
            const double at = now() - started;
            if (gFile && gFileBytes < kFileCap) {
                const int n = fprintf(gFile, "%9.3f %s[%d] %.600s\n", at, name, entry->pid, text);
                if (n > 0) gFileBytes += (size_t)n;
                fflush(gFile);
            }
            // console: 25 lines a second; past that only error-like lines, 40 a second at most
            const double t = now();
            if (t - windowStart >= 1.0) {
                if (dropped) printf("FXLOG %9.3f (%u lines not on the console; all in the file)\n", at, dropped);
                windowStart = t; windowLines = 0; dropped = 0;
            }
            const bool important = urgent(text);
            // round 79: prioritize FairPlay, Anisette, AuthKit, TLS/trust, activation, and system-app network errors
            const bool netfp = strstr(text, "FairPlay") || strstr(text, "fairplay") || strstr(text, "Anisette") || strstr(text, "anisette") ||
                               strstr(text, "ADI") || strstr(text, "adi") || strstr(text, "vmm") || strstr(text, "AES") ||
                               strstr(text, "AKAppleID") || strstr(text, "AuthKit") || strstr(text, "grandslam") || strstr(text, "gsa") ||
                               strstr(text, "nsurl") || strstr(text, "CFNetwork") || strstr(text, "nw_") || strstr(text, "NECP") ||
                               strstr(text, "necp") || strstr(text, "TLS") || strstr(text, "SSL") || strstr(text, "trust") ||
                               strstr(text, "keychain") || strstr(text, "Keychain") || strstr(text, "keybag") || strstr(text, "AKS") ||
                               strstr(text, "activation") || strstr(text, "Activation") || strstr(text, "xpc") || strstr(text, "mach") ||
                               strstr(text, "JSCodeExecution") || strstr(text, "PresenterError") || strstr(text, "LoginAndUpdateAccount") ||
                               strstr(text, "Absinthe") || strstr(text, "AppleAccount");
            // claude 12-10: xpc connection churn filled the console during CommCenter start (v19: 1595 lines/s dropped)
            const bool noise = strstr(text, "PERF: [") || strstr(text, "MediaSafetyNet") || strstr(text, "activating connection:") ||
                               strstr(text, "invalidated because the current process cancelled");
            // claude 12-10: any baseband-manager line about boot, modem or firmware goes first (the boot.mod path printed nothing in v19)
            const bool bbProc = !strcmp(name, "CommCenter") || !strcmp(name, "abm-helper") || !strcmp(name, "CommCenterRootHelper");
            const bool bbWord = bbProc && (strstr(text, "oot") || strstr(text, "odem") || strstr(text, "irmware") || strstr(text, "BBU") ||
                                           strstr(text, "ransport") || strstr(text, "aseband"));
            // claude 12-09: the baseband manager's boot path (BootModule boot_sync / handleTransportIsReady, bootstrap stages) first, so a
            // burst at CommCenter start no longer pushes those lines off the console.
            const bool bb = strstr(text, "Baseband state") || strstr(text, "Faking bootup") || strstr(text, "Fake Boot") ||
                            strstr(text, "Bootup request") || strstr(text, "BootModule") || strstr(text, "Bootstrap") ||
                            strstr(text, "start stage") || strstr(text, "assetSetId") || strstr(text, "MobileAsset PT") ||
                            strstr(text, "shouldBoot") || strstr(text, "ResetDetect") || strstr(text, "don't send") ||
                   /* 12-10: BootControllerLegacy::prepare prints the path it looked in */
                   strstr(text, "firmware in") || strstr(text, "FW base path") || strstr(text, "Booting modem") || strstr(text, "BBUpdater") ||
                   strstr(text, "Firmware Path") || strstr(text, "personalized");
            if (noise) {free(text); return true;}
            if (bb || bbWord || (netfp && windowLines < 35) || windowLines < 20 || (important && windowLines < 45)) {
                ++windowLines;
                printf("FXLOG %9.3f %s[%d] %.600s\n", at, name, entry->pid, text);
            } else ++dropped;
            free(text);
            return true;
        });
        printf("FXLOG stream %s\n", stream ? "open" : "failed");
        if (!stream) {sleep(3600); return 1;}
        resume(stream);
        sleep(40); abmFileLogs("t40");   // claude 12-10
        sleep(60); abmFileLogs("t100");
        for (;;) {
            sleep(60);
            printf("FXLOG status: seen %u kept %u layout %u/%u file %zu bytes\n", seen, kept, layoutA, layoutB, gFileBytes);
        }
    }
}
