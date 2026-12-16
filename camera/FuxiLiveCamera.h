/* SPDX-License-Identifier: MIT */
/* Live /dev/fuxi-camera RAW10 consumer + fast 2x2 Bayer -> NV12 / NV12-10bit / BGRA demosaic
 * for FuxiIspCapture.m (iOS 27 ISP.mediacapture HAL).
 *
 * Gracefully returns 0 when /dev/fuxi-camera is absent (e.g. fuxicamera=0), letting Stage 1
 * synthetic fill run with zero errors. */
#ifndef FUXI_LIVE_CAMERA_H
#define FUXI_LIVE_CAMERA_H

#include <errno.h>
#include <fcntl.h>
#include <os/lock.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define FUXI_LIVE_DEV_PATH "/dev/fuxi-camera"
#define FUXI_LIVE_MAGIC "RWFRAME1"
#define FUXI_LIVE_CMD_SENSOR 3u
#define FUXI_LIVE_SENSOR_WIDE 1u
#define FUXI_LIVE_SENSOR_FRONT 2u
#define FUXI_LIVE_MODE_PHOTO 1u

struct fuxi_live_frame_hdr {
    char magic[8];
    uint32_t header_bytes;
    uint32_t width, height;
    uint32_t stride;
    uint32_t format;
    uint32_t bayer;
    uint32_t black;
    uint64_t sequence;
    uint64_t time;
    uint32_t exposure_lines;
    uint32_t line_ns;
    uint32_t gain;
    uint32_t gain_unity;
    uint32_t gain_max;
    uint32_t frame_lines;
    uint32_t frame_lines_min;
    uint32_t frame_lines_max;
    uint32_t margin;
    uint32_t sensor;
    uint32_t focus;
    uint32_t reserved[5];
};

struct fuxi_live_cmd {
    uint32_t command;
    uint32_t bytes;
    uint32_t a, b, c, d;
};

static os_unfair_lock gFuxiLiveLock = OS_UNFAIR_LOCK_INIT;
static int gFuxiLiveFd = -1;
static int gFuxiLiveUnavailable = 0;
static uint32_t gFuxiLiveActiveSensor = 0;
static uint8_t *gFuxiLiveBuf = NULL;
static size_t gFuxiLiveBufCap = 0;
static struct fuxi_live_frame_hdr gFuxiLiveHdr;
static int gFuxiLiveHasFrame = 0;

static inline uint8_t fuxi_live_clamp_u8(int v) {
    return v < 0 ? 0u : (v > 255 ? 255u : (uint8_t)v);
}

/* Read one 8-bit top-MSB pixel from a MIPI RAW10 packed row (4 pixels per 5 bytes: P0 P1 P2 P3 LSBs). */
static inline int fuxi_live_raw10_msb(const uint8_t *row, uint32_t x, int black8) {
    const uint32_t byteIdx = (x >> 2) * 5u + (x & 3u);
    int v = (int)row[byteIdx] - black8;
    return v > 0 ? v : 0;
}

/* Sample a 2x2 Bayer cell at even coordinates (sx, sy) -> (R, G, B) in [0..255].
 * bayer: 0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR. */
static inline void fuxi_live_bayer2x2_rgb(const uint8_t *raw, uint32_t stride,
                                          uint32_t sx, uint32_t sy, uint32_t bayer, int black8,
                                          int *r_out, int *g_out, int *b_out) {
    const uint8_t *r0 = raw + (size_t)sy * stride;
    const uint8_t *r1 = r0 + stride;
    const int p00 = fuxi_live_raw10_msb(r0, sx, black8);
    const int p01 = fuxi_live_raw10_msb(r0, sx + 1u, black8);
    const int p10 = fuxi_live_raw10_msb(r1, sx, black8);
    const int p11 = fuxi_live_raw10_msb(r1, sx + 1u, black8);
    int r, g, b;
    switch (bayer & 3u) {
        case 0u: r = p00; g = (p01 + p10) >> 1; b = p11; break; /* RGGB */
        case 1u: r = p01; g = (p00 + p11) >> 1; b = p10; break; /* GRBG */
        case 2u: r = p10; g = (p00 + p11) >> 1; b = p01; break; /* GBRG */
        default: r = p11; g = (p01 + p10) >> 1; b = p00; break; /* BGGR */
    }
    /* Mild 1.5x digital lift + simple gamma approximation so indoor RAW10 preview is visible. */
    r = (r * 3) >> 1;
    g = (g * 3) >> 1;
    b = (b * 3) >> 1;
    *r_out = r > 255 ? 255 : r;
    *g_out = g > 255 ? 255 : g;
    *b_out = b > 255 ? 255 : b;
}

/* Open /dev/fuxi-camera lazily, select sensor, and attempt a non-blocking read of the latest frame.
 * Returns 1 if a valid live frame is buffered, 0 if unavailable (caller should use Stage 1 fallback). */
static int fuxi_live_camera_acquire(int is_front) {
    os_unfair_lock_lock(&gFuxiLiveLock);
    if (gFuxiLiveUnavailable) {
        os_unfair_lock_unlock(&gFuxiLiveLock);
        return 0;
    }
    if (gFuxiLiveFd < 0) {
        gFuxiLiveFd = open(FUXI_LIVE_DEV_PATH, O_RDWR | O_NONBLOCK);
        if (gFuxiLiveFd < 0) {
            if (errno == ENOENT || errno == ENXIO || errno == EPERM || errno == EACCES) {
                gFuxiLiveUnavailable = 1;
            }
            os_unfair_lock_unlock(&gFuxiLiveLock);
            return 0;
        }
    }
    const uint32_t wantSensor = is_front ? FUXI_LIVE_SENSOR_FRONT : FUXI_LIVE_SENSOR_WIDE;
    if (gFuxiLiveActiveSensor != wantSensor) {
        struct fuxi_live_cmd cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.command = FUXI_LIVE_CMD_SENSOR;
        cmd.bytes = (uint32_t)sizeof(cmd);
        cmd.a = wantSensor;
        cmd.b = FUXI_LIVE_MODE_PHOTO;
        (void)write(gFuxiLiveFd, &cmd, sizeof(cmd));
        gFuxiLiveActiveSensor = wantSensor;
    }
    /* Allocate up to 24 MiB reusable frame buffer on first read (covers up to 12MP RAW10 + header). */
    const size_t wantCap = 24u * 1024u * 1024u;
    if (!gFuxiLiveBuf) {
        gFuxiLiveBuf = (uint8_t *)malloc(wantCap);
        if (gFuxiLiveBuf) gFuxiLiveBufCap = wantCap;
    }
    if (gFuxiLiveBuf && gFuxiLiveBufCap >= sizeof(struct fuxi_live_frame_hdr)) {
        ssize_t n = read(gFuxiLiveFd, gFuxiLiveBuf, gFuxiLiveBufCap);
        if (n >= (ssize_t)sizeof(struct fuxi_live_frame_hdr)) {
            struct fuxi_live_frame_hdr hdr;
            memcpy(&hdr, gFuxiLiveBuf, sizeof(hdr));
            if (memcmp(hdr.magic, FUXI_LIVE_MAGIC, 8) == 0 &&
                hdr.header_bytes >= sizeof(hdr) &&
                hdr.width >= 4u && hdr.height >= 4u &&
                hdr.stride >= (hdr.width * 5u) / 4u &&
                (size_t)n >= (size_t)hdr.header_bytes + (size_t)hdr.stride * (size_t)hdr.height) {
                gFuxiLiveHdr = hdr;
                gFuxiLiveHasFrame = 1;
            }
        }
    }
    const int ok = gFuxiLiveHasFrame;
    os_unfair_lock_unlock(&gFuxiLiveLock);
    return ok;
}

static int fuxi_live_camera_fill_nv12(uint8_t *y_plane, size_t y_stride,
                                      uint8_t *uv_plane, size_t uv_stride,
                                      uint32_t dst_w, uint32_t dst_h, int is_front) {
    if (!y_plane || !uv_plane || dst_w < 2u || dst_h < 2u) return 0;
    if (!fuxi_live_camera_acquire(is_front)) return 0;

    os_unfair_lock_lock(&gFuxiLiveLock);
    if (!gFuxiLiveHasFrame || !gFuxiLiveBuf) {
        os_unfair_lock_unlock(&gFuxiLiveLock);
        return 0;
    }
    const struct fuxi_live_frame_hdr hdr = gFuxiLiveHdr;
    const uint8_t *raw = gFuxiLiveBuf + hdr.header_bytes;
    const uint32_t src_w = hdr.width & ~1u;
    const uint32_t src_h = hdr.height & ~1u;
    const int black8 = (int)(hdr.black >> 2);

    for (uint32_t y = 0; y < dst_h; y += 2u) {
        const uint32_t sy = (uint32_t)(((uint64_t)y * (src_h >> 1)) / dst_h) << 1;
        uint8_t *yRow0 = y_plane + (size_t)y * y_stride;
        uint8_t *yRow1 = (y + 1u < dst_h) ? (y_plane + (size_t)(y + 1u) * y_stride) : yRow0;
        uint8_t *uvRow = uv_plane + (size_t)(y >> 1) * uv_stride;
        for (uint32_t x = 0; x < dst_w; x += 2u) {
            const uint32_t sx = (uint32_t)(((uint64_t)x * (src_w >> 1)) / dst_w) << 1;
            int r, g, b;
            fuxi_live_bayer2x2_rgb(raw, hdr.stride, sx, sy, hdr.bayer, black8, &r, &g, &b);
            const uint8_t Y = fuxi_live_clamp_u8(((77 * r + 150 * g + 29 * b) >> 8));
            const uint8_t Cb = fuxi_live_clamp_u8(((-43 * r - 85 * g + 128 * b) >> 8) + 128);
            const uint8_t Cr = fuxi_live_clamp_u8(((128 * r - 107 * g - 21 * b) >> 8) + 128);
            yRow0[x] = Y;
            if (x + 1u < dst_w) yRow0[x + 1u] = Y;
            yRow1[x] = Y;
            if (x + 1u < dst_w) yRow1[x + 1u] = Y;
            uvRow[x] = Cb;
            if (x + 1u < dst_w) uvRow[x + 1u] = Cr;
        }
    }
    os_unfair_lock_unlock(&gFuxiLiveLock);
    return 1;
}

static int fuxi_live_camera_fill_nv12_10bit(uint8_t *y_plane, size_t y_stride,
                                            uint8_t *uv_plane, size_t uv_stride,
                                            uint32_t dst_w, uint32_t dst_h, int is_front) {
    if (!y_plane || !uv_plane || dst_w < 2u || dst_h < 2u) return 0;
    if (!fuxi_live_camera_acquire(is_front)) return 0;

    os_unfair_lock_lock(&gFuxiLiveLock);
    if (!gFuxiLiveHasFrame || !gFuxiLiveBuf) {
        os_unfair_lock_unlock(&gFuxiLiveLock);
        return 0;
    }
    const struct fuxi_live_frame_hdr hdr = gFuxiLiveHdr;
    const uint8_t *raw = gFuxiLiveBuf + hdr.header_bytes;
    const uint32_t src_w = hdr.width & ~1u;
    const uint32_t src_h = hdr.height & ~1u;
    const int black8 = (int)(hdr.black >> 2);

    for (uint32_t y = 0; y < dst_h; y += 2u) {
        const uint32_t sy = (uint32_t)(((uint64_t)y * (src_h >> 1)) / dst_h) << 1;
        uint16_t *yRow0 = (uint16_t *)(y_plane + (size_t)y * y_stride);
        uint16_t *yRow1 = (y + 1u < dst_h) ? (uint16_t *)(y_plane + (size_t)(y + 1u) * y_stride) : yRow0;
        uint16_t *uvRow = (uint16_t *)(uv_plane + (size_t)(y >> 1) * uv_stride);
        for (uint32_t x = 0; x < dst_w; x += 2u) {
            const uint32_t sx = (uint32_t)(((uint64_t)x * (src_w >> 1)) / dst_w) << 1;
            int r, g, b;
            fuxi_live_bayer2x2_rgb(raw, hdr.stride, sx, sy, hdr.bayer, black8, &r, &g, &b);
            const uint16_t Y = (uint16_t)fuxi_live_clamp_u8(((77 * r + 150 * g + 29 * b) >> 8)) << 8;
            const uint16_t Cb = (uint16_t)fuxi_live_clamp_u8(((-43 * r - 85 * g + 128 * b) >> 8) + 128) << 8;
            const uint16_t Cr = (uint16_t)fuxi_live_clamp_u8(((128 * r - 107 * g - 21 * b) >> 8) + 128) << 8;
            yRow0[x] = Y;
            if (x + 1u < dst_w) yRow0[x + 1u] = Y;
            yRow1[x] = Y;
            if (x + 1u < dst_w) yRow1[x + 1u] = Y;
            uvRow[x] = Cb;
            if (x + 1u < dst_w) uvRow[x + 1u] = Cr;
        }
    }
    os_unfair_lock_unlock(&gFuxiLiveLock);
    return 1;
}

static int fuxi_live_camera_fill_bgra(uint8_t *base, size_t stride,
                                      uint32_t dst_w, uint32_t dst_h, int is_front) {
    if (!base || dst_w < 2u || dst_h < 2u) return 0;
    if (!fuxi_live_camera_acquire(is_front)) return 0;

    os_unfair_lock_lock(&gFuxiLiveLock);
    if (!gFuxiLiveHasFrame || !gFuxiLiveBuf) {
        os_unfair_lock_unlock(&gFuxiLiveLock);
        return 0;
    }
    const struct fuxi_live_frame_hdr hdr = gFuxiLiveHdr;
    const uint8_t *raw = gFuxiLiveBuf + hdr.header_bytes;
    const uint32_t src_w = hdr.width & ~1u;
    const uint32_t src_h = hdr.height & ~1u;
    const int black8 = (int)(hdr.black >> 2);

    for (uint32_t y = 0; y < dst_h; ++y) {
        const uint32_t sy = (uint32_t)(((uint64_t)y * (src_h >> 1)) / dst_h) << 1;
        uint32_t *row = (uint32_t *)(base + (size_t)y * stride);
        for (uint32_t x = 0; x < dst_w; ++x) {
            const uint32_t sx = (uint32_t)(((uint64_t)x * (src_w >> 1)) / dst_w) << 1;
            int r, g, b;
            fuxi_live_bayer2x2_rgb(raw, hdr.stride, sx, sy, hdr.bayer, black8, &r, &g, &b);
            row[x] = 0xFF000000u | ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
        }
    }
    os_unfair_lock_unlock(&gFuxiLiveLock);
    return 1;
}

static inline int fuxi_live_camera_is_active(void) {
    return gFuxiLiveHasFrame && !gFuxiLiveUnavailable;
}

#endif /* FUXI_LIVE_CAMERA_H */
