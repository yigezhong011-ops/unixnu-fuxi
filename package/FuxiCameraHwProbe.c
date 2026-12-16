/* SPDX-License-Identifier: MIT */
/* Bridges FuxiCameraProbe.cpp -> MIT fuxi_camera_init() (/dev/fuxi-camera).
 * Safe opt-in: fuxi_camera_init() itself reads boot-arg "fuxicamera" (default 0 = OFF).
 *   fuxicamera=1: read-only TLMM/GCC/CAMCC/cmd-db probe (no writes)
 *   fuxicamera=2: power-up + bit-bang I2C sensor ID probe + clean reverse power-down
 *   fuxicamera=7: /dev/fuxi-camera 3-slot RAW10 streaming + Group Hold + AF/OIS */
extern void fuxi_camera_init(void);

void fuxi_camera_hw_probe(void) {
    fuxi_camera_init();
}
