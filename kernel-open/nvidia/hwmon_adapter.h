/* SPDX-License-Identifier: MIT */
#ifndef NV_RS_HWMON_ADAPTER_H
#define NV_RS_HWMON_ADAPTER_H

#include <linux/types.h>

struct pci_dev;
struct nv_rs_pci;
typedef u32 (*nv_rs_vid0_decode)(const void *board, u32 period, u32 duty);
void nv_rs_hwmon_vid0(u32 id, struct nv_rs_pci *pci, const void *board, nv_rs_vid0_decode decode);

/* Layout shared with the Rust FBPA collector. */
struct nv_rs_ecc_fault {
    u32 fbpa, sub, status, sec_delta, ded_delta;
};
struct nv_rs_ecc_sample {
    u64 sec_total, ded_total;
    u32 lanes[32][2];
    struct nv_rs_ecc_fault last;
    bool valid, fault_latched, quarantined;
};
void nv_rs_ecc_fault(u32 id, const struct nv_rs_ecc_fault *f, u64 sec, u64 ded,
                     u32 mclk_khz, s32 temp_c);
bool nv_rs_ecc_sysfs_fields(const struct nv_rs_ecc_sample *s, u32 index, u64 out[5]);
void nv_rs_hwmon_ecc_update(u32 id, const struct nv_rs_ecc_sample *sample);
bool nv_rs_hwmon_ecc_get(u32 id, struct nv_rs_ecc_sample *sample);
void nv_rs_hwmon_power_update(u32 id, u32 power_mw, u32 cap_mw, u32 min_mw, u32 max_mw, u32 reason, u64 stamp);
bool nv_rs_hwmon_policy_get(u32 id, u32 *cap, u32 *reason);
u32 nv_rs_hwmon_power_get(u32 id);

/* Register/unregister a standard Linux /sys/class/hwmon sensor node per GPU. */
int nv_rs_hwmon_register(struct pci_dev *pdev);
void nv_rs_hwmon_unregister(struct pci_dev *pdev);

/* Called from Rust 1 Hz live telemetry tick to publish fresh readings to hwmon. */
void nv_rs_hwmon_update(u32 gpu_id,
                        u32 temp_c,
                        u32 volt_uv,
                        u32 gpc_mhz,
                        u32 mem_mhz,
                        u32 gpu_util_pct,
                        u32 mem_util_pct);

#endif
