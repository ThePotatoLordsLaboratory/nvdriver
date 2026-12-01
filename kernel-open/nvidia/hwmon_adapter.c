// SPDX-License-Identifier: MIT
/*
 * Native Linux /sys/class/hwmon interface for nvidia_rs.ko.
 *
 * Exposes standard lm-sensors / btop / nvtop / Prometheus node_exporter channels:
 *   - temp1_input (millidegrees C), temp1_max (83000), temp1_crit (90000)
 *   - power1_average (microwatts), power1_cap (board policy, microwatts)
 *   - in0_input (millivolts)
 * plus live GPU clock & utilization sysfs attributes:
 *   - gpc_clock_mhz, mem_clock_mhz, gpu_util_pct, mem_util_pct
 */
#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/hwmon.h>
#include <linux/hwmon-sysfs.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/sysfs.h>
#include "hwmon_adapter.h"
#include "pci_adapter.h"
#include "clock_adapter.h"

#define NV_RS_HWMON_MAX_GPUS 32

static_assert(sizeof(struct nv_rs_ecc_sample) == 296);
static_assert(offsetof(struct nv_rs_ecc_sample, valid) == 292);

struct nv_rs_hwmon_slot {
    bool in_use;
    u32 gpu_id;
    struct pci_dev *pdev;
    struct device *hwmon_dev;
    bool pg500;
    struct nv_rs_pci *vid_pci;
    const void *vid_board;
    nv_rs_vid0_decode vid_decode;
    struct nv_rs_ecc_sample ecc;
    unsigned long ecc_stamp;
    atomic_t temp_mc;
    atomic_t power_mw;
    atomic_t cap_mw;
    atomic_t min_mw, max_mw, throttle_reason;
    u64 power_stamp;
    atomic_t volt_mv;
    atomic_t gpc_mhz;
    atomic_t mem_mhz;
    atomic_t gpu_util_pct;
    atomic_t mem_util_pct;
};

static DEFINE_MUTEX(nv_rs_hwmon_lock);
static struct nv_rs_hwmon_slot nv_rs_hwmon_slots[NV_RS_HWMON_MAX_GPUS];

static u32 nv_rs_hwmon_gpu_id(struct pci_dev *pdev)
{
    return (((u32)pci_domain_nr(pdev->bus) & 0xffffu) << 16) |
           ((u32)pdev->bus->number << 8) |
           (u32)PCI_SLOT(pdev->devfn);
}

static umode_t nv_rs_hwmon_is_visible(const void *drvdata,
                                      enum hwmon_sensor_types type,
                                      u32 attr,
                                      int channel)
{
    const struct nv_rs_hwmon_slot *slot = drvdata;
    if (channel == 1 && slot->pg500 && type == hwmon_temp &&
        (attr == hwmon_temp_input || attr == hwmon_temp_label))
        return 0444;
    if (channel != 0)
        return 0;
    switch (type) {
    case hwmon_temp:
        if (attr == hwmon_temp_input || attr == hwmon_temp_max || attr == hwmon_temp_crit)
            return 0444;
        return 0;
    case hwmon_power:
        if (slot->pg500 && (attr == hwmon_power_cap_min || attr == hwmon_power_cap_max))
            return 0444;
        if (attr == hwmon_power_average || attr == hwmon_power_cap)
            return 0444;
        return 0;
    case hwmon_in:
        if (attr == hwmon_in_input)
            return 0444;
        return 0;
    default:
        return 0;
    }
}

static bool power_current(const struct nv_rs_hwmon_slot *s)
{
    return s->power_stamp && nv_rs_clock_monotonic_ns() - s->power_stamp <= 3000000000ULL;
}

static int read_power(struct nv_rs_hwmon_slot *slot, u32 attr, long *val)
{
    int rc = 0;
    mutex_lock(&nv_rs_hwmon_lock);
    if (slot->pg500 && !power_current(slot)) {
        rc = -ENODATA;
    } else {
        switch (attr) {
        case hwmon_power_average: *val = atomic_read(&slot->power_mw); break;
        case hwmon_power_cap: *val = atomic_read(&slot->cap_mw); break;
        case hwmon_power_cap_min: *val = atomic_read(&slot->min_mw); break;
        case hwmon_power_cap_max: *val = atomic_read(&slot->max_mw); break;
        default: rc = -EOPNOTSUPP; break;
        }
        if (!rc) {
            *val *= 1000;
            if (!*val)
                rc = -ENODATA;
        }
    }
    mutex_unlock(&nv_rs_hwmon_lock);
    return rc;
}

static int nv_rs_hwmon_read(struct device *dev,
                            enum hwmon_sensor_types type,
                            u32 attr,
                            int channel,
                            long *val)
{
    struct nv_rs_hwmon_slot *slot = dev_get_drvdata(dev);
    if (slot && slot->pg500 && type == hwmon_temp && channel == 1 && attr == hwmon_temp_input)
        return -ENODATA;
    if (!slot || channel != 0)
        return -EINVAL;
    switch (type) {
    case hwmon_temp:
        if (attr == hwmon_temp_input) {
            *val = atomic_read(&slot->temp_mc);
            return 0;
        }
        if (attr == hwmon_temp_max) {
            *val = 83000;
            return 0;
        }
        if (attr == hwmon_temp_crit) {
            *val = 90000;
            return 0;
        }
        return -EOPNOTSUPP;
    case hwmon_power:
        return read_power(slot, attr, val);
    case hwmon_in:
        if (attr == hwmon_in_input) {
            if (slot->pg500) {
                u32 period, duty;
                *val = 0;
                mutex_lock(&nv_rs_hwmon_lock);
                if (slot->vid_decode &&
                    !nv_rs_pci_read32(slot->vid_pci, 0x20340, &period) &&
                    !nv_rs_pci_read32(slot->vid_pci, 0x20344, &duty))
                    *val = DIV_ROUND_CLOSEST(slot->vid_decode(slot->vid_board, period, duty), 1000u);
                mutex_unlock(&nv_rs_hwmon_lock);
                return *val ? 0 : -ENODATA;
            }
            *val = atomic_read(&slot->volt_mv);
            return 0;
        }
        return -EOPNOTSUPP;
    default:
        return -EOPNOTSUPP;
    }
}

static int nv_rs_hwmon_string(struct device *dev, enum hwmon_sensor_types type,
                              u32 attr, int channel, const char **str)
{
    if (type != hwmon_temp || channel != 1 || attr != hwmon_temp_label)
        return -EOPNOTSUPP;
    *str = "hbm";
    return 0;
}

static const struct hwmon_channel_info *nv_rs_hwmon_info[] = {
    HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT | HWMON_T_MAX | HWMON_T_CRIT, HWMON_T_INPUT | HWMON_T_LABEL),
    HWMON_CHANNEL_INFO(power, HWMON_P_AVERAGE | HWMON_P_CAP | HWMON_P_CAP_MIN | HWMON_P_CAP_MAX),
    HWMON_CHANNEL_INFO(in, HWMON_I_INPUT),
    NULL,
};

static const struct hwmon_ops nv_rs_hwmon_ops = {
    .is_visible = nv_rs_hwmon_is_visible,
    .read = nv_rs_hwmon_read,
    .read_string = nv_rs_hwmon_string,
};

static const struct hwmon_chip_info nv_rs_hwmon_chip_info = {
    .ops = &nv_rs_hwmon_ops,
    .info = nv_rs_hwmon_info,
};

static ssize_t gpc_clock_mhz_show(struct device *dev,
                                  struct device_attribute *attr,
                                  char *buf)
{
    struct nv_rs_hwmon_slot *slot = dev_get_drvdata(dev);
    (void)attr;
    return sysfs_emit(buf, "%d\n", atomic_read(&slot->gpc_mhz));
}
static DEVICE_ATTR_RO(gpc_clock_mhz);

static ssize_t power_throttle_reason_show(struct device *dev, struct device_attribute *attr,
                                          char *buf)
{
    struct nv_rs_hwmon_slot *slot = dev_get_drvdata(dev);
    u32 cap, reason;
    if (!nv_rs_hwmon_policy_get(slot->gpu_id, &cap, &reason))
        return -ENODATA;
    return sysfs_emit(buf, "%u\n", reason);
}
static DEVICE_ATTR_RO(power_throttle_reason);

static ssize_t mem_clock_mhz_show(struct device *dev,
                                  struct device_attribute *attr,
                                  char *buf)
{
    struct nv_rs_hwmon_slot *slot = dev_get_drvdata(dev);
    int mhz = atomic_read(&slot->mem_mhz);
    (void)attr;
    return mhz ? sysfs_emit(buf, "%d\n", mhz) : -ENODATA;
}
static DEVICE_ATTR_RO(mem_clock_mhz);

static ssize_t gpu_util_pct_show(struct device *dev,
                                 struct device_attribute *attr,
                                 char *buf)
{
    struct nv_rs_hwmon_slot *slot = dev_get_drvdata(dev);
    (void)attr;
    return sysfs_emit(buf, "%d\n", atomic_read(&slot->gpu_util_pct));
}
static DEVICE_ATTR_RO(gpu_util_pct);

static ssize_t mem_util_pct_show(struct device *dev,
                                 struct device_attribute *attr,
                                 char *buf)
{
    struct nv_rs_hwmon_slot *slot = dev_get_drvdata(dev);
    (void)attr;
    return sysfs_emit(buf, "%d\n", atomic_read(&slot->mem_util_pct));
}
static DEVICE_ATTR_RO(mem_util_pct);

static bool ecc_current(const struct nv_rs_hwmon_slot *slot)
{
    return slot->ecc.valid && time_before_eq(jiffies, slot->ecc_stamp + 3 * HZ);
}

static ssize_t ecc_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct nv_rs_hwmon_slot *slot = dev_get_drvdata(dev);
    u64 field[5];
    int index = to_sensor_dev_attr(attr)->index;
    ssize_t n = -ENODATA;

    mutex_lock(&nv_rs_hwmon_lock);
    if (slot->in_use && ecc_current(slot) &&
        nv_rs_ecc_sysfs_fields(&slot->ecc, index, field)) {
        if (index == 4)
            n = sysfs_emit(buf, "%llu %llu %#llx %llu %llu\n",
                           field[0], field[1], field[2], field[3], field[4]);
        else
            n = sysfs_emit(buf, "%llu\n", field[0]);
    }
    mutex_unlock(&nv_rs_hwmon_lock);
    return n;
}
static SENSOR_DEVICE_ATTR_RO(ecc_dram_corrected, ecc, 0);
static SENSOR_DEVICE_ATTR_RO(ecc_dram_uncorrected, ecc, 1);
static SENSOR_DEVICE_ATTR_RO(ecc_fault_latched, ecc, 2);
static SENSOR_DEVICE_ATTR_RO(ecc_quarantined, ecc, 3);
static SENSOR_DEVICE_ATTR_RO(ecc_last_fault, ecc, 4);

static struct attribute *nv_rs_hwmon_extra_attrs[] = {
    &dev_attr_gpc_clock_mhz.attr,
    &dev_attr_mem_clock_mhz.attr,
    &dev_attr_gpu_util_pct.attr,
    &dev_attr_mem_util_pct.attr,
    NULL,
};

static struct attribute *nv_rs_ecc_attrs[] = {
    &sensor_dev_attr_ecc_dram_corrected.dev_attr.attr,
    &sensor_dev_attr_ecc_dram_uncorrected.dev_attr.attr,
    &sensor_dev_attr_ecc_fault_latched.dev_attr.attr,
    &sensor_dev_attr_ecc_quarantined.dev_attr.attr,
    &sensor_dev_attr_ecc_last_fault.dev_attr.attr,

    NULL,
};
static struct attribute *pg500_attrs[] = { &dev_attr_power_throttle_reason.attr, NULL };
static const struct attribute_group pg500_group = { .attrs = pg500_attrs };
static const struct attribute_group nv_rs_clock_group = { .attrs = nv_rs_hwmon_extra_attrs };
static const struct attribute_group nv_rs_ecc_group = { .attrs = nv_rs_ecc_attrs };
static const struct attribute_group *pg500_groups[] = {
    &nv_rs_clock_group, &nv_rs_ecc_group, &pg500_group, NULL
};
static const struct attribute_group *nv_rs_gv100_groups[] = { &nv_rs_clock_group, &nv_rs_ecc_group, NULL };
static const struct attribute_group *nv_rs_hwmon_extra_groups[] = { &nv_rs_clock_group, NULL };

int nv_rs_hwmon_register(struct pci_dev *pdev)
{
    u32 gpu_id;
    int i;
    struct nv_rs_hwmon_slot *slot = NULL;
    struct device *hwmon;

    if (!pdev)
        return -EINVAL;
    gpu_id = nv_rs_hwmon_gpu_id(pdev);

    mutex_lock(&nv_rs_hwmon_lock);
    for (i = 0; i < NV_RS_HWMON_MAX_GPUS; i++) {
        if (!nv_rs_hwmon_slots[i].in_use) {
            slot = &nv_rs_hwmon_slots[i];
            break;
        }
    }
    if (!slot) {
        mutex_unlock(&nv_rs_hwmon_lock);
        return -ENOSPC;
    }

    slot->gpu_id = gpu_id;
    slot->pdev = pdev;
    slot->pg500 = pdev->device == 0x1db4;
    slot->ecc.valid = false;
    slot->vid_decode = NULL;
    slot->power_stamp = 0;
    atomic_set(&slot->temp_mc, 35000);
    atomic_set(&slot->power_mw, 0);
    atomic_set(&slot->cap_mw, pdev->device == 0x1db4 ? 0 : 300000);
    atomic_set(&slot->min_mw, 0);
    atomic_set(&slot->max_mw, 0);
    atomic_set(&slot->throttle_reason, 0);
    atomic_set(&slot->volt_mv, slot->pg500 ? 0 : 800);
    atomic_set(&slot->gpc_mhz, 555);
    atomic_set(&slot->mem_mhz, 0);
    atomic_set(&slot->gpu_util_pct, 0);
    atomic_set(&slot->mem_util_pct, 0);

    hwmon = hwmon_device_register_with_info(&pdev->dev, "nvdriver", slot,
                                            &nv_rs_hwmon_chip_info,
                                            (pdev->device & 0xff80) == 0x1d80 ?
                                                (slot->pg500 ? pg500_groups : nv_rs_gv100_groups) : nv_rs_hwmon_extra_groups);
    if (IS_ERR(hwmon)) {
        int err = PTR_ERR(hwmon);
        slot->pdev = NULL;
        slot->gpu_id = 0;
        mutex_unlock(&nv_rs_hwmon_lock);
        return err;
    }

    slot->hwmon_dev = hwmon;
    slot->in_use = true;
    mutex_unlock(&nv_rs_hwmon_lock);
    return 0;
}

void nv_rs_hwmon_unregister(struct pci_dev *pdev)
{
    int i;
    if (!pdev)
        return;

    mutex_lock(&nv_rs_hwmon_lock);
    for (i = 0; i < NV_RS_HWMON_MAX_GPUS; i++) {
        if (nv_rs_hwmon_slots[i].in_use && nv_rs_hwmon_slots[i].pdev == pdev) {
            struct device *hwmon = nv_rs_hwmon_slots[i].hwmon_dev;
            nv_rs_hwmon_slots[i].ecc.valid = false;
            nv_rs_hwmon_slots[i].vid_decode = NULL;
            nv_rs_hwmon_slots[i].power_stamp = 0;
            nv_rs_hwmon_slots[i].hwmon_dev = NULL;

            nv_rs_hwmon_slots[i].gpu_id = 0;
            mutex_unlock(&nv_rs_hwmon_lock);
            if (hwmon)
                hwmon_device_unregister(hwmon);
            mutex_lock(&nv_rs_hwmon_lock);
            nv_rs_hwmon_slots[i].pdev = NULL;
            nv_rs_hwmon_slots[i].in_use = false;
            mutex_unlock(&nv_rs_hwmon_lock);
            return;
        }
    }
    mutex_unlock(&nv_rs_hwmon_lock);
}

void nv_rs_hwmon_update(u32 gpu_id,
                        u32 temp_c,
                        u32 volt_uv,
                        u32 gpc_mhz,
                        u32 mem_mhz,
                        u32 gpu_util_pct,
                        u32 mem_util_pct)
{
    int i;
    mutex_lock(&nv_rs_hwmon_lock);
    for (i = 0; i < NV_RS_HWMON_MAX_GPUS; i++) {
        struct nv_rs_hwmon_slot *slot = &nv_rs_hwmon_slots[i];
        if (slot->in_use && slot->hwmon_dev && slot->gpu_id == gpu_id) {
            atomic_set(&slot->temp_mc, (int)(temp_c * 1000u));
            if (!slot->pg500)
                atomic_set(&slot->volt_mv, (int)(volt_uv / 1000u));
            atomic_set(&slot->gpc_mhz, (int)gpc_mhz);
            atomic_set(&slot->mem_mhz, (int)mem_mhz);
            atomic_set(&slot->gpu_util_pct, (int)gpu_util_pct);
            atomic_set(&slot->mem_util_pct, (int)mem_util_pct);
            break;
        }
    }
    mutex_unlock(&nv_rs_hwmon_lock);
}

static struct nv_rs_hwmon_slot *find_slot_locked(u32 id)
{
    int i;
    for (i = 0; i < NV_RS_HWMON_MAX_GPUS; i++) {
        struct nv_rs_hwmon_slot *s = &nv_rs_hwmon_slots[i];
        if (s->in_use && s->hwmon_dev && s->gpu_id == id)
            return s;
    }
    return NULL;
}

void nv_rs_hwmon_vid0(u32 id, struct nv_rs_pci *pci, const void *board, nv_rs_vid0_decode decode)
{
    struct nv_rs_hwmon_slot *slot;
    mutex_lock(&nv_rs_hwmon_lock);
    slot = find_slot_locked(id);
    if (slot && slot->pg500) {
        slot->vid_pci = pci;
        slot->vid_board = board;
        slot->vid_decode = decode;
    }
    mutex_unlock(&nv_rs_hwmon_lock);
}

void nv_rs_hwmon_power_update(u32 id, u32 power_mw, u32 cap_mw, u32 min_mw, u32 max_mw, u32 reason, u64 stamp)
{
    struct nv_rs_hwmon_slot *slot;
    mutex_lock(&nv_rs_hwmon_lock);
    slot = find_slot_locked(id);
    if (slot) {
        atomic_set(&slot->power_mw, power_mw <= INT_MAX ? power_mw : 0);
        if (slot->pg500) {
            atomic_set(&slot->cap_mw, cap_mw);
            atomic_set(&slot->min_mw, min_mw);
            atomic_set(&slot->max_mw, max_mw);
            atomic_set(&slot->throttle_reason, reason);
        }
        slot->power_stamp = stamp;
    }
    mutex_unlock(&nv_rs_hwmon_lock);
}

bool nv_rs_hwmon_policy_get(u32 id, u32 *cap, u32 *reason)
{
    struct nv_rs_hwmon_slot *s;
    bool valid;
    mutex_lock(&nv_rs_hwmon_lock);
    s = find_slot_locked(id);
    valid = s && s->pg500 && atomic_read(&s->cap_mw) &&
            power_current(s);
    if (valid) {
        *cap = atomic_read(&s->cap_mw);
        *reason = atomic_read(&s->throttle_reason);
    }
    mutex_unlock(&nv_rs_hwmon_lock);
    return valid;
}

void nv_rs_hwmon_ecc_update(u32 id, const struct nv_rs_ecc_sample *sample)
{
    struct nv_rs_hwmon_slot *s;
    mutex_lock(&nv_rs_hwmon_lock);
    s = find_slot_locked(id);
    if (s) {
        s->ecc = *sample;
        s->ecc_stamp = jiffies;
    }
    mutex_unlock(&nv_rs_hwmon_lock);
}

bool nv_rs_hwmon_ecc_get(u32 id, struct nv_rs_ecc_sample *out)
{
    struct nv_rs_hwmon_slot *s;
    bool valid;
    mutex_lock(&nv_rs_hwmon_lock);
    s = find_slot_locked(id);
    valid = s && ecc_current(s);
    if (valid)
        *out = s->ecc;
    mutex_unlock(&nv_rs_hwmon_lock);
    return valid;
}

u32 nv_rs_hwmon_power_get(u32 id)
{
    struct nv_rs_hwmon_slot *s;
    u32 mw = 0;
    mutex_lock(&nv_rs_hwmon_lock);
    s = find_slot_locked(id);
    if (s && power_current(s))
        mw = atomic_read(&s->power_mw);
    mutex_unlock(&nv_rs_hwmon_lock);
    return mw;
}

void nv_rs_ecc_fault(u32 id, const struct nv_rs_ecc_fault *f, u64 sec, u64 ded,
                     u32 mclk_khz, s32 temp_c)
{
    pr_err("nvidia_rs: GPU %08x FBPA=%u sub=%u status=%#x SEC=%llu DED=%llu mclk_khz=%u temp_c=%d\n",
           id, f->fbpa, f->sub, f->status, sec, ded, mclk_khz, temp_c);
}
