# PG500 telemetry

The PCIe 16 GB board (10de:1db4) starts at its firmware clocks and voltage. A zero HBM request restores the first verified baseline for this attachment. The boot-voltage graphics clock ceiling for an explicit clock request is 1,290 MHz. The board advertises a maximum graphics clock of 1,380 MHz.

## Power and temperature

The PG500 TGP policy uses logical channel 0. Its three unity-weight relations point to channels 3, 4 and 5, the three INA3221 lanes at 7-bit address 0x40. The other INA3221 at 0x41 is a distinct device on the same dedicated PMGR I²C pad. Its channels lie outside the TGP sum. Both monitor identities must match. Each TGP lane uses its own ROM resistance, 5 mΩ on the captured board.

### Power acquisition

On the measured PG500, the port 2 privilege mask reads `0xcf`. Its level-0 write enable (bit 4) is clear. The CPU pad helper checks this mask before touching the bus and checks the three output latches before START. Diagnostic error 8 means privilege locked. The runtime uses the signed PMU for the recognized PG500 sensor bus. It never writes a privilege mask.

The 580.178.04 RM register-read wrapper `_nv036748rm` calls `_nv013725rm`. The synchronous low-priority FBQ request uses unit 1, function 1, 32 request bytes and four scratch bytes. For a two-byte PG500 read, offsets 0x10, 0x12, 0x14 and 0x18 hold the shifted address, length, flags and register, respectively. The exact captured dedicated CCB entry is `e2 03 00 30`. The flags `0x2c2f` select port 2, one register byte and hardware timing selector 6. The signed PMU image programs `0x01e00046` for that selector and copies the received bytes in bus order to super-surface offset `0x1b8f0`. Offline analysis used the kernel object with SHA-256 `5269a23ffba19a17fe16f076463e7ad4151254659441d1711bee6c6221ff6f4b` and reproduced the repository firmware-pack digest.

Every poll invalidates the reply area before each RPC and requires synchronous success, a new reply, both device identities, enabled continuous conversion, conversion readiness and plausible readings on all three TGP lanes. One 250 ms budget covers the sample. A failed or more than three-second-old sample gives hwmon `ENODATA` and an unsupported RM power query. The diagnostic records init/poll, stage, address, register, unit, function, status and Falcon status. Falcon status 0xff denotes unavailable diagnostic status. A synchronous read creates no persistent PMGR or THERM policy object. The runtime invalidates the cached policy and measurement before detach.

### Supervisory limit

`v100_power_limit_mw=0` selects the ROM rated limit. An explicit value is clamped between ROM minimum and maximum. The runtime checks measured TGP and core temperature before permitting boost and on each periodic tick. At 95% of cap or 75 °C it steps GPC down by eight NDIV after one second of pressure. At the cap it steps down immediately. HBM returns to its attachment baseline while throttling. Recovery advances by four NDIV per five seconds of headroom at or below 88% of cap and 71 °C, starting at the baseline when necessary. Missing power, missing core temperature, a tick gap over three seconds, or a temperature of 80 °C requests baseline clocks and inhibits HBM raises. ECC inhibition also applies.

This is a host supervisory limit. Load transients between samples and power at baseline clocks can exceed it. No autonomous Falcon PWR_POLICY has been loaded. The supervisor leaves the rail alone. If an explicit voltage override was applied at startup, teardown checks restoration of the saved clock configuration before requesting the boot voltage.

| Interface | PG500 value |
| --- | --- |
| `power1_average` / RM `0x2080a613` channel 0 | Total board power, µW / mW |
| `power1_cap_min`, `power1_cap`, `power1_cap_max` | Minimum, active supervisory limit, maximum in µW |
| `power_throttle_reason` | 0 clear, 1 power, 2 thermal, 4 missing or unverifiable state |
| RM `0x2080a618` / `0x2080a61a` | Policy information including ROM rating / active limit in mW |
| RM `0x2080a080` / `0x2080a081` | Supported power and thermal reasons / current requested reason mask. The NVML client reads the latter at offset 0x4c. Sensor loss has no verified NVML reason and yields unsupported status. Historical-duration counters are unqualified. |

### HBM2 temperature

The ROM identifies sites 11–14 (type 0x70), combined device 15 (0x71) and channel 28. The original `0x2080853b` handler `_nv058639rm` calls `_nv059426rm`, which looks up the thermal channel group and dispatches its status method. The open nvgpu interface describes the site and combined objects, but it does not establish this firmware's complete group setup or a validated temperature sample. There is no verified passive GV100 BAR0 IEEE 1500 temperature read in this driver. The stock observation of 28 °C HBM at 30 °C core is a comparison point only. `temp2_input` stays unavailable, as does NVML memory temperature. HBM temperature cannot currently trigger protection on hardware. [OE4T thermal interface](https://github.com/OE4T/linux-nvgpu/blob/21d928824dc7ca3dc17603a53b11edc6641ace2d/drivers/gpu/nvgpu/common/pmu/therm/ucode_therm_inf.h)

### Isolated hardware acceptance

1. Record the module and firmware digests, confirm the PG500 board and start at zero voltage and clock requests. Capture stock idle and load power, temperatures and ECC for comparison.
2. At idle, record timestamped hwmon and NVML power in corresponding units for ten consecutive ticks. Both must be live, plausible and track one another. Check the 100/250/250 W limits and unavailable HBM temperature. On a mock or failed read, require unavailable power and baseline clocks. Preserve the first diagnostic and stop load qualification on a missing reading.
3. Under a bounded exact-output workload, compare the power trend to stock. With boot voltage, request GPC 172 and HBM 74. Lower the requested cap to 100000 mW and observe the active cap, measured clocks, HBM restoration and throttle reason as measured power crosses the working threshold. Record peaks and dwell times. Restore the rated cap and verify gradual recovery only after headroom returns. Confirm output and ECC throughout.
4. Return both clock requests to zero, close clients and unload. Verify baseline clocks, GR result `4752001a 00000000`, PMU detach and subsequent stock initialization. A missing result, sensor error or new ECC fault leaves the corresponding hardware check open.

## Volatile DRAM ECC

The GV100 runtime samples both subpartitions of all 16 FBPAs once per periodic tick. One read-only snapshot supplies RM and the following read-only driver attributes on the per-GPU hwmon device.

| Attribute | Value |
| --- | --- |
| `ecc_dram_corrected` | Total observed single-bit errors, including counts present at attach |
| `ecc_dram_uncorrected` | Total observed double-bit errors, including counts present at attach |
| `ecc_fault_latched` | 1 after the first observed count increment or fault status |
| `ecc_quarantined` | 1 after a double-bit error, overflow or unverifiable HBM restore |
| `ecc_last_fault` | Five fields in order: FBPA index, subpartition, raw hexadecimal status, corrected delta, uncorrected delta |

The attributes return `ENODATA` for incomplete or expired samples. The last-fault attribute also returns `ENODATA` before a fault. An unexplained decrease or overflow leaves totals unavailable for the attachment. The kernel log retains fault observations even when totals are unavailable.

A fault inhibits further HBM raises for the attachment. If this driver raised HBM, it immediately attempts to restore the saved coefficient and verifies lock and readback across all 16 FBPAs. Loss of ECC visibility while HBM is raised also triggers restoration and inhibits raises. A failed restore leaves the clock unknown. Quarantine denies new hardware channel allocations for this PCI attachment. Detection latency includes the polling interval and scheduling delay. Hardware interrupts, persistent ECC counts, page retirement and recovery of work already in flight are outside this interface.
