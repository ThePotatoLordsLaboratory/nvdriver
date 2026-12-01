# PG500 telemetry

The PCIe 16 GB board (10de:1db4) starts at its firmware clocks and voltage. A zero HBM request restores the first verified baseline for this attachment. The boot-voltage graphics clock ceiling for an explicit clock request is 1,290 MHz. The board advertises a maximum graphics clock of 1,380 MHz.

## Power and temperature

The PG500 TGP policy uses logical channel 0. Its three unity-weight relations point to channels 3, 4 and 5, the three INA3221 lanes at 7-bit address 0x40. The other INA3221 at 0x41 is a distinct device on the same dedicated PMGR I²C pad. Its channels lie outside the TGP sum. Both monitor identities must match. Each TGP lane uses its own ROM resistance, 5 mΩ on the captured board.

The driver checks conversion readiness and enabled continuous shunt/bus conversions. Each register read saves and restores the pad controls. A failure message includes the port, address, register, I²C stage, error code and controller/override snapshot. Error codes 1 through 7 denote bus error, NACK, timeout, busy, identity mismatch, stale conversion and invalid measurement, respectively. Code 0 denotes an invalid port.

The per-GPU hwmon device exposes `power1_average` and `power1_cap` in microwatts. The cap is the rated board policy, 250 W on PG500. It does not measure instantaneous limiter operation. A failed or expired power sample yields `ENODATA` and an unsupported RM power-status query. The memory sensor is labeled `hbm`. Its ROM route is device 15, channel 28. Until a runtime temperature source is verified, `temp2_input` yields `ENODATA` and the RM memory thermal status is unsupported.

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
