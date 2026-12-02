# PG500 telemetry

The PCIe 16 GB board (10de:1db4) starts at its firmware clocks and voltage. A zero HBM request restores the first verified baseline for this attachment. The boot-voltage graphics clock ceiling for an explicit clock request is 1,290 MHz. The board advertises a maximum graphics clock of 1,380 MHz.

## Milestone 4 voltage and clocks

The PG500 driver reads VID0 period at BAR0 `0x20340` and duty at `0x20344` for each `hwmon/in0_input` read. The validated ROM supplies the transfer `nominal_uV = base_uV + duty × scale_uV / period`. On the measured board the base is 300,000 µV, scale is 1,000,000 µV and settle time is 128 µs. The attribute rounds to the nearest mV. A missing board profile, failed bus read, busy or reserved bits, zero period, duty above period or voltage outside ROM limits returns `ENODATA`. This reports the programmed nominal rail voltage.

| Stock 580.173.02 observation | Duty / period | Nominal µV | Expected hwmon mV |
| --- | --- | ---: | ---: |
| Idle, 135 MHz | 64 / 160 | 700,000 | 700 |
| Firmware boot, 555 MHz | 67 / 160 | 718,750 | 719 |
| Application clock, 1,245 MHz | 68 / 160 | 725,000 | 725 |
| Sustained GEMM, 1,365–1,372 MHz | 76 / 160 | 775,000 | 775 |
| Peak boost, 1,380 MHz | 77 / 160 | 781,250 | 781 |

Both `v100_p0_gpc_ndiv` and `v100_p0_volt_uv` can be supplied at module load or changed under `/sys/module/nvidia_rs/parameters/`. Each PG500 attachment saves its valid pre-change PWM. Zero voltage leaves VOLT unloaded on a fresh attachment. A nonzero request must fall between that attachment's boot voltage and the lesser of 825,000 µV and the ROM maximum. An out-of-range request inhibits high clocks on that card. A request equal to the boot voltage is a probe: the driver loads VOLT and reads it back, and sends no SET. A request above boot raises the rail whatever the clock request is, including a clock request of zero. Reading the global parameter echoes the request. Read hwmon and the clocks to see what the board applied.

GPC through NDIV 172 (1,290 MHz) uses the boot rail. For 173–183 the driver requires at least 775,000 µV requested and measured. NDIV 184 requires at least 781,250 µV requested and measured. A request for a lower clock takes precedence over a high voltage setting. The PG500 fabric targets are the integer parts of `GPC_NDIV × ceiling / 184`, with XBAR 175 (1,312.5 MHz), SYS 171 (1,282.5 MHz) and NVD 165 (1,237.5 MHz), and never less than the divider that domain had before the attachment's first clock change. Without that floor a GPC request of 74 asked XBAR, NVD and SYS for 70, 66 and 68. Both P0 LDIV registers use `0x87100202`.

The rail and the clocks never change in the same pass. A raise is served only with all four request dividers at or below 172. The pass that raises the rail leaves the clock ceiling at 172. The ceiling opens after three further consecutive ticks on which the PWM period matches boot, the duty is within one count of the expected value and equal to the previous tick's, the PMU transport is ready, the power reading is live and the supervisor reports no reason. Any other tick restarts the count, and the first good tick after a break only records the duty to hold. The rail then stays raised at low clocks for as long as the voltage request is unchanged. It returns to boot when the request changes or becomes zero, when the rail is inhibited, or when the supervisor reports pressure or a lost sensor, in each case after the low clocks are verified.

With low clocks verified, the driver uploads the device group, the rail group twice and the policy group, issues VOLT LOAD, compares the rail GET reply with the boot PWM, and reads the rail status back. Each SET (unit `0x0e`, function 2) moves at most 25,000 µV, and its target and the duty before it are logged before the request is sent.

The device group carries the attachment's boot voltage as its minimum and the lesser of 825,000 µV and the ROM maximum as its maximum (718,750 and 825,000 µV on the measured board). The ROM range of 300,000 to 1,300,000 µV is no longer sent. A boot voltage outside the ROM range or above 825,000 µV uploads nothing. The rail entry puts the LOGIC domain at `+0x3d`, the boot device index 0 at `+0x11`, and `0xff` at `+0x10`, `+0x12` and `+0x13`.

Rail status is function 0 with class `0x12` at `+0x10` and command 1 at `+0x11`, 20 request bytes and 96 scratch bytes. The host writes a 16-byte group header with object mask 1 at super-surface offset `0x1e6da0`, fills the 96-byte entry at `0x1e6db0` with `0xa5`, sends the request and reads the entry back. A reply has type 2 at `+0`, the same current voltage at `+0x0c` and `+0x10`, zero at `+0x30`, `+0x34` and `+0x3c`, and the rail ceiling at `+0x20`. The driver sends a SET only after a reply whose current voltage is within one PWM count of boot and whose ceiling is at least 825,000 µV and at least the request. It repeats the read-back before each raise. A missing reply or a low ceiling inhibits the rail for the attachment, and from then on not even a restore sends a SET. The status line in the kernel log gives the request status, whether the entry parsed, the current voltage and the ceiling. After at least 2,000 µs it reads back the period and duty, checks the expected count within one tick, and checks the realized step size. A failed ramp inhibits high clocks for the attachment and attempts bounded rollback from the observed PWM. An unsuccessful restore stays pending. To lower voltage after a boost, the driver first verifies all four clock request latches and their lock bits, along with either the two P0 LDIV values or the restored attachment values. It then requests the saved boot voltage in bounded steps and checks the saved duty within one count.

### VOLT lifetime and detach evidence

In the 580.178.04 RM object identified below, `_nv017934rm` dispatches the firmware-facing board-object serializer. The layout differs from the host object views. In the matching PMU image the rail constructor copies wire offset `0x11` to the boot-device selector used by LOAD. The PG500 group contains PWM device zero. The signed firmware function-3 handler at decoded code-file offset `0x242f5` runs three initialization helpers and sets the loaded flag. Its 16-byte request has no load/disable argument.

The following were read from the same decoded PMU code and are stated as file offsets. Function 0 takes the class from request `+0x10` and the command from `+0x11` (`0x244e4`), and `0x177f9` picks the handler from a three-row table: class `0x12` has SET and GET_STATUS, `0x13` has SET only, `0x14` has both. The rail ceiling at object `+0x3c` has one writer, `0x2497e` in the per-rail dynamic update. The rail SET handler `0x25df7` runs that update with the evaluate argument zero, and only when the group already held objects before the SET (`0x25e43`). LOAD does not run it. With all five limit indices `0xff` the update stores `0xffffffff` and calls nothing else. A second SET with the same header passes the group check at `0x17bd2`, and the object constructor reuses the existing object (`0x17c85`). The single-rail policy replaces a target above the ceiling with the ceiling (`0x255fe`..`0x25612`), so a ceiling of zero turned the first PG500 request of 743,750 µV into zero. The device then rounds and clamps to its own minimum and maximum (`0x228ce`..`0x228e6`) before the PWM is written. With the ROM minimum that clamp gave 300,000 µV and the card browned out. With the boot voltage as the minimum the same request leaves the PWM at boot. The rail constructor reads the domain byte at `+0x3d` (`0x25d43`) and nothing at `+0x3c`. Of the four index bytes it copies from `+0x10`..`+0x13`, the one from `+0x11` is the device LOAD looks up. The one from `+0x10` indexes a group outside VOLT at `0x2294`, in a rail method (`0x25967`) that the load, GET, status and SET paths do not reach, so `0xff` there states that no such object exists. No reader was found for the other two between `0x22000` and `0x26200`. Rail GET_STATUS is `0x24e8c` (header 16, entry 96, offset `0x1e6da0`), and `0x24a9a`..`0x24af6` fills the entry. The generic handler requires scratch of at least the header and at least one entry (`0x179cc`), reads the object mask at header `+8`, and writes each entry at offset + 16 + index × 96. None of this has run on hardware yet with the changes described here. In the RM teardown path `_nv016598rm` and `_nv060701rm` release host group state. The management detach in `_nv052000rm` quiesces the PMU. Firmware pack SHA-256 is `681b0cee99790916693178bafef281d648113f6f653abb5a50ac9e43f803aecc`, decoded PMU code SHA-256 is `6c58617a8a38cd431f60aed52317f95950d07fdbe52e919314731ecae6921950`.

Returning to boot voltage keeps the loaded groups for the attachment. Teardown verifies the final PWM, sends management unit `0x0f`, function 1 on the high-priority queue and waits for the event if requested. Kernel logs include group errors, LOAD/GET/SET statuses, boot and requested µV, raw before/after duty, the clock acknowledgement before a rail change, and the detach result. `0xffffffff` in a VOLT operation status field denotes an operation that was skipped. Successful detach after a voltage load requires the reset and fallback flags both clear. The following hardware acceptance remains open for Milestone 4.

## Power and temperature

The PG500 TGP policy uses logical channel 0. Its three unity-weight relations point to channels 3, 4 and 5, the three INA3221 lanes at 7-bit address 0x40. The other INA3221 at 0x41 is a distinct device on the same dedicated PMGR I²C pad. Its channels lie outside the TGP sum. Both monitor identities must match. Each TGP lane uses its own ROM resistance, 5 mΩ on the captured board.

### Power acquisition

On the measured PG500, the port 2 privilege mask reads `0xcf`. Its level-0 write enable (bit 4) is clear. The CPU pad helper checks this mask before touching the bus and checks the three output latches before START. Diagnostic error 8 means privilege locked. The runtime uses the signed PMU for the recognized PG500 sensor bus. It never writes a privilege mask.

The 580.178.04 RM register-read wrapper `_nv036748rm` calls `_nv013725rm`. The synchronous low-priority FBQ request uses unit 1, function 1, 32 request bytes and four scratch bytes. For a two-byte PG500 read, offsets 0x10, 0x12, 0x14 and 0x18 hold the shifted address, length, flags and register, respectively. The exact captured dedicated CCB entry is `e2 03 00 30`. The flags `0x2c2f` select port 2, one register byte and hardware timing selector 6. The signed PMU image programs `0x01e00046` for that selector and copies the received bytes in bus order to super-surface offset `0x1b8f0`. Offline analysis used the kernel object with SHA-256 `5269a23ffba19a17fe16f076463e7ad4151254659441d1711bee6c6221ff6f4b` and reproduced the repository firmware-pack digest.

Every poll invalidates the reply area before each RPC and requires synchronous success, a new reply, both device identities, enabled continuous conversion, conversion readiness and plausible readings on all three TGP lanes. One 250 ms budget covers the sample. A failed or more than three-second-old sample gives hwmon `ENODATA` and an unsupported RM power query. The diagnostic records init/poll, stage, address, register, unit, function, status and Falcon status. Falcon status 0xff denotes unavailable diagnostic status. A synchronous read creates no persistent PMGR or THERM policy object. The runtime invalidates the cached policy and measurement before detach.

### Supervisory limit

`v100_power_limit_mw=0` selects the ROM rated limit. An explicit value is clamped between ROM minimum and maximum. The runtime checks measured TGP and core temperature before permitting boost and on each periodic tick. At 95% of cap or 75 °C it steps GPC down by eight NDIV after one second of pressure. At the cap it steps down immediately. Recovery advances by four NDIV per five seconds of headroom at or below 88% of cap and 71 °C, starting at the baseline when necessary. Missing core temperature, a tick gap over three seconds, or a temperature of 80 °C requests baseline clocks and inhibits HBM raises. ECC inhibition also applies.

One missed power sample does not drop the clocks. The supervisor keeps the last good reading for 2.5 s and judges that tick on it. Such a bridged tick can lower the ceiling. It never raises the ceiling, never follows a raised clock request, never clears a reason and never permits a rail raise. Power missing for longer than 2.5 s is a lost sensor and requests baseline clocks.

Any change of the reason to power is a trip and starts a hold. The reason stays at power and the rail stays at boot until the hold has run out and the highest power seen during it was at most 70% of the cap. The hold is 30 s after the first trip and doubles with each further trip up to 900 s. A hold that runs out without that headroom starts another of the same length. Trips are forgotten after 120 s with a clear reason. Without the hold, a load with peaks between the two thresholds raised and lowered the rail about every 13 s, because the power measured at the lowered clocks says nothing about the power at the raised ones.

An explicit HBM request stays applied under a power reason. It returns to the attachment baseline under a thermal reason, a lost sensor or a pending restore.

This is a host supervisory limit. Load transients between samples and power at baseline clocks can exceed it. No autonomous Falcon PWR_POLICY has been loaded. The supervisor permits a voltage probe or raise only with a clear reason, healthy sensors and a power sample taken on that tick. When it reports a reason it reduces GPC to NDIV 172 or below, verifies the clock transition and then returns the rail to the saved boot duty. With a clear reason a raised rail stays up at low clocks.

| Interface | PG500 value |
| --- | --- |
| `power1_average` / RM `0x2080a613` channel 0 | Total board power, µW / mW |
| `power1_cap_min`, `power1_cap`, `power1_cap_max` | Minimum, active supervisory limit, maximum in µW |
| `power_throttle_reason` | 0 clear, 1 power (also for the whole hold after a power trip), 2 thermal, 4 missing or unverifiable state |
| RM `0x2080a618` / `0x2080a61a` | Policy information including ROM rating / active limit in mW |
| RM `0x2080a080` / `0x2080a081` | Supported power and thermal reasons / current requested reason mask. The NVML client reads the latter at offset 0x4c. Sensor loss has no verified NVML reason and yields unsupported status. Historical-duration counters are unqualified. |

### HBM2 temperature

The ROM identifies sites 11–14 (type 0x70), combined device 15 (0x71) and channel 28. The original `0x2080853b` handler `_nv058639rm` calls `_nv059426rm`, which looks up the thermal channel group and dispatches its status method. The open nvgpu interface describes the site and combined objects, but it does not establish this firmware's complete group setup or a validated temperature sample. There is no verified passive GV100 BAR0 IEEE 1500 temperature read in this driver. The stock observation of 28 °C HBM at 30 °C core is a comparison point only. `temp2_input` stays unavailable, as does NVML memory temperature. HBM temperature cannot currently trigger protection on hardware. [OE4T thermal interface](https://github.com/OE4T/linux-nvgpu/blob/21d928824dc7ca3dc17603a53b11edc6641ace2d/drivers/gpu/nvgpu/common/pmu/therm/ucode_therm_inf.h)

### Isolated hardware acceptance

1. Record the module and firmware digests, confirm the PG500 board and start at zero voltage and clock requests. Capture stock idle and load power, temperatures and ECC for comparison.
2. At idle, record timestamped hwmon and NVML power in corresponding units for ten consecutive ticks. Both must be live, plausible and track one another. Check the 100/250/250 W limits and unavailable HBM temperature. On a mock or failed read, require unavailable power and baseline clocks. Preserve the first diagnostic and stop load qualification on a missing reading.
3. Under a bounded exact-output workload, compare the power trend to stock. With boot voltage, request GPC 172 and HBM 74. Lower the requested cap to 100000 mW and observe the active cap, measured clocks, the unchanged HBM request and the throttle reason as measured power crosses the working threshold. Record peaks and dwell times. Restore the rated cap and verify gradual recovery only after headroom returns and the hold has run out. Confirm output and ECC throughout.
4. Return both clock requests to zero, close clients and unload. Verify baseline clocks, GR result `4752001a 00000000`, PMU detach and subsequent stock initialization. A missing result, sensor error or new ECC fault leaves the corresponding hardware check open.

### Milestone 4 isolated GPU0 warm-cycle checklist

1. Record source, module, firmware, kernel and board identities. Use only the isolated PG500 under test. Save timestamped serial logs from first open through unload. Establish the zero/zero/zero HBM/GPC/voltage baseline, including the four request registers, both LDIVs, VID0 pair, power, core temperature and ECC. On the characterized board expect period 160, duty 67 and 719 mV. Request GPC 184 with voltage zero, then with an out-of-range 910,000 µV request. Require GPC at or below 172 and the boot duty in both cases. Return requests to zero and verify the baseline detach.
2. Warm attach with defaults and GPC zero. First set voltage to the boot value read from hwmon (718,750 on the characterized board). Require the clock acknowledgement, LOAD and GET status zero, a status line with `valid=1`, `cur_uv` at boot and `voltMaxuV=0xffffffff`, no `VOLT SET issuing` line and an unchanged duty. Stop here if the ceiling reads anything below 825,000. Then set voltage to 725,000 with GPC still zero and require one SET, duty 68 and all four clocks unchanged. Return voltage to zero and require duty 67. Then set voltage to 775,000 while GPC is zero, wait for duty 76, and only then request GPC 183. Require at least three ticks between the last SET and the high-clock latch. Capture the clock acknowledgement, each `VOLT SET issuing` line with its completion line, and the measured PWM before the high-clock latch. Expect duty 76 and 775 mV at the sustained bin. Set GPC 172, confirm all four low-clock latches before the first downward SET, and confirm return to boot duty. Repeat with 781,250 µV and GPC 184. On this board the exact nominal upward duty sequence from 67 is 71, 75, 77. Expect GPC/XBAR/SYS/NVD NDIV 184/175/171/165 and both LDIVs `0x87100202`. Set GPC zero and check restoration of the original registers followed by the nominal downward sequence 73, 69, 67. Record any one-count deviations and apply the measured voltage threshold for each bin.
3. During a verified high-clock interval, run a time-bounded 8192³ FP16 GEMM with exact output verification. Sample clocks, hwmon voltage, hwmon/NVML power, core temperature, throttle reason and ECC with timestamps. At 100,000 mW require active power throttling, an unchanged HBM request, and low-clock verification before a downward SET. Return the cap to zero (rated 250 W) and verify the five-second recovery dwell and the hold before the rail is raised again. Require exact workload output and zero new ECC faults.
4. Complete at least three consecutive warm attach/scale/restore/detach cycles with VOLT loaded and no intervening reset. Include live requests, boot parameters `v100_p0_volt_uv=781250 v100_p0_gpc_ndiv=184`, and teardown with those high requests still active. Also exercise a live voltage request of zero while GPC still requests 184. For **each** detach require final period and boot duty, `rail_restored=1`, `unload_st=0 detached=1 reset=0 fallback=0`, PMU note `504d0072 00000003` and GR result `4752001a 00000000`. Retain the next first-open evidence for each warm attachment. Stop at the first timeout, missing acknowledgement, failed restore or fallback. Stock rebind and first-open verification follow successful clean teardown under the hardware procedure.

### One-hour load soak on the isolated GPU0, 2026-12-02

Source commit 2b3285a with boot parameters `v100_p0_volt_uv=781250 v100_p0_gpc_ndiv=184` and the rated 250 W limit. The load was a llama.cpp server built for sm_70 with a 27B GGUF model, all layers on the card, answering JSON-schema requests one at a time (about 2,200 prompt tokens and 350 answer tokens each). A monitor read the hwmon attributes every ten seconds and power and BAR0 once a second, and ended the run at the first DRAM error of either kind.

| | HBM 877.5 MHz (no HBM request) | HBM 999.0 MHz (NDIV 74) |
| --- | --- | --- |
| Window | 3,600 s, complete | Ended by the monitor at 504 s |
| Requests | 425, none failed | 62, none failed |
| DRAM ECC | 0 corrected, 0 uncorrected | 1 corrected at about 494 s: FBPA 6 subpartition 0, status 0x2, 47 °C core |
| GPC | 1,290 MHz except the first 3 s | 1,290 MHz except the first 4 s |
| Board power | Median 133 W, 99th percentile 226 W, one second at 272 W | Median 136 W, 99th percentile 231 W, one second at 277 W |
| Core temperature | 33–48 °C | 33–48 °C |
| Median decode / prompt speed | 79.8 / 618 tokens/s | 82.7 / 624 tokens/s |
| Power sensor errors / kernel fault lines | 0 / 0 | 0 / 0 |

In both runs the first request drew more than the limit for one sample. The supervisor lowered GPC from 1,380 to 1,290 MHz, returned the rail to boot in three SETs within 8 ms, and kept the reason at power for the rest of the run: request peaks near 225 W never left 70% headroom, so every hold was followed by another. The raised rail therefore served the idle minutes of the model load and the first seconds of the window. Decode speed was the same in the first and the last ten minutes of the hour (79.6 tokens/s). Before the hold existed, the same load raised and lowered the rail about every 13 s, and a raise could meet a missed INA3221 conversion and fall back to 555 MHz for minutes.

On the 60 requests that both runs answered from the same prompt, 999.0 MHz gave 2.8% more decode tokens per second (95% interval 1.4% to 4.1%) and 2.0% more prompt tokens per second (1.8% to 2.3%).

At 999.0 MHz the ECC guard restored 877.5 MHz in the tick that saw the corrected error. FBPA 6 subpartition 0 is where this card reported uncorrected errors at 1,107 MHz on 2026-12-01. Under the stock 580.173.02 driver the same card had held 999 MHz for 5,966 s of GEMM and pattern load at up to 63 °C core with no ECC event. This driver therefore appears to leave the memory less margin than the stock driver does. The cause is not known. Until it is, an HBM request above stock on this board is unqualified under load.

Both runs ended with `unload_st=0x0 detached=1 reset=0 fallback=0 rail_restored=1`, and the stock driver bound afterwards with volatile and aggregate ECC counts of zero.

Two earlier attempts stopped on a stale reading. `gpc_clock_mhz`, `mem_clock_mhz` and `temp1_input` are cached, and their refresh is skipped while the RM API node lock is busy. They lagged BAR0 by up to 15 s. The soak therefore read GPC NDIV at `0x132a58`, the thermal sensor at `0x20400` and the PWM pair directly. A safety monitor must not depend on those three attributes alone.

### Serial log of the GPU0 VFIO run

The host harness `/root/nvdriver-v100-test/run_gpu0_vfio.py` is not in this repository and was not read for this note. If it follows `tools/vm/run_vfio_guest.py`, it holds the guest serial output in memory (`subprocess.run(..., capture_output=True)`) and writes the log once QEMU has exited. A guest that hangs or takes the host down then leaves no log, and the line that names the last SET is lost. The change is to write each line to disk as it arrives:

```python
proc = subprocess.Popen(qemu_cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
threading.Timer(args.timeout, proc.kill).start()  # replaces timeout= on run()
with open(log_out, "wb", buffering=0) as log:
    for line in proc.stdout:
        log.write(line); os.fsync(log.fileno())
```

Read `rc = proc.wait()` and the text for the result parser from `log_out` afterwards. Keep the log on a filesystem that survives the failure being tested.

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
