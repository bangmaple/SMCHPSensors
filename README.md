# SMCHPSensors (HP ProBook 4 G1i)

A small VirtualSMC plugin for the HP ProBook 4 G1i hackintosh (Intel Core Ultra 7 255H, Arrow Lake). It adds the
sensors this machine has a real source for, and optional fan control that only picks between HP's own EC fan curves.
In-house project (no upstream); part of https://github.com/bangmaple/HP-PROBOOK-4-G1i-HACKINTOSH

## Sensors (read-only)

| key | unit | source |
|---|---|---|
| PSYS | W | platform power: MSR 0x64D PLATFORM_ENERGY_STATUS delta x MSR 0x606 energy unit |
| VCAC | V | CPU core voltage: MSR 0x198 IA32_PERF_STATUS bits 47:32 / 8192, highest value in the last 2 s |
| VG0C | V | GPU voltage from XeGfxAccel (`debug.xegfxaccel_gpu_vgt_mv`), 0 when it has no plausible value |

`rdmsr_carefully` on the timer's current CPU only: no MSR writes and no cross-CPU calls. The sampling timer runs only
while a key was read in the last 30 s. Status: `sysctl debug.smchps_status`. Off: `-smchpoff`.

## Fan control (optional, boot-arg `smchpfan=N`)

Why: the EC runs its own closed fan loop and refuses host target writes. On Windows, Intel DTT picks which EC curve runs
by writing `EC0.AFAN`; macOS has no DTT, so the EC stays on the quiet table and reaches only about 85 % of max RPM at
TjMax under load. HP's DTT policy data uses table 1 for the H28 "Performance" and skin-temperature safety policies.

| mode | name | what |
|---|---|---|
| 0 | ec | EC automatic, controller idle, no EC writes |
| 1 | monitor | read-only |
| 2 | auto | EC automatic + full speed above 75 C until <= 70 C |
| 3 | test | full speed for 60 s |
| 4 | max | full speed |
| 5 | manual | % of max or RPM |
| 6 | curve | temperature curve |
| 7 | table | EC fan table 1 while package >= 85 C (2 samples), table 0 after 3 samples <= 75 C and >= 30 s on |
| 8 | table-on | EC fan table 1 always (= HP Performance curve) |

Modes 7/8 need `acpi/SSDT-HPFANTBL.dsl` (`\_SB.WMIV.XFTB`: Darwin-gated, under the firmware's EC mutex, writes AFAN 0/1
only). The EC stays in closed-loop control; TCC, PROCHOT, TjMax and the EC critical shutdown are untouched. Every write
is read back; if table 1 is not accepted, the table modes turn off for the boot. Root changes the mode at runtime with
`sysctl debug.hpfan.mode=N` or the `hpfan` CLI. Since 1.2.2, fan apps (iStat Menus etc.) cannot override root modes 7/8
through SMC writes.

## Build

```
OUTDIR=/path/to/out VERSION=1.2.2 VSMC=/path/to/VirtualSMC DEPS=/path/to/deps bash build.sh
```

`VSMC` is a VirtualSMC checkout (acidanthera/VirtualSMC ebea726 or https://github.com/bangmaple/VirtualSMC); `DEPS`
holds `MacKernelSDK/` (3f75008) and `Lilu/` (05001c3 source). The script builds twice and checks that the sha256 matches.
With Apple clang 21 it produces the installed 1.2.2 binary byte for byte:

`SMCHPSensors` 1.2.2: `1eeb5676dee3463bfbfcca018abdcc97128f307f23098544f6029579393cd651`

## History

1.0.0-1.0.2 sensors (PSYS, VCAC, VG0C, idle-stopped timer); 1.1.x fan module; 1.2.0 EC fan-table modes 7/8;
1.2.1 a fan-app "automatic" request returns to the root-chosen mode; 1.2.2 root modes 7/8 ignore fan-app SMC writes.
This repository starts at 1.1.3.

## Credit

Uses the VirtualSMC SDK (acidanthera, BSD-3-Clause) and Lilu headers (acidanthera, BSD-3-Clause). EC/ACPI behaviour was
derived from the machine's own firmware tables.
