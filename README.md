# Linux for the Creality K1

The kernel of [Datel OS](https://github.com/datel-os/datel-os) for the Creality K1 3D printer, whose mainboard carries an Ingenic X2000: two XBurst2 MIPS32 cores and 256 MB of RAM. It is kernel.org's stable Linux 7.3 plus the support the board needs, added through pull requests.

**State:** phase B is complete but for the board's own files, the last row of the table below. On 15 November 2026 a kernel built from this tree as it was before the CPU's clock was raised (`k1_defconfig`, the board's device tree built in) booted a K1 and passed the checks of its last parts: both CPU cores at 816 MHz, Klipper with its three microcontrollers, Wi-Fi, the eMMC, the camera at 30 frames a second, the Helix codec's tests, a restart, a reset by the watchdog with the kernel log kept in pstore, and a start after a power cycle. The same day the tree as it is now, with the CPU at 912 MHz, booted the K1 with both cores at that rate, Klipper, Wi-Fi, the eMMC and the camera, and did 25 minutes of floating-point work on a hot printer without a wrong result (1,617,896 rounds). One check is older: the last print, of 78 minutes, ran on the tree as of pull request 21. What is known to go wrong is listed under [Known problems](#known-problems).

Phase A was complete on 14 November 2026, after a print of 68 minutes with the camera streaming to two viewers. Datel OS 0.6.0 ships the kernel of that day, this tree at `2c0586a5`; Datel OS up to 0.5.1 ships Ingenic's SDK kernel 6.6.

The kernel's own introduction is in [README](README).

## Plan

Mainline has drivers for some of the X2000 (pin control, USB, SPI, Ethernet) but no clock driver, no device tree for the SoC and no support for its second core. Ingenic's SDK kernel has all of it, as code that follows few of the kernel's frameworks.

**Phase A** carries over from the SDK kernel only what the K1 needs, changed as little as 6.18 requires, so that the printer runs 6.18 soon. The source is `kernel/kernel-6.6` of [NebulaOS-KE/NebulaOS-kernel](https://github.com/NebulaOS-KE/NebulaOS-kernel) at commit [`1dbe8469`](https://github.com/NebulaOS-KE/NebulaOS-kernel/tree/1dbe8469f28983f366f23432377adb21e9624450/kernel/kernel-6.6): Linux 6.6.157-rt79 plus the vendor's changes, the tree NebulaOS keeps for the Ender-3 V3 KE, itself a fork of Ingenic's SDK kernel for the X2000. The commits that carry files over name the source as `zales/k1-kernel`: that is a private copy of the same commit, kept for the builds of Datel OS. The display stack, the touch controller of another board, sleep and fast boot, and the changes that only serve PREEMPT_RT stay behind.

**Phase B** replaces the carried code one part at a time with code written against upstream's frameworks, and deletes what it replaces. Each part is verified on the printer before the next one starts.

| Part | Phase A: carried over | Phase B: rewritten |
|---|---|---|
| Platform (`arch/mips/xburst2`), boot image | carried over; runs on the printer | upstream's Ingenic platform (`MACH_INGENIC_SOC`, which boots through the generic MIPS platform's code), with the X2000 as one of its SoCs and the Creality K1 as one of its machines. What the SDK's platform directory held is in upstream's places: the SMP operations (`arch/mips/kernel/smp-xburst2.c`), the secondary cache (`arch/mips/mm/sc-xburst2.c`) and the X2000's board code (`arch/mips/generic/board-ingenic-x2000.c`: the pin banks' supply, the reset cause, the mark a restart leaves, the power-off). A restart is the watchdog driver's, the early console is `8250_ingenic`'s, the kernel's load address is the generic platform's; `arch/mips/xburst2` is gone. The boot image is as it was |
| Clocks, timer, interrupt controller | carried over; runs on the printer | clocks: upstream's Ingenic CGU framework with a driver for the X2000, its table written from the SDK's with the X1830's driver as the model (the two share the PLLs and the main clock register); the CPU's 912 MHz is a rate the board's device tree assigns to the PLL, and the driver moves the CPU aside while that PLL relocks; the codec's power switch is a clock of the unit as before; the carried clock framework is gone. Interrupt controller: a driver of this tree's for the X2000's controller (`irq-ingenic-x2000`), which has a set of mask registers for each CPU, in the form of upstream's driver for a controller of that kind (`irq-bcm7038-l1`); the CPU's own interrupt lines are upstream's `irq-mips-cpu`; the two carried drivers are gone, and with them the moving of pending interrupts between the CPUs: an interrupt now stays on the CPU its affinity names. Timer: a driver of this tree's (`ingenic-x2000-ost`) for the X2000's 64 bit counter, which is the clock source and the scheduler's clock, and for each CPU's event timer, in the form of upstream's driver for the X1000's timers; a CPU's event timer comes up through a CPU hotplug state of its own; the carried driver is gone |
| Pin control, serial | carried over; runs on the printer | serial: upstream's 8250 driver with its `8250_ingenic` glue, which learned the X2000's bit time register (230,400 baud cannot be had from the ports' 24 MHz without it); the carried driver is gone. Pin control: upstream's `pinctrl-ingenic`, which knew the X2000 already; one fix to its tables (the eMMC's fourth data line was missing) and one pin group added to them (the 32 kHz clock output the Wi-Fi module runs on). The pin banks' supply selection, two bits of a clock block register that upstream's driver has nothing for, moved into the X2000's board code. The carried driver is gone |
| MMC, I2C | carried over; MMC runs on the printer (the eMMC, Wi-Fi over SDIO); I2C starts, and nothing on the K1 used it in the test. The DMA driver came with them and is removed again: no device asked it for a channel | I2C: upstream's `i2c-jz4780`, as it is; the X2000's controllers are named in the binding as compatible with the X1000's; the carried driver is gone. MMC: upstream's `sdhci-of-dwcmshc`, with the X2000's hosts added as a variant (they are Synopsys's controller; the card clock comes from the SoC's clock unit, and two bits of that unit's registers are the host's to write); the Wi-Fi module is powered up by the MMC core through `mmc-pwrseq-simple`; the carried glue is gone, and with it the two changes it needed in upstream's MMC core and SDHCI files |
| USB | transceiver carried over; upstream's `dwc2`, with its descriptor DMA path for isochronous endpoints corrected (the camera's stream stopped for good without that); runs on the printer (the hub, the camera) | transceiver: upstream's `phy-ingenic-usb` as it is, with one fix to it (its exit path disabled a regulator twice); the carried driver is gone. The controller was upstream's from the start |
| Watchdog, RTC, random number generator | carried over; runs on the printer. The TCU driver came with them and is removed again: the K1 has nothing for it to serve | random numbers: upstream's `ingenic-trng`, with the X2000 added to it (its ready flag has to be cleared after every read); the carried driver is gone. Watchdog: upstream's `jz4740_wdt` on upstream's TCU node and TCU clocks, with the X2000 added to the driver (its counter is cleared through the control register; its early compare is a pre-timeout); the carried driver is gone. RTC: upstream's `rtc-jz4740`, as it is; the X2000's RTC is named in the binding as compatible with the JZ4780's; the carried driver is gone |
| Display, touch | not carried over (the SDK's display stack and its touch drivers stayed behind) | display: a DRM driver of this tree's for the X2000's display controller (`ingenic-x2000-dpu`), written against the SDK's register descriptions; it feeds the panel from one plane through the controller's simple read channel. The fbdev framebuffer has two pages, and `FBIOPAN_DISPLAY` (or a DRM page flip) changes over between two frames, which the controller's own register confirms, so a client that draws into the hidden page does not tear. Panel: upstream's `panel-sitronix-st7701` with the K1's panel added (`creality,k1-panel-tjc`, the board's `lcm_id=3`) and the K1 SE's GC9503CV (`lcm_id=1`, by [peva3](https://github.com/peva3/K1C-Next-Gen), picked by the kernel's command line; not run by us, there is no K1 SE here), set up over upstream's `spi-gpio` as 3-wire 9-bit SPI with the vendor's list of commands; backlight: upstream's `gpio-backlight`, on or off. Touch: upstream's `goodix` for the GT911, as it is. Runs on the printer with Datel OS's GuppyScreen. Not yet: the backlight's PWM (no driver for the X2000's PWM unit), the other panels the stock firmware knows (`lcm_id` 8, 9, 11, 13), a binding document for `ingenic,x2000-dpu` |
| The K1 board: device tree, `k1_defconfig`, Helix codec driver, pstore | device tree cut down from the SDK's, board file written, Helix driver from Datel OS; runs on the printer | the device tree is where upstream keeps Ingenic's, `x2000.dtsi` for the SoC and `creality-k1.dts` for the board, and each node went into upstream's binding, or into the binding of this tree's driver, with the part above that it belongs to. `k1_defconfig` is in the form `make savedefconfig` writes. The mainboard's active buzzer on PC20 uses upstream's `gpio-leds` (`/sys/class/leds/buzzer/brightness`). The Helix driver (`drivers/misc/k1os-helix.c`) and pstore never were the SDK's: the driver is Datel OS's own, pstore is upstream's ramoops with a node in the board's device tree. Not yet: a binding document for `creality,k1`, `ingenic,x2000-ccu` and `ingenic,x2000-helix`; a run of `make dtbs_check` over the two files; plain interrupt numbers in the SoC's file, as upstream's Ingenic files have them, in place of the SDK's header that names them |

Nothing is left under the SDK's paths: its platform directory `arch/mips/xburst2` and its drivers in `module_drivers/` are all replaced, and a file that was written from one of the SDK's names it at its top. One file is still the SDK's own: the header that names the X2000's interrupt numbers for the device tree, `include/dt-bindings/interrupt-controller/x2000-irq.h`. What the X2000's CPU needs in the kernel's own files is tied to the CPU type (`CPU_XBURST2`) where the kernel can ask at run time and to `CONFIG_MACH_X2000` where it cannot. The device tree is where upstream keeps Ingenic's, `arch/mips/boot/dts/ingenic/`: `x2000.dtsi` for the SoC, `creality-k1.dts` for the board.

## Known problems

- **In a boot now and then the USB controller does not start.** Seen in one of the 45 boots counted up to 15 November 2026 since the transceiver is driven by upstream's `phy-ingenic-usb`: the controller's soft reset never completes (`dwc2_core_reset: HANG! Soft Reset timeout GRSTCTL_CSFTRST`), its driver gives up, and that boot has no hub and no camera. The next restart has them again. In such a boot the transceiver gives the controller no clock, though every register the two drivers write reads as in a good boot, and binding the driver again does not help. Done by hand with the driver unbound, some 59,000 resets of the transceiver and the controller, in every order and timing tried, all completed; and no reset a driver has puts the transceiver's own registers back to their defaults, only the SoC's does. So it is decided at the SoC's reset or in the first start after it. The cause is not known. The 137 boots counted with the SDK's transceiver driver had no such start, which one in 45 does not yet tell apart from chance.
- **The CPU's clock has one step of margin.** 912 MHz is the highest rate at which the reference printer gave no wrong floating point result in the test, with the bed at 60 °C; at 936 MHz, the PLL's next step, it gave one within a minute, and when this was first measured a printer that had just printed gave more of them than one with only its bed heated. A wrong result ends a print: Klipper turns it into a step that lies before the previous one and shuts down. Until version 0.6.0 of Datel OS the rate was 816 MHz, four steps below; `assigned-clock-rates` in `creality-k1.dts` is the one line to change back.
- **No CPU hotplug, and so no suspend to RAM.** A core that was taken offline cannot be started again: the SoC freezes when the core's reset is released, with the SDK's own code too. The X2000 therefore does not offer `CONFIG_HOTPLUG_CPU`, which suspend needs on a machine with two cores.
- **Two to four spurious interrupts are counted during a boot** (`ERR` in `/proc/interrupts`), none after it; with the SDK's interrupt controller driver the count stayed 0. The likely source, not confirmed: this tree's driver leaves a core's mask registers as the core's reset leaves them until that core has seen a source once, so the second core can be interrupted for a source that the first has already served.

## Branches

| Branch | What it holds |
|---|---|
| `vanilla` | One commit per upstream release. Its tree is the tree of the kernel.org tag: nothing added, nothing changed. |
| `main` | Starts at `vanilla`. Everything else reaches it through pull requests. |
| `feat/…`, `fix/…`, `chore/…`, `docs/…`, `refactor/…`, `test/…` | One topic each, named by the type of change and by what it does. |

`vanilla` does not carry upstream's history. Each of its commits is made from a depth 1 fetch of the release tag with `git commit-tree <tag>^{tree}`, the previous release as its parent. To check one against kernel.org:

```bash
git fetch --depth 1 https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git tag v7.3.10
git rev-parse 'v7.3.10^{tree}' 'origin/vanilla^{tree}'   # the same hash twice
git tag -d v7.3.10
```

A new stable release is a new commit on `vanilla` and a pull request from `vanilla` into `main`.

Pull requests are merged with a merge commit, never squashed or rebased, for two reasons. `vanilla` has to stay an ancestor of `main`, or the next release would no longer merge as the difference between two releases. And a pull request may be stacked on another one that still waits for review; it then says so in its description, and the lower one is merged first.

## Pull requests

Each one says:

1. what it adds,
2. where the code comes from: a vendor file carried over and what had to change for 6.18, or code rewritten against which upstream framework,
3. how it was checked: the CI build, and which checks on the printer,
4. what it leaves for later.

## Building

Any GCC for little-endian MIPS will do for a build check; on Debian and Ubuntu it is the package `gcc-mipsel-linux-gnu`.

```bash
make ARCH=mips CROSS_COMPILE=mipsel-linux-gnu- O=build k1_defconfig
make ARCH=mips CROSS_COMPILE=mipsel-linux-gnu- O=build -j"$(nproc)" uzImage.bin modules
```

The image for the printer is `build/arch/mips/boot/uzImage.bin`: the self-extracting kernel in a U-Boot header, loaded at `0x80f00000` (`CONFIG_ZBOOT_LOAD_ADDRESS` in `k1_defconfig`). The stock boot loader takes nothing else; it cannot unpack a kernel itself. The image is named on the `make` line because it is not what a plain `make` builds: upstream's Ingenic platform makes a FIT image by default, which that boot loader does not take. `mkimage` comes from the package `u-boot-tools`.

A kernel meant for a printer needs four things more:

- `LOCALVERSION=` on both `make` lines. Built from a git checkout the release is otherwise `7.3.10+`, and the modules' directory has to carry the same name.
- The modules, `make … INSTALL_MOD_PATH=<root> modules_install`. The Wi-Fi driver `brcmfmac` is one: it reads its firmware from the root file system, which a built-in driver would ask for before that is mounted.
- The wireless regulatory database as built-in firmware, `CONFIG_EXTRA_FIRMWARE="regulatory.db regulatory.db.p7s"` with `CONFIG_EXTRA_FIRMWARE_DIR` set to where the files are. `cfg80211` is built in and loads it before the root file system is there. The files are not part of this tree, so `k1_defconfig` does not name them.
- `options brcmfmac roamoff=1` in the root file system's `/etc/modprobe.d`. It switches the firmware's roaming engine off. That engine scans other channels in the background to judge other access points; NebulaOS found the scans to be one cause of failed transmissions while a camera stream runs, and a printer does not move between access points. Connecting and scanning for networks do not depend on it. The driver is mainline's and its default is roaming on, so without this line nothing fails, but the printer's Wi-Fi is not what the checks named above ran with.

[.github/workflows/build.yml](.github/workflows/build.yml) runs this build for every pull request and for every push to `main`. It checks that the tree compiles; it does not run the kernel. To stay cheap it is one job with a compiler cache, and changes to documentation alone do not start it.

## Cloning on macOS

The tree has 13 pairs of files whose names differ only by case (`xt_DSCP.c` and `xt_dscp.c` in netfilter, for example), and the default macOS file system cannot hold both of a pair. A sparse checkout that leaves those 26 files out keeps `git status` clean:

```bash
git clone --no-checkout https://github.com/datel-os/k1-linux.git && cd k1-linux
git ls-tree -r --name-only HEAD |
  awk '{ k = tolower($0); n[k]++; p[k] = p[k] "!/" $0 "\n" }
       END { print "/*"; for (k in n) if (n[k] > 1) printf "%s", p[k] }' |
  git sparse-checkout set --no-cone --stdin
git checkout main
```

Build on a case-sensitive file system, such as a Linux container's own.

## Licence

The kernel is licensed as upstream's is: GPL-2.0, see [COPYING](COPYING) and [LICENSES](LICENSES). The source files this tree adds each carry an SPDX line. Those that were written from a file of Ingenic's SDK kernel name that file at their top; the SDK kernel is a Linux tree and under the same licence. The one file that is still the SDK's own, the header with the interrupt numbers, came without a licence line and is marked GPL-2.0 here, the licence of the tree it came in.
