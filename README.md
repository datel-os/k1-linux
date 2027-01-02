# Linux for Creality's K1 series

The kernel of [Datel OS](https://github.com/datel-os/datel-os) for the Creality K1 and, experimental, the K1C, K1 SE, K1 Max and K1 Max SE, whose mainboard carries an Ingenic X2000: two XBurst2 MIPS32 cores and 256 MB of RAM. It is kernel.org's stable **Linux 7.3.11** plus what the board needs, written against upstream's frameworks. None of the vendor's drivers are left.

The kernel's own introduction is in [README](README).

## What is supported

| Part | Driver |
|---|---|
| SoC, second core, L2 cache | upstream's Ingenic platform with the X2000 added: `smp-xburst2.c`, `sc-xburst2.c`, `board-ingenic-x2000.c` |
| Clocks | `x2000-cgu`, new, on upstream's Ingenic CGU framework; the device tree sets the CPU to 912 MHz |
| Interrupts, timer | `irq-ingenic-x2000` and `ingenic-x2000-ost`, both new |
| Pins, serial, I2C | upstream's `pinctrl-ingenic`, `8250_ingenic` (with the X2000's bit time register added, for 230,400 baud) and `i2c-jz4780` |
| eMMC, Wi-Fi over SDIO | upstream's `sdhci-of-dwcmshc` with the X2000 added, `brcmfmac` |
| USB, camera | upstream's `phy-ingenic-usb` and `dwc2`, with fixes to its descriptor DMA for isochronous endpoints |
| Display | `ingenic-x2000-dpu`, new, a DRM driver with an fbdev framebuffer of two pages; backlight on or off through `gpio-backlight` |
| Panels | upstream's `panel-sitronix-st7701` with two added, picked by the boot loader's `lcm_id=`: 3 (K1, K1C) and 1 (K1 SE, by [peva3](https://github.com/peva3/K1C-Next-Gen), not run by us) |
| Touch | upstream's `goodix` |
| Watchdog, RTC, random numbers | upstream's `jz4740_wdt` and `ingenic-trng` with the X2000 added, `rtc-jz4740` |
| Video encoder | `k1os-helix`, Datel OS's own driver for the Helix codec |
| Buzzer, kernel log over a restart | upstream's `gpio-leds` and ramoops |

The device trees are `x2000.dtsi` and `creality-k1.dts` in `arch/mips/boot/dts/ingenic/`, the configuration is `k1_defconfig`.

Missing: dimming the backlight, the panels with `lcm_id` 8, 9, 11 and 13, CPU hotplug and suspend, and binding documents for `creality,k1`, `ingenic,x2000-dpu`, `ingenic,x2000-ccu` and `ingenic,x2000-helix`.

## Known problems

- **Now and then the USB controller does not start,** and that boot has no camera (`dwc2_core_reset: HANG! Soft Reset timeout GRSTCTL_CSFTRST`). Seen once in 45 boots in November 2026. The next restart has it again. The cause is not known.
- **The CPU's clock has one step of margin.** At 912 MHz the reference printer gave no wrong floating point result in the test; at 936 MHz, the PLL's next step, it gave one within a minute. A wrong result ends a print. The rate is `assigned-clock-rates` in `creality-k1.dts`; 816 MHz has four steps.
- **No CPU hotplug, and so no suspend to RAM.** The SoC freezes when a core that was taken offline is started again, with the vendor's code too.
- **A few spurious interrupts** are counted in `/proc/interrupts` (`ERR`): one to four in a boot, 26 after two hours of printing. They did no harm that we know of.

## Branches

| Branch | What it holds |
|---|---|
| `vanilla` | One commit per upstream release, with exactly the tree of the kernel.org tag |
| `main` | `vanilla` plus the K1's support; everything reaches it through pull requests |
| `feat/…`, `fix/…`, `docs/…` and so on | One topic each |

A new stable release is a commit on `vanilla` that is merged into `main`:

```bash
git fetch --depth 1 https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git tag v7.3.11
git commit-tree 'v7.3.11^{tree}' -p origin/vanilla -m "Linux 7.3.11"
```

The same tag checks the branch: `git rev-parse 'v7.3.11^{tree}' 'origin/vanilla^{tree}'` prints one hash twice.

Pull requests are merged with a merge commit, never squashed or rebased: `vanilla` has to stay an ancestor of `main`. Each one says what it changes, where the code comes from, how it was checked on a printer, and what is left.

## Building

Any GCC for little-endian MIPS will do for a build check; on Debian and Ubuntu it is the package `gcc-mipsel-linux-gnu`.

```bash
make ARCH=mips CROSS_COMPILE=mipsel-linux-gnu- O=build k1_defconfig
make ARCH=mips CROSS_COMPILE=mipsel-linux-gnu- O=build -j"$(nproc)" uzImage.bin modules
```

The image for the printer is `build/arch/mips/boot/uzImage.bin`: the self-extracting kernel in a U-Boot header, loaded at `0x80f00000` (`CONFIG_ZBOOT_LOAD_ADDRESS` in `k1_defconfig`). The stock boot loader takes nothing else; it cannot unpack a kernel itself. A plain `make` builds a FIT image instead, which that boot loader does not take either. `mkimage` comes from the package `u-boot-tools`.

A kernel meant for a printer needs four things more, which [Datel OS's build](https://github.com/datel-os/datel-os) takes care of:

- `LOCALVERSION=` on both `make` lines. Built from a git checkout the release is otherwise `7.3.11+`, and the modules' directory has to carry the same name.
- The modules, `make … INSTALL_MOD_PATH=<root> modules_install`. The Wi-Fi driver `brcmfmac` is one of them, because it reads its firmware from the root file system.
- The wireless regulatory database as built-in firmware: `CONFIG_EXTRA_FIRMWARE="regulatory.db regulatory.db.p7s"`, with `CONFIG_EXTRA_FIRMWARE_DIR` set to where the files are. `cfg80211` loads it before the root file system is there.
- `options brcmfmac roamoff=1` in the root file system's `/etc/modprobe.d`. Without it the Wi-Fi firmware scans other channels in the background, which disturbs the camera's stream.

[The CI](.github/workflows/build.yml) runs this build for every pull request and every push to `main`, except for changes to documentation alone. It does not run the kernel.

## Cloning on macOS

The tree has 13 pairs of files whose names differ only by case (`xt_DSCP.c` and `xt_dscp.c` in netfilter, for example), and the default macOS file system cannot hold both of a pair. A sparse checkout that leaves those 26 files out keeps `git status` clean:

```bash
git clone --no-checkout https://github.com/datel-os/datel-linux.git && cd datel-linux
git ls-tree -r --name-only HEAD |
  awk '{ k = tolower($0); n[k]++; p[k] = p[k] "!/" $0 "\n" }
       END { print "/*"; for (k in n) if (n[k] > 1) printf "%s", p[k] }' |
  git sparse-checkout set --no-cone --stdin
git checkout main
```

Build on a case-sensitive file system, such as a Linux container's own.

## Licence

GPL-2.0 like upstream's, see [COPYING](COPYING) and [LICENSES](LICENSES). Files written from one of Ingenic's SDK kernel, in the copy of [NebulaOS](https://github.com/NebulaOS-KE/NebulaOS-kernel/tree/1dbe8469f28983f366f23432377adb21e9624450/kernel/kernel-6.6), name it at their top. One file is the SDK's own, the header with the interrupt numbers (`x2000-irq.h`); it came without a licence line and is marked GPL-2.0, the licence of the tree it came in. Early commits call that copy `zales/k1-kernel`.
