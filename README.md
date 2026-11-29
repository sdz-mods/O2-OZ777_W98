# O2 Micro OZ777 SD/MMC card-reader driver for Windows 98 SE

A **Basic Windows 98 / 98 SE** driver for the internal PCIe SD card reader of the Dell
Precision M4800 — the **O2 Micro OZ777** (`PCI\VEN_1217&DEV_8520`, "Fujin2") —
which has no factory Win9x driver. It is an **NT-model SCSI miniport** (a native
PE, built as `.SYS` and shipped renamed to `.MPD`) hosted by Win98's stock
`SCSIPORT.PDR` under the I/O Supervisor (IOS). The SD card is presented to the OS
as a **removable SCSI disk**.

**Status: working.** 50 MHz SD High-Speed, 4-bit bus, SDMA data path.
Measured on an i7-4800MQ M4800 with a SanDisk Extreme Pro 64 GB (FAT32):
~20 MB/s reads, ~17 MB/s sustained writes, with the GUI staying responsive
during transfers.

## How it works

- **NT SCSI miniport, PE `.SYS` → `.MPD`.** Win9x/Me's `SCSIPORT.PDR` implements
  the Windows NT SCSI miniport standard, so the same NT PE binary loads on 98:
  build the `.SYS` with the Win2000 DDK + VC++ 6.0, rename it `o2sd98.mpd`, drop
  it in `%windir%\system\iosubsys`, and pair it with an INF that registers it via
  `PortDriver=`. IOS calls `DriverEntry` → the miniport calls `ScsiPortInitialize`
  → `SCSIPORT.PDR` calls `HwFindAdapter`.
- **SDMA data path with polled completion.** Data moves by bus-master SDMA
  through physically contiguous, 64 KB-aligned bounce buffers from
  the Win98 VMM page allocator, within the controller's 32-bit DMA address
  range; completion is a register poll, never an interrupt. Writes go through
  a 256 KB write-behind coalescer (Win98's
  VFAT flushes removable media one 4 KB VCACHE page per `WRITE(10)`, and the
  card charges ~0.5 ms program time per operation — coalescing into 512-block
  CMD25 batches is what lifts writes from ~2 MB/s to ~17 MB/s),
  double-buffered and flushed asynchronously. When the pipeline saturates,
  the SRB is parked and resumed from the miniport timer (`RequestTimerCall`),
  so the writing thread sleeps in the scheduler instead of the driver burning
  ring-0 cycles — that is what keeps the GUI alive during large copies.
  If the preferred allocation fails, the driver tries 64 KB write buffers,
  then falls back to polled PIO if DMA memory is unavailable. It avoids
  `ScsiPortGetUncachedExtension`: on Win98, a failed large allocation can
  enter an IOS fallback that truncates the size to 16 bits and corrupts memory.
  No SCSIPORT patching is required. Buffers are retained for the initialized
  adapter's lifetime and freed if controller setup fails; live adapter unload
  is not implemented.
- **Full O2 vendor init, self-contained.** The OZ777 does not work in its
  power-on state: without the FUJIN2 vendor init (PLL setting `0x304`, SD output
  delay `0x350` (ported from Linux `sdhci-pci-o2micro.c`), every command dies with
  a Command End Bit Error. These registers live in extended PCI config space,
  unreachable via CF8/CFC, so the driver maps the device's 4 KB ECAM page (via
  the Intel PCIEXBAR window) and applies the init itself — at startup and again
  on every card insertion, since Windows' own PnP reset wipes the O2's config
  mid-boot. The driver does not require any prior initialization (by the system's
  firmware).
- Removable disk support. `INQUIRY` reports direct-access, `RMB = 1`;
  an empty slot fails `TEST UNIT READY` with `NOT READY / 3A 00`; insertions
  raise `UNIT ATTENTION / 28 00`. Fast card swaps are caught via the SDHCI's
  latched card-detect events (`irq_status` bits 6/7), so a swap between two
  polls still invalidates Windows' caches and can never flush old-card data
  onto a new card. Hot-insert runs a real SD-bus power cycle (the O2 arms its
  CMD/DAT pull-ups only on a power-ON edge with a card present). Eject via
  Explorer drains the write cache before completing.
- **Drive letter S: + custom icon.** The install registers a one-shot helper
  (`o2sdcfg.exe`) that pins the disk to drive letter **S:** (the per-device
  reserved-letter mechanism, written to the disk's `HKLM\Enum` hardware key)
  and points `Explorer\DriveIcons\S` at a bundled SD-card icon — so the reader
  is always S: with a recognizable icon, even with no card inserted. (The
  drive name stays "Removable Disk": Win98's shell ignores `DefaultLabel`
  and never shows volume labels for removable-class drives; per-drive names
  arrived with the Windows 2000 shell.)

## SD-protocol core

The SDHCI init + SD card protocol (`sd_core.c`) is ported from **SeaBIOS's
`src/hw/sdcard.c`** (Kevin O'Connor, LGPLv3) and extended. Full flow: controller
reset → power/voltage from CAPS → 400 kHz init clock → `CMD0/CMD8/ACMD41/CMD2/
CMD3/CMD9/CMD7` → ACMD6 4-bit bus → CMD6 High-Speed switch → 50 MHz (25 MHz
fallback) → capacity from CSD → `CMD17/18/24/25` block I/O with ACMD23
pre-write hints. The O2's PLL must be explicitly re-locked on every clock
change (MMIO `0x1CC` soft-reset/force/poll — the generic SDHCI clock-stable
poll does not lock it). The miniport (`miniport.c`) translates SCSI
`READ/WRITE(10)` → block I/O, `READ CAPACITY` → CSD size, `INQUIRY` /
`TEST UNIT READY` → card-present state.

## Limitations
At the moment this is a basic driver. No interrupt support, and supported speeds
are Default Speed (25MHz) and High Speed (50MHz). UHS-I SDR50 and USH-I SDR104 are not
currently supported (UHS cards will work, but at HS speed).

## Repository layout

```
src/sd_core.c     SDHCI + SD protocol (SeaBIOS-derived) + SDMA engine
src/sd_core.h     SD-core interface
src/miniport.c    SCSI miniport: coalescer, parking, vendor init, PnP glue
src/dma_mem.c     Win98 VMM contiguous DMA allocation and release
src/dma_mem.h     DMA allocation ownership and interface
src/o2sdcfg.c     one-shot post-install helper (drive letter S: + icon keys)
src/dbgser.c      raw-16550 serial trace (see debug.h to enable/disable)
src/debug.h       DBG/DBGX macros, O2SD_SERIAL_DEBUG switch
src/compat_vc6.h  VC6 shims
inf/o2sd98.inf    SCSIAdapter-class INF: driver + icon + helper + RunOnce
inf/O2SDCARD.ICO  32x32 + 16x16 SD-card drive icon
inf/O2SDICON.REG  manual fallback for the S: icon/name registry keys
build/build.bat   VC6 + Win2000 DDK build (o2sd98.sys -> .mpd, o2sdcfg.exe)
```

## Build & install

Build with **Visual C++ 6.0 + the Windows 2000 DDK**; edit the two paths in
`build/build.bat` and run it. Install on Win98 with `inf/o2sd98.inf` (Have
Disk): the INF copies the `.mpd` into `%windir%\system\iosubsys`, the icon and
helper into `%windir%\system`, and registers a RunOnce that pins drive S: and
the icon at the first logon (effective after the following reboot). See
`INSTALL.txt` for details.

## Target hardware

| PCI ID | Device |
|--------|--------|
| `1217:8520` | O2 Micro **OZ777** SD/MMC Card Reader (Dell Precision M4800/M6800) |

It should work on other systems with the OZ777. Currently it is tested only with
systems mentioned above.

SD/SDHC/SDXC memory cards (FAT16/FAT32 — Win98 cannot mount exFAT); tested up
to 64 GB SDXC at 50 MHz High-Speed. No MemoryStick/xD/SDIO. UHS modes
(SDR50/104) are not currently supported (such cards will run HS rate).

## Credits & license

- **SeaBIOS `sdcard.c`** (Kevin O'Connor) — the SDHCI/SD-protocol core this is
  derived from. LGPLv3. <https://www.seabios.org>
- **Linux `sdhci-pci-o2micro.c`** — the FUJIN2 vendor-init and PLL-lock
  sequences.
- Microsoft **I/O Supervisor Guide for Windows 9x/Me** — the NT-SCSI-miniport-
  under-IOS load path (`SCSIPORT.PDR`, `.MPD` in `iosubsys`).

Licensed **LGPLv3**.
