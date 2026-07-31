/*
 * sd_core.c - SDHCI + SD-card protocol core.
 *
 * Ported from SeaBIOS src/hw/sdcard.c (Copyright (C) 2014 Kevin O'Connor,
 * LGPLv3), which is proven on this exact O2 Micro OZ777 controller. The SDHCI
 * register map and the SD command sequence are unchanged; the SeaBIOS host
 * glue (timers, malloc, boot_add_hd, disk_op_s) is replaced with ScsiPort
 * register access, bounded stalls, and the small sd_dev API in sd_core.h.
 *
 * All command handling is polled. Data moves either by SDMA through a
 * caller-provided bounce buffer with polled completion (sd_dma_start/
 * sd_dma_poll/sd_dma_rw - the fast path) or by polled PIO on the data FIFO
 * (sd_read_blocks/sd_write_blocks - the fallback). No interrupts anywhere.
 * Cards run 4-bit at SD High Speed (50 MHz) when they support it.
 *
 * This file may be distributed under the terms of the GNU LGPLv3 license.
 */
#include <miniport.h>   // ScsiPortStallExecution, ScsiPort*Register
#include <scsi.h>

#include "sd_core.h"
#include "debug.h"

/* ---- register access on the mapped BAR0 (ScsiPort accessors) ---- */
#define readb(a)     ScsiPortReadRegisterUchar((PUCHAR)(a))
#define readw(a)     ScsiPortReadRegisterUshort((PUSHORT)(a))
#define readl(a)     ScsiPortReadRegisterUlong((PULONG)(a))
#define writeb(a, v) ScsiPortWriteRegisterUchar((PUCHAR)(a), (UCHAR)(v))
#define writew(a, v) ScsiPortWriteRegisterUshort((PUSHORT)(a), (USHORT)(v))
#define writel(a, v) ScsiPortWriteRegisterUlong((PULONG)(a), (ULONG)(v))

/* ---- bounded delays (no long single ScsiPortStallExecution) ---- */
static void sd_udelay(unsigned us) { ScsiPortStallExecution(us); }
/*
 * Chunk milliseconds into small 50us stalls. Win98's SCSIPORT.PDR caps a single
 * ScsiPortStallExecution, so one (1000) call can stall far less than 1 ms - which
 * left the card under-settled after power-on and it never answered CMD8 (Command
 * Timeout). 20 x 50us guarantees a real millisecond of busy-wait.
 */
static void sd_mdelay(unsigned ms)
{
    unsigned i;
    while (ms--)
        for (i = 0; i < 20; i++)
            ScsiPortStallExecution(50);
}

/* SDHCI MMIO register layout (matches the SD Host Controller spec). u64 fields
 * from the SeaBIOS source are split into lo/hi u32 to avoid __int64 on VC6. */
#pragma pack(push, 1)
struct sdhci_s {
    u32 sdma_addr;
    u16 block_size;
    u16 block_count;
    u32 arg;
    u16 transfer_mode;
    u16 cmd;
    u32 response[4];
    u32 data;
    u32 present_state;
    u8  host_control;
    u8  power_control;
    u8  block_gap_control;
    u8  wakeup_control;
    u16 clock_control;
    u8  timeout_control;
    u8  software_reset;
    u16 irq_status;
    u16 error_irq_status;
    u16 irq_enable;
    u16 error_irq_enable;
    u16 irq_signal;
    u16 error_signal;
    u16 auto_cmd12;
    u16 host_control2;
    u32 cap_lo, cap_hi;
    u32 max_current_lo, max_current_hi;
    u16 force_auto_cmd12;
    u16 force_error;
    u8  adma_error;
    u8  pad_55[3];
    u32 adma_addr_lo, adma_addr_hi;
    u8  pad_60[156];
    u16 slot_irq;
    u16 controller_version;
};
#pragma pack(pop)

/* SDHCI commands (command index in bits 15:8, response type in bits 7:0). */
#define SCB_R0   0x00
#define SCB_R48  0x1a
#define SCB_R48d 0x3a
#define SCB_R48b 0x1b
#define SCB_R48o 0x02
#define SCB_R136 0x09
#define SC_GO_IDLE_STATE        ((0 << 8)  | SCB_R0)
#define SC_SEND_OP_COND         ((1 << 8)  | SCB_R48o)
#define SC_ALL_SEND_CID         ((2 << 8)  | SCB_R136)
#define SC_SEND_RELATIVE_ADDR   ((3 << 8)  | SCB_R48)
#define SC_SELECT_DESELECT_CARD ((7 << 8)  | SCB_R48b)
#define SC_SEND_IF_COND         ((8 << 8)  | SCB_R48)
#define SC_SEND_EXT_CSD         ((8 << 8)  | SCB_R48d)
#define SC_SEND_CSD             ((9 << 8)  | SCB_R136)
#define SC_READ_SINGLE          ((17 << 8) | SCB_R48d)
#define SC_READ_MULTIPLE        ((18 << 8) | SCB_R48d)
#define SC_WRITE_SINGLE         ((24 << 8) | SCB_R48d)
#define SC_WRITE_MULTIPLE       ((25 << 8) | SCB_R48d)
#define SC_APP_CMD              ((55 << 8) | SCB_R48)
#define SC_APP_SEND_OP_COND     ((41 << 8) | SCB_R48o)
#define SC_SET_BUS_WIDTH        ((6 << 8)  | SCB_R48)   /* ACMD6 (SD), arg=2 -> 4-bit */
#define SC_SET_WR_BLK_CNT       ((23 << 8) | SCB_R48)   /* ACMD23: pre-write block count */
#define SC_SWITCH_FUNC          ((6 << 8)  | SCB_R48d)  /* CMD6 SWITCH_FUNC, 64B data */

/* irq_status bits */
#define SI_CMD_COMPLETE (1 << 0)
#define SI_TRANS_DONE   (1 << 1)
#define SI_WRITE_READY  (1 << 4)
#define SI_READ_READY   (1 << 5)
#define SI_ERROR        (1 << 15)
/* present_state bits */
#define SP_CMD_INHIBIT   (1 << 0)
#define SP_DAT_INHIBIT   (1 << 1)
#define SP_CARD_INSERTED (1 << 16)
/* transfer_mode bits */
#define ST_BLOCKCOUNT (1 << 1)
#define ST_AUTO_CMD12 (1 << 2)
#define ST_READ       (1 << 4)
#define ST_MULTIPLE   (1 << 5)
/* capabilities (cap_lo) */
#define SD_CAPLO_V33             (1 << 24)
#define SD_CAPLO_V30             (1 << 25)
#define SD_CAPLO_V18             (1 << 26)
#define SD_CAPLO_BASECLOCK_SHIFT 8
#define SD_CAPLO_BASECLOCK_MASK  0xff
/* clock_control bits */
#define SCC_INTERNAL_ENABLE (1 << 0)
#define SCC_STABLE          (1 << 1)
#define SCC_CLOCK_ENABLE    (1 << 2)
#define SCC_SDCLK_MASK      0xff
#define SCC_SDCLK_SHIFT     8
#define SCC_SDCLK_HI_MASK   0x300
#define SCC_SDCLK_HI_RSHIFT 2
/* power_control bits */
#define SPC_POWER_ON (1 << 0)
#define SPC_V18      0x0a
#define SPC_V30      0x0c
#define SPC_V33      0x0e
/* software_reset bits */
#define SRF_ALL  0x01
#define SRF_CMD  0x02
#define SRF_DATA 0x04
/* OCR result bits */
#define SR_OCR_CCS     (1 << 30)
#define SR_OCR_NOTBUSY (1 << 31)

/* Poll timeouts, in microseconds of bounded spin. */
#define SD_PIO_TIMEOUT_US   1000000UL   /* 1 s safety cap for a cmd/data wait */
#define SD_POWERUP_TRIES    200         /* x5ms = ~1 s for ACMD41 power-up */

/* Repeatedly read a u16 register until any bit in mask is set.
 * No stall in the loop: an MMIO read over PCIe already costs ~1 us, so the
 * read itself paces the poll and the iteration count keeps the ~1 s timeout.
 * The ScsiPortStallExecution(1) that used to sit here has far coarser real
 * granularity on Win98 and added ~200 us of dead time per 512-byte block
 * (20 us on the wire at 50 MHz), capping throughput at ~2.4 MB/s. */
static int sd_waitw(u16 *reg, u16 mask)
{
    unsigned long i;
    for (i = 0; i < SD_PIO_TIMEOUT_US; i++) {
        u16 v = readw(reg);
        if (v & mask)
            return v;
    }
    return -1;
}

/* SDHCI software reset. */
static int sd_reset(struct sdhci_s *regs, int flags)
{
    unsigned long i;
    writeb(&regs->software_reset, flags);
    for (i = 0; i < SD_PIO_TIMEOUT_US; i++) {
        if (!readb(&regs->software_reset))
            return 0;
        sd_udelay(1);
    }
    return -1;
}

/* Send a command to the card; param[] carries arg in / response out. */
static int sd_cmd(struct sdhci_s *regs, int cmd, u32 *param)
{
    u32 state = readl(&regs->present_state);
    int ret, i;
    if ((state & SP_CMD_INHIBIT)
        || ((cmd & 0x03) == 0x03 && (state & SP_DAT_INHIBIT))) {
        DBG("o2sd:  cmd"); DBGX((ULONG)((cmd >> 8) & 0x3f));
        DBG(" inhibit ps="); DBGX(state); DBG("\n");
        return -1;
    }
    writel(&regs->arg, param[0]);
    writew(&regs->cmd, (u16)cmd);
    ret = sd_waitw(&regs->irq_status, (u16)(SI_ERROR | SI_CMD_COMPLETE));
    if (ret < 0) {
        DBG("o2sd:  cmd"); DBGX((ULONG)((cmd >> 8) & 0x3f));
        DBG(" no-complete is="); DBGX(readw(&regs->irq_status)); DBG("\n");
        return ret;
    }
    if (ret & SI_ERROR) {
        u16 err = readw(&regs->error_irq_status);
        DBG("o2sd:  cmd"); DBGX((ULONG)((cmd >> 8) & 0x3f));
        DBG(" err eis="); DBGX((ULONG)err); DBG("\n");
        sd_reset(regs, SRF_CMD | SRF_DATA);
        writew(&regs->error_irq_status, err);
        return -1;
    }
    writew(&regs->irq_status, SI_CMD_COMPLETE);
    for (i = 0; i < 4; i++)
        param[i] = readl(&regs->response[i]);
    return 0;
}

/* Send an APP (ACMDxx) command: CMD55 then the app command. */
static int sd_cmd_app(struct sdhci_s *regs, int cmd, u32 *param)
{
    u32 aparam[4];
    aparam[0] = aparam[1] = aparam[2] = aparam[3] = 0;
    if (sd_cmd(regs, SC_APP_CMD, aparam))
        return -1;
    return sd_cmd(regs, cmd, param);
}

/* Data-carrying command (read/write a run of 512-byte blocks), PIO.
 * Fallback path - the fast path is sd_dma_rw() below. */
static int sd_cmd_data(struct sd_dev *dev, int cmd, u32 addr,
                       void *data, int count)
{
    struct sdhci_s *regs = (struct sdhci_s *)dev->base;
    int isread = (cmd != SC_WRITE_SINGLE && cmd != SC_WRITE_MULTIPLE);
    u16 cbit = (u16)(isread ? SI_READ_READY : SI_WRITE_READY);
    u16 tmode;
    u32 param[4];
    int ret, i;
    u8 *p = (u8 *)data;

    writew(&regs->block_size, SD_SECTOR_SIZE);
    writew(&regs->block_count, (u16)count);
    tmode = (u16)((count > 1 ? (ST_MULTIPLE | ST_AUTO_CMD12 | ST_BLOCKCOUNT) : 0)
                  | (isread ? ST_READ : 0));
    writew(&regs->transfer_mode, tmode);
    if (!(dev->card_type & SD_TYPE_HIGHCAPACITY))
        addr *= SD_SECTOR_SIZE;             /* byte addressing on standard SD */
    /* ACMD23 pre-write hint (SD only): tell the card how many blocks the
       coming WRITE_MULTIPLE carries so it can program them as one batch -
       SanDisk cards in particular cut their end-of-write busy time with it.
       Best-effort: on any failure just proceed with the plain write. */
    if (!isread && count > 1 && !(dev->card_type & SD_TYPE_MMC)) {
        u32 ap[4];
        ap[0] = (u32)dev->rca << 16; ap[1] = ap[2] = ap[3] = 0;
        if (sd_cmd(regs, SC_APP_CMD, ap) == 0) {
            ap[0] = (u32)count & 0x7FFFFFUL; ap[1] = ap[2] = ap[3] = 0;
            sd_cmd(regs, SC_SET_WR_BLK_CNT, ap);
        }
    }
    param[0] = addr; param[1] = param[2] = param[3] = 0;
    ret = sd_cmd(regs, cmd, param);
    if (ret)
        return ret;
    while (count--) {
        ret = sd_waitw(&regs->irq_status, (u16)(cbit | SI_ERROR));
        if (ret < 0 || (ret & SI_ERROR))
            goto data_err;
        writew(&regs->irq_status, cbit);
        for (i = 0; i < SD_SECTOR_SIZE / 4; i++) {
            if (isread)
                *(u32 *)p = readl(&regs->data);
            else
                writel(&regs->data, *(u32 *)p);
            p += 4;
        }
    }
    ret = sd_waitw(&regs->irq_status, (u16)(SI_TRANS_DONE | SI_ERROR));
    if (ret < 0 || (ret & SI_ERROR))
        goto data_err;
    writew(&regs->irq_status, SI_TRANS_DONE);
    return 0;

data_err:
    /*
     * Data-phase error or timeout. Log it, then clear the latched status and
     * reset the CMD/DAT engines so the controller cannot sit forever in an
     * The caller reports a clean SRB error and Windows retries or fails the I/O.
     */
    DBG("o2sd: data err is="); DBGX((ULONG)readw(&regs->irq_status));
    DBG(" eis="); DBGX((ULONG)readw(&regs->error_irq_status)); DBG("\n");
    writew(&regs->error_irq_status, readw(&regs->error_irq_status));
    writew(&regs->irq_status, readw(&regs->irq_status));
    sd_reset(regs, SRF_CMD | SRF_DATA);
    return -1;
}

/* Turn on card power at the CAPS-reported voltage; return the OCR volt window. */
static int sd_set_power(struct sdhci_s *regs)
{
    u32 cap = readl(&regs->cap_lo);
    u32 volt;
    u8 vbits;
    if (cap & SD_CAPLO_V33)      { volt = 1UL << 20; vbits = SPC_V33; }
    else if (cap & SD_CAPLO_V30) { volt = 1UL << 18; vbits = SPC_V30; }
    else if (cap & SD_CAPLO_V18) { volt = 1UL << 7;  vbits = SPC_V18; }
    else return -1;
    writeb(&regs->power_control, 0);
    sd_mdelay(1);
    writeb(&regs->power_control, (u8)(vbits | SPC_POWER_ON));
    sd_mdelay(5);
    return (int)volt;
}

/*
 * O2 Micro vendor PLL-lock sequence (from Linux sdhci-pci-o2micro.c,
 * sdhci_o2_enable_internal_clock). MMIO register O2_PLL_DLL_WDT_CONTROL1 at
 * BAR0+0x1CC. After the divisor is programmed, the O2 PLL must be soft-reset,
 * forced active, and polled for lock - the generic SDHCI internal-clock-stable
 * poll does not lock this controller's PLL, and an unlocked PLL yields an
 * unstable SD clock => Command End Bit errors on every response. Nothing does
 * this at cold boot (coreboot does not touch the O2 - which is why SeaBIOS
 * cannot boot from SD until Linux or this driver has initialized the
 * controller once.
 * This driver runs it on every clock change. The register lives past the
 * 0xFF standard block but within the 4 KB BAR we mapped (base+0x1CC).
 */
#define O2_PLL_CTRL1      0x1CC
#define O2_PLL_SOFT_RESET 0x00001000UL   /* BIT12 */
#define O2_PLL_LOCK       0x00004000UL   /* BIT14 */
#define O2_PLL_FORCE      0x00040000UL   /* BIT18 */
static void o2_pll_lock(struct sdhci_s *regs)
{
    PULONG r = (PULONG)((u8 *)regs + O2_PLL_CTRL1);
    u32 v;
    unsigned long i;
    v = readl(r); v |= O2_PLL_SOFT_RESET; writel(r, v); sd_udelay(1);
    v &= ~O2_PLL_SOFT_RESET; writel(r, v);
    v |= O2_PLL_FORCE; writel(r, v);                 /* force PLL active */
    for (i = 0; i < 20000; i++) {                    /* poll lock, ~20 ms */
        if (readl(r) & O2_PLL_LOCK)
            break;
        sd_udelay(1);
    }
    DBG("o2sd: pll r1cc="); DBGX(readl(r));
    DBG(i < 20000 ? " LOCKED\n" : " NOLOCK\n");
    v = readl(r); v &= ~O2_PLL_FORCE; writel(r, v);  /* cancel force active */
}

/* Program the SD clock divider from the CAPS base clock. */
static int sd_set_frequency(struct sdhci_s *regs, u32 khz)
{
    u16 ver = readw(&regs->controller_version);
    u32 cap = readl(&regs->cap_lo);
    u32 base_freq = (cap >> SD_CAPLO_BASECLOCK_SHIFT) & SD_CAPLO_BASECLOCK_MASK;
    u32 divisor;
    u16 creg;
    int ret;
    if (!base_freq) {
        DBG("o2sd: base_freq=0 (cap="); DBGX(cap); DBG(")\n");
        return -1;
    }
    divisor = (base_freq * 1000 + khz - 1) / khz;    /* DIV_ROUND_UP */
    if ((ver & 0xff) <= 0x01) {
        /* SDHCI 1.0: divisor must be a power of two. */
        u32 d = 0;
        if (divisor > 1) { u32 x = divisor - 1; while (x) { x >>= 1; d++; } divisor = 1UL << d; }
        else divisor = 0;
        creg = (u16)((divisor & SCC_SDCLK_MASK) << SCC_SDCLK_SHIFT);
    } else if (divisor <= 1) {
        /* SDHCI 2.0+: N=0 selects base-clock passthrough (target >= base).
           Without this, a 50 MHz request on a 50 MHz base clock rounds to
           N=1 = base/2 = 25 MHz, silently halving High-Speed throughput. */
        creg = 0;
    } else {
        divisor = (divisor + 1) / 2;
        creg = (u16)((divisor & SCC_SDCLK_MASK) << SCC_SDCLK_SHIFT);
        creg |= (u16)((divisor & SCC_SDCLK_HI_MASK) >> SCC_SDCLK_HI_RSHIFT);
    }
    writew(&regs->clock_control, 0);
    writew(&regs->clock_control, (u16)(creg | SCC_INTERNAL_ENABLE));
    ret = sd_waitw(&regs->clock_control, SCC_STABLE);
    if (ret < 0) {
        DBG("o2sd: clock not stable (cc="); DBGX(readw(&regs->clock_control)); DBG(")\n");
        return ret;
    }
    o2_pll_lock(regs);          /* O2 vendor PLL lock (the End Bit Error fix) */
    writew(&regs->clock_control, (u16)(creg | SCC_INTERNAL_ENABLE | SCC_CLOCK_ENABLE));
    return 0;
}

/* Decode capacity (in 512-byte blocks) from the 16-byte CSD. */
static int sd_get_capacity(struct sd_dev *dev, u8 *csd)
{
    u16 C_SIZE = (u16)((csd[6] >> 6) | (csd[7] << 2) | ((csd[8] & 0x03) << 10));
    u8  C_SIZE_MULT = (u8)((csd[4] >> 7) | ((csd[5] & 0x03) << 1));
    u8  READ_BL_LEN = (u8)(csd[9] & 0x0f);
    u8  CSD_STRUCTURE = (u8)(csd[14] >> 6);
    u32 count = (u32)(C_SIZE + 1) << (C_SIZE_MULT + 2 + READ_BL_LEN - 9);
    if ((dev->card_type & SD_TYPE_MMC) && CSD_STRUCTURE >= 2) {
        u8 ext[512];
        if (sd_cmd_data(dev, SC_SEND_EXT_CSD, 0, ext, 1))
            return -1;
        count = *(u32 *)&ext[212];
    } else if (!(dev->card_type & SD_TYPE_MMC) && CSD_STRUCTURE >= 1) {
        u32 C_SIZE2 = (u32)csd[5] | ((u32)csd[6] << 8) | (((u32)csd[7] & 0x3f) << 16);
        count = (C_SIZE2 + 1) << (19 - 9);
    }
    dev->sectors = count;
    return 0;
}

/*
 * CMD6 SWITCH_FUNC. Reads the 64-byte function-status block into status[].
 * mode 0 = check (query support), mode 1 = set (commit the switch). Only the
 * access-mode group (group 1) is driven; the other five groups are left at
 * 0xF ("no change"). PIO single-block read of 64 bytes. Returns 0 on success.
 */
static int sd_switch(struct sd_dev *dev, int mode, int group1, u8 *status)
{
    struct sdhci_s *regs = (struct sdhci_s *)dev->base;
    u32 param[4];
    int ret, i;

    writew(&regs->block_size, 64);
    writew(&regs->block_count, 1);
    writew(&regs->transfer_mode, ST_READ);
    param[0] = ((u32)(mode ? 1 : 0) << 31) | 0x00FFFFF0UL | (u32)(group1 & 0x0F);
    param[1] = param[2] = param[3] = 0;
    ret = sd_cmd(regs, SC_SWITCH_FUNC, param);
    if (ret)
        return ret;
    ret = sd_waitw(&regs->irq_status, SI_READ_READY);
    if (ret < 0)
        return ret;
    writew(&regs->irq_status, SI_READ_READY);
    for (i = 0; i < 64 / 4; i++)
        ((u32 *)status)[i] = readl(&regs->data);
    ret = sd_waitw(&regs->irq_status, SI_TRANS_DONE);
    if (ret < 0)
        return ret;
    writew(&regs->irq_status, SI_TRANS_DONE);
    return 0;
}

/*
 * Negotiate SD High-Speed (50 MHz) mode. Returns 0 if the card is now in HS
 * and the caller should clock at 50 MHz; non-zero to stay at the default
 * 25 MHz. Best-effort: any failure leaves the card usable at default speed.
 *
 * Status-block bit layout (received MSB-first, so status[0] = bits 511:504):
 *   status[13] bit 1  = group 1 supports function 1 (High Speed)
 *   status[16] low nib = group 1 function selected after a mode-1 switch
 * (Same offsets Linux mmc_sd_switch / SeaBIOS use.)
 */
static int sd_try_highspeed(struct sd_dev *dev)
{
    struct sdhci_s *regs = (struct sdhci_s *)dev->base;
    u8 status[64];

    /* mode 0: is High Speed (group 1, function 1) supported? */
    if (sd_switch(dev, 0, 1, status)) {
        DBG("o2sd: HS check fail\n");
        return -1;
    }
    if (!(status[13] & 0x02)) {
        DBG("o2sd: HS unsupported\n");
        return -1;
    }
    /* mode 1: commit the switch to High Speed. */
    if (sd_switch(dev, 1, 1, status)) {
        DBG("o2sd: HS switch fail\n");
        return -1;
    }
    if ((status[16] & 0x0f) != 1) {
        DBG("o2sd: HS switch rejected s16="); DBGX((ULONG)status[16]); DBG("\n");
        return -1;
    }
    /* Controller: enable High-Speed timing (Host Control bit 2). */
    writeb(&regs->host_control, (u8)(readb(&regs->host_control) | 0x04));
    DBG("o2sd: HS mode\n");
    return 0;
}

/* ---------- public API ---------- */

int sd_controller_setup(struct sd_dev *dev, void *bar0)
{
    struct sdhci_s *regs = (struct sdhci_s *)bar0;
    dev->base = bar0;
    dev->card_type = 0;
    dev->sectors = 0;
    dev->present = 0;
    sd_reset(regs, SRF_ALL);
    /* SDHCI 3.0 defensive: clear Host Control 2 Preset Value Enable (bit 15)
       so the controller uses our programmed divisor, not preset registers. */
    writew(&regs->host_control2, (u16)(readw(&regs->host_control2) & ~0x8000));
    writew(&regs->irq_signal, 0);
    writew(&regs->irq_enable, 0x01ff);
    writew(&regs->irq_status, readw(&regs->irq_status));
    writew(&regs->error_signal, 0);
    writew(&regs->error_irq_enable, 0x01ff);
    writew(&regs->error_irq_status, readw(&regs->error_irq_status));
    writeb(&regs->timeout_control, 0x0e);          /* max timeout */
    if (sd_set_power(regs) < 0)
        return -1;
    return 0;
}

int sd_card_present(struct sd_dev *dev)
{
    struct sdhci_s *regs = (struct sdhci_s *)dev->base;
    return (readl(&regs->present_state) & SP_CARD_INSERTED) ? 1 : 0;
}

void sd_card_forget(struct sd_dev *dev)
{
    dev->present = 0;
    dev->card_type = 0;
    dev->sectors = 0;
}

int sd_card_init(struct sd_dev *dev)
{
    struct sdhci_s *regs = (struct sdhci_s *)dev->base;
    u32 param[4], hcs, vrange;
    u8 cid[16], csd[16];
    u16 rca;
    int volt, i, ret;

    dev->card_type = 0;
    dev->present = 0;

    DBG("o2sd: cap="); DBGX(readl(&regs->cap_lo));
    DBG(" ver="); DBGX(readw(&regs->controller_version));
    DBG(" ps="); DBGX(readl(&regs->present_state)); DBG("\n");
    DBG("o2sd: caphi="); DBGX(readl(&regs->cap_hi));
    DBG(" hc2="); DBGX((ULONG)readw(&regs->host_control2));
    DBG(" hc="); DBGX((ULONG)readb(&regs->host_control)); DBG("\n");

    volt = sd_set_power(regs);
    if (volt < 0) { DBG("o2sd: setpower fail\n"); return -1; }
    if (sd_set_frequency(regs, 400)) {             /* init clock 400 kHz */
        DBG("o2sd: setfreq400 fail\n"); return -1;
    }
    sd_mdelay(1);
    DBG("o2sd: cc="); DBGX((ULONG)readw(&regs->clock_control)); DBG("\n");

    /* CMD0 - go idle */
    param[0] = param[1] = param[2] = param[3] = 0;
    if (sd_cmd(regs, SC_GO_IDLE_STATE, param)) {
        DBG("o2sd: CMD0 fail\n"); return -1;
    }

    /* CMD8 - voltage/HCS probe */
    hcs = 0;
    vrange = ((u32)volt >= (1UL << 15) ? 0x100 : 0x200) | 0xaa;
    param[0] = vrange; param[1] = param[2] = param[3] = 0;
    ret = sd_cmd(regs, SC_SEND_IF_COND, param);
    DBG("o2sd: CMD8 ret="); DBGX((ULONG)ret); DBG(" r="); DBGX(param[0]); DBG("\n");
    if (!ret && param[0] == vrange)
        hcs = (1UL << 30);

    /* ACMD41 probe - SD vs MMC */
    param[0] = 0; param[1] = param[2] = param[3] = 0;
    ret = sd_cmd_app(regs, SC_APP_SEND_OP_COND, param);
    if (ret) {
        DBG("o2sd: ACMD41 probe fail -> try MMC\n");
        param[0] = 0; param[1] = param[2] = param[3] = 0;
        if (sd_cmd(regs, SC_SEND_OP_COND, param)) { /* try MMC */
            DBG("o2sd: CMD1(MMC) fail\n"); return -1;
        }
        dev->card_type |= SD_TYPE_MMC;
        hcs = (1UL << 30);
    }

    /* Power-up poll (ACMD41 / CMD1) until the card leaves busy. */
    for (i = 0; i < SD_POWERUP_TRIES; i++) {
        param[0] = hcs | (u32)volt; param[1] = param[2] = param[3] = 0;
        if (dev->card_type & SD_TYPE_MMC)
            ret = sd_cmd(regs, SC_SEND_OP_COND, param);
        else
            ret = sd_cmd_app(regs, SC_APP_SEND_OP_COND, param);
        if (ret) { DBG("o2sd: powerup cmd fail i="); DBGX((ULONG)i); DBG("\n"); return -1; }
        if (param[0] & SR_OCR_NOTBUSY)
            break;
        sd_mdelay(5);
    }
    if (i >= SD_POWERUP_TRIES) {
        DBG("o2sd: powerup timeout ocr="); DBGX(param[0]); DBG("\n"); return -1;
    }
    if (param[0] & SR_OCR_CCS)
        dev->card_type |= SD_TYPE_HIGHCAPACITY;

    /* CMD2 - all send CID */
    param[0] = 0; param[1] = param[2] = param[3] = 0;
    if (sd_cmd(regs, SC_ALL_SEND_CID, param)) { DBG("o2sd: CMD2 fail\n"); return -1; }
    for (i = 0; i < 16; i++)
        cid[i] = ((u8 *)param)[i];

    /* CMD3 - get/set RCA */
    param[0] = (dev->card_type & SD_TYPE_MMC) ? (0x0001UL << 16) : 0;
    param[1] = param[2] = param[3] = 0;
    if (sd_cmd(regs, SC_SEND_RELATIVE_ADDR, param)) { DBG("o2sd: CMD3 fail\n"); return -1; }
    rca = (u16)((dev->card_type & SD_TYPE_MMC) ? 0x0001 : (param[0] >> 16));
    dev->rca = rca;                          /* for post-init ACMDs (ACMD23) */

    /* CMD9 - get CSD */
    param[0] = (u32)rca << 16; param[1] = param[2] = param[3] = 0;
    if (sd_cmd(regs, SC_SEND_CSD, param)) { DBG("o2sd: CMD9 fail\n"); return -1; }
    for (i = 0; i < 16; i++)
        csd[i] = ((u8 *)param)[i];

    /* CMD7 - select card */
    param[0] = (u32)rca << 16; param[1] = param[2] = param[3] = 0;
    if (sd_cmd(regs, SC_SELECT_DESELECT_CARD, param)) { DBG("o2sd: CMD7 fail\n"); return -1; }

    /* ACMD6 - switch to 4-bit bus (SD only): card side first, then controller.
       ~4x the transfer rate vs 1-bit. Best-effort: on any failure stay 1-bit. */
    if (!(dev->card_type & SD_TYPE_MMC)) {
        param[0] = (u32)rca << 16; param[1] = param[2] = param[3] = 0;
        if (sd_cmd(regs, SC_APP_CMD, param) == 0) {
            param[0] = 2; param[1] = param[2] = param[3] = 0;      /* 10b = 4-bit */
            if (sd_cmd(regs, SC_SET_BUS_WIDTH, param) == 0) {
                writeb(&regs->host_control,
                       (u8)(readb(&regs->host_control) | 0x02));   /* HC1 DTW = 4-bit */
                DBG("o2sd: 4-bit bus\n");
            }
        }
    }

    /* Negotiate the transfer clock: try SD High Speed (50 MHz), else default
       25 MHz. MMC keeps 25 MHz (its HS switch is a different, EXT_CSD path). */
    {
        u32 clk = 25000;
        if (!(dev->card_type & SD_TYPE_MMC) && sd_try_highspeed(dev) == 0)
            clk = 50000;
        if (sd_set_frequency(regs, clk)) { DBG("o2sd: setfreq fail\n"); return -1; }
        DBG("o2sd: transfer clk khz="); DBGX(clk); DBG("\n");
    }
    if (sd_get_capacity(dev, csd)) { DBG("o2sd: capacity fail\n"); return -1; }
    DBG("o2sd: card sectors="); DBGX(dev->sectors); DBG(" type="); DBGX((ULONG)dev->card_type); DBG("\n");

    (void)cid;
    dev->present = 1;
    return 0;
}

int sd_read_blocks(struct sd_dev *dev, unsigned long lba, void *buf, unsigned count)
{
    int cmd = (count > 1) ? SC_READ_MULTIPLE : SC_READ_SINGLE;
    return sd_cmd_data(dev, cmd, (u32)lba, buf, (int)count);
}

int sd_write_blocks(struct sd_dev *dev, unsigned long lba, void *buf, unsigned count)
{
    int cmd = (count > 1) ? SC_WRITE_MULTIPLE : SC_WRITE_SINGLE;
    return sd_cmd_data(dev, cmd, (u32)lba, buf, (int)count);
}

/* Cut SD bus power. See sd_core.h - part of the hot-insert power-cycle fix. */
void sd_power_off(struct sd_dev *dev)
{
    struct sdhci_s *regs = (struct sdhci_s *)dev->base;
    writeb(&regs->power_control, 0);
}

/* transfer_mode / irq_status bits used only by the SDMA path */
#define ST_DMA     (1 << 0)
#define SI_DMA_INT (1 << 3)

/* latched card-detect events (irq_status; latch regardless of polling) */
#define SI_CARD_INSERT (1 << 6)
#define SI_CARD_REMOVE (1 << 7)

/*
 * Has a card insertion/removal been LATCHED since the last call? The SDHCI
 * records these in irq_status even when nobody is watching, so a fast swap
 * (remove + insert between two TUR polls, present flag unchanged) is still
 * caught. Clears the latch. Returns the latched bits (nonzero = event).
 */
int sd_media_event(struct sd_dev *dev)
{
    struct sdhci_s *regs = (struct sdhci_s *)dev->base;
    u16 st = (u16)(readw(&regs->irq_status) & (SI_CARD_INSERT | SI_CARD_REMOVE));
    if (st)
        writew(&regs->irq_status, st);
    return st;
}

/*
 * SDMA block transfer through a caller-provided physically contiguous bounce
 * buffer, POLLED to completion - the interrupt line stays dead (INTx disabled),
 * we spin on irq_status like every other path in this driver. This removes
 * both PIO ceilings: reads no longer pay a non-posted MMIO round trip per
 * 32-bit word (~10 MB/s cap), and writes no longer pay the per-block
 * WRITE_READY handshake. Host Control DMA-select bits 4:3 stay 00 = SDMA.
 * The bounce must be 64 KB-aligned so a <=64 KB transfer never crosses the
 * 512 KB SDMA boundary (block_size bits 14:12 = 111) - no mid-transfer DMA
 * interrupts to service; the resume path below is defensive only.
 */
int sd_dma_start(struct sd_dev *dev, unsigned long lba, unsigned long phys,
                 unsigned count, int iswrite)
{
    struct sdhci_s *regs = (struct sdhci_s *)dev->base;
    int cmd = iswrite ? ((count > 1) ? SC_WRITE_MULTIPLE : SC_WRITE_SINGLE)
                      : ((count > 1) ? SC_READ_MULTIPLE  : SC_READ_SINGLE);
    u32 addr, param[4];

    /* ACMD23 pre-write hint (SD only, best-effort) */
    if (iswrite && count > 1 && !(dev->card_type & SD_TYPE_MMC)) {
        u32 ap[4];
        ap[0] = (u32)dev->rca << 16; ap[1] = ap[2] = ap[3] = 0;
        if (sd_cmd(regs, SC_APP_CMD, ap) == 0) {
            ap[0] = (u32)count & 0x7FFFFFUL; ap[1] = ap[2] = ap[3] = 0;
            sd_cmd(regs, SC_SET_WR_BLK_CNT, ap);
        }
    }

    writel(&regs->sdma_addr, (u32)phys);
    writew(&regs->block_size, (u16)(SD_SECTOR_SIZE | (7 << 12)));
    writew(&regs->block_count, (u16)count);
    writew(&regs->transfer_mode,
           (u16)(ST_DMA
                 | (count > 1 ? (ST_MULTIPLE | ST_AUTO_CMD12 | ST_BLOCKCOUNT) : 0)
                 | (iswrite ? 0 : ST_READ)));
    addr = (dev->card_type & SD_TYPE_HIGHCAPACITY)
           ? (u32)lba : (u32)lba * SD_SECTOR_SIZE;
    param[0] = addr; param[1] = param[2] = param[3] = 0;
    return sd_cmd(regs, cmd, param);
    /* The controller now runs the whole transfer by itself; the CPU is free
       until sd_dma_poll() reports completion. */
}

int sd_dma_poll(struct sd_dev *dev)
{
    struct sdhci_s *regs = (struct sdhci_s *)dev->base;
    u16 st = readw(&regs->irq_status);

    if (st & SI_ERROR) {
        DBG("o2sd: dma err is="); DBGX((ULONG)st);
        DBG(" eis="); DBGX((ULONG)readw(&regs->error_irq_status)); DBG("\n");
        writew(&regs->error_irq_status, readw(&regs->error_irq_status));
        writew(&regs->irq_status, readw(&regs->irq_status));
        sd_reset(regs, SRF_CMD | SRF_DATA);
        return -1;
    }
    if (st & SI_DMA_INT) {
        /* SDMA boundary pause - defensive resume (aligned bounces never hit
           it; see sd_dma_start header comment). */
        writew(&regs->irq_status, SI_DMA_INT);
        writel(&regs->sdma_addr, readl(&regs->sdma_addr));
    }
    if (st & SI_TRANS_DONE) {
        /* TRANS_DONE asserts only after the card's write busy ends, so a
           following command never collides with a busy DAT line. */
        writew(&regs->irq_status, SI_TRANS_DONE);
        return 1;
    }
    return 0;
}

int sd_dma_rw(struct sd_dev *dev, unsigned long lba, unsigned long phys,
              unsigned count, int iswrite)
{
    unsigned long i;
    int r = sd_dma_start(dev, lba, phys, count, iswrite);
    if (r)
        return r;
    for (i = 0; i < SD_PIO_TIMEOUT_US * 4UL; i++) {    /* generous for 64 KB */
        r = sd_dma_poll(dev);
        if (r < 0)
            return -1;
        if (r > 0)
            return 0;
    }
    DBG("o2sd: dma timeout\n");
    sd_reset((struct sdhci_s *)dev->base, SRF_CMD | SRF_DATA);
    return -1;
}
