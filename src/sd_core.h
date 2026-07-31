/*
 * sd_core.h - SDHCI + SD-card protocol core (OS-agnostic).
 *
 * Ported from SeaBIOS src/hw/sdcard.c (Kevin O'Connor, LGPLv3).
 * This header exposes only the block-device API the SCSI miniport
 * needs; the SDHCI register layout and the SD command state machine are
 * private to sd_core.c.
 *
 * No interrupts anywhere: commands are polled; data moves by SDMA through a
 * caller-provided physically contiguous bounce with polled completion (fast
 * path) or by polled PIO on the data FIFO (fallback). Register access goes
 * through the ScsiPort*Register accessors on the BAR0 base that HwFindAdapter
 * mapped via the VMM _MapPhysToLinear service.
 */
#ifndef O2SD_SD_CORE_H
#define O2SD_SD_CORE_H

/* Fixed-width types matching the SeaBIOS source. */
typedef unsigned char  u8;
typedef unsigned short u16;
typedef unsigned long  u32;   /* 32-bit on Win9x/x86 */

#define SD_SECTOR_SIZE 512

/* Card-type flags (sd_dev.card_type). */
#define SD_TYPE_MMC          (1 << 0)
#define SD_TYPE_HIGHCAPACITY (1 << 1)   /* SDHC/SDXC: addressing is in blocks */

/*
 * Per-card context. `base` is the BAR0 linear address the miniport mapped
 * with _MapPhysToLinear; sd_core casts it to its private SDHCI register map.
 * `present`/`sectors` are valid only after a successful sd_card_init().
 */
struct sd_dev {
    void         *base;       /* mapped BAR0 (SDHCI registers) */
    int           card_type;  /* SD_TYPE_* bitmask */
    unsigned long sectors;    /* capacity in 512-byte blocks */
    int           present;    /* 1 once a card is initialized */
    unsigned short rca;       /* card's relative address (CMD55 addressing) */
};

/* Return codes: 0 == success, negative == failure. */

/*
 * Reset the SDHCI controller and apply power/voltage from its CAPS register.
 * Called from HwFindAdapter after mapping BAR0, and again as part of every
 * insert-time bring-up (the power-ON edge with a card present is what arms
 * the O2's CMD/DAT pull-ups). Does not require a card. Sets dev->base.
 * Returns 0 on success.
 */
int sd_controller_setup(struct sd_dev *dev, void *bar0);

/* Is a card physically inserted? (SDHCI present_state CARD_INSERTED bit.) */
int sd_card_present(struct sd_dev *dev);

/*
 * Run the SD init sequence on an inserted card (CMD0/CMD8/ACMD41/CMD2/CMD3/
 * CMD9/CMD7), decode the CSD, and fill dev->sectors/card_type/present.
 * Call when a card is detected (at HwFindAdapter, or on the TEST UNIT READY
 * that first sees an insertion). Returns 0 on success.
 */
int sd_card_init(struct sd_dev *dev);

/* Mark the card gone (on removal) so the next access re-inits. */
void sd_card_forget(struct sd_dev *dev);

/*
 * Block read/write, polled PIO on the data FIFO - the fallback path when the
 * DMA bounce allocation failed (the fast path is sd_dma_* below). `buf` is
 * the SRB DataBuffer virtual address; `count` a 512-byte block count.
 * Returns 0 on success, negative on error.
 */
int sd_read_blocks(struct sd_dev *dev, unsigned long lba, void *buf, unsigned count);
int sd_write_blocks(struct sd_dev *dev, unsigned long lba, void *buf, unsigned count);

/*
 * Cut SD bus power (SDHCI power_control = 0). Used by the insert path: the
 * O2 only arms its CMD/DAT pull-ups on a bus-power-ON edge with a card
 * present, so a hot insert needs a real OFF (long enough to discharge),
 * then sd_controller_setup's power-on with the card in the slot.
 */
void sd_power_off(struct sd_dev *dev);

/*
 * SDMA block transfer through a physically contiguous, 64 KB-aligned bounce
 * buffer at physical address `phys` (up to 128 blocks / 64 KB), no interrupts.
 *
 * sd_dma_start() issues the command and returns immediately - the controller
 * runs the whole transfer with zero CPU involvement. sd_dma_poll() is a
 * non-blocking completion check: 1 = done, 0 = still running, -1 = error
 * (CMD/DAT engines reset, status cleared). sd_dma_rw() = start + spin until
 * done, for callers that need the data synchronously (reads, drains).
 */
int sd_dma_start(struct sd_dev *dev, unsigned long lba, unsigned long phys,
                 unsigned count, int iswrite);
int sd_dma_poll(struct sd_dev *dev);
int sd_dma_rw(struct sd_dev *dev, unsigned long lba, unsigned long phys,
              unsigned count, int iswrite);

/*
 * Nonzero if a card insertion/removal was LATCHED by the SDHCI since the
 * last call (clears the latch). Catches fast swaps that happen between two
 * presence polls, where the present flag never visibly changed.
 */
int sd_media_event(struct sd_dev *dev);

#endif /* O2SD_SD_CORE_H */
