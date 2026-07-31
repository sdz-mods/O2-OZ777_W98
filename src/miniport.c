/*
 * miniport.c - NT SCSI miniport for the O2 Micro OZ777 SD reader on Windows 98.
 *
 * Presents the SD card as a removable SCSI disk (INQUIRY type 0, RMB=1).
 * No IRQ support, commands are polled, data moves by SDMA through
 * 64 KB-aligned bounce buffers with polled completion. Writes go through
 * a 64 KB write-behind coalescer, when the pipeline saturates, the SRB is
 * parked and resumed from the miniport timer so the CPU is never burned
 * in a ring-0 spin. A pure polled-PIO path remains as fallback if the
 * bounce allocation fails. Built with the Win2000 DDK + VC6, shipped as
 * o2sd98.mpd and hosted by Win98's SCSIPORT.PDR under IOS.
 *
 * LGPLv3.
 */
#include <miniport.h>
#include <scsi.h>

#include "sd_core.h"
#include "debug.h"

/* Per-adapter state (SCSIPORT device extension). */
typedef struct {
    struct sd_dev dev;
    UCHAR  sense_key, asc, ascq;   /* last sense for REQUEST SENSE */
    int    media_changed;          /* pending UNIT ATTENTION on next TUR */

    /*
     * SDMA + write-coalescing. Sequential small writes are accumulated in a
     * physically contiguous bounce (uncached extension) and flushed as ONE
     * multi-block SDMA write when the run breaks, the buffer fills, a
     * flush-class request arrives, or the idle timer fires. Reads DMA into
     * their own bounce. Write bounces are 256 KB when the big allocation
     * succeeds (one CMD25 of 512 blocks amortizes the per-operation cost -
     * command setup, ACMD23, the card's ~0.6 ms end-of-write busy - 4x
     * better than 64 KB ops), else 64 KB; wc_cap holds the capacity in
     * blocks. dma_ok=0 -> legacy PIO path (all allocations failed).
     */
    int    dma_ok;
    PUCHAR wbufA, wbufB;          /* ping-pong write bounces (naturally aligned) */
    ULONG  wpaA, wpaB;            /* their physical addresses */
    ULONG  wc_cap;                /* write bounce capacity in 512-byte blocks */
    PUCHAR rbuf;                  /* 64 KB read bounce (64K-aligned) */
    ULONG  rpa;                   /* its physical address */
    int    wfill;                 /* which write bounce is accumulating (0=A) */
    ULONG  wc_lba;                /* dirty run: start LBA */
    ULONG  wc_cnt;                /* dirty run: blocks accumulated */
    int    wc_dirty;              /* a run is pending flush */
    int    wc_active;             /* writes appended since last timer tick */
    int    fl_active;             /* a flush DMA is in flight (async) */
    ULONG  fl_lba, fl_cnt;        /* its LBA range, for read-overlap checks */
    PSCSI_REQUEST_BLOCK pend_srb; /* SRB parked until the engine frees (no spin) */
    int    tick_ok;               /* RequestTimerCall proven to fire; parking
                                     is only allowed once this is set, else a
                                     parked SRB could hang forever */
} HW_DEVICE_EXTENSION, *PHW_DEVICE_EXTENSION;

/* ---- SCSI opcodes / status we handle (avoid header-name drift) ---- */
#define OP_TEST_UNIT_READY 0x00
#define OP_REQUEST_SENSE   0x03
#define OP_INQUIRY         0x12
#define OP_MODE_SENSE      0x1A
#define OP_START_STOP      0x1B
#define OP_READ_CAPACITY   0x25
#define OP_READ_10         0x28
#define OP_WRITE_10        0x2A
#define OP_VERIFY_10       0x2F
#define OP_SYNC_CACHE      0x35
/* Sense keys */
#define SK_NOT_READY       0x02
#define SK_MEDIUM_ERROR    0x03
#define SK_ILLEGAL_REQUEST 0x05
#define SK_UNIT_ATTENTION  0x06
/* ASC/ASCQ */
#define ASC_NO_MEDIA       0x3A   /* medium not present (ascq 00) */
#define ASC_MEDIA_CHANGED  0x28   /* not-ready-to-ready, medium may have changed */
#define ASC_INVALID_CDB    0x24

/* Local zero-fill: the Win2000 DDK does not export ScsiPortZeroMemory, and we
 * link /nodefaultlib so memset() is unavailable. */
static void zmem(void *p, ULONG n)
{
    UCHAR *b = (UCHAR *)p;
    while (n--) *b++ = 0;
}

/* Forward decls (definitions live near DriverEntry with the raw-PCI helpers). */
static ULONG pci_cfg_read32(ULONG bus, ULONG dev, ULONG fn, ULONG off);
static int   pci_find_dev(ULONG *pbus, ULONG *pdev);
static ULONG pci_find_bar0(void);
static ULONG MapPhysToLinear(ULONG PhysAddr, ULONG nBytes);
static void  o2_vendor_init(void);
static void  o2_intx_disable(void);

static void set_sense(PHW_DEVICE_EXTENSION ext, PSCSI_REQUEST_BLOCK srb,
                      UCHAR key, UCHAR asc, UCHAR ascq)
{
    ext->sense_key = key; ext->asc = asc; ext->ascq = ascq;
    srb->ScsiStatus = SCSISTAT_CHECK_CONDITION;
    srb->SrbStatus  = SRB_STATUS_ERROR;
    if (srb->SenseInfoBuffer && srb->SenseInfoBufferLength >= 14
        && !(srb->SrbFlags & SRB_FLAGS_DISABLE_AUTOSENSE)) {
        PUCHAR s = (PUCHAR)srb->SenseInfoBuffer;
        zmem(s, srb->SenseInfoBufferLength);
        s[0] = 0x70;          /* current error, fixed format */
        s[2] = key;
        s[7] = 6;             /* additional sense length */
        s[12] = asc;
        s[13] = ascq;
        srb->SrbStatus |= SRB_STATUS_AUTOSENSE_VALID;
    }
}

/*
 * Async write-flush machinery. Start the flush and return; completion is
 * picked up non-blockingly on the next request or timer tick.
 * Double-buffered: while bounce A is in flight, appends fill bounce B,
 * so a spin only ever happens for the remainder of a previous flush
 * when the pipeline outruns the card.
 */

/* Bounded wait for the in-flight flush to finish (rare; pipeline stall). */
static void wc_wait(PHW_DEVICE_EXTENSION ext)
{
    ULONG i;
    int r;
    if (!ext->fl_active)
        return;
    for (i = 0; i < 8000000UL; i++) {
        r = sd_dma_poll(&ext->dev);
        if (r != 0) {
            if (r < 0) { DBG("o2sd: flush err lba="); DBGX(ext->fl_lba); DBG("\n"); }
            ext->fl_active = 0;
            return;
        }
    }
    DBG("o2sd: flush timeout\n");
    ext->fl_active = 0;
}

/* Non-blocking completion check; call often, costs one register read. */
static void wc_poll(PHW_DEVICE_EXTENSION ext)
{
    int r;
    if (!ext->fl_active)
        return;
    r = sd_dma_poll(&ext->dev);
    if (r != 0) {
        if (r < 0) { DBG("o2sd: flush err lba="); DBGX(ext->fl_lba); DBG("\n"); }
        ext->fl_active = 0;
    }
}

/*
 * Kick the accumulated run to the card without waiting, then swap the fill
 * bounce so appends continue immediately. The SRBs behind the run were
 * already completed SUCCESS (write-behind), so errors can only be logged
 * (wc_wait/wc_poll do that when they harvest completion).
 */
static void wc_flush_start(PHW_DEVICE_EXTENSION ext)
{
    if (!ext->wc_dirty)
        return;
    wc_wait(ext);            /* the controller runs one transfer at a time */
    ext->fl_lba = ext->wc_lba;
    ext->fl_cnt = ext->wc_cnt;
    ext->wc_dirty = 0;
    if (sd_dma_start(&ext->dev, ext->fl_lba,
                     ext->wfill ? ext->wpaB : ext->wpaA, ext->fl_cnt, 1) == 0)
        ext->fl_active = 1;
    else
        DBG("o2sd: flush start err\n");
    ext->wfill ^= 1;         /* new appends land in the other bounce */
}

/* Full drain: everything accumulated AND in flight is on the card after. */
static void wc_drain(PHW_DEVICE_EXTENSION ext)
{
    wc_flush_start(ext);
    wc_wait(ext);
}

static UCHAR execute_scsi(PHW_DEVICE_EXTENSION ext, PSCSI_REQUEST_BLOCK srb);

/*
 * Timer: harvest a finished flush; resume a parked SRB once the engine is
 * free (this is what keeps the CPU out of ring-0 spins under saturation -
 * the writer blocks in the scheduler, the GUI runs, and we finish its SRB
 * from here); idle-flush a run that stopped growing. Runs synchronized with
 * HwStartIo, so no locking. Cadence adapts: 1 ms while a flush is in flight
 * or an SRB is parked, 250 ms when idle.
 */
static VOID O2SdTick(PVOID DeviceExtension)
{
    PHW_DEVICE_EXTENSION ext = (PHW_DEVICE_EXTENSION)DeviceExtension;
    if (!ext->tick_ok) { ext->tick_ok = 1; DBG("o2sd: timer alive\n"); }
    wc_poll(ext);
    if (ext->pend_srb != NULL && !ext->fl_active) {
        PSCSI_REQUEST_BLOCK srb = ext->pend_srb;
        UCHAR st = execute_scsi(ext, srb);
        if (st != 0xFC) {                /* completed (or failed) for real */
            ext->pend_srb = NULL;
            srb->SrbStatus = st;
            ScsiPortNotification(RequestComplete, DeviceExtension, srb);
            ScsiPortNotification(NextRequest, DeviceExtension);
        }                                /* else: re-parked (e.g. read kicked
                                            an overlapping dirty run first) */
    }
    if (ext->wc_dirty && !ext->wc_active && !ext->fl_active
        && ext->pend_srb == NULL)
        wc_flush_start(ext);
    ext->wc_active = 0;
    ScsiPortNotification(RequestTimerCall, DeviceExtension, O2SdTick,
                         (ext->fl_active || ext->pend_srb) ? 1000 : 250000);
}

/* Re-scan card presence and fold insert/remove into media_changed / dev.present. */
static void poll_media(PHW_DEVICE_EXTENSION ext)
{
    int now;
    /* Fast-swap catch: the SDHCI latches insert/remove events even between
       presence polls. If anything was latched while we believed a card was
       present, it may be a different card now - discard any pending writes
       (they belong to the old card), forget, and fall through to the normal
       insert bring-up + unit attention so Windows drops its caches. */
    if (sd_media_event(&ext->dev) && ext->dev.present) {
        DBG("o2sd: media event latched - forcing re-detect\n");
        if (ext->wc_dirty || ext->fl_active)
            DBG("o2sd: (dirty write cache discarded - previous card)\n");
        ext->wc_dirty = 0;
        ext->fl_active = 0;
        sd_card_forget(&ext->dev);
        ext->media_changed = 1;
    }
    now = sd_card_present(&ext->dev);
    if (now && !ext->dev.present) {
        /* Hot-insert bring-up = a real SD bus power cycle with the card in
           the slot. The one signal that predicts init success across every
           build and scenario is the CMD/DAT idle level in present_state:
           lines HIGH (ps=01Fx0000) -> init works, lines LOW (000C/000F0000)
           -> every command dies with Command End Bit Error.
           The O2 arms those pull-ups on a bus-power-ON edge with a card
           present: boot-with-card gets that edge from sd_controller_setup,
           but on an empty boot the rail was powered into an empty slot and
           a later insertion never re-arms them - and sd_card_init's 1 ms
           off/on is too short to discharge the rail and re-fire the edge.
           So: power hard OFF, wait 250 ms, vendor init (Windows' own PnP resets
           wipe the O2 config), INTx off, then sd_controller_setup powers ON
           with the card present and card init runs.
           A fast card swap can miss the removal transition: any accumulated
           run belongs to the PREVIOUS card - discard, never write it here. */
        ext->wc_dirty = 0;
        ext->fl_active = 0;
        sd_power_off(&ext->dev);
        { int i; for (i = 0; i < 5000; i++) ScsiPortStallExecution(50); }  /* 250 ms */
        o2_vendor_init();
        o2_intx_disable();
        sd_controller_setup(&ext->dev, ext->dev.base);
        if (sd_card_init(&ext->dev) == 0) {
            ext->media_changed = 1;    /* freshly inserted -> UNIT ATTENTION */
            DBG("o2sd: card init ok, sectors="); DBGX(ext->dev.sectors); DBG("\n");
        } else {
            /* Known hardware corner: if the push-push slot held a PARTIALLY
               ejected card while the machine powered on, the O2 latches a
               garbage pad/card-detect state (CMD/DAT idle low -> End Bit
               Error on every command) that persists for the whole power
               session - full removal/reinsertion does not clear it and even
               Linux cannot recover it. Only a cold boot with the card fully
               seated or the slot truly empty fixes it. */
            DBG("o2sd: card init FAILED (half-seated card at power-on? cold boot with slot empty or card fully inserted)\n");
        }
    } else if (!now && ext->dev.present) {
        if (ext->wc_dirty || ext->fl_active) {   /* card gone - nothing to flush to */
            ext->wc_dirty = 0;
            ext->fl_active = 0;
            DBG("o2sd: card removed with dirty write cache - data lost\n");
        }
        sd_card_forget(&ext->dev);
        ext->media_changed = 1;        /* removal */
        DBG("o2sd: card removed\n");
    }
}

static UCHAR do_inquiry(PSCSI_REQUEST_BLOCK srb)
{
    PUCHAR b = (PUCHAR)srb->DataBuffer;
    ULONG len = srb->DataTransferLength;
    UCHAR tmp[36];
    ULONG i;
    zmem(tmp, sizeof(tmp));
    tmp[0] = 0x00;            /* direct-access device */
    tmp[1] = 0x80;            /* RMB = 1 (removable) */
    tmp[2] = 0x02;            /* SCSI-2 */
    tmp[3] = 0x02;            /* response data format */
    tmp[4] = 31;             /* additional length */
    ScsiPortMoveMemory(&tmp[8],  "SDZ     ", 8);
    ScsiPortMoveMemory(&tmp[16], "O2 OZ777 SD Card", 16);
    ScsiPortMoveMemory(&tmp[32], "0.1 ", 4);
    if (len > sizeof(tmp)) len = sizeof(tmp);
    for (i = 0; i < len; i++) b[i] = tmp[i];
    srb->DataTransferLength = len;
    return SRB_STATUS_SUCCESS;
}

static UCHAR do_read_capacity(PHW_DEVICE_EXTENSION ext, PSCSI_REQUEST_BLOCK srb)
{
    PUCHAR b = (PUCHAR)srb->DataBuffer;
    ULONG last;
    if (!ext->dev.present)
        return 0xFF;                     /* caller sets NOT READY sense */
    if (srb->DataTransferLength < 8)
        return SRB_STATUS_DATA_OVERRUN;
    last = (ULONG)ext->dev.sectors - 1;  /* last LBA, big-endian */
    b[0] = (UCHAR)(last >> 24); b[1] = (UCHAR)(last >> 16);
    b[2] = (UCHAR)(last >> 8);  b[3] = (UCHAR)last;
    b[4] = 0; b[5] = 0; b[6] = (UCHAR)(SD_SECTOR_SIZE >> 8); b[7] = 0; /* 512 */
    srb->DataTransferLength = 8;
    return SRB_STATUS_SUCCESS;
}

static UCHAR do_rw(PHW_DEVICE_EXTENSION ext, PSCSI_REQUEST_BLOCK srb, int iswrite)
{
    PUCHAR cdb = srb->Cdb;
    ULONG lba = ((ULONG)cdb[2] << 24) | ((ULONG)cdb[3] << 16)
              | ((ULONG)cdb[4] << 8)  | (ULONG)cdb[5];
    ULONG count = ((ULONG)cdb[7] << 8) | (ULONG)cdb[8];
    int rc;
    if (!ext->dev.present)
        return 0xFF;                     /* NOT READY */
    if (count == 0) { srb->DataTransferLength = 0; return SRB_STATUS_SUCCESS; }
    if (lba + count > ext->dev.sectors)
        return 0xFE;                     /* LBA out of range -> ILLEGAL_REQUEST */

    /* Swap guard: if a card removal/insertion was latched since the last
       poll, this I/O may target a different card than Windows thinks.
       Discard the stale run (old card's data), force re-detection, and
       fail not ready - the following TUR re-inits and raises UNIT
       ATTENTION so caches are dropped. Never write across a swap. */
    if (sd_media_event(&ext->dev)) {
        DBG("o2sd: media event during I/O - forcing re-detect\n");
        ext->wc_dirty = 0;
        ext->fl_active = 0;
        sd_card_forget(&ext->dev);
        ext->media_changed = 1;
        return 0xFF;
    }

    wc_poll(ext);                        /* harvest a finished async flush */

    /* Timer not proven alive yet: parking would risk a hung SRB, so take
       the legacy bounded spin instead (pre-async behavior). */
    if (ext->fl_active && !ext->tick_ok)
        wc_wait(ext);

    if (!ext->dma_ok || count > 128) {
        /* legacy polled-PIO path (bounce unavailable or oversized request) */
        wc_drain(ext);
        if (iswrite)
            rc = sd_write_blocks(&ext->dev, lba, srb->DataBuffer, count);
        else
            rc = sd_read_blocks(&ext->dev, lba, srb->DataBuffer, count);
        if (rc) {
            DBG("o2sd: rw error lba="); DBGX(lba); DBG("\n");
            return 0xFD;                 /* MEDIUM_ERROR */
        }
        srb->DataTransferLength = count * SD_SECTOR_SIZE;
        return SRB_STATUS_SUCCESS;
    }

    if (iswrite) {
        PUCHAR fill = ext->wfill ? ext->wbufB : ext->wbufA;
        /* Coalesce: extend a sequential dirty run; appends never block. */
        if (ext->wc_dirty
            && lba == ext->wc_lba + ext->wc_cnt
            && ext->wc_cnt + count <= ext->wc_cap) {
            ScsiPortMoveMemory(fill + ext->wc_cnt * SD_SECTOR_SIZE,
                               srb->DataBuffer, count * SD_SECTOR_SIZE);
            ext->wc_cnt += count;
        } else if (ext->wc_dirty && ext->fl_active) {
            /* Run must be flushed but the engine is busy: NO SPIN - park the
               SRB; the timer resumes it the moment the flush lands. This is
               the saturation path (producer faster than card): the writing
               thread blocks in the scheduler and the GUI keeps the CPU. */
            return 0xFC;
        } else {
            wc_flush_start(ext);         /* engine free: kick, no wait */
            fill = ext->wfill ? ext->wbufB : ext->wbufA;   /* swapped */
            ScsiPortMoveMemory(fill, srb->DataBuffer,
                               count * SD_SECTOR_SIZE);
            ext->wc_lba = lba;
            ext->wc_cnt = count;
            ext->wc_dirty = 1;
        }
        ext->wc_active = 1;
        if (ext->wc_cnt >= ext->wc_cap && !ext->fl_active)
            wc_flush_start(ext);         /* bounce full + engine free: kick */
        srb->DataTransferLength = count * SD_SECTOR_SIZE;
        return SRB_STATUS_SUCCESS;
    }

    /* Read. The engine runs one transfer at a time, and a read overlapping
       pending write data must see it landed - so: engine busy -> park (the
       timer resumes us); overlapping dirty run -> kick it and park; only
       with a free engine and no overlap does the read DMA run (the spin
       below is wire-time only, ~3 ms per 64 KB). */
    if (ext->fl_active)
        return 0xFC;
    if (ext->wc_dirty
        && lba < ext->wc_lba + ext->wc_cnt
        && ext->wc_lba < lba + count) {
        wc_flush_start(ext);
        return 0xFC;
    }
    if (sd_dma_rw(&ext->dev, lba, ext->rpa, count, 0)) {
        DBG("o2sd: rd error lba="); DBGX(lba); DBG("\n");
        return 0xFD;
    }
    ScsiPortMoveMemory(srb->DataBuffer, ext->rbuf, count * SD_SECTOR_SIZE);
    srb->DataTransferLength = count * SD_SECTOR_SIZE;
    return SRB_STATUS_SUCCESS;
}

static UCHAR execute_scsi(PHW_DEVICE_EXTENSION ext, PSCSI_REQUEST_BLOCK srb)
{
    UCHAR op = srb->Cdb[0];
    UCHAR st;

    /* Only target 0, LUN 0 exists. */
    if (srb->TargetId != 0 || srb->Lun != 0)
        return SRB_STATUS_NO_DEVICE;

    switch (op) {
    case OP_INQUIRY:
        return do_inquiry(srb);

    case OP_TEST_UNIT_READY:
        poll_media(ext);             /* swap detection FIRST - it discards a
                                        stale run; draining before it could
                                        write old-card data onto a new card */
        wc_drain(ext);               /* then durability tick for current card */
        if (ext->media_changed) {
            ext->media_changed = 0;
            set_sense(ext, srb, SK_UNIT_ATTENTION, ASC_MEDIA_CHANGED, 0x00);
            return SRB_STATUS_ERROR;
        }
        if (!ext->dev.present) {
            set_sense(ext, srb, SK_NOT_READY, ASC_NO_MEDIA, 0x00);
            return SRB_STATUS_ERROR;
        }
        return SRB_STATUS_SUCCESS;

    case OP_READ_CAPACITY:
        st = do_read_capacity(ext, srb);
        if (st == 0xFF) { set_sense(ext, srb, SK_NOT_READY, ASC_NO_MEDIA, 0); return SRB_STATUS_ERROR; }
        return st;

    case OP_READ_10:
    case OP_WRITE_10:
        st = do_rw(ext, srb, op == OP_WRITE_10);
        if (st == 0xFC) return 0xFC;   /* park: engine busy, timer resumes */
        if (st == 0xFF) { set_sense(ext, srb, SK_NOT_READY, ASC_NO_MEDIA, 0); return SRB_STATUS_ERROR; }
        if (st == 0xFE) { set_sense(ext, srb, SK_ILLEGAL_REQUEST, 0x21, 0); return SRB_STATUS_ERROR; }
        if (st == 0xFD) { set_sense(ext, srb, SK_MEDIUM_ERROR, 0x11, 0); return SRB_STATUS_ERROR; }
        return st;

    case OP_REQUEST_SENSE: {
        PUCHAR b = (PUCHAR)srb->DataBuffer;
        ULONG len = srb->DataTransferLength;
        if (len > 18) len = 18;
        zmem(b, len);
        if (len >= 14) {
            b[0] = 0x70; b[2] = ext->sense_key; b[7] = 6;
            b[12] = ext->asc; b[13] = ext->ascq;
        }
        ext->sense_key = ext->asc = ext->ascq = 0;
        srb->DataTransferLength = len;
        return SRB_STATUS_SUCCESS;
    }

    case OP_MODE_SENSE: {
        /* 4-byte mode parameter header, not write-protected, plus - when the
           caching page (0x08) or all pages (0x3F) are requested - a caching
           page advertising WCE=1. Win98's VFAT seems to ignore this and still
           flushes one 4 KB VCACHE page per WRITE(10) on removable media
           (RDTSC probe: n=8 blocks/request regardless) - which is why the
           driver has its own write-behind coalescer.*/
        PUCHAR b = (PUCHAR)srb->DataBuffer;
        ULONG len = srb->DataTransferLength;
        UCHAR page = (UCHAR)(srb->Cdb[2] & 0x3F);
        UCHAR tmp[16];
        ULONG i, n = 4;
        zmem(tmp, sizeof(tmp));
        if (page == 0x08 || page == 0x3F) {
            tmp[4] = 0x08;           /* caching page */
            tmp[5] = 0x0A;           /* page length */
            tmp[6] = 0x04;           /* WCE=1 */
            n = 16;
        }
        tmp[0] = (UCHAR)(n - 1);     /* mode data length */
        if (len > n) len = n;
        for (i = 0; i < len; i++) b[i] = tmp[i];
        srb->DataTransferLength = len;
        return SRB_STATUS_SUCCESS;
    }

    case OP_START_STOP:
    case OP_VERIFY_10:
    case OP_SYNC_CACHE:
        wc_drain(ext);               /* eject/verify/sync: make data durable */
        return SRB_STATUS_SUCCESS;

    default:
        set_sense(ext, srb, SK_ILLEGAL_REQUEST, ASC_INVALID_CDB, 0x00);
        return SRB_STATUS_ERROR;
    }
}

/* ---- SCSIPORT entry points ---- */

static BOOLEAN O2SdStartIo(PVOID DeviceExtension, PSCSI_REQUEST_BLOCK Srb)
{
    PHW_DEVICE_EXTENSION ext = (PHW_DEVICE_EXTENSION)DeviceExtension;

    /* Requests normally complete right here (writes are acknowledged into
     * the write-behind coalescer; reads run a synchronous SDMA). The one
     * exception is the 0xFC park below, so completion of anything left
     * pending is discovered by the miniport timer instead.
     */
    if (Srb->Function == SRB_FUNCTION_EXECUTE_SCSI) {
        UCHAR st = execute_scsi(ext, Srb);
        if (st == 0xFC) {
            /* Engine busy: park the SRB instead of spinning. No completion,
               no NextRequest - the queue holds, the caller's thread blocks
               in the scheduler, and O2SdTick resumes us within ~1 ms of the
               in-flight flush landing. */
            ext->pend_srb = Srb;
            ScsiPortNotification(RequestTimerCall, DeviceExtension,
                                 O2SdTick, 1000);
            return TRUE;
        }
        Srb->SrbStatus = st;
    } else switch (Srb->Function) {
    case SRB_FUNCTION_RESET_BUS:
    case SRB_FUNCTION_RESET_DEVICE:
        ext->wc_dirty = 0;               /* controller resets - run is void */
        ext->fl_active = 0;
        sd_controller_setup(&ext->dev, ext->dev.base);
        sd_card_forget(&ext->dev);
        Srb->SrbStatus = SRB_STATUS_SUCCESS;
        break;
    case SRB_FUNCTION_FLUSH:
    case SRB_FUNCTION_SHUTDOWN:
        wc_drain(ext);
        Srb->SrbStatus = SRB_STATUS_SUCCESS;
        break;
    default:
        Srb->SrbStatus = SRB_STATUS_INVALID_REQUEST;
        break;
    }

    ScsiPortNotification(RequestComplete, DeviceExtension, Srb);
    ScsiPortNotification(NextRequest, DeviceExtension);
    return TRUE;
}

static ULONG O2SdFindAdapter(PVOID DeviceExtension, PVOID HwContext,
                             PVOID BusInformation, PCHAR ArgumentString,
                             PPORT_CONFIGURATION_INFORMATION ConfigInfo,
                             PBOOLEAN Again)
{
    PHW_DEVICE_EXTENSION ext = (PHW_DEVICE_EXTENSION)DeviceExtension;
    PACCESS_RANGE ar = &((*(ConfigInfo->AccessRanges))[0]);
    ULONG bar0_phys, lin;
    PVOID base;

    *Again = FALSE;
    DBG("o2sd: FindAdapter ar0="); DBGX((ULONG)ar->RangeStart.LowPart);
    DBG(" len="); DBGX(ar->RangeLength); DBG("\n");

    /*
     * Do not use ConfigInfo->AccessRanges[0] / ScsiPortGetDeviceBase here:
     *   - On Win9x ScsiPortGetDeviceBase does not return a usable linear
     *     address (KB Q169584) and faults on this PCIe-attached device.
     *   - SCSIPORT handed us AccessRanges[0] = BAR1 (the 2KB vendor aperture),
     *     not BAR0 (the SDHCI register block).
     * Instead read BAR0's physical address straight from PCI config space and
     * map it ourselves with the VMM _MapPhysToLinear service (the documented
     * Win9x miniport workaround for the ScsiPortGetDeviceBase bug).
     */
    bar0_phys = pci_find_bar0();
    if (!bar0_phys) {
        DBG("o2sd: BAR0 not found\n");
        return SP_RETURN_NOT_FOUND;
    }
    DBG("o2sd: BAR0 phys="); DBGX(bar0_phys); DBG("\n");

    lin = MapPhysToLinear(bar0_phys, 0x1000);   /* SDHCI reg block is 4 KB */
    if (lin == 0 || lin == 0xFFFFFFFFUL) {
        DBG("o2sd: MapPhysToLinear failed\n");
        return SP_RETURN_ERROR;
    }
    base = (PVOID)lin;
    DBG("o2sd: BAR0 lin="); DBGX(lin); DBG("\n");

    o2_vendor_init();     /* program O2 PLL base clock via ECAM (End Bit fix) */
    o2_intx_disable();    /* INTx dead at the PCI core */

    /* One target, one LUN. */
    ConfigInfo->NumberOfBuses = 1;
    ConfigInfo->MaximumNumberOfTargets = 1;
    ConfigInfo->MaximumNumberOfLogicalUnits = 1;
    ConfigInfo->MaximumTransferLength = 0x10000;      /* 64 KB per request */
    /* Data always moves through our own bounce buffers (or PIO fallback) on
       the MapBuffers virtual address, so the SRB buffer's physical layout is
       irrelevant to us. 0 here told IOS every request must be one physical
       run, which split I/O into tiny SRBs and capped throughput on request
       overhead; allow plenty of breaks so full 64 KB requests come down. */
    ConfigInfo->NumberOfPhysicalBreaks = 0x20;
    {
        /* Report the BIOS-assigned IRQ (PCI Interrupt Line, cfg 0x3C) so
           SCSIPORT's resource bookkeeping is consistent. It is never used:
           HwInterrupt is a never-claim stub and INTx is disabled at the PCI
           core. */
        ULONG b, d, irq = 0;
        if (pci_find_dev(&b, &d))
            irq = pci_cfg_read32(b, d, 0, 0x3C) & 0xFF;
        DBG("o2sd: IRQ="); DBGX(irq); DBG("\n");
        ConfigInfo->BusInterruptLevel  = irq;
        ConfigInfo->BusInterruptVector = irq;
        ConfigInfo->InterruptMode = LevelSensitive;
    }
    /* SCSIPORT's per-SRB DMA services are not used - the device bus-masters
       into our own physically contiguous bounces (PCI BM enabled alongside
       the INTx disable), so SCSIPORT-side Master/physical mapping stays off. */
    ConfigInfo->Master = FALSE;
    ConfigInfo->NeedPhysicalAddresses = FALSE;
    ConfigInfo->CachesData = FALSE;

    ext->media_changed = 0;

    /*
     * SDMA bounce buffers: one physically contiguous uncached-extension
     * chunk, carved into ping-pong write accumulation windows A/B plus a
     * 64 KB read bounce, each naturally aligned so no transfer ever crosses
     * the 512 KB SDMA boundary. Preferred tier: 256 KB write bounces (one
     * 512-block CMD25 per flush amortizes the fixed per-operation cost 4x
     * over 64 KB ops); if that allocation fails, fall back to the proven
     * 64 KB tier, and with no uncached extension at all to the polled-PIO
     * path (dma_ok=0).
     */
    ext->dma_ok = 0;
    ext->wc_dirty = 0;
    ext->wc_active = 0;
    ext->fl_active = 0;
    ext->wfill = 0;
    ext->pend_srb = NULL;
    ext->tick_ok = 0;
    {
        ULONG wsize = 0x40000;    /* per-write-bounce bytes (tier 1: 256 KB) */
        ULONG req = 2 * wsize + 0x10000 + (wsize - 4);   /* + alignment slack */
        PUCHAR u = (PUCHAR)ScsiPortGetUncachedExtension(ext, ConfigInfo, req);
        if (u == NULL) {
            wsize = 0x10000;      /* tier 2: 64 KB bounces */
            req = 2 * wsize + 0x10000 + (wsize - 4);
            u = (PUCHAR)ScsiPortGetUncachedExtension(ext, ConfigInfo, req);
        }
        if (u != NULL) {
            ULONG l = req;
            SCSI_PHYSICAL_ADDRESS pa =
                ScsiPortGetPhysicalAddress(ext, NULL, u, &l);
            ULONG p = pa.LowPart;
            ULONG off = (wsize - (p & (wsize - 1))) & (wsize - 1);
            if (p != 0) {
                ext->wbufA = u + off;              ext->wpaA = p + off;
                ext->wbufB = ext->wbufA + wsize;   ext->wpaB = ext->wpaA + wsize;
                ext->rbuf  = ext->wbufA + 2 * wsize;
                ext->rpa   = ext->wpaA + 2 * wsize;
                ext->wc_cap = wsize / SD_SECTOR_SIZE;
                ext->dma_ok = 1;
            }
            DBG("o2sd: dma bounce wpaA="); DBGX(ext->wpaA);
            DBG(" rpa="); DBGX(ext->rpa);
            DBG(" cap="); DBGX(ext->wc_cap); DBG("\n");
        } else {
            DBG("o2sd: no uncached ext - PIO fallback\n");
        }
    }

    if (sd_controller_setup(&ext->dev, base) < 0) {
        DBG("o2sd: controller setup failed\n");
        return SP_RETURN_ERROR;
    }
    /* Try an initial card init; harmless if no card (present stays 0). */
    poll_media(ext);

    DBG("o2sd: adapter found\n");
    return SP_RETURN_FOUND;
}

static BOOLEAN O2SdInitialize(PVOID DeviceExtension)
{
    /* Arm the idle-flush timer (best-effort; see O2SdTick). */
    ScsiPortNotification(RequestTimerCall, DeviceExtension, O2SdTick, 250000);
    return TRUE;
}

static BOOLEAN O2SdResetBus(PVOID DeviceExtension, ULONG PathId)
{
    PHW_DEVICE_EXTENSION ext = (PHW_DEVICE_EXTENSION)DeviceExtension;
    (void)PathId;
    ext->wc_dirty = 0;                   /* controller resets - run is void */
    ext->fl_active = 0;
    sd_controller_setup(&ext->dev, ext->dev.base);
    sd_card_forget(&ext->dev);
    ScsiPortNotification(NextRequest, DeviceExtension);
    return TRUE;
}

/* Interrupt service routine - permanent stub, see body. */
static BOOLEAN O2SdInterrupt(PVOID DeviceExtension)
{
    /* No-interrupt design: completion is always discovered by polling (in
       the request path or the miniport timer) and the SDHCI never asserts a
       line anyway (irq_signal=0, PCI INTx disabled). SCSIPORT just needs a
       non-NULL HwInterrupt; never claim the (shared) IRQ. */
    (void)DeviceExtension;
    return FALSE;
}

/* --- raw PCI config access (mechanism #1, 0xCF8/0xCFC) --- */
static ULONG pci_cfg_read32(ULONG bus, ULONG dev, ULONG fn, ULONG off)
{
    ULONG addr = 0x80000000UL | (bus << 16) | (dev << 11) | (fn << 8) | (off & 0xFC);
    ULONG val;
    __asm {
        mov eax, addr
        mov dx, 0x0CF8
        out dx, eax
        mov dx, 0x0CFC
        in  eax, dx
        mov val, eax
    }
    return val;
}

static void pci_cfg_write32(ULONG bus, ULONG dev, ULONG fn, ULONG off, ULONG val)
{
    ULONG addr = 0x80000000UL | (bus << 16) | (dev << 11) | (fn << 8) | (off & 0xFC);
    __asm {
        mov eax, addr
        mov dx, 0x0CF8
        out dx, eax
        mov eax, val
        mov dx, 0x0CFC
        out dx, eax
    }
}

/*
 * Kill the function's INTx output at the PCI core: Command register bit 10
 */
static void o2_intx_disable(void)
{
    ULONG bus, dev, cmd;
    if (!pci_find_dev(&bus, &dev))
        return;
    cmd = pci_cfg_read32(bus, dev, 0, 0x04);
    /* bit10 = INTx disable; bit2 = bus master (required for SDMA) */
    pci_cfg_write32(bus, dev, 0, 0x04, cmd | (1UL << 10) | (1UL << 2));
    DBG("o2sd: INTx off CMD="); DBGX(pci_cfg_read32(bus, dev, 0, 0x04)); DBG("\n");
}

static void pci_scan_diag(void)
{
    ULONG bus, dev, id;
    for (bus = 0; bus < 64; bus++) {
        for (dev = 0; dev < 32; dev++) {
            id = pci_cfg_read32(bus, dev, 0, 0x00);
            if (id == 0x85201217UL) {
                DBG("o2sd: PCI 1217:8520 bus="); DBGX(bus);
                DBG(" dev="); DBGX(dev);
                DBG(" BAR0="); DBGX(pci_cfg_read32(bus, dev, 0, 0x10));
                DBG(" BAR1="); DBGX(pci_cfg_read32(bus, dev, 0, 0x14));
                DBG(" CMD=");  DBGX(pci_cfg_read32(bus, dev, 0, 0x04));
                DBG("\n");
                return;
            }
        }
    }
    DBG("o2sd: PCI 1217:8520 NOT found in scan\n");
}

/* Locate the OZ777 and return BAR0's masked physical base (the SDHCI register
 * block, e.g. 0xEFE00000), or 0 if the device is not present. Deterministic -
 * independent of whatever range order SCSIPORT put in ConfigInfo. */
static int pci_find_dev(ULONG *pbus, ULONG *pdev)
{
    ULONG bus, dev;
    for (bus = 0; bus < 64; bus++)
        for (dev = 0; dev < 32; dev++)
            if (pci_cfg_read32(bus, dev, 0, 0x00) == 0x85201217UL) {
                *pbus = bus; *pdev = dev; return 1;
            }
    return 0;
}

static ULONG pci_find_bar0(void)
{
    ULONG bus, dev;
    if (!pci_find_dev(&bus, &dev))
        return 0;
    return pci_cfg_read32(bus, dev, 0, 0x10) & 0xFFFFFFF0UL;
}

/* Read-modify-write a config dword on the mapped ECAM page. */
static ULONG cfg_rmw(volatile UCHAR *cfg, ULONG off, ULONG clr, ULONG set)
{
    ULONG v = ScsiPortReadRegisterUlong((PULONG)(cfg + off));
    v = (v & ~clr) | set;
    ScsiPortWriteRegisterUlong((PULONG)(cfg + off), v);
    return v;
}

/*
 * O2 Micro vendor init through PCIe extended config space (ECAM / MMCONFIG).
 * The registers that fix the Command End Bit error - PLL setting (0x304),
 * SD output delay (0x350), clock-source DLL/phase (0x354) etc. - live above
 * offset 0xFF, so the legacy 0xCF8/0xCFC path cannot reach them. We find the
 * PCIe MMCONFIG window (Intel PCIEXBAR at host bridge 0:0:0 cfg 0x60), map
 * this function's 4 KB config page, sanity-check the vendor/device id, then
 * apply the full FUJIN2 subId-0x01 init from Linux sdhci-pci-o2micro.c
 * (probe long path + fujin2_pci_init), all bracketed by the 0xD3
 * write-protect unlock/lock.
 *
 * The ECAM mapping is cached (o2_cfg) after the first call in FindAdapter;
 * the init itself is written as deterministic absolute values and re-applied
 * on every card insertion, because the chip cannot be trusted to hold its
 * config: Windows' boot-time PnP reset wipes it to factory defaults between
 * the two driver loads, while other values persist across warm reboots from
 * previous runs.
 */
static volatile UCHAR *o2_cfg = NULL;

static void o2_vendor_init(void)
{
    ULONG v, subid;
    volatile UCHAR *cfg;
    UCHAR wp;

    if (o2_cfg == NULL) {
        ULONG bus, dev, pxb, mask, base, ecam_phys, ecam_lin;

        if (!pci_find_dev(&bus, &dev)) { DBG("o2sd: vinit no dev\n"); return; }

        pxb = pci_cfg_read32(0, 0, 0, 0x60);        /* Intel PCIEXBAR (low dword) */
        if (!(pxb & 1)) { DBG("o2sd: vinit PCIEXBAR off pxb="); DBGX(pxb); DBG("\n"); return; }
        switch ((pxb >> 1) & 3) {                    /* length -> base alignment */
            case 0:  mask = 0xF0000000UL; break;     /* 256 MB / 256 buses */
            case 1:  mask = 0xF8000000UL; break;     /* 128 MB */
            default: mask = 0xFC000000UL; break;     /* 64 MB */
        }
        base = pxb & mask;
        ecam_phys = base + (bus << 20) + (dev << 15);    /* function 0 */
        DBG("o2sd: vinit pxb="); DBGX(pxb); DBG(" ecam="); DBGX(ecam_phys); DBG("\n");

        ecam_lin = MapPhysToLinear(ecam_phys, 0x1000);
        if (ecam_lin == 0 || ecam_lin == 0xFFFFFFFFUL) { DBG("o2sd: vinit map fail\n"); return; }
        cfg = (volatile UCHAR *)ecam_lin;

        /* safety: confirm the ECAM page really is our device before writing */
        v = ScsiPortReadRegisterUlong((PULONG)(cfg + 0x00));
        if (v != 0x85201217UL) { DBG("o2sd: vinit ecam id="); DBGX(v); DBG(" MISMATCH\n"); return; }
        o2_cfg = cfg;
    }
    cfg = o2_cfg;

    subid = (ScsiPortReadRegisterUlong((PULONG)(cfg + 0xDC)) >> 24) & 0xFF;
    DBG("o2sd: vinit subid="); DBGX(subid);
    DBG(" 304="); DBGX(ScsiPortReadRegisterUlong((PULONG)(cfg + 0x304)));
    DBG(" 354="); DBGX(ScsiPortReadRegisterUlong((PULONG)(cfg + 0x354))); DBG("\n");
    DBG("o2sd: pre 350="); DBGX(ScsiPortReadRegisterUlong((PULONG)(cfg + 0x350)));
    DBG(" 328="); DBGX(ScsiPortReadRegisterUlong((PULONG)(cfg + 0x328)));
    DBG(" 330="); DBGX(ScsiPortReadRegisterUlong((PULONG)(cfg + 0x330))); DBG("\n");

    /*
     * Full FUJIN2 subId-0x01 vendor init, replicating Linux
     * sdhci_pci_o2_probe() (long path) + sdhci_pci_o2_fujin2_pci_init().
     * coreboot/SeaBIOS only partially sets this controller up, so a cold boot leaves it
     * unable to talk to a card; the complete sequence below is what makes it
     * work. All cfg dwords, WP-bracketed. We do not strobe 0x3E4 bit22 - the PLL
     * picks up the new 0x304 base clock when we (re)enable it, and strobing bit22
     * against a running clock only glitches it.
     */
    wp = ScsiPortReadRegisterUchar((PUCHAR)(cfg + 0xD3));               /* unlock WP */
    ScsiPortWriteRegisterUchar((PUCHAR)(cfg + 0xD3), (UCHAR)(wp & 0x7F));

    /* probe long path */
    cfg_rmw(cfg, 0xDC, (1UL << 13), 0);                    /* LED enable (part 1) */
    cfg_rmw(cfg, 0xD4, 0, (1UL << 6));                     /* LED enable (part 2) */
    cfg_rmw(cfg, 0x328, 0x0000FF00UL, 0x07E0C800UL);       /* timeout clk */
    cfg_rmw(cfg, 0xEC, 0, 0x00000003UL);                   /* CLKREQ */
    /*
     * PLL setup
     */
    ScsiPortWriteRegisterUlong((PULONG)(cfg + 0x304), 0x18274147UL);
    cfg_rmw(cfg, 0x330, 0x000000E0UL, 0);                  /* disable UHS1 */
    /* fujin2_pci_init */
    cfg_rmw(cfg, 0x88, (1UL<<12)|(1UL<<13)|(1UL<<14), 0);  /* write perf */
    cfg_rmw(cfg, 0x64, (1UL<<19)|(1UL<<11), (1UL<<10));    /* link-abnormal reset */
    cfg_rmw(cfg, 0xD4, 0, (1UL << 4));                     /* card power OC protect */
    ScsiPortWriteRegisterUlong((PULONG)(cfg + 0x350), 0x00002492UL);   /* SD output delay */
    cfg_rmw(cfg, 0x68, (3UL << 12), 0);                    /* Aux 1.2V LDO */
    cfg_rmw(cfg, 0x334, 0x000001FEUL, 0x000000CCUL);       /* max power */
    cfg_rmw(cfg, 0x300, 0x000000FFUL, 0x00000066UL);       /* DLL tuning window */
    cfg_rmw(cfg, 0x35C, 0x000000FCUL, 0x00000084UL);       /* UHS2 L1 */
    cfg_rmw(cfg, 0x3E0, (1UL<<21)|(1UL<<30), 0);           /* UHS2 term */
    cfg_rmw(cfg, 0xE0, 0xF0000000UL, 0x30000000UL);        /* L1 entrance timer */
    cfg_rmw(cfg, 0xFC, 0x000F0000UL, 0x00080000UL);
    /* standard speed: clear DLL select + phase in clock-source select */
    cfg_rmw(cfg, 0x354, (1UL << 16) | (0xFUL << 20), 0);

    wp = ScsiPortReadRegisterUchar((PUCHAR)(cfg + 0xD3));               /* re-lock WP */
    ScsiPortWriteRegisterUchar((PUCHAR)(cfg + 0xD3), (UCHAR)(wp | 0x80));

    DBG("o2sd: vinit done 304="); DBGX(ScsiPortReadRegisterUlong((PULONG)(cfg + 0x304)));
    DBG(" 350="); DBGX(ScsiPortReadRegisterUlong((PULONG)(cfg + 0x350))); DBG("\n");
}

/*
 * VMM _MapPhysToLinear (service 0x006C, VxD id VMM=0x0001 -> dword 0x0001006C).
 * C-callable VMM service: args are pushed cdecl (right-to-left), caller cleans;
 * returns the ring-0 linear address in EAX, or 0xFFFFFFFF if the range is not
 * addressable. nBytes is in BYTES, flags must be 0. This is the sanctioned
 * Win9x replacement for the broken ScsiPortGetDeviceBase (KB Q169584); the
 * mapping is permanent and valid in all VM contexts, so we cache it.
 */
static ULONG MapPhysToLinear(ULONG PhysAddr, ULONG nBytes)
{
    ULONG lin;
    __asm {
        push 0                 ; flags = 0   (pushed first = last arg)
        push nBytes            ; length in BYTES
        push PhysAddr          ; physical address
        int  20h               ; VMM dynamic VxD call
        _emit 0x6C             ; \ service# = 0x006C
        _emit 0x00             ; /
        _emit 0x01             ; \ device#  = 0x0001 (VMM)
        _emit 0x00             ; /
        add  esp, 12           ; cdecl cleanup (3 dwords)
        mov  lin, eax          ; EAX = linear addr / 0xFFFFFFFF
    }
    return lin;
}

ULONG DriverEntry(PVOID DriverObject, PVOID RegistryPath)
{
    HW_INITIALIZATION_DATA hw;
    ULONG rc;

    DBG("o2sd: DriverEntry\n");
    pci_scan_diag();
    zmem(&hw, sizeof(hw));
    DBG("o2sd: sizeof(HW_INIT)="); DBGX(sizeof(hw)); DBG("\n");
    /* Win98 SCSIPORT.PDR is NT4-vintage and only accepts the NT4-size struct
       (0x4C = 76 bytes). The Win2000 DDK struct is 0x50 (appends the unused
       HwAdapterControl); advertising 0x50 makes ScsiPortInitialize reject us
       (returns 1, never calls HwFindAdapter). The first 0x4C bytes are the
       identical NT4 layout, so advertise 0x4C. (Only safe with no VendorId/
       DeviceId, else SCSIPORT runs the legacy PCI self-scan and page-faults
       walking out to the PCIe bus.) */
    hw.HwInitializationDataSize = 0x4C;
    hw.AdapterInterfaceType = PCIBus;
    hw.HwFindAdapter = O2SdFindAdapter;
    hw.HwInitialize = O2SdInitialize;
    hw.HwStartIo = O2SdStartIo;
    hw.HwResetBus = O2SdResetBus;
    hw.HwInterrupt = O2SdInterrupt;        /* SCSIPORT rejects a NULL HwInterrupt */
    hw.DeviceExtensionSize = sizeof(HW_DEVICE_EXTENSION);
    hw.SpecificLuExtensionSize = 0;
    hw.SrbExtensionSize = 0;
    hw.NumberOfAccessRanges = 2;           /* OZ777 has BAR0 + BAR1 */
    hw.MapBuffers = TRUE;                  /* give us virtual DataBuffer for PIO */
    hw.NeedPhysicalAddresses = FALSE;
    /* No VendorId/DeviceId: use the Win9x IOS/CONFIGMG devnode path (SCSIPORT
       hands HwFindAdapter pre-filled resources) rather than the NT PCI
       self-scan (which is the legacy path, unnecessary when the devnode exists). */

    rc = ScsiPortInitialize(DriverObject, RegistryPath, &hw, NULL);
    DBG("o2sd: ScsiPortInitialize rc="); DBGX(rc); DBG("\n");
    return rc;
}
