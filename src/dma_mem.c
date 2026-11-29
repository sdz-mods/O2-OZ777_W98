/* Win98 VMM allocation; no SCSIPORT code patches or private structures.
 * This driver already requires Win9x VMM for BAR mapping. Not an NT allocator.
 * _PageAllocate=0x00010053, _PageFree=0x00010055.
 * PG_SYS=1, PageZeroInit|PageUseAlign|PageContig|PageFixed=0x0F.
 * min/max are page numbers, upper bound exclusive. LGPLv3. */
#include <miniport.h>
#include "debug.h"
#include "dma_mem.h"

int o2_dma_release(O2_DMA_MEMORY *m)
{
    ULONG handle=m->handle, ok;
    if(!handle) return 1;
    __asm {
        push 0
        push handle
        int 20h
        _emit 0x55
        _emit 0x00
        _emit 0x01
        _emit 0x00
        add esp,8
        mov ok,eax
    }
    if(!ok) { DBG("o2sd: DMA PageFree FAILED\n"); return 0; }
    m->handle=0; m->linear=NULL; m->physical=0; m->bytes=0;
    return 1;
}

int o2_dma_allocate(O2_DMA_MEMORY *m, ULONG bytes, ULONG max_page)
{
    ULONG pages,physical=0,handle,linear;
    if(m->handle || bytes==0 || bytes>0xFFFFF000UL ||
       max_page<=1 || max_page>0x100000UL) return 0;
    pages=(bytes+0xFFFUL)>>12;
    DBG("o2sd: DMA request bytes="); DBGX(bytes);
    DBG(" max-page="); DBGX(max_page); DBG("\n");
    __asm {
        push 0Fh
        lea eax,physical
        push eax
        push max_page
        push 0                  ; minPhys
        push 0                  ; physical alignment mask: 4KiB
        push 0                  ; VM handle unused for PG_SYS
        push 1                  ; PG_SYS
        push pages
        int 20h
        _emit 0x53
        _emit 0x00
        _emit 0x01
        _emit 0x00
        add esp,32
        mov handle,eax
        mov linear,edx
    }
    DBG("o2sd: DMA returned handle="); DBGX(handle);
    DBG(" linear="); DBGX(linear); DBG(" phys="); DBGX(physical); DBG("\n");
    if(!handle) return 0;        /* no fallback into IOS's 16-bit allocator */
    m->handle=handle; m->linear=(PUCHAR)linear;
    m->physical=physical; m->bytes=pages<<12;
    /* Validate range without wrapping at the 4GiB boundary. */
    if(!linear || !physical || (physical&0xFFFUL) ||
       pages>max_page || (physical>>12)>max_page-pages ||
       linear>0xFFFFFFFFUL-(m->bytes-1)) {
        DBG("o2sd: DMA invalid returned range\n");
        o2_dma_release(m);
        return 0;
    }
    return 1;
}
