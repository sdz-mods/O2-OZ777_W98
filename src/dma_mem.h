/* Win98 VMM-owned, physically contiguous DMA storage. LGPLv3. */
#ifndef O2_DMA_MEM_H
#define O2_DMA_MEM_H
typedef struct {
    ULONG handle;       /* VMM ownership token, used for PageFree */
    PUCHAR linear;
    ULONG physical;
    ULONG bytes;
} O2_DMA_MEMORY;
int o2_dma_allocate(O2_DMA_MEMORY *m, ULONG bytes, ULONG max_page);
int o2_dma_release(O2_DMA_MEMORY *m);
#endif
