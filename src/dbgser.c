/*
 * dbgser.c - raw 16550 serial debug for driver bring-up. Ring-0 OUT is always
 * allowed on Win9x, so this needs no DDK headers. Output goes to DBG_COM_BASE;
 * on the M4800 point the dock serial port at COM1 (0x3F8). Gated by
 * O2SD_SERIAL_DEBUG in debug.h.
 *
 * LGPLv3.
 */
#include "debug.h"

#if O2SD_SERIAL_DEBUG

#define DBG_COM_BASE 0x3F8      /* dock COM1 */

static int g_ser_ready = 0;

static void ser_init(void)
{
    __asm {
        mov dx, DBG_COM_BASE+1
        xor al, al
        out dx, al                  ; IER = 0
        mov dx, DBG_COM_BASE+3
        mov al, 0x80
        out dx, al                  ; LCR: DLAB
        mov dx, DBG_COM_BASE
        mov al, 0x01
        out dx, al                  ; divisor low = 1 -> 115200
        mov dx, DBG_COM_BASE+1
        xor al, al
        out dx, al                  ; divisor high = 0
        mov dx, DBG_COM_BASE+3
        mov al, 0x03
        out dx, al                  ; 8N1
        mov dx, DBG_COM_BASE+2
        mov al, 0xC7
        out dx, al                  ; FIFO on
    }
    g_ser_ready = 1;
}

static void ser_ch(unsigned char c)
{
    unsigned char lsr;
    unsigned long spin;
    for (spin = 0; spin < 100000UL; spin++) {
        __asm {
            mov dx, DBG_COM_BASE+5   ; LSR
            in  al, dx
            mov lsr, al
        }
        if (lsr & 0x20) break;       /* THR empty */
    }
    __asm {
        mov al, c
        mov dx, DBG_COM_BASE
        out dx, al
    }
}

void SerStr(const char *s)
{
    if (!g_ser_ready) ser_init();
    while (*s) {
        if (*s == '\n') ser_ch('\r');
        ser_ch((unsigned char)*s);
        s++;
    }
}

void SerHex(unsigned long v)
{
    static const char h[] = "0123456789ABCDEF";
    int i;
    if (!g_ser_ready) ser_init();
    for (i = 28; i >= 0; i -= 4)
        ser_ch((unsigned char)h[(v >> i) & 0xF]);
}

#endif /* O2SD_SERIAL_DEBUG */
