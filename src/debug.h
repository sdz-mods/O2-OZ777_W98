/*
 * debug.h - serial trace macros for driver bring-up.
 *
 * Output goes out the raw 16550 UART at DBG_COM_BASE (see dbgser.c).
 */
#ifndef O2SD_DEBUG_H
#define O2SD_DEBUG_H

#define O2SD_SERIAL_DEBUG 0

#if O2SD_SERIAL_DEBUG
void SerStr(const char *s);
void SerHex(unsigned long v);
#define DBG(s)  SerStr(s)
#define DBGX(v) SerHex((unsigned long)(v))
#else
#define DBG(s)  ((void)0)
#define DBGX(v) ((void)0)
#endif

#endif /* O2SD_DEBUG_H */
