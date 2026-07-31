/* compat_vc6.h - force-included shim so the driver builds with VC6 + Win2000 DDK.
 * Neutralizes SAL2 source annotations and provides modern keywords the old
 * toolchain lacks.*/
#ifndef _COMPAT_VC6_H_
#define _COMPAT_VC6_H_

/* SAL annotations (added long after VC6) -> no-ops */
#define _In_
#define _In_opt_
#define _Out_
#define _Out_opt_
#define _Inout_
#define _Inout_opt_
#define _In_reads_(x)
#define _In_reads_bytes_(x)
#define _Out_writes_(x)
#define _Out_writes_bytes_(x)
#define _Success_(x)
#define _Must_inspect_result_
#define _Interlocked_
#define _IRQL_requires_(x)
#define _IRQL_requires_max_(x)
#define _Function_class_(x)
#define _Dispatch_type_(x)

/* keywords */
#ifndef FORCEINLINE
#define FORCEINLINE __inline
#endif
#ifndef NTAPI
#define NTAPI __stdcall
#endif

/* ARRAYSIZE - macro in newer SDKs, absent in the Win2000 DDK */
#ifndef ARRAYSIZE
#define ARRAYSIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif

#endif /* _COMPAT_VC6_H_ */
