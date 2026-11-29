@echo off
rem ===========================================================================
rem  build.bat - compile o2sd98.sys (an NT SCSI miniport) with Visual C++ 6.0 +
rem  the Windows 2000 DDK, then copy it to o2sd98.mpd for Win98 install.
rem  Edit the two paths below to match your install, then run this from a
rem  normal command prompt.
rem ===========================================================================
setlocal

rem --- EDIT: root of your installed Windows 2000 DDK (contains inc\ and lib\) ---
if "%DDK%"=="" set DDK=C:\NTDDK
rem --- EDIT: Visual C++ 6.0 install (VC98 folder) if it is not the default -----
if "%VC98%"=="" set VC98=C:\Program Files\Microsoft Visual Studio\VC98

call "%VC98%\Bin\VCVARS32.BAT" >nul 2>&1
if not exist "%VC98%\Bin\cl.exe" (echo ERROR: VC6 cl.exe not found under "%VC98%" & exit /b 1)

cd /d "%~dp0..\src"
set INCLUDE=%CD%;%DDK%\inc\ddk;%DDK%\inc;%INCLUDE%
rem  Win2000 DDK installs libs under lib\i386\free; a CAB-reconstructed tree uses
rem  libfre\i386 - include both so either layout works.
set LIB=%DDK%\lib\i386\free;%DDK%\libfre\i386;%LIB%

rem  The miniport is a NATIVE-subsystem kernel PE with ScsiPortXxx imports.
rem  Win98 VMM services are called inline for BAR mapping and DMA allocation;
rem  this build targets Win9x, not NT. /FIcompat_vc6.h supplies the VC6 shims.
set CF=/c /nologo /Zp8 /Gy /W3 /Gz /D_X86_=1 /Di386=1 /DWIN32=100 /DWINNT=1 /D_WIN32_WINNT=0x0500 /DSCSIPORT_COMPLIANT=1 /FIcompat_vc6.h

for %%f in (sd_core miniport dbgser dma_mem) do (
    cl %CF% %%f.c
    if errorlevel 1 goto err
)

link /nologo /release /driver /align:512 /base:0x10000 /subsystem:native ^
     /entry:DriverEntry@8 /nodefaultlib /out:"%~dp0..\o2sd98.sys" ^
     sd_core.obj miniport.obj dbgser.obj dma_mem.obj scsiport.lib
if errorlevel 1 goto err

rem  o2sdcfg.exe - post-install helper (plain Win32 console app for Win98:
rem  pins drive letter S:, registers the SD-card icon). Static CRT (/ML).
cl /nologo /O1 /W3 o2sdcfg.c /Fe"%~dp0..\o2sdcfg.exe" advapi32.lib user32.lib
if errorlevel 1 goto err
del o2sdcfg.obj >nul 2>&1

del *.obj >nul 2>&1
copy /y "%~dp0..\o2sd98.sys" "%~dp0..\o2sd98.mpd" >nul
echo.
echo ======================================================
echo  Built: %~dp0..\o2sd98.sys  (+ o2sd98.mpd for Win98)
echo ======================================================
goto :eof

:err
echo.
echo BUILD FAILED - check the errors above.
exit /b 1
