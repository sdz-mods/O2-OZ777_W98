/*
 * o2sdcfg.c - one-shot post-install configuration for the O2 SD reader.
 * Invoked automatically via a RunOnce entry the INF installs.
 *
 * What it does:
 *  1. Pins the reader's disk to drive letter S: - the same per-device
 *     "reserved drive letters" mechanism as Device Manager's Settings tab
 *     (UserDriveLetterAssignment in the disk's class driver key). This makes
 *     the letter stable no matter what other disks Windows enumerates first.
 *  2. Points HKLM\...\Explorer\DriveIcons\S at O2SDCARD.ICO so My Computer
 *     shows a proper SD-card icon even with no card inserted. A DefaultLabel
 *     "SD Card" is also written, but Win98's shell ignores it (removable
 *     drives are always named "Removable Disk"; per-drive names arrived
 *     with the Windows 2000 shell) - kept as harmless forward-compat.
 *
 * The disk devnode is found under HKLM\Enum\SCSI by our INQUIRY vendor
 * string "SDZ" (unique on this system); its "Driver" value names the class
 * driver key (DISKDRIVE\000n) that receives the letter assignment.
 * Takes effect at the next reboot (the INF flow already requires one).
 */
#include <windows.h>
#include <stdio.h>
#include <string.h>

static int set_letter(void)
{
    HKEY hScsi, hDev, hInst, hCls;
    char dev[256], inst[256], drvKey[300], clsPath[340];
    DWORD di, ii, t, sz;
    int done = 0;

    if (RegOpenKeyEx(HKEY_LOCAL_MACHINE, "Enum\\SCSI", 0, KEY_READ, &hScsi))
        return 0;
    for (di = 0; !done; di++) {
        sz = sizeof(dev);
        if (RegEnumKeyEx(hScsi, di, dev, &sz, 0, 0, 0, 0))
            break;
        if (strstr(dev, "SDZ") == NULL)          /* our INQUIRY vendor id */
            continue;
        if (RegOpenKeyEx(hScsi, dev, 0, KEY_READ, &hDev))
            continue;
        for (ii = 0; !done; ii++) {
            sz = sizeof(inst);
            if (RegEnumKeyEx(hDev, ii, inst, &sz, 0, 0, 0, 0))
                break;
            if (RegOpenKeyEx(hDev, inst, 0, KEY_READ | KEY_SET_VALUE, &hInst))
                continue;
            sz = sizeof(drvKey); t = 0;
            if (RegQueryValueEx(hInst, "Driver", 0, &t, (BYTE *)drvKey, &sz) == 0
                && t == REG_SZ) {
                /* Win9x keeps the reserved-letter values in the ENUM
                   hardware key (alongside CurrentDriveLetterAssignment) -
                   that is what IOS reads at boot. The class driver key copy
                   below is belt-and-suspenders only. */
                RegSetValueEx(hInst, "UserDriveLetterAssignment", 0,
                              REG_SZ, (const BYTE *)"SS", 3);
                wsprintf(clsPath,
                         "System\\CurrentControlSet\\Services\\Class\\%s",
                         drvKey);
                if (RegOpenKeyEx(HKEY_LOCAL_MACHINE, clsPath, 0,
                                 KEY_SET_VALUE, &hCls) == 0) {
                    RegSetValueEx(hCls, "UserDriveLetterAssignment", 0,
                                  REG_SZ, (const BYTE *)"SS", 3);
                    RegCloseKey(hCls);
                }
                printf("o2sdcfg: drive letter pinned to S: "
                       "(Enum\\SCSI\\%s\\%s, %s)\n", dev, inst, drvKey);
                done = 1;
            }
            RegCloseKey(hInst);
        }
        RegCloseKey(hDev);
    }
    RegCloseKey(hScsi);
    return done;
}

static void set_value(const char *key, const char *val)
{
    HKEY k;
    DWORD disp;
    if (RegCreateKeyEx(HKEY_LOCAL_MACHINE, key, 0, NULL, 0,
                       KEY_SET_VALUE, NULL, &k, &disp) == 0) {
        RegSetValueEx(k, NULL, 0, REG_SZ, (const BYTE *)val, lstrlen(val) + 1);
        RegCloseKey(k);
    }
}

static void set_icon(void)
{
    char winDir[MAX_PATH], val[MAX_PATH + 32];
    GetWindowsDirectory(winDir, sizeof(winDir));
    wsprintf(val, "%s\\SYSTEM\\O2SDCARD.ICO,0", winDir);
    set_value("Software\\Microsoft\\Windows\\CurrentVersion"
              "\\Explorer\\DriveIcons\\S\\DefaultIcon", val);
    set_value("Software\\Microsoft\\Windows\\CurrentVersion"
              "\\Explorer\\DriveIcons\\S\\DefaultLabel", "SD Card");
    printf("o2sdcfg: SD-card icon registered for S:\n");
}

int main(void)
{
    if (!set_letter())
        printf("o2sdcfg: SDZ disk devnode not found - reboot once after "
               "driver install, then run o2sdcfg again\n");
    set_icon();
    printf("o2sdcfg: takes effect after the next reboot\n");
    return 0;
}
