/*
 * Copyright (c) 2009, Google Inc.
 * All rights reserved.
 *
 * Copyright (c) 2009-2021, The Linux Foundation. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or materials provided with the distribution.
 *     * Neither the name of The Linux Foundation nor
 *       the names of its contributors may be used to endorse or promote
 *       products derived from this software without specific prior written
 *       permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NON-INFRINGEMENT ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
 * ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */

/*
 *  Changes from Qualcomm Innovation Center are provided under the following license:
 *
 *  Copyright (c) 2022 - 2025 Qualcomm Innovation Center, Inc. All rights
 *  reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted (subject to the limitations in the
 *  disclaimer below) provided that the following conditions are met:
 *
 *      * Redistributions of source code must retain the above copyright
 *        notice, this list of conditions and the following disclaimer.
 *
 *      * Redistributions in binary form must reproduce the above
 *        copyright notice, this list of conditions and the following
 *        disclaimer in the documentation and/or other materials provided
 *        with the distribution.
 *
 *      * Neither the name of Qualcomm Innovation Center, Inc. nor the names of its
 *        contributors may be used to endorse or promote products derived
 *        from this software without specific prior written permission.
 *
 *  NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE
 *  GRANTED BY THIS LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT
 *  HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
 *  WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 *  MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 *  IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 *  ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
 *  GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 *  HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 *  OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
 *  DAMAGE.
 */

#include "AutoGen.h"
#include "LinuxLoaderLib.h"
#include <FastbootLib/FastbootMain.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/PartitionTableUpdate.h>
#include <Library/ShutdownServices.h>
#include <Library/StackCanary.h>
#include "Library/ThreadStack.h"
#include <Protocol/EFICardInfo.h>
#include <Protocol/SimpleTextIn.h>
#include "SuperFbMenu.h"

#define MAX_APP_STR_LEN 64
#define MAX_NUM_FS 10
#define DEFAULT_STACK_CHK_GUARD 0xc0c0c0c0

/**
  Linux Loader Application EntryPoint

  @param[in] ImageHandle    The firmware allocated handle for the EFI image.
  @param[in] SystemTable    A pointer to the EFI System Table.

  @retval EFI_SUCCESS       The entry point is executed successfully.
  @retval other             Some error occurs when executing this entry point.

 **/
/*
 * 开机时扫描音量上键（WaitForVolumeDownKey 的镜像）。
 *
 * 先清空输入缓冲区，再用 WaitForEvent 在超时窗口内等待一次真正的音量上键。
 * 关键在于：非目标按键（尤其是开机时按住、随后松开的电源键）会被跳过并继续
 * 等待，而不是结束扫描——所以电源键既不会被误当成输入，也不会遮挡音量键。
 *
 * @param TimeoutMs   扫描窗口（毫秒）
 * @return TRUE(1)     检测到音量上键
 * @return FALSE(0)    超时未检测到
 */
/*
 * Non-destructively drain queued keystrokes looking for Volume Up (SCAN_UP).
 * Unlike ConIn->Reset(), this NEVER discards a Volume Up press that already
 * arrived in the input queue before LinuxLoader ran, and also removes stale
 * power-key events so they cannot mask a later press.
 */
STATIC UINT8
ScanPendingVolumeUp (VOID)
{
  EFI_INPUT_KEY  Key;
  UINT8          Found = 0;
  UINTN          Guard = 0;

  while (Guard++ < 64) {
    if (EFI_ERROR (gST->ConIn->ReadKeyStroke (gST->ConIn, &Key))) {
      break;
    }
    if (Key.ScanCode == SCAN_UP) {
      Found = 1;
      break;
    }
  }
  return Found;
}

STATIC UINT8
WaitForVolumeUpKey (IN UINT32 TimeoutMs)
{
  EFI_STATUS    Status;
  EFI_EVENT     TimerEvent;
  EFI_EVENT     WaitList[2];
  UINTN         EventIndex;
  UINTN         Ticks;
  UINTN         TotalTicks;

  /* 1. Immediately check keys already buffered before BDS started (no Reset!). */
  if (ScanPendingVolumeUp ()) {
    return 1;
  }

  /* 2. Poll every 50 ms as well as waking on key events, for the whole window. */
  TotalTicks = (TimeoutMs + 49) / 50;
  Status = gBS->CreateEvent (EVT_TIMER, TPL_CALLBACK, NULL, NULL, &TimerEvent);
  if (EFI_ERROR (Status)) {
    return ScanPendingVolumeUp ();
  }

  Status = gBS->SetTimer (TimerEvent, TimerPeriodic, (UINT64)50 * 10000);
  if (EFI_ERROR (Status)) {
    gBS->CloseEvent (TimerEvent);
    return ScanPendingVolumeUp ();
  }

  WaitList[0] = gST->ConIn->WaitForKey;
  WaitList[1] = TimerEvent;

  for (Ticks = 0; Ticks < TotalTicks; Ticks++) {
    Status = gBS->WaitForEvent (2, WaitList, &EventIndex);
    if (EFI_ERROR (Status)) {
      gBS->Stall (50000);
    }
    if (ScanPendingVolumeUp ()) {
      DEBUG ((EFI_D_INFO, "SFB: volume-up detected by polling at tick %u\n", (UINT32)Ticks));
      gBS->SetTimer (TimerEvent, TimerCancel, 0);
      gBS->CloseEvent (TimerEvent);
      return 1;
    }
  }

  gBS->SetTimer (TimerEvent, TimerCancel, 0);
  gBS->CloseEvent (TimerEvent);
  return ScanPendingVolumeUp ();
}

STATIC CHAR8
LowerAscii (IN CHAR8 C)
{
  if (C >= 'A' && C <= 'Z') {
    return (CHAR8)(C + ('a' - 'A'));
  }
  return C;
}

STATIC BOOLEAN
PrefixEqCi (IN CONST CHAR8 *Str, IN CONST CHAR8 *Prefix)
{
  while (*Prefix != '\0') {
    if (*Str == '\0' || LowerAscii (*Str) != LowerAscii (*Prefix)) {
      return FALSE;
    }
    Str++;
    Prefix++;
  }
  return TRUE;
}

STATIC BOOLEAN
PathHasAsciiCi (IN CONST CHAR16 *Path, IN CONST CHAR8 *Needle)
{
  UINTN  i;
  UINTN  j;

  if (Path == NULL || Needle == NULL || Needle[0] == '\0') {
    return FALSE;
  }

  for (i = 0; Path[i] != L'\0'; i++) {
    for (j = 0; Needle[j] != '\0'; j++) {
      if (Path[i + j] == L'\0' ||
          LowerAscii ((CHAR8)Path[i + j]) != LowerAscii (Needle[j])) {
        break;
      }
    }
    if (Needle[j] == '\0') {
      return TRUE;
    }
  }
  return FALSE;
}

/*
 * One-shot software boot trigger via \SFBTRIG.TXT in the root of any writable
 * FAT32 boot volume (written from Android root by mounting unixnu_esp).
 * The file is deleted before executing, so it never repeats.
 * Commands:
 *   MENU   -> enter interactive Boot Menu
 *   MACOS  -> boot *UniXNU.efi and persist it as default via BDS native save
 *   NORMAL -> boot *ABL_normal.efi and persist it as default via BDS native save
 * Returns TRUE if interactive Boot Menu was requested.
 */
STATIC BOOLEAN
RunBootTriggerFile (VOID)
{
  EFI_HANDLE  *Volumes = NULL;
  UINTN       VolumeCount = 0;
  UINTN       Index;
  CHAR8       Buf[256];
  UINTN       Len = 0;
  BOOLEAN     Found = FALSE;
  UINTN       P = 0;

  ZeroMem (Buf, sizeof (Buf));

  if (EFI_ERROR (SfbLocateVolumes (&Volumes, &VolumeCount))) {
    return FALSE;
  }

  for (Index = 0; Index < VolumeCount && !Found; Index++) {
    EFI_FILE_PROTOCOL  *Root = NULL;
    EFI_FILE_PROTOCOL  *File = NULL;
    EFI_STATUS         Status;

    if (EFI_ERROR (SfbOpenVolumeRoot (Volumes[Index], &Root)) || Root == NULL) {
      continue;
    }

    Status = Root->Open (Root, &File, L"\\SFBTRIG.TXT",
                         EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE, 0);
    if (!EFI_ERROR (Status) && File != NULL) {
      Len = sizeof (Buf) - 1;
      if (EFI_ERROR (File->Read (File, &Len, Buf))) {
        Len = 0;
      }
      File->Close (File);

      if (!EFI_ERROR (Root->Open (Root, &File, L"\\SFBTRIG.TXT",
                                 EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE, 0)) &&
          File != NULL) {
        File->Delete (File);
      }
      Root->Close (Root);
      Found = TRUE;
      break;
    }

    Root->Close (Root);
  }

  FreePool (Volumes);

  if (!Found) {
    return FALSE;
  }

  Buf[sizeof (Buf) - 1] = '\0';
  while (P < Len &&
         (Buf[P] == ' ' || Buf[P] == '\t' || Buf[P] == '\r' || Buf[P] == '\n')) {
    P++;
  }

  DEBUG ((EFI_D_INFO, "SFB: boot trigger file command: '%a'\n", &Buf[P]));

  if (PrefixEqCi (&Buf[P], "MACOS") || PrefixEqCi (&Buf[P], "NORMAL")) {
    SFB_MENU_STATE  Menu;
    UINTN           MIndex;
    SFB_BOOT_ENTRY  *Target = NULL;

    SfbBuildMenu (&Menu);
    for (MIndex = 0; MIndex < Menu.Count; MIndex++) {
      SFB_BOOT_ENTRY  *E = &Menu.Entry[MIndex];
      if (E->Kind != SfbEntryEfiFile) {
        continue;
      }
      if (PrefixEqCi (&Buf[P], "MACOS") &&
          PathHasAsciiCi (E->Path, "UniXNU.efi")) {
        Target = E;
        break;
      }
      if (PrefixEqCi (&Buf[P], "NORMAL") &&
          PathHasAsciiCi (E->Path, "ABL_normal.efi")) {
        Target = E;
        break;
      }
    }

    if (Target != NULL) {
      SfbLaunchEntry (Target, FALSE, TRUE);
    }
    SfbFreeMenu (&Menu);
    return FALSE;
  }

  return TRUE;
}

EFI_STATUS EFIAPI  __attribute__ ( (no_sanitize ("safe-stack")))
LinuxLoaderEntry (IN EFI_HANDLE ImageHandle, IN EFI_SYSTEM_TABLE *SystemTable)
{

  EFI_STATUS Status;

   /* Update stack check guard with random value for better security */
  /* SilentMode Boot */
  /* MultiSlot Boot */
  /* Flashless Boot */
  EFI_MEM_CARDINFO_PROTOCOL *CardInfo = NULL;
  /* set ROT, BootState and VBH only once per boot*/

  /* RED = entry point reached */

  DEBUG ((EFI_D_INFO, "Loader Build Info: %a %a\n", __DATE__, __TIME__));
  DEBUG ((EFI_D_VERBOSE, "LinuxLoader Load Address to debug ABL: 0x%llx\n",
         (UINTN)LinuxLoaderEntry & (~ (0xFFF))));
  DEBUG ((EFI_D_VERBOSE, "LinuxLoaderEntry Address: 0x%llx\n",
         (UINTN)LinuxLoaderEntry));

  Status = InitThreadUnsafeStack ();

  if (Status != EFI_SUCCESS) {
    DEBUG ((EFI_D_ERROR, "Unable to Allocate memory for Unsafe Stack: %r\n",
            Status));
    goto stack_guard_update_default;
  }


  /* Check if memory card is present; goto flashless if not */
  Status = gBS->LocateProtocol (&gEfiMemCardInfoProtocolGuid, NULL,
                                  (VOID **)&CardInfo);

  Status = EnumeratePartitions ();

  if (EFI_ERROR (Status)) {
    DEBUG ((EFI_D_ERROR, "LinuxLoader: Could not enumerate partitions: %r\n",
            Status));
    /* Leave the partition table alone; it was never populated. */
  } else {
    UpdatePartitionEntries ();
  }

  {
    UINT8   MenuRequested = 0;
    BOOLEAN AutoFastboot = FALSE;
    BOOLEAN AutoAndroid = FALSE;

    /*
     * One-shot software triggers (OPD2515):
     * - ResetReason == 0x3d (sdam@7148 bits[7:1] = 0x3d, raw 0x7a):
     *     clear immediately and jump directly to GBL Fastboot without
     *     waiting for Volume Up or running/altering the default boot entry.
     * - ResetReason == 0x3e (sdam@7148 bits[7:1] = 0x3e, raw 0x7c):
     *     clear immediately and one-shot launch Normal Boot (ABL_normal.efi)
     *     with Temporary=TRUE so the saved default (e.g. macOS 27.3) is
     *     preserved for subsequent reboots.
     */
    {
      EFI_RESETREASON_PROTOCOL *RstIf = NULL;
      UINT32 ResetReason = 0;
      if (!EFI_ERROR (gBS->LocateProtocol (&gEfiResetReasonProtocolGuid, NULL,
                                           (VOID **)&RstIf)) &&
          RstIf != NULL &&
          RstIf->Revision >= EFI_RESETREASON_PROTOCOL_REVISION &&
          !EFI_ERROR (RstIf->GetResetReason (RstIf, &ResetReason, NULL, NULL))) {
        if (ResetReason == 0x3d) {
          (VOID)RstIf->ClearResetReason (RstIf);
          AutoFastboot = TRUE;
          DEBUG ((EFI_D_INFO, "SFB: one-shot reset_reason=0x3d -> direct fastboot\n"));
        } else if (ResetReason == 0x3e) {
          (VOID)RstIf->ClearResetReason (RstIf);
          AutoAndroid = TRUE;
          DEBUG ((EFI_D_INFO, "SFB: one-shot reset_reason=0x3e -> normal boot (Android)\n"));
        }
      }
    }

    if (!AutoFastboot && !AutoAndroid) {
      /*
       * Scan for Volume Up held at power-on FIRST, before any other init disturbs
       * the console input. WaitForVolumeUpKey flushes stale input and then waits
       * for a genuine Volume Up press, skipping every other key (notably the
       * power key used to switch the device on) rather than being fooled by it.
       * Volume Up (the official recovery key slot) opens the boot menu; no Volume
       * Up within the window launches the saved default entry.
       */
      MenuRequested = WaitForVolumeUpKey (2000);
      DEBUG ((EFI_D_INFO, "SFB: power-on volume-up detected=%u\n", MenuRequested));
    }

    /*
     * Now bring up the embedded FAT/USB stack so both the default entry and the
     * menu can see every FAT32 volume, including one on a USB drive.
     */
    Status = SfbStartFatStack ();
    if (EFI_ERROR (Status)) {
      /* Not fatal: the menu still offers fastboot and the program selector. */
      DEBUG ((EFI_D_ERROR, "Unable to start the FAT stack: %r\n", Status));
    }

    if (!AutoFastboot && !AutoAndroid && RunBootTriggerFile ()) {
      MenuRequested = 1;
    }

    if (!AutoFastboot && !AutoAndroid && !MenuRequested) {
      /* Last-chance non-blocking check after ConnectController in SfbStartFatStack
       * has brought up all console/keypad drivers. */
      MenuRequested = ScanPendingVolumeUp ();
    }

    if (AutoFastboot) {
      SfbShowFastbootMode ();
    } else {
      if (AutoAndroid) {
        /* One-shot boot into Android (ABL_normal.efi) without altering default.
         * Only returns if not found or launch failed -> drops into boot menu. */
        SfbLaunchNormalBootEntry ();
      } else if (!MenuRequested) {
        /* No menu key: boot the saved default. This does not return on success;
         * it only comes back if there is no saved default or the launch failed,
         * in which case the menu is shown so the user is never stranded. */
        SfbLaunchDefaultEntry ();
      }

      /*
       * Reached here because the menu was requested, or there was no default to
       * boot. Announce it and hold briefly so a still-held volume key is released
       * before the menu takes input, then run the menu. It only returns TRUE when
       * the user picked fastboot.
       */
      SfbShowEnteringMenu ();
      if (!SfbRunBootMenu ()) {
        Status = EFI_SUCCESS;
        goto stack_guard_update_default;
      }

      SfbShowFastbootMode ();
      DEBUG ((EFI_D_INFO, "Boot menu requested fastboot\n"));
    }
  }

#ifdef AUTO_VIRT_ABL
  DEBUG ((EFI_D_INFO, "Rebooting the device.\n"));
  RebootDevice (NORMAL_MODE);
#endif
  DEBUG ((EFI_D_INFO, "Launching fastboot\n"));
  Status = FastbootInitialize ();
  if (EFI_ERROR (Status)) {
    DEBUG ((EFI_D_ERROR, "Failed to Launch Fastboot App: %d\n", Status));
    goto stack_guard_update_default;
  }

stack_guard_update_default:
  /*Update stack check guard with defualt value then return*/
  __stack_chk_guard = DEFAULT_STACK_CHK_GUARD;

  DeInitThreadUnsafeStack ();

  return Status;
}
