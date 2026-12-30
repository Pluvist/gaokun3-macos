// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adapted from Gaokun3-UniXNU 6913282, integration/DarwinBoot.patch,
// ReadBootVideo. Only the MateBook's known DisplayDxe modes may use the
// UEFIPLAT.CFG Display Reserved fallback (GaokunDsiProbe.h).
#pragma once

STATIC
EFI_STATUS
GaokunUsbBootVideo (EFI_GRAPHICS_OUTPUT_PROTOCOL *Gop, UINT64 Video[6])
{
  EFI_GRAPHICS_OUTPUT_MODE_INFORMATION *Info;
  EFI_STATUS                           Status;

  Status = DarwinBootVideoFromGop (Gop, Video);
  if (Status != EFI_COMPROMISED_DATA || Gop->Mode == NULL ||
      Gop->Mode->Info == NULL || Gop->Mode->SizeOfInfo < sizeof (*Info) ||
      Gop->Mode->FrameBufferBase != 0) {
    return Status;
  }

  Info = Gop->Mode->Info;
  if (Info->PixelFormat != PixelBlueGreenRedReserved8BitPerColor) {
    return Status;
  }
  // The landscape GOP is a rotated shadow. Switch first, then reacquire
  // Mode and Info because the firmware may replace both allocations.
  if (Gop->Mode->Mode != 0) {
    if (Info->HorizontalResolution != 2560 || Info->VerticalResolution != 1600 ||
        Gop->SetMode == NULL) {
      return Status;
    }
    Print (L"[USB] DisplayDxe mode %u has no framebuffer, selecting native mode\n",
           Gop->Mode->Mode);
    Status = Gop->SetMode (Gop, 0);
    if (EFI_ERROR (Status)) { return Status; }
    Status = DarwinBootVideoFromGop (Gop, Video);
    if (!EFI_ERROR (Status)) { return EFI_SUCCESS; }
  }
  if (Status != EFI_COMPROMISED_DATA || Gop->Mode == NULL ||
      Gop->Mode->Mode != 0 || Gop->Mode->FrameBufferBase != 0 ||
      Gop->Mode->SizeOfInfo < sizeof (*Info) || Gop->Mode->Info == NULL) {
    return Status;
  }
  Info = Gop->Mode->Info;
  if (Info->PixelFormat != PixelBlueGreenRedReserved8BitPerColor ||
      Info->HorizontalResolution != 1600 || Info->VerticalResolution != 2560 ||
      Info->PixelsPerScanLine != 1600) {
    return Status;
  }
  // Bound the fallback to the native linear mode. Keep the entire 36 MiB
  // carveout reserved from the kernel's outside-memory adoption.
  Video[0] = 0xc6200000ULL;
  Video[1] = 1;
  Video[2] = (UINT64)Info->PixelsPerScanLine * 4;
  Video[3] = Info->HorizontalResolution;
  Video[4] = Info->VerticalResolution;
  Video[5] = 32;
  Print (L"[USB] Using native Display Reserved framebuffer\n");
  return EFI_SUCCESS;
}
