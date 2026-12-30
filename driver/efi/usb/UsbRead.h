// SPDX-License-Identifier: BSD-2-Clause-Patent
// Used only by the removable-media build of DarwinBoot. The firmware
// supplies the file position. Never seek back or accept an early EOF.
#pragma once
STATIC
EFI_STATUS
UsbReadFileBody (EFI_FILE_PROTOCOL *File, VOID *Data, UINTN Size)
{
  UINTN       Offset;
  UINTN       Request;
  UINTN       Actual;
  EFI_STATUS  Status;

  Offset = 0;
  while (Offset < Size) {
    Request = MIN (Size - Offset, SIZE_256KB);
    Actual = Request;
    Status = File->Read (File, &Actual, (UINT8 *)Data + Offset);
    if (EFI_ERROR (Status)) {
      return Status;
    }
    if ((Actual == 0) || (Actual > Request)) {
      return EFI_DEVICE_ERROR;
    }
    Offset += Actual;
    if ((Offset == Size) || (Offset / SIZE_16MB != (Offset - Actual) / SIZE_16MB)) {
      Print (L"[USB] %lu / %lu KiB\n", (UINT64)(Offset >> 10), (UINT64)(Size >> 10));
    }
  }
  return EFI_SUCCESS;
}
