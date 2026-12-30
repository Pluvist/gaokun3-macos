// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define STATIC static
#define VOID void
#define EFI_SUCCESS 0
#define EFI_DEVICE_ERROR 7
#define EFI_ERROR(S) ((S) != EFI_SUCCESS)
#define SIZE_256KB (256U << 10)
#define SIZE_16MB (16U << 20)
#define MIN(A, B) ((A) < (B) ? (A) : (B))
#define Print(...) ((void)0)
typedef uint8_t UINT8;
typedef uint64_t UINT64;
typedef size_t UINTN;
typedef int EFI_STATUS;
typedef struct File EFI_FILE_PROTOCOL;
struct File {
  EFI_STATUS (*Read)(struct File *, UINTN *, void *);
  UINTN offset, calls, mode;
};
#include "UsbRead.h"

static UINT8 data[SIZE_16MB + 7];
static int readChunk(struct File *f, size_t *n, void *p) {
  assert(*n && *n <= SIZE_256KB && *n <= sizeof(data) - f->offset);
  assert(p == data + f->offset);
  if (++f->calls == 2) {
    switch (f->mode) {
      case 1: *n = 3; break;
      case 2: *n = 0; break;
      case 3: ++*n; return 0;
      case 4: return 31;
    }
  }
  memset(p, 37, *n);
  f->offset += *n;
  return EFI_SUCCESS;
}
// Minimal GOP fixture. The production build calls DarwinBoot's original
// validator both before and after a mode change.
#define EFI_COMPROMISED_DATA 33
#define PixelBlueGreenRedReserved8BitPerColor 1
typedef struct {
  unsigned HorizontalResolution, VerticalResolution, PixelsPerScanLine, PixelFormat;
} EFI_GRAPHICS_OUTPUT_MODE_INFORMATION;
struct Mode {
  EFI_GRAPHICS_OUTPUT_MODE_INFORMATION *Info;
  UINTN SizeOfInfo;
  unsigned Mode;
  UINT64 FrameBufferBase;
};
typedef struct Gop EFI_GRAPHICS_OUTPUT_PROTOCOL;
struct Gop {
  struct Mode *Mode, *native;
  int (*SetMode)(struct Gop *, unsigned);
  unsigned calls;
};
static int selectNative(struct Gop *gop, unsigned mode) {
  assert(mode == 0);
  ++gop->calls;
  if (!gop->native) return EFI_DEVICE_ERROR;
  gop->Mode = gop->native;
  return EFI_SUCCESS;
}
static int DarwinBootVideoFromGop(struct Gop *gop, UINT64 video[6]) {
  memset(video, 0, sizeof(UINT64)*6);
  if (!gop->Mode || !gop->Mode->Info || !gop->Mode->FrameBufferBase ||
      gop->Mode->SizeOfInfo < sizeof(*gop->Mode->Info)) return EFI_COMPROMISED_DATA;
  video[0] = gop->Mode->FrameBufferBase;
  return EFI_SUCCESS;
}
#include "GaokunGop.h"

static void testDisplayDxe(void) {
  EFI_GRAPHICS_OUTPUT_MODE_INFORMATION shadow = {2560,1600,2560,1}, panel = {1600,2560,1600,1};
  struct Mode rotated = {&shadow,sizeof(shadow),7,0}, native = {&panel,sizeof(panel),0,0};
  struct Gop gop = {&rotated,&native,selectNative,0};
  UINT64 video[6];
  assert(GaokunUsbBootVideo(&gop, video) == EFI_SUCCESS && gop.calls == 1);
  assert(video[0]==0xc6200000 && video[2]==6400 && video[3]==1600 && video[4]==2560);
  assert(video[5]==32 && video[2]*video[4] <= 0x2400000);
  native.FrameBufferBase = 0xc6300000;
  assert(GaokunUsbBootVideo(&gop, video) == EFI_SUCCESS && video[0]==0xc6300000 && gop.calls==1);
  native.FrameBufferBase = 0;
  panel.PixelsPerScanLine=4096;
  assert(GaokunUsbBootVideo(&gop, video) == EFI_COMPROMISED_DATA && video[0]==0);
  gop.Mode=&rotated;
  gop.native=NULL;
  assert(GaokunUsbBootVideo(&gop, video) == EFI_DEVICE_ERROR && gop.calls==2);
  shadow.PixelFormat=0;
  assert(GaokunUsbBootVideo(&gop, video) == EFI_COMPROMISED_DATA && gop.calls==2);
  shadow.PixelFormat=1;
  shadow.HorizontalResolution=1920;
  assert(GaokunUsbBootVideo(&gop, video) == EFI_COMPROMISED_DATA && gop.calls==2);
}

int main(void) {
  testDisplayDxe();
  puts("PASS USB DisplayDxe rotation, zero base, native GOP and rejection cases");
  for (unsigned mode = 0; mode < 5; ++mode) {
    struct File f = {readChunk, 0, 0, mode};
    int result = UsbReadFileBody(&f, data, sizeof(data));
    if (mode < 2) {
      assert(!result && f.offset == sizeof(data) && data[sizeof(data)-1] == 37);
    } else {
      assert(f.calls == 2 && f.offset == SIZE_256KB);
      assert(result == (mode == 4 ? 31 : EFI_DEVICE_ERROR));
    }
  }
  puts("PASS USB EFI bounded reads, short reads and firmware failures");
}
