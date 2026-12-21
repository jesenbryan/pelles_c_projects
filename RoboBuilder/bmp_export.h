#pragma once

#include <stdint.h>

#pragma pack(push, 1)

typedef struct {
    uint16_t bfType;
    uint32_t bfSize;
    uint16_t bfReserved1;
    uint16_t bfReserved2;
    uint32_t bfOffBits;
} BMPFILEHEADER;

typedef struct {
    uint32_t biSize;
    int32_t  biWidth;
    int32_t  biHeight;
    uint16_t biPlanes;
    uint16_t biBitCount;
    uint32_t biCompression;
    uint32_t biSizeImage;
    int32_t  biXPelsPerMeter;
    int32_t  biYPelsPerMeter;
    uint32_t biClrUsed;
    uint32_t biClrImportant;
} BMPINFOHEADER;

#pragma pack(pop)

int bmp_to_csv(const char *bmpPath, const char *csvPath);

// ---- Recording (Simulation "Record" button, canvas.c record*) ----
// Animated GIF, written frame by frame. Frames are top-down RGB, 3 bytes per
// pixel, all of the size given to gifOpen. Only the part that changed since
// the last frame is stored, and identical frames are merged.
typedef struct GifWriter GifWriter;
GifWriter* gifOpen(const char* path, int width, int height);
int  gifAddFrame(GifWriter* g, const unsigned char* rgb, unsigned int timeMs);
int  gifClose(GifWriter* g, unsigned int endTimeMs);   // writes the last frame; returns frames written

// One PNG (top-down RGB, 3 bytes per pixel), losslessly compressed.
int pngWriteRGB(const char* path, const unsigned char* rgb, int width, int height);
