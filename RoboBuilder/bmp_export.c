#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#include "bmp_export.h"

int bmp_to_csv(const char *bmpPath, const char *csvPath)
{
    FILE *bmp = fopen(bmpPath, "rb");
    if (!bmp) return 0;

    BMPFILEHEADER fileHeader;
    BMPINFOHEADER infoHeader;

    if (fread(&fileHeader, sizeof(fileHeader), 1, bmp) != 1 ||
        fread(&infoHeader, sizeof(infoHeader), 1, bmp) != 1)
    {
        fclose(bmp);
        return 0;
    }

    if (infoHeader.biBitCount != 24 || fileHeader.bfType != 0x4D42) {
        fclose(bmp);
        return 0;
    }

    int width = infoHeader.biWidth;
    int height = abs(infoHeader.biHeight);

    int rowSize = ((width * 3 + 3) / 4) * 4;

    uint8_t *row = (uint8_t*)malloc(rowSize);
    if (!row) {
        fclose(bmp);
        return 0;
    }

    FILE *csv = fopen(csvPath, "w");
    if (!csv) {
        free(row);
        fclose(bmp);
        return 0;
    }

    fprintf(csv, "x,y,r,g,b\n");

    fseek(bmp, fileHeader.bfOffBits, SEEK_SET);

    for (int y = height - 1; y >= 0; y--) {

        if (fread(row, 1, rowSize, bmp) != rowSize)
            break;

        for (int x = 0; x < width; x++) {
            uint8_t b = row[x * 3 + 0];
            uint8_t g = row[x * 3 + 1];
            uint8_t r = row[x * 3 + 2];

            if (r || g || b) {
                fprintf(csv, "%d,%d,%u,%u,%u\n", x, y, r, g, b);
            }
        }
    }

    fclose(csv);
    fclose(bmp);
    free(row);

    return 1;
}

// ======================================================================
// Recording: animated GIF and PNG writers (used by canvas.c's Record button)
// ======================================================================

// ---- GIF ----
// Fixed 256-colour palette: a 6x6x6 colour cube + 40 greys. Each pixel is
// mapped through a 32x32x32 lookup table (nearest palette colour).
struct GifWriter
{
    FILE* f;
    int w, h;
    unsigned char pal[256][3];
    unsigned char* lut;          // 32768 entries
    unsigned char* written;      // what the viewer shows after the last written frame
    unsigned char* pending;      // newest frame, not written yet (its length is unknown)
    unsigned int pendingTime;
    int havePending, haveWritten, frames;
    unsigned short* tree;        // LZW dictionary, 4096 x 256
};

static void gifPut16(FILE* f, int v) { fputc(v & 255, f); fputc((v >> 8) & 255, f); }

GifWriter* gifOpen(const char* path, int width, int height)
{
    GifWriter* g = (GifWriter*)calloc(1, sizeof(GifWriter));
    if (!g) return NULL;
    g->w = width; g->h = height;
    size_t n = (size_t)width * (size_t)height;
    g->lut = (unsigned char*)malloc(32768);
    g->written = (unsigned char*)malloc(n);
    g->pending = (unsigned char*)malloc(n);
    g->tree = (unsigned short*)malloc(4096 * 256 * sizeof(unsigned short));
    g->f = fopen(path, "wb");
    if (!g->f || !g->lut || !g->written || !g->pending || !g->tree)
    {
        if (g->f) fclose(g->f);
        free(g->lut); free(g->written); free(g->pending); free(g->tree); free(g);
        return NULL;
    }

    int k = 0;
    for (int r = 0; r < 6; r++)
        for (int gg = 0; gg < 6; gg++)
            for (int b = 0; b < 6; b++, k++)
            { g->pal[k][0] = (unsigned char)(r * 51); g->pal[k][1] = (unsigned char)(gg * 51); g->pal[k][2] = (unsigned char)(b * 51); }
    for (int i = 0; k < 256; i++, k++)      // greys between the cube's own grey steps
    {
        int v = (i * 255 + 20) / 40; if (v % 51 == 0) v += 3; if (v > 255) v = 252;
        g->pal[k][0] = g->pal[k][1] = g->pal[k][2] = (unsigned char)v;
    }
    for (int i = 0; i < 32768; i++)
    {
        int r = ((i >> 10) & 31) * 255 / 31, gg = ((i >> 5) & 31) * 255 / 31, b = (i & 31) * 255 / 31;
        int best = 0, bestD = 1 << 30;
        for (int p = 0; p < 256; p++)
        {
            int dr = r - g->pal[p][0], dg = gg - g->pal[p][1], db = b - g->pal[p][2];
            int d = 3 * dr * dr + 4 * dg * dg + 2 * db * db;
            if (d < bestD) { bestD = d; best = p; }
        }
        g->lut[i] = (unsigned char)best;
    }

    fwrite("GIF89a", 1, 6, g->f);
    gifPut16(g->f, width); gifPut16(g->f, height);
    fputc(0xF7, g->f); fputc(0, g->f); fputc(0, g->f);     // global table, 256 colours
    fwrite(g->pal, 1, 768, g->f);
    // Loop forever (NETSCAPE2.0)
    fputc(0x21, g->f); fputc(0xFF, g->f); fputc(11, g->f); fwrite("NETSCAPE2.0", 1, 11, g->f);
    fputc(3, g->f); fputc(1, g->f); gifPut16(g->f, 0); fputc(0, g->f);
    return g;
}

typedef struct { FILE* f; unsigned int bits; int nbits; unsigned char block[256]; int blen; } GifBits;

static void gifBitsFlushBlock(GifBits* s)
{
    if (s->blen == 0) return;
    fputc(s->blen, s->f); fwrite(s->block, 1, (size_t)s->blen, s->f); s->blen = 0;
}
static void gifWriteCode(GifBits* s, unsigned int code, int size)
{
    s->bits |= code << s->nbits; s->nbits += size;
    while (s->nbits >= 8)
    {
        s->block[s->blen++] = (unsigned char)(s->bits & 255);
        s->bits >>= 8; s->nbits -= 8;
        if (s->blen == 255) gifBitsFlushBlock(s);
    }
}

// LZW-compressed image data for the rectangle (x0,y0)-(x1,y1) of idx.
static void gifWriteLzw(GifWriter* g, const unsigned char* idx, int x0, int y0, int x1, int y1)
{
    const int minCode = 8, clearCode = 256;
    GifBits s; memset(&s, 0, sizeof(s)); s.f = g->f;
    fputc(minCode, g->f);
    int codeSize = minCode + 1;
    unsigned int maxCode = clearCode + 1;
    memset(g->tree, 0, 4096 * 256 * sizeof(unsigned short));
    gifWriteCode(&s, clearCode, codeSize);
    int cur = -1;
    for (int y = y0; y < y1; y++)
    {
        const unsigned char* row = idx + (size_t)y * (size_t)g->w;
        for (int x = x0; x < x1; x++)
        {
            int c = row[x];
            if (cur < 0) { cur = c; continue; }
            unsigned short nx = g->tree[cur * 256 + c];
            if (nx) { cur = nx; continue; }
            gifWriteCode(&s, (unsigned int)cur, codeSize);
            g->tree[cur * 256 + c] = (unsigned short)(++maxCode);
            if (maxCode >= (1u << codeSize)) codeSize++;
            if (maxCode == 4095)
            {
                gifWriteCode(&s, clearCode, codeSize);
                memset(g->tree, 0, 4096 * 256 * sizeof(unsigned short));
                codeSize = minCode + 1;
                maxCode = clearCode + 1;
            }
            cur = c;
        }
    }
    gifWriteCode(&s, (unsigned int)cur, codeSize);
    gifWriteCode(&s, clearCode, codeSize);
    gifWriteCode(&s, clearCode + 1, minCode + 1);
    while (s.nbits > 0) gifWriteCode(&s, 0, 1);   // pad to a full byte
    gifBitsFlushBlock(&s);
    fputc(0, g->f);
}

// Writes the pending frame, shown for delayMs: only the rectangle that
// differs from what is already on screen.
static void gifWritePending(GifWriter* g, unsigned int delayMs)
{
    int x0 = 0, y0 = 0, x1 = g->w, y1 = g->h;
    if (g->haveWritten)
    {
        x0 = g->w; y0 = g->h; x1 = 0; y1 = 0;
        for (int y = 0; y < g->h; y++)
        {
            const unsigned char* a = g->pending + (size_t)y * g->w;
            const unsigned char* b = g->written + (size_t)y * g->w;
            if (memcmp(a, b, (size_t)g->w) == 0) continue;
            if (y < y0) y0 = y;
            y1 = y + 1;
            int l = 0; while (a[l] == b[l]) l++;
            int r = g->w - 1; while (a[r] == b[r]) r--;
            if (l < x0) x0 = l;
            if (r + 1 > x1) x1 = r + 1;
        }
        if (x1 <= x0) { x0 = 0; y0 = 0; x1 = 1; y1 = 1; }   // unchanged: a 1-pixel frame carries the delay
    }
    unsigned int cs = (delayMs + 5) / 10; if (cs < 2) cs = 2; if (cs > 65535) cs = 65535;
    fputc(0x21, g->f); fputc(0xF9, g->f); fputc(4, g->f);
    fputc(1 << 2, g->f);                 // disposal: leave in place
    gifPut16(g->f, (int)cs); fputc(0, g->f); fputc(0, g->f);
    fputc(0x2C, g->f);
    gifPut16(g->f, x0); gifPut16(g->f, y0); gifPut16(g->f, x1 - x0); gifPut16(g->f, y1 - y0);
    fputc(0, g->f);
    gifWriteLzw(g, g->pending, x0, y0, x1, y1);
    memcpy(g->written, g->pending, (size_t)g->w * (size_t)g->h);
    g->haveWritten = 1;
    g->frames++;
}

int gifAddFrame(GifWriter* g, const unsigned char* rgb, unsigned int timeMs)
{
    if (!g) return 0;
    size_t n = (size_t)g->w * (size_t)g->h;
    unsigned char* tmp = g->havePending ? (unsigned char*)malloc(n) : g->pending;
    if (!tmp) return 0;
    for (size_t i = 0; i < n; i++)
    {
        const unsigned char* p = rgb + i * 3;
        tmp[i] = g->lut[((p[0] >> 3) << 10) | ((p[1] >> 3) << 5) | (p[2] >> 3)];
    }
    if (g->havePending)
    {
        if (memcmp(tmp, g->pending, n) == 0) { free(tmp); return 1; }   // same picture: pending just lasts longer
        gifWritePending(g, timeMs - g->pendingTime);
        memcpy(g->pending, tmp, n);
        free(tmp);
    }
    g->havePending = 1;
    g->pendingTime = timeMs;
    return 1;
}

int gifClose(GifWriter* g, unsigned int endTimeMs)
{
    if (!g) return 0;
    if (g->havePending)
        gifWritePending(g, endTimeMs > g->pendingTime + 100 ? endTimeMs - g->pendingTime : 100);
    fputc(0x3B, g->f);
    fclose(g->f);
    int frames = g->frames;
    free(g->lut); free(g->written); free(g->pending); free(g->tree); free(g);
    return frames;
}

// ---- PNG ----
// Rows use the "Sub" filter (a run of equal pixels becomes zeros), then a
// small deflate: fixed Huffman codes, literals plus runs (back-references
// at distance 1), which is enough for the app's mostly plain frames.

static unsigned int pngCrcTable[256];
static void pngCrcInit(void)
{
    if (pngCrcTable[1]) return;
    for (unsigned int n = 0; n < 256; n++)
    {
        unsigned int c = n;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        pngCrcTable[n] = c;
    }
}
static unsigned int pngCrc(unsigned int crc, const unsigned char* p, size_t n)
{
    for (size_t i = 0; i < n; i++) crc = pngCrcTable[(crc ^ p[i]) & 255] ^ (crc >> 8);
    return crc;
}

typedef struct { unsigned char* buf; size_t len, cap; unsigned int bits; int nbits; } PngOut;

static int pngOutByte(PngOut* o, unsigned char b)
{
    if (o->len == o->cap)
    {
        size_t nc = o->cap ? o->cap * 2 : 65536;
        unsigned char* nb = (unsigned char*)realloc(o->buf, nc);
        if (!nb) return 0;
        o->buf = nb; o->cap = nc;
    }
    o->buf[o->len++] = b;
    return 1;
}
static void pngBits(PngOut* o, unsigned int v, int n)        // LSB first
{
    o->bits |= v << o->nbits; o->nbits += n;
    while (o->nbits >= 8) { pngOutByte(o, (unsigned char)(o->bits & 255)); o->bits >>= 8; o->nbits -= 8; }
}
static void pngHuff(PngOut* o, unsigned int code, int n)     // Huffman codes go MSB first
{
    unsigned int r = 0;
    for (int i = 0; i < n; i++) r |= ((code >> i) & 1) << (n - 1 - i);
    pngBits(o, r, n);
}
static void pngSym(PngOut* o, int v)                          // fixed literal/length code
{
    if (v < 144)      pngHuff(o, 0x30 + v, 8);
    else if (v < 256) pngHuff(o, 0x190 + (v - 144), 9);
    else if (v < 280) pngHuff(o, v - 256, 7);
    else              pngHuff(o, 0xC0 + (v - 280), 8);
}
static void pngRun(PngOut* o, int len)                        // back-reference, distance 1, 3..258
{
    static const int base[29] = { 3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258 };
    static const int extra[29] = { 0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0 };
    int i = 28;
    while (base[i] > len) i--;
    pngSym(o, 257 + i);
    if (extra[i]) pngBits(o, (unsigned int)(len - base[i]), extra[i]);
    pngHuff(o, 0, 5);                                         // distance code 0 = distance 1
}

static void pngChunk(FILE* f, const char* type, const unsigned char* data, size_t n)
{
    unsigned char hdr[8] = { (unsigned char)(n >> 24), (unsigned char)(n >> 16), (unsigned char)(n >> 8), (unsigned char)n,
                             (unsigned char)type[0], (unsigned char)type[1], (unsigned char)type[2], (unsigned char)type[3] };
    fwrite(hdr, 1, 8, f);
    if (n) fwrite(data, 1, n, f);
    unsigned int c = pngCrc(0xFFFFFFFFu, hdr + 4, 4);
    c = pngCrc(c, data, n) ^ 0xFFFFFFFFu;
    unsigned char t[4] = { (unsigned char)(c >> 24), (unsigned char)(c >> 16), (unsigned char)(c >> 8), (unsigned char)c };
    fwrite(t, 1, 4, f);
}

int pngWriteRGB(const char* path, const unsigned char* rgb, int width, int height)
{
    pngCrcInit();
    size_t stride = (size_t)width * 3, rawLen = (stride + 1) * (size_t)height;
    unsigned char* raw = (unsigned char*)malloc(rawLen);
    if (!raw) return 0;
    for (int y = 0; y < height; y++)
    {
        unsigned char* d = raw + (stride + 1) * (size_t)y;
        const unsigned char* s = rgb + stride * (size_t)y;
        d[0] = 1;   // Sub
        for (size_t x = 0; x < stride; x++)
            d[1 + x] = (unsigned char)(s[x] - (x >= 3 ? s[x - 3] : 0));
    }

    PngOut o; memset(&o, 0, sizeof(o));
    pngOutByte(&o, 0x78); pngOutByte(&o, 0x01);             // zlib header
    pngBits(&o, 1, 1); pngBits(&o, 1, 2);                     // one final block, fixed Huffman
    unsigned int a1 = 1, a2 = 0;
    size_t i = 0;
    while (i < rawLen)
    {
        unsigned char b = raw[i];
        pngSym(&o, b);                                        // first byte of a run is a literal
        a1 = (a1 + b) % 65521; a2 = (a2 + a1) % 65521;
        i++;
        size_t run = 0;
        while (i + run < rawLen && raw[i + run] == b && run < 258) run++;
        if (run >= 3)
        {
            pngRun(&o, (int)run);
            for (size_t k = 0; k < run; k++) { a1 = (a1 + b) % 65521; a2 = (a2 + a1) % 65521; }
            i += run;
        }
    }
    pngSym(&o, 256);                                          // end of block
    if (o.nbits) pngBits(&o, 0, 8 - o.nbits);
    unsigned int ad = (a2 << 16) | a1;
    pngOutByte(&o, (unsigned char)(ad >> 24)); pngOutByte(&o, (unsigned char)(ad >> 16));
    pngOutByte(&o, (unsigned char)(ad >> 8));  pngOutByte(&o, (unsigned char)ad);
    free(raw);

    FILE* f = fopen(path, "wb");
    if (!f || !o.buf) { if (f) fclose(f); free(o.buf); return 0; }
    static const unsigned char sig[8] = { 137, 80, 78, 71, 13, 10, 26, 10 };
    fwrite(sig, 1, 8, f);
    unsigned char ihdr[13] = { (unsigned char)(width >> 24), (unsigned char)(width >> 16), (unsigned char)(width >> 8), (unsigned char)width,
                               (unsigned char)(height >> 24), (unsigned char)(height >> 16), (unsigned char)(height >> 8), (unsigned char)height,
                               8, 2, 0, 0, 0 };
    pngChunk(f, "IHDR", ihdr, 13);
    pngChunk(f, "IDAT", o.buf, o.len);
    pngChunk(f, "IEND", NULL, 0);
    int ok = (ferror(f) == 0);
    fclose(f);
    free(o.buf);
    return ok;
}
