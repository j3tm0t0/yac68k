// The program of game.inc, made with m68k-elf-gcc 13.5:
//   m68k-elf-gcc -m68060 -msoft-float -O2 -ffreestanding -nostdlib -static -Wl,-Ttext=0x1000 -Wl,-e,start
//       -Wl,--defsym=sine=0x4000 ... game.c -lgcc -o game.elf      (order 0x4200, objs 0x4400, seed 0x4e00,
//       score 0x4e04, text 0x4e10, screen 0x10000, shapes 0x20000)
//   m68k-elf-objcopy -O binary -j .text game.elf game.bin
// A frame of a game, as a compiler writes it for the 68060: a road, scaled sprites, objects, a sort, text
typedef unsigned char u8; typedef unsigned short u16; typedef unsigned int u32; typedef short s16; typedef int s32;
#define W 256
#define H 128
extern u8 screen[H][W]; extern u8 shapes[16][32 * 32]; extern s16 sine[256];
struct Obj { s32 x, y, z; s16 vx, vy; u8 kind, state; u16 timer; struct Obj* next; };
extern struct Obj objs[64]; extern struct Obj* order[64]; extern u32 seed; extern u32 score; extern char text[64];
#define NI __attribute__((noinline))
static NI u32 rnd(void) { seed = seed * 1103515245u + 12345u; return seed >> 16; }
static NI void line(u8* d, int left, int right, u8 a, u8 b, u32 u, u32 du) {
    for (int x = 0; x < W; x++) {
        if (x < left || x >= right) d[x] = a; else { d[x] = (u & 0x8000) ? b : (u8)(b + 1); u += du; }
    }
}
static NI void road(int t) {
    for (int y = 0; y < H / 2; y++) {
        int w = 16 + y * 3 / 2, c = 128 + sine[(y * 2 + t) & 255] / 64;
        line(screen[H / 2 + y], c - w, c + w, (u8)((y + t) & 8 ? 3 : 4), 9, 0, 65536 / (w + 1));
    }
}
static NI void sprite(const u8* s, int sx, int sy, int size) {
    u32 step = (32u << 16) / size, v = 0;
    for (int y = 0; y < size; y++, v += step) {
        if (sy + y < 0 || sy + y >= H) continue;
        const u8* p = s + (v >> 16) * 32; u8* d = &screen[sy + y][0]; u32 u = 0;
        for (int x = 0; x < size; x++, u += step) {
            u8 c = p[u >> 16];
            if (c && (unsigned)(sx + x) < W) d[sx + x] = c;
        }
    }
}
static NI void move(struct Obj* o) {
    switch (o->state) {
    case 0: o->x += o->vx; o->y += o->vy; if (o->x < 0 || o->x > (W << 8)) o->vx = -o->vx; break;
    case 1: o->z -= 37; if (o->z < 256) { o->z = 4096; score += 10; } break;
    case 2: o->x += sine[o->timer & 255] >> 4; break;
    default: o->y += sine[(o->timer * 3) & 255] >> 5; break;
    }
    if (o->y < 0 || o->y > (H << 8)) o->vy = -o->vy;
    if (++o->timer > 300) { o->timer = 0; o->state = rnd() & 3; }
}
static NI void sort(int n) {
    for (int i = 1; i < n; i++) {
        struct Obj* k = order[i]; int j = i;
        while (j > 0 && order[j - 1]->z < k->z) { order[j] = order[j - 1]; j--; }
        order[j] = k;
    }
}
static NI char* number(char* p, u32 v) { char t[12]; int n = 0; do { t[n++] = '0' + v % 10; v /= 10; } while (v); while (n) *p++ = t[--n]; return p; }
void start(void) {
    seed = 1;
    for (int k = 0; k < 16; k++) for (int i = 0; i < 1024; i++) shapes[k][i] = (rnd() & 3) ? (u8)(k * 16 + (i & 15)) : 0;
    for (int i = 0; i < 256; i++) { int x = (i & 127) - 64; sine[i] = (s16)((4096 - x * x) * (i & 128 ? -1 : 1)); }
    for (int i = 0; i < 64; i++) { struct Obj* o = &objs[i]; o->x = rnd() & 0xffff; o->y = rnd() & 0x7fff; o->z = 256 + (rnd() & 4095);
        o->vx = (rnd() & 511) - 256; o->vy = (rnd() & 255) - 128; o->kind = i & 15; o->state = i & 3; o->timer = i * 4; order[i] = o; }
    for (int t = 0;; t++) {
        road(t);
        for (int i = 0; i < 64; i++) move(&objs[i]);
        sort(64);
        for (int i = 0; i < 24; i++) { struct Obj* o = order[i]; int size = 8 + (4096 / (o->z | 1)) * 3; if (size > 48) size = 48; sprite(shapes[o->kind], (o->x >> 8), (o->y >> 8), size); }
        *number(number(text, score), t) = 0;
    }
}
