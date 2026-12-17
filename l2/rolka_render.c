/* Renderer klatek rolki (17.12.2026): chmura punktow z czasem pojawienia sie, splaty z z-buforem, cieniowanie EDL,
   swiecaca trasa operatora. Klatki RGB24 na stdout (do ffmpeg).
   gcc -O3 -march=native -ffast-math -o rolka_render rolka_render.c -lm
   ./rolka_render punkty.bin trasa.bin W H < klatki.txt | ffmpeg -f rawvideo -pix_fmt rgb24 -s WxH -r 30 -i - ...
   klatki.txt: w kazdym wierszu: T cx cy cz lx ly lz fov_st rozmiar blysk trasa jasnosc
*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

typedef struct { float x, y, z; } V;
static V sub(V a, V b) { V r = {a.x - b.x, a.y - b.y, a.z - b.z}; return r; }
static V cr(V a, V b) { V r = {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; return r; }
static float dt(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V nrm(V a) { float l = sqrtf(dt(a, a)) + 1e-9f; V r = {a.x / l, a.y / l, a.z / l}; return r; }

int main(int argc, char **argv) {
    if (argc < 5) { fprintf(stderr, "uzycie: punkty.bin trasa.bin W H\n"); return 1; }
    int W = atoi(argv[3]), H = atoi(argv[4]);
    FILE *f = fopen(argv[1], "rb"); int N; fread(&N, 4, 1, f);
    float *P = malloc(12L * N); uint8_t *C = malloc(3L * N); float *TP = malloc(4L * N);
    fread(P, 4, 3L * N, f); fread(C, 1, 3L * N, f); fread(TP, 4, N, f); fclose(f);
    f = fopen(argv[2], "rb"); int M; fread(&M, 4, 1, f);
    float *TR = malloc(12L * M), *TT = malloc(4L * M); fread(TR, 4, 3L * M, f); fread(TT, 4, M, f); fclose(f);
    float *zb = malloc(4L * W * H); float *col = malloc(12L * W * H); uint8_t *out = malloc(3L * W * H);
    float *glow = malloc(12L * W * H);
    char line[512];
    while (fgets(line, sizeof line, stdin)) {
        float T, cx, cy, cz, lx, ly, lz, fov, sz, blysk, trasa, jas;
        if (sscanf(line, "%f %f %f %f %f %f %f %f %f %f %f %f", &T, &cx, &cy, &cz, &lx, &ly, &lz, &fov, &sz, &blysk, &trasa, &jas) != 12) continue;
        V c = {cx, cy, cz}, l = {lx, ly, lz}, up = {0, 0, 1};
        V fw = nrm(sub(l, c)); V rt = nrm(cr(fw, up)); V u = cr(rt, fw);
        float fpx = (H / 2.0f) / tanf(fov * (float)M_PI / 360.0f);
        for (long i = 0; i < (long)W * H; i++) { zb[i] = 1e9f; }
        memset(glow, 0, 12L * W * H);
        for (long i = 0; i < N; i++) {
            if (TP[i] > T) continue;
            V p = {P[3 * i] - c.x, P[3 * i + 1] - c.y, P[3 * i + 2] - c.z};
            float z = dt(p, fw); if (z < 0.2f) continue;
            float x = dt(p, rt), y = dt(p, u);
            float px = W / 2.0f + fpx * x / z, py = H / 2.0f - fpx * y / z;
            float r = sz * fpx / z; if (r < 0.7f) r = 0.7f; if (r > 6.f) r = 6.f;
            int ir = (int)ceilf(r); int x0 = (int)px, y0 = (int)py;
            if (x0 < -ir || x0 >= W + ir || y0 < -ir || y0 >= H + ir) continue;
            float age = T - TP[i]; float b = blysk > 0 ? expf(-age / blysk) : 0.f;   /* swiezy punkt rozblyskuje */
            float cr_ = C[3 * i] / 255.f, cg = C[3 * i + 1] / 255.f, cb = C[3 * i + 2] / 255.f;
            cr_ = cr_ + (1 - cr_) * b * 0.8f; cg = cg + (1 - cg) * b * 0.8f; cb = cb + (1 - cb) * b * 0.8f;
            float r2 = r * r;
            for (int dy = -ir; dy <= ir; dy++) {
                int yy = y0 + dy; if (yy < 0 || yy >= H) continue;
                for (int dx = -ir; dx <= ir; dx++) {
                    int xx = x0 + dx; if (xx < 0 || xx >= W) continue;
                    if (dx * dx + dy * dy > r2) continue;
                    long k = (long)yy * W + xx;
                    if (z < zb[k]) { zb[k] = z; col[3 * k] = cr_; col[3 * k + 1] = cg; col[3 * k + 2] = cb; }
                }
            }
        }
        /* trasa: swiecaca linia do chwili T + glowa */
        if (trasa > 0) {
            for (int j = 1; j < M; j++) {
                if (TT[j] > T) break;
                V a = {TR[3 * (j - 1)], TR[3 * (j - 1) + 1], TR[3 * (j - 1) + 2]}, bb = {TR[3 * j], TR[3 * j + 1], TR[3 * j + 2]};
                float seg = sqrtf(dt(sub(bb, a), sub(bb, a))); int ns = 1 + (int)(seg / 0.03f);
                float wiek = T - TT[j]; float sw = 0.35f + 0.65f * expf(-wiek / 6.f);
                int glowa = (j == M - 1 || TT[j + 1] > T);
                for (int s = 0; s < ns; s++) {
                    float q = (float)s / ns; V p = {a.x + (bb.x - a.x) * q - c.x, a.y + (bb.y - a.y) * q - c.y, a.z + (bb.z - a.z) * q - c.z};
                    float z = dt(p, fw); if (z < 0.3f) continue;
                    float px = W / 2.0f + fpx * dt(p, rt) / z, py = H / 2.0f - fpx * dt(p, u) / z;
                    float R0 = (glowa && s > ns - 3) ? 22.f : 9.f; float s2 = R0 * R0 / 4;
                    int ir = (int)R0;
                    for (int dy = -ir; dy <= ir; dy++) for (int dx = -ir; dx <= ir; dx++) {
                        int xx = (int)px + dx, yy = (int)py + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue;
                        float d2 = dx * dx + dy * dy; if (d2 > R0 * R0) continue;
                        float g = expf(-d2 / s2) * sw * trasa * 0.25f;
                        long k = (long)yy * W + xx;
                        glow[3 * k] += g * 0.25f; glow[3 * k + 1] += g * 0.95f; glow[3 * k + 2] += g * 1.0f;
                    }
                }
            }
        }
        /* EDL + tlo */
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
            long k = (long)y * W + x; float r, g, b;
            float vy = (float)y / H, vx = ((float)x / W - 0.5f);
            float bg = 0.03f + 0.05f * (1 - vy) * (1 - 2 * fabsf(vx));
            if (zb[k] < 1e8f) {
                float lz0 = logf(zb[k]), s = 0;
                static const int ox[8] = {-2, 2, 0, 0, -2, 2, -2, 2}, oy[8] = {0, 0, -2, 2, -2, -2, 2, 2};
                for (int n = 0; n < 8; n++) {
                    int xx = x + ox[n], yy = y + oy[n]; float zn = 1e9f;
                    if (xx >= 0 && yy >= 0 && xx < W && yy < H) zn = zb[(long)yy * W + xx];
                    float d = lz0 - (zn < 1e8f ? logf(zn) : lz0 + 0.5f); if (d > 0) s += d;
                }
                float sh = expf(-s * 6.0f);
                r = col[3 * k] * sh; g = col[3 * k + 1] * sh; b = col[3 * k + 2] * sh;
            } else { r = bg * 0.6f; g = bg * 0.75f; b = bg * 1.3f; }
            r = (r + glow[3 * k]) * jas; g = (g + glow[3 * k + 1]) * jas; b = (b + glow[3 * k + 2]) * jas;
            out[3 * k] = (uint8_t)(fminf(1.f, r) * 255.f + 0.5f); out[3 * k + 1] = (uint8_t)(fminf(1.f, g) * 255.f + 0.5f);
            out[3 * k + 2] = (uint8_t)(fminf(1.f, b) * 255.f + 0.5f);
        }
        fwrite(out, 1, 3L * W * H, stdout); fflush(stdout);
    }
    return 0;
}
