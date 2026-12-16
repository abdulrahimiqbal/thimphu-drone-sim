// Viewshed from one antenna over a lat/lon DEM grid (1 arc-second, pixel-is-point).
// Usage: viewshed dem.f32 rows cols lat0 lon0 ant_row ant_col ant_z target_agl stride skip_m out.u8
// dem.f32: row-major float32, row 0 = northernmost (lat0), col 0 = westernmost (lon0).
// Targets: every `stride` cells, at DSM + target_agl. A target is visible if no DSM sample
// (plus earth bulge, k=4/3) rises above the straight ray, ignoring the first skip_m metres
// (rooftop mast clears immediate neighbours).
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

static float *D; static int R, C;
static inline float samp(float r, float c) {
    if (r < 0) r = 0; if (c < 0) c = 0;
    if (r > R - 1.001f) r = R - 1.001f; if (c > C - 1.001f) c = C - 1.001f;
    int r0 = (int)r, c0 = (int)c; float fr = r - r0, fc = c - c0;
    const float *p = D + (size_t)r0 * C + c0;
    return (p[0] * (1 - fc) + p[1] * fc) * (1 - fr) + (p[C] * (1 - fc) + p[C + 1] * fc) * fr;
}

int main(int argc, char **argv) {
    if (argc != 13) { fprintf(stderr, "bad args\n"); return 1; }
    R = atoi(argv[2]); C = atoi(argv[3]);
    double lat0 = atof(argv[4]);
    double ar = atof(argv[6]), ac = atof(argv[7]), az = atof(argv[8]);
    double agl = atof(argv[9]); int stride = atoi(argv[10]); double skip = atof(argv[11]);
    FILE *f = fopen(argv[1], "rb"); D = malloc((size_t)R * C * 4);
    if (fread(D, 4, (size_t)R * C, f) != (size_t)R * C) { fprintf(stderr, "short read\n"); return 1; }
    fclose(f);
    double latc = lat0 - (R / 2.0) / 3600.0;
    double my = 110574.0 / 3600.0;                       // metres per row
    double mx = 111320.0 * cos(latc * M_PI / 180) / 3600.0; // metres per col
    double kR = 4.0 / 3.0 * 6371000.0;
    int TR = (R + stride - 1) / stride, TC = (C + stride - 1) / stride;
    unsigned char *out = calloc((size_t)TR * TC, 1);
    for (int ti = 0; ti < TR; ti++) for (int tj = 0; tj < TC; tj++) {
        int r = ti * stride, c = tj * stride;
        double tz = D[(size_t)r * C + c] + agl;
        double dy = (r - ar) * my, dx = (c - ac) * mx;
        double Dm = sqrt(dx * dx + dy * dy);
        int vis = 1;
        if (Dm > skip) {
            int n = (int)(Dm / 20.0) + 1;
            for (int k = 1; k < n; k++) {
                double t = (double)k / n, d = t * Dm;
                if (d < skip) continue;
                double rr = ar + t * (r - ar), cc = ac + t * (c - ac);
                double ray = az + t * (tz - az);
                double bulge = d * (Dm - d) / (2 * kR);
                if (samp((float)rr, (float)cc) + bulge > ray) { vis = 0; break; }
            }
        }
        out[(size_t)ti * TC + tj] = (unsigned char)vis;
    }
    f = fopen(argv[12], "wb"); fwrite(out, 1, (size_t)TR * TC, f); fclose(f);
    printf("%d %d\n", TR, TC);
    return 0;
}
