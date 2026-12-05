/*
 * Octilinear grid A* with a direction state: a path may only turn by 45
 * degrees per step, so every corner is a 45 degree bend or a chamfered 90
 * degree bend, never a square or acute corner. Every 45 degree turn costs
 * `turn` on top of the step length, which keeps the path free of staircases.
 * One layer, no vias.
 *
 * State index = ((y * wx + x) * 8 + dir) * min_run + run. Start cells may
 * leave in any direction, goal cells may be reached from any direction; the
 * first step out of a start cell and the last step into a goal cell skip the
 * side cell check of diagonal moves (they leave or enter a via or pad).
 *
 * ok[y * wx + x] != 0: the cell may hold the track centre.
 * cost[y * wx + x]: extra cost to enter the cell (congestion, preference).
 * xfix0 <= x < xfix1 (when xfix1 > xfix0): only horizontal moves may enter or
 * leave cells in that column range (the seam of a periodic cell).
 * min_run >= 1: a path turns only after at least min_run straight steps, so
 * two bends are never closer than min_run cells (the first straight run
 * from a start cell is exempt). The state also holds the run length.
 *
 * Build: gcc -O2 -shared -fPIC -o astar_oct.so astar_oct.c
 */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

typedef struct { float f; int32_t n; } item;
typedef struct { item *a; long len, cap; } heap;

static int push(heap *h, float f, int32_t n) {
    if (h->len == h->cap) {
        long nc = h->cap ? h->cap * 2 : 8192;
        item *na = realloc(h->a, nc * sizeof(item));
        if (!na) return -1;
        h->a = na; h->cap = nc;
    }
    long i = h->len++;
    while (i > 0) {
        long p = (i - 1) / 2;
        if (h->a[p].f <= f) break;
        h->a[i] = h->a[p];
        i = p;
    }
    h->a[i].f = f; h->a[i].n = n;
    return 0;
}

static item pop(heap *h) {
    item top = h->a[0];
    item last = h->a[--h->len];
    long i = 0;
    for (;;) {
        long l = 2 * i + 1, r = l + 1, m = i;
        float fm = last.f;
        if (l < h->len && h->a[l].f < fm) { m = l; fm = h->a[l].f; }
        if (r < h->len && h->a[r].f < fm) { m = r; }
        if (m == i) break;
        h->a[i] = h->a[m];
        i = m;
    }
    if (h->len) h->a[i] = last;
    return top;
}

/* directions in 45 degree steps: E, SE, S, SW, W, NW, N, NE (y grows down) */
static const int DX[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int DY[8] = {0, 1, 1, 1, 0, -1, -1, -1};

int astar_oct(int wx, int wy, const uint8_t *ok, const float *cost, float turn,
              int xfix0, int xfix1, int min_run,
              const int32_t *src, int nsrc, const int32_t *tgt, int ntgt,
              int32_t *out, int max_out, long max_expand) {
    if (min_run < 1) min_run = 1;
    const int R = min_run;
    long N = (long)wx * wy, T = N * 8 * R;
    float *g = malloc(T * sizeof(float));
    int32_t *came = malloc(T * sizeof(int32_t));
    uint8_t *closed = calloc(T, 1);
    uint8_t *tflag = calloc(N, 1);
    heap h = {0};
    int result = -1;
    if (!g || !came || !closed || !tflag) goto done;
    for (long i = 0; i < T; i++) g[i] = INFINITY;
    int tx0 = wx, tx1 = -1, ty0 = wy, ty1 = -1;
    for (int k = 0; k < ntgt; k++) {
        tflag[tgt[k]] = 1;
        int x = tgt[k] % wx, y = tgt[k] / wx;
        if (x < tx0) tx0 = x;
        if (x > tx1) tx1 = x;
        if (y < ty0) ty0 = y;
        if (y > ty1) ty1 = y;
    }
#define HEU(x, y) ({ int dx_ = (x) < tx0 ? tx0 - (x) : ((x) > tx1 ? (x) - tx1 : 0); \
                     int dy_ = (y) < ty0 ? ty0 - (y) : ((y) > ty1 ? (y) - ty1 : 0); \
                     (float)(dx_ > dy_ ? dx_ + 0.41421356f * dy_ : dy_ + 0.41421356f * dx_); })
    /* start: a virtual direction 8 that may leave in any direction */
    int32_t *startcell = malloc((nsrc > 0 ? nsrc : 1) * sizeof(int32_t));
    for (int k = 0; k < nsrc; k++) startcell[k] = src[k];
    long expanded = 0;
    int32_t goal = -1;
    /* expand the start cells directly */
    for (int k = 0; k < nsrc; k++) {
        int c = src[k];
        int x = c % wx, y = c / wx;
        for (int d = 0; d < 8; d++) {
            int nx = x + DX[d], ny = y + DY[d];
            if (nx < 0 || ny < 0 || nx >= wx || ny >= wy) continue;
            long nc = (long)ny * wx + nx;
            if (!ok[nc]) continue;
            /* a track leaving a start cell (a via or pad centre) may go
               diagonally without the side cell check */
            if (xfix1 > xfix0 && (d % 4) != 0 &&
                ((nx >= xfix0 && nx < xfix1) || (x >= xfix0 && x < xfix1))) continue;
            float ng = ((d & 1) ? 1.41421356f : 1.0f) + cost[nc];
            long ns = (nc * 8 + d) * R + (R - 1);
            if (ng < g[ns]) {
                g[ns] = ng;
                came[ns] = -1 - k;
                push(&h, ng + HEU(nx, ny), (int32_t)ns);
            }
        }
    }
    while (h.len) {
        item it = pop(&h);
        int32_t s = it.n;
        if (closed[s]) continue;
        closed[s] = 1;
        long c = s / (8 * R);
        int d0 = (s / R) % 8;
        int r0 = s % R;
        if (tflag[c]) { goal = s; break; }
        if (++expanded > max_expand) break;
        int x = c % wx, y = c / wx;
        float gc = g[s];
        for (int t = -1; t <= 1; t++) {
            if (t && r0 < R - 1) continue;
            int d = (d0 + t + 8) % 8;
            int nx = x + DX[d], ny = y + DY[d];
            if (nx < 0 || ny < 0 || nx >= wx || ny >= wy) continue;
            long nc = (long)ny * wx + nx;
            if (!ok[nc]) continue;
            if ((d & 1) && !tflag[nc]) {   /* diagonal: both side cells must be free,
                                              except on the last step into a goal cell */
                if (!ok[(long)y * wx + nx] || !ok[(long)ny * wx + x]) continue;
            }
            if (xfix1 > xfix0 && (d % 4) != 0 &&
                ((nx >= xfix0 && nx < xfix1) || (x >= xfix0 && x < xfix1))) continue;
            int nr = t ? 0 : (r0 + 1 < R ? r0 + 1 : R - 1);
            long ns = (nc * 8 + d) * R + nr;
            if (closed[ns]) continue;
            float ng = gc + ((d & 1) ? 1.41421356f : 1.0f) + cost[nc] + (t ? turn : 0.0f);
            if (ng < g[ns]) {
                g[ns] = ng;
                came[ns] = s;
                push(&h, ng + HEU(nx, ny), (int32_t)ns);
            }
        }
    }
    if (goal >= 0) {
        /* out: cells from goal back to the start cell */
        int len = 0;
        int32_t s = goal;
        while (len < max_out) {
            out[len++] = s / (8 * R);
            int32_t p = came[s];
            if (p < 0) {
                if (len < max_out) out[len++] = startcell[-1 - p];
                break;
            }
            s = p;
        }
        result = len;
    }
    free(startcell);
done:
    free(g); free(came); free(closed); free(tflag); free(h.a);
    return result;
}

/*
 * Multi-layer version. nl layers share the wx * wy grid; ok and cost are
 * nl * N arrays, via_ok[N] marks cells where a through via may stand. A via
 * changes layer at the same cell for via_cost and leaves the path "fresh":
 * the next step may go in any direction and the first straight run is exempt
 * from min_run. A via after a straight run shorter than min_run costs three
 * turns more.
 *
 * src: nsrc quadruples (layer, cell, dir, run): dir 0..7 continues an existing
 * track in that direction with `run` straight steps already done (it may turn
 * only once the run reaches min_run), dir 8 starts fresh (a pad or via).
 * dir_cost[8]: extra cost of a step in each direction (0 for none).
 * tgt: ntgt triples (layer, cell, dir): the path must arrive at the cell on
 * that layer moving in direction dir (dir -1: any direction).
 * out: (layer, cell) pairs from goal back to the start; returns the count.
 */
int astar_oct_ml(int nl, int wx, int wy, const uint8_t *ok, const float *cost,
                 const uint8_t *via_ok, float via_cost, float turn, int min_run,
                 const float *dir_cost,
                 const int32_t *src, int nsrc, const int32_t *tgt, int ntgt,
                 int32_t *out, int max_out, long max_expand) {
    if (min_run < 1) min_run = 1;
    const int R = min_run, ND = 9;
    long N = (long)wx * wy, LN = N * nl, T = LN * ND * R;
    float *g = malloc(T * sizeof(float));
    int32_t *came = malloc(T * sizeof(int32_t));
    uint8_t *closed = calloc(T, 1);
    int8_t *tdir = malloc(LN);
    heap h = {0};
    int result = -1;
    if (!g || !came || !closed || !tdir) goto done2;
    for (long i = 0; i < T; i++) g[i] = INFINITY;
    for (long i = 0; i < LN; i++) tdir[i] = -2;
    int tx0 = wx, tx1 = -1, ty0 = wy, ty1 = -1;
    for (int k = 0; k < ntgt; k++) {
        long lc = (long)tgt[3 * k] * N + tgt[3 * k + 1];
        tdir[lc] = (int8_t)tgt[3 * k + 2];
        int x = tgt[3 * k + 1] % wx, y = tgt[3 * k + 1] / wx;
        if (x < tx0) tx0 = x;
        if (x > tx1) tx1 = x;
        if (y < ty0) ty0 = y;
        if (y > ty1) ty1 = y;
    }
#define ST(l, c, d, r) (((((long)(l) * N + (c)) * ND + (d)) * R) + (r))
    for (int k = 0; k < nsrc; k++) {
        int l = src[4 * k], c = src[4 * k + 1], d = src[4 * k + 2], r = src[4 * k + 3];
        if (r > R - 1) r = R - 1;
        if (d < 0 || d > 8) d = 8;
        long s = ST(l, c, d, r);
        g[s] = 0.0f;
        came[s] = -1;
        int x = c % wx, y = c / wx;
        push(&h, HEU(x, y), (int32_t)s);
    }
    long expanded = 0;
    long goal = -1;
    while (h.len) {
        item it = pop(&h);
        long s = it.n;
        if (closed[s]) continue;
        closed[s] = 1;
        int r0 = s % R;
        int d0 = (s / R) % ND;
        long lc = s / (R * ND);
        int l = lc / N;
        long c = lc % N;
        if (tdir[lc] != -2 && (tdir[lc] == -1 || tdir[lc] == d0)) { goal = s; break; }
        if (++expanded > max_expand) break;
        int x = c % wx, y = c / wx;
        float gc = g[s];
        const uint8_t *okl = ok + (long)l * N;
        const float *cl = cost + (long)l * N;
        int nd = (d0 == 8) ? 8 : 3;
        for (int q = 0; q < nd; q++) {
            int d, t;
            if (d0 == 8) { d = q; t = 0; }
            else { t = q - 1; d = (d0 + t + 8) % 8; if (t && r0 < R - 1) continue; }
            int nx = x + DX[d], ny = y + DY[d];
            if (nx < 0 || ny < 0 || nx >= wx || ny >= wy) continue;
            long nc = (long)ny * wx + nx;
            if (!okl[nc]) continue;
            long nlc = (long)l * N + nc;
            if ((d & 1) && d0 != 8 && tdir[nlc] == -2) {
                if (!okl[(long)y * wx + nx] || !okl[(long)ny * wx + x]) continue;
            }
            int nr = (d0 == 8) ? R - 1 : (t ? 0 : (r0 + 1 < R ? r0 + 1 : R - 1));
            long ns = ST(l, nc, d, nr);
            if (closed[ns]) continue;
            float ng = gc + ((d & 1) ? 1.41421356f : 1.0f) + cl[nc] + (t ? turn : 0.0f) + dir_cost[d];
            if (ng < g[ns]) {
                g[ns] = ng;
                came[ns] = (int32_t)s;
                push(&h, ng + HEU(nx, ny), (int32_t)ns);
            }
        }
        if (d0 != 8 && via_ok[c]) {
            /* a via after a short run is allowed but costs like a turn, so
               the search never circles to lengthen the run before a via */
            float vc = via_cost + (r0 < R - 1 ? 3.0f * turn : 0.0f);
            for (int l2 = 0; l2 < nl; l2++) {
                if (l2 == l || !ok[(long)l2 * N + c]) continue;
                long ns = ST(l2, c, 8, 0);
                if (closed[ns]) continue;
                float ng = gc + vc;
                if (ng < g[ns]) {
                    g[ns] = ng;
                    came[ns] = (int32_t)s;
                    push(&h, ng + HEU(x, y), (int32_t)ns);
                }
            }
        }
    }
    if (goal >= 0) {
        int len = 0;
        long s = goal;
        while (len + 1 < max_out) {
            long lc = s / (R * ND);
            out[len++] = (int32_t)(lc / N);
            out[len++] = (int32_t)(lc % N);
            int32_t p = came[s];
            if (p < 0) break;
            s = p;
        }
        result = len / 2;
    }
#undef ST
done2:
    free(g); free(came); free(closed); free(tdir); free(h.a);
    return result;
}
