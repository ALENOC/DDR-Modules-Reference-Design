/*
 * Grid A* for the negotiated congestion pass of route.py: 8 directions per
 * layer, layer changes through vias, per cell entry cost, per cell via cost.
 *
 * Node index = layer * (wx * wy) + y * wx + x.
 *
 * via9 per cell: bit 0 allows a change to or from In9/B (layers 6, 7), bit 1
 * marks a cell within reach of a GND via; a change between a layer over In1
 * GND (F, In2: 0, 1) and one over In7 GND (In6, In8: 4, 5) away from such a
 * cell pays gg_pen on top of the via cost. src_g (may be NULL) is the start
 * cost of each source node.
 * Build: gcc -O2 -shared -fPIC -o astar_neg.so astar_neg.c
 */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIA_GAP 8.0f   /* cells: 0.40 mm, the same net hole centre spacing */

typedef struct { float f; int32_t n; } item;

typedef struct { item *a; long len, cap; } heap;

static int push(heap *h, float f, int32_t n) {
    if (h->len == h->cap) {
        long nc = h->cap ? h->cap * 2 : 4096;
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

int astar(int nl, int wx, int wy, const uint8_t *hard, const float *cost,
          const uint8_t *via_ok, const float *vcost, const float *dircost,
          const uint8_t *via9, const float *pcost,
          const int32_t *src, int nsrc, const int32_t *tgt, int ntgt,
          int32_t *out, int max_out, long max_expand,
          const float *src_g, float gg_pen) {
    long N = (long)wx * wy, T = N * nl;
    float *g = malloc(T * sizeof(float));
    int32_t *came = malloc(T * sizeof(int32_t));
    uint8_t *flag = calloc(T, 1);   /* bit0 target, bit1 source, bit2 closed */
    heap h = {0};
    int result = -1;
    if (!g || !came || !flag) goto done;
    for (long i = 0; i < T; i++) g[i] = INFINITY;
    int tx0 = wx, tx1 = -1, ty0 = wy, ty1 = -1;
    for (int k = 0; k < ntgt; k++) {
        flag[tgt[k]] |= 1;
        int r = tgt[k] % N, x = r % wx, y = r / wx;
        if (x < tx0) tx0 = x; if (x > tx1) tx1 = x;
        if (y < ty0) ty0 = y; if (y > ty1) ty1 = y;
    }
#define H(x, y) ({ int dx_ = (x) < tx0 ? tx0 - (x) : ((x) > tx1 ? (x) - tx1 : 0); \
                   int dy_ = (y) < ty0 ? ty0 - (y) : ((y) > ty1 ? (y) - ty1 : 0); \
                   (float)(dx_ > dy_ ? dx_ + 0.4142f * dy_ : dy_ + 0.4142f * dx_); })
    for (int k = 0; k < nsrc; k++) {
        int32_t s = src[k];
        flag[s] |= 2;
        if (flag[s] & 1) continue;
        g[s] = src_g ? src_g[k] : 0.0f;
        came[s] = -1;
        int r = s % N;
        push(&h, g[s] + H(r % wx, r / wx), s);
    }
    static const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static const float BASE[8] = {1, 1, 1, 1, 1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};
    static const int KIND[8] = {0, 0, 1, 1, 2, 2, 2, 2};
    long expanded = 0;
    int32_t goal = -1;
    while (h.len) {
        item it = pop(&h);
        int32_t node = it.n;
        if (flag[node] & 4) continue;
        flag[node] |= 4;
        if ((flag[node] & 1) && !(flag[node] & 2)) { goal = node; break; }
        if (++expanded > max_expand) break;
        int li = node / N;
        long r = node % N;
        int y = r / wx, x = r % wx;
        float gc = g[node];
        const float *dc = dircost + 3 * li;
        for (int d = 0; d < 8; d++) {
            int nx = x + DX[d], ny = y + DY[d];
            if (nx < 0 || ny < 0 || nx >= wx || ny >= wy) continue;
            long nn = li * N + (long)ny * wx + nx;
            if (!hard[nn] || (flag[nn] & 4)) continue;
            if (KIND[d] == 2 && !(hard[li * N + (long)y * wx + nx] && hard[li * N + (long)ny * wx + x]))
                continue;
            float ng = gc + BASE[d] * dc[KIND[d]] + cost[nn];
            if (ng < g[nn]) {
                g[nn] = ng;
                came[nn] = node;
                push(&h, ng + H(nx, ny), (int32_t)nn);
            }
        }
        /* with the GND to GND penalty on: no second layer change within
           VIA_GAP cells of the last one on this path (two changes at one spot,
           or a cell apart, dodge the penalty and make co-located or too close
           holes of the same net) */
        int recent = 0;
        if (gg_pen > 0.0f && via_ok[r]) {
            int32_t p = node;
            int steps = 0;
            while (came[p] >= 0 && steps < 32) {
                int32_t q = came[p];
                long rp = p % N, rq = q % N;
                if (rp == rq) {
                    float ddx = (float)(x - (int)(rp % wx)), ddy = (float)(y - (int)(rp / wx));
                    if (ddx * ddx + ddy * ddy < VIA_GAP * VIA_GAP) recent = 1;
                    break;
                }
                p = q;
                steps++;
            }
        }
        if (via_ok[r] && !recent) {
            float vc = vcost[r];
            for (int l2 = 0; l2 < nl; l2++) {
                if (l2 == li) continue;
                /* In9 (6) and B.Cu (7) transitions only where via9 allows */
                if (!(via9[r] & 1) && (l2 >= 6 || li >= 6)) continue;
                long nn = l2 * N + r;
                if (!hard[nn] || (flag[nn] & 4)) continue;
                float ng = gc + vc + pcost[li * nl + l2] + cost[nn];
                if (!(via9[r] & 2) && ((li <= 1 && (l2 == 4 || l2 == 5)) ||
                                       (l2 <= 1 && (li == 4 || li == 5))))
                    ng += gg_pen;
                if (ng < g[nn]) {
                    g[nn] = ng;
                    came[nn] = node;
                    push(&h, ng + H(x, y), (int32_t)nn);
                }
            }
        }
    }
    if (goal >= 0) {
        int len = 0;
        int32_t n = goal;
        while (n >= 0 && len < max_out) {
            out[len++] = n;
            if (flag[n] & 2) break;
            n = came[n];
        }
        result = len;
    }
done:
    free(g); free(came); free(flag); free(h.a);
    return result;
}
