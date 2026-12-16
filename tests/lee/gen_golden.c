/* Golden vectors from the unmodified NTRU+768 reference ntt()/invntt().
 * Output (one file each, hex, one coefficient per line, canonical [0,q)):
 *   ntt_in.mem / ntt_out.mem / intt_in.mem / intt_out.mem   (NVEC polynomials back to back)
 * Usage: gen_golden <outdir> [nvec] */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include "params.h"
#include "ntt.h"
#define Q NTRUPLUS_Q
static uint32_t s = 0x2545F491u;
static uint32_t rnd(void) { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
static int can(int x) { x %= Q; return x < 0 ? x + Q : x; }
static FILE *op(const char *d, const char *n) {
    char p[1024]; snprintf(p, sizeof p, "%s/%s", d, n);
    FILE *f = fopen(p, "w"); if (!f) { perror(p); exit(1); } return f;
}
int main(int argc, char **argv) {
    const char *d = argc > 1 ? argv[1] : ".";
    int nvec = argc > 2 ? atoi(argv[2]) : 8;
    FILE *ni = op(d, "ntt_in.mem"), *no = op(d, "ntt_out.mem"), *ii = op(d, "intt_in.mem"), *io = op(d, "intt_out.mem");
    int16_t a[NTRUPLUS_N], r[NTRUPLUS_N];
    int bad = 0;
    for (int v = 0; v < nvec; v++) {
        for (int i = 0; i < NTRUPLUS_N; i++)            /* vector 0: edge values, others random */
            a[i] = v == 0 ? (int16_t)((i % 3 == 0) ? 0 : (i % 3 == 1) ? Q - 1 : 1) : (int16_t)(rnd() % Q);
        ntt(r, a);
        for (int i = 0; i < NTRUPLUS_N; i++) { fprintf(ni, "%03x\n", can(a[i])); fprintf(no, "%03x\n", can(r[i])); }
        for (int i = 0; i < NTRUPLUS_N; i++) a[i] = (int16_t)(rnd() % Q);
        invntt(r, a);
        for (int i = 0; i < NTRUPLUS_N; i++) { fprintf(ii, "%03x\n", can(a[i])); fprintf(io, "%03x\n", can(r[i])); }
        /* round trip sanity: invntt(ntt(x)) == x mod q ? */
        int16_t t[NTRUPLUS_N]; ntt(t, a); invntt(r, t);
        for (int i = 0; i < NTRUPLUS_N; i++) if (can(r[i]) != can(a[i])) { bad++; break; }
    }
    fclose(ni); fclose(no); fclose(ii); fclose(io);
    printf("vectors=%d  invntt(ntt(x))==x mod q for %d/%d\n", nvec, nvec - bad, nvec);
    return 0;
}
