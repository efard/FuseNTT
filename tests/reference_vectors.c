/* Independent vector driver. The NTT routines come from the unmodified NTRU+ reference. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "params.h"
#include "ntt.h"

static uint32_t random_state = 0x6f274c92u;
static uint32_t next_word(void) {
    random_state ^= random_state << 13;
    random_state ^= random_state >> 17;
    random_state ^= random_state << 5;
    return random_state;
}
static int normalized(int value) {
    int r = value % NTRUPLUS_Q;
    return r < 0 ? r + NTRUPLUS_Q : r;
}
static int16_t value_at(int p, int i) {
    switch (p) {
        case 0: return 0;
        case 1: return i==0 ? 1 : 0;
        case 2: return i==NTRUPLUS_N-1 ? -1 : 0;
        case 3: return NTRUPLUS_Q - 1;
        case 4: return (i & 1) ? -NTRUPLUS_Q : NTRUPLUS_Q-1;
        case 5: return (int16_t)(i % NTRUPLUS_Q);
        default: return (int16_t)((int)(next_word() % (2u*NTRUPLUS_Q)) - NTRUPLUS_Q);
    }
}
int main(void) {
    enum { VECTORS_PER_DIRECTION = 12 };
    FILE *inputs = fopen("vectors_in.mem", "w");
    FILE *outputs = fopen("vectors_out.mem", "w");
    if (!inputs || !outputs) return 2;
    for (int inv = 0; inv < 2; ++inv) {
        for (int pattern = 0; pattern < VECTORS_PER_DIRECTION; ++pattern) {
            int16_t a[NTRUPLUS_N], b[NTRUPLUS_N];
            for (int i=0; i<NTRUPLUS_N; ++i) a[i] = value_at(pattern, i);
            if (inv) invntt(b, a); else ntt(b, a);
            for (int i=0; i<NTRUPLUS_N; ++i) {
                fprintf(inputs, "%04x\n", (unsigned)(uint16_t)a[i]);
                fprintf(outputs, "%03x\n", (unsigned)normalized(b[i]));
            }
        }
    }
    fclose(inputs);
    fclose(outputs);
    return 0;
}
