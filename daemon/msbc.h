// mSBC (HFP wideband voice): 120 samples s16 @16 kHz <-> 57 byte frame. SBC spec: 8 subbands, 15 blocks,
// mono, loudness, bitpool 26.
#include <math.h>
#include <string.h>
#define MSBC_N 120
#define MSBC_LEN 57
typedef struct {
    float x[80], v[160];
} msbc_t;
static const float msbc_h[41] = {0,
                                 1.56575398e-04,
                                 3.43256425e-04,
                                 5.54620202e-04,
                                 8.23919506e-04,
                                 1.13992507e-03,
                                 1.47640169e-03,
                                 1.78371725e-03,
                                 2.01182542e-03,
                                 2.10371989e-03,
                                 1.99454554e-03,
                                 1.61656283e-03,
                                 9.02154502e-04,
                                 -1.78805361e-04,
                                 -1.64973098e-03,
                                 -3.49717454e-03,
                                 5.65949473e-03,
                                 8.02941163e-03,
                                 1.04584443e-02,
                                 1.27472335e-02,
                                 1.46525263e-02,
                                 1.59045603e-02,
                                 1.62208471e-02,
                                 1.53184106e-02,
                                 1.29371806e-02,
                                 8.85757540e-03,
                                 2.92408442e-03,
                                 -4.91578024e-03,
                                 -1.46404076e-02,
                                 -2.61098752e-02,
                                 -3.90751381e-02,
                                 -5.31873032e-02,
                                 6.79989431e-02,
                                 8.29847578e-02,
                                 9.75753918e-02,
                                 1.11196689e-01,
                                 1.23264548e-01,
                                 1.33264415e-01,
                                 1.40753505e-01,
                                 1.45389847e-01,
                                 1.46955068e-01};
static float msbc_c[80], msbc_a[8][16], msbc_s[16][8];
static void msbc_init(void) {
    for (int i = 0; i < 80; i++)
        msbc_c[i] =
            i <= 40
                ? msbc_h[i]
                : msbc_h[80 - i] *
                      ((80 - i) % 16 == 0 ? -1 : 1); // window is symmetric except the sign of every 16th tap
    for (int i = 0; i < 8; i++)
        for (int k = 0; k < 16; k++) {
            msbc_a[i][k] = cosf((i + .5f) * (k - 4) * (float)M_PI / 8);
            msbc_s[k][i] = cosf((i + .5f) * (k + 4) * (float)M_PI / 8);
        }
}
static unsigned char msbc_crc(const unsigned char *sf) {
    unsigned char d[6] = {0, 0, sf[0], sf[1], sf[2], sf[3]}, c = 0x0f;
    for (int i = 0; i < 48; i++) {
        int b = (c >> 7) ^ (d[i / 8] >> (7 - i % 8) & 1);
        c = c << 1 ^ (b ? 0x1d : 0);
    }
    return c;
}
static void msbc_alloc(const int *sf, int *bits) {
    static const int off[8] = {-2, 0, 0, 0, 0, 0, 0, 1};
    int bn[8], mx = 0, bc = 0, sc = 0, sl;
    for (int i = 0; i < 8; i++) {
        int l = sf[i] - off[i];
        bn[i] = !sf[i] ? -5 : l > 0 ? l / 2 : l;
        if (bn[i] > mx)
            mx = bn[i];
    }
    sl = mx + 1;
    do {
        sl--;
        bc += sc;
        sc = 0;
        for (int i = 0; i < 8; i++) {
            if (bn[i] > sl + 1 && bn[i] < sl + 16)
                sc++;
            else if (bn[i] == sl + 1)
                sc += 2;
        }
    } while (bc + sc < 26);
    if (bc + sc == 26) {
        bc += sc;
        sl--;
    }
    for (int i = 0; i < 8; i++) {
        bits[i] = bn[i] < sl + 2 ? 0 : bn[i] - sl;
        if (bits[i] > 16)
            bits[i] = 16;
    }
    for (int i = 0; bc < 26 && i < 8; i++) {
        if (bits[i] >= 2 && bits[i] < 16) {
            bits[i]++;
            bc++;
        } else if (bn[i] == sl + 1 && 26 > bc + 1) {
            bits[i] = 2;
            bc += 2;
        }
    }
    for (int i = 0; bc < 26 && i < 8; i++)
        if (bits[i] < 16) {
            bits[i]++;
            bc++;
        }
}
static void msbc_enc(msbc_t *m, const short *in, unsigned char *o) {
    float s[15][8];
    int sf[8], bits[8];
    for (int b = 0; b < 15; b++) {
        memmove(m->x + 8, m->x, 72 * sizeof(float));
        for (int i = 0; i < 8; i++)
            m->x[7 - i] = in[b * 8 + i];
        float y[16] = {0};
        for (int i = 0; i < 80; i++)
            y[i % 16] += msbc_c[i] * m->x[i];
        for (int i = 0; i < 8; i++) {
            s[b][i] = 0;
            for (int k = 0; k < 16; k++)
                s[b][i] += msbc_a[i][k] * y[k];
        }
    }
    memset(o, 0, MSBC_LEN);
    o[0] = 0xad;
    for (int i = 0; i < 8; i++) {
        float p = 0;
        for (int b = 0; b < 15; b++)
            p = fmaxf(p, fabsf(s[b][i]));
        sf[i] = 0;
        while (sf[i] < 15 && p >= (float)(2 << sf[i]))
            sf[i]++;
        o[4 + i / 2] |= sf[i] << (i % 2 ? 0 : 4);
    }
    o[3] = msbc_crc(o + 4);
    msbc_alloc(sf, bits);
    int q = 64;
    for (int b = 0; b < 15; b++)
        for (int i = 0; i < 8; i++)
            if (bits[i]) {
                int L = (1 << bits[i]) - 1, v = (int)floorf((s[b][i] / (2 << sf[i]) * L + L) / 2);
                if (v < 0)
                    v = 0;
                if (v > L)
                    v = L;
                for (int k = bits[i] - 1; k >= 0; k--, q++)
                    if (v >> k & 1)
                        o[q / 8] |= 0x80 >> q % 8;
            }
}
/* 0 = ok, -1 = damaged frame */
static int msbc_dec(msbc_t *m, const unsigned char *d, short *out) {
    if (d[0] != 0xad || d[3] != msbc_crc(d + 4))
        return -1;
    int sf[8], bits[8], q = 64;
    for (int i = 0; i < 8; i++)
        sf[i] = d[4 + i / 2] >> (i % 2 ? 0 : 4) & 15;
    msbc_alloc(sf, bits);
    for (int b = 0; b < 15; b++) {
        float s[8] = {0};
        for (int i = 0; i < 8; i++)
            if (bits[i]) {
                int L = (1 << bits[i]) - 1, v = 0;
                for (int k = 0; k < bits[i]; k++, q++)
                    v = v << 1 | (d[q / 8] >> (7 - q % 8) & 1);
                s[i] = (2 << sf[i]) * ((v * 2 + 1.f) / L - 1);
            }
        memmove(m->v + 16, m->v, 144 * sizeof(float));
        for (int k = 0; k < 16; k++) {
            m->v[k] = 0;
            for (int i = 0; i < 8; i++)
                m->v[k] += msbc_s[k][i] * s[i];
        }
        for (int j = 0; j < 8; j++) {
            float a = 0;
            for (int i = 0; i < 5; i++)
                a += m->v[i * 32 + j] * msbc_c[i * 16 + j] + m->v[i * 32 + 24 + j] * msbc_c[i * 16 + 8 + j];
            a *= -8;
            out[b * 8 + j] = a > 32767 ? 32767 : a < -32768 ? -32768 : (short)lrintf(a);
        }
    }
    return 0;
}
