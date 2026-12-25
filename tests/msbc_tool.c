#include <stdio.h>
#include "msbc.h"
int main(int c, char **v) {
    msbc_init();
    msbc_t m = {0};
    short p[120];
    unsigned char f[57];
    if (v[1][0] == 'e')
        while (fread(p, 2, 120, stdin) == 120) {
            msbc_enc(&m, p, f);
            fwrite(f, 1, 57, stdout);
        }
    else
        while (fread(f, 1, 57, stdin) == 57) {
            if (msbc_dec(&m, f, p)) {
                fprintf(stderr, "bad\n");
                memset(p, 0, 240);
            }
            fwrite(p, 2, 120, stdout);
        }
}
