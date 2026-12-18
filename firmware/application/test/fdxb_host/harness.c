#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "utils/dipdetect.h"
#include "protocols/fdxb.h"

static const uint8_t PROM[] = {20, 40, 70};
static const uint8_t JMP[] = {25, 40};
#define NDIP (sizeof(PROM))
#define NDET (NDIP + sizeof(JMP))

int main(int argc, char **argv) {
    int ok_files = 0;
    for (int f = 1; f < argc; f++) {
        FILE *fp = fopen(argv[f], "rb");
        uint8_t buf[8192];
        size_t n = fread(buf, 1, sizeof buf, fp);
        fclose(fp);
        dipdetect det[NDIP];
        jumpdetect jd[sizeof(JMP)];
        void *codec[NDET];
        for (size_t k = 0; k < NDET; k++) {
            if (k < NDIP) dipdetect_init(&det[k], PROM[k], 4);
            else jumpdetect_init(&jd[k - NDIP], JMP[k - NDIP], 4);
            codec[k] = fdxb.alloc();
            fdxb.decoder.start(codec[k], 0);
        }
        int found = -1;
        size_t at = 0;
        for (size_t i = 0; i < n && found < 0; i++) {
            for (size_t k = 0; k < NDET && found < 0; k++) {
                uint8_t iv = k < NDIP ? dipdetect_feed(&det[k], buf[i]) : jumpdetect_feed(&jd[k - NDIP], buf[i]);
                if (iv && fdxb.decoder.feed(codec[k], iv)) {
                    found = (int)k;
                    at = i;
                }
            }
        }
        printf("%s: ", argv[f]);
        if (found >= 0) {
            uint8_t *d = fdxb.get_data(codec[found]);
            for (int b = 0; b < FDXB_DATA_SIZE; b++) printf("%02x", d[b]);
            printf("  (detector %d, after %zu samples = %zu cycles)\n", found, at, at * 4);
            ok_files++;
        } else {
            printf("-\n");
        }
        for (size_t k = 0; k < NDET; k++) fdxb.free(codec[k]);
    }
    fprintf(stderr, "decoded %d/%d\n", ok_files, argc - 1);
    return 0;
}
