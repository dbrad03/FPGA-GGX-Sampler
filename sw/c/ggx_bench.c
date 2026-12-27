/* How fast can the transfer loop actually be, with the Python removed?
 *
 * Measured on PYNQ 3.0.1: two pynq transfer() calls cost ~400 us before any
 * waiting, which caps the Lane at 43% duty even with a 65,536-Sample transfer.
 * The claim in docs/archive/HOST_SIDE_PLAN.md is that the real work is a handful of
 * 32-bit register writes and that C should cost single-digit microseconds.
 * This measures it instead of projecting it.
 *
 * Deliberately minimal: it drives the AXI DMA registers directly and does NOT
 * touch buffer contents, because what is being measured is the per-transfer
 * software cost. Buffers are allocated by the Python side (which owns the CMA
 * allocator) and their PHYSICAL addresses passed in; correctness is re-checked
 * from Python afterwards.
 *
 *   ggx_bench <dma_phys> <cmd_phys> <dst_phys> <n_samples> <iters>
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <time.h>

#define MM2S_DMACR 0x00
#define MM2S_DMASR 0x04
#define MM2S_SA    0x18
#define MM2S_LEN   0x28
#define S2MM_DMACR 0x30
#define S2MM_DMASR 0x34
#define S2MM_DA    0x48
#define S2MM_LEN   0x58
#define IOC_IRQ    (1u << 12)
#define ERR_MASK   ((1u<<4)|(1u<<5)|(1u<<6))
#define RUN        1u
#define CMD_BYTES  24

static volatile uint32_t *regs;
static inline uint32_t rd(int o){ return regs[o>>2]; }
static inline void wr(int o, uint32_t v){ regs[o>>2] = v; }

static inline uint64_t now_ns(void){
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec*1000000000ull + ts.tv_nsec;
}

static int cmp(const void *a, const void *b){
    uint64_t x=*(const uint64_t*)a, y=*(const uint64_t*)b;
    return x<y ? -1 : (x>y);
}

int main(int argc, char **argv){
    if (argc != 6){ fprintf(stderr, "usage: %s <dma_phys> <cmd_phys> <dst_phys> <n> <iters>\n", argv[0]); return 2; }
    uint32_t dma_phys = strtoul(argv[1], NULL, 0);
    uint32_t cmd_phys = strtoul(argv[2], NULL, 0);
    uint32_t dst_phys = strtoul(argv[3], NULL, 0);
    uint32_t n        = strtoul(argv[4], NULL, 0);
    int iters         = atoi(argv[5]);
    uint32_t nbytes   = n * 4;

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0){ perror("open /dev/mem"); return 1; }
    regs = mmap(NULL, 0x1000, PROT_READ|PROT_WRITE, MAP_SHARED, fd, dma_phys);
    if (regs == MAP_FAILED){ perror("mmap regs"); return 1; }

    /* Both channels running; the DMA is already configured by the Python side
     * having loaded the overlay, but assert RUN so this works standalone too. */
    wr(MM2S_DMACR, rd(MM2S_DMACR) | RUN);
    wr(S2MM_DMACR, rd(S2MM_DMACR) | RUN);

    uint64_t *t = malloc(sizeof(uint64_t) * iters);
    int warm = 5;
    for (int i = 0; i < iters + warm; i++){
        wr(MM2S_DMASR, IOC_IRQ);          /* clear both completion flags   */
        wr(S2MM_DMASR, IOC_IRQ);
        uint64_t t0 = now_ns();
        wr(S2MM_DA,  dst_phys);           /* arm the receive side FIRST    */
        wr(S2MM_LEN, nbytes);             /* writing LENGTH starts it      */
        wr(MM2S_SA,  cmd_phys);
        wr(MM2S_LEN, CMD_BYTES);
        uint32_t sr;
        do { sr = rd(MM2S_DMASR); } while (!(sr & (IOC_IRQ|ERR_MASK)));
        do { sr = rd(S2MM_DMASR); } while (!(sr & (IOC_IRQ|ERR_MASK)));
        uint64_t dt = now_ns() - t0;
        if (sr & ERR_MASK){ fprintf(stderr, "DMA error, S2MM_DMASR=0x%08x\n", sr); return 1; }
        if (i >= warm) t[i-warm] = dt;
    }
    uint32_t reported = rd(S2MM_LEN);
    qsort(t, iters, sizeof(uint64_t), cmp);
    printf("n=%u nbytes=%u reported=%u %s\n", n, nbytes, reported,
           reported == nbytes ? "OK" : "*** LENGTH MISMATCH ***");
    printf("min %.2f us   p50 %.2f us   p99 %.2f us   max %.2f us\n",
           t[0]/1000.0, t[iters/2]/1000.0, t[(int)(iters*0.99)]/1000.0, t[iters-1]/1000.0);
    double stream_us = n / 200.0;
    printf("streaming at 200 MSample/s would be %.1f us; duty %.1f%% -> %.1f MSample/s\n",
           stream_us, 100.0*stream_us/(t[0]/1000.0), 200.0*stream_us/(t[0]/1000.0));
    return 0;
}
