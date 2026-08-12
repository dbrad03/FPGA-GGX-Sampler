/* Where does the missing 45% of the S2MM write path go?
 *
 * sw/c/ggx_bench.c settled the HOST cost (5.18 us, 87x better than Python) and
 * with it the duty-cycle question. What it left open is the in-transfer
 * ceiling: 166.5 MSample/s = 666 MB/s, flat across transfer size, against a
 * source that can supply 800 MB/s and an HP port that can absorb 1200 MB/s.
 * Something in between is idle 45% of the time and nothing so far says which
 * side of the FIFO it is idle on.
 *
 * This adds the two things ggx_bench.c cannot do:
 *
 * 1. A DEADLINE. ggx_bench.c polls DMASR in a bare `while` with no exit. That
 *    was fine under supervision; it is not fine while sweeping FCLK unattended,
 *    where a mis-sequenced reset hangs the DMA and the spin never returns. Every
 *    wait here has a deadline and reports which channel timed out.
 *
 * 2. AFI WRITE-FIFO OCCUPANCY. The Zynq HP ports expose their write data FIFO
 *    fill level as a read-only register (UG585 Appendix B.18, AFI_WRDATAFIFO_LEVEL
 *    at AFI base + 0x20). That is the discriminator this question needs:
 *
 *      FIFO sits FULL   -> the fabric supplies faster than DDR/HP drains.
 *                          The limit is downstream: DDR, the HP port, or QoS.
 *      FIFO sits EMPTY  -> the DataMover/interconnect is not supplying.
 *                          The limit is upstream and DDR is innocent.
 *
 *    Sampled in a SEPARATE pass from the timed one, so the extra MMIO reads
 *    cannot contaminate the timing figures they are meant to explain.
 *
 * Output is one machine-readable RESULT line, because the caller (a clock
 * sweep) needs to parse it rather than read it.
 *
 *   ggx_bench2 <dma_phys> <cmd_phys> <dst_phys> <n> <iters> [afi_base]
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

/* AFI (PS-PL HP port) register offsets, UG585 Appendix B.18. */
#define AFI_WRCHAN_CTRL      0x14
#define AFI_WRCHAN_ISSUINGCAP 0x18
#define AFI_WRQOS            0x1C
#define AFI_WRDATAFIFO_LEVEL 0x20

/* Generous: a 262 KB transfer is ~400 us, so 200 ms is 500x headroom and still
 * fails fast enough to keep an unattended sweep moving. */
#define DEADLINE_NS 200000000ull

static volatile uint32_t *regs;
static volatile uint32_t *afi;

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

/* Spin on `off` until IOC or an error bit, or the deadline expires.
 * Returns the status word; sets *timed_out. */
static uint32_t wait_ioc(int off, uint64_t t0, int *timed_out){
    uint32_t sr;
    for (;;){
        sr = rd(off);
        if (sr & (IOC_IRQ | ERR_MASK)) { *timed_out = 0; return sr; }
        if (now_ns() - t0 > DEADLINE_NS) { *timed_out = 1; return sr; }
    }
}

int main(int argc, char **argv){
    if (argc < 6 || argc > 7){
        fprintf(stderr, "usage: %s <dma_phys> <cmd_phys> <dst_phys> <n> <iters> [afi_base]\n", argv[0]);
        return 2;
    }
    uint32_t dma_phys = strtoul(argv[1], NULL, 0);
    uint32_t cmd_phys = strtoul(argv[2], NULL, 0);
    uint32_t dst_phys = strtoul(argv[3], NULL, 0);
    uint32_t n        = strtoul(argv[4], NULL, 0);
    int      iters    = atoi(argv[5]);
    uint32_t afi_phys = (argc == 7) ? strtoul(argv[6], NULL, 0) : 0;
    uint32_t nbytes   = n * 4;

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0){ perror("open /dev/mem"); return 1; }
    regs = mmap(NULL, 0x1000, PROT_READ|PROT_WRITE, MAP_SHARED, fd, dma_phys);
    if (regs == MAP_FAILED){ perror("mmap dma regs"); return 1; }
    if (afi_phys){
        afi = mmap(NULL, 0x1000, PROT_READ|PROT_WRITE, MAP_SHARED, fd, afi_phys);
        if (afi == MAP_FAILED){ perror("mmap afi"); return 1; }
    }

    wr(MM2S_DMACR, rd(MM2S_DMACR) | RUN);
    wr(S2MM_DMACR, rd(S2MM_DMACR) | RUN);

    uint64_t *t = malloc(sizeof(uint64_t) * iters);
    int warm = 5;

    /* ---- pass 1: timing, with no AFI reads in the loop ---- */
    for (int i = 0; i < iters + warm; i++){
        wr(MM2S_DMASR, IOC_IRQ);
        wr(S2MM_DMASR, IOC_IRQ);
        uint64_t t0 = now_ns();
        wr(S2MM_DA,  dst_phys);
        wr(S2MM_LEN, nbytes);
        wr(MM2S_SA,  cmd_phys);
        wr(MM2S_LEN, CMD_BYTES);
        int to = 0;
        uint32_t sr = wait_ioc(MM2S_DMASR, t0, &to);
        if (to){ printf("ERROR timeout=mm2s iter=%d mm2s_dmasr=0x%08x s2mm_dmasr=0x%08x\n",
                        i, sr, rd(S2MM_DMASR)); return 3; }
        sr = wait_ioc(S2MM_DMASR, t0, &to);
        if (to){ printf("ERROR timeout=s2mm iter=%d s2mm_dmasr=0x%08x\n", i, sr); return 3; }
        uint64_t dt = now_ns() - t0;
        if (sr & ERR_MASK){ printf("ERROR dma_err s2mm_dmasr=0x%08x\n", sr); return 1; }
        if (i >= warm) t[i-warm] = dt;
    }
    uint32_t reported = rd(S2MM_LEN);
    qsort(t, iters, sizeof(uint64_t), cmp);

    /* ---- pass 2: AFI write-FIFO occupancy, separate so it cannot skew pass 1 ---- */
    double afi_mean = -1.0; uint32_t afi_max = 0, afi_min = 0xffffffff;
    uint64_t afi_samples = 0, afi_zero = 0;
    uint32_t wrcap = 0, wrctrl = 0, wrqos = 0;
    if (afi_phys){
        wrctrl = afi[AFI_WRCHAN_CTRL>>2];
        wrcap  = afi[AFI_WRCHAN_ISSUINGCAP>>2];
        wrqos  = afi[AFI_WRQOS>>2];
        uint64_t sum = 0;
        for (int i = 0; i < 5; i++){
            wr(MM2S_DMASR, IOC_IRQ);
            wr(S2MM_DMASR, IOC_IRQ);
            uint64_t t0 = now_ns();
            wr(S2MM_DA,  dst_phys);
            wr(S2MM_LEN, nbytes);
            wr(MM2S_SA,  cmd_phys);
            wr(MM2S_LEN, CMD_BYTES);
            uint32_t sr;
            int to = 0;
            /* Sample the FIFO level while the transfer is in flight. */
            for (;;){
                sr = rd(S2MM_DMASR);
                if (sr & (IOC_IRQ | ERR_MASK)) break;
                if (now_ns() - t0 > DEADLINE_NS){ to = 1; break; }
                uint32_t lvl = afi[AFI_WRDATAFIFO_LEVEL>>2] & 0xFF;
                sum += lvl; afi_samples++;
                if (lvl > afi_max) afi_max = lvl;
                if (lvl < afi_min) afi_min = lvl;
                if (lvl == 0) afi_zero++;
            }
            if (to){ printf("ERROR timeout=s2mm_afi\n"); return 3; }
        }
        if (afi_samples) afi_mean = (double)sum / (double)afi_samples;
    }

    printf("RESULT n=%u nbytes=%u reported=%u ok=%d min_ns=%llu p50_ns=%llu p99_ns=%llu max_ns=%llu\n",
           n, nbytes, reported, reported == nbytes,
           (unsigned long long)t[0], (unsigned long long)t[iters/2],
           (unsigned long long)t[(int)(iters*0.99)], (unsigned long long)t[iters-1]);
    if (afi_phys)
        printf("AFI base=0x%08x wrctrl=0x%08x wrissuingcap=0x%08x wrqos=0x%08x "
               "fifo_mean=%.2f fifo_min=%u fifo_max=%u zero_frac=%.4f samples=%llu\n",
               afi_phys, wrctrl, wrcap, wrqos, afi_mean,
               afi_min == 0xffffffff ? 0 : afi_min, afi_max,
               afi_samples ? (double)afi_zero/(double)afi_samples : 0.0,
               (unsigned long long)afi_samples);
    return 0;
}
