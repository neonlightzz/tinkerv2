// SPDX-License-Identifier: GPL-3.0-only OR GPL-2.0-only
// Copyright (c) 2026 NeonLightzz
// /dev/sdrring: cached, READ-ONLY mapping of both SDR I/Q rings (0xFAD76000 .. +0xB5000, ring A at +0x780, ring B
// at +0x5A780) plus an ioctl that invalidates a byte range of the D-cache before it is read. ~549 MB/s instead of ~165.
//
// Built without kernel headers for 4.9.130-rt125: addresses from kallsyms, struct offsets checked against DJI's
// pigeon_modem.ko. Do not call ktime_get (it crashes). Do not load it on any other kernel.
//
// Safety: VM_WRITE mappings are refused and VM_MAYWRITE is cleared, so nothing can write to the radio buffers.
// Invalidate only touches lines inside the rings, and those are never dirty.
typedef unsigned int u32;

#define K_IOREMAP_CACHE   0xc0117794u
#define K_IOUNMAP         0xc01174e4u
#define K_PRINTK          0xc020db3cu
#define K_REMAP_PFN_RANGE 0xc02411ecu
#define K_MISC_REGISTER   0xc0478278u
#define K_MISC_DEREGISTER 0xc04783d0u
#define K_PGPROT_USER     0xc0ea33d4u

typedef void *(*ioremap_fn)(u32 phys, u32 size);
typedef void (*iounmap_fn)(volatile void *addr);
typedef int (*printk_fn)(const char *fmt, ...);
typedef int (*remap_fn)(void *vma, u32 addr, u32 pfn, u32 size, u32 prot);
typedef int (*misc_fn)(void *misc);
#define printk ((printk_fn)K_PRINTK)

#define MAP_PHYS 0xFAD76000u
#define MAP_LEN  0xB5000u
#define RING_A   0x780u
#define RING_END (0x5A780u + 0x5A000u)      // end of ring B

#define VMA_START  0x00
#define VMA_END    0x04
#define VMA_FLAGS  0x28
#define VMA_PGOFF  0x4C
#define VM_WRITE    0x00000002u
#define VM_MAYWRITE 0x00000020u
#define L_PTE_RDONLY 0x080u
#define L_PTE_USER   0x100u
#define L_PTE_XN     0x200u

#define SDR_IOC_MAGIC 0x53520000u            // cmd = magic | (len / 64), arg = byte offset

static unsigned char *g_kva;                  // cached kernel alias, used only for invalidation

static inline u32 rd32(void *p, u32 off) { return *(volatile u32 *)((unsigned char *)p + off); }

static int sdr_mmap(void *file, void *vma) {
    (void)file;
    u32 start = rd32(vma, VMA_START), end = rd32(vma, VMA_END), pgoff = rd32(vma, VMA_PGOFF);
    u32 flags = rd32(vma, VMA_FLAGS);
    u32 size = end - start;
    if (flags & VM_WRITE) return -1;                          // -EPERM
    if (pgoff > (MAP_LEN >> 12) || size > MAP_LEN - (pgoff << 12)) return -22;   // -EINVAL
    *(volatile u32 *)((unsigned char *)vma + VMA_FLAGS) = flags & ~VM_MAYWRITE;
    u32 prot = *(volatile u32 *)K_PGPROT_USER | L_PTE_USER | L_PTE_RDONLY | L_PTE_XN;
    return ((remap_fn)K_REMAP_PFN_RANGE)(vma, start, (MAP_PHYS >> 12) + pgoff, size, prot);
}

static long sdr_ioctl(void *file, u32 cmd, u32 arg) {
    (void)file;
    if ((cmd & 0xFFFF0000u) != SDR_IOC_MAGIC) return -25;    // -ENOTTY
    u32 len = (cmd & 0xFFFFu) * 64u, off = arg;
    if (off < RING_A || off > RING_END || len > RING_END - off) return -22;
    u32 va = (u32)(g_kva + off), e = va + len;
    for (va &= ~63u; va < e; va += 64)
        __asm__ volatile("mcr p15, 0, %0, c7, c6, 1" : : "r"(va) : "memory");    // DCIMVAC
    __asm__ volatile("dsb" : : : "memory");
    return 0;
}

struct modstruct {
    char pad0[12];
    char name[0xE8 - 12];
    int (*init)(void);
    char pad1[0x1EC - 0xEC];
    void (*exit)(void);
    char pad2[0x200 - 0x1F0];
} __attribute__((aligned(64)));
extern struct modstruct __this_module;

static void *fops[32] = {
    [0]    = &__this_module,           // owner
    [0x24 / 4] = (void *)sdr_ioctl,    // unlocked_ioctl
    [0x2C / 4] = (void *)sdr_mmap,     // mmap
};

static struct {
    int minor;
    const char *name;
    void *fops;
    void *list_next, *list_prev;
    void *parent, *this_device, *groups;
    const char *nodename;
    unsigned short mode;
} misc = { 255, "sdrring", fops, 0, 0, 0, 0, 0, 0, 0 };

int init_module(void) {
    g_kva = ((ioremap_fn)K_IOREMAP_CACHE)(MAP_PHYS, MAP_LEN);
    if (!g_kva) { printk("\0013sdrring: ioremap_cache failed\n"); return -12; }
    int r = ((misc_fn)K_MISC_REGISTER)(&misc);
    if (r) {
        printk("\0013sdrring: misc_register failed %d\n", r);
        ((iounmap_fn)K_IOUNMAP)(g_kva);
        return r;
    }
    printk("\0016sdrring: /dev/sdrring ready (minor %d, prot %08x)\n", misc.minor,
           *(volatile u32 *)K_PGPROT_USER | L_PTE_USER | L_PTE_RDONLY | L_PTE_XN);
    return 0;
}

void cleanup_module(void) {
    ((misc_fn)K_MISC_DEREGISTER)(&misc);
    ((iounmap_fn)K_IOUNMAP)(g_kva);
    printk("\0016sdrring: removed\n");
}

__attribute__((section(".gnu.linkonce.this_module"), used))
struct modstruct __this_module = { .name = "sdrring", .init = init_module, .exit = cleanup_module };

__attribute__((section(".modinfo"), used, aligned(1)))
static const char modinfo[] =
    "license=GPL\0"
    "depends=\0"
    "vermagic=4.9.130-rt125-647248-g7084ccf23c3c SMP preempt mod_unload ARMv7 p2v8 ";
