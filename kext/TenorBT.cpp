// Null-modem pair of character devices.
//   /dev/tenorbt   master, opened by the user-space Qualcomm bridge (root only, exclusive)
//   /dev/cu.BLTH   slave, exists only while the master is open; macOS bluetoothd opens it as its "UART"
//   /dev/tenoruart the real Intel LPSS UART (8086:06a8) with the QCA6390 behind it (root only, exclusive)
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOFilterInterruptEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/filio.h>
#include <sys/ioctl.h>
#include <sys/proc.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <miscfs/devfs/devfs.h>
#include <kern/clock.h>

extern "C" {
int cdevsw_setkqueueok(int major, const struct cdevsw *csw, int extra_flags);
static kern_return_t km_start(kmod_info_t *, void *) { return KERN_SUCCESS; }
static kern_return_t km_stop(kmod_info_t *, void *) { return KERN_FAILURE; }  // never unload
KMOD_EXPLICIT_DECL(vn.tenor.TenorBT, "0.2.1", km_start, km_stop)
}

enum { MASTER = 0, SLAVE = 1, UART = 2, WIRE = 3, RING = 1 << 16, TERMIOS = 72, CC = 32, VMIN_ = 16, VTIME_ = 17 };
#define TBT_STATE _IOR('Q', 1, int)      // (slave open count << 1) | slave is open
#define TBT_BAUD  _IOW('Q', 2, int)      // drain, then switch the UART rate
#define TBT_STATS _IOR('Q', 3, struct Stats)

struct Ring { uint8_t *b; uint32_t r, w; uint32_t used() { return w - r; } };
static IOLock *lk;
static Ring to[4];                       // to[X]: bytes waiting to be read by X; the peer of X is X ^ 1
struct Stats { uint32_t rx, tx, overrun, lineErr, irqs, polls, lsr, msr; };
static Stats st;
static volatile uint32_t *regs;          // null until the UART is mapped
static int setBaud(int baud);
static IOPCIDevice *uartPci;
static bool powerUp();
static union { uint64_t q[64]; } selR[4], selW[4];   // struct selinfo is opaque; oversized and zeroed
static bool isOpen[4];
static int gen, devMajor = -1;
static void *slaveNode;
static uint8_t tio[TERMIOS];

static inline struct selinfo *si(void *p) { return (struct selinfo *)p; }
static void wake(int who) { if (who == WIRE) { IOLockWakeup(lk, &st, true); return; } IOLockWakeup(lk, &to[who], false); IOLockWakeup(lk, &selW[who], false); selwakeup(si(&selR[who])); selwakeup(si(&selW[who])); }

static int d_open(dev_t dev, int, int, proc_t)
{
    int me = (int)minor((uint32_t)dev);
    if (me > UART || (me == UART && !regs)) return ENXIO;
    IOLockLock(lk);
    if (me != SLAVE && isOpen[me]) { IOLockUnlock(lk); return EBUSY; }
    if (me == UART && !powerUp()) { IOLockUnlock(lk); return EIO; }   // hibernation cuts power and leaves the UART in reset
    if (me == SLAVE && !isOpen[MASTER]) { IOLockUnlock(lk); return ENXIO; }
    if (!isOpen[me]) { to[me].r = to[me].w = to[me ^ 1].r = to[me ^ 1].w = 0; if (me == SLAVE) gen++; }
    isOpen[me] = true;
    bool mk = me == MASTER;
    IOLockUnlock(lk);
    if (mk) slaveNode = devfs_make_node(makedev((uint32_t)devMajor, SLAVE), DEVFS_CHAR, 0, 0, 0666, "cu.BLTH");
    else if (me == SLAVE) IOLog("TenorBT: cu.BLTH opened by pid %d\n", proc_selfpid());
    return 0;
}

static int d_close(dev_t dev, int, int, proc_t)
{
    int me = (int)minor((uint32_t)dev);
    void *node = nullptr;
    IOLockLock(lk);
    isOpen[me] = false;
    if (me == MASTER) { node = slaveNode; slaveNode = nullptr; }
    wake(me ^ 1);
    IOLockUnlock(lk);
    if (node) devfs_remove(node);
    if (me == SLAVE) IOLog("TenorBT: cu.BLTH closed\n");
    return 0;
}

static int d_read(dev_t dev, struct uio *uio, int flag)
{
    int me = (int)minor((uint32_t)dev), err = 0; bool got = false;
    Ring &q = to[me];
    while (uio_resid(uio) > 0) {
        uint8_t tmp[512];
        IOLockLock(lk);
        while (!q.used()) {
            if (got || (me == SLAVE && !isOpen[MASTER])) goto out;
            if (flag & IO_NDELAY) { err = EWOULDBLOCK; goto out; }
            if (me == SLAVE && tio[CC + VMIN_] == 0) {
                if (!tio[CC + VTIME_]) goto out;
                AbsoluteTime dl; clock_interval_to_deadline(tio[CC + VTIME_] * 100, kMillisecondScale, &dl);
                int r = IOLockSleepDeadline(lk, &q, dl, THREAD_ABORTSAFE);
                if (r == THREAD_TIMED_OUT) goto out;
                if (r != THREAD_AWAKENED) { err = EINTR; goto out; }
            } else if (IOLockSleep(lk, &q, THREAD_ABORTSAFE) != THREAD_AWAKENED) { err = EINTR; goto out; }
        }
        {
            uint32_t n = (uint32_t)IOMin((uint64_t)q.used(), IOMin((uint64_t)uio_resid(uio), (uint64_t)sizeof(tmp)));
            for (uint32_t i = 0; i < n; i++) tmp[i] = q.b[(q.r + i) & (RING - 1)];
            q.r += n;
            if (me != UART) { IOLockWakeup(lk, &selW[me ^ 1], false); selwakeup(si(&selW[me ^ 1])); }     // room for the peer
            IOLockUnlock(lk);
            if ((err = uiomove((caddr_t)tmp, (int)n, uio))) return err;
            got = true;
        }
        continue;
out:
        IOLockUnlock(lk);
        break;
    }
    return err;
}

static int d_write(dev_t dev, struct uio *uio, int flag)
{
    int me = (int)minor((uint32_t)dev), peer = me ^ 1, err = 0; bool put = false;
    Ring &q = to[peer];
    while (uio_resid(uio) > 0) {
        uint8_t tmp[512];
        IOLockLock(lk);
        while (RING - q.used() < sizeof(tmp)) {
            if (!isOpen[peer]) err = EIO;
            else if (flag & IO_NDELAY) err = put ? 0 : EWOULDBLOCK;
            else if (IOLockSleep(lk, &selW[me], THREAD_ABORTSAFE) != THREAD_AWAKENED) err = put ? 0 : EINTR;
            else continue;
            IOLockUnlock(lk);
            return err;
        }
        IOLockUnlock(lk);                                  // one writer per side, so the room stays
        uint32_t n = (uint32_t)IOMin((uint64_t)uio_resid(uio), (uint64_t)sizeof(tmp));
        if ((err = uiomove((caddr_t)tmp, (int)n, uio))) return err;
        IOLockLock(lk);
        if (!isOpen[peer]) { IOLockUnlock(lk); return me == MASTER ? 0 : EIO; }
        if (RING - q.used() >= n) { for (uint32_t i = 0; i < n; i++) q.b[(q.w + i) & (RING - 1)] = tmp[i]; q.w += n; }
        wake(peer);
        IOLockUnlock(lk);
        put = true;
    }
    return 0;
}

static int d_select(dev_t dev, int which, void *wql, proc_t p)
{
    int me = (int)minor((uint32_t)dev), ret = 0;
    IOLockLock(lk);
    if (which == FREAD) {
        ret = (int)to[me].used();
        if (!ret && me == SLAVE && !isOpen[MASTER]) ret = 1;
        if (!ret) selrecord(p, si(&selR[me]), wql);
    } else if (which == FWRITE) {
        ret = (int)(RING - to[me ^ 1].used());
        if (ret < 512) { ret = 0; selrecord(p, si(&selW[me]), wql); }
    }
    IOLockUnlock(lk);
    return ret;
}

static int d_ioctl(dev_t dev, u_long cmd, caddr_t data, int, proc_t)
{
    int me = (int)minor((uint32_t)dev);
    uint32_t c = (uint32_t)cmd, len = IOCPARM_LEN(c);
    if (me == UART) {
        if (c == FIONBIO || c == FIOASYNC) return 0;
        if (c == TBT_BAUD) return setBaud(*(int *)data);
        if (c == TBT_STATS) { IOLockLock(lk); if (regs) { st.lsr = regs[0x14 / 4]; st.msr = regs[0x18 / 4]; } *(Stats *)data = st; IOLockUnlock(lk); return 0; }
        return ENOTTY;
    }
    if (me == MASTER) {
        if (c == FIONBIO || c == FIOASYNC) return 0;
        if (c != TBT_STATE) return ENOTTY;
        IOLockLock(lk); *(int *)data = gen << 1 | isOpen[SLAVE]; IOLockUnlock(lk);
        return 0;
    }
    if (c == FIONREAD) { IOLockLock(lk); *(int *)data = (int)to[SLAVE].used(); IOLockUnlock(lk); return 0; }
    if (c == FIONBIO || c == FIOASYNC) return 0;
    if (IOCGROUP(c) == 't') switch (c & 0xff) {
        case 19: if (len == TERMIOS) { IOLockLock(lk); memcpy(data, tio, TERMIOS); IOLockUnlock(lk); return 0; } return ENOTTY;   // TIOCGETA
        case 20: case 21: case 22:                                                                       // TIOCSETA/W/F
            if (len != TERMIOS) return ENOTTY;
            IOLockLock(lk); memcpy(tio, data, TERMIOS); if ((c & 0xff) == 22) to[SLAVE].r = to[SLAVE].w; IOLockUnlock(lk); return 0;
        case 16: IOLockLock(lk); to[SLAVE].r = to[SLAVE].w; IOLockUnlock(lk); return 0;                  // TIOCFLUSH
        case 106: *(int *)data = 0x166; return 0;                                                        // TIOCMGET: DTR RTS CTS CD DSR
        case 13: case 14: case 94: case 108: case 109: case 110: case 111: case 120: case 121: case 122: case 123: return 0;
    }
    if (IOCGROUP(c) == 'T' && !(c & IOC_OUT)) return 0;    // IOSSIOSPEED, IOSSDATALAT: no line rate here
    IOLog("TenorBT: ioctl 0x%08x refused\n", c);
    return ENOTTY;
}

// ---- Intel LPSS UART: 16550 with 32-bit registers, 64-byte FIFOs and automatic RTS/CTS ----
enum { RBR = 0, IER = 1, IIR = 2, FCR = 2, LCR = 3, MCR = 4, LSR = 5, CLK = 0x200 / 4, RESETS = 0x204 / 4 };
static bool haveIrq;
static void wr(uint32_t r, uint32_t v) { regs[r] = v; OSSynchronizeIO(); }

static void program(uint32_t m, uint32_t n)            // rate = 120 MHz * m / n / 16
{
    uint32_t v = 1 | (m << 1) | (n << 16);
    wr(IER, 0); wr(CLK, v); wr(CLK, v | 0x80000000u); wr(CLK, v);
    wr(FCR, 0x87);                                     // FIFOs on and cleared, RX trigger at half
    wr(LCR, 0x83); wr(RBR, 1); wr(IER, 0); wr(LCR, 0x03);   // divisor 1, 8N1
    wr(MCR, 0x23);                                     // DTR, RTS, auto flow control
    if (haveIrq) wr(IER, 1);
}

static bool powerUp()                                  // lock held; D0, out of reset, 115200
{
    uartPci->setMemoryEnable(true);
    uint16_t pm = uartPci->configRead16(0x84);
    if (pm & 3) { uartPci->configWrite16(0x84, pm & ~3); IOSleep(20); }
    if (regs[0x2fc / 4] == 0xffffffff) return false;   // not decoding
    wr(RESETS, 0); wr(RESETS, 7); IOSleep(5);
    program(48, 3125);
    return true;
}

static bool pump()                                     // lock held; true if any byte moved
{
    Ring &rx = to[UART], &tx = to[WIRE];
    uint32_t n = 0, s = 0;
    while (n < 4096 && (s = regs[LSR]) != 0xffffffff && (s & 1)) {
        if (s & 2) st.overrun++;
        if (s & 0x1c) st.lineErr++;
        if (rx.used() == RING) break;                  // stop draining: RTS drops by itself
        uint8_t c = (uint8_t)regs[RBR];
        if (isOpen[UART]) rx.b[rx.w++ & (RING - 1)] = c;
        n++;
    }
    st.rx += n;
    bool moved = n != 0;
    if (n && isOpen[UART]) wake(UART);
    if (tx.used() && s != 0xffffffff && (regs[LSR] & 0x20)) {
        for (n = 0; n < 64 && tx.used(); n++) regs[RBR] = tx.b[tx.r++ & (RING - 1)];
        st.tx += n; moved = true;
        IOLockWakeup(lk, &selW[UART], false); selwakeup(si(&selW[UART]));
    }
    return moved;
}

static void uartThread(void *, wait_result_t)
{
    int hot = 0;
    IOLockLock(lk);
    for (;;) {
        st.polls++;
        if (pump()) hot = 250; else if (hot) hot--;
        if (haveIrq && !(regs[LSR] & 1)) wr(IER, 1);
        // ponytail: without an interrupt this polls (about 50 ms fast, then 4 ms); DMA or a GPIO wake would save power
        uint32_t us = !isOpen[UART] ? 100000 : (hot || to[WIRE].used()) ? 200 : haveIrq ? 20000 : 4000;
        AbsoluteTime dl; clock_interval_to_deadline(us, kMicrosecondScale, &dl);
        IOLockSleepDeadline(lk, &st, dl, THREAD_UNINT);
    }
}

static int setBaud(int baud)
{
    uint32_t m, n;
    switch (baud) {
        case 115200: m = 48; n = 3125; break;
        case 1000000: m = 2; n = 15; break;
        case 2000000: m = 4; n = 15; break;
        case 3000000: m = 2; n = 5; break;
        default: return EINVAL;
    }
    int ms = 0, err = 0;
    for (;; ms++) {
        IOLockLock(lk);
        if (!to[WIRE].used() && (regs[LSR] & 0x40)) break;
        if (ms > 1000) { err = ETIMEDOUT; break; }
        IOLockUnlock(lk); IOSleep(1);
    }
    program(m, n);
    IOLockUnlock(lk);
    return err;
}

static const struct cdevsw sw = {
    d_open, d_close, d_read, d_write, d_ioctl, eno_stop, eno_reset, nullptr,
    d_select, eno_mmap, eno_strat, eno_getc, eno_putc, 0
};

class TenorBT : public IOService {
    OSDeclareDefaultStructors(TenorBT)
public:
    bool start(IOService *provider) override
    {
        uint32_t off;
        if (PE_parse_boot_argn("-tbtoff", &off, sizeof(off)) || !IOService::start(provider)) return false;
        tio[CC + VMIN_] = 1;
        lk = IOLockAlloc();
        for (int i = 0; i < 4; i++) if (!(to[i].b = (uint8_t *)IOMalloc(RING))) return false;
        if (!lk) return false;
        ::isOpen[WIRE] = true;
        devMajor = cdevsw_add(-1, &sw);
        if (devMajor < 0) return false;
        setProperty("KqueueResult", (uint64_t)(uint32_t)cdevsw_setkqueueok(devMajor, &sw, 0), 32);
        setProperty("Major", (uint64_t)devMajor, 32);
        devfs_make_node(makedev((uint32_t)devMajor, UART), DEVFS_CHAR, 0, 0, 0600, "tenoruart");
        if (!devfs_make_node(makedev((uint32_t)devMajor, MASTER), DEVFS_CHAR, 0, 0, 0600, "tenorbt")) return false;
        registerService();                             // TenorUART waits for this
        return true;
    }
};
OSDefineMetaClassAndStructors(TenorBT, IOService)

class TenorUART : public IOService {
    OSDeclareDefaultStructors(TenorUART)
    IOWorkLoop *loop;
    IOFilterInterruptEventSource *irq;
    static bool filter(OSObject *, IOFilterInterruptEventSource *)
    {
        uint32_t i = regs[IIR];
        if (i == 0xffffffff || (i & 1)) return false;
        regs[IER] = 0; st.irqs++;                      // the thread enables it again after draining
        return true;
    }
    static void action(OSObject *, IOInterruptEventSource *, int) { IOLockLock(lk); IOLockWakeup(lk, &st, true); IOLockUnlock(lk); }
    static void wait(void *me, wait_result_t) { ((TenorUART *)me)->bringUp(); thread_terminate(current_thread()); }
    void bringUp()
    {
        IOPCIDevice *pci = (IOPCIDevice *)getProvider();
        OSDictionary *d = serviceMatching("TenorBT");
        IOService *s = d ? waitForMatchingService(d, 60ULL * NSEC_PER_SEC) : nullptr;
        OSSafeReleaseNULL(d);
        if (!s) { setProperty("Result", "no TenorBT"); return; }
        s->release();
        setProperty("IntLinePin", (uint64_t)pci->configRead16(0x3c), 32);
        IOMemoryMap *map = pci->mapDeviceMemoryWithIndex(0);
        if (!map || map->getLength() < 0x300) { setProperty("Result", "no BAR"); return; }
        IOLockLock(lk);
        uartPci = pci;
        regs = (volatile uint32_t *)map->getVirtualAddress();
        bool ok = powerUp();
        if (!ok) regs = nullptr;
        IOLockUnlock(lk);
        if (!ok) { setProperty("Result", "not decoding"); return; }
        int type = 0;
        if (pci->getInterruptType(0, &type) == kIOReturnSuccess && (loop = IOWorkLoop::workLoop()) &&
            (irq = IOFilterInterruptEventSource::filterInterruptEventSource(this, action, filter, pci, 0)) &&
            loop->addEventSource(irq) == kIOReturnSuccess) {
            irq->enable();
            IOLockLock(lk); haveIrq = true; wr(IER, 1); IOLockUnlock(lk);
        }
        setProperty("Interrupt", haveIrq);
        thread_t t;
        if (kernel_thread_start(uartThread, nullptr, &t) == KERN_SUCCESS) { thread_deallocate(t); setProperty("Result", "up"); }
    }
public:
    bool start(IOService *provider) override
    {
        uint32_t off; thread_t t;
        if (PE_parse_boot_argn("-tbtoff", &off, sizeof(off)) || !OSDynamicCast(IOPCIDevice, provider) || !IOService::start(provider)) return false;
        retain();
        if (kernel_thread_start(wait, this, &t) != KERN_SUCCESS) return false;
        thread_deallocate(t);
        return true;
    }
};
OSDefineMetaClassAndStructors(TenorUART, IOService)
