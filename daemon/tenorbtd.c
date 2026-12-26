// tenorbtd: runs the Dell's Qualcomm QCA6390 Bluetooth for macOS.
// Loads the chip firmware over /dev/tenoruart, then relays H4 packets to bluetoothd through /dev/tenorbt
// (= bluetoothd's /dev/cu.BLTH, both from TenorBT.kext) and answers the Broadcom-only commands itself.
// usage: tenorbtd [-v] [init]     -v or signal USR1 prints every packet (contains pairing keys, debug only)
#include <IOKit/pwr_mgt/IOPMLib.h>
#include <IOKit/IOMessage.h>
#include <dispatch/dispatch.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <time.h>
#include <unistd.h>
#include "msbc.h"
typedef unsigned char u8;
typedef unsigned short u16;
#define BT_STATE _IOR('Q', 1, int)
#define BT_BAUD _IOW('Q', 2, int)
static const char *UART = "/dev/tenoruart", *MASTER = "/dev/tenorbt",
                  *FW = "/Library/Application Support/TenorBT";
static int fd = -1, verbose, sim;
static u8 rb[65536];
static int rn;

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}
static void say(const char *f, ...) {
    static double t0;
    if (!t0)
        t0 = now();
    va_list a;
    va_start(a, f);
    printf("%9.3f ", now() - t0);
    vprintf(f, a);
    puts("");
    va_end(a);
    fflush(stdout);
}
static void die(const char *w) {
    say("FAILED: %s (%s)", w, strerror(errno));
    exit(1);
}
static void hex(const char *w, const u8 *p, int n) {
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    struct tm m;
    localtime_r(&t.tv_sec, &m);
    printf("%02d:%02d:%02d.%03ld %s", m.tm_hour, m.tm_min, m.tm_sec, t.tv_nsec / 1000000, w);
    for (int i = 0; i < n && i < 64; i++)
        printf("%02x", p[i]);
    printf(n > 64 ? "..(%d)\n" : "\n", n);
    fflush(stdout);
}
static int ready(int f, int wr, double t) {
    fd_set s;
    FD_ZERO(&s);
    FD_SET(f, &s);
    struct timeval v = {(int)t, (int)((t - (int)t) * 1e6)};
    return select(f + 1, wr ? 0 : &s, wr ? &s : 0, 0, &v) > 0;
}
static int put(int f, const u8 *p, int n) {
    while (n) {
        ssize_t k = write(f, p, n);
        if (k > 0) {
            p += k;
            n -= k;
        } else if (k < 0 && errno != EAGAIN && errno != EINTR)
            return -1;
        else if (!ready(f, 1, 3))
            return -1;
    }
    return 0;
}
static void uput(const u8 *p, int n) {
    if (put(fd, p, n))
        die("UART write stalled");
}
static void baud(int b) {
    if (ioctl(fd, BT_BAUD, &b) && !sim)
        die("set baud");
}
static void fill(double t) {
    if (rn < (int)sizeof rb && ready(fd, 0, t)) {
        ssize_t k = read(fd, rb + rn, sizeof rb - rn);
        if (k > 0)
            rn += k;
        else if (k < 0 && errno != EAGAIN && errno != EINTR)
            die("UART read");
    }
}
/* throw away stale input. A running chip sends fd ("may I talk?") and holds everything until it hears fc, so
   never swallow that silently: answer it, and let the backlog (can be 100s of KB) run dry. awake=0 for the
   115200 boot ROM */
static void drain(int awake) {
    if (awake)
        uput((u8 *)"\xfd\xfc", 2);
    int quiet = 0;
    for (double e = now() + 3; now() < e && quiet < (awake ? 8 : 1);) {
        rn = 0;
        fill(.01);
        if (!rn) {
            quiet++;
            continue;
        }
        quiet = 0;
        if (awake && memchr(rb, 0xfd, rn))
            uput((u8 *)"\xfc", 1);
    }
    rn = 0;
}
/* length of the H4 packet at p: 0 = need more, -1 = not a packet. host: also accepts commands */
static int plen(const u8 *p, int n, int host) {
    int h = p[0] == 4 && !host ? 3 : p[0] == 1 && host ? 4 : p[0] == 3 ? 4 : p[0] == 2 || p[0] == 5 ? 5 : -1;
    if (h < 0)
        return -1;
    if (n < h)
        return 0;
    int l = h + (h == 3 ? p[2] : h == 4 ? p[3] : (p[3] | p[4] << 8) & 0x3fff);
    return n < l ? 0 : l;
}
/* take one packet from the chip into o; answers in-band-sleep wake requests */
static int take(u8 *o) {
    while (rn) {
        if (rb[0] >= 0xfc && rb[0] <= 0xfe) {
            if (rb[0] == 0xfd)
                uput((u8 *)"\xfc", 1);
            memmove(rb, rb + 1, --rn);
            continue;
        }
        int l = plen(rb, rn, 0);
        if (l < 0) {
            hex("garbage ", rb, rn < 24 ? rn : 24);
            memmove(rb, rb + 1, --rn);
            continue;
        }
        if (!l)
            return 0;
        memcpy(o, rb, l);
        rn -= l;
        memmove(rb, rb + l, rn);
        return l;
    }
    return 0;
}
static u8 ans[70000];
/* send a command, wait for its answer; returns answer length after the opcode, 0 = silence */
static int cmd(int op, const void *p, int n, double t) {
    u8 c[260] = {1, op, op >> 8, n};
    if (n)
        memcpy(c + 4, p, n);
    uput(c, n + 4);
    for (double e = now() + t; now() < e;) {
        fill(.05);
        u8 k[70000];
        int l;
        while ((l = take(k))) {
            if (l >= 7 && k[0] == 4 && k[1] == 0x0e && (k[4] | k[5] << 8) == op) {
                memcpy(ans, k + 6, l - 6);
                return l - 6;
            }
            if (l >= 7 && k[0] == 4 && k[1] == 0x0f && (k[5] | k[6] << 8) == op) {
                ans[0] = k[3];
                return 1;
            }
        }
    }
    return 0;
}
static u8 *slurp(const char *n, int *l) {
    char p[1024];
    snprintf(p, sizeof p, "%s/%s", FW, n);
    FILE *f = fopen(p, "rb");
    if (!f)
        die(p);
    u8 *b = malloc(1 << 20);
    *l = (int)fread(b, 1, 1 << 20, f);
    fclose(f);
    if (*l < 16)
        die("firmware file too short");
    return b;
}
static void tlv(const char *n, const u8 *d, int len, int lastonly) {
    double t = now();
    for (int o = 0; o < len; o += 243) {
        int k = len - o < 243 ? len - o : 243;
        u8 p[260] = {0x1e, k};
        memcpy(p + 2, d + o, k);
        if (o + k == len || !lastonly) {
            if (!cmd(0xfc00, p, k + 2, 2) || ans[0]) {
                say("%s offset %d status %d", n, o, ans[0]);
                die("firmware load");
            }
        } else {
            u8 c[264] = {1, 0, 0xfc, k + 2};
            memcpy(c + 4, p, k + 2);
            uput(c, k + 6);
        }
    }
    say("%s: %d bytes in %.2f s", n, len, now() - t);
}
/* NVM: 3 Mbaud, sleep modes off */
static void nvmfix(u8 *d, int len) {
    int L = d[1] | d[2] << 8 | d[3] << 16, ok = 0;
    if (d[0] != 2 || 4 + L > len)
        die("bad NVM file");
    for (int i = 4; i + 12 <= 4 + L;) {
        int tag = d[i] | d[i + 1] << 8, n = d[i + 2] | d[i + 3] << 8, q = i + 12;
        if (q + n > 4 + L)
            die("bad NVM tag");
        if (tag == 17 && n > 1) {
            d[q] &= 0x7f;
            d[q + 1] = 14;
            ok = 1;
        }
        if (tag == 27 && n)
            d[q] &= 0xfe;
        i = q + n;
    }
    if (!ok)
        die("NVM tag 17 missing");
}
static void chip(void) {
    fd = open(UART, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0)
        die(UART);
    baud(115200);
    drain(0);
    int fresh = cmd(0xfc00, "\x19", 1, 1);
    if (!fresh) {
        baud(3000000);
        drain(1);
        if (!cmd(0xfc00, "\x19", 1, 1))
            die("chip silent at both speeds");
    }
    int rom = ans[9] | ans[10] << 8, soc = ans[11] | ans[12] << 8;
    say("chip rom %04x soc %04x%s", rom, soc, fresh ? "" : ", firmware already loaded");
    if (rom != 0x200)
        die("unexpected chip version");
    if (fresh) {
        uput((u8 *)"\x01\x48\xfc\x01\x0e", 5);
        usleep(300000);
        baud(3000000);
        usleep(10000);
        drain(0);
        if (!cmd(0xfc00, "\x19", 1, 2))
            die("no answer at 3 Mbaud");
        int n;
        u8 *d = slurp("htbtfw20.tlv", &n);
        tlv("rampatch", d, n, d[14] == 1 || d[14] == 3);
        free(d);
        usleep(20000);
        d = slurp("htnv20.bin", &n);
        nvmfix(d, n);
        tlv("nvm", d, n, 0);
        free(d);
        cmd(0xfc17, "\x14\0", 2, 2);
    } else {
        for (int h = 1; h <= 12; h++) {
            u8 p[3] = {h, 0, 0x15};
            cmd(0x0406, p, 3, .3);
        } // say goodbye to live links, else devices wait for a dead one
        usleep(400000);
        drain(1);
    }
    if (!cmd(0x0c03, 0, 0, 2) || ans[0])
        die("HCI reset");
    if (cmd(0x1009, 0, 0, 2) >= 7)
        say("ready, address %02x:%02x:%02x:%02x:%02x:%02x", ans[6], ans[5], ans[4], ans[3], ans[2], ans[1]);
}

/* Broadcom vendor commands the Qualcomm chip must not see, plus 2 standard ones it lacks (erroneous data
   reporting). bluetoothd only checks "at least N bytes", so answers are zero padded. returns answer packet
   length, 0 = pass through */
static int fake(const u8 *k, u8 *o) {
    int op = k[1] | k[2] << 8, s = k[3] ? k[4] : 0, n = 0;
    u8 *r = o + 7;
    memset(o, 0, 64);
    if (op == 0x0c5a)
        n = 1;
    else if (op == 0x0c5b)
        n = 0;
    else if (op >> 10 != 0x3f)
        return 0;
    else {
        n = 40;
        if (op == 0xfc79)
            memcpy(r, "\x5c\xfe\0\1\1\0", 6); // verbose config: chip, target, build
        if (op == 0xfcfe) {
            r[0] = s;
            r[2] = s == 4 ? 2 : 0;
        } // firmware info; type 4 = "normal mode"
        if (op == 0xfce9 || op == 0xfd23)
            r[0] = s;
    } // answer repeats the sub-opcode
    o[0] = 4;
    o[1] = 0x0e;
    o[2] = 4 + n;
    o[3] = 1;
    o[4] = op;
    o[5] = op >> 8;
    return 7 + n;
}
/* Restart or power off: put the chip back into its boot ROM. It keeps firmware and 3 Mbaud over a warm restart,
   and the Windows driver only looks for the ROM at 115200, so Windows would come up without Bluetooth. Same
   bytes as qca_serdev_shutdown() in Linux. */
static volatile sig_atomic_t quit;
static void onterm(int x) { quit = 1; }
static void bye(void) {
    uput((u8 *)"\xfd", 1);
    usleep(10000);
    uput((u8 *)"\x01\x00\xfc\x01\x05", 5);
    usleep(50000);
    say("chip reset, bye");
    exit(0);
}
/* packets for bluetoothd wait here, so a busy bluetoothd can never block us (it may itself be blocked writing
 * to us) */
static u8 hq[1 << 18];
static int hql, lost;
static void tohost(const u8 *p, int n) {
    if (hql + n > (int)sizeof hq) {
        if (!(lost++ % 100))
            say("bluetoothd not reading, lost %d packets", lost);
        return;
    }
    memcpy(hq + hql, p, n);
    hql += n;
}
/* Headset voice. bluetoothd was written for Broadcom chips that (de)compress mSBC themselves: it speaks raw
   16 bit samples. This chip passes voice through untouched, so do the mSBC here. Every packet heard from the
   headset (7.5 ms) releases one packet to it: that keeps us on the headset's clock and never overfeeds the
   chip. */
static struct {
    int h, wide, run, fn, an, bad;
    unsigned seq;
    short prev[MSBC_N];
    u8 pcm[6400], air[600];
    msbc_t e, d;
} vo[3];
static int vofind(int h) {
    for (int i = 0; i < 3; i++)
        if (vo[i].h == h)
            return i;
    return -1;
}
static void voopen(int h, int mode) {
    int i = vofind(h);
    if (i < 0)
        i = vofind(0);
    if (i < 0)
        i = 0;
    memset(&vo[i], 0, sizeof vo[i]);
    vo[i].h = h;
    vo[i].wide = mode == 3;
    say("voice link %d up, %s", h, mode == 3 ? "mSBC" : "CVSD");
}
static void vohost(const u8 *k, int l) {
    int i = vofind((k[1] | k[2] << 8) & 0xfff);
    if (i < 0)
        return;
    l -= 4; // samples from macOS
    if (vo[i].fn + l > (int)sizeof vo[i].pcm) {
        int cut = vo[i].fn - 1920;
        memmove(vo[i].pcm, vo[i].pcm + cut, vo[i].fn -= cut);
    } // clocks drift: drop the oldest
    memcpy(vo[i].pcm + vo[i].fn, k + 4, l);
    vo[i].fn += l;
}
static void vochip(u8 *k, int l) {
    int i = vofind((k[1] | k[2] << 8) & 0xfff);
    if (i < 0) {
        tohost(k, l);
        return;
    }
    int n = l - 4;
    static const u8 sn[4] = {0x08, 0x38, 0xc8, 0xf8};
    u8 o[260];
    if (!vo[i].wide)
        tohost(k, l);
    else {
        if (vo[i].an + n > (int)sizeof vo[i].air)
            vo[i].an = 0;
        memcpy(vo[i].air + vo[i].an, k + 4, n);
        vo[i].an += n;
        while (vo[i].an >= 60) {
            u8 *a = vo[i].air;
            int at = 0;
            while (at <= vo[i].an - 60 && !(a[at] == 1 && (a[at + 1] & 15) == 8 && a[at + 2] == 0xad))
                at++;
            int ok = at <= vo[i].an - 60, use = ok ? at + 60 : 60;
            short p[MSBC_N];
            if (!ok || msbc_dec(&vo[i].d, a + at + 2, p)) {
                for (int j = 0; j < MSBC_N; j++)
                    p[j] = vo[i].prev[j] * 7 / 10;
                vo[i].bad++;
            } // lost on air: fade out the previous sound
            memcpy(vo[i].prev, p, sizeof p);
            memmove(a, a + use, vo[i].an -= use);
            o[0] = 3;
            o[1] = k[1];
            o[2] = k[2] & 0x0f;
            o[3] = 240;
            memcpy(o + 4, p, 240);
            tohost(o, 244);
        }
    }
    int need = vo[i].wide ? 240 : n;
    if (!vo[i].run && vo[i].fn >= (vo[i].wide ? 960 : 480))
        vo[i].run = 1;
    if (vo[i].run && vo[i].fn >= need) {
        o[0] = 3;
        o[1] = k[1];
        o[2] = k[2] & 0x0f;
        o[3] = n;
        if (vo[i].wide) {
            short p[MSBC_N];
            memcpy(p, vo[i].pcm, 240);
            o[3] = 60;
            o[4] = 1;
            o[5] = sn[vo[i].seq++ & 3];
            msbc_enc(&vo[i].e, p, o + 6);
            o[63] = 0;
        } else
            memcpy(o + 4, vo[i].pcm, n);
        memmove(vo[i].pcm, vo[i].pcm + need, vo[i].fn -= need);
        uput(o, o[3] + 4);
    } else
        vo[i].run = 0;
}
static void bridge(void) {
    int m = open(MASTER, O_RDWR | O_NONBLOCK);
    if (m < 0)
        die(MASTER);
    static u8 hb[70000], k[70000];
    int hn = 0, st = -1;
    msbc_init();
    if (!sim)
        system("/usr/bin/killall -9 bluetoothd 2>/dev/null"); // it may hold a dead port; a polite stop costs
                                                              // 15 s
    say("bridge up");
    for (;;) {
        if (quit)
            bye();
        fd_set s, w;
        FD_ZERO(&s);
        FD_ZERO(&w);
        FD_SET(m, &s);
        FD_SET(fd, &s);
        if (hql)
            FD_SET(m, &w);
        struct timeval v = {0, 500000};
        int x = select((m > fd ? m : fd) + 1, &s, &w, 0, &v);
        if (x < 0 && errno != EINTR)
            die("select");
        if (x < 0)
            continue;
        int g = sim;
        ioctl(m, BT_STATE, &g);
        if (g != st) {
            say("bluetoothd %s", g & 1 ? "opened the port" : "closed the port");
            st = g;
            hn = hql = 0;
            memset(vo, 0, sizeof vo);
        }
        if (FD_ISSET(fd, &s)) {
            fill(0);
            int l;
            while ((l = take(k))) {
                if (verbose)
                    hex("< ", k, l);
                if (k[0] == 4 && k[1] == 0xff)
                    continue;
                if (l >= 26 && k[0] == 4 && k[1] == 0x0e && k[4] == 2 && k[5] == 0x10)
                    k[7 + 18] |= 0x0c; // supported commands: add the 2 faked ones
                if (l >= 20 && k[0] == 4 && k[1] == 0x2c && !k[3])
                    voopen((k[4] | k[5] << 8) & 0xfff, k[19]);
                if (l >= 7 && k[0] == 4 && k[1] == 5 && !k[3]) {
                    int i = vofind((k[4] | k[5] << 8) & 0xfff);
                    if (i >= 0 && vo[i].h) {
                        say("voice link %d down, %d damaged frames", vo[i].h, vo[i].bad);
                        vo[i].h = 0;
                    }
                }
                if (!(g & 1))
                    continue;
                if (k[0] == 3)
                    vochip(k, l);
                else
                    tohost(k, l);
            }
        }
        if (hql) {
            ssize_t r = write(m, hq, hql);
            if (r > 0)
                memmove(hq, hq + r, hql -= r);
        }
        if (FD_ISSET(m, &s)) {
            ssize_t r = read(m, hb + hn, sizeof hb - hn);
            if (r <= 0) {
                usleep(20000);
                continue;
            }
            hn += r;
            while (hn) {
                int l = plen(hb, hn, 1);
                if (l < 0) {
                    hex("host byte ", hb, 16);
                    memmove(hb, hb + 1, --hn);
                    continue;
                }
                if (!l)
                    break;
                u8 o[64];
                int f = hb[0] == 1 ? fake(hb, o) : 0;
                if (verbose)
                    hex(f ? "> (faked) " : "> ", hb, l);
                if (f)
                    tohost(o, f);
                else if (hb[0] == 3 && vofind((hb[1] | hb[2] << 8) & 0xfff) >= 0)
                    vohost(hb, l);
                else
                    uput(hb, l);
                hn -= l;
                memmove(hb, hb + l, hn);
            }
        }
    }
}
/* after sleep the chip may have lost its firmware: exit, launchd starts a fresh one */
static io_connect_t pm;
static void power(void *c, io_service_t s, natural_t t, void *a) {
    if (t == kIOMessageCanSystemSleep || t == kIOMessageSystemWillSleep)
        IOAllowPowerChange(pm, (long)a);
    if (t == kIOMessageSystemHasPoweredOn) {
        say("woke up, starting over");
        _exit(0);
    }
}
static void toggle(int x) { verbose = !verbose; }
int main(int c, char **v) {
    int init = 0;
    for (int i = 1; i < c; i++) {
        if (!strcmp(v[i], "-v"))
            verbose = 1;
        if (!strcmp(v[i], "init"))
            init = 1;
    }
    if (getenv("UART")) {
        UART = getenv("UART");
        sim = 1;
    }
    if (getenv("MASTER"))
        MASTER = getenv("MASTER");
    if (getenv("FWDIR"))
        FW = getenv("FWDIR");
    u8 o[64];
    if (fake((u8 *)"\x01\xe9\xfc\x01\x05", o) != 47 || o[7] != 5 || o[2] != 44 ||
        fake((u8 *)"\x01\x03\x0c\x00", o))
        die("self check");
    signal(SIGUSR1, toggle);
    chip();
    if (init)
        return 0;
    signal(SIGTERM, onterm); // only now: while firmware loads, a TERM may simply kill us
    IONotificationPortRef p;
    io_object_t n;
    if ((pm = IORegisterForSystemPower(0, &p, power, &n)))
        IONotificationPortSetDispatchQueue(p, dispatch_queue_create("pm", 0));
    bridge();
}
