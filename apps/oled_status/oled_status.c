/* oled_status.c -- IP + CPU 占用率显示在 128x64 SSD1306 (I2C) 上
 *
 * 与 Python 版行为一致：1 Hz 刷新，第一行 IP，第二行 CPU xx%，下方进度条。
 * 依赖：仅 libc + stb_truetype.h（编译期）
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <linux/i2c-dev.h>
#include <math.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define STB_TRUETYPE_IMPLEMENTATION
#include "stb_truetype.h"

#define W 128
#define H 64
#define PAGES (H / 8)
#define FB_SIZE (W * PAGES)

#include "thinking_frames.h"

#define LINE1_Y 0
#define ROW2_Y 18
#define ROW3_Y 34
#define ROW4_Y 50
#define TEXT_PX 13
#define BAR_X0 66
#define BAR_X1 127
#define FONT_PX 16
/* 温度：0.3 的 EMA 平滑；TEMP_INVALID 表示读不到 */
#define TEMP_ALPHA 0.3f
#define TEMP_INVALID (-1000)

static uint8_t fb[FB_SIZE];
static int g_thresh = 128;
static volatile sig_atomic_t running = 1;

static void on_signal(int sig) { (void)sig; running = 0; }

/* ------------------------------- I2C ------------------------------- */

/* ---- 软件 I2C（GPIO 位翻转）----
 * 接线：VCC=GPIO49(pad50), SCL=GPIO76(pad77), SDA=GPIO50(pad51), GND=真地
 * GPIO 控制器 0xd4019000（每 bank 32 脚），pinctrl 0xd401e000
 */
#define GPIO_BASE    0xd4019000UL
#define PINCTRL_BASE 0xd401e000UL
#define BANK1 0x4
#define BANK2 0x8
#define GP_LEVEL 0x00
#define GP_SET   0x18
#define GP_CLR   0x24
#define GP_DIROUT 0x54
#define GP_DIRIN  0x60

static volatile uint32_t *g_gpio, *g_pin;
static long g_half_ns = 10000;
static int g_i2c_addr = 0x3C << 1;         /* 10 µs -> 50 kHz，可用 OLED_BB_NS 覆盖 */

static inline void regw(volatile uint32_t *b, int off, uint32_t v) { b[off / 4] = v; }
static inline uint32_t regr(volatile uint32_t *b, int off) { return b[off / 4]; }

static void scl_low(void) { regw(g_gpio, BANK2 + GP_CLR, 1u << 12); regw(g_gpio, BANK2 + GP_DIROUT, 1u << 12); }
static void scl_rel(void) { regw(g_gpio, BANK2 + GP_DIRIN, 1u << 12); }
static void sda_low(void) { regw(g_gpio, BANK1 + GP_CLR, 1u << 18); regw(g_gpio, BANK1 + GP_DIROUT, 1u << 18); }
static void sda_rel(void) { regw(g_gpio, BANK1 + GP_DIRIN, 1u << 18); }
static int  sda_val(void) { return (regr(g_gpio, BANK1 + GP_LEVEL) >> 18) & 1; }

static inline void bb_delay(void)
{
    struct timespec t0, t;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    do {
        clock_gettime(CLOCK_MONOTONIC, &t);
    } while ((t.tv_sec - t0.tv_sec) * 1000000000L + (t.tv_nsec - t0.tv_nsec) < g_half_ns);
}

static void *map_phys(unsigned long addr)
{
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) return MAP_FAILED;
    void *m = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)addr);
    close(fd);
    return m;
}

static int bb_setup(void)
{
    const char *ns = getenv("OLED_BB_NS");
    if (ns) g_half_ns = atol(ns);

    g_gpio = map_phys(GPIO_BASE);
    g_pin  = map_phys(PINCTRL_BASE);
    if (g_gpio == MAP_FAILED || g_pin == MAP_FAILED) {
        fprintf(stderr, "mmap /dev/mem failed: %s\n", strerror(errno));
        return -1;
    }

    /* 释放 SPI3（它占着 pads 76-79），否则它会把复用改回去 */
    int f = open("/sys/bus/platform/drivers/k1x-spi/unbind", O_WRONLY);
    if (f >= 0) {
        if (write(f, "d401c000.spi", 12) < 0) { /* 已解绑也可 */ }
        close(f);
    }

    /* pad50(GPIO49/VCC) pad51(GPIO50/SDA) pad77(GPIO76/SCL) -> GPIO 功能 */
    const int pads[3] = { 0xc8, 0xcc, 0x134 };
    for (int i = 0; i < 3; i++)
        regw(g_pin, pads[i], regr(g_pin, pads[i]) & ~7u);

    /* GPIO49 保持 GPIO 输入（高阻）：屏的 VCC 来自外部 3V3，
     * 焊盘只“看”不驱动，避免对灌。上一版把它设成过输出，这里显式清回输入。 */
    regw(g_gpio, BANK1 + GP_DIRIN, 1u << 17);

    scl_rel();
    sda_rel();
    return 0;
}

static void bb_start(void) { sda_rel(); scl_rel(); bb_delay(); sda_low(); bb_delay(); scl_low(); bb_delay(); }
static void bb_stop(void)  { sda_low(); bb_delay(); scl_rel(); bb_delay(); sda_rel(); bb_delay(); }

static int bb_tx(uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        if ((b >> i) & 1) sda_rel(); else sda_low();
        bb_delay();
        scl_rel(); bb_delay();
        scl_low();
    }
    sda_rel(); bb_delay();
    scl_rel(); bb_delay();
    int nack = sda_val();
    scl_low(); bb_delay();
    return nack;
}

static int i2c_open(int bus, int addr)
{
    (void)bus;
    g_i2c_addr = addr << 1;
    if (bb_setup() != 0) return -1;
    return open("/dev/null", O_RDWR);   /* 占位 fd，main 里会 close */
}

static int i2c_send(int fd, uint8_t ctrl, const uint8_t *data, size_t len)
{
    (void)fd;
    bb_start();
    if (bb_tx((uint8_t)g_i2c_addr)) {
        fprintf(stderr, "i2c: NACK on address 0x%02X\n", g_i2c_addr);
        bb_stop();
        return -1;
    }
    if (bb_tx(ctrl)) { fprintf(stderr, "i2c: NACK on control byte\n"); bb_stop(); return -1; }
    for (size_t i = 0; i < len; i++)
        if (bb_tx(data[i])) { fprintf(stderr, "i2c: NACK at byte %zu\n", i); bb_stop(); return -1; }
    bb_stop();
    return 0;
}

static int oled_cmd(int fd, const uint8_t *cmds, size_t n)
{
    return i2c_send(fd, 0x00, cmds, n);
}

static uint8_t g_prev[FB_SIZE];
static int g_prev_valid = 0;

static int oled_flush_full(int fd, const uint8_t *buf, int sh1106)
{
    if (sh1106) {
        for (int page = 0; page < PAGES; page++) {
            uint8_t c[3] = { (uint8_t)(0xB0 | page), 0x00, 0x10 };
            if (oled_cmd(fd, c, 3)) return -1;
            if (i2c_send(fd, 0x40, buf + page * W, W)) return -1;
        }
        return 0;
    }
    uint8_t addr[] = { 0x21, 0, W - 1, 0x22, 0, PAGES - 1 };
    if (oled_cmd(fd, addr, sizeof addr)) return -1;
    return i2c_send(fd, 0x40, buf, FB_SIZE);
}

/* 只发送与上一帧不同的字节；相邻差异间隔 <=2 字节时合并，减少事务数 */
static int oled_flush(int fd, const uint8_t *buf, int sh1106)
{
    if (sh1106) return oled_flush_full(fd, buf, sh1106);

    if (!g_prev_valid) {
        int r = oled_flush_full(fd, buf, 0);
        if (r == 0) { memcpy(g_prev, buf, FB_SIZE); g_prev_valid = 1; }
        return r;
    }

    for (int page = 0; page < PAGES; page++) {
        const uint8_t *cur = buf + page * W;
        uint8_t *old = g_prev + page * W;
        int x = 0;

        while (x < W) {
            if (cur[x] == old[x]) { x++; continue; }

            int start = x, end = x;
            int j = x + 1;
            while (j < W) {
                if (cur[j] != old[j]) { end = j; j++; }
                else if (j - end <= 2) { j++; }   /* 容忍 2 字节空洞 */
                else break;
            }

            uint8_t cmd[] = { 0x21, (uint8_t)start, (uint8_t)end,
                              0x22, (uint8_t)page, (uint8_t)page };
            if (oled_cmd(fd, cmd, sizeof cmd)) return -1;
            if (i2c_send(fd, 0x40, cur + start, end - start + 1)) return -1;
            memcpy(old + start, cur + start, end - start + 1);
            x = end + 1;
        }
    }
    return 0;
}

static int oled_init(int fd, int contrast, int sh1106)
{
    static const uint8_t seq[] = {
        0xAE,             /* display off */
        0xD5, 0x80,       /* clock div */
        0xA8, 0x3F,       /* multiplex 1/64 */
        0xD3, 0x00,       /* display offset */
        0x40,             /* start line 0 */
        0x8D, 0x14,       /* charge pump on */
        0x20, 0x00,       /* horizontal addressing */
        0xA1,             /* segment remap */
        0xC8,             /* COM scan dec */
        0xDA, 0x12,       /* compins */
        0xD9, 0xF1,       /* precharge */
        0xDB, 0x40,       /* vcomh */
        0xA4,             /* resume from RAM */
        0xA6              /* normal (not inverted) */
    };
    if (oled_cmd(fd, seq, sizeof seq)) return -1;

    uint8_t contrast_cmd[2] = { 0x81, (uint8_t)contrast };
    if (oled_cmd(fd, contrast_cmd, 2)) return -1;

    uint8_t blank[FB_SIZE];
    memset(blank, 0, sizeof blank);
    if (oled_flush_full(fd, blank, sh1106)) return -1;
    memset(g_prev, 0, sizeof g_prev);
    g_prev_valid = 1;

    uint8_t on = 0xAF;
    return oled_cmd(fd, &on, 1);
}

/* ---------------------------- 绘图原语 ---------------------------- */

static void put_pixel(int x, int y)
{
    if (x >= 0 && x < W && y >= 0 && y < H)
        fb[(y >> 3) * W + x] |= (uint8_t)(1u << (y & 7));
}

static void hline(int x0, int x1, int y)
{
    for (int x = x0; x <= x1; x++) put_pixel(x, y);
}

static void vline(int x, int y0, int y1)
{
    for (int y = y0; y <= y1; y++) put_pixel(x, y);
}

static void rect_outline(int x0, int y0, int x1, int y1)
{
    hline(x0, x1, y0);
    hline(x0, x1, y1);
    vline(x0, y0, y1);
    vline(x1, y0, y1);
}

static void rect_fill(int x0, int y0, int x1, int y1)
{
    for (int y = y0; y <= y1; y++)
        hline(x0, x1, y);
}

/* ------------------------------ 字体 ------------------------------ */

typedef struct {
    unsigned char *data;
    stbtt_fontinfo info;
} font_t;

static int font_load(font_t *f, const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        fprintf(stderr, "open font %s: %s\n", path, strerror(errno));
        return -1;
    }
    if (fseek(fp, 0, SEEK_END) != 0) { fclose(fp); return -1; }
    long size = ftell(fp);
    rewind(fp);
    f->data = malloc((size_t)size);
    if (!f->data) { fclose(fp); return -1; }
    if (fread(f->data, 1, (size_t)size, fp) != (size_t)size) { fclose(fp); free(f->data); return -1; }
    fclose(fp);

    int off = stbtt_GetFontOffsetForIndex(f->data, 0);
    if (off < 0 || !stbtt_InitFont(&f->info, f->data, off)) {
        fprintf(stderr, "stbtt_InitFont failed\n");
        free(f->data);
        return -1;
    }
    return 0;
}

/* UTF-8 解码：返回下一个码点，指针前移 1~4 字节。
 * 需要它是因为温度里的度数符号 U+00B0 在 UTF-8 里占两个字节。 */
static int utf8_next(const char **s)
{
    const unsigned char *p = (const unsigned char *)*s;
    unsigned char c = *p;
    if (c < 0x80) { (*s)++; return c; }

    int extra = (c >= 0xF0) ? 3 : (c >= 0xE0) ? 2 : (c >= 0xC0) ? 1 : 0;
    if (extra == 0) { (*s)++; return '?'; }

    int cp = c & (0x3F >> extra);
    (*s)++;
    while (extra--) {
        cp = (cp << 6) | ((unsigned char)**s & 0x3F);
        (*s)++;
    }
    return cp;
}

/* 与 PIL 的 truetype(size=px) 同口径：em 映射到 px */
static float font_scale(const font_t *f, float px)
{
    return stbtt_ScaleForMappingEmToPixels(&f->info, px);
}

static int text_width(const font_t *f, const char *s, float px)
{
    float sc = font_scale(f, px);
    float pen = 0.0f;
    const char *p = s;
    while (*p) {
        int cp = utf8_next(&p);
        int adv, lsb;
        stbtt_GetCodepointHMetrics(&f->info, cp, &adv, &lsb);
        pen += adv * sc;
    }
    return (int)lroundf(pen);
}

static void draw_text(const font_t *f, const char *s, int x0, int y0, float px)
{
    float sc = font_scale(f, px);
    int ascent, descent, linegap;
    stbtt_GetFontVMetrics(&f->info, &ascent, &descent, &linegap);
    int baseline = y0 + (int)lroundf(ascent * sc);

    float pen = (float)x0;
    const char *p = s;
    while (*p) {
        int cp = utf8_next(&p);
        int adv, lsb;
        stbtt_GetCodepointHMetrics(&f->info, cp, &adv, &lsb);

        int xoff, yoff, gw, gh;
        unsigned char *bmp = stbtt_GetCodepointBitmap(&f->info, 0, sc, cp,
                                                      &gw, &gh, &xoff, &yoff);
        if (bmp) {
            int gx = (int)lroundf(pen);
            for (int yy = 0; yy < gh; yy++)
                for (int xx = 0; xx < gw; xx++)
                    if (bmp[yy * gw + xx] >= g_thresh)
                        put_pixel(gx + xoff + xx, baseline + yoff + yy);
            stbtt_FreeBitmap(bmp, NULL);
        }
        pen += adv * sc;
    }
}

static float fit_px(const font_t *f, const char *s, float start, float floor_px)
{
    float px = start;
    while (px > floor_px && text_width(f, s, px) > W)
        px -= 1.0f;
    return px;
}

/* ------------------------------ 数据源 ---------------------------- */

static void read_ip(char *out, size_t n)
{
    struct ifaddrs *ifs = NULL;
    const char *prefer[] = { "wlan0", "eth0" };

    if (getifaddrs(&ifs) != 0) {
        snprintf(out, n, "no link");
        return;
    }
    for (size_t p = 0; p < 2; p++) {
        for (struct ifaddrs *i = ifs; i; i = i->ifa_next) {
            if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET) continue;
            if (strcmp(i->ifa_name, prefer[p]) != 0) continue;
            struct sockaddr_in *sa = (struct sockaddr_in *)i->ifa_addr;
            char buf[INET_ADDRSTRLEN];
            if (inet_ntop(AF_INET, &sa->sin_addr, buf, sizeof buf) &&
                strncmp(buf, "127.", 4) != 0) {
                snprintf(out, n, "%s", buf);
                freeifaddrs(ifs);
                return;
            }
        }
    }
    for (struct ifaddrs *i = ifs; i; i = i->ifa_next) {
        if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET) continue;
        if (strcmp(i->ifa_name, "lo") == 0) continue;
        if (!(i->ifa_flags & IFF_UP)) continue;
        struct sockaddr_in *sa = (struct sockaddr_in *)i->ifa_addr;
        char buf[INET_ADDRSTRLEN];
        if (inet_ntop(AF_INET, &sa->sin_addr, buf, sizeof buf) &&
            strncmp(buf, "127.", 4) != 0) {
            snprintf(out, n, "%s", buf);
            freeifaddrs(ifs);
            return;
        }
    }
    freeifaddrs(ifs);
    snprintf(out, n, "no link");
}

/* 读温度：mode -2 = 两簇最大, -1 = 平均, >=0 = 指定 zone。
 * sysfs 给的是毫摄氏度；读不到返回 TEMP_INVALID。 */
static int read_temp(int mode)
{
    int temps[8];
    int n = 0;

    for (int z = 0; z < 8; z++) {
        char path[64];
        snprintf(path, sizeof path, "/sys/class/thermal/thermal_zone%d/temp", z);
        FILE *fp = fopen(path, "r");
        if (!fp) break;
        int milli = -1;
        if (fscanf(fp, "%d", &milli) != 1) milli = -1;
        fclose(fp);
        if (milli < 0) continue;
        temps[n++] = milli;
    }
    if (n == 0) return TEMP_INVALID;

    int val;
    if (mode >= 0) {
        val = (mode < n) ? temps[mode] : temps[0];
    } else if (mode == -1) {
        long sum = 0;
        for (int i = 0; i < n; i++) sum += temps[i];
        val = (int)(sum / n);
    } else {
        val = temps[0];
        for (int i = 1; i < n; i++)
            if (temps[i] > val) val = temps[i];
    }
    return val / 1000;
}

/* 内存占用：free 的口径，(MemTotal - MemAvailable) / MemTotal */
static int read_mem_pct(void)
{
    FILE *fp = fopen("/proc/meminfo", "r");
    if (!fp) return 0;

    char line[128];
    unsigned long long total = 0, avail = 0;
    while (fgets(line, sizeof line, fp)) {
        unsigned long long v;
        if (strncmp(line, "MemTotal:", 9) == 0 &&
            sscanf(line + 9, "%llu", &v) == 1)
            total = v;
        else if (strncmp(line, "MemAvailable:", 13) == 0 &&
                 sscanf(line + 13, "%llu", &v) == 1)
            avail = v;
    }
    fclose(fp);
    if (total == 0) return 0;
    return (int)lround(100.0 * (double)(total - avail) / (double)total);
}

/* 返回 (total, idle)，单位 jiffies；所有字段求和，iowait 计入 idle —— 与
 * Python 版一致。 */
static void cpu_sample(unsigned long long *total, unsigned long long *idle)
{
    FILE *fp = fopen("/proc/stat", "r");
    if (!fp) { *total = 0; *idle = 0; return; }
    char line[512];
    if (!fgets(line, sizeof line, fp)) { fclose(fp); *total = 0; *idle = 0; return; }
    fclose(fp);

    char *p = line + 3; /* 跳过 "cpu" */
    unsigned long long v[10] = { 0 };
    int i = 0;
    while (i < 10) {
        char *end = NULL;
        unsigned long long x = strtoull(p, &end, 10);
        if (end == p) break;
        v[i++] = x;
        p = end;
    }
    unsigned long long t = 0;
    for (int k = 0; k < 10; k++) t += v[k];
    *total = t;
    *idle = v[3] + v[4];
}

/* ------------------------------ 画面 ------------------------------ */

/* 一行：左边 13 px 文字，右边 62 px 进度条（x=66..127） */
static void draw_row(const font_t *f, const char *text, int y, int pct)
{
    /* 文字与条只留 3 px；极端长文本（如 100°C）自动降字号，保证不压到条 */
    float tpx = TEXT_PX;
    while (tpx > 10.0f && text_width(f, text, tpx) > BAR_X0 - 3)
        tpx -= 1.0f;
    draw_text(f, text, 0, y, tpx);

    rect_outline(BAR_X0, y + 1, BAR_X1, y + 11);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    int inner = (BAR_X1 - BAR_X0 + 1) - 4;   /* 58 px */
    int filled = (int)((long)inner * pct / 100);
    if (filled > 0)
        rect_fill(BAR_X0 + 2, y + 3, BAR_X0 + 1 + filled, y + 9);
}

static void draw_frame(const font_t *f, const char *ip, int cpu_pct, int mem_pct,
                       int temp_c, float px_ip)
{
    memset(fb, 0, sizeof fb);
    draw_text(f, ip, 0, LINE1_Y, px_ip);

    char buf[24];
    snprintf(buf, sizeof buf, "CPU %3d%%", cpu_pct);
    draw_row(f, buf, ROW2_Y, cpu_pct);

    snprintf(buf, sizeof buf, "MEM %3d%%", mem_pct);
    draw_row(f, buf, ROW3_Y, mem_pct);

    if (temp_c > -100)
        snprintf(buf, sizeof buf, "TEM %d\xc2\xb0" "C", temp_c);
    else
        snprintf(buf, sizeof buf, "TEM --");
    draw_row(f, buf, ROW4_Y, temp_c > -100 ? temp_c : 0);
}

enum voice_mode { PANEL, LISTEN, THINK, SPEAK };
static const char *const mode_names[] = { "idle", "listen", "think", "speak" };

struct voice_display {
    int fd;
    uid_t owner;
    enum voice_mode mode;
    unsigned level;
    double updated;
    double entered;
    float smooth;
};

static void orb_point(double angle, double radius, int thickness)
{
    int x = 64 + (int)lround(radius * cos(angle));
    int y = 32 + (int)lround(radius * sin(angle));
    put_pixel(x, y);
    if (thickness) {
        put_pixel(x + 1, y);
        put_pixel(x, y + 1);
    }
}

static void draw_voice(struct voice_display *voice, double now)
{
    const double turn = 6.283185307179586;
    const double t = now - voice->entered;
    float level = voice->level / 100.0f;
    voice->smooth += (level - voice->smooth) * (level > voice->smooth ? 0.65f : 0.3f);
    memset(fb, 0, sizeof fb);

    if (voice->mode == THINK) {
        int frame = lround(t * 12.0) % THINK_FRAME_COUNT;
        for (int page = 0; page < THINK_FRAME_PAGES; page++)
            memcpy(fb + (THINK_FRAME_PAGE + page) * W + THINK_FRAME_LEFT,
                   think_frames[frame][page], THINK_FRAME_WIDTH);
        return;
    }

    for (int i = 0; i < 144; i++) {
        double angle = turn * i / 144;
        if (voice->mode == LISTEN) {
            double radius = 16.5 + 1.5 * sin(t * 3.3) + 4 * voice->smooth;
            orb_point(angle, radius, 1);
            if (i % 6 == 0)
                orb_point(angle, radius + 5, 0);
        } else {
            double radius = 17.0 + voice->smooth * (3.0 + 5.5 * sin(angle * 3 - t * 9));
            orb_point(angle, radius, 1);
            if (i % 3 == 0)
                orb_point(angle, radius - 2.5, 0);
        }
    }
}

static int parse_uid(const char *text, uid_t *uid)
{
    char *end;
    errno = 0;
    unsigned long value = strtoul(text, &end, 10);
    if (errno || end == text || *end || (uid_t)value != value || (uid_t)value == (uid_t)-1)
        return -1;
    *uid = (uid_t)value;
    return 0;
}

static int voice_open(struct voice_display *voice)
{
    struct sockaddr_un addr = { .sun_family = AF_UNIX };
    /* An abstract socket disappears when the process closes it. */
    int size = snprintf(addr.sun_path + 1, sizeof addr.sun_path - 1,
                        "robot-project-oled-%lu", (unsigned long)voice->owner);
    if (size < 0 || (size_t)size >= sizeof addr.sun_path - 1) return -1;
    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    int credentials = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_PASSCRED, &credentials, sizeof credentials) != 0 ||
        bind(fd, (struct sockaddr *)&addr, offsetof(struct sockaddr_un, sun_path) + 1 + size) != 0) {
        perror("OLED voice socket");
        close(fd);
        return -1;
    }
    voice->fd = fd;
    return 0;
}

static void voice_read(struct voice_display *voice, double now)
{
    /* Bound the work per frame even if a client sends too quickly. */
    for (int i = 0; i < 32; i++) {
        char data[40];
        union {
            struct cmsghdr align;
            char data[CMSG_SPACE(sizeof(struct ucred))];
        } control;
        struct iovec io = { .iov_base = data, .iov_len = sizeof data - 1 };
        struct msghdr message = {
            .msg_iov = &io, .msg_iovlen = 1,
            .msg_control = control.data, .msg_controllen = sizeof control.data,
        };
        ssize_t length = recvmsg(voice->fd, &message, 0);
        if (length < 0) break;
        if (message.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) continue;
        struct cmsghdr *c = CMSG_FIRSTHDR(&message);
        if (!c || c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_CREDENTIALS ||
            c->cmsg_len < CMSG_LEN(sizeof(struct ucred))) continue;
        struct ucred sender;
        memcpy(&sender, CMSG_DATA(c), sizeof sender);
        if (sender.uid != voice->owner) continue;

        data[length] = '\0';
        char name[16], extra;
        unsigned level;
        if (sscanf(data, "%15s %u %c", name, &level, &extra) != 2 || level > 100)
            continue;
        for (int mode = PANEL; mode <= SPEAK; mode++) {
            if (strcmp(name, mode_names[mode]) != 0) continue;
            if (voice->mode != (enum voice_mode)mode) {
                voice->entered = now;
                voice->smooth = 0;
            }
            if (mode == PANEL && voice->mode != PANEL)
                puts("display_idle_reason=command");
            voice->mode = (enum voice_mode)mode;
            voice->level = level;
            voice->updated = now;
            break;
        }
    }
    if (voice->mode != PANEL && now - voice->updated >= 3.0) {
        puts("display_idle_reason=heartbeat_timeout");
        voice->mode = PANEL;
    }
}

static double monotonic(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

static void sleep_until(double deadline)
{
    for (;;) {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        double now = (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
        double left = deadline - now;
        if (left <= 0) return;
        struct timespec req;
        req.tv_sec = (time_t)left;
        req.tv_nsec = (long)((left - (double)req.tv_sec) * 1e9);
        nanosleep(&req, NULL);
        if (!running) return;
    }
}

static int save_frame(const char *path)
{
    FILE *out = fopen(path, "wb");
    if (!out) {
        perror(path);
        return -1;
    }
    int failed = fwrite(fb, 1, FB_SIZE, out) != FB_SIZE;
    if (fclose(out) != 0) failed = 1;
    return failed ? -1 : 0;
}

/* ------------------------------ main ------------------------------ */

int main(int argc, char **argv)
{
    int bus = 4, addr = 0x3C, contrast = 0xCF, sh1106 = 0, once = 0, voice_enabled = 0;
    double interval = 1.0;
    const char *font_path = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf";
    const char *dump_path = NULL;
    const char *preview_path = NULL;
    const char *test_ip = NULL;
    int test_pct = -1;
    int test_mem = -1;
    int temp_mode = -2;   /* 默认两簇最大值 */
    int temp_off = 0;
    uid_t voice_uid = getuid();
    const char *sudo_uid = getenv("SUDO_UID");
    /* Keep manual sudo launches connected to the invoking user's voice assistant. */
    if (geteuid() == 0 && sudo_uid) parse_uid(sudo_uid, &voice_uid);

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp(a, "--bus") && i + 1 < argc) bus = atoi(argv[++i]);
        else if (!strcmp(a, "--address") && i + 1 < argc) addr = (int)strtol(argv[++i], NULL, 0);
        else if (!strcmp(a, "--contrast") && i + 1 < argc) contrast = (int)strtol(argv[++i], NULL, 0);
        else if (!strcmp(a, "--interval") && i + 1 < argc) interval = atof(argv[++i]);
        else if (!strcmp(a, "--ctrl") && i + 1 < argc) sh1106 = !strcmp(argv[++i], "sh1106");
        else if (!strcmp(a, "--font") && i + 1 < argc) font_path = argv[++i];
        else if (!strcmp(a, "--dump") && i + 1 < argc) dump_path = argv[++i];
        else if (!strcmp(a, "--preview") && i + 1 < argc) preview_path = argv[++i];
        else if (!strcmp(a, "--voice")) voice_enabled = 1;
        else if (!strcmp(a, "--voice-uid") && i + 1 < argc) {
            if (parse_uid(argv[++i], &voice_uid) != 0 ||
                (geteuid() != 0 && voice_uid != getuid())) {
                fprintf(stderr, "invalid --voice-uid\n");
                return 2;
            }
        }
        else if (!strcmp(a, "--thresh") && i + 1 < argc) g_thresh = atoi(argv[++i]);
        else if (!strcmp(a, "--temp-zone") && i + 1 < argc) {
            const char *v = argv[++i];
            if (!strcmp(v, "max")) temp_mode = -2;
            else if (!strcmp(v, "avg")) temp_mode = -1;
            else temp_mode = atoi(v);
        }
        else if (!strcmp(a, "--no-temp")) temp_off = 1;
        else if (!strcmp(a, "--test-ip") && i + 1 < argc) test_ip = argv[++i];
        else if (!strcmp(a, "--test-pct") && i + 1 < argc) test_pct = atoi(argv[++i]);
        else if (!strcmp(a, "--test-mem") && i + 1 < argc) test_mem = atoi(argv[++i]);
        else if (!strcmp(a, "--once")) once = 1;
        else if (!strcmp(a, "-h") || !strcmp(a, "--help")) {
            printf("usage: %s [--bus 4] [--address 0x3C] [--ctrl ssd1306|sh1106]\n"
                   "          [--contrast 0xCF] [--interval 1.0] [--font PATH]\n"
                   "          [--dump FILE] [--once] [--temp-zone max|avg|N]\n"
                   "          [--no-temp] [--thresh N] [--voice] [--voice-uid UID]\n"
                   "          [--preview FILE]\n", argv[0]);
            return 0;
        } else {
            fprintf(stderr, "unknown arg: %s\n", a);
            return 2;
        }
    }

    if (!isfinite(interval) || interval <= 0 || (dump_path && preview_path)) {
        fprintf(stderr, "invalid output options or refresh interval\n");
        return 2;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);

    font_t font;
    if (font_load(&font, font_path) != 0) return 1;

    struct voice_display voice = { .fd = -1, .owner = voice_uid };
    if (voice_enabled && voice_open(&voice) != 0) {
        free(font.data);
        return 1;
    }

    int fd = -1;
    if (!dump_path && !preview_path) {
        fd = i2c_open(bus, addr);
        if (fd < 0 || oled_init(fd, contrast, sh1106) != 0) {
            if (fd >= 0) close(fd);
            if (voice.fd >= 0) close(voice.fd);
            free(font.data);
            return 1;
        }
    }

    unsigned long long p_total = 0, p_idle = 0;
    cpu_sample(&p_total, &p_idle);

    char ip[32] = "no link";
    double ip_at = 0.0;
    float px_ip = FONT_PX;
    int pct = 0;
    int mem_pct = 0;
    float mem_ema = 0.0f;
    int have_mem = 0;
    int temp_c = TEMP_INVALID;
    float temp_ema = 0.0f;
    int have_temp = 0;
    char last_ip[32] = "";
    int rc = 0;
    double last_full = monotonic();
    double next = last_full;
    enum voice_mode displayed = PANEL;
    while (running) {
        double now = monotonic();
        if (voice.fd >= 0) {
            voice_read(&voice, now);
            if (displayed != voice.mode) {
                displayed = voice.mode;
                next = now;
                printf("display=%s\n", mode_names[displayed]);
                fflush(stdout);
            }
            if (next > now) {
                struct pollfd socket_poll = { .fd = voice.fd, .events = POLLIN };
                poll(&socket_poll, 1, (int)ceil(fmin(next - now, 1.0) * 1000));
                continue;
            }
        }
        const double frame_interval = voice.mode == PANEL ? interval : 1.0 / 12.0;

        if (voice.mode == PANEL) {
            if (test_ip) {
                snprintf(ip, sizeof ip, "%s", test_ip);
                if (strcmp(ip, last_ip) != 0) {
                    snprintf(last_ip, sizeof last_ip, "%s", ip);
                    px_ip = fit_px(&font, ip, FONT_PX, 10.0f);
                }
                ip_at = now;
            } else if (now - ip_at > 5.0 || last_ip[0] == '\0') {
                read_ip(ip, sizeof ip);
                ip_at = now;
                if (strcmp(ip, last_ip) != 0) {
                    snprintf(last_ip, sizeof last_ip, "%s", ip);
                    px_ip = fit_px(&font, ip, FONT_PX, 10.0f);
                }
            }

            unsigned long long total, idle;
            cpu_sample(&total, &idle);
            unsigned long long dt = total - p_total;
            unsigned long long di = idle - p_idle;
            /* 差分窗口至少 40 jiffies（约 1 秒满负载的 5%）。刚启动时
             * 两次采样间隔只有几微秒，dt 太小会把 0/1 算成 100%，直接丢弃。 */
            if (dt >= 40)
                pct = (int)lround(100.0 * (double)(dt - di) / (double)dt);
            p_total = total;
            p_idle = idle;

            if (test_pct >= 0) pct = test_pct;

            if (temp_off) {
                temp_c = TEMP_INVALID;
            } else {
                int raw = read_temp(temp_mode);
                if (raw == TEMP_INVALID) {
                    temp_c = TEMP_INVALID;
                } else if (have_temp) {
                    temp_ema += TEMP_ALPHA * ((float)raw - temp_ema);
                    temp_c = (int)lroundf(temp_ema);
                } else {
                    temp_ema = (float)raw;
                    have_temp = 1;
                    temp_c = raw;
                }
            }

            {
                int raw_mem = test_mem >= 0 ? test_mem : read_mem_pct();
                if (have_mem) {
                    mem_ema += 0.3f * ((float)raw_mem - mem_ema);
                    mem_pct = (int)lroundf(mem_ema);
                } else {
                    mem_ema = (float)raw_mem;
                    have_mem = 1;
                    mem_pct = raw_mem;
                }
            }

            draw_frame(&font, ip, pct, mem_pct, temp_c, px_ip);
        } else {
            draw_voice(&voice, now);
        }

        if (dump_path) {
            rc = save_frame(dump_path) != 0;
            printf("ip=%s cpu=%d%% mem=%d%% temp=%d dumped %s\n",
                   ip, pct, mem_pct, temp_c, dump_path);
            break;
        }

        if (preview_path) {
            if (save_frame(preview_path) != 0) { rc = 1; break; }
        } else {
            if (now - last_full >= 30.0) {
                g_prev_valid = 0;
                last_full = now;
            }
            if (oled_flush(fd, fb, sh1106) != 0) { rc = 1; break; }
        }
        if (voice.mode == PANEL) {
            printf("ip=%s cpu=%d%% mem=%d%% temp=%dC\n", ip, pct, mem_pct, temp_c);
            fflush(stdout);
        }
        if (once) break;

        next += frame_interval;
        if (monotonic() - next > frame_interval) next = monotonic();
        if (voice.fd < 0) sleep_until(next);
    }

    if (voice.fd >= 0) close(voice.fd);
    if (fd >= 0) {
        uint8_t off = 0xAE;
        oled_cmd(fd, &off, 1);
        close(fd);
    }
    free(font.data);
    return rc;
}
