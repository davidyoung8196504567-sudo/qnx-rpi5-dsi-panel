// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 David Young
/*
 * rp1dsi - standalone QNX 8 bring-up of the Raspberry Pi 5 RP1 MIPI0 DSI
 * output for the Raspberry Pi 7"-protocol panel (TC358762 bridge, 800x480,
 * power/backlight MCU at I2C 0x45). Freenove FNK0100 here.
 *
 * Ported from rpi-linux 6.12 (fefecb86, third_party/rpi-linux-6.12):
 *   drivers/gpu/drm/rp1/rp1-dsi/rp1_dsi_dsi.c   DSI host + D-PHY   (GPL-2.0-or-later)
 *   drivers/gpu/drm/rp1/rp1-dsi/rp1_dsi_dma.c   DPI DMA scanout    (GPL-2.0-or-later)
 *   drivers/gpu/drm/rp1/rp1-dsi/rp1_dsi.c       enable ordering    (GPL-2.0-or-later)
 *   drivers/gpu/drm/bridge/tc358762.c           bridge init        (GPL-2.0)
 *   drivers/regulator/rpi-panel-attiny-regulator.c  panel power   (GPL-2.0)
 *   drivers/clk/clk-rp1.c                       MIPI0 DPI clock    (GPL-2.0)
 *   panel-simple.c raspberrypi_7inch_mode       timings
 * Copyright of the original code: Raspberry Pi Ltd and the respective authors.
 *
 * Differences from Linux: no DRM; one fixed mode; polling instead of
 * interrupts (MIPICFG_INTE and DPI_DMA_IRQ_EN stay 0); the panel MCU is
 * driven through QNX's /dev/i2c6 with split write/STOP/read transfers.
 *
 *   rp1dsi start [--phys] [--screen=ID]
 *                           bring up, show a test pattern, run until SIGTERM/SIGINT;
 *                           with --screen, mirror the Screen display whose
 *                           id_string is ID (a virtual 800x480 display) at ~30 fps
 *   rp1dsi start --stream=ID [--screen=ID] [--ctx=N]
 *                           --touch-flip=xy|x|y|none (default xy: the touch layer is 180 deg to the LCD)
 *                           --no-osk: no on-screen keyboard (default: a tab at the bottom-right opens it)
 *                           --mirror-touch=pointer|mtouch|both: how panel touches reach the mirrored HDMI
 *                             desktop (default both: every finger as a Screen touch event, the first also
 *                             as a left-button mouse, which the launcher needs; Weston's QNX backend
 *                             turns touch into one pointer, so apps under the Developer Desktop see one finger)
 *                           --no-touch leaves the FT5406 in reset (touch is on by default)
 *                           --screen=#N selects Screen display index N instead of an id_string
 *                           show the Screen stream published as ID by a panel
 *                           app (see src/panelapp); while no producer is
 *                           connected, mirror --screen (if given)
 *   rp1dsi status           read-only register dump
 *
 * By default the DMA address is 0x10_0000_0000 + phys (bcm2712 PCIe
 * dma-ranges); --phys uses the plain physical address.
 */
#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <hw/i2c.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include "mirror.h"
#include "stream.h"
#include "touch.h"
#include "osk.h"

/* ---- addresses (bcm2712-rpi-5-b.dtb: CPU = 0x1f_0000_0000 + RP1 - 0xc0_4000_0000) ---- */
#define RP1_CPU         0x1f00000000ULL
#define CLOCKS_PA       (RP1_CPU + 0x018000)
#define DSI0_DMA_PA     (RP1_CPU + 0x118000)
#define DSI0_HOST_PA    (RP1_CPU + 0x11c000)
#define DSI0_CFG_PA     (RP1_CPU + 0x120000)
#define RP1_DMA_OFFSET  0x1000000000ULL

/* ---- clk-rp1.c ---- */
#define CLK_MIPI0_CFG_CTRL           0x000c4
#define VIDEO_CLK_MIPI0_DPI_CTRL     0x04020
#define VIDEO_CLK_MIPI0_DPI_DIV_INT  0x04024
#define VIDEO_CLK_MIPI0_DPI_DIV_FRAC 0x04028
#define VIDEO_CLK_MIPI0_DPI_SEL      0x0402c
#define CLK_CTRL_ENABLE              (1u << 11)
#define CLK_CTRL_AUXSRC_MASK         0x000003e0
#define CLK_CTRL_AUXSRC_SHIFT        5
#define MIPI0_DPI_AUX_BYTECLK        3   /* parents[3] = clksrc_mipi0_dsi_byteclk */

/* ---- rp1_dsi_dsi.c ---- */
#define DSI_VERSION_CFG       0x000
#define DSI_PWR_UP            0x004
#define DSI_CLKMGR_CFG        0x008
#define DSI_DPI_COLOR_CODING  0x010
#define DSI_DPI_CFG_POL       0x014
#define DSI_DPI_LP_CMD_TIM    0x018
#define DSI_PCKHDL_CFG        0x02C
#define  DSI_PCKHDL_EOTP_TX_EN (1u << 0)
#define  DSI_PCKHDL_BTA_EN     (1u << 2)
#define DSI_GEN_VCID          0x030
#define DSI_MODE_CFG          0x034
#define DSI_VID_MODE_CFG      0x038
#define  DSI_VID_MODE_LP_CMD_EN  (1u << 15)
#define  DSI_VID_MODE_LP_HFP_EN  (1u << 13)
#define  DSI_VID_MODE_LP_HBP_EN  (1u << 12)
#define  DSI_VID_MODE_LP_VACT_EN (1u << 11)
#define  DSI_VID_MODE_LP_VFP_EN  (1u << 10)
#define  DSI_VID_MODE_LP_VBP_EN  (1u << 9)
#define  DSI_VID_MODE_LP_VSA_EN  (1u << 8)
#define DSI_VID_PKT_SIZE      0x03C
#define DSI_VID_NUM_CHUNKS    0x040
#define DSI_VID_NULL_SIZE     0x044
#define DSI_VID_HSA_TIME      0x048
#define DSI_VID_HBP_TIME      0x04C
#define DSI_VID_HLINE_TIME    0x050
#define DSI_VID_VSA_LINES     0x054
#define DSI_VID_VBP_LINES     0x058
#define DSI_VID_VFP_LINES     0x05C
#define DSI_VID_VACTIVE_LINES 0x060
#define DSI_CMD_MODE_CFG      0x068
#define  DSI_CMD_MODE_ALL_LP   0x10f7f00
#define DSI_GEN_HDR           0x06C
#define DSI_GEN_PLD_DATA      0x070
#define DSI_CMD_PKT_STATUS    0x074
#define DSI_TO_CNT_CFG        0x078
#define DSI_BTA_TO_CNT        0x08C
#define DSI_LPCLK_CTRL        0x094
#define DSI_PHY_TMR_LPCLK_CFG 0x098
#define DSI_PHY_TMR_CFG       0x09C
#define  DSI_PHY_TMR_HS2LP_LSB 16
#define  DSI_PHY_TMR_LP2HS_LSB 0
#define DSI_PHYRSTZ           0x0A0
#define  DSI_PHYRSTZ_SHUTDOWNZ (1u << 0)
#define  DSI_PHYRSTZ_RSTZ      (1u << 1)
#define DSI_PHY_IF_CFG        0x0A4
#define DSI_PHY_STATUS        0x0B0
#define DSI_PHY_TST_CTRL0     0x0B4
#define  DPHY_CTRL0_TESTCLK    (1u << 1)
#define  DPHY_CTRL0_TESTCLR    (1u << 0)
#define DSI_PHY_TST_CTRL1     0x0B8
#define  DPHY_CTRL1_TESTEN     (1u << 16)

#define DPHY_PLL_INPUT_DIV_OFFSET    0x17
#define DPHY_PLL_LOOP_DIV_OFFSET     0x18
#define DPHY_PLL_DIV_CTRL_OFFSET     0x19
#define DPHY_CLK_PN_SWAP             0x35
#define DPHY_HS_RX_CTRL_LANE0_OFFSET 0x44
#define DPHY_D0_PN_SWAP              0x45
#define DPHY_D1_PN_SWAP              0x55
#define DPHY_D2_PN_SWAP              0x85
#define DPHY_D3_PN_SWAP              0x95

#define MIPICFG_CFG       0x04
#define MIPICFG_INTE      0x2c
#define MIPICFG_BLOCK_ID  0x38

/* ---- rp1_dsi_dma.c ---- */
#define DPI_DMA_CONTROL       0x00
#define DPI_DMA_IRQ_EN        0x04
#define DPI_DMA_IRQ_FLAGS     0x08
#define DPI_DMA_QOS           0x0C
#define DPI_DMA_DMA_ADDR_L    0x10
#define DPI_DMA_DMA_STRIDE    0x14
#define DPI_DMA_VISIBLE_AREA  0x18
#define DPI_DMA_SYNC_WIDTH    0x1C
#define DPI_DMA_BACK_PORCH    0x20
#define DPI_DMA_FRONT_PORCH   0x24
#define DPI_DMA_SHIFT         0x28
#define DPI_DMA_IMASK         0x2C
#define DPI_DMA_OMASK         0x30
#define DPI_DMA_RGBSZ         0x34
#define DPI_DMA_PANICS        0x38
#define DPI_DMA_STATUS        0x3C
#define DPI_DMA_DMA_ADDR_H    0x40
#define CTL_ARM         (1u << 0)
#define CTL_AUTO_REPEAT (1u << 1)
#define CTL_HIGH_WATER(v) (((v) & 0x1ff) << 3)
#define CTL_HBP_EN      (1u << 17)
#define CTL_HFP_EN      (1u << 18)
#define CTL_VBP_EN      (1u << 19)
#define CTL_VFP_EN      (1u << 20)
#define CTL_HSYNC_EN    (1u << 21)
#define CTL_VSYNC_EN    (1u << 22)
#define RC(rows, cols)  ((((rows) - 1) & 0xfff) | ((((cols) - 1) & 0xfff) << 16))
#define MASK3(r, g, b)  (((r) & 0x3ff) | (((g) & 0x3ff) << 10) | (((b) & 0x3ff) << 20))
#define ISH(r, g, b)    (((r) & 0x1f) | (((g) & 0x1f) << 5) | (((b) & 0x1f) << 10))
#define OSH(r, g, b)    ((((r) & 0x1f) << 15) | (((g) & 0x1f) << 20) | (((b) & 0x1f) << 25))

/* ---- panel MCU (rpi-panel-attiny-regulator.c) ---- */
#define I2C_BUS        "/dev/i2c6"
#define MCU_ADDR       0x45
#define REG_ID         0x80
#define REG_PORTA      0x81
#define REG_PORTB      0x82
#define REG_PORTC      0x83
#define REG_POWERON    0x85
#define REG_PWM        0x86
#define REG_ADDR_L     0x8c
#define REG_ADDR_H     0x8d
#define REG_WRITE_DATA_H 0x90
#define REG_WRITE_DATA_L 0x91
#define PA_LCD_LR        (1u << 2)
#define PB_LCD_MAIN      (1u << 7)
#define PC_LED_EN        (1u << 0)
#define PC_RST_TP_N      (1u << 1)
#define PC_RST_LCD_N     (1u << 2)
#define PC_RST_BRIDGE_N  (1u << 3)

/* ---- tc358762.c ---- */
#define PPI_STARTPPI        0x0104
#define PPI_LPTXTIMECNT     0x0114
#define PPI_D0S_ATMR        0x0144
#define PPI_D1S_ATMR        0x0148
#define PPI_D0S_CLRSIPOCOUNT 0x0164
#define PPI_D1S_CLRSIPOCOUNT 0x0168
#define DSI_STARTDSI        0x0204
#define TC_DSI_LANEENABLE   0x0210
#define LCDCTRL             0x0420
#define LCD_HS_HBP          0x0424
#define LCD_HDISP_HFP       0x0428
#define LCD_VS_VBP          0x042c
#define LCD_VDISP_VFP       0x0430
#define SPICMR              0x0450
#define SYSCTRL             0x0464
#define LCDCTRL_VTGEN       (1u << 4)
#define LCDCTRL_UNK6        (1u << 6)
#define LCDCTRL_RGB888      (1u << 8)
#define LCDCTRL_HSPOL       (1u << 17)
#define LCDCTRL_VSPOL       (1u << 19)
#define LCDCTRL_VSDELAY(v)  (((v) & 0xfff) << 20)

/* ---- mode: panel-simple.c raspberrypi_7inch_mode (NHSYNC|NVSYNC) ---- */
static const struct mode {
    unsigned clock_khz, hdisplay, hsync_start, hsync_end, htotal;
    unsigned vdisplay, vsync_start, vsync_end, vtotal;
} M = { 30000, 800, 800 + 131, 800 + 131 + 2, 800 + 131 + 2 + 45,
        480, 480 + 7, 480 + 7 + 2, 480 + 7 + 2 + 22 };

#define LANES 1
#define BPP   24
#define REFCLK 50000000u   /* xosc, hardwired to DSI refclk */

static volatile uint32_t *clk, *dma, *host, *cfg;
static int i2c_fd = -1;
static volatile sig_atomic_t stop_req;
static int use_touch = 1, use_osk = 1;
static const char *touch_flip = "xy", *mirror_touch = "both";

static void wr(volatile uint32_t *b, unsigned off, uint32_t v) { b[off / 4] = v; }
static uint32_t rd(volatile uint32_t *b, unsigned off) { return b[off / 4]; }
static void udelay(unsigned us) { usleep(us ? us : 1); }
static void msleep(unsigned ms) { usleep(ms * 1000); }
static void say(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#include <stdarg.h>
static void say(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); vprintf(fmt, ap); va_end(ap);
    putchar('\n'); fflush(stdout);
}

static volatile uint32_t *map(uint64_t pa, size_t len)
{
    void *p = mmap_device_memory(NULL, len, PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, pa);
    if (p == MAP_FAILED) { perror("mmap_device_memory"); exit(1); }
    return p;
}

/* ================= panel MCU over QNX I2C ================= */
static int mcu_send(const uint8_t *b, unsigned n)
{
    struct { i2c_send_t h; uint8_t d[2]; } m;
    memset(&m, 0, sizeof m);
    m.h.slave.addr = MCU_ADDR; m.h.slave.fmt = I2C_ADDRFMT_7BIT;
    m.h.len = n; m.h.stop = 1;
    memcpy(m.d, b, n);
    return devctl(i2c_fd, DCMD_I2C_SEND, &m, sizeof m.h + n, NULL);
}
static int mcu_read(uint8_t reg)
{
    struct { i2c_recv_t h; uint8_t d[1]; } m;
    if (mcu_send(&reg, 1) != EOK) return -1;
    udelay(1000);
    memset(&m, 0, sizeof m);
    m.h.slave.addr = MCU_ADDR; m.h.slave.fmt = I2C_ADDRFMT_7BIT;
    m.h.len = 1; m.h.stop = 1;
    if (devctl(i2c_fd, DCMD_I2C_RECV, &m, sizeof m.h + 1, NULL) != EOK) return -1;
    return m.d[0];
}
static void mcu_write(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    int r = EIO;
    for (int i = 0; i < 10 && r != EOK; i++)      /* attiny_update_status retries x10 */
        r = mcu_send(b, 2);
    if (r != EOK) say("  ! mcu write 0x%02x=0x%02x failed: %s", reg, val, strerror(r));
}

/* attiny_lcd_power_enable + gpio RST_BRIDGE_N (bridge+LCD) released */
static void panel_power_on(void)
{
    say("panel: power on (attiny_lcd_power_enable), release bridge/LCD reset");
    mcu_write(REG_PORTC, 0);                       udelay(7000);
    mcu_write(REG_PORTA, PA_LCD_LR);               udelay(7000);
    mcu_write(REG_PORTB, PB_LCD_MAIN);             udelay(7000);
    mcu_write(REG_PORTC, PC_LED_EN);               msleep(80);
    /* attiny_gpio_set(RST_BRIDGE_N, 1) */
    mcu_write(REG_PORTC, PC_LED_EN | PC_RST_BRIDGE_N | PC_RST_LCD_N | (use_touch ? PC_RST_TP_N : 0));
    udelay(7000); mcu_write(REG_ADDR_H, 0x04);
    udelay(7000); mcu_write(REG_ADDR_L, 0x7c);
    udelay(7000); mcu_write(REG_WRITE_DATA_H, 0x00);
    udelay(7000); mcu_write(REG_WRITE_DATA_L, 0x00);
    msleep(100);
}

/* ================= D-PHY (rp1_dsi_dsi.c) ================= */
static void dphy_transaction(uint8_t code, uint8_t data)
{
    wr(host, DSI_PHY_TST_CTRL1, code | DPHY_CTRL1_TESTEN);
    wr(host, DSI_PHY_TST_CTRL0, 0);
    (void)rd(host, DSI_PHY_TST_CTRL1);
    wr(host, DSI_PHY_TST_CTRL1, data);
    wr(host, DSI_PHY_TST_CTRL0, DPHY_CTRL0_TESTCLK);
}

static uint64_t dphy_get_div(uint32_t refclk, uint64_t vco, uint32_t *pm, uint32_t *pn)
{
    const uint32_t REF_DIVN_MAX = 40000000, REF_DIVN_MIN = 5000000;
    uint32_t n, best_n = 0, best_m = 0;
    uint64_t best_err = vco;
    for (n = 1 + refclk / REF_DIVN_MAX; n * REF_DIVN_MIN <= refclk && n < 100; ++n) {
        uint32_t half_m = (uint32_t)((n * vco + refclk) / (2ull * refclk)); /* round closest */
        if (half_m < 150) {
            uint64_t f = (uint64_t)(2 * half_m) * refclk / n;
            uint64_t err = f > vco ? f - vco : vco - f;
            if (err < best_err) { best_n = n; best_m = 2 * half_m; best_err = err; if (!err) break; }
        }
    }
    if (64 * best_err >= vco) return 0;
    *pn = best_n; *pm = best_m;
    return (uint64_t)best_m * refclk / best_n;
}

static const struct { uint16_t mhz_max; uint8_t range, clk_lp2hs, clk_hs2lp, data_lp2hs, data_hs2lp; }
hsfreq[] = {
    {   89, 0x00, 32, 20, 26, 13 }, {   99, 0x10, 35, 23, 28, 14 }, {  109, 0x20, 32, 22, 26, 13 },
    {  129, 0x01, 31, 20, 27, 13 }, {  139, 0x11, 33, 22, 26, 14 }, {  149, 0x21, 33, 21, 26, 14 },
    {  169, 0x02, 32, 20, 27, 13 }, {  179, 0x12, 36, 23, 30, 15 }, {  199, 0x22, 40, 22, 33, 15 },
    {  219, 0x03, 40, 22, 33, 15 }, {  239, 0x13, 44, 24, 36, 16 }, {  249, 0x23, 48, 24, 38, 17 },
    {  269, 0x04, 48, 24, 38, 17 }, {  299, 0x14, 50, 27, 41, 18 }, {  329, 0x05, 56, 28, 45, 18 },
    {  359, 0x15, 59, 28, 48, 19 }, {  399, 0x25, 61, 30, 50, 20 }, {  449, 0x06, 67, 31, 55, 21 },
    {  499, 0x16, 73, 31, 59, 22 }, {  549, 0x07, 79, 36, 63, 24 }, {  599, 0x17, 83, 37, 68, 25 },
    {  649, 0x08, 90, 38, 73, 27 }, {  699, 0x18, 95, 40, 77, 28 }, {  749, 0x09, 102, 40, 84, 28 },
    {  799, 0x19, 106, 42, 87, 30 }, {  849, 0x29, 113, 44, 93, 31 }, {  899, 0x39, 118, 47, 98, 32 },
    {  949, 0x0a, 124, 47, 102, 34 }, {  999, 0x1a, 130, 49, 107, 35 }, { 1049, 0x2a, 135, 51, 111, 37 },
    { 1099, 0x3a, 139, 51, 114, 38 }, { 1149, 0x0b, 146, 54, 120, 40 }, { 1199, 0x1b, 153, 57, 125, 41 },
    { 1249, 0x2b, 158, 58, 130, 42 }, { 1299, 0x3b, 163, 58, 135, 44 }, { 1349, 0x0c, 168, 60, 140, 45 },
    { 1399, 0x1c, 172, 64, 144, 47 }, { 1449, 0x2c, 176, 65, 148, 48 }, { 1500, 0x3c, 181, 66, 153, 50 },
};
static unsigned hs_idx;

static uint32_t dphy_init(uint32_t ref, uint32_t vco)
{
    uint32_t m = 0, n = 0;
    wr(host, DSI_PHYRSTZ, 0);
    wr(host, DSI_PHY_TST_CTRL0, DPHY_CTRL0_TESTCLK);
    wr(host, DSI_PHY_TST_CTRL1, 0);
    wr(host, DSI_PHY_TST_CTRL0, DPHY_CTRL0_TESTCLK | DPHY_CTRL0_TESTCLR);
    udelay(1);
    wr(host, DSI_PHY_TST_CTRL0, DPHY_CTRL0_TESTCLK);
    udelay(1);
    uint32_t actual = (uint32_t)dphy_get_div(ref, vco, &m, &n);
    if (!actual) { say("  ! D-PHY PLL: no divider for %u Hz", vco); return 0; }
    unsigned mhz = actual / 1000000, i;
    for (i = 0; i < sizeof hsfreq / sizeof hsfreq[0] - 1; i++)
        if (mhz <= hsfreq[i].mhz_max) break;
    hs_idx = i;
    dphy_transaction(DPHY_HS_RX_CTRL_LANE0_OFFSET, hsfreq[i].range << 1);
    dphy_transaction(DPHY_PLL_DIV_CTRL_OFFSET, 0x30);
    dphy_transaction(DPHY_PLL_INPUT_DIV_OFFSET, n - 1);
    dphy_transaction(DPHY_PLL_LOOP_DIV_OFFSET, 0x80 | ((m - 1) >> 5));
    dphy_transaction(DPHY_PLL_LOOP_DIV_OFFSET, (m - 1) & 0x1f);
    say("  D-PHY: vco want %u got %u = %u * %u / %u, hsfreqrange 0x%02x",
        vco, actual, m, ref, n, hsfreq[i].range);
    dphy_transaction(DPHY_CLK_PN_SWAP, 0);
    dphy_transaction(DPHY_D0_PN_SWAP, 0);
    dphy_transaction(DPHY_D1_PN_SWAP, 0);
    dphy_transaction(DPHY_D2_PN_SWAP, 0);
    dphy_transaction(DPHY_D3_PN_SWAP, 0);
    udelay(1);
    wr(host, DSI_PHYRSTZ, DSI_PHYRSTZ_SHUTDOWNZ);
    udelay(1);
    wr(host, DSI_PHYRSTZ, DSI_PHYRSTZ_SHUTDOWNZ | DSI_PHYRSTZ_RSTZ);
    udelay(1);
    return actual;
}

/* tc358762 mode_flags: VIDEO | VIDEO_SYNC_PULSE | LPM | VIDEO_HSE; RGB888, 1 lane */
static int dsi_setup(void)
{
    unsigned bpp = BPP;
    uint32_t byte_clock = (uint32_t)((uint64_t)bpp * 125 * M.clock_khz / LANES);
    if (byte_clock < 10000000) byte_clock = 10000000;
    if (byte_clock > 187500000) byte_clock = 187500000;

    say("DSI host: setup (byte clock %u Hz)", byte_clock);
    wr(host, DSI_PHY_IF_CFG, LANES - 1);
    wr(host, DSI_DPI_CFG_POL, 0);
    wr(host, DSI_GEN_VCID, 0);
    wr(host, DSI_DPI_COLOR_CODING, 0x005);          /* RGB888 */
    uint32_t mask = DSI_VID_MODE_LP_HFP_EN | DSI_VID_MODE_LP_HBP_EN | DSI_VID_MODE_LP_VACT_EN |
                    DSI_VID_MODE_LP_VFP_EN | DSI_VID_MODE_LP_VBP_EN | DSI_VID_MODE_LP_VSA_EN |
                    DSI_VID_MODE_LP_CMD_EN;          /* LPM; SYNC_PULSE: no events/burst bits */
    wr(host, DSI_VID_MODE_CFG, mask);
    wr(host, DSI_CMD_MODE_CFG, DSI_CMD_MODE_ALL_LP);
    wr(host, DSI_PCKHDL_CFG, DSI_PCKHDL_BTA_EN | DSI_PCKHDL_EOTP_TX_EN);
    wr(host, DSI_MODE_CFG, 1);                       /* command mode */

    uint32_t timeout = (bpp * M.htotal * M.vdisplay) / (7 * 0x50 * LANES);
    if (timeout > 0xffff) timeout = 0;
    wr(host, DSI_TO_CNT_CFG, (timeout << 16) | 0x40);
    wr(host, DSI_BTA_TO_CNT, 0xd00);
    uint32_t clkdiv = 1 + byte_clock / 20000000;
    if (clkdiv < 2) clkdiv = 2;
    wr(host, DSI_CLKMGR_CFG, (0x50 << 8) | clkdiv);

    wr(host, DSI_VID_PKT_SIZE, M.hdisplay);
    wr(host, DSI_VID_NUM_CHUNKS, 0);
    wr(host, DSI_VID_NULL_SIZE, 0);
    wr(host, DSI_VID_HSA_TIME, (bpp * (M.hsync_end - M.hsync_start)) / (8 * LANES));
    wr(host, DSI_VID_HBP_TIME, (bpp * (M.htotal - M.hsync_end)) / (8 * LANES));
    wr(host, DSI_VID_HLINE_TIME, (bpp * M.htotal) / (8 * LANES));
    wr(host, DSI_VID_VSA_LINES, M.vsync_end - M.vsync_start);
    wr(host, DSI_VID_VBP_LINES, M.vtotal - M.vsync_end);
    wr(host, DSI_VID_VFP_LINES, M.vsync_start - M.vdisplay);
    wr(host, DSI_VID_VACTIVE_LINES, M.vdisplay);

    uint32_t vco = dphy_init(REFCLK, 8 * byte_clock);
    if (!vco) return -1;
    byte_clock = vco >> 3;

    wr(host, DSI_PHY_TMR_LPCLK_CFG, (hsfreq[hs_idx].clk_lp2hs << DSI_PHY_TMR_LP2HS_LSB) |
                                    (hsfreq[hs_idx].clk_hs2lp << DSI_PHY_TMR_HS2LP_LSB));
    wr(host, DSI_PHY_TMR_CFG, (hsfreq[hs_idx].data_lp2hs << DSI_PHY_TMR_LP2HS_LSB) |
                              (hsfreq[hs_idx].data_hs2lp << DSI_PHY_TMR_HS2LP_LSB));

    int cmdtim = M.htotal - (M.hsync_end - M.hsync_start);    /* SYNC_PULSE */
    cmdtim = (bpp * cmdtim - 64) / (8 * LANES);
    cmdtim -= hsfreq[hs_idx].data_hs2lp;
    cmdtim -= hsfreq[hs_idx].data_lp2hs;
    cmdtim = (cmdtim / (int)clkdiv) - 24;
    cmdtim = cmdtim >> 4; if (cmdtim < 0) cmdtim = 0;
    wr(host, DSI_DPI_LP_CMD_TIM, (uint32_t)cmdtim << 16);
    say("  command time (outvact) %d, clkdiv %u, TO %u", cmdtim, clkdiv, timeout);

    for (timeout = 1 << 14; timeout; --timeout) {
        udelay(20);
        if (rd(host, DSI_PHY_STATUS) & 1) break;
    }
    if (!timeout) { say("  ! timeout waiting for D-PHY PLL lock (PHY_STATUS 0x%08x)", rd(host, DSI_PHY_STATUS)); return -1; }
    say("  D-PHY PLL locked (PHY_STATUS 0x%08x)", rd(host, DSI_PHY_STATUS));

    wr(host, DSI_LPCLK_CTRL, 0x1);                   /* continuous clock */
    wr(host, DSI_PHY_TST_CTRL0, 0x2);
    wr(host, DSI_PWR_UP, 0x1);

    /* rp1dsi_dpiclk_start: bpp 24 >= 8*lanes -> parent = DSI byte clock;
     * rate = 4*lanes*byte / (bpp/2) */
    uint32_t dpi = (uint32_t)((4ull * LANES * byte_clock) / (bpp >> 1));
    uint64_t div = (((uint64_t)byte_clock << 16) + dpi / 2) / dpi;
    wr(clk, VIDEO_CLK_MIPI0_DPI_DIV_INT, (uint32_t)(div >> 16));
    wr(clk, VIDEO_CLK_MIPI0_DPI_DIV_FRAC, (uint32_t)(div << 16));
    uint32_t c = rd(clk, VIDEO_CLK_MIPI0_DPI_CTRL) & ~CLK_CTRL_AUXSRC_MASK;
    c |= MIPI0_DPI_AUX_BYTECLK << CLK_CTRL_AUXSRC_SHIFT;
    wr(clk, VIDEO_CLK_MIPI0_DPI_CTRL, c);
    wr(clk, VIDEO_CLK_MIPI0_DPI_CTRL, c | CLK_CTRL_ENABLE);
    say("  DPI clock: byte %u / div 0x%llx -> %u Hz; CTRL 0x%08x SEL 0x%08x", byte_clock,
        (unsigned long long)div, dpi, rd(clk, VIDEO_CLK_MIPI0_DPI_CTRL), rd(clk, VIDEO_CLK_MIPI0_DPI_SEL));

    mask = 1u << 4;                                  /* 1 lane: stop state */
    for (timeout = 1 << 10; timeout; --timeout) {
        udelay(20);
        if ((rd(host, DSI_PHY_STATUS) & mask) == mask) break;
    }
    if (!timeout) { say("  ! timeout waiting for lanes stop state (PHY_STATUS 0x%08x)", rd(host, DSI_PHY_STATUS)); return -1; }
    say("  lanes in stop state (PHY_STATUS 0x%08x)", rd(host, DSI_PHY_STATUS));
    return 0;
}

static int fifos_empty(void)
{
    for (int i = 256; i > 0; --i) {
        if ((rd(host, DSI_CMD_PKT_STATUS) & 0xf) == 0x5) return 1;
        usleep(120);
    }
    return 0;
}

/* rp1dsi_dsi_send, LP, no ack; generic long write (DT 0x29), VC 0 */
static int dsi_generic_write(const uint8_t *buf, int len)
{
    if (!fifos_empty()) say("  ! FIFOs not empty before send (0x%08x)", rd(host, DSI_CMD_PKT_STATUS));
    wr(host, DSI_VID_MODE_CFG, rd(host, DSI_VID_MODE_CFG) | DSI_VID_MODE_LP_CMD_EN);
    wr(host, DSI_CMD_MODE_CFG, DSI_CMD_MODE_ALL_LP);
    (void)rd(host, DSI_CMD_MODE_CFG);
    for (int n = len; n > 0; n -= 4) {
        uint32_t v = *buf++;
        if (n > 1) v |= (uint32_t)(*buf++) << 8;
        if (n > 2) v |= (uint32_t)(*buf++) << 16;
        if (n > 3) v |= (uint32_t)(*buf++) << 24;
        wr(host, DSI_GEN_PLD_DATA, v);
    }
    uint32_t dt = (len <= 2) ? (len == 0 ? 0x03 : len == 1 ? 0x13 : 0x23) : 0x29;
    uint32_t hdr = (dt <= 0x23) ? (dt | 0) : (dt | ((uint32_t)len << 8));
    if (len <= 2) { /* short packet: data in header (not used here) */ }
    wr(host, DSI_GEN_HDR, hdr);
    if (!fifos_empty()) { say("  ! FIFOs not empty after send (0x%08x)", rd(host, DSI_CMD_PKT_STATUS)); return -1; }
    return 0;
}

static int tc_err;
static void tc_write(uint16_t addr, uint32_t val)
{
    uint8_t d[6] = { addr & 0xff, addr >> 8, val & 0xff, (val >> 8) & 0xff, (val >> 16) & 0xff, val >> 24 };
    if (tc_err) return;
    if (dsi_generic_write(d, 6)) tc_err = 1;
}

static int tc358762_init(void)
{
    say("TC358762: init over DSI (generic long writes, LP)");
    tc_write(TC_DSI_LANEENABLE, (1u << 1) | (1u << 0));     /* L0EN | CLEN */
    tc_write(PPI_D0S_CLRSIPOCOUNT, 5);
    tc_write(PPI_D1S_CLRSIPOCOUNT, 5);
    tc_write(PPI_D0S_ATMR, 0);
    tc_write(PPI_D1S_ATMR, 0);
    tc_write(PPI_LPTXTIMECNT, 3);
    tc_write(SPICMR, 0x00);
    tc_write(LCDCTRL, LCDCTRL_VSDELAY(1) | LCDCTRL_RGB888 | LCDCTRL_UNK6 | LCDCTRL_VTGEN |
                      LCDCTRL_HSPOL | LCDCTRL_VSPOL);       /* NHSYNC | NVSYNC */
    tc_write(SYSCTRL, 0x040f);
    tc_write(LCD_HS_HBP, (M.hsync_end - M.hsync_start) | ((M.htotal - M.hsync_end) << 16));
    tc_write(LCD_HDISP_HFP, M.hdisplay | ((M.hsync_start - M.hdisplay) << 16));
    tc_write(LCD_VS_VBP, (M.vsync_end - M.vsync_start) | ((M.vtotal - M.vsync_end) << 16));
    tc_write(LCD_VDISP_VFP, M.vdisplay | ((M.vsync_start - M.vdisplay) << 16));
    msleep(100);
    tc_write(PPI_STARTPPI, 1);
    tc_write(DSI_STARTDSI, 1);
    msleep(100);
    if (tc_err) say("  ! a DSI write failed");
    return tc_err ? -1 : 0;
}

/* ================= DMA (rp1_dsi_dma.c), XRGB8888 in, RGB888 out ================= */
static int dma_busy(void) { return (rd(dma, DPI_DMA_STATUS) & 0xF8F) ? 1 : 0; }

static void dma_setup_and_start(uint64_t bus_addr, uint32_t stride)
{
    say("DMA: setup, scanout from bus address 0x%llx stride %u", (unsigned long long)bus_addr, stride);
    wr(dma, DPI_DMA_VISIBLE_AREA, RC(M.vdisplay, M.hdisplay));
    wr(dma, DPI_DMA_SYNC_WIDTH, RC(M.vsync_end - M.vsync_start, M.hsync_end - M.hsync_start));
    wr(dma, DPI_DMA_BACK_PORCH, RC(M.vtotal - M.vsync_start, M.htotal - M.hsync_start));
    wr(dma, DPI_DMA_FRONT_PORCH, RC(M.vsync_start - M.vdisplay, M.hsync_start - M.hdisplay));
    wr(dma, DPI_DMA_IMASK, MASK3(0x3fc, 0x3fc, 0x3fc));
    wr(dma, DPI_DMA_OMASK, MASK3(0x3fc, 0x3fc, 0x3fc));
    wr(dma, DPI_DMA_SHIFT, ISH(23, 15, 7) | OSH(23, 15, 7));
    wr(dma, DPI_DMA_RGBSZ, 3u << 16);
    wr(dma, DPI_DMA_QOS, (0x0 << 0) | (0xb << 4) | (0x2 << 8) | (0x8 << 12) | (0x7 << 16));
    wr(dma, DPI_DMA_IRQ_FLAGS, 0xffffffff);
    wr(dma, DPI_DMA_IRQ_EN, 0);                      /* polling: no interrupts */
    int busy = dma_busy();
    if (busy) say("  ! DMA unexpectedly busy at start (STATUS 0x%08x)", rd(dma, DPI_DMA_STATUS));
    wr(dma, DPI_DMA_CONTROL, (busy ? 0 : CTL_ARM) | CTL_AUTO_REPEAT | CTL_HIGH_WATER(448) |
                             CTL_HBP_EN | CTL_HFP_EN | CTL_VBP_EN | CTL_VFP_EN |
                             CTL_HSYNC_EN | CTL_VSYNC_EN);
    wr(dma, DPI_DMA_DMA_STRIDE, stride);
    wr(dma, DPI_DMA_DMA_ADDR_H, (uint32_t)(bus_addr >> 32));
    wr(dma, DPI_DMA_DMA_ADDR_L, (uint32_t)bus_addr);
}

static void dma_stop(void)
{
    uint32_t c = rd(dma, DPI_DMA_CONTROL) & ~(CTL_ARM | CTL_AUTO_REPEAT);
    wr(dma, DPI_DMA_CONTROL, c);
    for (int i = 0; i < 100 && dma_busy(); i++) msleep(1);
    if (dma_busy()) say("  ! DMA still busy after 100 ms (STATUS 0x%08x)", rd(dma, DPI_DMA_STATUS));
    wr(dma, DPI_DMA_IRQ_EN, 0);
}

static void dsi_stop(void)
{
    wr(host, DSI_MODE_CFG, 1);
    wr(host, DSI_LPCLK_CTRL, 2);
    wr(host, DSI_PWR_UP, 0);
    wr(host, DSI_PHYRSTZ, 0);
    wr(clk, VIDEO_CLK_MIPI0_DPI_CTRL, rd(clk, VIDEO_CLK_MIPI0_DPI_CTRL) & ~CLK_CTRL_ENABLE);
}

/* ================= test pattern ================= */
static void draw_pattern(uint32_t *fb, unsigned w, unsigned h, unsigned stride_px)
{
    static const uint32_t bars[8] = { 0xffffff, 0xffff00, 0x00ffff, 0x00ff00,
                                      0xff00ff, 0xff0000, 0x0000ff, 0x000000 };
    for (unsigned y = 0; y < h; y++) {
        uint32_t *row = fb + (size_t)y * stride_px;
        for (unsigned x = 0; x < w; x++) {
            uint32_t v;
            if (y < h * 2 / 3) {
                v = bars[x * 8 / w];                             /* SMPTE-ish colour bars */
            } else {
                unsigned g = x * 255 / (w - 1);                  /* grey ramp */
                v = (g << 16) | (g << 8) | g;
            }
            if (x == 0 || y == 0 || x == w - 1 || y == h - 1)    /* 1-px border: catches */
                v = 0xffffff;                                    /* off-by-one timings   */
            if ((x < 40 && y < 40))                              /* top-left marker:     */
                v = 0xff0000;                                    /* orientation check    */
            row[x] = v;                                          /* XRGB8888 */
        }
    }
}

static void dump(void)
{
    say("status: CFG 0x%08x INTE 0x%08x | PWR_UP %u MODE_CFG %u PHY_STATUS 0x%08x CMD_PKT 0x%08x",
        rd(cfg, MIPICFG_CFG), rd(cfg, MIPICFG_INTE), rd(host, DSI_PWR_UP), rd(host, DSI_MODE_CFG),
        rd(host, DSI_PHY_STATUS), rd(host, DSI_CMD_PKT_STATUS));
    say("        DMA CONTROL 0x%08x STATUS 0x%08x IRQ_FLAGS 0x%08x PANICS 0x%08x ADDR 0x%08x_%08x",
        rd(dma, DPI_DMA_CONTROL), rd(dma, DPI_DMA_STATUS), rd(dma, DPI_DMA_IRQ_FLAGS),
        rd(dma, DPI_DMA_PANICS), rd(dma, DPI_DMA_DMA_ADDR_H), rd(dma, DPI_DMA_DMA_ADDR_L));
    say("        DPI clk CTRL 0x%08x DIV %u SEL 0x%08x", rd(clk, VIDEO_CLK_MIPI0_DPI_CTRL),
        rd(clk, VIDEO_CLK_MIPI0_DPI_DIV_INT), rd(clk, VIDEO_CLK_MIPI0_DPI_SEL));
}

static void on_signal(int s) { (void)s; stop_req = 1; }

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "use: rp1dsi start [--phys] [--screen=ID] | status\n"); return 2; }
    int use_phys = 0;
    const char *screen_id = NULL, *stream_id = NULL;
    int ctx_type = 0;   /* SCREEN_APPLICATION_CONTEXT */
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--phys")) use_phys = 1;
        else if (!strncmp(argv[i], "--screen=", 9)) screen_id = argv[i] + 9;
        else if (!strncmp(argv[i], "--stream=", 9)) stream_id = argv[i] + 9;
        else if (!strncmp(argv[i], "--ctx=", 6)) ctx_type = atoi(argv[i] + 6);
        else if (!strcmp(argv[i], "--no-touch")) use_touch = 0;
        else if (!strcmp(argv[i], "--no-osk")) use_osk = 0;
        else if (!strncmp(argv[i], "--touch-flip=", 13)) touch_flip = argv[i] + 13;
        else if (!strncmp(argv[i], "--mirror-touch=", 15)) {
            mirror_touch = argv[i] + 15;
            if (strcmp(mirror_touch, "pointer") && strcmp(mirror_touch, "mtouch") && strcmp(mirror_touch, "both")) {
                fprintf(stderr, "--mirror-touch: pointer, mtouch or both\n"); return 2;
            }
        }
        else { fprintf(stderr, "unknown option %s\n", argv[i]); return 2; }
    }

    clk  = map(CLOCKS_PA, 0x11000);
    if (!(rd(clk, CLK_MIPI0_CFG_CTRL) & CLK_CTRL_ENABLE)) { say("MIPI0 cfg clock off: refusing"); return 3; }
    dma  = map(DSI0_DMA_PA, 0x1000);
    host = map(DSI0_HOST_PA, 0x1000);
    cfg  = map(DSI0_CFG_PA, 0x1000);
    if (rd(cfg, MIPICFG_BLOCK_ID) != 0x4d495049) { say("MIPICFG BLOCK_ID mismatch: refusing"); return 3; }

    if (!strcmp(argv[1], "status")) { dump(); return 0; }
    if (strcmp(argv[1], "start")) { fprintf(stderr, "unknown command\n"); return 2; }

    if (rd(host, DSI_PWR_UP) != 0 || dma_busy()) {
        say("DSI0 is already in use (PWR_UP %u, DMA STATUS 0x%08x): refusing", rd(host, DSI_PWR_UP), rd(dma, DPI_DMA_STATUS));
        return 3;
    }
    i2c_fd = open(I2C_BUS, O_RDWR);
    if (i2c_fd < 0) { perror(I2C_BUS); return 1; }
    int id = mcu_read(REG_ID);
    if (id != 0xc3 && id != 0xde) { say("panel MCU ID 0x%02x unknown: refusing", id & 0xff); return 3; }

    /* framebuffer: physically contiguous, uncached */
    const unsigned w = M.hdisplay, h = M.vdisplay, stride = w * 4;
    size_t size = (size_t)stride * h;
    uint32_t *fb = mmap(NULL, size, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                        MAP_PHYS | MAP_ANON | MAP_PRIVATE, NOFD, 0);
    if (fb == MAP_FAILED) { perror("framebuffer mmap"); return 1; }
    off64_t phys; size_t contig;
    if (mem_offset64(fb, NOFD, size, &phys, &contig) == -1 || contig < size) {
        say("framebuffer not contiguous (contig %zu of %zu)", contig, size); return 1;
    }
    draw_pattern(fb, w, h, stride / 4);
    uint64_t bus = (use_phys ? 0 : RP1_DMA_OFFSET) + (uint64_t)phys;
    say("framebuffer: %ux%u XRGB8888, %zu bytes at phys 0x%llx", w, h, size, (unsigned long long)phys);

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    say("MIPICFG: select DSI (CFG=0); interrupts stay off");
    wr(cfg, MIPICFG_CFG, 0);

    int ok = dsi_setup() == 0;                      /* bridge pre_enable_prev_first */
    if (ok) { panel_power_on(); ok = tc358762_init() == 0; }
    if (ok) {
        say("video mode on, start DMA");
        wr(host, DSI_MODE_CFG, 0);                  /* rp1dsi_encoder_enable */
        dma_setup_and_start(bus, stride);
        mcu_write(REG_PWM, 0xff);                   /* backlight (enable path) */
        msleep(200);
        dump();
        say("RUNNING - SIGTERM/SIGINT to stop");
    } else {
        dump();
        say("bring-up failed: stopping");
        stop_req = 1;
    }

    int mirroring = 0;
    if (ok && screen_id) {
        say("Screen: mirroring display '%s'", screen_id);
        mirroring = mirror_open(screen_id, w, h) == 0;
        if (!mirroring) say("  ! Screen mirror unavailable; keeping the test pattern");
    }

    int streaming = 0;
    if (ok && stream_id) {
        say("Screen: showing stream '%s' when a producer connects", stream_id);
        streaming = stream_open(stream_id, ctx_type) == 0;
    }

    int touching = 0;
    if (ok && use_touch) {
        msleep(200);                                /* FT5406 out of reset */
        say("touch: FT5406 polling, Screen input provider");
        touching = touch_start(I2C_BUS, w, h, mirroring ? screen_id : NULL, touch_flip, use_osk, mirror_touch) == 0;
        if (!touching) say("  ! touch unavailable");
    }
    int osk_on = touching && use_osk;

    unsigned t = 0, frames = 0, errs = 0, sframes = 0;
    struct timespec t0, now;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    while (!stop_req) {
        int got = streaming ? stream_poll(fb, stride, w, h) : 0;
        if (streaming && (got == 1 || stream_connected())) {
            sframes += stream_connected() ? 1 : 0;
            if (osk_on && (got == 1 || osk_dirty())) osk_compose(fb, stride);
            usleep(16000);                                  /* ~60 polls/s */
            clock_gettime(CLOCK_MONOTONIC, &now);
            if (now.tv_sec - t0.tv_sec < 1) continue;
            t0 = now;
        } else if (mirroring) {
            if (mirror_frame(fb, stride)) errs++; else frames++;
            if (osk_on) osk_compose(fb, stride);
            usleep(33000);                                  /* ~30 fps */
            clock_gettime(CLOCK_MONOTONIC, &now);
            if (now.tv_sec - t0.tv_sec < 1) continue;
            t0 = now;
        } else {
            if (osk_on && osk_dirty()) osk_compose(fb, stride);
            sleep(1);
        }
        if (++t <= 5 || t % 60 == 0) {
            dump();
            if (mirroring) say("        mirror: %u frames, %u errors", frames, errs);
            if (streaming) say("        stream: %s, %u polls while connected",
                               stream_connected() ? "connected" : "waiting", sframes);
            if (touching) { unsigned long te, tx; touch_stats(&te, &tx);
                            unsigned long tp, tn; long ti; touch_poll_stats(&tp, &tn, &ti);
                            say("        touch: %lu events delivered, %lu errors; %lu polls, %lu points, last poll %lds ago",
                                te, tx, tp, tn, ti); }
        }
    }
    if (touching) touch_stop();
    if (mirroring) mirror_close();
    if (streaming) stream_close();

    say("stopping: DMA, DSI, DPI clock; bridge/LCD back into reset (backlight stays)");
    dma_stop();
    dsi_stop();
    mcu_write(REG_PORTC, PC_LED_EN);
    dump();
    munmap(fb, size);
    return ok ? 0 : 1;
}
