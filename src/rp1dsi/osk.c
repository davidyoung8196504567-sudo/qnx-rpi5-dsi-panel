// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (c) 2026 David Young
/*
 * osk.c - on-screen keyboard drawn by rp1dsi over the bottom of the DSI panel.
 *
 * A small keyboard tab sits in the bottom-right corner; tapping it opens a US
 * keyboard over the bottom 220 rows, and its Hide key closes it. Touches that
 * start on the keyboard (or the tab) belong to it until released; everything
 * else goes on to the panel app or the mirrored desktop as before.
 *
 * Keys go out through a sender supplied by touch.c (the same routing as touch:
 * the stream producer if one is connected, otherwise the focused window on the
 * mirrored display). Each key event carries:
 *   - SYM (the character, shifted if Shift is latched), KEY_CAP (the unshifted
 *     key) and SCAN (the USB usage code, US layout): the Terminal (st) only
 *     takes Return with its scan code, as from a real keyboard;
 *   - MODIFIERS: some apps (Weston) read Shift/Ctrl/Alt only from there.
 * Shift, Ctrl and Alt latch: a tap sends the modifier's key-down and lights it;
 * the next ordinary key releases every latched modifier. Backspace and the
 * arrows repeat while held (450 ms, then every 70 ms).
 *
 * The keyboard image is drawn into a cached buffer when its state changes and
 * copied over the framebuffer after each frame (osk_compose), so the overlay
 * never reads the uncached framebuffer.
 */
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <sys/keycodes.h>
#include "osk.h"
#include "osk_font.h"

#define ROWS    5
#define ROW_H   44
#define KB_H    (ROWS * ROW_H)
#define UNITS   15.0f
#define TAB_W   60
#define TAB_H   34
#define MAXKEYS 72

enum kind { CHAR, SPECIAL, MOD, HIDE };
struct key {
    enum kind kind;
    char base, shifted;          /* CHAR */
    int sym, scan, mod;          /* SPECIAL / MOD: keycode, USB usage, KEYMOD_* bit */
    const char *label;           /* SPECIAL / MOD / HIDE */
    int x, y, w, h;
    int repeat;
};

static struct key keys[MAXKEYS];
static int nkeys, pw, ph, kb_y;
static int visible, latched, dirty = 1;
static int owner[16];            /* touch id -> key index + 1, or -1 for the tab, 0 = not ours */
static int pressed = -1;         /* key index shown pressed */
static struct timespec press_t, rep_t;
static uint32_t kb[800 * KB_H], tab[TAB_W * TAB_H];
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static osk_sender_t send_key;
volatile int osk_clip_row = 1 << 30, osk_clip_col;

#define C_BG      0xff15181eu
#define C_KEY     0xff3a404cu
#define C_SPECIAL 0xff2a2f38u
#define C_PRESSED 0xff5b8defu
#define C_LATCHED 0xff2f6cc4u
#define C_TEXT    0xffffffffu
#define C_TEXT2   0xffb8c0ccu

/* USB HID usage for the unshifted character (US layout), 0 if none */
static int usage_of(char c)
{
    static const char punct[] = " -=[]\\;'`,./";
    static const int punct_usage[] = { 0x2c, 0x2d, 0x2e, 0x2f, 0x30, 0x31, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38 };
    if (c >= 'a' && c <= 'z') return 0x04 + (c - 'a');
    if (c >= '1' && c <= '9') return 0x1e + (c - '1');
    if (c == '0') return 0x27;
    const char *p = strchr(punct, c);
    return p && *p ? punct_usage[p - punct] : 0;
}

static float ux;                 /* pixels per unit */
static float row_x;
static int row_i;
static void add(struct key k, float units)
{
    if (nkeys >= MAXKEYS) return;
    int x0 = (int)(row_x * ux + 0.5f), x1 = (int)((row_x + units) * ux + 0.5f);
    k.x = x0 + 2; k.w = x1 - x0 - 4;
    k.y = kb_y + row_i * ROW_H + 3; k.h = ROW_H - 6;
    keys[nkeys++] = k;
    row_x += units;
}
static void chars(const char *base, const char *shifted)
{
    for (; *base; base++, shifted++) add((struct key){ .kind = CHAR, .base = *base, .shifted = *shifted }, 1);
}
static void special(const char *label, int sym, int scan, float units, int repeat)
{
    add((struct key){ .kind = SPECIAL, .label = label, .sym = sym, .scan = scan, .repeat = repeat }, units);
}
static void mod(const char *label, int sym, int scan, int bit, float units)
{
    add((struct key){ .kind = MOD, .label = label, .sym = sym, .scan = scan, .mod = bit }, units);
}
static void next_row(void) { row_i++; row_x = 0; }

/* ---- drawing into the cached images ---- */
static const struct osk_glyph *glyph(unsigned char c)
{
    for (unsigned i = 0; i < sizeof osk_font / sizeof osk_font[0]; i++)
        if (osk_font[i].code == c) return &osk_font[i];
    return NULL;
}
static int text_w(const char *s)
{
    int w = 0;
    for (; *s; s++) { const struct osk_glyph *g = glyph((unsigned char)*s); if (g) w += g->adv; }
    return w;
}
static uint32_t blend(uint32_t bg, uint32_t fg, unsigned a)
{
    uint32_t r = ((bg >> 16 & 255) * (255 - a) + (fg >> 16 & 255) * a) / 255;
    uint32_t g = ((bg >> 8 & 255) * (255 - a) + (fg >> 8 & 255) * a) / 255;
    uint32_t b = ((bg & 255) * (255 - a) + (fg & 255) * a) / 255;
    return 0xff000000u | r << 16 | g << 8 | b;
}
static void fill(uint32_t *img, int iw, int x, int y, int w, int h, uint32_t c)
{
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            /* cut 2-pixel corners for a softer key */
            int cx = i < 2 ? 2 - i : i >= w - 2 ? i - (w - 3) : 0;
            int cy = j < 2 ? 2 - j : j >= h - 2 ? j - (h - 3) : 0;
            if (cx + cy > 2) continue;
            img[(y + j) * iw + x + i] = c;
        }
}
static void text(uint32_t *img, int iw, int cx, int cy, const char *s, uint32_t bg, uint32_t fg)
{
    int x = cx - text_w(s) / 2, y = cy - OSK_FONT_H / 2;
    for (; *s; s++) {
        const struct osk_glyph *g = glyph((unsigned char)*s);
        if (!g) continue;
        for (int j = 0; j < OSK_FONT_H; j++)
            for (int i = 0; i < g->w; i++) {
                unsigned a = osk_font_px[g->off + j * g->w + i];
                if (a) img[(y + j) * iw + x + i] = blend(bg, fg, a);
            }
        x += g->adv;
    }
}

static void render(void)
{
    for (int i = 0; i < pw * KB_H; i++) kb[i] = C_BG;
    int shift = latched & KEYMOD_SHIFT;
    for (int k = 0; k < nkeys; k++) {
        const struct key *K = &keys[k];
        uint32_t c = K->kind == CHAR ? C_KEY : C_SPECIAL;
        if (K->kind == MOD && (latched & K->mod)) c = C_LATCHED;
        if (k == pressed) c = C_PRESSED;
        fill(kb, pw, K->x, K->y - kb_y, K->w, K->h, c);
        char one[2] = { 0, 0 };
        const char *l = K->label;
        if (K->kind == CHAR) { one[0] = shift ? K->shifted : K->base; l = one; }
        text(kb, pw, K->x + K->w / 2, K->y - kb_y + K->h / 2, l, c, K->kind == CHAR ? C_TEXT : C_TEXT2);
    }
    for (int i = 0; i < TAB_W * TAB_H; i++) tab[i] = 0;
    fill(tab, TAB_W, 0, 0, TAB_W, TAB_H, C_SPECIAL);
    text(tab, TAB_W, TAB_W / 2, TAB_H / 2, "\005", C_SPECIAL, C_TEXT);
}

void osk_init(int panel_w, int panel_h, osk_sender_t sender)
{
    pw = panel_w > 800 ? 800 : panel_w; ph = panel_h; kb_y = ph - KB_H;
    send_key = sender;
    ux = pw / UNITS;
    chars("`1234567890-=", "~!@#$%^&*()_+");
    special("Bksp", KEYCODE_BACKSPACE, 0x2a, 2, 1);
    next_row();
    special("Tab", KEYCODE_TAB, 0x2b, 1.5f, 0);
    chars("qwertyuiop[]", "QWERTYUIOP{}");
    add((struct key){ .kind = CHAR, .base = '\\', .shifted = '|' }, 1.5f);
    next_row();
    mod("Ctrl", KEYCODE_LEFT_CTRL, 0xe0, KEYMOD_CTRL, 1.75f);
    chars("asdfghjkl;'", "ASDFGHJKL:\"");
    special("Enter", KEYCODE_RETURN, 0x28, 2.25f, 0);
    next_row();
    mod("Shift", KEYCODE_LEFT_SHIFT, 0xe1, KEYMOD_SHIFT, 2.25f);
    chars("zxcvbnm,./", "ZXCVBNM<>?");
    mod("Shift", KEYCODE_LEFT_SHIFT, 0xe1, KEYMOD_SHIFT, 2.75f);
    next_row();
    special("Esc", KEYCODE_ESCAPE, 0x29, 1.5f, 0);
    mod("Alt", KEYCODE_LEFT_ALT, 0xe2, KEYMOD_ALT, 1.5f);
    add((struct key){ .kind = CHAR, .base = ' ', .shifted = ' ' }, 6);
    special("\001", KEYCODE_LEFT, 0x50, 1, 1);
    special("\002", KEYCODE_UP, 0x52, 1, 1);
    special("\004", KEYCODE_DOWN, 0x51, 1, 1);
    special("\003", KEYCODE_RIGHT, 0x4f, 1, 1);
    add((struct key){ .kind = HIDE, .label = "Hide" }, 2);
    render();
    printf("  osk: %d keys, tab at the bottom-right corner\n", nkeys); fflush(stdout);
}

/* ---- key events ---- */
static void emit(int sym, int cap, int scan, int down, int repeat)
{
    if (send_key) send_key(sym, cap, scan, latched, down, repeat);
}
static void press(const struct key *K, int down, int repeat)
{
    if (K->kind == CHAR) {
        int shift = latched & KEYMOD_SHIFT;
        emit((unsigned char)(shift ? K->shifted : K->base), (unsigned char)K->base, usage_of(K->base), down, repeat);
    } else if (K->kind == SPECIAL) {
        emit(K->sym, K->sym, K->scan, down, repeat);
    }
}
static void release_mods(void)
{
    for (int k = 0; k < nkeys; k++)
        if (keys[k].kind == MOD && (latched & keys[k].mod)) {
            int bit = keys[k].mod;
            latched &= ~bit;
            emit(keys[k].sym, keys[k].sym, keys[k].scan, 0, 0);
        }
}

static int hit(int x, int y)
{
    for (int k = 0; k < nkeys; k++)
        if (x >= keys[k].x - 2 && x < keys[k].x + keys[k].w + 2 && y >= keys[k].y - 3 && y < keys[k].y + keys[k].h + 3)
            return k;
    return -2;                   /* on the keyboard but between keys */
}

int osk_touch(int phase, int id, int x, int y)
{
    id &= 15;
    pthread_mutex_lock(&mu);
    int mine = 0;
    if (phase == OSK_DOWN) {
        if (!visible && x >= pw - TAB_W && y >= ph - TAB_H) {
            owner[id] = -1; mine = 1;
        } else if (visible && y >= kb_y) {
            int k = hit(x, y);
            owner[id] = k >= 0 ? k + 1 : -2; mine = 1;
            if (k >= 0) {
                const struct key *K = &keys[k];
                pressed = k; dirty = 1;
                clock_gettime(CLOCK_MONOTONIC, &press_t); rep_t = press_t;
                if (K->kind == MOD) {
                    latched ^= K->mod;
                    emit(K->sym, K->sym, K->scan, (latched & K->mod) != 0, 0);
                } else {
                    press(K, 1, 0);
                }
            }
        }
    } else if (owner[id]) {
        mine = 1;
        if (phase == OSK_UP) {
            if (owner[id] == -1) {
                visible = 1; dirty = 1;
            } else if (owner[id] > 0) {
                const struct key *K = &keys[owner[id] - 1];
                if (K->kind == HIDE) { release_mods(); visible = 0; }
                else if (K->kind != MOD) { press(K, 0, 0); release_mods(); }
                if (pressed == owner[id] - 1) pressed = -1;
                dirty = 1;
            }
            owner[id] = 0;
        }
    }
    pthread_mutex_unlock(&mu);
    return mine;
}

void osk_tick(void)
{
    pthread_mutex_lock(&mu);
    if (pressed >= 0 && keys[pressed].repeat) {
        struct timespec now; clock_gettime(CLOCK_MONOTONIC, &now);
        long held = (now.tv_sec - press_t.tv_sec) * 1000 + (now.tv_nsec - press_t.tv_nsec) / 1000000;
        long since = (now.tv_sec - rep_t.tv_sec) * 1000 + (now.tv_nsec - rep_t.tv_nsec) / 1000000;
        if (held >= 450 && since >= 70) { press(&keys[pressed], 1, 1); rep_t = now; }
    }
    pthread_mutex_unlock(&mu);
}

int osk_dirty(void) { return dirty; }

void osk_compose(uint32_t *fb, unsigned stride)
{
    pthread_mutex_lock(&mu);
    if (dirty) { render(); dirty = 0; }
    /* the area the frame copies must skip from now on: the keyboard, or just the tab */
    osk_clip_row = visible ? kb_y : ph - TAB_H;
    osk_clip_col = visible ? 0 : pw - TAB_W;
    if (visible) {
        for (int j = 0; j < KB_H; j++)
            memcpy((uint8_t *)fb + (size_t)(kb_y + j) * stride, kb + j * pw, (size_t)pw * 4);
    } else {
        for (int j = 0; j < TAB_H; j++)
            memcpy((uint8_t *)fb + (size_t)(ph - TAB_H + j) * stride + (size_t)(pw - TAB_W) * 4,
                   tab + j * TAB_W, TAB_W * 4);
    }
    pthread_mutex_unlock(&mu);
}
