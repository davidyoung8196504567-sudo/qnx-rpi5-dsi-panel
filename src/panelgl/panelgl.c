// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (c) 2026 David Young
/*
 * panelgl - OpenGL ES 2 rendering into the DSI panel's Screen stream.
 *
 * Panel apps can't use windows (fullscreen-winmgr moves every window to HDMI),
 * and QNX EGL only makes window surfaces from screen_window_t. So this renders
 * offscreen and publishes through the 'rpi5-dsi0' stream that rp1dsi shows:
 *
 *   direct:   each stream buffer is wrapped as an EGLImage
 *             (EGL_QNX_image_native_buffer) and bound as the colour attachment
 *             of a framebuffer object, so the GPU draws into the buffer that
 *             rp1dsi reads. No CPU copy on this side.
 *   readback: if that isn't available, the GPU draws into a renderbuffer and
 *             glReadPixels copies it into the dequeued stream buffer.
 *
 * Touch: rp1dsi sends SCREEN_EVENT_MTOUCH_* to the stream's producer; each
 * finger pulls the spinning shape to it and leaves a ring.
 *
 *   panelgl [--readback] [stream-id] [seconds]     defaults: rpi5-dsi0, 0 = until SIGINT/SIGTERM
 *
 * Build: source <your QNX SDP 8.0>/qnxsdp-env.sh && make
 */
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <screen/screen.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES2/gl2.h>
#include <GLES2/gl2ext.h>

#define W 800
#define H 480
#define NBUF 2

static volatile sig_atomic_t quit;
static void on_sig(int s) { (void)s; quit = 1; }

static EGLDisplay dpy;
static PFNEGLCREATEIMAGEKHRPROC create_image;
static PFNEGLDESTROYIMAGEKHRPROC destroy_image;
static PFNGLEGLIMAGETARGETTEXTURE2DOESPROC image_target_tex;

/* one render target per stream buffer (direct) or a single one (readback) */
static struct target { screen_buffer_t buf; EGLImageKHR img; GLuint tex, fbo; } tg[NBUF];
static GLuint rb_fbo, rb_rbo;

static struct { int down; float x, y; } touch[16];
static float ring_x[16], ring_y[16], ring_t[16];

#define DIE(...) do { fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); exit(1); } while (0)

static const char *vs_src =
    "attribute vec2 pos;\n"
    "uniform vec2 offset; uniform float angle, scale, flip;\n"
    "varying vec2 v;\n"
    "void main() {\n"
    "  float c = cos(angle), s = sin(angle);\n"
    "  vec2 p = vec2(c * pos.x - s * pos.y, s * pos.x + c * pos.y) * scale;\n"
    "  p.x *= 480.0 / 800.0;\n"
    "  v = pos;\n"
    "  gl_Position = vec4(p + offset, 0.0, 1.0);\n"
    "  gl_Position.y *= flip;\n"           /* +1: GL row 0 is the buffer's first row = the panel's top */
    "}\n";
static const char *fs_src =
    "precision mediump float;\n"
    "varying vec2 v; uniform vec4 tint; uniform float t, swap, mode;\n"
    "void main() {\n"
    "  vec4 c;\n"
    "  if (mode < 0.5) {\n"                 /* background: slow plasma */
    "    float k = sin(v.x * 3.0 + t) + sin(v.y * 4.0 - t * 1.3) + sin((v.x + v.y) * 2.0 + t * 0.7);\n"
    "    c = vec4(0.10 + 0.08 * sin(k), 0.12 + 0.08 * sin(k + 2.0), 0.25 + 0.10 * sin(k + 4.0), 1.0);\n"
    "  } else {\n"
    "    float r = length(v);\n"
    "    c = tint * (1.0 - 0.35 * r);\n"
    "    c.a = 1.0;\n"
    "  }\n"
    "  gl_FragColor = swap > 0.5 ? c.bgra : c;\n"   /* readback: RGBA bytes into a BGRA Screen buffer */
    "}\n";

static GLuint prog, a_pos, u_offset, u_angle, u_scale, u_flip, u_tint, u_t, u_swap, u_mode;

static GLuint shader(GLenum type, const char *src)
{
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, NULL);
    glCompileShader(s);
    GLint ok = 0; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char log[512]; glGetShaderInfoLog(s, sizeof log, NULL, log); DIE("shader: %s", log); }
    return s;
}

static void gl_init(void)
{
    prog = glCreateProgram();
    glAttachShader(prog, shader(GL_VERTEX_SHADER, vs_src));
    glAttachShader(prog, shader(GL_FRAGMENT_SHADER, fs_src));
    glLinkProgram(prog);
    GLint ok = 0; glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) DIE("link failed");
    glUseProgram(prog);
    a_pos = glGetAttribLocation(prog, "pos");
    u_offset = glGetUniformLocation(prog, "offset"); u_angle = glGetUniformLocation(prog, "angle");
    u_scale = glGetUniformLocation(prog, "scale");   u_flip = glGetUniformLocation(prog, "flip");
    u_tint = glGetUniformLocation(prog, "tint");     u_t = glGetUniformLocation(prog, "t");
    u_swap = glGetUniformLocation(prog, "swap");     u_mode = glGetUniformLocation(prog, "mode");
    glEnableVertexAttribArray(a_pos);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

static void draw_fan(const float *v, int n, float x, float y, float angle, float scale, const float *tint)
{
    glVertexAttribPointer(a_pos, 2, GL_FLOAT, GL_FALSE, 0, v);
    glUniform2f(u_offset, x, y);
    glUniform1f(u_angle, angle);
    glUniform1f(u_scale, scale);
    glUniform4fv(u_tint, 1, tint);
    glDrawArrays(GL_TRIANGLE_FAN, 0, n);
}

/* panel pixels -> GL clip space (before the flip) */
static float cx(float px) { return px / (W / 2.0f) - 1.0f; }
static float cy(float py) { return py / (H / 2.0f) - 1.0f; }

static void render(float t, int swap)
{
    static float star[2 * 12], ring[2 * 66], quad[8] = { -1, -1, 1, -1, 1, 1, -1, 1 };
    static float sx = 0, sy = 0;
    if (!star[2]) {
        star[0] = star[1] = 0;
        for (int i = 0; i <= 10; i++) {
            float a = i * 2 * (float)M_PI / 10, r = (i & 1) ? 0.45f : 1.0f;
            star[2 + 2 * i] = r * cosf(a); star[3 + 2 * i] = r * sinf(a);
        }
        ring[0] = ring[1] = 0;
        for (int i = 0; i <= 64; i++) {
            float a = i * 2 * (float)M_PI / 64;
            ring[2 + 2 * i] = cosf(a); ring[3 + 2 * i] = sinf(a);
        }
    }
    glViewport(0, 0, W, H);
    glUniform1f(u_flip, 1.0f);   /* EGLImage and glReadPixels both put GL row 0 at the panel top */
    glUniform1f(u_swap, swap ? 1.0f : 0.0f);
    glUniform1f(u_t, t);

    /* background */
    float none[4] = { 0, 0, 0, 1 };
    glUniform1f(u_mode, 0.0f);
    glVertexAttribPointer(a_pos, 2, GL_FLOAT, GL_FALSE, 0, quad);
    glUniform2f(u_offset, 0, 0); glUniform1f(u_angle, 0); glUniform1f(u_scale, 1);
    glUniform4fv(u_tint, 1, none);
    /* the background quad is not aspect-corrected: draw it at full scale */
    glUniform1f(u_scale, 800.0f / 480.0f);
    glDrawArrays(GL_TRIANGLE_FAN, 0, 4);

    glUniform1f(u_mode, 1.0f);
    /* rings where fingers touched, fading */
    for (int i = 0; i < 16; i++) {
        float age = t - ring_t[i];
        if (ring_t[i] == 0 || age > 1.5f) continue;
        float c[4] = { 1, 1, 0.3f, 1 }, k = 1 - age / 1.5f;
        c[0] *= k; c[1] *= k; c[2] *= k;
        draw_fan(ring, 66, cx(ring_x[i]), cy(ring_y[i]), 0, 0.05f + 0.25f * age, c);
    }

    /* the star: orbits on its own, follows the first finger that is down */
    float tx = 0.45f * cosf(t * 0.7f), ty = 0.35f * sinf(t * 1.1f);
    for (int i = 0; i < 16; i++) if (touch[i].down) { tx = cx(touch[i].x); ty = cy(touch[i].y); break; }
    sx += (tx - sx) * 0.15f; sy += (ty - sy) * 0.15f;
    float gold[4] = { 1.0f, 0.75f + 0.2f * sinf(t * 3), 0.2f, 1 };
    draw_fan(star, 12, sx, sy, t * 1.5f, 0.35f, gold);

    /* fingers that are down: a small white dot under each */
    float white[4] = { 1, 1, 1, 1 };
    for (int i = 0; i < 16; i++)
        if (touch[i].down) draw_fan(ring, 66, cx(touch[i].x), cy(touch[i].y), 0, 0.04f, white);
}

static void touch_events(screen_context_t ctx, screen_event_t ev, float t)
{
    while (!screen_get_event(ctx, ev, 0)) {
        int type = SCREEN_EVENT_NONE, id = 0, pos[2] = { 0, 0 };
        screen_get_event_property_iv(ev, SCREEN_PROPERTY_TYPE, &type);
        if (type == SCREEN_EVENT_NONE) break;
        if (type != SCREEN_EVENT_MTOUCH_TOUCH && type != SCREEN_EVENT_MTOUCH_MOVE &&
            type != SCREEN_EVENT_MTOUCH_RELEASE) continue;
        screen_get_event_property_iv(ev, SCREEN_PROPERTY_TOUCH_ID, &id);
        screen_get_event_property_iv(ev, SCREEN_PROPERTY_SOURCE_POSITION, pos);
        id &= 15;
        touch[id].x = pos[0]; touch[id].y = pos[1];
        touch[id].down = type != SCREEN_EVENT_MTOUCH_RELEASE;
        if (type == SCREEN_EVENT_MTOUCH_TOUCH) { ring_x[id] = pos[0]; ring_y[id] = pos[1]; ring_t[id] = t; }
    }
}

static GLuint fbo_complete(GLuint fbo)
{
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    return glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
}

/* direct path: wrap a stream buffer as a GL texture and attach it to an FBO */
static struct target *target_for(screen_buffer_t buf)
{
    for (int i = 0; i < NBUF; i++) if (tg[i].buf == buf) return &tg[i];
    for (int i = 0; i < NBUF; i++) {
        if (tg[i].buf) continue;
        EGLint attr[] = { EGL_IMAGE_PRESERVED_KHR, EGL_TRUE, EGL_NONE };
        EGLImageKHR img = create_image(dpy, EGL_NO_CONTEXT, EGL_NATIVE_BUFFER_QNX, (EGLClientBuffer)buf, attr);
        if (img == EGL_NO_IMAGE_KHR) { fprintf(stderr, "eglCreateImageKHR: 0x%x\n", eglGetError()); return NULL; }
        glGenTextures(1, &tg[i].tex);
        glBindTexture(GL_TEXTURE_2D, tg[i].tex);
        image_target_tex(GL_TEXTURE_2D, (GLeglImageOES)img);
        glGenFramebuffers(1, &tg[i].fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, tg[i].fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tg[i].tex, 0);
        if (!fbo_complete(tg[i].fbo)) { fprintf(stderr, "FBO on stream buffer incomplete\n"); return NULL; }
        tg[i].buf = buf; tg[i].img = img;
        printf("panelgl: stream buffer %d wrapped as EGLImage (FBO %u)\n", i, tg[i].fbo); fflush(stdout);
        return &tg[i];
    }
    return NULL;
}

int main(int argc, char **argv)
{
    int readback = 0;
    if (argc > 1 && !strcmp(argv[1], "--readback")) { readback = 1; argv++; argc--; }
    const char *id = argc > 1 ? argv[1] : "rpi5-dsi0";
    int seconds = argc > 2 ? atoi(argv[2]) : 0;
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);

    /* --- Screen stream, as panelapp --stream, plus GL usage --- */
    screen_context_t ctx;
    if (screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT)) DIE("screen_create_context");
    screen_stream_t st;
    if (screen_create_stream(&st, ctx)) DIE("screen_create_stream");
    int fmt = SCREEN_FORMAT_RGBA8888, size[2] = { W, H };
    int usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_READ | SCREEN_USAGE_NATIVE | (readback ? 0 : SCREEN_USAGE_OPENGL_ES2);
    screen_set_stream_property_iv(st, SCREEN_PROPERTY_FORMAT, &fmt);
    screen_set_stream_property_iv(st, SCREEN_PROPERTY_USAGE, &usage);
    screen_set_stream_property_iv(st, SCREEN_PROPERTY_BUFFER_SIZE, size);
    screen_set_stream_property_cv(st, SCREEN_PROPERTY_ID_STRING, strlen(id), id);
    int perm = 0;
    screen_get_stream_property_iv(st, SCREEN_PROPERTY_PERMISSIONS, &perm);
    perm |= SCREEN_PERMISSION_IRGRP | SCREEN_PERMISSION_IXGRP | SCREEN_PERMISSION_IROTH | SCREEN_PERMISSION_IXOTH;
    screen_set_stream_property_iv(st, SCREEN_PROPERTY_PERMISSIONS, &perm);
    if (screen_create_stream_buffers(st, NBUF)) DIE("screen_create_stream_buffers: %s", strerror(errno));
    screen_event_t ev;
    screen_create_event(&ev);

    /* --- EGL: a 1x1 pbuffer just to make the context current --- */
    dpy = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (dpy == EGL_NO_DISPLAY || !eglInitialize(dpy, NULL, NULL)) DIE("eglInitialize: 0x%x", eglGetError());
    EGLint cfg_attr[] = { EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT,
                          EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8, EGL_NONE };
    EGLConfig cfg; EGLint n = 0;
    if (!eglChooseConfig(dpy, cfg_attr, &cfg, 1, &n) || n < 1) DIE("eglChooseConfig: 0x%x", eglGetError());
    EGLint pb_attr[] = { EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE };
    EGLSurface pb = eglCreatePbufferSurface(dpy, cfg, pb_attr);
    EGLint ctx_attr[] = { EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE };
    EGLContext gl = eglCreateContext(dpy, cfg, EGL_NO_CONTEXT, ctx_attr);
    if (pb == EGL_NO_SURFACE || gl == EGL_NO_CONTEXT || !eglMakeCurrent(dpy, pb, pb, gl))
        DIE("EGL context: 0x%x", eglGetError());
    printf("panelgl: GL_RENDERER %s, GL_VERSION %s\n", glGetString(GL_RENDERER), glGetString(GL_VERSION));

    const char *eglx = eglQueryString(dpy, EGL_EXTENSIONS);
    const char *glx = (const char *)glGetString(GL_EXTENSIONS);
    create_image = (PFNEGLCREATEIMAGEKHRPROC)eglGetProcAddress("eglCreateImageKHR");
    destroy_image = (PFNEGLDESTROYIMAGEKHRPROC)eglGetProcAddress("eglDestroyImageKHR");
    image_target_tex = (PFNGLEGLIMAGETARGETTEXTURE2DOESPROC)eglGetProcAddress("glEGLImageTargetTexture2DOES");
    if (!readback && !(eglx && strstr(eglx, "EGL_QNX_image_native_buffer") && glx && strstr(glx, "GL_OES_EGL_image")
                       && create_image && image_target_tex)) {
        printf("panelgl: EGL_QNX_image_native_buffer / GL_OES_EGL_image not available\n");
        readback = 1;
    }
    gl_init();

    if (readback) {
        glGenRenderbuffers(1, &rb_rbo);
        glBindRenderbuffer(GL_RENDERBUFFER, rb_rbo);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8_OES, W, H);
        glGenFramebuffers(1, &rb_fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, rb_fbo);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, rb_rbo);
        if (!fbo_complete(rb_fbo)) DIE("readback FBO incomplete");
    }
    printf("panelgl: publishing stream '%s' with GLES2, %s path (pid %d)\n", id,
           readback ? "readback (glReadPixels)" : "direct (EGLImage on the stream buffer)", (int)getpid());
    fflush(stdout);

    struct timespec t0, now, last;
    clock_gettime(CLOCK_MONOTONIC, &t0); last = t0;
    unsigned frames = 0, window = 0;
    while (!quit) {
        clock_gettime(CLOCK_MONOTONIC, &now);
        float t = (now.tv_sec - t0.tv_sec) + (now.tv_nsec - t0.tv_nsec) * 1e-9f;
        if (seconds && t >= seconds) break;
        touch_events(ctx, ev, t);

        screen_buffer_t buf;
        if (screen_dequeue_stream_render_buffer(&buf, st, 0)) { perror("dequeue"); break; }
        if (!readback) {
            struct target *tgt = target_for(buf);
            if (!tgt) DIE("direct path failed; run with --readback");
            glBindFramebuffer(GL_FRAMEBUFFER, tgt->fbo);
            render(t, 0);
            glFinish();                                /* the buffer must be complete before rp1dsi reads it */
        } else {
            glBindFramebuffer(GL_FRAMEBUFFER, rb_fbo);
            render(t, 1);
            uint8_t *p = NULL; int stride = 0;
            screen_get_buffer_property_pv(buf, SCREEN_PROPERTY_POINTER, (void **)&p);
            screen_get_buffer_property_iv(buf, SCREEN_PROPERTY_STRIDE, &stride);
            if (stride == W * 4) glReadPixels(0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, p);
            else for (int y = 0; y < H; y++)
                glReadPixels(0, y, W, 1, GL_RGBA, GL_UNSIGNED_BYTE, p + (size_t)y * stride);
        }
        int rect[4] = { 0, 0, W, H };
        if (screen_post_stream(st, buf, 1, rect, 0)) { perror("post"); break; }
        frames++; window++;

        double dt = (now.tv_sec - last.tv_sec) + (now.tv_nsec - last.tv_nsec) * 1e-9;
        if (dt >= 5.0) {
            printf("  %u frames, %.1f fps\n", frames, window / dt); fflush(stdout);
            window = 0; last = now;
        }
        /* 60 fps cap: rp1dsi takes the newest frame ~60 times a second, more is wasted GPU time */
        struct timespec next = now;
        next.tv_nsec += 16666667;
        if (next.tv_nsec >= 1000000000) { next.tv_sec++; next.tv_nsec -= 1000000000; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }

    for (int i = 0; i < NBUF; i++) if (tg[i].img) {
        glDeleteFramebuffers(1, &tg[i].fbo); glDeleteTextures(1, &tg[i].tex); destroy_image(dpy, tg[i].img);
    }
    eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    eglDestroyContext(dpy, gl); eglDestroySurface(dpy, pb); eglTerminate(dpy);
    screen_destroy_event(ev);
    screen_destroy_stream(st);
    screen_destroy_context(ctx);
    return 0;
}
