# 7" DSI touch display for QNX 8.0 on the Raspberry Pi 5

`rp1dsi` drives a 7-inch DSI touch display from QNX 8.0 on a Raspberry Pi 5. QNX's Raspberry Pi 5 display support
drives HDMI only, so without this the panel stays dark.

It brings up the panel on the Pi 5's DSI0 output and shows the QNX desktop on it. Touch on the panel works the
desktop, and an on-screen keyboard is built in.

<img src="images/case-front-dsi-panel.png" width="60%" alt="The panel showing the QNX launcher, in a Freenove case next to its OLED" />

## Features

- **Panel bring-up without a QNX display driver:** DSI host and D-PHY, panel power and backlight, the TC358762
  DSI-to-DPI bridge, and DMA scanout of an 800x480 frame, all from user space
- **Mirror mode:** shows any QNX Screen display on the panel, scaled to 800x480 (for example the HDMI desktop)
- **Stream mode:** shows a Screen stream published by a panel app, and falls back to mirroring when the app exits
- **Touch:** the FT5406 touch controller, polled every 16 ms
  - in mirror mode, every finger becomes a Screen touch event on the mirrored display, and the first finger also
    becomes a left-button mouse, so the stock QNX launcher and desktop apps work by touch
  - in stream mode, touch events go to the panel app
- **On-screen keyboard:** a US layout with Shift, Ctrl, Alt, Esc, Tab and arrows, opened from a tab in the
  bottom-right corner; keys go to the focused app, as from a USB keyboard
- **Two example panel apps:** `panelapp` (software drawing) and `panelgl` (OpenGL ES 2 on the Pi's GPU, with
  touch)

## Hardware

- Raspberry Pi 5 with the QNX 8.0 quick start image (tested with QNX 8.0.5)
- A 7" 800x480 DSI display that uses the Raspberry Pi 7" Touch Display protocol, connected to **DSI0**:
  - TC358762 DSI-to-DPI bridge, one DSI lane
  - power and backlight microcontroller at I2C 0x45 (`REG_ID` 0xC3)
  - FT5406 touch controller at I2C 0x38
  - both on RP1 I2C6 (`/dev/i2c6` in the quick start image)

Tested with the display of the Freenove Computer Case Kit for Raspberry Pi 5 (FNK0100). The official Raspberry Pi
7" Touch Display uses the same protocol and should work, but it hasn't been tested.

If a camera is also configured on the same MIPI port (in the quick start image, camera unit 3, an IMX708 on
`/dev/i2c6`), don't open it while `rp1dsi` runs.

## Building

Cross-build on a development host with the QNX SDP 8.0:

```bash
source <your QNX SDP 8.0>/qnxsdp-env.sh
make -C src/rp1dsi
make -C src/panelapp     # optional example apps
make -C src/panelgl
```

Copy `src/rp1dsi/rp1dsi` to the Pi, for example to `/usr/bin/rp1dsi`.

## Running

`rp1dsi` maps the RP1 registers, so it runs as root.

```bash
# Mirror Screen display 0 (HDMI) onto the panel, with touch and the on-screen keyboard
rp1dsi start --screen=#0

# Show the stream "rpi5-dsi0" while a panel app publishes it; mirror display 0 otherwise
rp1dsi start --stream=rpi5-dsi0 --screen=#0

# Register dump, read only
rp1dsi status
```

It runs until SIGTERM or SIGINT, and logs its state (frames, touch events, errors) every minute.

| Option | Meaning |
|--------|---------|
| `--screen=ID` | Mirror the Screen display with this `id_string`; `--screen=#N` picks display index N |
| `--stream=ID` | Show the Screen stream named ID while a producer publishes it |
| `--mirror-touch=pointer\|mtouch\|both` | How touch reaches a mirrored display. `both` (default): every finger as a touch event, the first also as a mouse; `pointer`: the first finger as a mouse only; `mtouch`: touch events only |
| `--touch-flip=xy\|x\|y\|none` | Axis inversion for touch (default `xy`: the touch layer is rotated 180 degrees from the LCD) |
| `--no-touch` | Leave the touch controller in reset |
| `--no-osk` | No on-screen keyboard |
| `--phys` | Scan out from the plain physical address instead of the RP1 bus address (`0x10_0000_0000` + physical) |

### Starting at boot

Add this to `/system/etc/startup/post_startup.sh` after Screen has started, for example after the sensor and
camera section:

```sh
if [ -x /usr/bin/rp1dsi ] && [ -d /dev/screen ]; then
    (i=0; while [ ! -d /data/var/log ] && [ $i -lt 30 ]; do sleep 1; i=$((i + 1)); done
     waitfor /dev/i2c6 10 >/dev/null 2>&1
     exec /usr/bin/rp1dsi start --stream=rpi5-dsi0 --screen=#0 > /data/var/log/rp1dsi.log 2>&1) < /dev/null &
fi
```

### Panel apps

The quick start image's window manager (`fullscreen-winmgr`) moves every application window to HDMI, so apps
can't put a window on the panel. Instead, a panel app publishes a Screen **stream**; `rp1dsi --stream=ID` shows it
and sends touch and keyboard events to the app's process.

```bash
panelapp --stream rpi5-dsi0 30     # animated pattern for 30 s
panelgl rpi5-dsi0                  # GPU-rendered; each finger pulls the shape and leaves a ring
```

`panelgl` renders with EGL on a 1x1 pbuffer and draws into each stream buffer through an EGLImage
(`EGL_QNX_image_native_buffer`) attached to a framebuffer object; `--readback` copies with `glReadPixels` instead.

### A dedicated panel display (optional)

To mirror a separate 800x480 display instead of HDMI, add a virtual display to Screen's configuration
(`graphics-rpi5-hdmi1.conf` in the quick start image), inside the `begin winmgr` section's display list, and start
`rp1dsi` with `--screen=rpi5-dsi0`:

```
  begin virtual display
    id_string = rpi5-dsi0
    video-mode = 800 x 480 @ 60
    format = rgba8888
    usage = gles2blt
  end virtual display
```

## How it works

- **Addresses.** The Pi 5's RP1 I/O chip appears at CPU `0x1f_0000_0000 + (RP1 address - 0xc0_4000_0000)`. DSI0
  uses the DMA block at `0x1f00118000`, the Synopsys DSI host (v1.31a) at `0x1f0011c000` and its configuration
  block at `0x1f00120000`. RP1 sees system RAM at `0x10_0000_0000` + physical address.
- **Bring-up**, in the order Linux uses:
  1. Panel power on, through the microcontroller at 0x45 (I2C reads there must be a register write with a stop,
     then a separate read; a combined read returns 0).
  2. Bridge, LCD and touch resets released.
  3. DSI host and D-PHY: PLL at 720 MHz (72 x 50 MHz / 5), one lane.
  4. DPI clock: 30 MHz from the DSI byte clock (no RP1 PLL is touched).
  5. TC358762 set up with DSI generic long writes.
  6. Video mode, then DMA scanout of a contiguous XRGB8888 framebuffer.

  Interrupts stay off; `rp1dsi` polls.
- **Mirror and stream** copy each frame into the framebuffer: `screen_read_display()` for mirror mode (about
  23-30 frames per second), and the newest acquired stream buffer for stream mode.
- **Touch** goes through a Screen input-provider context. Injecting into another display needs a
  `SCREEN_DISPLAY_MANAGER_CONTEXT | SCREEN_INPUT_PROVIDER_CONTEXT` context, the program's own pointer device in each
  pointer event, `SCREEN_FLAG_POSITION_VALID` (otherwise the position arrives as 0,0) and `screen_flush_context()`
  after each event. Touch events are injected without a device: one made with `screen_create_device_type()` makes
  `screen_inject_event()` fail with `EINVAL`.
- **The keyboard** is drawn over every frame and excluded from the frame copy, so it doesn't flicker. Key events
  carry `SYM`, `KEY_CAP`, `SCAN` (a USB usage, which `st` needs) and `MODIFIERS` (which Weston reads). Its
  keyboard device is created on the first key press: creating it at startup made the launcher ignore taps.

## Limitations

- Every frame is copied by the CPU. Scanning out Screen's buffers directly (zero-copy) isn't done yet.
- Apps in the Developer Desktop (Weston) see only one finger: Weston's QNX Screen backend turns Screen touch into a
  single pointer.
- One display mode (800x480 at about 60 Hz), DSI0 only.
- A USB mouse that sends a report every 8 ms while idle (some cheap mice do) cancels touch taps on the stock
  launcher, because each report says the button is up at the mouse pointer.

## License and credits

GPL-2.0. `src/rp1dsi/rp1dsi.c` ports the hardware sequences of these Linux drivers from the Raspberry Pi kernel
(rpi-6.12); copyright Raspberry Pi Ltd and the respective authors:

- `drivers/gpu/drm/rp1/rp1-dsi/` (`rp1_dsi_dsi.c`, `rp1_dsi_dma.c`, `rp1_dsi.c`): DSI host, D-PHY, DMA scanout
  (GPL-2.0-or-later)
- `drivers/gpu/drm/bridge/tc358762.c`: bridge setup (GPL-2.0)
- `drivers/regulator/rpi-panel-attiny-regulator.c`: panel power and backlight (GPL-2.0)
- `drivers/clk/clk-rp1.c`: the DPI clock (GPL-2.0-or-later)
- `drivers/gpu/drm/panel/panel-simple.c`: the 7" panel's timings (MIT-style license)

`rp1dsi.c` is therefore GPL-2.0-only; the other files are GPL-2.0-or-later. The on-screen keyboard's labels are
pre-rendered from DejaVu Sans Bold by `tools/oskfont/genfont.py` (Bitstream Vera license, free to embed).

Not affiliated with QNX, BlackBerry, Raspberry Pi Ltd or Freenove.
