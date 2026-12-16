# RM690B0 Display Driver — Design Document

Rust port of the LilyGo RM690B0 2.41" AMOLED QSPI driver for the T4-S3,
exposing an `embedded-graphics` `DrawTarget<Rgb565>` and usable with the
`mousefood` terminal crate.

- **Target board:** LilyGo T4-S3 (ESP32-S3), `no_std`, `xtensa-esp32s3-none-elf`
- **HAL:** `esp-hal = 1.0.0-rc.0` (SPI master + GDMA), Embassy runtime
- **Graphics:** `embedded-graphics 0.8` / `embedded-graphics-core 0.4`,
  `mousefood 0.5`
- **Reference implementation:** `LilyGo-AMOLED-Series` (C/Arduino) —
  `src/LilyGo_AMOLED.cpp`, `src/initSequence.cpp`, `src/LilyGo_AMOLED.h`

## Goals

1. **Protocol fidelity** — match the C driver's QSPI dialect, timings,
   init sequence and rotation table exactly, so any LVGL behavior in the
   reference library is reproducible here.
2. **No host-side framebuffer** — stream pixels into the panel's own RAM
   over QSPI as they are produced (the C driver does the same; a full
   600×450×2 = 540 kB frame would not fit in internal DRAM anyway).
3. **Fast path for fills** — `fill_solid`/`clear` go through
   `fill_contiguous`, which batches whole rows per DMA transfer.
4. **`'static`-compatible** — re-anchored driver can back
   `mousefood::EmbeddedBackend`.

## Key decisions

| Decision | Rationale |
|---|---|
| Stream pixels; no local framebuffer | 540 kB doesn't fit in DRAM; panel has its own RAM |
| Two DMA buffers: one small for commands, one large for pixels | Window setup (`set_window`) must not clobber pixels staged for the next stream |
| `draw_iter` flushes *contiguous runs*, not rows | Gaps in x within a row must not stream stale staging data |
| Manual GPIO chip-select (no CS pin on the SPI driver) | CS must stay asserted across the chunked QIO pixel stream; the C driver does the same (`spics_io_num = -1`) |
| Blocking (non-async) DMA transactions | Simple ownership; the display is usable from any task behind `&mut` |
| `into_static()` via transmute | esp-hal types only carry a zero-sized lifetime marker; lets the driver sit in a `StaticCell` for mousefood |

## Module layout

| File | Responsibility |
|---|---|
| `src/rm690b0/mod.rs` | `RM690B0` handle: construction (power → reset → init), rotation/brightness/sleep API, `Error`, `into_static` |
| `src/rm690b0/init.rs` | Panel constants: size, default brightness, MADCTL bits, `INIT_SEQUENCE`, `ROTATIONS` table |
| `src/rm690b0/protocol.rs` | Wire layer: `SpiHal` (SPI2 + CS + DMA buffers), register writes, window setup, chunked pixel streaming |
| `src/rm690b0/draw_target.rs` | `DrawTarget<Rgb565>` and `OriginDimensions` implementations |
| `src/display.rs` | T4-S3 board wiring: `display_config()` builds the SPI + GPIO owners and returns an initialized `RM690B0` |

### Layering

```
mousefood / embedded-graphics
        │
  RM690B0 (draw_target.rs)     logical coordinates, clipping, row/run batching
        │
  SpiHal (protocol.rs)         QSPI phases, CS control, DMA chunking
        │
  esp-hal SpiDma + GDMA        half_duplex_write, DmaTxBuf
```

### Ownership model

`RM690B0` is the single owner of:

- `SpiDma<'d, Blocking>` (SPI2),
- the CS, RST and power-enable `Output` GPIO drivers,
- both `DmaTxBuf` instances (backed by `static` memory).

All transactions serialize behind `&mut self`; there is no interior
mutability and no async in the hot path (DMA transfers are waited on
synchronously), so the display can be used from any Embassy task.

The RST and power `Output`s are deliberately **kept alive** inside the
struct: dropping an esp-hal `Output` disconnects its pin, which would
release the AMOLED power-enable line.

## Wire protocol (QSPI)

The panel speaks a 4-wire QSPI dialect. Every transaction consists of an
optional command phase, an optional address phase and an optional data
phase; each phase runs on 1 or 4 lines. The C driver uses exactly two
shapes, both ported verbatim:

> **Note — the command and address phases are single-line, not quad.** The C
> driver sets `SPI_TRANS_MULTILINE_CMD`/`SPI_TRANS_MULTILINE_ADDR` on register
> writes, which reads like "quad" but actually means *"same line count as the
> data phase."* Those transactions carry no `SPI_TRANS_MODE_QIO`, so the data
> phase is single-line and the command/address phases collapse to one line too
> (1-1-1). The pixel path sets `MODE_QIO` but no MULTILINE flags, so its
> command/address stay single-line while the data is quad (1-1-4). Driving the
> command/address on four lines instead makes the panel sample a garbled command
> and reject every write — blank screen.

### 1. Register write (`writeCommand`)

| Phase | Bits | Lines | Value |
|---|---|---|---|
| Command | 8 | Single | `0x02` (SPI write) |
| Address | 24 | Single | `register << 8` |
| Data | 8·N | Single | parameter bytes (0–5) |

CS (GPIO11) is cycled low/high around the whole transaction.
Zero-length data is valid (e.g. the `RAMWR` `0x2C` prime in
`set_window`) and is explicitly supported by esp-hal
(`bytes_to_write == 0` in `half_duplex_write`).

### 2. Pixel stream (`pushColors`)

| Phase | Bits | Lines | Value |
|---|---|---|---|
| Command | 8 | Single | `0x32` (QSPI fast write) |
| Address | 24 | Single | `0x002C00` (RAMWR in bits [15:8]) |
| Data | 16·N | Quad | RGB565 pixels, big-endian u16, MSB-first |

- CS is asserted **once** and held across the header plus **all** data
  chunks, then de-asserted (identical to the C driver's
  `setCS() … do/while … clrCS()`).
- Only the first chunk carries the `0x32`/`0x002C00` header; subsequent
  chunks are bare QIO data (`Command::None, Address::None`).

### Clocking

- 36 MHz (`boards->display.freq = 36000000` in the C driver),
- SPI mode 0 (`TFT_SPI_MODE = SPI_MODE0`; esp-hal `Config::default()` is
  `Mode::_0`),
- MSB-first (both drivers),
- no DC line — the C driver sets `DC = BOARD_NONE_PIN`; the
  command/address phases replace DC.

### RGB565 byte order

The RM690B0 panel expects **big-endian** RGB565 on the QSPI wire (high byte
`RRRRRGGG` first, low byte `GGGBBBBB` second). In the C reference library,
every frontend swaps bytes before calling `pushColors` (`LV_COLOR_16_SWAP 1`
in LVGL v8, `lv_draw_sw_rgb565_swap` in LVGL v9, `spr.setSwapBytes(1)` in
TFT_eSPI). Here, pixels are converted with `.to_be()` when staged into
`TX_BUF` so GDMA transmits the high byte first.

### LCD commands used

| Constant | Value | Meaning |
|---|---|---|
| `CMD_MADCTL` | `0x36` | memory access control |
| `CMD_CASET` | `0x2A` | column address set (4 bytes, big-endian) |
| `CMD_RASET` | `0x2B` | row address set (4 bytes, big-endian) |
| `CMD_RAMWR` | `0x2C` | RAM write (primed in `set_window`, len 0) |
| `CMD_SLPIN` / `CMD_SLPOUT` | `0x10` / `0x11` | sleep in/out |
| `CMD_DISPLAY_ON` | `0x29` | display on |
| `CMD_BRIGHTNESS` | `0x51` | brightness 0–255 |

`set_window(x0, y0, x1, y1)` (logical coordinates) sends
`CASET`, `RASET` (each with the rotation-dependent `offset_x`/`offset_y`
added, big-endian 16-bit values), then the empty `RAMWR` — then the
caller streams pixels.

## DMA and buffering

### Static staging memory

| Item | Size | Notes |
|---|---|---|
| `TX_BUF` (`[u16; 16368]`) | 32736 B | pixel staging; reinterpreted as bytes for GDMA |
| `TX_DESCS` (`[DmaDescriptor; 8]`) | — | one GDMA descriptor covers ≤ 4095 B, so 8 cover `TX_BUF` |
| `CMD_BUF` (`[u8; 16]`) | 16 B | register-write staging (CASET/RASET = 4 B max; headroom) |
| `CMD_DESCS` (`[DmaDescriptor; 2]`) | — | covers `CMD_BUF` |

Descriptors live in internal DRAM (GDMA requirement); the buffers are
plain `static`s, which is also DRAM on this configuration. The pixel
buffer is a `[u16]` static re-cast to a byte slice — the base pointer is
2-byte aligned, which is all GDMA and the `u16` re-interpretation need.

### Chunk size

`MAX_CHUNK_PX = 16368` → `32736 B`, exactly esp-hal's per-transfer DMA
limit. The C driver chunks at 16384 px (32768 B) via its own
`spi_bus` max-transfer setting; we stay at esp-hal's ceiling instead.

### Buffer separation (important)

Command writes and pixel streams use **separate** `DmaTxBuf`s.
`SpiHal::transfer` takes the chosen buffer out of `ManuallyDrop`, hands
it to `SpiDma::half_duplex_write`, and puts it back when the transfer
completes. This is required because a typical draw sequence is:

```
stage pixels in TX_BUF → set_window (writes CASET/RASET/RAMWR via CMD_BUF)
→ stream_tx (reads TX_BUF)
```

With one shared buffer the `CASET` bytes would overwrite the staged
pixels before they were streamed. (The C driver has the same separation
implicitly: `writeCommand` vs `lcd_write_buffer` use different
transactions/buffers.)

### `ManuallyDrop` pattern

esp-hal's `half_duplex_write` takes the SPI peripheral and the buffer by
value and returns them with the completed transfer. `SpiHal` therefore
wraps both in `ManuallyDrop`, takes them out per transaction and puts
them back on every exit path (success and error); `Drop` for `SpiHal`
runs `drop_in_place` on both so the DMA state is released exactly once.

### `DmaTxBuf` length handling

- `fill(data)` (commands): sets descriptor length to `data.len()` and
  copies; an empty fill (the `RAMWR` prime) is a valid no-op length-0
  configuration.
- `set_length(n)` (pixel chunks): re-points the descriptor chain at the
  first `n` bytes of `TX_BUF`; pixel streaming always starts at byte 0,
  so no descriptor rewrite per chunk beyond the length is needed.

## Initialization, reset and rotation

### Power-on sequence (`RM690B0::new`)

1. `pwr` (GPIO9, PMIC enable) → HIGH.
2. Hardware reset on `rst` (GPIO13): **HIGH 200 ms → LOW 300 ms →
   HIGH 200 ms** (verbatim from `initBUS` in the C driver).
3. Build the DMA buffers.
4. Play `INIT_SEQUENCE` (below), honoring the per-entry delays.
5. `set_rotation(0)` — the C driver ends every `begin*` with it.
6. `set_brightness(175)` — `AMOLED_DEFAULT_BRIGHTNESS`.

### Init sequence

The C driver packs each entry's `len` as `data_count | 0x20 (10 ms) |
0x80 (120 ms)`; the delays are made explicit here:

| # | Cmd | Params | Delay | Note |
|---|-----|--------|-------|------|
| 1 | `0xFE` | `0x20` | — | set page |
| 2 | `0x26` | `0x0A` | — | MIPI off |
| 3 | `0x24` | `0x80` | — | enable SPI write to RAM |
| 4 | `0x5A` | `0x51` | — | SWIRE for BV6804 |
| 5 | `0x5B` | `0x2E` | — | SWIRE for BV6804 |
| 6 | `0xFE` | `0x00` | — | set page |
| 7 | `0x3A` | `0x55` | — | 16 bit/pixel interface format |
| 8 | `0xC2` | `0x00` | 10 ms | power settings |
| 9 | `0x35` | `0x00` | — | TE on |
| 10 | `0x51` | `0x00` | — | brightness min |
| 11 | `0x11` | — | 120 ms | sleep out |
| 12 | `0x29` | — | 10 ms | display on |
| 13 | `0x51` | `0xFF` | — | brightness max |

### Rotation table (`AMOLED_241` branch, ported verbatim)

| Rot | MADCTL (`0x36`) | offset (x, y) | logical W×H |
|---|---|---|---|
| 0 | `MX\|MV` = `0x60` | (0, 16) | 450×600 |
| 1 | `RGB` = `0x00` | (16, 0) | 450×600 |
| 2 | `MV\|MY` = `0xA0` | (0, 16) | 600×450 |
| 3 | `MX\|MY` = `0xC0` | (16, 0) | 450×600 |

(MADCTL bits: `MY=0x80, MX=0x40, MV=0x20, ML=0x10`.) The offsets
account for the panel RAM's guard area; the panel handles the actual
mirroring via MADCTL. `set_rotation` updates the stored logical size
and offsets and writes `MADCTL`.

### Pins (T4-S3)

| Signal | GPIO | Notes |
|---|---|---|
| SCK | 15 | |
| D0 (MOSI) | 14 | quad data line 0 |
| D1 (MISO) | 10 | quad data line 1 (write-only in this driver) |
| D2 | 16 | quad data line 2 |
| D3 | 12 | quad data line 3 |
| CS | 11 | manual, idle HIGH |
| RST | 13 | held HIGH after reset |
| Power enable | 9 | held HIGH |
| TE | 18 | **unused** (the C driver only feeds it to LVGL) |

CS is deliberately *not* attached to the esp-hal SPI driver: hardware CS
would be re-asserted per transaction, breaking the held-CS pixel stream.

## `DrawTarget` design

`RM690B0` implements `DrawTarget` with `Color = Rgb565`,
`Error = crate::rm690b0::Error`, and `OriginDimensions::size()` returning
the rotation-dependent logical size. `fill_solid` and `clear` inherit
their fast path from the trait defaults (they delegate to
`fill_contiguous`).

### `fill_contiguous` (fast path)

```
area ← clip(area, bounding_box)          # zero-sized ⇒ return
rows ← clamp(1, remaining_rows, MAX_CHUNK_PX / width)
loop:
    stage min(rows*width, iterator_left) pixels at TX_BUF[0..n]
    full_rows ← n / width;  tail ← n % width
    if full_rows > 0:
        set_window(x0, y, x1, y+full_rows-1)   # via CMD_BUF
        CS↓  stream_tx(full_rows*width)  CS↑
    if tail > 0:                                # iterator ran out mid-row
        compact tail to TX_BUF front
        set_window(x0, y+full_rows, x0+tail-1, same_row)
        CS↓  stream_tx(tail)  CS↑
        return
    if n < target: return                       # iterator exhausted on a row boundary
    y += full_rows
```

- One QIO stream per ≤ 32736-byte batch; a full-screen clear is
  `ceil(600×450 / 16368) = 33` transfers.
- Per-batch window overhead: 3 small register writes + 1 pixel transfer.
- The partial final row (short iterator, per the `fill_contiguous`
  contract) is compacted to the buffer front and sent as a narrow window.

### `draw_iter` (arbitrary pixels)

Pixels are buffered as **contiguous runs**, not rows. State:
`pending = (y, x0, len)` with pixels staged at `TX_BUF[0..len]`.

- Same row and `x == x0 + len` → extend the run (`TX_BUF[len] = color`).
- Anything else → flush the pending run, start a new one.
- End of iterator → flush.

`flush_span((y, x0, count))` sends one narrow 1-pixel-tall window:
`CASET/RASET/RAMWR`, then one QIO transfer of `count` pixels (a full run
always fits: `count ≤ width = 600 < MAX_CHUNK_PX`).

**Why runs instead of rows:** a row-based window would transmit
`x0..=x1` inclusive, so gaps in x (e.g. stroke outlines, sparse text
rows) would stream *stale staging data* into the gaps. Runs only ever
transmit pixels that were actually produced. The trade-off is more
window overhead for sparse drawings — the same trade-off the C driver
makes, since LVGL calls `setAddrWindow` + `pushColors` per span.

### Coordinates

All `DrawTarget` coordinates are *logical* (post-rotation). The panel
offsets from the rotation table are added inside `set_window`; MADCTL
handles mirroring, so no coordinate math is needed on the draw side.

## Error handling and safety

### `Error`

```rust
pub enum Error {
    Spi(SpiError),        // esp-hal SPI transaction failure
    DmaBuffer(DmaBufError), // DMA buffer setup (descriptor count, memory)
}
```

Derives `Debug/Clone/Copy/PartialEq/Eq` (both sources are `Copy`) and
implements `Display` via the `Debug` format of the sources (they don't
implement `Display`). It satisfies `DrawTarget::Error` and is returned
by every fallible method, including the `new` constructor.

### `into_static`

```rust
pub unsafe fn into_static(self) -> RM690B0<'static>
```

Transmutes the driver to a `'static` anchor so it can be stored in a
`StaticCell` and passed to APIs that require a `'static` `DrawTarget`
(mousefood). Soundness precondition (documented on the method): the
caller must guarantee this driver is the **sole owner** of SPI2, the DMA
channel and the GPIO pins it was built with — i.e. no other live owner
of those peripherals exists. This holds because the `esp_hal::Peripherals`
tokens are moved into the driver at construction and never duplicated.
Why it works at all: every `esp-hal` type held here (`SpiDma<'d>`,
`Output<'d>`) carries `'d` only as a zero-sized marker; the register
blocks and pin state are inherently `'static`.

### Pin lifetime

RST and power-enable `Output`s are stored in the struct (with
`#[allow(dead_code)]`) rather than dropped after init. Dropping an
esp-hal `Output` disconnects the pin (its `PinGuard` is released), which
would float the AMOLED power-enable line; holding them keeps the pins in
output-HIGH configuration for the driver's lifetime, matching the C
driver's `pinMode(..., OUTPUT)` + `digitalWrite(..., HIGH)` behavior.

### Bounds and invariants

- `draw_iter` drops out-of-bounds pixels (`x < width && y < height`),
  as `DrawTarget` requires.
- `fill_contiguous` clips against the bounding box; `Rectangle::intersection`
  yields a zero-sized rect (not a panic) on no overlap.
- `write_cmd` payloads are ≤ 4 bytes in practice; a `debug_assert` guards
  the 16-byte `CMD_BUF`.
- Row-width guard: `debug_assert!(w <= MAX_CHUNK_PX)` — always true on
  this panel (600 px).

## `mousefood` integration and memory budget

### Wiring (see `src/bin/main.rs`)

```
display_config(...).await                 // RM690B0<'d>
    → unsafe { display.into_static() }    // RM690B0<'static>
    → StaticCell::init(display)           // &'static mut RM690B0<'static>
    → mousefood::EmbeddedBackend::new(display, config)
```

`EmbeddedBackend::new` requires `D: DrawTarget + Dimensions + 'static`;
the `StaticCell` anchor satisfies the lifetime, and the backend draws
cells straight into the driver (one `draw_iter`/`fill_contiguous` call
per cell rectangle) — no intermediate framebuffer.

`EmbeddedBackendConfig.flush_callback` is a no-op: the panel is already
updated by the time the backend calls flush.

### Why the demo does not use a full `ratatui::Terminal`

A `ratatui` terminal double-buffers **every** cell in a heap `Buffer`
(for 600×450 at an 8×16-ish cell that is on the order of 500 kB), plus
line-diff state. The S3's internal DRAM (with the 2×64 KiB
`esp-alloc` heaps) cannot hold that, and `esp-hal 1.0.0-rc.0`'s PSRAM
support is **quad-only** while the T4-S3 carries **OPI** PSRAM — so a
PSRAM-backed heap is not available on this HAL version.

The demo therefore drives `EmbeddedBackend` directly (per-cell
`draw` + `flush`), which is heap-light and exercises the same backend
API a real app would use. The dependency set was trimmed accordingly:
`mousefood` with `default-features = false, features = ["fonts"]`, and
`ratatui-core` (the compact backend core) instead of full `ratatui`.

### Static memory used by the driver

| Item | Size |
|---|---|
| `TX_BUF` + descriptors | 32736 B + 8 × 32 B |
| `CMD_BUF` + descriptors | 16 B + 2 × 32 B |
| No per-task heap allocation in the hot path | — |

## Verification against the C driver

Every wire-level detail was checked against `LilyGo-AMOLED.cpp` /
`LilyGo_AMOLED.h` (`RM690B0_AMOLED`, `initBUS`, `setAddrWindow`,
`pushColors`, `setRotation`):

| Aspect | C driver | Rust driver | Match |
|---|---|---|---|
| Data pins D0–D3 | 14 / 10 / 16 / 12 | `with_sio0..with_sio3` same order | ✅ |
| SCK / CS / RST / power / TE | 15 / 11 / 13 / 9 / 18 | same | ✅ |
| DC | `BOARD_NONE_PIN` | none (QSPI cmd/addr phases) | ✅ |
| Clock | 36 MHz | `Rate::from_mhz(36)` | ✅ |
| Mode / bit order | `SPI_MODE0`, MSBFIRST | `Config::default()` = `Mode::_0`, MSB-first | ✅ |
| cmd / addr width | 8 / 24 bits | `Command::_8Bit` / `Address::_24Bit` | ✅ |
| Register write shape | cmd `0x02` single, addr `reg<<8` single, data single (1-1-1) | identical | ✅ |
| Pixel write shape | cmd `0x32` single, addr `0x002C00` single, data quad (1-1-4) | identical | ✅ |
| CS during pixel stream | asserted across header + chunks | `cs_assert`/`cs_deassert` around stream | ✅ |
| Chunk size | 16384 px (`SEND_BUF_SIZE`) | 16368 px (esp-hal 32736 B limit) | ✅ (≤ C) |
| Reset | HIGH 200 / LOW 300 / HIGH 200 ms | identical | ✅ |
| Init sequence | 13 entries, `len` delays decoded | identical incl. 10/120 ms delays | ✅ |
| Pixel format | 16-bit, `0x3A ← 0x55` | same init entry | ✅ |
| Pixel byte order | BE u16 (via `LV_COLOR_16_SWAP 1` / `setSwapBytes(1)`) | BE u16 (`.to_be()` into GDMA staging) | ✅ |
| Rotations 0–3 | MADCTL + offsets + sizes table | identical table | ✅ |
| Software CS (`spics_io_num = -1`) | manual GPIO | manual GPIO | ✅ |
| TE pin | LVGL only | unused | ✅ (by design) |

Additional esp-hal API checks performed while writing the driver:

- `half_duplex_write` supports `bytes_to_write == 0` (the empty `RAMWR`
  prime) — verified in `start_half_duplex_write`/`setup_half_duplex`.
- `DmaTxBuf::fill(&[])` is a valid length-0 configuration.
- `DmaTxBuf::as_mut_slice` returns the *whole* backing buffer (length is
  descriptor-managed via `set_length`), which the pixel staging relies on.
- Dropping an `Output` disconnects its pin (`PinGuard::drop`) — the
  reason power/rst drivers are retained.
- `embedded-graphics-core 0.4.1`: `Rectangle::intersection` returns a
  zero-sized rect (never panics); `IntoStorage` for raw u16 colors;
  `Text::with_baseline` is an associated constructor.
- `ratatui-core 0.1.2`: `Position: From<(u16, u16)>`, `Cell: Default`.

## Known limitations and future work

### Limitations

1. **No OPI PSRAM on this HAL version.** `esp-hal 1.0.0-rc.0` only
   supports quad PSRAM; the T4-S3 has OPI. Consequences: no large heap,
   so no full-screen host framebuffer and no full `ratatui::Terminal`
   double buffer. `mousefood` works only in direct-draw form.
2. **`draw_iter` overhead on sparse drawings.** Each contiguous run
   costs 3 register writes + 1 QIO transfer. Densely filled content is
   unaffected (it goes through `fill_contiguous`), but highly sparse
   per-pixel drawing is slow. A small row-coalescing cache could reduce
   this later without a framebuffer.
3. **Blocking transactions.** `half_duplex_write` + `wait()` blocks the
   calling task for the transfer duration (a full-screen clear ≈ tens of
   ms at 36 MHz). Acceptable for an UI thread; an async variant would
   need the DMA interrupt/callback path.
4. **Single global DMA state.** All draws serialize on the driver;
   concurrent producers would need a mutex or a command queue.
5. **TE pin unused.** No tearing-synchronization; the panel's 13-entry
   init enables TE, but nothing samples GPIO18. Fine for the current
   demo; a vsync-style `wait_for_te()` could be added if needed.
6. **Brightness** uses register `0x51` only; the C driver's backlight-
   like behavior is identical (this is an AMOLED — brightness is
   per-panel drive level).

### Future work

- **Newer esp-hal with OPI PSRAM support** → enable
  `esp-alloc::psram_allocator!`, move the `mousefood`/`ratatui` terminal
  double buffer into PSRAM, and use a real `ratatui::Terminal` app.
- **Touch (CST328/CST226)** and **PMU (CSTXXX I2C on GPIO6/7)** drivers —
  the T4-S3's other display-adjacent peripherals (C references exist in
  the library; `sense_task` already occupies I2C0 for the sensor bus and
  would need arbitration or a second I2C).
- **`wait_for_te`** + double buffering in PSRAM for tear-free
  full-frame updates.
- **Async `write_pixels`** via esp-hal's async DMA API for UI threads
  that must not block.
- **Row-coalescing cache** in `draw_iter` (small DRAM buffer) to cut
  per-run window overhead for text-heavy frames.
- **Tests on hardware:** verify init on the T4-S3 (init sequence
  decoding and 36 MHz QIO were ported from the C driver but not yet
  exercised on the board).

---

*Document generated from the implemented code in `src/rm690b0/`,
`src/display.rs` and `src/bin/main.rs`; protocol facts cross-checked
against `LilyGo-AMOLED-Series` sources.*
