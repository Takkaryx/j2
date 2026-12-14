//! `embedded-graphics` support: the panel as a [`DrawTarget<Rgb565>`].
//!
//! Like the C driver for the 2.41" board, there is no panel-side framebuffer
//! and no full-frame host framebuffer: pixels are streamed to the panel over
//! QSPI as they are produced.
//!
//! - [`fill_contiguous`](DrawTarget::fill_contiguous) batches as many whole
//!   rows as fit into one DMA transfer per window.
//! - [`draw_iter`](DrawTarget::draw_iter) buffers contiguous pixel runs in
//!   the shared DMA staging buffer, flushing each run as soon as the
//!   iterator leaves it (row change or gap).
//!
//! `fill_solid` and `clear` get their fast path for free, because their
//! default implementations delegate to `fill_contiguous`.

use embedded_graphics_core::draw_target::DrawTarget;
use embedded_graphics_core::geometry::{Dimensions, OriginDimensions, Size};
use embedded_graphics_core::pixelcolor::{IntoStorage, Rgb565};
use embedded_graphics_core::primitives::Rectangle;
use embedded_graphics_core::Pixel;

use super::{Error, RM690B0};
use super::protocol::MAX_CHUNK_PX;

impl OriginDimensions for RM690B0<'_> {
    fn size(&self) -> Size {
        Size::new(self.width as u32, self.height as u32)
    }
}

impl DrawTarget for RM690B0<'_> {
    type Color = Rgb565;
    type Error = Error;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        // Buffer a contiguous run of pixels in the DMA staging buffer and
        // flush it as soon as the iterator leaves the run (row change or a
        // gap in x). Each flushed run becomes its own narrow window, which
        // keeps us from ever streaming stale staging data.
        //
        // A run is stored as `(row y, start column x0, length)`; pixels are
        // staged at the start of the buffer, so no compaction is needed
        // before streaming.
        let mut pending: Option<(u16, u16, usize)> = None;

        for Pixel(point, color) in pixels {
            // Discard out-of-bounds pixels, as required for `DrawTarget`.
            let (x, y) = match (u16::try_from(point.x), u16::try_from(point.y)) {
                (Ok(x), Ok(y)) if x < self.width && y < self.height => (x, y),
                _ => continue,
            };

            match pending {
                Some((py, p0, len)) if py == y && x == p0 + len as u16 => {
                    // Extends the pending run.
                    let px = self.hal.tx_pixels();
                    px[len] = color.into_storage();
                    pending = Some((y, p0, len + 1));
                }
                Some(span) => {
                    // Run broken (row change or gap): flush, then start a
                    // new run.
                    self.flush_span(span)?;
                    let px = self.hal.tx_pixels();
                    px[0] = color.into_storage();
                    pending = Some((y, x, 1));
                }
                None => {
                    let px = self.hal.tx_pixels();
                    px[0] = color.into_storage();
                    pending = Some((y, x, 1));
                }
            }
        }

        if let Some(span) = pending {
            self.flush_span(span)?;
        }
        Ok(())
    }

    fn fill_contiguous<I>(&mut self, area: &Rectangle, colors: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Self::Color>,
    {
        // Clip to the visible area; `intersection` yields a zero-sized
        // rectangle when there is no overlap.
        let area = area.intersection(&self.bounding_box());
        let w = area.size.width as usize;
        let h = area.size.height as usize;
        if w == 0 || h == 0 {
            return Ok(());
        }

        let x0 = area.top_left.x as u16;
        let y0 = area.top_left.y as u16;
        let x1 = x0 + w as u16 - 1;
        let y1 = y0 + h as u16 - 1;

        // A whole row must fit into the staging buffer (true for this
        // panel: 600 < MAX_CHUNK_PX).
        debug_assert!(w <= MAX_CHUNK_PX, "row wider than the staging buffer");

        let mut it = colors.into_iter();
        let mut y = y0;

        while y <= y1 {
            let remaining = (y1 - y + 1) as usize;
            // Whole rows that fit into one DMA transfer. `w` is bounded by
            // the display width, so at least one row always fits.
            let rows = (MAX_CHUNK_PX / w).clamp(1, remaining);
            let target = rows * w;

            let px = self.hal.tx_pixels();
            let mut n = 0;
            for color in it.by_ref() {
                if n >= target {
                    break;
                }
                px[n] = color.into_storage();
                n += 1;
            }
            if n == 0 {
                break; // Iterator exhausted.
            }

            let full_rows = n / w;
            let tail = n - full_rows * w;

            if full_rows > 0 {
                self.hal
                    .set_window(self.offset_x, self.offset_y, x0, y, x1, y + full_rows as u16 - 1)?;
                self.hal.cs_assert();
                let result = self.hal.stream_tx(full_rows * w, true);
                self.hal.cs_deassert();
                result?;
            }
            if tail > 0 {
                // The iterator ran out mid-row: move the partial row to the
                // start of the staging buffer and send it as its own narrow
                // window.
                compact_front(self.hal.tx_pixels(), full_rows * w, tail);
                self.hal.set_window(
                    self.offset_x,
                    self.offset_y,
                    x0,
                    y + full_rows as u16,
                    x0 + tail as u16 - 1,
                    y + full_rows as u16,
                )?;
                self.hal.cs_assert();
                let result = self.hal.stream_tx(tail, true);
                self.hal.cs_deassert();
                result?;
                break;
            }
            if n < target {
                break; // Iterator exhausted exactly on a row boundary.
            }
            y += full_rows as u16;
        }
        Ok(())
    }
}

/// Moves `count` pixels from offset `src` to the start of the staging buffer.
///
/// A plain forward copy: with `src > 0` every destination cell is written
/// before the corresponding source cell is read, so no data is clobbered.
fn compact_front(buf: &mut [u16], src: usize, count: usize) {
    if src == 0 {
        return;
    }
    for i in 0..count {
        buf[i] = buf[src + i];
    }
}

impl RM690B0<'_> {
    /// Sends one buffered contiguous pixel run (`y`, `x0`, `count`, staged at
    /// the start of the buffer) to the panel as its own narrow window.
    pub(super) fn flush_span(&mut self, span: (u16, u16, usize)) -> Result<(), Error> {
        let (y, x0, count) = span;
        self.hal
            .set_window(self.offset_x, self.offset_y, x0, y, x0 + count as u16 - 1, y)?;
        self.hal.cs_assert();
        let result = self.hal.stream_tx(count, true);
        self.hal.cs_deassert();
        result
    }
}
