//! `embedded-graphics` support: the panel as a [`DrawTarget<Rgb565>`].
//!
//! All draw calls write big-endian RGB565 pixels directly into the backing
//! PSRAM framebuffer and expand the driver's dirty bounding box. Call
//! [`RM690B0::flush`] to transmit the 2×2-aligned dirty region over QSPI DMA.

use embedded_graphics_core::draw_target::DrawTarget;
use embedded_graphics_core::geometry::{Dimensions, OriginDimensions, Size};
use embedded_graphics_core::pixelcolor::{IntoStorage, Rgb565};
use embedded_graphics_core::primitives::Rectangle;
use embedded_graphics_core::Pixel;

use super::{Error, RM690B0};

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
        let width = self.width;
        let height = self.height;
        let stride = width as usize;

        let mut min_x = u16::MAX;
        let mut min_y = u16::MAX;
        let mut max_x = 0u16;
        let mut max_y = 0u16;
        let mut wrote_any = false;

        for Pixel(point, color) in pixels {
            let (x, y) = match (u16::try_from(point.x), u16::try_from(point.y)) {
                (Ok(x), Ok(y)) if x < width && y < height => (x, y),
                _ => continue,
            };

            self.fb[y as usize * stride + x as usize] = color.into_storage().to_be();

            if x < min_x {
                min_x = x;
            }
            if y < min_y {
                min_y = y;
            }
            if x > max_x {
                max_x = x;
            }
            if y > max_y {
                max_y = y;
            }
            wrote_any = true;
        }

        if wrote_any {
            self.mark_dirty(min_x, min_y, max_x, max_y);
        }
        Ok(())
    }

    fn fill_contiguous<I>(&mut self, area: &Rectangle, colors: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Self::Color>,
    {
        let clipped = area.intersection(&self.bounding_box());
        let w = clipped.size.width as usize;
        let h = clipped.size.height as usize;
        if w == 0 || h == 0 {
            return Ok(());
        }

        let x0 = clipped.top_left.x as u16;
        let y0 = clipped.top_left.y as u16;
        let x1 = x0 + w as u16 - 1;
        let stride = self.width as usize;

        let src_w = area.size.width as usize;
        let skip_top = (clipped.top_left.y - area.top_left.y) as usize;
        let skip_left = (clipped.top_left.x - area.top_left.x) as usize;
        let skip_right = src_w - skip_left - w;

        let mut it = colors.into_iter();
        if skip_top > 0 {
            for _ in 0..(skip_top * src_w) {
                if it.next().is_none() {
                    return Ok(());
                }
            }
        }

        let mut last_y = y0;
        let mut wrote_any = false;

        'rows: for row in 0..h {
            for _ in 0..skip_left {
                if it.next().is_none() {
                    break 'rows;
                }
            }

            let y = y0 + row as u16;
            let row_start = y as usize * stride + x0 as usize;
            let dst = &mut self.fb[row_start..row_start + w];
            for pixel in dst.iter_mut() {
                let Some(color) = it.next() else {
                    break 'rows;
                };
                *pixel = color.into_storage().to_be();
                wrote_any = true;
                last_y = y;
            }

            for _ in 0..skip_right {
                if it.next().is_none() {
                    break 'rows;
                }
            }
        }

        if wrote_any {
            self.mark_dirty(x0, y0, x1, last_y);
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Self::Color) -> Result<(), Self::Error> {
        let clipped = area.intersection(&self.bounding_box());
        let w = clipped.size.width as usize;
        let h = clipped.size.height as usize;
        if w == 0 || h == 0 {
            return Ok(());
        }

        let x0 = clipped.top_left.x as u16;
        let y0 = clipped.top_left.y as u16;
        let x1 = x0 + w as u16 - 1;
        let y1 = y0 + h as u16 - 1;
        let stride = self.width as usize;
        let raw = color.into_storage().to_be();

        if x0 == 0 && w == stride {
            let start = y0 as usize * stride;
            let end = (y1 as usize + 1) * stride;
            self.fb[start..end].fill(raw);
        } else {
            for row in 0..h {
                let start = (y0 as usize + row) * stride + x0 as usize;
                self.fb[start..start + w].fill(raw);
            }
        }

        self.mark_dirty(x0, y0, x1, y1);
        Ok(())
    }

    fn clear(&mut self, color: Self::Color) -> Result<(), Self::Error> {
        let raw = color.into_storage().to_be();
        self.fb.fill(raw);
        self.mark_full_dirty();
        Ok(())
    }
}
