//! Panel constants for the RM690B0 2.41" AMOLED (LilyGo T4-S3).
//!
//! Ported from `initSequence.cpp` / `initSequence.h` and the `AMOLED_241`
//! board configuration in `LilyGo_AMOLED.cpp` of the
//! [LilyGo-AMOLED-Series](https://github.com/Xinyuan-LilyGO/LilyGo-AMOLED-Series)
//! Arduino library.

/// Panel RAM width in the default (rotation 0, landscape) orientation.
pub(super) const PANEL_WIDTH: u16 = 600;
/// Panel RAM height in the default (rotation 0, landscape) orientation.
pub(super) const PANEL_HEIGHT: u16 = 450;

/// Default panel brightness, as in the C driver
/// (`AMOLED_DEFAULT_BRIGHTNESS`).
pub const DEFAULT_BRIGHTNESS: u8 = 175;

/// MADCTL (0x36) memory access control bits.
pub(super) const MADCTL_MX: u8 = 0x40;
pub(super) const MADCTL_MY: u8 = 0x80;
pub(super) const MADCTL_MV: u8 = 0x20;

/// Rotation configuration for the RM690B0, as in the `AMOLED_241` branch of
/// `LilyGo_AMOLED::setRotation` in the C driver.
///
/// The panel RAM is 450x600 (portrait) natively; each logical rotation maps
/// to a MADCTL value plus the window offsets the C driver applies.
pub(super) struct Rotation {
    /// Value written to the MADCTL (0x36) register.
    pub(super) madctl: u8,
    /// X offset added to window addresses.
    pub(super) offset_x: u16,
    /// Y offset added to window addresses.
    pub(super) offset_y: u16,
    /// Logical (post-rotation) width in pixels.
    pub(super) width: u16,
    /// Logical (post-rotation) height in pixels.
    pub(super) height: u16,
}

/// The four logical rotations, indexed by rotation number (0-3).
pub(super) const ROTATIONS: [Rotation; 4] = [
    Rotation {
        madctl: MADCTL_MX | MADCTL_MV,
        offset_x: 0,
        offset_y: 16,
        // Matches the C driver's `AMOLED_241` rotation 0 (`_width = display.height`,
        // `_height = display.width`), i.e. 450x600 — not 600x450.
        width: PANEL_HEIGHT,
        height: PANEL_WIDTH,
    },
    Rotation {
        madctl: 0x00,
        offset_x: 16,
        offset_y: 0,
        width: PANEL_HEIGHT,
        height: PANEL_WIDTH,
    },
    Rotation {
        madctl: MADCTL_MV | MADCTL_MY,
        offset_x: 0,
        offset_y: 16,
        width: PANEL_WIDTH,
        height: PANEL_HEIGHT,
    },
    Rotation {
        madctl: MADCTL_MX | MADCTL_MY,
        offset_x: 16,
        offset_y: 0,
        width: PANEL_HEIGHT,
        height: PANEL_WIDTH,
    },
];

/// Initialization sequence: `(command, parameter bytes, delay after write in ms)`.
///
/// In the C driver each entry's `len` field packs the data length (low 5
/// bits) with two delay flags: `0x20` = wait 10 ms, `0x80` = wait 120 ms.
/// The delay is made explicit here.
pub(super) const INIT_SEQUENCE: &[(u8, &[u8], u32)] = &[
    (0xFE, &[0x20], 0), // SET PAGE
    (0x26, &[0x0A], 0), // MIPI OFF
    (0x24, &[0x80], 0), // Enable SPI write to RAM
    (0x5A, &[0x51], 0), // SWIRE setting for BV6804
    (0x5B, &[0x2E], 0), // SWIRE setting for BV6804
    (0xFE, &[0x00], 0), // SET PAGE
    (0x3A, &[0x55], 0), // Interface pixel format: 16 bit/pixel
    (0xC2, &[0x00], 10), // Power settings (+10 ms)
    (0x35, &[0x00], 0), // TE ON
    (0x51, &[0x00], 0), // Display brightness: minimum
    (0x11, &[], 120), // Sleep out (+120 ms)
    (0x29, &[], 10), // Display on (+10 ms)
    (0x51, &[0xFF], 0), // Display brightness: maximum
];
