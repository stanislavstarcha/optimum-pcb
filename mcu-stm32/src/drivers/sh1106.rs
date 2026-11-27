//! Minimal async SH1106 128x64 I2C driver with an embedded-graphics framebuffer.
//!
//! Unlike the SSD1306, the SH1106 has no horizontal addressing mode and its
//! RAM is 132 columns wide with the visible 128 starting at column 2, so the
//! frame is flushed page by page with the column address set explicitly.

use core::convert::Infallible;

use embedded_graphics::{pixelcolor::BinaryColor, prelude::*};
use embedded_hal_async::i2c::I2c;

pub const WIDTH: usize = 128;
pub const HEIGHT: usize = 64;
const PAGES: usize = HEIGHT / 8;
// First visible RAM column.
const COL_OFFSET: u8 = 2;

const CTRL_CMD: u8 = 0x00;
const CTRL_DATA: u8 = 0x40;

const INIT_CMDS: &[u8] = &[
    0xAE, // display off
    0xD5, 0x80, // clock divide / oscillator
    0xA8, 0x3F, // multiplex ratio 1/64
    0xD3, 0x00, // display offset
    0x40, // start line 0
    0xAD, 0x8B, // DC-DC on
    0xA1, // segment remap (column 127 -> SEG0)
    0xC8, // COM scan descending
    0xDA, 0x12, // COM pins alternative
    0x81, 0xCF, // contrast
    0xD9, 0x22, // pre-charge period
    0xDB, 0x35, // VCOMH deselect level
    0xA4, // output follows RAM
    0xA6, // normal (not inverted)
    0xAF, // display on
];

pub struct Sh1106<I2C> {
    i2c: I2C,
    addr: u8,
    buffer: [u8; WIDTH * PAGES],
}

impl<I: I2c> Sh1106<I> {
    pub fn new(i2c: I, addr: u8) -> Self {
        Self {
            i2c,
            addr,
            buffer: [0; WIDTH * PAGES],
        }
    }

    async fn command(&mut self, cmds: &[u8]) -> Result<(), I::Error> {
        let mut buf = [0u8; 32];
        buf[0] = CTRL_CMD;
        buf[1..=cmds.len()].copy_from_slice(cmds);
        self.i2c.write(self.addr, &buf[..=cmds.len()]).await
    }

    pub async fn init(&mut self) -> Result<(), I::Error> {
        self.command(INIT_CMDS).await?;
        self.clear_buffer();
        self.flush().await
    }

    pub fn clear_buffer(&mut self) {
        self.buffer.fill(0);
    }

    pub async fn flush(&mut self) -> Result<(), I::Error> {
        let mut data = [0u8; WIDTH + 1];
        data[0] = CTRL_DATA;
        for page in 0..PAGES {
            self.command(&[
                0xB0 | page as u8,
                COL_OFFSET & 0x0F,
                0x10 | (COL_OFFSET >> 4),
            ])
            .await?;
            data[1..].copy_from_slice(&self.buffer[page * WIDTH..(page + 1) * WIDTH]);
            self.i2c.write(self.addr, &data).await?;
        }
        Ok(())
    }
}

impl<I> OriginDimensions for Sh1106<I> {
    fn size(&self) -> Size {
        Size::new(WIDTH as u32, HEIGHT as u32)
    }
}

impl<I> DrawTarget for Sh1106<I> {
    type Color = BinaryColor;
    type Error = Infallible;

    fn draw_iter<P>(&mut self, pixels: P) -> Result<(), Self::Error>
    where
        P: IntoIterator<Item = Pixel<Self::Color>>,
    {
        for Pixel(Point { x, y }, color) in pixels {
            if !(0..WIDTH as i32).contains(&x) || !(0..HEIGHT as i32).contains(&y) {
                continue;
            }
            let (x, y) = (x as usize, y as usize);
            let idx = (y / 8) * WIDTH + x;
            let bit = 1 << (y % 8);
            if color.is_on() {
                self.buffer[idx] |= bit;
            } else {
                self.buffer[idx] &= !bit;
            }
        }
        Ok(())
    }
}
