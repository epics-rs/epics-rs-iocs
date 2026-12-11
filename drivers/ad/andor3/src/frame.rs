//! Turning one SDK frame buffer into NDArray pixels (C `imageTask`'s copy).

use ad_core_rs::ndarray::NDDataType;

/// The `PixelEncoding` values this driver unpacks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Encoding {
    Mono12,
    Mono12Packed,
    Mono16,
    Mono32,
}

impl Encoding {
    pub fn from_name(name: &str) -> Option<Encoding> {
        match name {
            "Mono12" => Some(Encoding::Mono12),
            "Mono12Packed" => Some(Encoding::Mono12Packed),
            "Mono16" => Some(Encoding::Mono16),
            "Mono32" => Some(Encoding::Mono32),
            _ => None,
        }
    }

    pub fn data_type(self) -> NDDataType {
        match self {
            Encoding::Mono32 => NDDataType::UInt32,
            _ => NDDataType::UInt16,
        }
    }
}

/// The frame layout, read from the camera when the acquisition starts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geometry {
    pub width: usize,
    pub height: usize,
    /// `AOIStride`: bytes from one row to the next.
    pub stride: usize,
    pub encoding: Encoding,
}

impl Geometry {
    /// Bytes of one row's pixels as the SDK packs them.
    fn row_bytes(&self) -> usize {
        match self.encoding {
            Encoding::Mono12Packed => (self.width * 3).div_ceil(2),
            Encoding::Mono32 => self.width * 4,
            Encoding::Mono12 | Encoding::Mono16 => self.width * 2,
        }
    }

    pub fn array_bytes(&self) -> usize {
        self.width * self.height * self.encoding.data_type().element_size()
    }

    /// Copy the AOI out of `src` into `dst`, which holds `array_bytes()`.
    /// Only the `height` rows are read; the SDK may pad the buffer past them.
    pub fn copy(&self, src: &[u8], dst: &mut [u8]) -> Result<(), String> {
        let needed = match self.height {
            0 => 0,
            h => (h - 1) * self.stride + self.row_bytes(),
        };
        if src.len() < needed || dst.len() < self.array_bytes() {
            return Err(format!(
                "frame of {} bytes is short of {} rows of stride {}",
                src.len(),
                self.height,
                self.stride
            ));
        }
        let out_row = self.width * self.encoding.data_type().element_size();
        for row in 0..self.height {
            let s = &src[row * self.stride..][..self.row_bytes()];
            let d = &mut dst[row * out_row..][..out_row];
            match self.encoding {
                Encoding::Mono12Packed => unpack_mono12(s, d),
                _ => d.copy_from_slice(s),
            }
        }
        Ok(())
    }
}

/// Two pixels in three bytes: A's high 8 bits, B's low 4 | A's low 4, B's
/// high 8 (SDK manual 4.3.1).
fn unpack_mono12(src: &[u8], dst: &mut [u8]) {
    for (i, out) in dst.as_chunks_mut::<2>().0.iter_mut().enumerate() {
        let k = i / 2 * 3;
        let v = if i % 2 == 0 {
            ((src[k] as u16) << 4) | (src[k + 1] as u16 & 0xf)
        } else {
            ((src[k + 2] as u16) << 4) | ((src[k + 1] as u16 >> 4) & 0xf)
        };
        *out = v.to_ne_bytes();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pixels16(bytes: &[u8]) -> Vec<u16> {
        bytes
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| u16::from_ne_bytes(*c))
            .collect()
    }

    #[test]
    fn padding_past_the_aoi_rows_is_not_copied() {
        let g = Geometry {
            width: 2,
            height: 2,
            stride: 6,
            encoding: Encoding::Mono16,
        };
        // Two rows of stride 6, then 8 bytes of trailing padding: C's
        // `for x < size; x += stride` loop would copy a third row.
        let mut src = vec![0xEEu8; 20];
        src[0..4].copy_from_slice(&[1, 0, 2, 0]);
        src[6..10].copy_from_slice(&[3, 0, 4, 0]);
        let mut dst = vec![0u8; g.array_bytes()];
        g.copy(&src, &mut dst).unwrap();
        assert_eq!(pixels16(&dst), [1, 2, 3, 4]);
    }

    #[test]
    fn a_buffer_ending_at_the_last_rows_pixels_is_copied() {
        let g = Geometry {
            width: 2,
            height: 2,
            stride: 6,
            encoding: Encoding::Mono16,
        };
        let src = [1, 0, 2, 0, 0xEE, 0xEE, 3, 0, 4, 0];
        let mut dst = vec![0u8; g.array_bytes()];
        g.copy(&src, &mut dst).unwrap();
        assert_eq!(pixels16(&dst), [1, 2, 3, 4]);
        assert!(g.copy(&src[..9], &mut dst).is_err());
    }

    #[test]
    fn a_buffer_shorter_than_the_aoi_is_refused() {
        let g = Geometry {
            width: 4,
            height: 3,
            stride: 8,
            encoding: Encoding::Mono12,
        };
        let mut dst = vec![0u8; g.array_bytes()];
        assert!(g.copy(&[0; 23], &mut dst).is_err());
        assert!(g.copy(&[0; 24], &mut dst).is_ok());
    }

    #[test]
    fn mono12_packed_unpacks_per_the_sdk_layout() {
        let g = Geometry {
            width: 3,
            height: 1,
            stride: 6,
            encoding: Encoding::Mono12Packed,
        };
        // A = 0xABC, B = 0x123, C = 0x456.
        let src = [0xAB, 0x3C, 0x12, 0x45, 0x06, 0x00];
        let mut dst = vec![0u8; g.array_bytes()];
        g.copy(&src, &mut dst).unwrap();
        assert_eq!(pixels16(&dst), [0xABC, 0x123, 0x456]);
    }

    #[test]
    fn mono32_is_uint32() {
        let g = Geometry {
            width: 1,
            height: 2,
            stride: 8,
            encoding: Encoding::Mono32,
        };
        let src = [1, 2, 3, 4, 0, 0, 0, 0, 5, 6, 7, 8, 0, 0, 0, 0];
        let mut dst = vec![0u8; g.array_bytes()];
        g.copy(&src, &mut dst).unwrap();
        assert_eq!(dst, [1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(Encoding::Mono32.data_type(), NDDataType::UInt32);
    }
}
