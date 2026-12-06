//! NTC reading to temperature, as C V1.43l (ADC batch 0x08008B98, table
//! lookup 0x08010760).
//!
//! Each NTC (10 kΩ, B 3950) is the lower half of a divider with a 10 kΩ
//! pull-up on a 12-bit ADC input (`adc_task`). From the averaged ADC count:
//!
//! 1. Resistance `adc * 10000 / (4095 - adc)` Ω, rounded; C uses 600000 Ω
//!    above 4095 (no such count from a 12-bit ADC).
//! 2. In table units of 10 Ω: `(R + 5) / 10`, at most 60000.
//! 3. [`NTC_TABLE`] (C 0x0801E6C4, -55..+125 °C in 1 °C steps), linear
//!    between entries: 0.1 °C. Beyond the table: -55 or +125 °C.
//! 4. + 2731: 0.1 K, what the runtime struct holds.
//!
//! C quirk kept: an open NTC reads 4095, and the division by zero (0 on the
//! Cortex-M) makes it 0 Ω, so it reads +125 °C like a shorted one. Both
//! then raise the NTC failure through the out-of-range check
//! (`temp_filter`).

/// 0 °C in 0.1 K.
pub const ZERO_C_K10: i16 = 2731;

/// 0.1 K to 0.1 °C, saturated to i16.
pub const fn k10_to_dc(k10: u16) -> i16 {
    let dc = k10 as i32 - ZERO_C_K10 as i32;
    if dc > i16::MAX as i32 { i16::MAX } else { dc as i16 }
}

/// 0.1 K to 0.1 °C as C does it (16-bit, wrapping): for the wire formats
/// that must stay byte-equal to C's.
pub const fn k10_to_dc_wrapping(k10: u16) -> i16 {
    (k10 as i16).wrapping_sub(ZERO_C_K10)
}

/// 0.1 °C to 0.1 K, saturated to u16.
pub const fn dc_to_k10(dc: i16) -> u16 {
    let k = dc as i32 + ZERO_C_K10 as i32;
    if k < 0 { 0 } else { k as u16 }
}

/// C 0x0801E6C4: NTC resistance in 10 Ω per °C, index 0 = -55 °C, index
/// 180 = +125 °C (1000 = 10 kΩ at 25 °C). Strictly decreasing.
pub const NTC_TABLE: [u16; 181] = [
    58936, 54891, 51168, 47738, 44575, 41655, 38956, 36459, 34147,
    32005, 30018, 28174, 26460, 24866, 23383, 22002, 20715, 19514,
    18393, 17347, 16368, 15453, 14597, 13795, 13044, 12339, 11678,
    11057, 10475,  9927,  9412,  8928,  8472,  8042,  7638,  7256,
     6897,  6557,  6237,  5934,  5649,  5379,  5123,  4882,  4653,
     4436,  4231,  4037,  3853,  3679,  3513,  3356,  3207,  3065,
     2931,  2803,  2682,  2566,  2456,  2352,  2252,  2158,  2068,
     1982,  1900,  1825,  1748,  1677,  1609,  1545,  1483,  1424,
     1368,  1315,  1263,  1214,  1168,  1123,  1080,  1039,  1000,
      963,   927,   892,   859,   828,   798,   769,   741,   714,
      689,   664,   641,   618,   597,   576,   556,   537,   519,
      501,   484,   468,   452,   437,   422,   409,   395,   382,
      370,   358,   346,   335,   324,   314,   304,   295,   286,
      277,   268,   260,   252,   244,   237,   230,   223,   216,
      210,   204,   198,   192,   186,   181,   176,   171,   166,
      161,   156,   152,   148,   144,   140,   136,   132,   128,
      125,   122,   118,   115,   112,   109,   106,   103,   101,
       98,    95,    93,    91,    88,    86,    84,    82,    80,
       78,    76,    74,    72,    70,    69,    67,    65,    64,
       62,    61,    59,    58,    57,    55,    54,    53,    51,
       50,
];

/// Coldest and hottest temperature of the table, 0.1 °C.
pub const TABLE_MIN_C10: i16 = -550;
pub const TABLE_MAX_C10: i16 = 1250;

/// Averaged ADC count (0..=4095) -> temperature in 0.1 K (C 0x08008B98).
pub fn adc_to_kelvin_x10(adc: u16) -> i16 {
    let adc = adc as u32;
    let ohms = if adc > 4095 {
        600_000
    } else if adc == 4095 {
        0 // open NTC: C divides by zero, which gives 0
    } else {
        let below = 4095 - adc;
        (adc * 10_000 + below / 2) / below
    };
    let table_units = ((ohms + 5) / 10).min(60_000) as u16;
    resistance_to_deci_celsius(table_units) + ZERO_C_K10
}

/// Resistance in table units (10 Ω) -> 0.1 °C. The same result as C's scan
/// from the hot end (0x08010760), by binary search: between entries `i - 1`
/// (above the resistance) and `i` (at or below it), `i * 10 - 550` minus
/// the fraction to entry `i - 1`.
pub fn resistance_to_deci_celsius(r: u16) -> i16 {
    if r >= NTC_TABLE[0] {
        return TABLE_MIN_C10;
    }
    if r <= NTC_TABLE[180] {
        return TABLE_MAX_C10;
    }
    // NTC_TABLE[lo] > r >= NTC_TABLE[hi], hi = lo + 1 at the end.
    let (mut lo, mut hi) = (0usize, 180usize);
    while lo + 1 < hi {
        let mid = (lo + hi) / 2;
        if NTC_TABLE[mid] > r {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let (colder, at) = (NTC_TABLE[lo] as i32, NTC_TABLE[hi] as i32);
    let fraction = (r as i32 - at) * 10 / (colder - at);
    (hi as i32 * 10 + TABLE_MIN_C10 as i32 - fraction) as i16
}

#[cfg(test)]
mod tests {

    #[test]
    fn kelvin_conversions() {
        assert_eq!(k10_to_dc(2981), 250);
        assert_eq!(k10_to_dc(0), -2731);
        assert_eq!(k10_to_dc(u16::MAX), i16::MAX, "saturates");
        assert_eq!(k10_to_dc_wrapping(2981), 250);
        assert_eq!(k10_to_dc_wrapping(u16::MAX), (-1i16).wrapping_sub(2731), "wraps as C");
        assert_eq!(dc_to_k10(250), 2981);
        assert_eq!(dc_to_k10(-30000), 0, "saturates");
    }

    use super::*;

    /// C 0x08010760 as written: from index 180 down, the first entry above
    /// `r`; 16-bit operands as C.
    fn c_scan(r: u16) -> i16 {
        let t = &NTC_TABLE;
        let mut i = 181usize;
        loop {
            let j = i - 1;
            if t[j] > r {
                if i == 181 {
                    return 1250;
                }
                let span = (t[j] - t[i]) as u32;
                let num = ((r - t[i]) as u32 * 10) & 0xFFFF;
                return (i as i32 * 10 - 550 - (num / span) as i32) as i16;
            }
            i = j;
            if i == 0 {
                return -550;
            }
        }
    }

    #[test]
    fn table_is_strictly_decreasing() {
        assert!(NTC_TABLE.windows(2).all(|w| w[0] > w[1]));
    }

    #[test]
    fn lookup_matches_c_for_every_resistance() {
        for r in 0..=u16::MAX {
            assert_eq!(resistance_to_deci_celsius(r), c_scan(r), "r = {r}");
        }
    }

    #[test]
    fn adc_counts() {
        // 10 kΩ: the middle of the range, 25 °C.
        assert_eq!(adc_to_kelvin_x10(2048), 2981);
        // Open (4095, C's division by zero) and shorted (0): +125 °C.
        assert_eq!(adc_to_kelvin_x10(4095), 3981);
        assert_eq!(adc_to_kelvin_x10(0), 3981);
        // Near the top: cold, down to the table end.
        assert_eq!(adc_to_kelvin_x10(4094), 2731 - 550);
        assert_eq!(adc_to_kelvin_x10(u16::MAX), 2731 - 550);
        // Every count gives a temperature inside the table.
        for adc in 0..=4095u16 {
            let t = adc_to_kelvin_x10(adc) - ZERO_C_K10;
            assert!((TABLE_MIN_C10..=TABLE_MAX_C10).contains(&t), "adc {adc}: {t}");
        }
    }
}
