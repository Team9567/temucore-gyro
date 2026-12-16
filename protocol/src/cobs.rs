//! Consistent Overhead Byte Stuffing, without the trailing delimiter.

/// Worst-case encoded length of `n` bytes: one code byte per 254 data bytes, plus one.
pub const fn max_encoded_len(n: usize) -> usize {
    n + n / 254 + 1
}

/// Encodes `data` into `out`, which must hold [`max_encoded_len`]`(data.len())` bytes.
/// Returns the encoded length. The output contains no zero bytes.
pub fn encode(data: &[u8], out: &mut [u8]) -> usize {
    let mut code_idx = 0;
    let mut write = 1;
    let mut code: u8 = 1;
    for &b in data {
        if b == 0 {
            out[code_idx] = code;
            code_idx = write;
            write += 1;
            code = 1;
        } else {
            out[write] = b;
            write += 1;
            code += 1;
            if code == 0xFF {
                out[code_idx] = code;
                code_idx = write;
                write += 1;
                code = 1;
            }
        }
    }
    out[code_idx] = code;
    write
}

/// Decodes `buf` in place. Returns the decoded length, or `None` if `buf` isn't valid COBS
/// (contains a zero, or a code byte runs past the end).
pub fn decode_in_place(buf: &mut [u8]) -> Option<usize> {
    let mut read = 0;
    let mut write = 0;
    while read < buf.len() {
        let code = buf[read] as usize;
        if code == 0 || read + code > buf.len() {
            return None;
        }
        read += 1;
        for _ in 1..code {
            let b = buf[read];
            if b == 0 {
                return None;
            }
            buf[write] = b;
            write += 1;
            read += 1;
        }
        if code != 0xFF && read < buf.len() {
            buf[write] = 0;
            write += 1;
        }
    }
    Some(write)
}
