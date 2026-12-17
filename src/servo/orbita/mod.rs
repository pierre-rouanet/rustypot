pub mod orbita2d_foc;
pub mod orbita2d_poulpe;
pub mod orbita3d_foc;
pub mod orbita3d_poulpe;

/// `parts` one after the other: the bytes of a register made of several values.
fn concat<const S: usize, const K: usize, const N: usize>(parts: [[u8; S]; K]) -> [u8; N] {
    let mut bytes = [0; N];
    bytes.copy_from_slice(parts.as_flattened());
    bytes
}
