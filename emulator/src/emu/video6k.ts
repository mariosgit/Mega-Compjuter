/**
 * The colour video board of the 6K JU+TE computer (ES 4.0, J+T 6/1990), as the main CPU sees it.
 * Its own microcontroller is not emulated (neither does JTCEMU).
 *
 * - Four planes of 8 KByte, all at 4000h-5FFF: V (brightness), B, G, R.
 * - A write anywhere in 6000h-63FFh selects the planes from address bits A4-A7, 0 = active:
 *   A4 = V, A5 = B, A6 = G, A7 = R.
 * - A write to 4000h-5FFFh goes into every active plane; a read returns the AND of the
 *   active planes (FFh if none is active).
 * - 320 x 192 pixels, MSB = leftmost. Three pixel lines share a 128-byte block (40 bytes each,
 *   8 spare): offset = (y / 3) * 128 + (y % 3) * 40 + x / 8.
 * - Colours as in JTCEMU: a 1 bit switches its colour on; R, G, B add A0h to their channel,
 *   V adds 5Fh to all three.
 */
export const PLANE_SIZE = 0x2000
export const V6K_W = 320
export const V6K_H = 192

/** Plane order: V, B, G, R (= select bits A4..A7). */
export class Video6K {
  readonly planes = [0, 1, 2, 3].map(() => new Uint8Array(PLANE_SIZE))
  /** Active planes, bit n = plane n (V, B, G, R). */
  active = 0
  /** Bumped on every picture write (cheap change detection for the screen). */
  version = 0

  /** Write to 6000h-63FFh. */
  select(addr: number): void {
    this.active = ~(addr >> 4) & 0x0f
  }

  read(offset: number): number {
    let v = 0xff
    for (let p = 0; p < 4; p++) if (this.active & (1 << p)) v &= this.planes[p][offset]
    return v
  }

  write(offset: number, v: number): void {
    if (!this.active) return
    for (let p = 0; p < 4; p++) if (this.active & (1 << p)) this.planes[p][offset] = v
    this.version++
  }

  clear(): void {
    for (const p of this.planes) p.fill(0)
    this.active = 0
    this.version++
  }

  static offset(x: number, y: number): number {
    return Math.floor(y / 3) * 128 + (y % 3) * 40 + (x >> 3)
  }

  /** Colour bits of a pixel: bit 0 V, bit 1 B, bit 2 G, bit 3 R (1 = on). */
  colorBits(x: number, y: number): number {
    const i = Video6K.offset(x, y)
    const m = 0x80 >> (x & 7)
    let c = 0
    for (let p = 0; p < 4; p++) if (this.planes[p][i] & m) c |= 1 << p
    return c
  }
}

/** RGB for the colour bits of `Video6K.colorBits` (JTCEMU's table). */
export const PALETTE_6K: [number, number, number][] = Array.from({ length: 16 }, (_, c) => {
  const v = c & 1 ? 0x5f : 0
  return [(c & 8 ? 0xa0 : 0) + v, (c & 4 ? 0xa0 : 0) + v, (c & 2 ? 0xa0 : 0) + v]
})
