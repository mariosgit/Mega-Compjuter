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
 *
 * Timing: the board tells the CPU on P32 when it draws the picture (P32 = 1, the bus is busy) and
 * when it is in the top/bottom border (P32 = 0). PLOT, PTEST, SHOWPLAYER and HIDEPLAYER wait for the
 * border (manual 14.2: "im ungünstigsten Fall etwa 14 ms"), so programs run at the real speed.
 * JTCEMU leaves P32 at 0, which makes them about twice as fast.
 *
 * What the TV shows (`mode`):
 * - 'original': one picture per 50 Hz frame, as the memory was when the frame began. Software
 *   players blink as on the real machine.
 * - 'steady' (default): the same, but a player that is erased and not yet drawn again stays where it was
 *   (its 16 x 16 area keeps the last picture), so players don't blink. Everything else on the
 *   screen is shown as in 'original' (no real TV did this).
 */
import { CPU_HZ } from './ub8830'

export const PLANE_SIZE = 0x2000
export const V6K_W = 320
export const V6K_H = 192

export type VideoMode = 'original' | 'steady'

/** One TV frame (50 Hz) in CPU cycles, and the part of it in which the board draws the picture. */
export const FRAME_CYCLES = CPU_HZ / 50
export const BUSY_CYCLES = Math.round(0.014 * CPU_HZ)
/** 'steady': a player erased longer than this is gone for good and is no longer kept. */
const HOLD_MAX = Math.round(0.4 * CPU_HZ)
/** Pictures waiting for the screen (more are dropped, e.g. at 4x speed). */
const QUEUE_MAX = 2

const newPlanes = () => [0, 1, 2, 3].map(() => new Uint8Array(PLANE_SIZE))
const copyPlanes = (to: Uint8Array[], from: Uint8Array[]) => to.forEach((p, i) => p.set(from[i]))

interface HeldPlayer {
  since: number
  offsets: number[]
  bytes: number[][]
}

/** A picture for the screen; `stamp` changes whenever the picture may have changed. */
export interface Picture {
  planes: Uint8Array[]
  stamp: number
}

/** Plane order: V, B, G, R (= select bits A4..A7). */
export class Video6K {
  readonly planes = newPlanes()
  /** Active planes, bit n = plane n (V, B, G, R). */
  active = 0
  /** Bumped on every picture write (cheap change detection for the screen). */
  version = 0

  mode: VideoMode = 'steady'

  // pictures captured at the start of a frame, not yet shown, and the one on the TV
  private queue: Uint8Array[][] = []
  private pool: Uint8Array[][] = []
  private capturedFrame = -1
  private dirty = true
  private shown = newPlanes()
  private shownStamp = 0
  // 'steady': erased players (Z buffer address -> where they were, as they looked), and the
  // SHOWPLAYER still drawing
  private held = new Map<number, HeldPlayer>()
  private drawing = false

  setMode(mode: VideoMode): void {
    if (mode === this.mode) return
    this.mode = mode
    this.resetDisplay()
  }

  /** P32: the board is drawing the picture (CPU must wait). */
  busy(cycle: number): boolean {
    return cycle % FRAME_CYCLES < BUSY_CYCLES
  }

  /** Keep the picture as it was at the start of this frame, before it changes. */
  private capture(cycle: number): void {
    const f = Math.floor(cycle / FRAME_CYCLES)
    if (f === this.capturedFrame) return
    this.capturedFrame = f
    // 'steady': a player gone for good (erased and never drawn again) is not kept
    for (const [z, h] of this.held)
      if (cycle - h.since > HOLD_MAX) {
        this.held.delete(z)
        this.dirty = true
      }
    if (!this.dirty) return // same picture as the last frame
    if (this.drawing) return // 'steady': a player half drawn, the TV keeps the last picture
    this.dirty = false
    const pic = this.pool.pop() ?? newPlanes()
    copyPlanes(pic, this.planes)
    // 'steady': erased players stay where they were until they are drawn again
    for (const h of this.held.values())
      for (let p = 0; p < 4; p++) h.offsets.forEach((o, i) => (pic[p][o] = h.bytes[p][i]))
    this.queue.push(pic)
    while (this.queue.length > QUEUE_MAX) this.pool.push(this.queue.shift()!)
  }

  /** 'steady': HIDEPLAYER starts to erase the player with buffer `z` at (x, y). */
  hidePlayer(z: number, x: number, y: number, cycle: number): void {
    if (this.mode !== 'steady' || x > V6K_W - 17 || y > V6K_H - 16) return // 3 bytes per row must fit
    const offsets: number[] = []
    for (let r = 0; r < 16; r++) for (let b = 0; b < 3; b++) offsets.push(Video6K.offset(x, y + r) + b)
    const bytes = this.planes.map((p) => offsets.map((o) => p[o]))
    this.held.set(z, { since: cycle, offsets, bytes })
  }

  /** 'steady': SHOWPLAYER starts to draw a player. */
  playerDrawing(): void {
    if (this.mode === 'steady') this.drawing = true
  }

  /** 'steady': SHOWPLAYER has drawn the player with buffer `z`. */
  playerShown(z: number): void {
    this.held.delete(z)
    this.drawing = false
    this.dirty = true
  }

  /** The picture the TV shows now (call once per screen refresh). */
  picture(cycle: number): Picture {
    this.capture(cycle)
    const next = this.queue.shift()
    if (next) {
      this.pool.push(this.shown)
      this.shown = next
      this.shownStamp++
    }
    return { planes: this.shown, stamp: this.shownStamp }
  }

  private resetDisplay(): void {
    this.pool.push(...this.queue)
    this.queue = []
    this.capturedFrame = -1
    this.dirty = true
    this.held.clear()
    this.drawing = false
    copyPlanes(this.shown, this.planes)
    this.shownStamp++
  }

  /** Write to 6000h-63FFh. */
  select(addr: number): void {
    this.active = ~(addr >> 4) & 0x0f
  }

  read(offset: number): number {
    let v = 0xff
    for (let p = 0; p < 4; p++) if (this.active & (1 << p)) v &= this.planes[p][offset]
    return v
  }

  write(offset: number, v: number, cycle = 0): void {
    if (!this.active) return
    this.capture(cycle)
    this.dirty = true
    for (let p = 0; p < 4; p++) if (this.active & (1 << p)) this.planes[p][offset] = v
    this.version++
  }

  clear(): void {
    for (const p of this.planes) p.fill(0)
    this.active = 0
    this.version++
    this.resetDisplay()
  }

  static offset(x: number, y: number): number {
    return Math.floor(y / 3) * 128 + (y % 3) * 40 + (x >> 3)
  }

  /** Colour bits of a pixel in memory: bit 0 V, bit 1 B, bit 2 G, bit 3 R (1 = on). */
  colorBits(x: number, y: number): number {
    return Video6K.colorBitsIn(this.planes, x, y)
  }

  static colorBitsIn(planes: Uint8Array[], x: number, y: number): number {
    const i = Video6K.offset(x, y)
    const m = 0x80 >> (x & 7)
    let c = 0
    for (let p = 0; p < 4; p++) if (planes[p][i] & m) c |= 1 << p
    return c
  }
}

/** RGB for the colour bits of `Video6K.colorBits` (JTCEMU's table). */
export const PALETTE_6K: [number, number, number][] = Array.from({ length: 16 }, (_, c) => {
  const v = c & 1 ? 0x5f : 0
  return [(c & 8 ? 0xa0 : 0) + v, (c & 4 ? 0xa0 : 0) + v, (c & 2 ? 0xa0 : 0) + v]
})
