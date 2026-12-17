/**
 * The JU+TE computer ("Tiny", Jugend+Technik 7/1987 - 2/1988), minimal configuration:
 *
 *   0000-07FF  UB8830 internal ROM: TINY-MP-BASIC (inside the MCU)
 *   0800-0FFF  2 KByte EPROM U2716: operating system ("Editor"), /CS0
 *   6000-7FFF  keyboard, /CS3: the latched low address bits A0-A3 select one of
 *              16 columns (74154), the four rows come back on D4-D7 (V40098).
 *   E000-FFFF  RAM, /CS7. Minimal 1 KByte (2x U214) is mirrored over the 8 KByte
 *              block because the address is not fully decoded; FE00-FFFF is the
 *              picture memory (64x64 pixels, 1 bit each).
 *
 * The picture is produced in software: the OS's interrupt routine (entered via
 * 080Ch) reads the picture memory byte by byte in sync with the TV lines; a shift
 * register clocked with XTAL/4 serializes each byte. Here we simply render FE00-FFFF
 * and blank the screen when that routine has not run for a while (the OS switches
 * the picture off, e.g. during cassette I/O).
 *
 * P3: P36 = sound / cassette out, P37 = sync, P30 = cassette in, P32 tied low.
 *
 * The later operating systems (see systems.ts) change this map: ES 2.3 has a 4 KByte EPROM
 * up to 17FFh and its picture at F800h; the 6K system (ES 4.0) has a 6 KByte EPROM up to
 * 1FFFh, the colour video board at 4000h/6000h (video6k.ts) and the keyboard at 7000h.
 */
import type { Z8Host } from './z8core'
import { ACC_OPCODE } from './z8defs'
import { CPU_HZ, UB8830 } from './ub8830'
import { SYSTEMS, type RamSize, type SystemProfile } from './systems'
import { PALETTE_6K, Video6K } from './video6k'

/**
 * ES 4.0 player routines (SHOWPLAYER 1F00h, HIDEPLAYER 1F6Dh): the instructions that select the
 * plane, and the one that writes SHOWPLAYER's 16 x 3 picture bytes. Used by the 'steady' display.
 */
const ES40_SHOW_SELECT = 0x1f15
const ES40_HIDE_SELECT = 0x1f7c
const ES40_SHOW_WRITE = 0x1f54

export { RAM_SIZES, type RamSize } from './systems'

/** 2K system picture (the other systems take theirs from the profile). */
export const SCREEN_W = 64
export const SCREEN_H = 64
export const VRAM_BASE = 0xfe00
/** IRQ entry of the picture routine (2K and ES 2.3). */
export const VIDEO_IRQ_ENTRY = 0x080c

/** One external bus cycle, as an Arduino on the real bus would see it. */
export interface BusCycle {
  n: number
  cycle: number
  write: boolean
  /** 0 opcode fetch, 1 operand, 2 LDC, 3 LDE, 4 stack, 5 vector */
  kind: number
  addr: number
  data: number
}

export class JuTe implements Z8Host {
  readonly cpu: UB8830
  readonly profile: SystemProfile
  readonly os: Uint8Array
  /** End of the OS EPROM (exclusive). */
  private readonly osEnd: number
  /** The 6K colour video board (ES 4.0 only). */
  readonly video6k: Video6K | null

  ramSize: RamSize
  private ram: Uint8Array
  private ramBase = 0xe000
  private ramMask = 0x3ff

  /** Keyboard matrix: bit n of keyCols[col] = key in row n is pressed. */
  readonly keyCols = new Uint8Array(16)

  /** Cassette input level (P30), unless a tape source is playing. */
  tapeIn = false
  /** Cassette playback: P30 level at a given CPU cycle (see tape.ts). */
  tapeSource: ((cycle: number) => boolean) | null = null
  /** Speaker level derived from P36/P37 and the cycle times of its edges. */
  speaker = false
  readonly speakerEdges: number[] = []
  /** Cassette output level (2K OS: P36/P37 != 1/1) and the cycle times of its edges. */
  tapeOut = false
  readonly tapeOutEdges: number[] = []

  private lastVideoIrq = -Infinity
  /** ES 4.0 SHOWPLAYER in progress: picture bytes still to write, and its Z buffer. */
  private playerBytes = 0
  private playerZ = 0

  /** Bus trace (first N external accesses after reset); null = off. */
  trace: BusCycle[] | null = null
  traceLimit = 2000
  private traceN = 0

  constructor(ramSize?: RamSize, profile: SystemProfile = SYSTEMS['2k']) {
    this.profile = profile
    this.os = profile.os
    this.osEnd = 0x800 + profile.os.length
    this.video6k = profile.video === 'color' ? new Video6K() : null
    ramSize ??= profile.defaultRam
    this.ramSize = ramSize
    this.ram = new Uint8Array(ramSize)
    this.setRamSize(ramSize)
    this.cpu = new UB8830(this)
    this.powerOn()
  }

  setRamSize(size: RamSize): void {
    this.ramSize = size
    this.ram = new Uint8Array(size)
    if (size <= 0x2000) {
      this.ramBase = 0xe000 // mirrored inside E000-FFFF
      this.ramMask = size - 1
    } else {
      this.ramBase = 0x10000 - size
      this.ramMask = size - 1
    }
  }

  powerOn(): void {
    this.ram.fill(0)
    this.video6k?.clear()
    this.keyCols.fill(0)
    this.lastVideoIrq = -Infinity
    this.playerBytes = 0
    this.speakerEdges.length = 0
    this.startTrace()
    this.cpu.powerOn()
  }

  /** RESET key: pulls /RESET of the UB8830 low. RAM (and the BASIC program) survives. */
  reset(): void {
    this.keyCols.fill(0)
    this.startTrace()
    this.cpu.reset()
  }

  private startTrace(): void {
    this.traceN = 0
    if (this.trace) this.trace.length = 0
  }

  // ---- memory map ------------------------------------------------------------

  private ramIndex(addr: number): number {
    return addr >= this.ramBase ? addr & this.ramMask : -1
  }

  /** Side-effect free read for debuggers and the screen. */
  peek(addr: number): number {
    addr &= 0xffff
    if (addr < 0x800) return this.cpu.rom[addr]
    if (addr < this.osEnd) return this.os[addr - 0x800]
    if (addr >= this.profile.keyboardBase && addr < 0x8000) return (this.keyCols[addr & 0x0f] << 4) | 0x0f
    if (this.video6k && addr >= 0x4000 && addr < 0x6000) return this.video6k.read(addr - 0x4000)
    const i = this.ramIndex(addr)
    return i >= 0 ? this.ram[i] : 0xff
  }

  poke(addr: number, v: number): void {
    const i = this.ramIndex(addr & 0xffff)
    if (i >= 0) this.ram[i] = v & 0xff
  }

  /** CPU write: RAM, or the 6K video board's planes and plane select register. */
  private write(addr: number, v: number): void {
    const vb = this.video6k
    if (vb && addr >= 0x4000 && addr < 0x6400) {
      const cycle = this.cpu.totalCycles
      if (addr < 0x6000) {
        vb.write(addr - 0x4000, v, cycle)
        if (this.playerBytes && this.cpu.ppc === ES40_SHOW_WRITE && --this.playerBytes === 0) vb.playerShown(this.playerZ)
      } else {
        vb.select(addr)
        // ES 4.0 SHOWPLAYER/HIDEPLAYER select their plane first; Z (52h/53h) names the player
        const pc = this.cpu.ppc
        const r = this.cpu.regs
        if (pc === ES40_SHOW_SELECT) {
          this.playerZ = (r[0x52] << 8) | r[0x53]
          this.playerBytes = 48
          vb.playerDrawing()
        } else if (pc === ES40_HIDE_SELECT) {
          // BASIC variables X (4Eh) and Y (50h): where the player is
          vb.hidePlayer((r[0x52] << 8) | r[0x53], (r[0x4e] << 8) | r[0x4f], (r[0x50] << 8) | r[0x51], cycle)
        }
      }
      return
    }
    const i = this.ramIndex(addr)
    if (i >= 0) this.ram[i] = v
  }

  memRead(addr: number, kind: number): number {
    if (kind === ACC_OPCODE && addr === VIDEO_IRQ_ENTRY) this.lastVideoIrq = this.cpu.totalCycles
    const v = this.peek(addr)
    if (this.trace && this.traceN < this.traceLimit) this.record(false, kind, addr, v)
    return v
  }

  memWrite(addr: number, v: number, kind: number): void {
    this.write(addr, v)
    if (this.trace && this.traceN < this.traceLimit) this.record(true, kind, addr, v)
  }

  private record(write: boolean, kind: number, addr: number, data: number): void {
    this.trace!.push({ n: this.traceN++, cycle: this.cpu.totalCycles, write, kind, addr, data })
  }

  // ---- ports -----------------------------------------------------------------

  portRead(port: number): number {
    if (port !== 3) return 0xff // P0/P1 are the bus, P2 is free (pulled up)
    let v = 0xff & ~0x04 // P32 = 0 (recommended in the J+T errata: no test mode)
    if (this.video6k?.busy(this.cpu.totalCycles)) v |= 0x04 // 6K board: drawing the picture, wait
    const tape = this.tapeSource ? this.tapeSource(this.cpu.totalCycles) || this.tapeIn : this.tapeIn
    if (!tape) v &= ~0x01
    return v
  }

  portWrite(port: number, value: number): void {
    if (port !== 3) return
    if (this.profile.tape === 'phase') {
      // ES 2.3/4.0: P36 is the cassette signal itself (FSK) and also beeps (JTCEMU: value & 40h)
      const level = (value & 0x40) !== 0
      if (level !== this.tapeOut) {
        this.tapeOut = level
        this.tapeOutEdges.push(this.cpu.totalCycles)
        this.speaker = level
        this.speakerEdges.push(this.cpu.totalCycles)
      }
      return
    }
    // 2K OS: P36/P37 = 0/1 drive the speaker (JTCEMU: phase = value&C0 != 40)
    const level = (value & 0xc0) !== 0x40
    if (level !== this.speaker) {
      this.speaker = level
      this.speakerEdges.push(this.cpu.totalCycles)
    }
    const tape = (value & 0xc0) !== 0xc0
    if (tape !== this.tapeOut) {
      this.tapeOut = tape
      this.tapeOutEdges.push(this.cpu.totalCycles)
    }
  }

  // ---- video -----------------------------------------------------------------

  get width(): number {
    return this.profile.width
  }

  get height(): number {
    return this.profile.height
  }

  /**
   * True while the OS's picture routine runs (otherwise the TV shows black). The 6K video
   * board makes the picture on its own, so there it is always on.
   */
  get screenOn(): boolean {
    if (this.video6k) return true
    return this.cpu.totalCycles - this.lastVideoIrq < CPU_HZ / 10
  }

  /**
   * Pixel (x,y) lit? Mono systems: bits are MSB first, a 0 bit is a bright pixel.
   * 6K: any colour plane on.
   */
  pixel(x: number, y: number): boolean {
    if (this.video6k) return this.video6k.colorBits(x, y) !== 0
    const b = this.peek(this.profile.vramBase + y * (this.profile.width >> 3) + (x >> 3))
    return (b & (0x80 >> (x & 7))) === 0
  }

  /** RGB of pixel (x,y); null for mono systems (the screen draws them in phosphor colour). */
  rgb(x: number, y: number): [number, number, number] | null {
    return this.video6k ? PALETTE_6K[this.video6k.colorBits(x, y)] : null
  }

  /** Screen as text (# = lit), handy for tests and debugging. */
  screenAscii(): string {
    const lines: string[] = []
    for (let y = 0; y < this.height; y++) {
      let s = ''
      for (let x = 0; x < this.width; x++) s += this.pixel(x, y) ? '#' : '.'
      lines.push(s)
    }
    return lines.join('\n')
  }

  /** The OS's ASCII copy of the text screen (ES 2.3/4.0), lines with trailing blanks removed. */
  screenText(): string | null {
    const t = this.profile.textMem
    if (!t) return null
    const lines: string[] = []
    for (let r = 0; r < t.rows; r++) {
      let s = ''
      for (let c = 0; c < t.cols; c++) {
        const b = this.peek(t.addr + r * t.stride + c)
        s += b >= 0x20 && b < 0x7f ? String.fromCharCode(b) : ' '
      }
      lines.push(s.trimEnd())
    }
    return lines.join('\n')
  }

  // ---- running ---------------------------------------------------------------

  /** Run for `seconds` of emulated time. */
  runSeconds(seconds: number): number {
    return this.cpu.run(Math.round(seconds * CPU_HZ))
  }
}
