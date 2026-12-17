/**
 * Real-time driver: runs the machine in step with the browser's animation
 * frames, feeds queued keystrokes, the cassette and the speaker.
 * Pure TS (no React) so it can also be driven from tests.
 */
import { JuTe } from './jtc'
import { createKeys, KeyPlayer, type Keys, type Tap } from './keyboard'
import { TapeDeck, type Tape } from './tape'
import { Beeper } from './audio'
import { CPU_HZ } from './ub8830'
import { listingToBytes, listingToKeys, listingToLetters, programToText } from './basic'
import { SYSTEMS, type RamSize, type SystemProfile } from './systems'
import { BASIC_START, hex4, type ProgramImage } from './programfile'

/** 1, 2, 4 = times real speed; 0 = as fast as the browser allows. */
export type Speed = 0 | 1 | 2 | 4

const SLICE = 0.004 // seconds of emulated time between keyboard/tape updates
const TYPING_SPEEDUP = 10 // queued keystrokes play this much faster than real time

export class Emulator {
  readonly machine: JuTe
  readonly profile: SystemProfile
  readonly keys: Keys
  readonly player: KeyPlayer
  readonly deck: TapeDeck
  readonly beeper = new Beeper()

  speed: Speed = 1
  paused = false
  /** Measured emulation speed relative to the real machine. */
  actualSpeed = 1
  /** Counts programs typed in or loaded (the keyboard badge changes with it). */
  loads = 0
  /** Name of the last memory image loaded (a bundled game), null after typing or loading a listing. */
  program: string | null = null
  onTapeRecorded: ((t: Tape) => void) | null = null

  private listeners = new Set<() => void>()
  private speakerLevel = false

  constructor(ramSize?: RamSize, profile: SystemProfile = SYSTEMS['2k']) {
    this.profile = profile
    this.machine = new JuTe(ramSize, profile)
    this.keys = createKeys(profile, (a) => this.machine.peek(a))
    this.player = new KeyPlayer(this.machine)
    this.deck = new TapeDeck(this.machine)
    // SAVE leaves the program in RAM: note what the tape holds
    this.deck.onRecorded = (t) => this.onTapeRecorded?.({ ...t, program: this.readProgram() ?? '' })
    this.machine.trace = []
  }

  subscribe(fn: () => void): () => void {
    this.listeners.add(fn)
    return () => this.listeners.delete(fn)
  }

  notify(): void {
    for (const fn of this.listeners) fn()
  }

  // ---- controls ---------------------------------------------------------------

  powerOn(): void {
    this.player.clear()
    this.deck.stop()
    this.machine.powerOn()
    this.notify()
  }

  /** The RESET key: restarts the OS, the BASIC program in RAM stays. */
  reset(): void {
    this.player.clear()
    this.machine.reset()
    this.notify()
  }

  setRamSize(size: RamSize): void {
    this.machine.setRamSize(size)
    this.powerOn()
  }

  /** Single instruction (debugger). */
  step(): void {
    this.machine.cpu.step()
    this.notify()
  }

  tap(...taps: Tap[]): void {
    this.player.push(...taps)
  }

  /** Press keys until the returned function is called (PC keyboard, mouse on the keyboard picture). */
  hold(taps: Tap[]): () => void {
    return this.player.hold(taps)
  }

  typeText(text: string): void {
    for (const ch of text) this.player.push(...this.keys.tapsForChar(ch))
  }

  /** Type a BASIC listing into the editor (NEW first if requested). */
  typeListing(listing: string, clearFirst: boolean, minRam?: RamSize): string[] {
    this.loads++
    this.program = null
    if (this.profile.editor === 'letters') return this.typeLetters(listing, clearFirst)
    const { strokes, errors } = listingToKeys(listing)
    if (this.ensureSpace(listingToBytes(listing).bytes.length, minRam)) errors.unshift('RAM switched to 8 KByte')
    if (clearFirst) this.player.push(...this.keys.tapsForCode(0x08).map((t) => ({ ...t, pause: 0.3 }))) // NEW
    for (const s of strokes) this.player.push(...this.keys.tapsForChar(s))
    return errors
  }

  /** ES 2.3 / ES 4.0: EDI command N (NEW), then each line as text + RETURN. */
  private typeLetters(listing: string, clearFirst: boolean): string[] {
    const { lines, errors } = listingToLetters(listing, this.profile.lineDigits)
    if (clearFirst) this.typeText('N\n')
    for (const line of lines) this.typeText(line + '\n')
    return errors
  }

  /** Start of the BASIC program: registers 06h/07h of the interpreter (E000h after reset). */
  get programStart(): number {
    const r = this.machine.cpu.regs
    const a = (r[6] << 8) | r[7]
    return a >= 0x8000 ? a : 0xe000
  }

  /** The BASIC program in RAM as a listing (null if none). */
  readProgram(): string | null {
    return programToText((a) => this.machine.peek(a), this.programStart)
  }

  /**
   * Bytes free for a BASIC program at E000h. With up to 8 KByte the RAM is mirrored over
   * E000-FFFF, so the OS area (FD00h) and the picture (FE00h) take the top 768 bytes of it.
   */
  get programSpace(): number {
    const size = this.machine.ramSize
    if (this.profile.id !== '2k') return 0xf400 - this.programStart // ES: OS RAM from F400h/F500h
    return size <= 0x2000 ? size - 0x300 : 0x1d00
  }

  /**
   * Switch to 8 KByte RAM (power cycle) if a program of `bytes` does not fit, or the program
   * needs `minRam` (e.g. machine code above it). Returns true if switched.
   */
  ensureSpace(bytes: number, minRam = 0): boolean {
    if (this.profile.id !== '2k' || this.machine.ramSize >= 0x2000) return false
    if (bytes <= this.programSpace && minRam <= this.machine.ramSize) return false
    this.setRamSize(0x2000)
    this.machine.runSeconds(1) // let the OS come up before anything is typed or loaded
    return true
  }

  /** Put a listing straight into RAM, as LOAD from tape would. */
  loadListing(listing: string, minRam?: RamSize): { bytes: number; errors: string[]; switchedRam: boolean } {
    const { bytes, errors } = listingToBytes(listing)
    this.loads++
    this.program = null
    const switchedRam = this.ensureSpace(bytes.length, minRam)
    this.player.clear()
    const start = this.programStart
    bytes.forEach((b, i) => this.machine.poke(start + i, b))
    this.notify()
    return { bytes: bytes.length, errors, switchedRam }
  }

  /**
   * RESET, then put a memory image into RAM, as LOAD from tape would. If the RAM does not reach
   * down to its address (e.g. 8000h needs 32 KByte), switch to the smallest size that does (power cycle).
   */
  loadImage(img: ProgramImage): { switchedRam: RamSize | null; fits: boolean } {
    this.loads++
    this.program = img.name
    let switchedRam: RamSize | null = null
    // RAM down to the load address, and to any buffer the program uses below it. 2K: RAM up to 8 KByte
    // is mirrored over E000h-FFFFh, so what counts is whether the program fits below the OS area.
    const low = Math.min(img.addr, img.usesFrom ?? img.addr)
    const needed =
      this.profile.id === '2k'
        ? img.addr === BASIC_START && img.bytes.length > this.programSpace && this.machine.ramSize < 0x2000
          ? (0x2000 as RamSize)
          : undefined
        : this.profile.ramSizes.find((s) => 0x10000 - s <= low)
    if (needed && this.machine.ramSize < needed) {
      this.setRamSize(needed)
      switchedRam = needed
    } else this.reset() // back to the EDI, whatever runs now (RAM stays)
    this.machine.runSeconds(1) // let the OS come up before anything is loaded or typed
    this.player.clear()
    img.bytes.forEach((b, i) => this.machine.poke(img.addr + i, b))
    this.notify()
    const ramFrom = 0x10000 - Math.max(this.machine.ramSize, 0x2000) // small RAM is mirrored over E000-FFFF
    return { switchedRam, fits: img.addr >= ramFrom && img.addr + img.bytes.length <= 0x10000 }
  }

  /** Start a loaded image from the EDI: R (RUN) for BASIC, otherwise MON (M) and J<start>. */
  /** RUN a BASIC image; machine code via the ES monitor (M, J). The 2K OS has no monitor: false. */
  startImage(img: ProgramImage): boolean {
    const keyword = this.profile.editor === 'keyword'
    if (img.kind === 'basic') {
      if (keyword) this.tap(...this.keys.tapsForCode(0x2b)) // 2K: + = RUN
      else this.typeText('R\n')
    } else if (keyword) return false
    else this.typeText(`M\nJ${hex4(img.start)}\n`)
    return true
  }

  /** Auto-typing a listing or command (keys pressed by hand don't count). */
  get typing(): boolean {
    return this.player.typing > 0
  }

  // ---- main loop ----------------------------------------------------------------

  /** Advance by `dtMs` of real time (call from requestAnimationFrame). */
  tick(dtMs: number): void {
    if (this.paused) return
    const dt = Math.min(dtMs, 50) / 1000
    const m = this.machine
    const startCycle = m.cpu.totalCycles
    const wallStart = performance.now()

    // speed up only for auto-typed listings, not for a single key (games keep their pace)
    const autoTyping = this.player.typing > 2
    const fast = this.speed === 0 || autoTyping
    if (fast) {
      // as fast as possible within ~70% of the frame, typing capped at TYPING_SPEEDUP
      const budgetMs = Math.max(4, dtMs * 0.7)
      const cap = this.speed === 0 ? Infinity : dt * Math.max(this.speed, TYPING_SPEEDUP) * CPU_HZ
      while (performance.now() - wallStart < budgetMs && m.cpu.totalCycles - startCycle < cap) {
        this.slice()
        if (this.speed !== 0 && this.player.typing <= 2) break
      }
    } else {
      const target = startCycle + dt * this.speed * CPU_HZ
      while (m.cpu.totalCycles < target) this.slice()
    }

    const ran = m.cpu.totalCycles - startCycle
    this.actualSpeed = this.actualSpeed * 0.9 + (ran / CPU_HZ / dt) * 0.1

    // sound only makes sense at real speed
    const edges = m.speakerEdges
    if (!fast && this.speed === 1) this.beeper.render(edges, this.speakerLevel, startCycle, m.cpu.totalCycles)
    this.speakerLevel = m.speaker
    edges.length = 0

    this.notify()
  }

  private slice(): void {
    this.player.update()
    this.machine.cpu.run(SLICE * CPU_HZ)
    this.deck.update()
  }
}
