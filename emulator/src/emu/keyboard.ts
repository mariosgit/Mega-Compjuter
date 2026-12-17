/**
 * JU+TE keyboard: a 4 x 15 contact matrix. The OS writes the column number to the
 * low address lines (A0-A3 -> 74154 decoder) and reads the rows S0-S3 on D4-D7 at
 * 6000h-7FFFh. The OS translates (column,row) into a code with the table at
 * 0F00h-0F3Fh of the EPROM (row-major, 16 entries per row), so the key layout is
 * taken from the ROM itself.
 *
 * SHIFT (code 15h) is a prefix key: the OS remembers it and applies it to the next
 * key, so a shifted character is typed as two taps.
 */
import type { JuTe } from './jtc'
import type { SystemProfile } from './systems'
import { CPU_HZ } from './ub8830'

export interface KeyPos {
  col: number
  row: number
}

export const KEY_TABLE_ADDR = 0x0f00
/** After ENTER the editor sorts the line into the program; keys typed meanwhile get lost. */
export const ENTER_PAUSE = 0.3

export const CODE_SHIFT = 0x15
export const CODE_ENTER = 0x0d
export const CODE_CLR = 0x08
export const CODE_SPACE = 0x20
export const CODE_LEFT = 0x0b
export const CODE_DOWN = 0x0a

/** Read the 4x16 key table from the OS ROM: code -> matrix position. */
export function readKeyTable(peek: (a: number) => number): Map<number, KeyPos> {
  const map = new Map<number, KeyPos>()
  for (let row = 0; row < 4; row++) {
    for (let col = 1; col < 16; col++) {
      const code = peek(KEY_TABLE_ADDR + row * 16 + col)
      if (code && !map.has(code)) map.set(code, { col, row })
    }
  }
  return map
}

/** A tap = keys held together for a moment, then released. */
export interface Tap {
  keys: KeyPos[]
  /** Optional label for UIs. */
  label?: string
  /** Extra pause after release, in seconds (e.g. the editor sorting in a line after ENTER). */
  pause?: number
  /** Held key (PC keyboard, mouse): stays down past the hold time until released. */
  hold?: { released: boolean }
  /** Pressed by a person right now (not auto-typed text): doesn't count as typing. */
  live?: boolean
}

/**
 * Plays taps into the keyboard matrix in emulated time. Hold and gap are long
 * enough for the OS's scan, debounce and key-click beep (the OS beeps for ~80 ms
 * after each key and misses keys pressed meanwhile).
 */
export class KeyPlayer {
  private queue: Tap[] = []
  private current: Tap | null = null
  /** Holds not yet released: a new key releases them (the last key pressed wins). */
  private holds: { released: boolean }[] = []
  private phase: 'idle' | 'down' | 'up' = 'idle'
  private until = 0
  /** Measured: ~0.22 s per keystroke is reliable; shorter taps get lost now and then. */
  holdSeconds = 0.1
  gapSeconds = 0.12
  private currentPause = 0

  constructor(private readonly machine: JuTe) {}

  get pending(): number {
    return this.queue.length + (this.phase === 'idle' ? 0 : 1)
  }

  /** Auto-typed taps still to come (keys a person holds don't count). */
  get typing(): number {
    return this.queue.filter((t) => !t.live).length + (this.phase === 'down' && !this.current?.live ? 1 : 0)
  }

  push(...taps: Tap[]): void {
    this.queue.push(...taps)
  }

  /**
   * Press keys like a finger does: the last tap stays down (at least the hold time) until the
   * returned function releases it. Pressing another key releases this one, so keys never pile up.
   */
  hold(taps: Tap[]): () => void {
    if (!taps.length) return () => {}
    this.releaseAll()
    const h = { released: false }
    this.holds.push(h)
    const live = taps.map((t) => ({ ...t, live: true }))
    live[live.length - 1].hold = h
    this.queue.push(...live)
    return () => {
      h.released = true
      this.holds = this.holds.filter((x) => x !== h)
    }
  }

  releaseAll(): void {
    for (const h of this.holds) h.released = true
    this.holds = []
  }

  clear(): void {
    this.queue = []
    this.current = null
    this.releaseAll()
    this.phase = 'idle'
    this.machine.keyCols.fill(0)
  }

  /** Call regularly (e.g. every few ms of emulated time). */
  update(): void {
    const now = this.machine.cpu.totalCycles
    const cols = this.machine.keyCols
    if (this.phase === 'down' && now >= this.until && !(this.current?.hold && !this.current.hold.released)) {
      this.current = null
      cols.fill(0)
      this.phase = 'up'
      this.until = now + (this.gapSeconds + this.currentPause) * CPU_HZ
    }
    if (this.phase === 'up' && now >= this.until) this.phase = 'idle'
    if (this.phase === 'idle' && this.queue.length) {
      const tap = this.queue.shift()!
      this.current = tap
      this.currentPause = tap.pause ?? 0
      cols.fill(0)
      for (const k of tap.keys) cols[k.col] |= 1 << k.row
      this.phase = 'down'
      this.until = now + this.holdSeconds * CPU_HZ
    }
  }

  /** Run the machine for `seconds`, feeding queued taps on the way. */
  run(seconds: number, slice = 0.005): void {
    const end = this.machine.cpu.totalCycles + seconds * CPU_HZ
    while (this.machine.cpu.totalCycles < end) {
      this.update()
      this.machine.cpu.run(slice * CPU_HZ)
    }
  }
}

/**
 * Character -> taps. Uses the unshifted key table from the ROM and, for the
 * second level, the shift layer of the 2K system (J+T 1987, as in JTCEMU).
 */
const SHIFT_LAYER: Record<string, string> = {
  '!': '1', '"': '2', '#': '3', '$': '4', '%': '5', '&': '6', "'": '7', '(': '8', ')': '9',
  '\\': 'N', ']': 'M', '<': ',', '>': '.', '?': '/',
  '[': 'K', ':': '*', '=': '-',
  '@': 'P', ';': '+', '_': 'O',
}

/** Keys of the PC keyboard that have no character. */
export type SpecialKey = 'enter' | 'off' | 'backspace' | 'left' | 'right' | 'up' | 'down' | 'home' | 'cls' | 'del' | 'ins'

/** What every system's key mapper offers (runner, App, Keyboard). */
export interface Keys {
  /** Code -> matrix position of the unmodified key (base level). */
  readonly table: Map<number, KeyPos>
  tapsForCode(code: number, shifted?: boolean): Tap[]
  tapsForChar(ch: string): Tap[]
  special(key: SpecialKey): Tap[]
}

export class KeyMapper implements Keys {
  readonly table: Map<number, KeyPos>
  readonly shift: KeyPos

  constructor(peek: (a: number) => number) {
    this.table = readKeyTable(peek)
    this.shift = this.table.get(CODE_SHIFT) ?? { col: 1, row: 1 }
  }

  pos(code: number): KeyPos | undefined {
    return this.table.get(code)
  }

  /** Taps for a code (plain key), optionally preceded by SHIFT. */
  tapsForCode(code: number, shifted = false): Tap[] {
    const p = this.table.get(code)
    if (!p) return []
    return shifted ? [{ keys: [this.shift], label: 'SHIFT' }, { keys: [p] }] : [{ keys: [p] }]
  }

  /** Taps to produce a character as typed on a PC keyboard. */
  tapsForChar(ch: string): Tap[] {
    if (ch === '\n' || ch === '\r') return this.tapsForCode(CODE_ENTER).map((t) => ({ ...t, pause: ENTER_PAUSE }))
    const up = ch.toUpperCase()
    const code = up.charCodeAt(0)
    if (this.table.has(code)) return this.tapsForCode(code)
    const base = SHIFT_LAYER[ch]
    if (base) return this.tapsForCode(base.charCodeAt(0), true)
    return []
  }

  special(key: SpecialKey): Tap[] {
    switch (key) {
      case 'enter': return this.tapsForChar('\n')
      case 'off': return this.tapsForCode(CODE_ENTER, true)
      case 'backspace': return this.tapsForCode(CODE_CLR)
      case 'left': return this.tapsForCode(CODE_LEFT)
      case 'right': return this.tapsForCode(CODE_LEFT, true)
      case 'down': return this.tapsForCode(CODE_DOWN)
      case 'up': return this.tapsForCode(CODE_DOWN, true)
      default: return []
    }
  }
}

/**
 * ES 2.3 and ES 4.0: the key tables in the EPROM have one level per shift key, and the shift
 * key is held together with the character key (the keyboard has decoupling diodes for that).
 *
 * ES 2.3: 0F00h normal, 0F40h SHIFT; 4 rows x 16 columns, bottom keyboard row first, so the
 *   table row is the matrix row. SHIFT is column 0 / row 0, CONTROL column 0 / row 1.
 * ES 4.0: rows at 1B22h (4 here), levels of 64 bytes from 1D00h, top row first (matrix row =
 *   rows - 1 - table row). The shift keys SHT1..SHT5 are codes C1h..C5h in the base level, level n
 *   is selected by SHTn. Letters are lower case in the base level; the OS starts with caps
 *   active, so the plain key gives the capital letter.
 */
export class LevelKeyMapper implements Keys {
  readonly table = new Map<number, KeyPos>()
  /** Code -> key and the modifier keys held with it; first (least shifted) level wins. */
  private readonly codes = new Map<number, { pos: KeyPos; mods: KeyPos[] }>()
  /** Modifier keys by name, for the on-screen keyboard. */
  readonly modifiers = new Map<string, KeyPos>()
  /** Codes per level, [level][tableRow][col], for drawing the keyboard. */
  readonly levels: number[][][] = []
  readonly rows: number
  private readonly capsLock: boolean

  constructor(peek: (a: number) => number, readonly kind: 'es23' | 'es40') {
    const levelAddrs: number[] = []
    const levelMods: KeyPos[][] = []
    if (kind === 'es23') {
      this.rows = 4
      const shift = { col: 0, row: 0 }
      this.modifiers.set('SHIFT', shift).set('CTRL', { col: 0, row: 1 })
      levelAddrs.push(0x0f00, 0x0f40)
      levelMods.push([], [shift])
      this.capsLock = false
    } else {
      this.rows = peek(0x1b22) || 4
      levelAddrs.push(0x1d00)
      levelMods.push([])
      for (let n = 1; n <= 5; n++) {
        const pos = this.findInLevel(peek, 0x1d00, 0xc0 + n)
        if (!pos) break
        this.modifiers.set(`SHT${n}`, pos)
        levelAddrs.push(0x1d00 + n * 0x40)
        levelMods.push([pos])
      }
      this.capsLock = true
    }
    levelAddrs.forEach((addr, level) => {
      const grid: number[][] = []
      for (let t = 0; t < this.rows; t++) {
        const line: number[] = []
        for (let col = 0; col < 16; col++) {
          const code = peek(addr + t * 16 + col)
          line.push(code)
          if (code === 0xff || (code >= 0xc1 && code <= 0xc5)) continue
          const pos = { col, row: this.matrixRow(t) }
          if (!this.codes.has(code)) this.codes.set(code, { pos, mods: levelMods[level] })
          if (level === 0 && !this.table.has(code)) this.table.set(code, pos)
        }
        grid.push(line)
      }
      this.levels.push(grid)
    })
  }

  /** Matrix row (bit on D4-D7) of a table row. */
  matrixRow(tableRow: number): number {
    return this.kind === 'es23' ? tableRow : this.rows - 1 - tableRow
  }

  private findInLevel(peek: (a: number) => number, addr: number, code: number): KeyPos | null {
    for (let t = 0; t < this.rows; t++) {
      for (let col = 0; col < 16; col++) if (peek(addr + t * 16 + col) === code) return { col, row: this.matrixRow(t) }
    }
    return null
  }

  /** Taps for a key code (shifted is ignored: the code itself says which level it is on). */
  tapsForCode(code: number): Tap[] {
    const k = this.codes.get(code)
    return k ? [{ keys: [...k.mods, k.pos] }] : []
  }

  tapsForChar(ch: string): Tap[] {
    if (ch === '\n' || ch === '\r') return this.tapsForCode(0x0d).map((t) => ({ ...t, pause: ENTER_PAUSE }))
    let code = ch.charCodeAt(0)
    const isUpper = ch >= 'A' && ch <= 'Z'
    const isLower = ch >= 'a' && ch <= 'z'
    if (this.capsLock && (isUpper || isLower)) code ^= 0x20 // caps active: the plain key gives capitals
    else if (!this.capsLock && isLower) code -= 0x20 // ES 2.3 has capitals only
    return this.tapsForCode(code)
  }

  special(key: SpecialKey): Tap[] {
    const code = { enter: 0x0d, off: -1, backspace: 0x08, left: 0x01, right: 0x02, up: 0x03, down: 0x04, home: 0x05, del: 0x07, ins: 0x09, cls: 0x0c }[key]
    if (key === 'enter') return this.tapsForChar('\n')
    return code >= 0 ? this.tapsForCode(code) : []
  }
}

/** The key mapper for a system. */
export function createKeys(profile: SystemProfile, peek: (a: number) => number): Keys {
  return profile.keyboard === '2k' ? new KeyMapper(peek) : new LevelKeyMapper(peek, profile.keyboard)
}
