// Gamepads (browser Gamepad API, "standard" layout as on Android handhelds and Xbox-style pads)
// mapped to JU+TE keys.
import type { Keys, SpecialKey, Tap } from './emu/keyboard'
import type { SystemId } from './emu/systems'

export type PadButton =
  | 'a' | 'b' | 'x' | 'y' | 'lb' | 'rb' | 'lt' | 'rt' | 'select' | 'start' | 'up' | 'down' | 'left' | 'right'

/** A JU+TE key: an arrow, RET, ESC, SPACE or one character (letter or digit). */
export type PadKey = 'enter' | 'esc' | 'space' | 'left' | 'right' | 'up' | 'down' | (string & {})

export type PadMap = Partial<Record<PadButton, PadKey>>

/** Button numbers of the standard layout (https://w3c.github.io/gamepad/#remapping). */
const STANDARD: [PadButton, number][] = [
  ['a', 0], ['b', 1], ['x', 2], ['y', 3], ['lb', 4], ['rb', 5], ['lt', 6], ['rt', 7],
  ['select', 8], ['start', 9], ['up', 12], ['down', 13], ['left', 14], ['right', 15],
]

/** Order for the legend. */
export const PAD_BUTTONS: PadButton[] = ['up', 'down', 'left', 'right', 'a', 'b', 'x', 'y', 'lb', 'rb', 'lt', 'rt', 'select']

export const PAD_LABELS: Record<PadButton, string> = {
  a: 'A', b: 'B', x: 'X', y: 'Y', lb: 'L1', rb: 'R1', lt: 'L2', rt: 'R2',
  select: 'Select', start: 'Start', up: '✚↑', down: '✚↓', left: '✚←', right: '✚→',
}

/** Buttons held on all connected pads; the left stick and a hat switch count as the D-pad. */
export function readPads(): Set<PadButton> {
  const on = new Set<PadButton>()
  const pads = typeof navigator !== 'undefined' && navigator.getGamepads ? navigator.getGamepads() : []
  for (const p of pads) {
    if (!p || !p.connected) continue
    for (const [name, i] of STANDARD) {
      const b = p.buttons[i]
      if (b && (b.pressed || b.value > 0.5)) on.add(name)
    }
    const stick = (x: number, y: number) => {
      if (x < -0.5) on.add('left')
      if (x > 0.5) on.add('right')
      if (y < -0.5) on.add('up')
      if (y > 0.5) on.add('down')
    }
    stick(p.axes[0] ?? 0, p.axes[1] ?? 0)
    // pads without the standard layout often report the D-pad as axes 6/7
    if (p.mapping !== 'standard' && p.axes.length >= 8) stick(p.axes[6], p.axes[7])
  }
  return on
}

export function anyPadConnected(): boolean {
  const pads = typeof navigator !== 'undefined' && navigator.getGamepads ? navigator.getGamepads() : []
  return [...pads].some((p) => p?.connected)
}

/** A touch screen (tablet, phone, handheld): there the on-screen buttons are shown in gamepad mode. */
export function touchScreen(): boolean {
  if (typeof navigator === 'undefined') return false
  return navigator.maxTouchPoints > 0 || (typeof matchMedia === 'function' && matchMedia('(any-pointer: coarse)').matches)
}

/** The keys for all games: arrows, A = RET, B = fire (↑), Select = end (ES: ESC, 2K games: X). */
export function padMapFor(system: SystemId, game?: PadMap): PadMap {
  return {
    up: 'up', down: 'down', left: 'left', right: 'right',
    a: 'enter', b: 'up',
    select: system === '2k' ? 'X' : 'esc',
    ...game,
  }
}

export function padTaps(keys: Keys, k: PadKey): Tap[] {
  switch (k) {
    case 'esc': return keys.tapsForCode(0x0e) // ES 4.0/2.3: ESC (code 14, "end" in the games)
    case 'space': return keys.tapsForChar(' ')
    case 'enter': case 'left': case 'right': case 'up': case 'down': return keys.special(k as SpecialKey)
    default: return keys.tapsForChar(k)
  }
}

export function padKeyLabel(k: PadKey, system: SystemId): string {
  const names: Record<string, string> = { enter: system === '2k' ? 'ENTER' : 'RET', esc: 'ESC', space: 'SPACE', left: '←', right: '→', up: '↑', down: '↓' }
  return names[k] ?? k
}

/**
 * Turns button states into held keys: the last button pressed wins (the JU+TE reads one key at a time),
 * and when it is let go, the one still held below it comes back.
 */
export class PadKeys {
  private held: PadButton[] = []
  private current: PadButton | null = null
  private release: (() => void) | null = null

  constructor(private hold: (b: PadButton) => (() => void) | null) {}

  update(on: Set<PadButton>, mapped: (b: PadButton) => boolean): void {
    this.held = this.held.filter((b) => on.has(b))
    for (const b of on) if (mapped(b) && !this.held.includes(b)) this.held.push(b)
    const top = this.held[this.held.length - 1] ?? null
    if (top === this.current) return
    this.release?.()
    this.release = null
    this.current = top
    if (top) this.release = this.hold(top)
  }

  releaseAll(): void {
    this.held = []
    this.current = null
    this.release?.()
    this.release = null
  }
}
