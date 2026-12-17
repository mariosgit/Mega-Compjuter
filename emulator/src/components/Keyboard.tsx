import { useState } from 'react'
import type { Emulator } from '../emu/runner'
import { CODE_SHIFT, LevelKeyMapper, type KeyPos } from '../emu/keyboard'
import { KeyboardBadge } from './Badges'

/**
 * On-screen keyboard laid out like the 4-row JU+TE keyboard (Abb. 16, J+T 11/1987):
 * main character, shifted character, BASIC keyword (A cursor) and command (K cursor).
 */
interface KeyDef {
  code: number
  label: string
  shift?: string
  /** keyword entered with this key when the editor shows the A cursor */
  kw?: string
  /** command when the editor shows the K cursor */
  cmd?: string
  wide?: boolean
}

const ROWS: KeyDef[][] = [
  [
    { code: 0x0a, label: '↓', shift: '↑' },
    { code: 0x31, label: '1', shift: '!', kw: 'TRAP⇧' },
    { code: 0x32, label: '2', shift: '"' },
    { code: 0x33, label: '3', shift: '#' },
    { code: 0x34, label: '4', shift: '¤' },
    { code: 0x35, label: '5', shift: '%' },
    { code: 0x36, label: '6', shift: '&' },
    { code: 0x37, label: '7', shift: "'" },
    { code: 0x38, label: '8', shift: '(' },
    { code: 0x39, label: '9', shift: ')' },
    { code: 0x30, label: '0', shift: '␣' },
    { code: 0x08, label: 'CLR', cmd: 'NEW' },
  ],
  [
    { code: 0x0b, label: '←', shift: '→' },
    { code: 0x51, label: 'Q' },
    { code: 0x57, label: 'W', kw: 'WAIT' },
    { code: 0x45, label: 'E', kw: 'END' },
    { code: 0x52, label: 'R', kw: 'RETURN' },
    { code: 0x54, label: 'T', kw: 'STOP' },
    { code: 0x5a, label: 'Z' },
    { code: 0x55, label: 'U' },
    { code: 0x49, label: 'I', kw: 'INPUT' },
    { code: 0x4f, label: 'O', shift: '_', kw: 'PROC', cmd: 'LOAD⇧' },
    { code: 0x50, label: 'P', shift: '@', kw: 'PRINT', cmd: 'SAVE⇧' },
    { code: 0x2b, label: '+', shift: ';', cmd: 'RUN' },
  ],
  [
    { code: CODE_SHIFT, label: 'SHIFT' },
    { code: 0x41, label: 'A' },
    { code: 0x53, label: 'S', kw: 'GOSUB' },
    { code: 0x44, label: 'D' },
    { code: 0x46, label: 'F', kw: 'IF' },
    { code: 0x47, label: 'G', kw: 'GOTO' },
    { code: 0x48, label: 'H', kw: 'PTH' },
    { code: 0x4a, label: 'J' },
    { code: 0x4b, label: 'K', shift: '[' },
    { code: 0x4c, label: 'L', kw: 'LET' },
    { code: 0x2a, label: '*', shift: ':', cmd: 'CONT' },
    { code: 0x2d, label: '−', shift: '=', cmd: 'LIST' },
  ],
  [
    { code: 0x20, label: 'SPACE' },
    { code: 0x59, label: 'Y' },
    { code: 0x58, label: 'X' },
    { code: 0x43, label: 'C', kw: 'CALL' },
    { code: 0x56, label: 'V' },
    { code: 0x42, label: 'B' },
    { code: 0x4e, label: 'N', shift: '\\' },
    { code: 0x4d, label: 'M', shift: ']', kw: 'REM' },
    { code: 0x2c, label: ',', shift: '<', kw: 'THEN' },
    { code: 0x2e, label: '.', shift: '>', kw: 'ELSE⇧' },
    { code: 0x2f, label: '/', shift: '?', kw: 'TOFF' },
    { code: 0x0d, label: 'ENTER', shift: 'OFF' },
  ],
]

export function Keyboard({ emu }: { emu: Emulator }) {
  if (emu.keys instanceof LevelKeyMapper) return <LevelKeyboard emu={emu} keys={emu.keys} />
  return <Keyboard2K emu={emu} />
}

function Keyboard2K({ emu }: { emu: Emulator }) {
  const press = (k: KeyDef, held = false) => {
    emu.beeper.resume()
    const taps = emu.keys.tapsForCode(k.code)
    if (held) holdUntilPointerUp(emu.hold(taps))
    else emu.tap(...taps)
  }
  return (
    <div className="keyboard" role="group" aria-label="JU+TE keyboard">
      {ROWS.map((row, r) => (
        <div className={`kb-row kb-row-${r}`} key={r}>
          {row.map((k) => (
            <button
              type="button"
              key={k.code}
              className={`key${k.label.length > 2 ? ' key-word' : ''}${k.code === CODE_SHIFT ? ' key-shift' : ''}`}
              onPointerDown={(e) => {
                e.preventDefault()
                press(k, true)
              }}
              onKeyDown={(e) => {
                if (e.key === ' ' || e.key === 'Enter') {
                  e.preventDefault()
                  e.stopPropagation()
                  press(k)
                }
              }}
              title={[k.cmd && `K: ${k.cmd}`, k.kw && `A: ${k.kw}`, k.shift && `SHIFT: ${k.shift}`].filter(Boolean).join(' · ')}
            >
              <span className="key-top">
                <span className="key-shift-ch">{k.shift ?? ''}</span>
                {k.cmd && <span className="key-cmd">{k.cmd}</span>}
              </span>
              <span className="key-main">{k.label}</span>
              <span className="key-kw">{k.kw ?? ''}</span>
            </button>
          ))}
        </div>
      ))}
      <KeyboardBadge emu={emu} />
    </div>
  )
}

/** Names of control codes on the ES 2.3 / ES 4.0 keys (manuals' key charts). */
const CODE_NAMES: Record<number, string> = {
  0x01: '←', 0x02: '→', 0x03: '↑', 0x04: '↓', 0x05: 'HOM', 0x06: 'SOL', 0x07: 'DEL', 0x08: 'DBS',
  0x09: 'INS', 0x0a: 'LDE', 0x0b: 'LIN', 0x0c: 'CLS', 0x0d: 'RET', 0x0e: 'ESC', 0x20: 'SPACE',
  // ES 4.0 character set: umlauts and sharp s
  0x1a: 'ä', 0x1b: 'ö', 0x1c: 'ü', 0x1d: 'Ä', 0x1e: 'Ö', 0x1f: 'Ü', 0x7f: 'ß',
}

function codeLabel(code: number): string {
  if (code === 0xff) return ''
  if (code >= 0xc1 && code <= 0xc5) return `SHT${code - 0xc0}`
  if (code >= 0x80 && code <= 0x87) return `F${code - 0x7f}`
  return CODE_NAMES[code] ?? (code > 0x20 && code < 0x7f ? String.fromCharCode(code) : '')
}

/** A key on the picture stays down while the mouse button or finger is (games poll the keys). */
function holdUntilPointerUp(release: () => void) {
  const up = () => {
    release()
    window.removeEventListener('pointerup', up)
    window.removeEventListener('pointercancel', up)
  }
  window.addEventListener('pointerup', up)
  window.addEventListener('pointercancel', up)
}

/**
 * ES 2.3 / ES 4.0 keyboard, drawn from the key tables in the EPROM. Shift keys (SHIFT, CTRL,
 * SHT1-3) latch: click one, then the key; both are held together as on the real keyboard.
 */
function LevelKeyboard({ emu, keys }: { emu: Emulator; keys: LevelKeyMapper }) {
  const [latched, setLatched] = useState<string[]>([])
  const base = keys.levels[0]
  // top keyboard row first: ES 2.3 stores the bottom row first
  const tableRows = keys.kind === 'es23' ? [...base.keys()].reverse() : [...base.keys()]
  const used = (col: number) => keys.levels.some((lv) => lv.some((row) => row[col] !== 0xff)) || [...keys.modifiers.values()].some((p) => p.col === col)
  const cols = Array.from({ length: 16 }, (_, c) => c).filter(used)
  const modAt = (col: number, row: number) => [...keys.modifiers].find(([, p]) => p.col === col && p.row === row)?.[0]

  const press = (pos: KeyPos, held = false) => {
    emu.beeper.resume()
    const mods = latched.map((n) => keys.modifiers.get(n)!).filter(Boolean)
    const tap = { keys: [...mods, pos] }
    if (held) holdUntilPointerUp(emu.hold([tap]))
    else emu.tap(tap)
    setLatched([])
  }

  return (
    <div className="keyboard" role="group" aria-label={`${emu.profile.name} keyboard`}>
      {tableRows.map((t, r) => (
        <div className={`kb-row kb-row-${r}`} key={t} style={{ gridTemplateColumns: `repeat(${cols.length}, minmax(0, 1fr))` }}>
          {cols.map((col) => {
            const row = keys.matrixRow(t)
            const mod = modAt(col, row)
            const code = base[t][col]
            const main = mod ?? codeLabel(code)
            const shifted = keys.levels[1] ? codeLabel(keys.levels[1][t][col]) : ''
            const extra = keys.levels.slice(2).map((lv) => codeLabel(lv[t][col])).filter(Boolean).join(' ')
            if (!main) return <span key={col} className="key-gap" aria-hidden="true" />
            const on = mod ? latched.includes(mod) : false
            return (
              <button
                type="button"
                key={col}
                className={`key${main.length > 2 ? ' key-word' : ''}${mod ? ' key-shift' : ''}${on ? ' key-latched' : ''}`}
                aria-pressed={mod ? on : undefined}
                onPointerDown={(e) => {
                  e.preventDefault()
                  if (mod) setLatched((l) => (l.includes(mod) ? l.filter((x) => x !== mod) : [...l, mod]))
                  else press({ col, row }, true)
                }}
                onKeyDown={(e) => {
                  if (e.key === ' ' || e.key === 'Enter') {
                    e.preventDefault()
                    e.stopPropagation()
                    if (mod) setLatched((l) => (l.includes(mod) ? l.filter((x) => x !== mod) : [...l, mod]))
                    else press({ col, row })
                  }
                }}
                title={[shifted && `SHIFT/SHT1: ${shifted}`, extra && `more: ${extra}`].filter(Boolean).join(' · ') || undefined}
              >
                <span className="key-top">
                  <span className="key-shift-ch">{shifted.toLowerCase() !== main.toLowerCase() ? shifted : ''}</span>
                  <span className="key-extra">{extra}</span>
                </span>
                <span className="key-main">{keys.kind === 'es40' && /^[a-z]$/.test(main) ? main.toUpperCase() : main}</span>
                <span className="key-kw" />
              </button>
            )
          })}
        </div>
      ))}
      <KeyboardBadge emu={emu} />
    </div>
  )
}
