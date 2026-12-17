import { useEffect, useRef, useState } from 'react'
import type { Emulator } from '../emu/runner'
import { SYSTEMS, type SystemId } from '../emu/systems'
import {
  PAD_BUTTONS,
  PAD_LABELS,
  PadKeys,
  anyPadConnected,
  padKeyLabel,
  padMapFor,
  padTaps,
  readPads,
  touchScreen,
  type PadButton,
  type PadMap,
} from '../gamepad'
import { SOFTWARE, type SoftwareEntry } from '../software'
import { useEmuRefresh, useStoredState } from '../hooks'
import { Screen } from './Screen'
import { Keyboard } from './Keyboard'
import { TouchControls } from './TouchControls'

/** Systems in the game list, the colour games first. */
const GAME_SYSTEMS: SystemId[] = ['es40', '2k']

type Item = { kind: 'game'; system: SystemId; entry: SoftwareEntry } | { kind: 'exit' }

const ITEMS: Item[] = [
  ...GAME_SYSTEMS.flatMap((system) => (SOFTWARE[system] ?? []).map((entry): Item => ({ kind: 'game', system, entry }))),
  { kind: 'exit' },
]

/** Hold a menu direction: first step at once, then repeat. */
const REPEAT_FIRST = 380
const REPEAT_NEXT = 110

export function requestFullscreen(): void {
  const el = document.documentElement
  if (!document.fullscreenElement && el.requestFullscreen) el.requestFullscreen().catch(() => {})
}

/**
 * Just the TV, played with a gamepad. The D-pad and the buttons are JU+TE keys (per game, see
 * software.ts), Start opens the list of games, from which one press loads and starts one.
 */
export function GamepadMode({
  emu,
  onPlay,
  onExit,
}: {
  emu: Emulator
  onPlay: (system: SystemId, entry: SoftwareEntry) => void
  onExit: () => void
}) {
  useEmuRefresh(emu, 2)
  const sys = emu.profile.id
  const game = (SOFTWARE[sys] ?? []).find((e) => e.name === emu.program) ?? null
  const map = padMapFor(sys, game?.pad)
  const [menu, setMenu] = useState(false)
  const [sel, setSel] = useState(0)
  const [keys, setKeys] = useState(false)
  const [full, setFull] = useState(() => !!document.fullscreenElement)
  // touch buttons: shown on touch screens until a real gamepad is used, unless switched on or off by hand
  const [padSeen, setPadSeen] = useState(() => anyPadConnected() || !touchScreen())
  const [touchChoice, setTouchChoice] = useStoredState<boolean | null>('jute-tiny.touchControls', null)
  const touchOn = touchChoice ?? !padSeen
  const showTouch = touchOn && !keys
  const touch = useRef(new Set<PadButton>())
  useEffect(() => {
    if (!showTouch) touch.current.clear()
  }, [showTouch])
  const dialog = useRef<HTMLDialogElement>(null)
  const pressedOn = useRef<EventTarget | null>(null)
  const itemRefs = useRef<(HTMLButtonElement | null)[]>([])

  // the polling loop reads these without restarting
  const live = useRef({ map, menu, sel, onPlay, onExit })
  live.current = { map, menu, sel, onPlay, onExit }

  const openMenu = () => {
    const i = ITEMS.findIndex((it) => it.kind === 'game' && it.system === sys && it.entry.name === emu.program)
    setSel(Math.max(0, i))
    setMenu(true)
  }
  const choose = (i: number) => {
    const it = ITEMS[i]
    setMenu(false)
    if (it.kind === 'exit') onExit()
    else onPlay(it.system, it.entry)
  }
  const chooseRef = useRef(choose)
  chooseRef.current = choose
  const openRef = useRef(openMenu)
  openRef.current = openMenu

  useEffect(() => {
    const onFs = () => setFull(!!document.fullscreenElement)
    document.addEventListener('fullscreenchange', onFs)
    return () => document.removeEventListener('fullscreenchange', onFs)
  }, [])

  // the menu is a modal dialog (keys from the PC keyboard don't reach the machine meanwhile)
  useEffect(() => {
    const d = dialog.current
    if (!d) return
    if (menu && !d.open) {
      pressedOn.current = null
      d.showModal()
    }
    if (!menu && d.open) d.close()
  }, [menu])
  useEffect(() => {
    if (!menu) return
    const b = itemRefs.current[sel]
    b?.focus({ preventScroll: true })
    b?.scrollIntoView({ block: 'nearest' })
  }, [menu, sel])

  // Esc leaves gamepad mode (in full screen the browser takes the first Esc itself)
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape' && !live.current.menu) live.current.onExit()
    }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [])

  // gamepad -> keys, or -> menu
  useEffect(() => {
    const pad = new PadKeys((b) => {
      const k = live.current.map[b]
      if (!k) return null
      const taps = padTaps(emu.keys, k)
      return taps.length ? emu.hold(taps) : null
    })
    // buttons still held from before (Start that opened this view, A that picked a game) count only
    // once they have been let go
    let blocked = new Set([...readPads(), ...touch.current])
    let seen = false
    let wasMenu = live.current.menu
    let prev = new Set<PadButton>()
    let repeatAt = 0
    let raf = 0
    const loop = (now: number) => {
      const real = readPads()
      if (real.size && !seen) {
        seen = true
        setPadSeen(true)
      }
      const raw = new Set([...real, ...touch.current])
      const { menu, map } = live.current
      if (menu !== wasMenu) {
        blocked = new Set(raw)
        wasMenu = menu
      }
      for (const b of blocked) if (!raw.has(b)) blocked.delete(b)
      const on = new Set([...raw].filter((b) => !blocked.has(b)))
      const pressed = (b: PadButton) => on.has(b) && !prev.has(b)
      if (on.size && !prev.size) emu.beeper.resume()
      if (menu) {
        pad.releaseAll()
        const dir = on.has('up') ? -1 : on.has('down') ? 1 : 0
        const first = pressed('up') || pressed('down')
        if (dir && (first || now >= repeatAt)) {
          repeatAt = now + (first ? REPEAT_FIRST : REPEAT_NEXT)
          setSel((s) => Math.min(ITEMS.length - 1, Math.max(0, s + dir)))
        }
        if (pressed('a')) chooseRef.current(live.current.sel)
        else if (pressed('b') || pressed('start')) setMenu(false)
      } else if (pressed('start')) {
        pad.releaseAll()
        openRef.current()
      } else {
        pad.update(on, (b) => b !== 'start' && !!map[b])
      }
      prev = on
      raf = requestAnimationFrame(loop)
    }
    raf = requestAnimationFrame(loop)
    return () => {
      cancelAnimationFrame(raf)
      pad.releaseAll()
    }
  }, [emu])

  return (
    <div className="padmode" role="region" aria-label="Gamepad mode">
      <header className="pad-bar">
        <div className="pad-title">
          <b>{game?.name ?? 'JU+TE Tiny'}</b>
          <span>{SYSTEMS[sys].name}</span>
        </div>
        <div className="pad-actions">
          <button type="button" className="btn btn-small" onClick={openMenu}>
            Games <kbd>Start</kbd>
          </button>
          <button type="button" className="btn btn-small" aria-pressed={touchOn} onClick={() => setTouchChoice(!touchOn)} title="On-screen gamepad for touch screens">
            Touch
          </button>
          <button type="button" className="btn btn-small" aria-pressed={keys} onClick={() => setKeys(!keys)}>
            Keyboard
          </button>
          {!full && (
            <button type="button" className="btn btn-small" onClick={requestFullscreen} title="Full screen">
              ⛶ Full screen
            </button>
          )}
          <button type="button" className="btn btn-small" onClick={onExit} title="Back to the page (Esc)">
            ✕ Exit
          </button>
        </div>
      </header>

      <div className={`pad-main${showTouch ? ' with-touch' : ''}`}>
        <div className="pad-tv">
          <Screen emu={emu} />
        </div>
        {showTouch && (
          <TouchControls
            map={map}
            system={sys}
            press={(b, down) => {
              emu.beeper.resume() // a touch is a user gesture: sound may start now (iOS)
              if (down) touch.current.add(b)
              else touch.current.delete(b)
            }}
          />
        )}
        {keys && (
          <div className="pad-keys">
            <Keyboard emu={emu} />
          </div>
        )}
      </div>
      <Legend map={map} system={sys} />

      <dialog
        ref={dialog}
        className="pad-menu"
        aria-labelledby="pad-menu-h"
        onClose={() => setMenu(false)}
        // only clicks pressed inside the menu count: the finger that opened it with the touch Start
        // button lifts off over the menu (a game, or the backdrop) and must not pick or close anything
        onPointerDown={(e) => {
          pressedOn.current = e.target
        }}
        onClickCapture={(e) => {
          if (e.detail !== 0 && !pressedOn.current) {
            e.preventDefault()
            e.stopPropagation()
          }
        }}
        onClick={(e) => {
          if (e.target === dialog.current && pressedOn.current === dialog.current) setMenu(false)
          pressedOn.current = null
        }}
        onKeyDown={(e) => {
          if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
            e.preventDefault()
            setSel((s) => Math.min(ITEMS.length - 1, Math.max(0, s + (e.key === 'ArrowDown' ? 1 : -1))))
          }
        }}
      >
        <h2 id="pad-menu-h">Games</h2>
        <p className="pad-menu-hint">
          <kbd>✚</kbd> choose · <kbd>A</kbd> play · <kbd>B</kbd> back
        </p>
        <div className="pad-menu-list" role="listbox" aria-labelledby="pad-menu-h">
          {ITEMS.map((it, i) => {
            const head = it.kind === 'game' && (i === 0 || (ITEMS[i - 1].kind === 'game' && (ITEMS[i - 1] as { system: SystemId }).system !== it.system))
            return (
              <div key={it.kind === 'game' ? `${it.system}/${it.entry.file}` : 'exit'}>
                {head && it.kind === 'game' && <h3>{SYSTEMS[it.system].name}</h3>}
                <button
                  type="button"
                  role="option"
                  aria-selected={i === sel}
                  ref={(el) => {
                    itemRefs.current[i] = el
                  }}
                  className={`pad-item${i === sel ? ' pad-item-on' : ''}${it.kind === 'exit' ? ' pad-item-exit' : ''}`}
                  onClick={() => choose(i)}
                  onFocus={() => setSel(i)}
                >
                  {it.kind === 'game' ? (
                    <>
                      <b>{it.entry.name}</b>
                      <span>{it.entry.note}</span>
                    </>
                  ) : (
                    <b>Back to the page</b>
                  )}
                </button>
              </div>
            )
          })}
        </div>
      </dialog>
    </div>
  )
}

/** Which buttons press which JU+TE key, for the game running now (buttons dark, keys as key caps). */
function Legend({ map, system }: { map: PadMap; system: SystemId }) {
  const dirs = ['up', 'down', 'left', 'right'] as const
  const arrows = dirs.every((b) => map[b] === b)
  const groups = new Map<string, string[]>()
  if (arrows) groups.set('← → ↑ ↓', ['✚'])
  for (const b of PAD_BUTTONS) {
    const k = map[b]
    if (!k || (arrows && (dirs as readonly string[]).includes(b))) continue
    const key = padKeyLabel(k, system)
    groups.set(key, [...(groups.get(key) ?? []), PAD_LABELS[b]])
  }
  return (
    <p className="pad-legend" aria-label="Gamepad buttons and the keys they press">
      {[...groups].map(([key, buttons]) => (
        <span key={key}>
          {buttons.map((b) => (
            <kbd key={b}>{b}</kbd>
          ))}{' '}
          <span className="pad-cap">{key}</span>
        </span>
      ))}
      <span>
        <kbd>Start</kbd> games
      </span>
    </p>
  )
}
