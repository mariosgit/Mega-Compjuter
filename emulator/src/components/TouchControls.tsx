import { useRef, useState, type PointerEvent as ReactPointerEvent } from 'react'
import type { SystemId } from '../emu/systems'
import { PAD_LABELS, padKeyLabel, type PadButton, type PadMap } from '../gamepad'

type Press = (b: PadButton, down: boolean) => void

const buzz = () => navigator.vibrate?.(8)

/**
 * On-screen gamepad for touch screens (tablets, phones), in the manner of RetroArch's overlays: a D-pad
 * on the left, the buttons the game uses on the right. They press the same buttons as a real gamepad.
 */
export function TouchControls({ map, system, press }: { map: PadMap; system: SystemId; press: Press }) {
  const [down, setDown] = useState<ReadonlySet<PadButton>>(new Set())
  const set: Press = (b, on) => {
    press(b, on)
    setDown((old) => {
      const next = new Set(old)
      if (on) next.add(b)
      else next.delete(b)
      return next
    })
    if (on) buzz()
  }
  const btn = (b: PadButton, cls = '') =>
    map[b] || b === 'a' || b === 'b' || b === 'start' ? (
      <TouchButton key={b} b={b} cls={cls} keyLabel={b === 'start' ? 'games' : map[b] ? padKeyLabel(map[b]!, system) : ''} on={down.has(b)} set={set} />
    ) : (
      <span key={b} className={`touch-gap ${cls}`} />
    )
  const shoulders = (bs: PadButton[]) => (bs.some((b) => map[b]) ? <div className="touch-shoulders">{bs.map((b) => btn(b))}</div> : null)

  return (
    <>
      <div className="touch-left" aria-label="Touch D-pad">
        {shoulders(['lt', 'lb'])}
        <DPad map={map} system={system} down={down} set={set} />
        <div className="touch-small">{btn('select', 'touch-pill')}</div>
      </div>
      <div className="touch-right" aria-label="Touch buttons">
        {shoulders(['rb', 'rt'])}
        <div className="touch-face">
          {btn('y', 'tf-n')}
          {btn('x', 'tf-w')}
          {btn('b', 'tf-e')}
          {btn('a', 'tf-s')}
        </div>
        <div className="touch-small">{btn('start', 'touch-pill')}</div>
      </div>
    </>
  )
}

function TouchButton({ b, cls, keyLabel, on, set }: { b: PadButton; cls: string; keyLabel: string; on: boolean; set: Press }) {
  const start = (e: ReactPointerEvent) => {
    e.preventDefault()
    e.currentTarget.setPointerCapture(e.pointerId)
    set(b, true)
  }
  const end = () => set(b, false)
  return (
    <button
      type="button"
      className={`touch-btn ${cls}${on ? ' touch-on' : ''}`}
      aria-label={`${PAD_LABELS[b]}${keyLabel ? `: ${keyLabel}` : ''}`}
      onPointerDown={start}
      onPointerUp={end}
      onPointerCancel={end}
      onContextMenu={(e) => e.preventDefault()}
    >
      <b>{PAD_LABELS[b]}</b>
      {keyLabel && <span>{keyLabel}</span>}
    </button>
  )
}

const DIRS = ['up', 'down', 'left', 'right'] as const
type Dir = (typeof DIRS)[number]

/** One finger on the cross: the direction follows it while it slides (one direction at a time, like the keys). */
function DPad({ map, system, down, set }: { map: PadMap; system: SystemId; down: ReadonlySet<PadButton>; set: Press }) {
  const fingers = useRef(new Map<number, Dir | null>())
  const dirAt = (e: ReactPointerEvent<HTMLDivElement>): Dir | null => {
    const r = e.currentTarget.getBoundingClientRect()
    const dx = e.clientX - (r.left + r.width / 2)
    const dy = e.clientY - (r.top + r.height / 2)
    if (Math.hypot(dx, dy) < r.width * 0.12) return null // the middle: nothing
    return Math.abs(dx) > Math.abs(dy) ? (dx < 0 ? 'left' : 'right') : dy < 0 ? 'up' : 'down'
  }
  const move = (e: ReactPointerEvent<HTMLDivElement>) => {
    if (!fingers.current.has(e.pointerId)) return
    const was = fingers.current.get(e.pointerId) ?? null
    const now = dirAt(e)
    if (now === was) return
    if (was) set(was, false)
    if (now) set(now, true)
    fingers.current.set(e.pointerId, now)
  }
  const lift = (e: ReactPointerEvent<HTMLDivElement>) => {
    const was = fingers.current.get(e.pointerId)
    if (was) set(was, false)
    fingers.current.delete(e.pointerId)
  }
  const label = (d: Dir) => (map[d] ? padKeyLabel(map[d]!, system) : '')
  return (
    <div
      className="touch-dpad"
      role="group"
      aria-label={`D-pad: ${DIRS.map((d) => `${d} ${label(d)}`).join(', ')}`}
      onPointerDown={(e) => {
        e.preventDefault()
        e.currentTarget.setPointerCapture(e.pointerId)
        fingers.current.set(e.pointerId, null)
        move(e)
      }}
      onPointerMove={move}
      onPointerUp={lift}
      onPointerCancel={lift}
      onContextMenu={(e) => e.preventDefault()}
    >
      {DIRS.map((d) => (
        <span key={d} className={`dp dp-${d}${down.has(d) ? ' touch-on' : ''}`}>
          {map[d] && map[d] !== d ? label(d) : { up: '▲', down: '▼', left: '◀', right: '▶' }[d]}
        </span>
      ))}
      <span className="dp dp-mid" />
    </div>
  )
}
