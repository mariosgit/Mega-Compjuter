import { useEffect } from 'react'
import type { Emulator, Speed } from '../emu/runner'
import type { RamSize } from '../emu/systems'
import type { VideoMode } from '../emu/video6k'
import { useEmuRefresh, useStoredState } from '../hooks'

const VIDEO_MODES: { v: VideoMode; label: string; title: string }[] = [
  {
    v: 'steady',
    label: 'Steady players',
    title: 'An erased player stays on the TV until the game draws it again: no blinking. Everything else as in Original, same speed.',
  },
  {
    v: 'original',
    label: 'Original',
    title: 'As on a real TV: one picture per 50 Hz frame. The ROM players are erased and redrawn in software, so they blink.',
  },
]

const SPEEDS: { v: Speed; label: string }[] = [
  { v: 1, label: '1×' },
  { v: 2, label: '2×' },
  { v: 4, label: '4×' },
  { v: 0, label: 'Max' },
]

/** Power, RESET, speed, memory size and sound. */
export function MachinePanel({ emu }: { emu: Emulator }) {
  useEmuRefresh(emu, 4)
  const m = emu.machine
  const [videoMode, setVideoMode] = useStoredState<VideoMode>('jute-tiny.videoMode', 'steady')
  useEffect(() => {
    m.video6k?.setMode(videoMode)
  }, [m, videoMode])

  return (
    <section className="panel" aria-labelledby="machine-h">
      <h2 id="machine-h">Machine</h2>
      <div className="row">
        <button type="button" className="btn" onClick={() => emu.reset()} title="RESET key: pulls /RESET (pin 6) low. The BASIC program stays in RAM.">
          RESET
        </button>
        <button type="button" className="btn" onClick={() => emu.powerOn()} title="Switch off and on: RAM is cleared.">
          Power cycle
        </button>
        <button type="button" className="btn" onClick={() => { emu.paused = !emu.paused; emu.notify() }} aria-pressed={emu.paused}>
          {emu.paused ? 'Resume' : 'Pause'}
        </button>
      </div>

      <div className="field">
        <span className="field-label" id="speed-l">Speed</span>
        <div className="segmented" role="radiogroup" aria-labelledby="speed-l">
          {SPEEDS.map((s) => (
            <button
              type="button"
              key={s.v}
              role="radio"
              aria-checked={emu.speed === s.v}
              className={emu.speed === s.v ? 'on' : ''}
              onClick={() => { emu.speed = s.v; emu.notify() }}
            >
              {s.label}
            </button>
          ))}
        </div>
        <span className="field-value">{emu.paused ? 'paused' : `${emu.actualSpeed.toFixed(1)}× real`}</span>
      </div>

      {m.video6k && (
        <div className="field">
          <span className="field-label" id="video-l">Display</span>
          <div className="segmented" role="radiogroup" aria-labelledby="video-l">
            {VIDEO_MODES.map((o) => (
              <button
                type="button"
                key={o.v}
                role="radio"
                aria-checked={videoMode === o.v}
                className={videoMode === o.v ? 'on' : ''}
                title={o.title}
                onClick={() => setVideoMode(o.v)}
              >
                {o.label}
              </button>
            ))}
          </div>
        </div>
      )}

      <div className="field">
        <label className="field-label" htmlFor="ram">RAM</label>
        <select id="ram" value={m.ramSize} onChange={(e) => emu.setRamSize(Number(e.target.value) as RamSize)}>
          {emu.profile.ramSizes.map((s) => (
            <option key={s} value={s}>
              {s / 1024} KByte {s === 1024 ? '(minimum, 2× U214)' : `at ${(0x10000 - Math.max(s, 8192)).toString(16).toUpperCase()}h`}
            </option>
          ))}
        </select>
      </div>

      <div className="field">
        <label className="check">
          <input
            id="sound"
            type="checkbox"
            checked={emu.beeper.enabled}
            onChange={(e) => {
              emu.beeper.enabled = e.target.checked
              if (e.target.checked) emu.beeper.resume()
              emu.notify()
            }}
          />
          Sound (P36, 1× only)
        </label>
      </div>

      <dl className="facts">
        <div><dt>CPU</dt><dd>UB 8830 D, 8 MHz crystal</dd></div>
        <div><dt>OS</dt><dd>{emu.profile.name}, {emu.profile.author} {emu.profile.year} ({m.os.length / 1024} KByte EPROM)</dd></div>
        <div><dt>Picture</dt><dd>{m.width} × {m.height}{m.video6k ? ', 16 colours' : ''}, {m.screenOn ? 'on' : 'off (OS busy)'}</dd></div>
        <div><dt>Run time</dt><dd>{(m.cpu.totalCycles / 4e6).toFixed(1)} s</dd></div>
      </dl>
    </section>
  )
}
