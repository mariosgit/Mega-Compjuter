import { useEffect } from 'react'
import type { Emulator } from '../emu/runner'
import type { Tape } from '../emu/tape'
import { CPU_HZ } from '../emu/ub8830'
import { useEmuRefresh, useStoredState } from '../hooks'

/**
 * Virtual cassette recorder. Every SAVE is recorded automatically; to LOAD, press
 * SHIFT+O on the Tiny, then Play on a tape.
 */
export function TapePanel({ emu }: { emu: Emulator }) {
  useEmuRefresh(emu, 4)
  const [tapes, setTapes] = useStoredState<Tape[]>('jute-tiny.tapes', [])

  useEffect(() => {
    emu.onTapeRecorded = (t) => setTapes((old) => [t, ...old].slice(0, 20))
    return () => {
      emu.onTapeRecorded = null
    }
  }, [emu, setTapes])

  const deck = emu.deck
  // the 2K tone and the ES 2.3/4.0 FSK format are not interchangeable
  const mine = tapes.filter((t) => (t.system ?? '2k') === emu.profile.id)
  const status = deck.isPlaying
    ? `Playing… ${Math.round(deck.progress * 100)} %`
    : deck.isRecording
      ? 'Recording…'
      : 'Stopped'

  /** What is on the tape: noted at SAVE time from the program in RAM. */
  const contents = (t: Tape) => {
    if (t.program === undefined) return 'Contents unknown (recorded before tapes noted them)'
    if (t.program === '') return 'Empty: no program was in memory at SAVE'
    const lines = t.program.split('\n')
    return `${lines.length} line${lines.length === 1 ? '' : 's'}: ${lines[0]}`
  }
  const seconds = (t: Tape) => Math.round(t.segments.reduce((a, b) => a + b, 0) / CPU_HZ)

  return (
    <section className="panel" aria-labelledby="tape-h">
      <h2 id="tape-h">Cassette</h2>
      {emu.profile.id === '2k' ? (
        <p className="hint">
          <kbd>SHIFT</kbd> <kbd>P</kbd> = SAVE records a tape here (5 s leader, picture off meanwhile).
          To load: <kbd>SHIFT</kbd> <kbd>O</kbd> = LOAD, then press Play.
        </p>
      ) : (
        <p className="hint">
          <kbd>S</kbd> <kbd>RET</kbd> = SAVE records a tape here (5 s leader, then blocks of 128 bytes, 2/4 kHz FSK).
          To load: <kbd>L</kbd> <kbd>RET</kbd>, then press Play (it waits for the tape; RESET cancels). Only tapes of
          this system are listed.
        </p>
      )}
      <div className="tape-status">
        <span className={`dot ${deck.isPlaying ? 'dot-play' : deck.isRecording ? 'dot-rec' : ''}`} aria-hidden="true" />
        {status}
        {deck.isPlaying && (
          <button type="button" className="btn btn-small" onClick={() => deck.stop()}>
            Stop
          </button>
        )}
      </div>
      {mine.length === 0 ? (
        <p className="empty">No tapes yet. Type a program, then SAVE it.</p>
      ) : (
        <ul className="tapes">
          {mine.map((t) => (
            <li key={t.id}>
              <input
                id={`tape-${t.id}`}
                className="tape-name"
                aria-label="Tape name"
                value={t.name}
                onChange={(e) => setTapes((old) => old.map((x) => (x.id === t.id ? { ...x, name: e.target.value } : x)))}
              />
              <span className="tape-len">{seconds(t)} s</span>
              <button type="button" className="btn btn-small" onClick={() => deck.play(t)} disabled={deck.isPlaying}>
                Play
              </button>
              <button
                type="button"
                className="btn btn-small btn-quiet"
                aria-label={`Delete ${t.name}`}
                onClick={() => setTapes((old) => old.filter((x) => x.id !== t.id))}
              >
                ✕
              </button>
              <span className={`tape-what${t.program ? '' : ' tape-what-none'}`} title={t.program || undefined}>
                {contents(t)}
              </span>
            </li>
          ))}
        </ul>
      )}
    </section>
  )
}
