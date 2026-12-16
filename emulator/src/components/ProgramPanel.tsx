import { useState } from 'react'
import type { Emulator } from '../emu/runner'
import { examplesFor } from '../examples'
import { useEmuRefresh } from '../hooks'

/** Type BASIC listings into the editor and read the program back from RAM. */
export function ProgramPanel({ emu }: { emu: Emulator }) {
  useEmuRefresh(emu, 4)
  const examples = examplesFor(emu.profile.id)
  const [text, setText] = useState(examples.find((e) => e.start)?.listing ?? examples[0]?.listing ?? '')
  const letters = emu.profile.editor === 'letters'
  const [clearFirst, setClearFirst] = useState(true)
  const [message, setMessage] = useState<string | null>(null)

  const typing = emu.typing
  // RAM an example needs beyond its size (e.g. machine code above the program)
  const minRam = examples.find((ex) => ex.listing === text)?.minRam
  const remaining = emu.player.pending

  const type = () => {
    emu.beeper.resume()
    const errors = emu.typeListing(text, clearFirst, minRam)
    setMessage(errors.length ? `Typed with warnings: ${errors.join('; ')}` : null)
  }

  const load = () => {
    const r = emu.loadListing(text, minRam)
    const at = emu.programStart.toString(16).toUpperCase()
    const parts = [`Loaded ${r.bytes} bytes at ${at}h. ${letters ? 'Type R and RET (RUN).' : 'Press + (RUN).'}`]
    if (r.switchedRam) parts.push('RAM switched to 8 KByte (power cycle), the program needs it.')
    if (r.errors.length) parts.push(`Warnings: ${r.errors.join('; ')}`)
    setMessage(parts.join(' '))
  }

  const readBack = () => {
    const listing = emu.readProgram()
    if (listing) {
      setText(listing)
      setMessage(`Listing read from RAM at ${emu.programStart.toString(16).toUpperCase()}h.`)
    } else setMessage('No BASIC program in RAM yet.')
  }

  return (
    <section className="panel" aria-labelledby="prog-h">
      <h2 id="prog-h">Programs</h2>
      {letters ? (
        <p className="hint">
          <i>Type</i> enters the listing as the full-screen editor wants it (keyword letters, e.g.{' '}
          <code>{emu.profile.lineDigits ? '00010' : '10'}P"HALLO"</code>, then RET). <i>Load</i> puts it straight into
          RAM, as from tape. Then type <kbd>R</kbd> <kbd>RET</kbd> (RUN). Listings use the long keywords either way.
        </p>
      ) : (
        <p className="hint">
          <i>Type</i> enters the listing key by key, as on the real keyboard (line number, ENTER, one key per
          keyword). <i>Load</i> puts it straight into RAM, as from tape. Then press <kbd>+</kbd> (RUN).
        </p>
      )}
      <div className="chips" role="list" aria-label={`Examples for ${emu.profile.name}`}>
        {examples.map((ex) => (
          <button
            type="button"
            key={ex.name}
            role="listitem"
            className="chip"
            title={ex.note}
            onClick={() => {
              setText(ex.listing)
              setMessage(ex.note)
            }}
          >
            {ex.name}
          </button>
        ))}
      </div>
      <label className="sr-only" htmlFor="listing">
        BASIC listing
      </label>
      <textarea
        id="listing"
        className="listing"
        spellCheck={false}
        value={text}
        onChange={(e) => setText(e.target.value)}
        rows={10}
      />
      <div className="row">
        {typing ? (
          <button type="button" className="btn" onClick={() => emu.player.clear()}>
            Stop typing ({remaining} keys left)
          </button>
        ) : (
          <button type="button" className="btn btn-primary" onClick={type}>
            Type
          </button>
        )}
        <button type="button" className="btn" onClick={load} disabled={typing}>
          Load into RAM
        </button>
        <button type="button" className="btn" onClick={readBack} disabled={typing}>
          Read from RAM
        </button>
        <label className="check">
          <input id="clear-first" type="checkbox" checked={clearFirst} onChange={(e) => setClearFirst(e.target.checked)} />
          NEW first
        </label>
      </div>
      {message && <p className="note">{message}</p>}
    </section>
  )
}
