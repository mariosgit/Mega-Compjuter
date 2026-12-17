import { useState } from 'react'
import type { Emulator } from '../emu/runner'
import { hex4, parseProgramFile, type ProgramImage } from '../emu/programfile'
import { softwareFor, softwareImage, type SoftwareEntry } from '../software'
import { useEmuRefresh } from '../hooks'

const SOURCE_URL = 'https://hc-ddr.hucki.net/wiki/doku.php/tiny/software'

/** Load address guessed from a raw image's file name (the archives name 8000h programs "…_8…"). */
function guessAddr(fileName: string): number {
  return /_8(?=[_.])/i.test(fileName) ? 0x8000 : 0xe000
}

/** Bundled programs (one click: load + run) and loading .bin / .jtc files from disk. */
export function SoftwarePanel({ emu }: { emu: Emulator }) {
  useEmuRefresh(emu, 2)
  const id = emu.profile.id
  const library = softwareFor(id)
  const keyword = emu.profile.editor === 'keyword'
  const [current, setCurrent] = useState<SoftwareEntry | null>(null)
  const [file, setFile] = useState<{ name: string; data: Uint8Array } | null>(null)
  const [addr, setAddr] = useState('E000')
  const [message, setMessage] = useState<string | null>(null)

  const run = (img: ProgramImage, start = true) => {
    emu.beeper.resume()
    const r = emu.loadImage(img)
    const started = start && emu.startImage(img)
    const parts = [`${img.name}: ${img.bytes.length} bytes at ${hex4(img.addr)}h.`]
    if (r.switchedRam) parts.push(`RAM switched to ${r.switchedRam / 1024} KByte (power cycle).`)
    if (!r.fits) parts.push('Part of it is outside the RAM.')
    if (!started) {
      if (img.kind === 'basic') parts.push(keyword ? 'Start with + (RUN).' : 'Start with R RET.')
      else parts.push(keyword ? `Start it from BASIC: CALL %${hex4(img.start)}.` : `Start with M RET, then J${hex4(img.start)} RET.`)
    }
    setMessage(parts.join(' '))
  }

  const pick = (e: SoftwareEntry, button: HTMLElement) => {
    button.blur() // keys go to the game, not to the button
    setCurrent(e)
    run(softwareImage(id, e))
  }

  const fileImage = (): ProgramImage | null => {
    if (!file) return null
    const a = parseInt(addr, 16)
    return parseProgramFile(file.name, file.data, Number.isFinite(a) ? a & 0xffff : 0xe000)
  }
  const img = fileImage()
  const isJtc = !!file && /\.jtc$/i.test(file.name)

  return (
    <section className="panel" aria-labelledby="sw-h">
      <h2 id="sw-h">Software</h2>
      {library.length > 0 && (
        <>
          <p className="hint">
            {id === 'es40'
              ? `Games by ${library[0].author} (WOKO-Soft, 2015–2021) for the 6K colour system, free to use.`
              : `Games by ${library[0].author} (WOKO-Soft, 2016) for this system with 4 KByte RAM or more, free to use.`}{' '}
            A click loads one into RAM and starts it; {keyword ? 'ENTER and X' : 'arrow keys'} work from the PC
            keyboard. RESET stops a game.
          </p>
          <div className="chips" role="list" aria-label="Bundled programs">
            {library.map((e) => (
              <button
                type="button"
                key={e.file}
                role="listitem"
                className={`chip${current === e ? ' chip-on' : ''}`}
                title={e.note}
                onClick={(ev) => pick(e, ev.currentTarget)}
              >
                {e.name}
              </button>
            ))}
          </div>
          {current && (
            <p className="note">
              <b>{current.name}</b> · {current.author}
              {current.year ? `, ${current.year}` : ''}. {current.note}
            </p>
          )}
        </>
      )}
      <div className="sw-file">
        <label className="btn btn-small" htmlFor="sw-file">
          Load file…
        </label>
        <input
          id="sw-file"
          className="sr-only"
          type="file"
          accept=".bin,.jtc,.tiny"
          onChange={async (e) => {
            const f = e.target.files?.[0]
            e.target.value = ''
            if (!f) return
            setFile({ name: f.name, data: new Uint8Array(await f.arrayBuffer()) })
            setAddr(hex4(guessAddr(f.name)))
            setMessage(null)
          }}
        />
        <span className="hint">
          <code>.bin</code> / <code>.jtc</code>, e.g. from the{' '}
          <a href={SOURCE_URL} target="_blank" rel="noreferrer">
            hc-ddr software page
          </a>
          .
        </span>
      </div>
      {file && img && (
        <div className="sw-loaded">
          <p className="note">
            <b>{img.name}</b>: {img.bytes.length} bytes,{' '}
            {img.kind === 'basic' ? 'BASIC program' : `machine code, start ${hex4(img.start)}h`}.
          </p>
          <div className="row">
            <label className="field-label" htmlFor="sw-addr">
              Address
            </label>
            <input
              id="sw-addr"
              className="sw-addr"
              value={isJtc ? hex4(img.addr) : addr}
              disabled={isJtc}
              maxLength={4}
              spellCheck={false}
              onChange={(e) => setAddr(e.target.value.toUpperCase().replace(/[^0-9A-F]/g, ''))}
              title={isJtc ? 'From the file header' : 'Load address in hex'}
            />
            <button type="button" className="btn btn-small btn-primary" onClick={(e) => (e.currentTarget.blur(), run(img))}>
              Load + start
            </button>
            <button type="button" className="btn btn-small" onClick={(e) => (e.currentTarget.blur(), run(img, false))}>
              Load only
            </button>
          </div>
        </div>
      )}
      {message && <p className="note">{message}</p>}
    </section>
  )
}
