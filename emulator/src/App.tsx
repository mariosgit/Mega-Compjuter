import { useEffect, useState } from 'react'
import { Emulator } from './emu/runner'
import type { SpecialKey } from './emu/keyboard'
import { isSystemId, SYSTEMS, SYSTEM_IDS, type SystemId } from './emu/systems'
import { Screen } from './components/Screen'
import { Keyboard } from './components/Keyboard'
import { ProgramPanel } from './components/ProgramPanel'
import { SoftwarePanel } from './components/SoftwarePanel'
import { TapePanel } from './components/TapePanel'
import { MachinePanel } from './components/MachinePanel'
import { DebugPanel } from './components/DebugPanel'
import { DocViewer } from './components/DocViewer'
import { useEmuRefresh } from './hooks'
import { DOCS, DOCS_LOCAL, docUrl, type Doc } from './docs'
import { GamepadMode, requestFullscreen } from './components/GamepadMode'
import { readPads } from './gamepad'
import { softwareImage, type SoftwareEntry } from './software'

/** System from the URL hash (#2k, #es23, #es40), so links and reloads keep it. */
function systemFromHash(): SystemId {
  const h = location.hash.slice(1)
  return isSystemId(h) ? h : '2k'
}

const PC_SPECIAL: Record<string, SpecialKey> = {
  Backspace: 'backspace', ArrowLeft: 'left', ArrowRight: 'right', ArrowUp: 'up', ArrowDown: 'down',
  Home: 'home', Delete: 'del', Insert: 'ins',
}

export default function App() {
  const [emu, setEmu] = useState(() => new Emulator(undefined, SYSTEMS[systemFromHash()]))
  const [doc, setDoc] = useState<Doc | null>(null)
  const [padMode, setPadMode] = useState(false)
  const sys = emu.profile

  const enterPadMode = () => {
    emu.beeper.resume()
    requestFullscreen() // may be refused without a click or tap: the view fills the window anyway
    setPadMode(true)
  }
  const exitPadMode = () => {
    setPadMode(false)
    if (document.fullscreenElement) document.exitFullscreen().catch(() => {})
  }

  // a game from the gamepad menu: on another system, boot that one first
  const playGame = (id: SystemId, entry: SoftwareEntry) => {
    let target = emu
    if (id !== emu.profile.id) {
      target = new Emulator(undefined, SYSTEMS[id])
      target.player.run(1.5) // the OS is up before the program goes in
      target.machine.speakerEdges.length = 0
      if (location.hash.slice(1) !== id) history.replaceState(null, '', '#' + id)
      setEmu(target)
    }
    target.beeper.resume()
    const img = softwareImage(id, entry)
    target.loadImage(img)
    target.startImage(img)
  }

  // Start on a gamepad switches to gamepad mode
  useEffect(() => {
    if (padMode) return
    let raf = 0
    let start = false
    const loop = () => {
      const now = readPads().has('start')
      if (now && !start) enterPadMode()
      start = now
      raf = requestAnimationFrame(loop)
    }
    const begin = () => {
      cancelAnimationFrame(raf)
      raf = requestAnimationFrame(loop)
    }
    // Chrome lists a pad only after one of its buttons was pressed on this page
    window.addEventListener('gamepadconnected', begin)
    begin()
    return () => {
      cancelAnimationFrame(raf)
      window.removeEventListener('gamepadconnected', begin)
    }
  })

  // switching the system = a different computer: new machine, power on
  const switchTo = (id: SystemId) => {
    if (id === emu.profile.id) return
    emu.beeper.resume()
    setEmu(new Emulator(undefined, SYSTEMS[id]))
    if (location.hash.slice(1) !== id) history.replaceState(null, '', '#' + id)
  }
  useEffect(() => {
    const onHash = () => {
      const id = systemFromHash()
      setEmu((old) => (old.profile.id === id ? old : new Emulator(undefined, SYSTEMS[id])))
    }
    window.addEventListener('hashchange', onHash)
    return () => window.removeEventListener('hashchange', onHash)
  }, [])

  // emulation loop, paced by the display
  useEffect(() => {
    let raf = 0
    let last = performance.now()
    const loop = (now: number) => {
      emu.tick(now - last)
      last = now
      raf = requestAnimationFrame(loop)
    }
    raf = requestAnimationFrame(loop)
    return () => cancelAnimationFrame(raf)
  }, [emu])

  // PC keyboard -> JU+TE keyboard: a key stays down while it is held (games poll the keyboard),
  // the PC's own key repeat is ignored (the OS repeats by itself)
  useEffect(() => {
    const down = new Map<string, () => void>()
    const onKey = (e: KeyboardEvent) => {
      const t = e.target as HTMLElement | null
      if (t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT')) return
      if (document.querySelector('dialog[open]')) return // reading a document
      if (e.ctrlKey || e.metaKey || e.altKey) return
      const k = emu.keys
      let taps = null
      if (e.key === 'Enter') taps = k.special(e.shiftKey && sys.id === '2k' ? 'off' : 'enter') // 2K: SHIFT+ENTER = OFF
      else if (PC_SPECIAL[e.key]) taps = k.special(PC_SPECIAL[e.key])
      else if (e.key.length === 1) taps = k.tapsForChar(e.key)
      if (taps && taps.length) {
        e.preventDefault()
        if (e.repeat) return
        emu.beeper.resume()
        down.get(e.code)?.()
        down.set(e.code, emu.hold(taps))
      }
    }
    const onUp = (e: KeyboardEvent) => {
      down.get(e.code)?.()
      down.delete(e.code)
    }
    const releaseAll = () => {
      down.forEach((release) => release())
      down.clear()
    }
    window.addEventListener('keydown', onKey)
    window.addEventListener('keyup', onUp)
    window.addEventListener('blur', releaseAll)
    return () => {
      window.removeEventListener('keydown', onKey)
      window.removeEventListener('keyup', onUp)
      window.removeEventListener('blur', releaseAll)
      releaseAll()
    }
  }, [emu, sys])

  if (padMode) return <GamepadMode key={sys.id} emu={emu} onPlay={playGame} onExit={exitPadMode} />

  return (
    <div className="page">
      <header className="masthead">
        <div className="brand">
          <h1>
            JU<span className="plus">+</span>TE Tiny
          </h1>
          <p className="sub">{sys.tagline}</p>
          <div className="row">
            <SystemSwitch current={sys.id} onSwitch={switchTo} />
            <button
              type="button"
              className="btn btn-small pad-enter"
              onClick={enterPadMode}
              title="Just the TV, full screen, played with a gamepad (Start on the gamepad does the same)"
            >
              Gamepad mode
            </button>
          </div>
        </div>
        <StatusBar emu={emu} />
      </header>

      <main className="layout" key={sys.id}>
        <div className="console">
          <Screen emu={emu} />
          <Keyboard emu={emu} />
          {sys.editor === 'keyword' ? (
          <div className="legend" aria-label="How the editor works">
            <p>
              <b className="cur-k">K</b> after the cursor: commands. <kbd>CLR</kbd> NEW · <kbd>−</kbd> LIST ·{' '}
              <kbd>+</kbd> RUN · <kbd>*</kbd> CONT · <kbd>SHIFT</kbd><kbd>P</kbd> SAVE · <kbd>SHIFT</kbd><kbd>O</kbd> LOAD.
              A letter shows that variable.
            </p>
            <p>
              Type a line number and <kbd>ENTER</kbd>: <b className="cur-a">A</b> after the cursor wants a keyword.
              One key each, green on the keys (P = PRINT, G = GOTO, F = IF, <kbd>,</kbd> = THEN). Close the line with{' '}
              <kbd>ENTER</kbd>. <kbd>SHIFT</kbd> works on the next key; ⇧ marks shifted keywords.
            </p>
            <p className="pc">
              Your PC keyboard types too: letters, digits, <kbd>Enter</kbd>, <kbd>Backspace</kbd> = CLR, arrows,{' '}
              <kbd>Shift</kbd>+<kbd>Enter</kbd> = OFF. Symbols like <kbd>"</kbd> and <kbd>;</kbd> are sent as SHIFT + key.
            </p>
          </div>
          ) : (
            <LettersLegend id={sys.id} />
          )}
        </div>

        <aside className="side">
          <SoftwarePanel emu={emu} />
          <ProgramPanel emu={emu} />
          <TapePanel emu={emu} />
          <MachinePanel emu={emu} />
        </aside>
      </main>

      <DebugPanel emu={emu} />
      <SystemsTable current={sys.id} onSwitch={switchTo} />
      <Originals onOpen={setDoc} />
      <FurtherReading />
      <DocViewer doc={doc} onClose={() => setDoc(null)} />

      <footer className="credits">
        <p>
          Hardware and 2K system: Dr. Helmut Hoyer, <i>JU+TE Computer selbst gebaut</i>, Jugend+Technik 7/1987 – 2/1988.
          ES 2.3 and ES 4.0: Harun Scheutzow (SWB), 1989/1990; ROM images and the 6K machine model via JTCEMU.
          TINY-MP-BASIC: VEB Mikroelektronik Erfurt (UB 8830 D mask ROM, image via JTCEMU by Jens Müller).
          Z8 core modelled on the Zilog datasheet and MAME&apos;s z8 emulation.
        </p>
      </footer>
    </div>
  )
}

const READING: { title: string; href: string; what: string }[] = [
  { title: 'Original articles and documentation', href: 'https://hc-ddr.hucki.net/wiki/doku.php/tiny/dokumentation', what: 'J+T build series 1987–1991, ES 2.3 / ES 4.0, ABC Einchip-Mikrorechner (hc-ddr.hucki.net)' },
  { title: 'Jugend+Technik archive', href: 'https://mathematikalpha.de/zeitschrift-jugendtechnik', what: 'All issues 1953–1990 as PDF, including the original JU+TE series 7/1987 – 2/1988 (mathematikalpha.de)' },
  { title: 'tiny-computer.de', href: 'https://www.tiny-computer.de/', what: 'Information and software for the Tiny' },
  { title: 'JU-TE-Computer on GitHub', href: 'https://github.com/boert/JU-TE-Computer', what: 'Schematics and firmware of the 2K and 6K Tiny' },
  { title: 'JTCEMU', href: 'https://hc-ddr.hucki.net/wiki/doku.php/tiny/jtcemu', what: 'The Java emulator by Jens Müller, source of the BASIC ROM image' },
  { title: 'Z8681 data sheet', href: 'http://bitsavers.informatik.uni-stuttgart.de/components/zilog/z8/Z8681_Data_Sheet_Mar83.pdf', what: 'Zilog, March 1983 (UB 88xx = Z8 family), bitsavers.org' },
  { title: 'Robotrontechnik forum thread', href: 'https://www.robotrontechnik.de/html/forum/thwb/showtopic.php?threadid=16374', what: 'Discussion about the JU+TE computer' },
  { title: 'RetroShield', href: 'http://8bitforce.com/projects/retroshield/', what: 'Arduino Mega shields that run real retro CPUs' },
  { title: 'A Z80 board with very few parts', href: 'https://hackaday.com/2020/07/17/a-z80-board-with-very-few-parts/', what: 'Hackaday: a real CPU driven by an Arduino' },
  { title: 'Mega-Compjuter', href: 'https://github.com/mariosgit/Mega-Compjuter', what: 'This project: an Arduino Mega shield for the UB 8830/8833, and this emulator' },
]

const COMPARE: [string, string, string, string][] = [
  ['Operating system', '2K system, Dr. H. Hoyer, J+T 7/1987 – 2/1988', 'ES 2.3, H. Scheutzow, 1989', 'ES 4.0, H. Scheutzow, J+T 6/1990'],
  ['EPROM', '2 KByte (2716), 0800–0FFF', '4 KByte (2732), 0800–17FF', '6 KByte (2764), 0800–1FFF'],
  ['RAM', '1 KByte and up, at E000', '8 KByte at E000', '8 KByte at E000, up to 32 KByte at 8000'],
  ['Picture', '64 × 64, 13 × 8 characters', '128 × 128, 16 × 16 characters', '320 × 192 in 16 colours, 40 × 24 characters'],
  ['Made by', 'the CPU (video IRQ), memory FE00', 'the CPU (video IRQ, 3.2 MHz pixel clock), memory F800', 'a separate video board: 4 planes at 4000, select register at 6000'],
  ['Editor', 'line editor, one key per keyword', 'full-screen editor, keyword letters, MON', 'full-screen editor, keyword letters, MON'],
  ['Keyboard', '4 rows, SHIFT as prefix key', '62 keys, real SHIFT and CTRL', 'own layout, SHT1–SHT3, lower case, F1–F8'],
  ['Cassette', 'on/off-keyed 5 kHz tone', 'FSK 2/4 kHz, 128-byte blocks', 'as ES 2.3, twice as fast, picture stays on'],
  ['Graphics in ROM', 'none (CALL %8DD clears)', 'PLOT, DRAW, PTEST at 17F4–17FD', 'PLOT, DRAW, PTEST, players, RND'],
]

function SystemsTable({ current, onSwitch }: { current: SystemId; onSwitch: (id: SystemId) => void }) {
  return (
    <section className="reading systems" aria-labelledby="sys-h">
      <h2 id="sys-h">The systems</h2>
      <p className="hint">
        All three run TINY-MP-BASIC from the UB 8830's mask ROM; only the OS EPROM from 0800h and the hardware around
        it change. Switch at the top, or here.
      </p>
      <div className="table-wrap">
        <table className="compare">
          <thead>
            <tr>
              <th scope="col" />
              {SYSTEM_IDS.map((id) => (
                <th scope="col" key={id} className={id === current ? 'current' : ''}>
                  <button type="button" className="doc-link" onClick={() => onSwitch(id)} aria-pressed={id === current}>
                    {SWITCH_LABELS[id]}
                  </button>
                </th>
              ))}
            </tr>
          </thead>
          <tbody>
            {COMPARE.map(([what, ...cells]) => (
              <tr key={what}>
                <th scope="row">{what}</th>
                {cells.map((c, i) => (
                  <td key={i} className={SYSTEM_IDS[i] === current ? 'current' : ''}>
                    {c}
                  </td>
                ))}
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </section>
  )
}

function Originals({ onOpen }: { onOpen: (d: Doc) => void }) {
  return (
    <section className="reading originals" aria-labelledby="orig-h">
      <h2 id="orig-h">The originals</h2>
      <p className="hint">
        The articles and booklets the Tiny was built from, as PDF (in German).
        {DOCS_LOCAL ? '' : ' They open on hc-ddr.hucki.net.'}
      </p>
      <ul>
        {DOCS.map((d) => (
          <li key={d.file}>
            {DOCS_LOCAL ? (
              <button type="button" className="doc-link" onClick={() => onOpen(d)}>
                {d.title}
              </button>
            ) : (
              <a href={docUrl(d)} target="_blank" rel="noopener noreferrer">
                {d.title}
              </a>
            )}
            <span className="doc-src">
              {d.source} · {d.pages} pages
            </span>
            <span>{d.summary}</span>
          </li>
        ))}
      </ul>
    </section>
  )
}

function FurtherReading() {
  return (
    <nav className="reading" aria-labelledby="reading-h">
      <h2 id="reading-h">Further reading</h2>
      <ul>
        {READING.map((r) => (
          <li key={r.href}>
            <a href={r.href} target="_blank" rel="noopener noreferrer">
              {r.title}
            </a>
            <span>{r.what}</span>
          </li>
        ))}
      </ul>
    </nav>
  )
}

const SWITCH_LABELS: Record<SystemId, string> = { '2k': '2K · 1987', es23: 'ES 2.3 · 1989', es40: 'ES 4.0 colour · 1990' }

function SystemSwitch({ current, onSwitch }: { current: SystemId; onSwitch: (id: SystemId) => void }) {
  return (
    <div className="system-switch segmented" role="radiogroup" aria-label="Operating system">
      {SYSTEM_IDS.map((id) => (
        <button
          type="button"
          key={id}
          role="radio"
          aria-checked={current === id}
          className={current === id ? 'on' : ''}
          title={SYSTEMS[id].tagline}
          onClick={() => onSwitch(id)}
        >
          {SWITCH_LABELS[id]}
        </button>
      ))}
    </div>
  )
}

/** How the full-screen editor of ES 2.3 / ES 4.0 works (manuals: EDI, FSE). */
function LettersLegend({ id }: { id: SystemId }) {
  const num = id === 'es23' ? '00010' : '10'
  return (
    <div className="legend" aria-label="How the editor works">
      <p>
        Full-screen editor: move the cursor anywhere, <kbd>RET</kbd> takes the line it is on. EDI commands, each
        closed with <kbd>RET</kbd>: <kbd>E</kbd> LIST (one line at a time: <kbd>Space</kbd> next line, any other
        key stops; <code>E{num === '10' ? '120' : '00120'}</code> starts at line 120) · <kbd>N</kbd> NEW · <kbd>R</kbd> RUN ·{' '}
        <kbd>C</kbd> CONT · <kbd>S</kbd> SAVE · <kbd>L</kbd> LOAD from tape · <kbd>?X</kbd> show variable X ·{' '}
        <kbd>M</kbd> machine monitor (<kbd>Q</kbd> back).
      </p>
      <p>
        Careful: <kbd>L</kbd> (and so <code>LIST</code>) does not list, it loads from tape and waits for one. Press
        Play on a tape, or <kbd>RESET</kbd>: the program stays in RAM.
      </p>
      <p>
        BASIC keywords are single letters: <code>{num}P"HALLO"</code> is <code>10 PRINT "HALLO"</code>. P PRINT ·
        L LET · G GOTO · S GOSUB · R RETURN · F…;… IF…THEN · I INPUT · O PROC · C CALL · E END · W WAIT · M REM.
        {id === 'es23' ? ' Line numbers have five digits.' : ''} An <code>INPUT</code> number must start at the
        left edge of the line.
      </p>
      <p>
        Graphics in ROM, coordinates in X, Y from the top left: <code>C%17FD</code> PLOT · <code>C%17F7</code> DRAW
        from V,W to X,Y · <code>C%17FA</code> PTEST.{' '}
        {id === 'es23' ? 'Z bit 0: 0 = white, 1 = black (128 × 128).' : 'Colour 0–15 in Z (320 × 192).'}{' '}
        <code>OPTC[12]</code> clears the screen.
      </p>
      <p className="pc">
        Your PC keyboard types too: letters, digits, symbols, <kbd>Enter</kbd> = RET, <kbd>Backspace</kbd> = DBS,
        arrows, <kbd>Home</kbd>, <kbd>Delete</kbd>, <kbd>Insert</kbd>.
      </p>
    </div>
  )
}

function tapeLabel(emu: Emulator): string {
  const d = emu.deck
  return d.isPlaying ? 'Tape playing' : d.isRecording ? 'Tape recording' : d.armed ? 'Tape on Record' : 'Tape idle'
}

function StatusBar({ emu }: { emu: Emulator }) {
  useEmuRefresh(emu, 4)
  const m = emu.machine
  // [key, label, tone, every label it can show]: each pill is as wide as its longest label,
  // so the row doesn't jump when the state changes
  const items: [string, string, string, string[]][] = [
    ['state', emu.paused ? 'Paused' : emu.typing ? `Typing · ${emu.player.typing}` : 'Running',
      emu.paused ? 'warn' : emu.typing ? 'busy' : 'ok', ['Paused', 'Running', 'Typing · 000']],
    ['picture', m.screenOn ? 'Picture on' : 'Picture off', m.screenOn ? 'ok' : 'off', ['Picture off']],
    ['tape', tapeLabel(emu), emu.deck.isPlaying || emu.deck.isRecording ? 'busy' : emu.deck.armed ? 'warn' : 'off',
      ['Tape recording', 'Tape playing', 'Tape on Record', 'Tape idle']],
    ['ram', `${m.ramSize / 1024} KByte RAM`, 'off', []],
  ]
  return (
    <ul className="status" aria-label="Machine status">
      {items.map(([k, label, tone, all]) => (
        <li key={k} className={`pill pill-${tone}`}>
          <span>{label}</span>
          {all.map((a) => (
            <span key={a} className="pill-size" aria-hidden="true">
              {a}
            </span>
          ))}
        </li>
      ))}
    </ul>
  )
}
