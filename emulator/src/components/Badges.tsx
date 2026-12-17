import { useEffect, useRef, useState, type ReactNode } from 'react'
import type { Emulator } from '../emu/runner'

/**
 * A sticker or a marking moulded into the keyboard case: little jokes about the GDR of 1987, drawn after
 * type plates, car badges, quality seals and emblems of the time. A new one comes with every program
 * loaded or typed in, or on a click.
 */
interface Badge {
  id: string
  /** What it says, for screen readers. */
  text: string
  /** What it means, in English (tooltip). */
  title: string
  /** 'sticker' sits on the case, 'emboss' is moulded into it. */
  kind: 'sticker' | 'emboss'
  /** Stickers are never quite straight (degrees). */
  tilt?: number
  art: ReactNode
}

/** Drawn three times: dark edge above, light edge below, face in between = pressed into the plastic. */
function Emboss({ children }: { children: ReactNode }) {
  return (
    <>
      <g className="emb-lo" transform="translate(-0.7 -0.9)">{children}</g>
      <g className="emb-hi" transform="translate(0.7 0.9)">{children}</g>
      <g className="emb-face">{children}</g>
    </>
  )
}

const ring = (id: string, r: number, c = 32) => (
  <path id={id} d={`M${c},${c} m-${r},0 a${r},${r} 0 1,1 ${2 * r},0 a${r},${r} 0 1,1 -${2 * r},0`} fill="none" />
)

const star = (x: number, y: number, r: number) =>
  Array.from({ length: 10 }, (_, i) => {
    const a = -Math.PI / 2 + (i * Math.PI) / 5
    const d = i % 2 ? r * 0.42 : r
    return `${(x + d * Math.cos(a)).toFixed(1)},${(y + d * Math.sin(a)).toFixed(1)}`
  }).join(' ')

export const BADGES: Badge[] = [
  {
    id: 'plate',
    kind: 'sticker',
    text: 'KC JU+TE. Vor Feuchtigkeit schützen! Hergestellt in der DDR',
    title: 'Type plate as on the back of GDR radios and tape decks: "keep away from moisture", "made in the GDR". The maker: you, with a soldering iron.',
    art: (
      <svg viewBox="0 0 76 60">
        <defs>
          <linearGradient id="b-steel" x1="0" y1="0" x2="0.3" y2="1">
            <stop offset="0" stopColor="#e2e2de" />
            <stop offset="0.55" stopColor="#b4b4ae" />
            <stop offset="1" stopColor="#d2d2cc" />
          </linearGradient>
        </defs>
        <rect x="1" y="1" width="74" height="58" rx="3" fill="url(#b-steel)" stroke="#707070" />
        {[[5.5, 5.5], [70.5, 5.5], [5.5, 54.5], [70.5, 54.5]].map(([x, y]) => (
          <circle key={x * 100 + y} cx={x} cy={y} r="2" fill="#a3a39e" stroke="#5c5c5c" strokeWidth="0.7" />
        ))}
        <g className="b-disp" fill="#222" textAnchor="middle">
          <text x="38" y="17" fontSize="12" fontWeight="700">KC JU+TE</text>
          <text x="38" y="28" fontSize="7.5">Vor Feuchtigkeit</text>
          <text x="38" y="36.5" fontSize="7.5">schützen!</text>
          <text x="38" y="47.5" fontSize="7" fontWeight="700" letterSpacing="0.3">HERGESTELLT</text>
          <text x="38" y="55" fontSize="7" fontWeight="700" letterSpacing="0.3">IN DER DDR</text>
        </g>
      </svg>
    ),
  },
  {
    id: 'ddr-ram',
    kind: 'sticker',
    tilt: -4,
    text: 'DDR-RAM',
    title: 'The oval car badge. And DDR RAM decades before DDR RAM: 1 KByte of U214 chips.',
    art: (
      <svg viewBox="0 0 76 52">
        <ellipse cx="38" cy="26" rx="36" ry="24" fill="#fbfbf8" stroke="#111" strokeWidth="2.5" />
        <text x="38" y="31" className="b-disp" fontSize="22" fontWeight="600" textAnchor="middle" letterSpacing="1" fill="#111">DDR</text>
        <text x="38" y="42" className="b-mono" fontSize="7" textAnchor="middle" fill="#111">-RAM</text>
      </svg>
    ),
  },
  {
    id: 'inside',
    kind: 'sticker',
    tilt: 3,
    text: 'UB 8830 inside',
    title: 'After the famous CPU sticker: inside is a UB 8830 from VEB Mikroelektronik "Karl Marx" Erfurt, with TINY-MP-BASIC in its mask ROM.',
    art: (
      <svg viewBox="0 0 72 56">
        <rect x="1" y="1" width="70" height="54" rx="6" fill="#fdfdfb" stroke="#c9c9c3" />
        <path d="M58 11 A29 19 0 1 0 65 30" fill="none" stroke="#c8102e" strokeWidth="2.6" strokeLinecap="round" />
        <text x="35" y="29" className="b-disp" fontSize="14" fontWeight="700" textAnchor="middle" fill="#1b1b1b">UB 8830</text>
        <text x="40" y="43" className="b-disp" fontSize="11" fontStyle="italic" textAnchor="middle" fill="#c8102e">inside</text>
      </svg>
    ),
  },
  {
    id: 'q',
    kind: 'sticker',
    tilt: 5,
    text: 'Gütezeichen Q. ASMW, DDR',
    title: 'The GDR quality mark "Q" (top grade), awarded by the ASMW testing office. Rarely seen on hobby kits.',
    art: (
      <svg viewBox="0 0 64 64">
        <defs>
          <radialGradient id="b-gold" cx="0.4" cy="0.35" r="0.7">
            <stop offset="0" stopColor="#f7dc7a" />
            <stop offset="1" stopColor="#c99a2a" />
          </radialGradient>
          {ring('b-qring', 25)}
        </defs>
        <circle cx="32" cy="32" r="30.5" fill="url(#b-gold)" stroke="#7a5a12" strokeWidth="1.2" />
        <circle cx="32" cy="32" r="20" fill="none" stroke="#7a5a12" strokeWidth="1" />
        <text className="b-disp" fontSize="7" fontWeight="600" fill="#4d3809" letterSpacing="0.6">
          <textPath href="#b-qring" textLength="152">GÜTEZEICHEN · ASMW · DDR ·</textPath>
        </text>
        <text x="32" y="42" className="b-disp" fontSize="28" fontWeight="700" textAnchor="middle" fill="#4d3809">Q</text>
      </svg>
    ),
  },
  {
    id: 'bastler',
    kind: 'emboss',
    text: 'Emblem with soldering iron and compass. Bastler aller Länder, vereinigt euch!',
    title: 'Moulded like the state emblem on plaques, but with a soldering iron and a compass in the wreath of ears. "Hobbyists of all countries, unite!"',
    art: (
      <svg viewBox="0 0 64 64">
        <Emboss>
          <g fill="none" stroke="currentColor" strokeWidth="2.2" strokeLinecap="round">
            {Array.from({ length: 7 }, (_, i) => {
              const deg = 200 - i * 22
              const a = deg * (Math.PI / 180)
              const x = 32 + 25 * Math.cos(a)
              const y = 32 - 25 * Math.sin(a)
              const m = 64 - x
              return (
                <g key={i} fill="currentColor" stroke="none">
                  {/* ears of grain along the wreath */}
                  <ellipse cx={x} cy={y} rx="2" ry="4.6" transform={`rotate(${-deg} ${x} ${y})`} />
                  <ellipse cx={m} cy={y} rx="2" ry="4.6" transform={`rotate(${deg} ${m} ${y})`} />
                </g>
              )
            })}
            <circle cx="32" cy="16" r="2.6" />
            <path d="M31 18.5 L22 45 M33 18.5 L42 45" />
            <path d="M16 42 L26 34" strokeWidth="5" />
            <path d="M26 34 L45 19" strokeWidth="2" />
          </g>
          <text x="32" y="60" className="b-disp" fontSize="6.4" fontWeight="700" textAnchor="middle" fill="currentColor" letterSpacing="0.4">
            BASTLER ALLER LÄNDER
          </text>
        </Emboss>
      </svg>
    ),
  },
  {
    id: 'bereit',
    kind: 'sticker',
    tilt: -2,
    text: 'Seid bereit! Immer bereit!',
    title: 'The Young Pioneers\' greeting: "Be prepared!" – "Always prepared!". The cursor answers.',
    art: (
      <svg viewBox="0 0 72 60">
        <rect x="1" y="1" width="70" height="58" rx="5" fill="#f5f0e1" stroke="#cfc6ad" />
        <path d="M18 5 L54 5 L36 29 Z" fill="#2d5ba8" />
        <path d="M18 5 L54 5 L51 9 L21 9 Z" fill="#244a8a" />
        <circle cx="36" cy="10" r="4" fill="#1e3f78" />
        <text x="36" y="42" className="b-disp" fontSize="12" fontWeight="700" textAnchor="middle" fill="#2d5ba8">Seid bereit!</text>
        <text x="7" y="53.5" className="b-mono" fontSize="7.4" fill="#222">Immer bereit!</text>
        <rect x="61.5" y="47.5" width="4" height="7" fill="#222" className="b-cursor" />
      </svg>
    ),
  },
  {
    id: 'erfurt',
    kind: 'sticker',
    tilt: 2,
    text: 'Bits und Bytes aus Erfurt',
    title: 'After the motorway sign "Plaste und Elaste aus Schkopau": bits and bytes from Erfurt, where the UB 8830 was made.',
    art: (
      <svg viewBox="0 0 76 58">
        <rect x="1" y="1" width="74" height="56" fill="#fbfbf7" stroke="#222" strokeWidth="2" />
        <g className="b-disp" fontWeight="700" textAnchor="middle" fill="#151515">
          <text x="38" y="19" fontSize="13" textLength="62" lengthAdjust="spacingAndGlyphs">BITS UND</text>
          <text x="38" y="35" fontSize="13" textLength="62" lengthAdjust="spacingAndGlyphs">BYTES AUS</text>
          <text x="38" y="51" fontSize="13" textLength="62" lengthAdjust="spacingAndGlyphs">ERFURT</text>
        </g>
      </svg>
    ),
  },
  {
    id: 'evp',
    kind: 'emboss',
    text: 'EVP 0,85 M je Byte',
    title: 'The retail price (EVP) was moulded or printed into GDR goods. Here: 0.85 marks per byte.',
    art: (
      <svg viewBox="0 0 70 60">
        <Emboss>
          <g className="b-disp" fill="currentColor" fontWeight="700" textAnchor="middle">
            <text x="35" y="18" fontSize="12" letterSpacing="2">EVP</text>
            <text x="35" y="40" fontSize="19">0,85 M</text>
            <text x="35" y="54" fontSize="9" fontWeight="600">je Byte</text>
          </g>
        </Emboss>
      </svg>
    ),
  },
  {
    id: 'plan',
    kind: 'sticker',
    tilt: -4,
    text: 'Plan erfüllt: 103 %. Bytes je Schicht',
    title: 'Plan fulfilled: 103 % – of bytes per shift.',
    art: (
      <svg viewBox="0 0 72 60">
        <rect x="1" y="1" width="70" height="58" rx="2" fill="#b8141c" />
        <polygon points={star(9, 31, 4.5)} fill="#ffd200" />
        <polygon points={star(63, 31, 4.5)} fill="#ffd200" />
        <g className="b-disp" fill="#ffd200" textAnchor="middle" fontWeight="700">
          <text x="36" y="13" fontSize="8" letterSpacing="0.8">PLAN ERFÜLLT</text>
          <text x="36" y="38" fontSize="21">103 %</text>
          <text x="36" y="52" fontSize="7" fontWeight="600">Bytes je Schicht</text>
        </g>
      </svg>
    ),
  },
  {
    id: 'einheit',
    kind: 'sticker',
    tilt: 3,
    text: 'Einheit von Hard- und Software',
    title: 'A round party-style badge, but the handshake is between a chip and a cassette: unity of hardware and software.',
    art: (
      <svg viewBox="0 0 64 64">
        <defs>{ring('b-ering', 26.5)}</defs>
        <circle cx="32" cy="32" r="31" fill="#1d3f8f" />
        <circle cx="32" cy="32" r="22" fill="#f6efd6" />
        <path d="M14 26 Q24 18 34 24 T52 22 L50 34 Q40 38 32 33 T14 37 Z" fill="#c8102e" opacity="0.9" />
        <text className="b-disp" fontSize="6.2" fontWeight="700" fill="#fff" letterSpacing="0.3">
          <textPath href="#b-ering" textLength="162">EINHEIT VON HARD- UND SOFTWARE ·</textPath>
        </text>
        {[0, 1, 2, 3].map((i) => (
          <path key={i} d={`M${20 + i * 3.4} 30 v-3 M${20 + i * 3.4} 42 v3`} stroke="#333" strokeWidth="1.2" />
        ))}
        <rect x="18" y="30" width="14" height="12" rx="1" fill="#1b1b1b" />
        <rect x="28" y="33" width="19" height="12" rx="1.5" fill="#5a5a5a" stroke="#222" strokeWidth="0.8" />
        <rect x="31" y="35.5" width="13" height="5" rx="2.5" fill="#f6efd6" />
        <circle cx="34" cy="38" r="1.5" fill="#333" />
        <circle cx="41" cy="38" r="1.5" fill="#333" />
      </svg>
    ),
  },
  {
    id: 'gdr',
    kind: 'sticker',
    tilt: -1,
    text: 'Made in GDR',
    title: 'Export goods were labelled "Made in GDR" and earned hard currency. This one stayed at home.',
    art: (
      <svg viewBox="0 0 72 52">
        <rect x="1" y="1" width="70" height="50" rx="5" fill="#151515" />
        <rect x="4" y="4" width="64" height="44" rx="3" fill="none" stroke="#d4af37" strokeWidth="1" />
        <g className="b-disp" fill="#d4af37" textAnchor="middle" fontWeight="700">
          <text x="36" y="20" fontSize="9.5" letterSpacing="2.5">MADE IN</text>
          <text x="37" y="41" fontSize="20" letterSpacing="3">GDR</text>
        </g>
      </svg>
    ),
  },
  {
    id: 'trabi',
    kind: 'sticker',
    tilt: 2.5,
    text: 'Wartezeit: Trabant 12 Jahre, LOAD 1 Kaffee',
    title: 'Waiting time for a Trabant car: about 12 years. Waiting for LOAD from tape: one cup of coffee.',
    art: (
      <svg viewBox="0 0 76 60">
        <path d="M1 1 H75 V48 L63 59 H1 Z" fill="#ffe873" stroke="#d9be3c" />
        <path d="M75 48 L63 48 L63 59 Z" fill="#e8cf55" />
        <g className="b-disp" fill="#222">
          <text x="6" y="14" fontSize="8.5" fontStyle="italic">Wartezeit:</text>
          <text x="6" y="30" fontSize="10.5" fontWeight="700">Trabant 12 J.</text>
          <text x="6" y="45" fontSize="10.5" fontWeight="700">LOAD 1 Kaffee</text>
        </g>
      </svg>
    ),
  },
  {
    id: 'ueberholen',
    kind: 'emboss',
    text: 'Überholen ohne einzuholen. 8 MHz',
    title: 'Ulbricht\'s slogan "overtake without catching up" (with the West). With an 8 MHz crystal.',
    art: (
      <svg viewBox="0 0 72 60">
        <Emboss>
          <g className="b-disp" fill="currentColor" fontWeight="700" textAnchor="middle">
            <text x="36" y="14" fontSize="10.5" letterSpacing="0.4">ÜBERHOLEN</text>
            <text x="36" y="25" fontSize="7.5">OHNE</text>
            <text x="36" y="37" fontSize="10.5" letterSpacing="0.4">EINZUHOLEN</text>
            <text x="36" y="55" fontSize="13">8 MHz</text>
          </g>
          <path d="M14 43 H58" stroke="currentColor" strokeWidth="1.2" />
        </Emboss>
      </svg>
    ),
  },
]

const pick = (not: number) => {
  let i = Math.floor(Math.random() * BADGES.length)
  if (i === not) i = (i + 1) % BADGES.length
  return i
}

interface Spot {
  left: number
  top: number
  width: number
  height: number
}

/**
 * The biggest free place left of the keys: the rows are stepped, so it is the top left (ES) or the
 * bottom left (2K). Null if there is no room for a badge.
 */
function freeSpot(board: HTMLElement): Spot | null {
  const box = board.getBoundingClientRect()
  const rows = [...board.querySelectorAll<HTMLElement>('.kb-row')].map((r) => {
    const b = r.getBoundingClientRect()
    const key = r.querySelector('.key')
    return { top: b.top - box.top, bottom: b.bottom - box.top, free: key ? key.getBoundingClientRect().left - box.left : 0 }
  })
  const MARGIN = 7
  let best: Spot | null = null
  const consider = (from: number, to: number) => {
    const part = rows.slice(from, to + 1)
    const width = Math.min(...part.map((r) => r.free)) - 2 * MARGIN
    const height = part[part.length - 1].bottom - part[0].top
    const size = Math.min(width, height * 1.3)
    if (width >= 36 && (!best || size > Math.min(best.width, best.height * 1.3)))
      best = { left: MARGIN, top: part[0].top, width, height: Math.min(height, width * 1.1) }
  }
  for (let n = 0; n < rows.length; n++) {
    consider(0, n)
    consider(rows.length - 1 - n, rows.length - 1)
  }
  return best
}

/** The badge in a free corner of the keyboard case (place it inside the `.keyboard` element). */
export function KeyboardBadge({ emu }: { emu: Emulator }) {
  const [i, setI] = useState(() => pick(-1))
  const [spot, setSpot] = useState<Spot | null>(null)
  const ref = useRef<HTMLButtonElement>(null)
  const loads = useRef(emu.loads)
  useEffect(
    () =>
      emu.subscribe(() => {
        if (emu.loads === loads.current) return
        loads.current = emu.loads
        setI((old) => pick(old))
      }),
    [emu],
  )
  useEffect(() => {
    const board = ref.current?.parentElement
    if (!board) return
    const measure = () => setSpot(freeSpot(board))
    measure()
    const ro = new ResizeObserver(measure)
    ro.observe(board)
    return () => ro.disconnect()
  }, [])
  const b = BADGES[i]
  return (
    <button
      ref={ref}
      type="button"
      className={`kb-badge kb-badge-${b.kind}`}
      hidden={!spot}
      style={spot ? { ...spot, transform: b.tilt ? `rotate(${b.tilt}deg)` : undefined } : undefined}
      title={`${b.title} (Click for another one.)`}
      aria-label={`Case badge: ${b.text}. ${b.title} Click for another one.`}
      onClick={() => setI((old) => pick(old))}
    >
      {b.art}
    </button>
  )
}
