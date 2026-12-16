/**
 * The operating systems the JU+TE computer ran. All of them use the UB8830's internal
 * TINY-MP-BASIC; only the OS EPROM from 0800h and the hardware around it change.
 *
 *   2K      Dr. H. Hoyer, J+T 1987/88: 64 x 64 picture made by the CPU, keyword-per-key editor
 *   ES 2.3  H. Scheutzow 1989: same hardware (8 KByte RAM, 3.2 MHz pixel clock), 128 x 128,
 *           full-screen editor, real SHIFT, FSK tape, PLOT/DRAW in ROM
 *   ES 4.0  H. Scheutzow, J+T 6/1990: the 6K system with a separate colour video board,
 *           320 x 192 in 16 colours (4 planes at 4000h), full-screen editor, PLOT/DRAW/PTEST
 *
 * Hardware details follow the manuals in public/ref/ and JTCEMU's machine model (JTCSys.java).
 */
import { OS2K_ROM } from './roms/os2k'
import { ES23_ROM } from './roms/es23'
import { ES40_ROM } from './roms/es40'

export type SystemId = '2k' | 'es23' | 'es40'

export const RAM_SIZES = [1024, 2048, 8192, 16384, 32768] as const
export type RamSize = (typeof RAM_SIZES)[number]

export interface SystemProfile {
  id: SystemId
  /** Short name for selectors. */
  name: string
  year: number
  author: string
  /** One line for the masthead. */
  tagline: string
  /** OS EPROM image, mapped from 0800h. */
  os: Uint8Array
  ramSizes: RamSize[]
  defaultRam: RamSize
  /** Picture: 'mono' = bitmap in RAM made by the CPU's video IRQ; 'color' = the 6K video board. */
  video: 'mono' | 'color'
  width: number
  height: number
  /** Start of the picture memory (mono systems). */
  vramBase: number
  /** Key table layout in the EPROM, see keyboard.ts. */
  keyboard: '2k' | 'es23' | 'es40'
  /** Keyboard addresses: the 6K system moved it to 7000h to make room for the plane register. */
  keyboardBase: number
  /** Cassette: 'envelope' = 2K on/off-keyed tone (P30 = tone present); 'phase' = FSK, P30 = raw signal. */
  tape: 'envelope' | 'phase'
  /** How BASIC lines are typed: 'keyword' = one key per keyword (2K); 'letters' = full-screen editor. */
  editor: 'keyword' | 'letters'
  /** Line numbers must be typed with this many digits (ES 2.3: 5). 0 = as they are. */
  lineDigits: number
  /** ASCII copy of the text screen kept by the OS (for tests and copy/paste). */
  textMem?: { addr: number; cols: number; rows: number; stride: number }
  /** Text the OS shows after power-on. */
  banner: string
}

export const SYSTEMS: Record<SystemId, SystemProfile> = {
  '2k': {
    id: '2k',
    name: '2K system',
    year: 1987,
    author: 'Dr. Helmut Hoyer',
    tagline: 'The 1987 Jugend+Technik build-it-yourself computer: UB 8830 D, 2 KByte OS, TINY-MP-BASIC.',
    os: OS2K_ROM,
    ramSizes: [1024, 2048, 8192, 32768],
    defaultRam: 2048,
    video: 'mono',
    width: 64,
    height: 64,
    vramBase: 0xfe00,
    keyboard: '2k',
    keyboardBase: 0x6000,
    tape: 'envelope',
    editor: 'keyword',
    lineDigits: 0,
    banner: 'COMP JU+TE R',
  },
  es23: {
    id: 'es23',
    name: 'ES 2.3',
    year: 1989,
    author: 'Harun Scheutzow',
    tagline: 'ES 2.3 (1989) on the same board: 128 × 128 pixels, full-screen editor, PLOT and DRAW in ROM.',
    os: ES23_ROM,
    ramSizes: [8192, 16384, 32768],
    defaultRam: 8192,
    video: 'mono',
    width: 128,
    height: 128,
    vramBase: 0xf800,
    keyboard: 'es23',
    keyboardBase: 0x6000,
    tape: 'phase',
    editor: 'letters',
    lineDigits: 5,
    textMem: { addr: 0xf400, cols: 16, rows: 16, stride: 16 },
    banner: 'ES2.3_SWB_1989',
  },
  es40: {
    id: 'es40',
    name: 'ES 4.0 (6K, colour)',
    year: 1990,
    author: 'Harun Scheutzow',
    tagline: 'The 6K system with ES 4.0 (J+T 6/1990): colour video board, 320 × 192 pixels in 16 colours.',
    os: ES40_ROM,
    ramSizes: [8192, 16384, 32768],
    defaultRam: 8192,
    video: 'color',
    width: 320,
    height: 192,
    vramBase: 0x4000,
    keyboard: 'es40',
    keyboardBase: 0x7000,
    tape: 'phase',
    editor: 'letters',
    lineDigits: 0,
    textMem: { addr: 0xfc00, cols: 40, rows: 24, stride: 40 },
    banner: 'Willkommen am JTC',
  },
}

export const SYSTEM_IDS = Object.keys(SYSTEMS) as SystemId[]

export function isSystemId(s: string): s is SystemId {
  return s in SYSTEMS
}
