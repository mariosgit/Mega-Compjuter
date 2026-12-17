// Bundled programs (memory images), see software/SOURCE.md.
import { SOFTWARE_FILES } from './emu/roms/software'
import { BASIC_START, fromBase64, parseProgramFile, type ProgramImage } from './emu/programfile'
import type { SystemId } from './emu/systems'

export interface SoftwareEntry {
  /** File under software/<system>/. */
  file: string
  name: string
  author: string
  year?: number
  /** What it is and which keys it uses (arrows = cursor keys, also on the PC keyboard). */
  note: string
}

const WOKO = 'Wolfgang Kott'

/** Games by Wolfgang Kott ("WOKO-Soft"), free to use (his note in tiny_programme_wolfgang.zip). */
const ES40: SoftwareEntry[] = [
  { file: 'eierhannes.bin', name: 'Eier-Hannes', author: WOKO, year: 2021, note: 'Catch the eggs rolling down the four slides: A and Y on the left, K and M on the right.' },
  { file: 'fledermaus.bin', name: 'Fledermaus', author: WOKO, year: 2021, note: 'Fly the bat through the starry night. Cursor keys, ESC = end.' },
  { file: 'pinguin.bin', name: 'Pinguin', author: WOKO, year: 2021, note: 'Get ten penguins into the last ice hole before it freezes. Cursor keys.' },
  { file: 'ball.bin', name: 'Ball', author: WOKO, year: 2021, note: 'Ball game on a green pitch: move your bat with ↑ ↓. ESC = end.' },
  { file: 'angeln.bin', name: 'Angeln', author: WOKO, year: 2021, note: 'Teddy is hungry: cast the fishing line with Y X C V B N M.' },
  { file: 'frosch.bin', name: 'Frosch', author: WOKO, year: 2021, note: 'The frog catches flies. Jump with Y X C V B N M.' },
  { file: 'autorennen.bin', name: 'Autorennen', author: WOKO, year: 2021, note: 'On the run: dodge the obstacles on the road with ← →. ESC = end.' },
  { file: 'mondlandung.bin', name: 'Mondlandung', author: WOKO, year: 2021, note: 'Steer the lander through the moon storm onto the pad with ← →.' },
  { file: 'opa_sinclair.bin', name: 'Opa Sinclair', author: WOKO, year: 2021, note: 'The bridge is broken: drop the plates from the helicopter with ↓.' },
  { file: 'entenjagd.bin', name: 'Entenjagd', author: WOKO, year: 2021, note: 'Duck hunt. Shoot with ↑, ENTER = next round, ESC = end.' },
  { file: 'bonk.bin', name: 'Bonk', author: WOKO, note: 'Catch Bonk (@) in the maze. Cursor keys.' },
  { file: 'skarabaeus.bin', name: 'Skarabäus', author: WOKO, note: 'Find the treasure in the pyramid and escape the hunters. Cursor keys, ENTER.' },
  { file: 'colormastermind.bin', name: 'Color-Mastermind', author: WOKO, note: 'Mastermind with colours. ↑ ↓ choose a colour, ENTER confirms.' },
  { file: 'bruecke.bin', name: 'Die Brücke', author: WOKO, note: 'Jump over the holes in the bridge with ↑.' },
  { file: 'skeet.bin', name: 'Skeet', author: WOKO, note: 'Hit ten clay pigeons. Fire with ↑, ENTER = start.' },
  { file: 'bomber.bin', name: 'Bomber', author: WOKO, note: 'Bomber pilot Paul: hit the target with ↓. ENTER = start.' },
  { file: 'pilot_paul.bin', name: 'Pilot Paul', author: WOKO, note: 'Drop the bomb with ↓. ENTER = start.' },
  { file: 'flieger.bin', name: 'Flugkünstler', author: WOKO, note: 'Land the plane on the carrier. ← → ↑, ENTER.' },
  { file: 'jumping.bin', name: 'Jumping', author: WOKO, note: 'Jump with ↑ and collect the money. ENTER, ESC = end.' },
  { file: 'aliens.bin', name: 'Aliens-Krieg', author: WOKO, note: 'Your gun moves up and down: shoot the alien ships with →. ESC = end.' },
  { file: 'bowling.bin', name: 'Bowling', author: WOKO, note: 'Bowl with ↑, ENTER = next.' },
  { file: '17und4.bin', name: '17 und 4', author: WOKO, note: 'The card game (blackjack) against the computer. ↑ ↓, ESC.' },
  { file: 'wuerfel.bin', name: 'Würfelspiel', author: WOKO, year: 2020, note: 'Dice against the computer: ↑ ↓ choose the target, ENTER.' },
  { file: 'tropfen.bin', name: 'Tropfen fangen', author: WOKO, year: 2016, note: 'Catch the water drops with ← →: ten per round, then the next round is faster. ENTER = end.' },
]

/** For the 2K system (he calls it the 4K system: 4 KByte RAM), same collection. */
const K2: SoftwareEntry[] = [
  { file: 'ballern.bin', name: 'Ballerspiel', author: WOKO, year: 2016, note: 'Your rocket (V) swings to and fro: hit the target (U) with ENTER. Ten hits, then the score. X = end.' },
  { file: 'bandit.bin', name: 'Einarmiger Bandit', author: WOKO, year: 2016, note: 'Slot machine: 2000 points to start, bet up to 1000 (digits, ENTER). Two equal numbers win. ENTER = next spin, X = end.' },
]

export const SOFTWARE: Partial<Record<SystemId, SoftwareEntry[]>> = { '2k': K2, es40: ES40 }

export function softwareFor(id: SystemId): SoftwareEntry[] {
  return SOFTWARE[id] ?? []
}

/** The memory image of a bundled program. */
export function softwareImage(id: SystemId, e: SoftwareEntry): ProgramImage {
  const bytes = fromBase64(SOFTWARE_FILES[`${id}/${e.file}`])
  return { ...parseProgramFile(e.file, bytes, BASIC_START), name: e.name }
}
