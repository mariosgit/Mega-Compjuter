import { it } from 'vitest'
import { Emulator } from '../../src/emu/runner'
import { SYSTEMS } from '../../src/emu/systems'
import { softwareFor, softwareImage } from '../../src/software'
import { writeFileSync } from 'node:fs'
it('list', () => {
  const emu = new Emulator(undefined, SYSTEMS.es40)
  const e = softwareFor('es40').find((x) => x.name === 'Eier-Hannes')!
  const img = softwareImage('es40', e)
  emu.loadImage(img)
  writeFileSync('/tmp/claude-1000/-home-mario-DevelSelf-Arduino-CompJU-TEr/2225dd87-f141-427c-b04c-cf5b33d10dfe/scratchpad/eier.txt', emu.readProgram() ?? 'null')
})
