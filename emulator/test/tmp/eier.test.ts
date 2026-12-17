import { it } from 'vitest'
import { Emulator } from '../../src/emu/runner'
import { SYSTEMS } from '../../src/emu/systems'
import { softwareFor, softwareImage } from '../../src/software'
import { PALETTE_6K } from '../../src/emu/video6k'
import { writeFileSync } from 'node:fs'
const S = '/tmp/claude-1000/-home-mario-DevelSelf-Arduino-CompJU-TEr/2225dd87-f141-427c-b04c-cf5b33d10dfe/scratchpad/'
it('eier', () => {
  const emu = new Emulator(undefined, SYSTEMS.es40)
  const run = (s: number) => { for (let i = 0; i < s / 0.01; i++) { emu.player.run(0.01); emu.deck.update() } }
  run(1)
  const img = softwareImage('es40', softwareFor('es40').find((e) => e.name === 'Eier-Hannes')!)
  emu.loadImage(img); emu.startImage(img)
  const vb = emu.machine.video6k!
  const ppm = (name: string) => {
    const h = `P6 320 192 255\n`; const b = Buffer.alloc(320 * 192 * 3)
    for (let y = 0; y < 192; y++) for (let x = 0; x < 320; x++) { const c = PALETTE_6K[vb.colorBits(x, y)]; b.set(c, (y * 320 + x) * 3) }
    writeFileSync(S + name, Buffer.concat([Buffer.from(h), b]))
  }
  const hist = () => { const c = new Map<number, number>(); for (let y = 60; y < 150; y++) for (let x = 50; x < 180; x++) { const k = vb.colorBits(x, y); c.set(k, (c.get(k) ?? 0) + 1) } return [...c].sort((a, b) => b[1] - a[1]).map(([k, n]) => `${k}:${n}`).join(' ') }
  // log player calls: PC at 0830/0833 with V (regs %6x? BASIC vars) -> read from RAM vars
  run(8); ppm('eier_a.ppm'); console.log('t8 ', hist())
  run(20); ppm('eier_b.ppm'); console.log('t28', hist())
}, 60000)
