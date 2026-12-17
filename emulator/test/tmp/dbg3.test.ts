import { it } from 'vitest'
import { Emulator } from '../../src/emu/runner'
import { SYSTEMS } from '../../src/emu/systems'
it('dbg', () => {
  const emu = new Emulator(undefined, SYSTEMS.es40)
  const run = (s: number) => { for (let i = 0; i < s / 0.01; i++) { emu.player.run(0.01); emu.deck.update() } }
  run(2)
  const r = emu.loadListing(`10 PROC PTC[12];LET A=40
20 LET V=40,W=A,X=100,Y=A,Z=3;CALL %17F7;LET A=A+1;IF A<80 THEN GOTO 20
60 END`)
  console.log(JSON.stringify(r), emu.readProgram())
  emu.typeText('R\n'); run(5)
  console.log(JSON.stringify(emu.machine.screenText().slice(0,80)), emu.machine.video6k!.colorBits(60,60))
})
