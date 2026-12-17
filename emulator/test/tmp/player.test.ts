import { it } from 'vitest'
import { Emulator } from '../../src/emu/runner'
import { SYSTEMS } from '../../src/emu/systems'

function boot() {
  const emu = new Emulator(undefined, SYSTEMS.es40)
  const run = (s: number) => { for (let i = 0; i < s / 0.01; i++) { emu.player.run(0.01); emu.deck.update() } }
  run(2)
  return { emu, m: emu.machine, run }
}

for (const [bg, v] of [[3, 1], [3, 3], [2, 3], [3, 12], [12, 12], [7, 3]]) {
  it(`bg ${bg} V=${v}`, () => {
    const { emu, m, run } = boot()
    for (let i = 0; i < 48; i++) m.poke(0xf400 + i, i % 3 === 2 ? 0 : 0xff) // solid 16x16
    const sel: string[] = []
    const vb = m.video6k!
    const orig = vb.select.bind(vb)
    let rec = false
    vb.select = (a: number) => { if (rec) sel.push(a.toString(16)); orig(a) }
    emu.loadListing(`10 PROC PTC[12];LET A=40
20 LET V=40,W=A,X=100,Y=A,Z=${bg};CALL %17F7;LET A=A+1;IF A<80 THEN GOTO 20
30 LET V=${v},W=%F400,X=50,Y=50,Z=%F440;CALL %830
40 WAIT 300
50 LET V=${v},W=%F400,X=50,Y=50,Z=%F440;CALL %833
60 END`)
    emu.typeText('R\n')
    const px = () => { const c = new Map<number, number>(); for (let y = 46; y < 70; y++) for (let x = 46; x < 70; x++) { const b = vb.colorBits(x, y); c.set(b, (c.get(b) ?? 0) + 1) } return [...c].map(([k, n]) => `${k}:${n}`).join(' ') }
    let shown = ''
    for (let t = 0; t < 60; t++) { run(0.1); if (!rec && m.peek(0xf440) !== 0 || t === 3) rec = true; if (t === 25) shown = px() }
    console.log(`bg ${bg} V=${v}  shown: ${shown}   after hide: ${px()}   selects: ${[...new Set(sel)].join(',')}   ${m.screenText()!.split('\n').filter(Boolean).slice(-6).join(' | ')}`)
  }, 30000)
}
