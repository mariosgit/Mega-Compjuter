import { describe, expect, test } from 'vitest'
import { SYSTEMS } from '../src/emu/systems'
import { LevelKeyMapper } from '../src/emu/keyboard'
import { listingToLetters } from '../src/emu/basic'
import { BUSY_CYCLES, FRAME_CYCLES, Video6K } from '../src/emu/video6k'
import type { Tape } from '../src/emu/tape'
import { examplesFor } from '../src/examples'
import { CPU_HZ } from '../src/emu/ub8830'
import { boot } from './helpers'

describe('BASIC in letter form (ES 2.3 / ES 4.0 editor)', () => {
  test('keywords become letters, THEN becomes ;, ES 2.3 pads the line number', () => {
    const l = '10 PRINT "HI"\n20 IF A>4 THEN LET A=0;GOTO 10'
    expect(listingToLetters(l).lines).toEqual(['10P"HI"', '20FA>4;LA=0;G10'])
    expect(listingToLetters(l, 5).lines[0]).toBe('00010P"HI"')
  })
})

describe('6K video board', () => {
  test('plane select, write to active planes, read = AND of active planes', () => {
    const v = new Video6K()
    v.select(0x6000 | 0xe0) // A4 = 0: only V active
    v.write(0, 0xf0)
    v.select(0x6000 | 0x70) // A7 = 0: only R active
    v.write(0, 0x3c)
    v.select(0x6000 | 0x60) // V and R active
    expect(v.read(0)).toBe(0xf0 & 0x3c)
    v.select(0x6000 | 0xf0) // none active
    expect(v.read(0)).toBe(0xff)
    // pixel 2 has V and R on: colour bits 1001
    expect(v.colorBits(2, 0)).toBe(0b1001)
    expect(v.colorBits(0, 0)).toBe(0b0001)
    expect(v.colorBits(6, 0)).toBe(0)
  })

  test("'original': P32 busy while the picture is drawn, the TV shows the memory as it was when the frame began", () => {
    const v = new Video6K()
    v.setMode('original')
    expect(v.busy(0)).toBe(true)
    expect(v.busy(BUSY_CYCLES - 1)).toBe(true)
    expect(v.busy(BUSY_CYCLES)).toBe(false)
    expect(v.busy(FRAME_CYCLES + 10)).toBe(true)
    v.select(0x6000 | 0xe0) // V
    v.write(0, 0x80, 100) // frame 0
    const f1 = FRAME_CYCLES
    v.write(0, 0x40, f1 + 100) // frame 1 begins with 80h
    v.write(0, 0x20, f1 + 200)
    let pic = v.picture(f1 + 300)
    expect(pic.planes[0][0]).toBe(0x00) // frame 0 began before the first write
    pic = v.picture(f1 + 400)
    expect(pic.planes[0][0]).toBe(0x80) // frame 1 began with 80h
    const s = pic.stamp
    pic = v.picture(2 * FRAME_CYCLES + 1)
    expect(pic.planes[0][0]).toBe(0x20) // frame 2
    expect(pic.stamp).not.toBe(s)
    expect(v.planes[0][0]).toBe(0x20)
  })

  test("'steady': same P32 timing; an erased player stays on the TV until it is drawn again", () => {
    const v = new Video6K()
    expect(v.mode).toBe('steady') // the default
    expect(v.busy(0)).toBe(true)
    expect(v.busy(BUSY_CYCLES)).toBe(false)
    const F = FRAME_CYCLES
    const tv = (cycle: number) => {
      let pic = v.picture(cycle)
      for (let next = v.picture(cycle); next.stamp !== pic.stamp; next = v.picture(cycle)) pic = next
      return pic.planes[0]
    }
    const far = Video6K.offset(200, 150)
    v.select(0x6000 | 0xe0) // V plane
    v.write(0, 0x80, 100) // the player at (0, 0)
    v.write(far, 0x11, 200) // something else
    v.hidePlayer(0x8080, 0, 0, F + 100) // HIDEPLAYER
    v.write(0, 0x00, F + 200)
    v.write(far, 0x22, F + 300) // the rest of the picture goes on
    let t = tv(2 * F + 10)
    expect(t[0]).toBe(0x80)
    expect(t[far]).toBe(0x22)
    v.playerDrawing() // SHOWPLAYER at (64, 0), across a frame
    v.write(8, 0x80, 2 * F + 200)
    t = tv(3 * F + 10)
    expect([t[0], t[8]]).toEqual([0x80, 0x00]) // no half-drawn player on the TV
    v.playerShown(0x8080)
    t = tv(4 * F + 10)
    expect([t[0], t[8]]).toEqual([0x00, 0x80])
    // a player that never comes back is let go
    v.hidePlayer(0x9000, 64, 0, 4 * F + 100)
    v.write(8, 0x00, 4 * F + 200)
    expect(tv(5 * F + 10)[8]).toBe(0x80)
    expect(tv(4 * F + CPU_HZ)[8]).toBe(0x00)
  })

  test('three pixel lines per 128-byte block', () => {
    expect(Video6K.offset(0, 0)).toBe(0)
    expect(Video6K.offset(8, 1)).toBe(41)
    expect(Video6K.offset(0, 3)).toBe(128)
    expect(Video6K.offset(319, 191)).toBe(63 * 128 + 2 * 40 + 39)
  })
})

describe.each(['es23', 'es40'] as const)('%s', (id) => {
  test('boots with its banner, no illegal opcode, picture on', () => {
    const { m, text } = boot(id)
    expect(text()[0]).toContain(SYSTEMS[id].banner)
    expect(m.cpu.lastIllegal).toBe(-1)
    expect(m.screenOn).toBe(true)
  })

  test('key tables come from the ROM', () => {
    const { emu } = boot(id)
    const k = emu.keys as LevelKeyMapper
    expect(k).toBeInstanceOf(LevelKeyMapper)
    // a quote needs a shift key held with the digit
    expect(k.tapsForChar('"')[0].keys).toHaveLength(2)
    expect(k.tapsForChar('P')[0].keys).toHaveLength(1)
    expect(k.special('enter')[0].keys).toHaveLength(1)
  })

  test('a typed program reads back from RAM and runs', () => {
    const { emu, type, run, text } = boot(id)
    const listing = '10 PRINT "HALLO"\n20 IF 1=1 THEN PRINT "JA"\n30 END'
    expect(emu.typeListing(listing, true)).toEqual([])
    while (emu.player.pending) run(0.2)
    run(1)
    expect(emu.readProgram()).toBe(listing)
    type('R\n')
    run(1)
    expect(text().slice(-3, -1)).toEqual(['HALLO', 'JA'])
  })

  test('SAVE to the virtual tape (FSK), NEW, LOAD it back', () => {
    const { emu, run, type } = boot(id)
    let tape: Tape | null = null
    emu.onTapeRecorded = (t) => {
      tape = t
    }
    emu.loadListing('10 PRINT "TAPE"\n20 GOTO 10')
    const before = emu.readProgram()
    emu.deck.record()
    type('S\n')
    let lit = false
    for (let t = 0; !tape && t < 30; t++) {
      run(1)
      lit ||= emu.deck.isRecording
    }
    expect(lit).toBe(true) // the recorder shows the SAVE
    expect(tape).not.toBeNull()
    expect(tape!.system).toBe(id)
    expect(tape!.program).toBe(before)
    expect(emu.deck.armed).toBe(false) // one SAVE per Record
    type('N\n')
    expect(emu.readProgram()).toBeNull()
    type('L\n')
    emu.deck.play(tape!)
    for (let t = 0; emu.deck.isPlaying && t < 30; t++) run(1)
    expect(emu.deck.isPlaying).toBe(false)
    expect(emu.readProgram()).toBe(before)
  }, 60000)

  test('an empty SAVE is noted as empty; a long beep is no tape', () => {
    const { emu, run, type } = boot(id)
    const tapes: Tape[] = []
    emu.onTapeRecorded = (t) => tapes.push(t)
    emu.deck.record()
    type('S\n')
    for (let t = 0; !tapes.length && t < 30; t++) run(1)
    expect(tapes.map((t) => t.program)).toEqual([''])
    // the beeper is on the cassette pin too: 3 s of plain tone (e.g. the load-error beep) without data
    emu.deck.record()
    const t0 = emu.machine.cpu.totalCycles
    run(3.5)
    for (let t = t0; t < t0 + 3 * CPU_HZ; t += 400) emu.machine.tapeOutEdges.push(t)
    run(2)
    expect(tapes).toHaveLength(1)
    expect(emu.deck.armed).toBe(true) // still waiting for a real SAVE
  }, 60000)

  test('without Record a SAVE is only heard; Record during the leader still gets all of it', () => {
    const { emu, run, type } = boot(id)
    const tapes: Tape[] = []
    emu.onTapeRecorded = (t) => tapes.push(t)
    emu.loadListing('10 PRINT "TAPE"')
    type('S\n')
    let heard = false
    for (let t = 0; t < 14; t++) {
      run(1)
      heard ||= emu.deck.hearing
      expect(emu.deck.isRecording).toBe(false)
    }
    expect(heard).toBe(true) // the UI says "press Record"
    expect(tapes).toHaveLength(0)
    // SAVE again, press Record 2 s into the 5 s leader
    type('S\n')
    run(2)
    expect(emu.deck.hearing).toBe(true)
    emu.deck.record()
    for (let t = 0; !tapes.length && t < 30; t++) run(1)
    expect(tapes).toHaveLength(1)
    type('N\n')
    type('L\n')
    emu.deck.play(tapes[0])
    for (let t = 0; emu.deck.isPlaying && t < 30; t++) run(1)
    expect(emu.readProgram()).toBe('10 PRINT "TAPE"')
  }, 60000)

  test('a tape starts at its leader; older tapes with the key beep in front still load', () => {
    const { emu, run, type } = boot(id)
    const tapes: Tape[] = []
    emu.onTapeRecorded = (t) => tapes.push(t)
    emu.loadListing('10 PRINT "A"')
    emu.deck.record()
    type('S\n')
    for (let t = 0; !tapes.length && t < 20; t++) run(1)
    const segs = tapes[0].segments
    expect(segs[0]).toBe(CPU_HZ / 2) // silence, then the steady leader
    expect(segs.slice(1, 100).every((d) => d > 150 && d < 470)).toBe(true)
    // as tapes were recorded before: the RET beep (half waves close to a "1" bit), 0.2 s, then the leader
    const old: Tape = { ...tapes[0], segments: [...Array(60).fill(1178), 862256, ...Array(30).fill(1178), 12150, ...segs.slice(1)] }
    for (const wait of [0, 0.77]) {
      type('N\n')
      type('L\n')
      run(wait)
      emu.deck.play(old)
      for (let t = 0; emu.deck.isPlaying && t < 30; t++) run(1)
      run(1)
      expect(emu.readProgram(), `wait ${wait}`).toBe('10 PRINT "A"')
    }
  }, 60000)

  test('every example for this system runs without an error message', () => {
    for (const ex of examplesFor(id)) {
      const { emu, run, type, text } = boot(id)
      expect(emu.loadListing(ex.listing).errors, ex.name).toEqual([])
      type('R\n')
      run(8)
      expect(text().some((l) => /^E\d/.test(l)), `${ex.name}: ${text().join(' | ')}`).toBe(false)
      expect(emu.machine.cpu.lastIllegal, ex.name).toBe(-1)
    }
  }, 120000)
})

describe('ROM graphics', () => {
  test('ES 2.3: DRAW and PLOT (Z = 0 is white), 128 x 128, origin top left', () => {
    const { emu, m, type, run } = boot('es23')
    emu.loadListing('10 PROC PTC[12];LET Z=0,V=0,W=0,X=127,Y=127;CALL %17F7\n20 LET X=100,Y=20;CALL %17FD;CALL %17F4')
    type('R\n')
    run(2)
    for (const p of [5, 64, 127]) expect(m.pixel(p, p)).toBe(true)
    expect(m.pixel(100, 20)).toBe(true)
    expect(m.pixel(20, 100)).toBe(false)
  })

  test('ES 4.0: PLOT puts colour Z into the planes (bit 0 V, 1 B, 2 G, 3 R)', () => {
    const { emu, m, type, run } = boot('es40')
    emu.loadListing('10 PROC PTC[12];LET Y=100,X=10,Z=12;CALL %17FD;LET X=20,Z=15;CALL %17FD;CALL %17F4')
    type('R\n')
    run(2)
    const v = m.video6k!
    expect(v.colorBits(10, 100)).toBe(12)
    expect(v.colorBits(20, 100)).toBe(15)
    expect(v.colorBits(30, 100)).toBe(2) // background: blue
    expect(m.rgb(20, 100)).toEqual([255, 255, 255])
  })
})
