import { describe, expect, test } from 'vitest'
import { Emulator } from '../src/emu/runner'
import { SYSTEMS, type SystemId } from '../src/emu/systems'
import { LevelKeyMapper } from '../src/emu/keyboard'
import { listingToLetters } from '../src/emu/basic'
import { Video6K } from '../src/emu/video6k'
import type { Tape } from '../src/emu/tape'
import { examplesFor } from '../src/examples'
import { CPU_HZ } from '../src/emu/ub8830'
import { parseProgramFile } from '../src/emu/programfile'
import { softwareFor, softwareImage } from '../src/software'

/** A powered-on machine of the given system, with helpers in emulated time. */
function boot(id: SystemId) {
  const emu = new Emulator(undefined, SYSTEMS[id])
  const run = (s: number) => {
    for (let i = 0; i < s / 0.01; i++) {
      emu.player.run(0.01)
      emu.deck.update()
    }
  }
  const type = (text: string) => {
    emu.typeText(text)
    while (emu.player.pending) run(0.1)
    run(0.5)
  }
  const text = () => emu.machine.screenText()!.split('\n').filter(Boolean)
  run(2)
  return { emu, m: emu.machine, run, type, text }
}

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
    type('S\n')
    for (let t = 0; !tapes.length && t < 30; t++) run(1)
    expect(tapes.map((t) => t.program)).toEqual([''])
    // the beeper is on the cassette pin too: 3 s of plain tone (e.g. the load-error beep) without data
    const t0 = emu.machine.cpu.totalCycles
    run(3.5)
    for (let t = t0; t < t0 + 3 * CPU_HZ; t += 400) emu.machine.tapeOutEdges.push(t)
    run(2)
    expect(tapes).toHaveLength(1)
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

describe('program files and bundled software', () => {
  test('a KC file (.jtc) carries name and load address; raw images are BASIC or machine code', () => {
    const body = [0x80, 0x0a, 0x50, 0x22, 0x48, 0x49, 0x22, 0x0d, 0x00] // 10 PRINT "HI"
    const jtc = new Uint8Array(0x80 + body.length)
    jtc.set([...'HALLO'].map((c) => c.charCodeAt(0)))
    jtc.set([2, 0x00, 0xe0, 0x08, 0xe0], 0x10)
    jtc.set(body, 0x80)
    const img = parseProgramFile('hallo.jtc', jtc)
    expect(img).toMatchObject({ name: 'HALLO', addr: 0xe000, kind: 'basic' })
    expect([...img.bytes]).toEqual(body)
    const mc = parseProgramFile('life_8.bin', new Uint8Array([0x31, 0x10, 0x8d, 0x80, 0x00]), 0x8000)
    expect(mc).toMatchObject({ addr: 0x8000, kind: 'mc', start: 0x8000 })
  })

  test('a machine-code image for 8000h switches to 32 KByte and starts with J8000', () => {
    const { emu, run } = boot('es40')
    const img = parseProgramFile('loop.bin', new Uint8Array([0x8d, 0x80, 0x00]), 0x8000) // JP 8000h
    const r = emu.loadImage(img)
    expect(r).toEqual({ switchedRam: 32768, fits: true })
    emu.startImage(img)
    while (emu.player.pending) run(0.1)
    run(0.5)
    expect(emu.machine.cpu.pc).toBeGreaterThanOrEqual(0x8000)
    expect(emu.machine.cpu.pc).toBeLessThan(0x8003)
  })

  test('game sounds (same pin as the tape) do not light the recorder', () => {
    const { emu, run } = boot('es40')
    let tapes = 0
    emu.onTapeRecorded = () => tapes++
    const img = softwareImage('es40', softwareFor('es40').find((e) => e.name === 'Pinguin')!)
    emu.loadImage(img)
    emu.startImage(img)
    let lit = false
    let edges = 0
    for (let t = 0; t < 15 * 4; t++) {
      const release = emu.hold(emu.keys.special((['enter', 'left', 'right', 'up', 'down'] as const)[t % 5]))
      for (let i = 0; i < 4; i++) {
        const n = emu.machine.tapeOutEdges.length
        run(0.05)
        edges += Math.max(0, emu.machine.tapeOutEdges.length - n)
        lit ||= emu.deck.isRecording
      }
      release()
      run(0.05)
    }
    expect(edges).toBeGreaterThan(500) // it did play sound
    expect(lit).toBe(false)
    expect(tapes).toBe(0)
  }, 60000)

  test.each(softwareFor('es40').map((e) => [e.name, e] as const))('ES 4.0 software: %s starts and draws', (_, e) => {
    const { emu, m, run } = boot('es40')
    const img = softwareImage('es40', e)
    expect(img.kind).toBe('basic')
    expect(emu.loadImage(img).fits).toBe(true)
    emu.startImage(img)
    run(6)
    expect(m.cpu.lastIllegal).toBe(-1)
    expect(m.screenText()!.split('\n').some((l) => /^E\d/.test(l.trim()))).toBe(false)
    // something besides the background colour is on the screen
    let other = 0
    for (let y = 0; y < 192; y += 4) for (let x = 0; x < 320; x += 4) if (m.video6k!.colorBits(x, y) !== 2) other++
    expect(other).toBeGreaterThan(10) // a few text lines at least
  })
})
