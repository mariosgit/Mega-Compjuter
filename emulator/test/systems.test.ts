import { describe, expect, test } from 'vitest'
import { Emulator } from '../src/emu/runner'
import { SYSTEMS, type SystemId } from '../src/emu/systems'
import { LevelKeyMapper } from '../src/emu/keyboard'
import { listingToLetters } from '../src/emu/basic'
import { BUSY_CYCLES, FRAME_CYCLES, Video6K } from '../src/emu/video6k'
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
    // a BASIC program that keeps a buffer at 8080h needs RAM down to there
    const buf = Uint8Array.from('\x80\x0aLZ=%8080;C%830\r', (c) => c.charCodeAt(0))
    expect(parseProgramFile('game.bin', buf).usesFrom).toBe(0x8080)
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

  test('Eier-Hannes: HIDEPLAYER puts the background back (no white blocks)', () => {
    const { emu, m, run } = boot('es40')
    const img = softwareImage('es40', softwareFor('es40').find((e) => e.name === 'Eier-Hannes')!)
    expect(img.usesFrom).toBe(0x8080) // Z=%8080: background under the egg
    emu.loadImage(img)
    emu.startImage(img)
    run(8)
    // the cage is light blue (3) with black chutes; white only where an egg or the basket is.
    // With 8 KByte the buffer at 8080h reads back FFh: ~2800 white pixels.
    let white = 0
    for (let y = 60; y < 150; y++) for (let x = 50; x < 180; x++) if (m.video6k!.colorBits(x, y) === 15) white++
    expect(white).toBeLessThan(300)
  }, 30000)

  /** Eier-Hannes with a watch on the player routines: is the egg on screen right now? */
  function watchPlayers(mode: 'original' | 'steady') {
    const b = boot('es40')
    b.m.video6k!.setMode(mode)
    const img = softwareImage('es40', softwareFor('es40').find((e) => e.name === 'Eier-Hannes')!)
    b.emu.loadImage(img)
    b.emu.startImage(img)
    b.run(6)
    const cpu = b.m.cpu
    const state = { drawn: false, moves: 0 }
    const step = cpu.step.bind(cpu)
    cpu.step = () => {
      if (cpu.pc === 0x1f6b) { state.drawn = true; state.moves++ } // SHOWPLAYER returns
      else if (cpu.pc === 0x1f92) state.drawn = false // HIDEPLAYER restores the first byte (after the P32 wait)
      return step()
    }
    return { ...b, state }
  }

  test("'original': with the P32 wait every move of a player is on the TV for at least one frame", () => {
    const { emu, m, state } = watchPlayers('original')
    let frame = Math.floor(m.cpu.totalCycles / FRAME_CYCLES)
    let seen = 0
    let counted = -1
    const start = m.cpu.totalCycles
    while (m.cpu.totalCycles - start < 4 * CPU_HZ) {
      emu.player.run(0.001)
      const f = Math.floor(m.cpu.totalCycles / FRAME_CYCLES)
      if (f !== frame) {
        frame = f
        if (state.drawn && counted !== state.moves) { seen++; counted = state.moves }
      }
    }
    expect(state.moves).toBeGreaterThan(30)
    expect(seen).toBeGreaterThanOrEqual(state.moves - 1)
  }, 30000)

  test("Autorennen: 'steady' always shows the car, and the obstacles too", () => {
    const watch = (mode: 'original' | 'steady') => {
      const { emu, m } = boot('es40')
      const v = m.video6k!
      v.setMode(mode)
      const img = softwareImage('es40', softwareFor('es40').find((e) => e.name === 'Autorennen')!)
      emu.loadImage(img)
      emu.startImage(img)
      emu.player.run(5)
      // the car as SHOWPLAYER left it (X, Y in 4Eh/50h), and the one before (the TV is a frame behind)
      const r = m.cpu.regs
      type Car = { offs: number[]; bytes: number[] }
      let car: Car | null = null
      let before: Car | null = null
      const step = m.cpu.step.bind(m.cpu)
      m.cpu.step = () => {
        if (m.cpu.pc === 0x1f6b) {
          const x = (r[0x4e] << 8) | r[0x4f]
          const y = (r[0x50] << 8) | r[0x51]
          const offs = Array.from({ length: 48 }, (_, i) => Video6K.offset(x, y + Math.floor(i / 3)) + (i % 3))
          before = car
          car = { offs, bytes: offs.map((o) => v.planes[2][o]) } // the car is in the G plane
        }
        return step()
      }
      let withCar = 0
      let obstacles = 0
      const frames = 4 * 60
      for (let i = 0; i < frames; i++) {
        emu.player.run(1 / 60)
        const pic = v.picture(m.cpu.totalCycles).planes
        const shows = (c: Car | null) => !!c && c.offs.every((o, k) => pic[2][o] === c.bytes[k])
        if (shows(car) || shows(before)) withCar++
        let red = 0 // obstacles: red on the road
        for (let y = 45; y < 145; y++) for (let x = 140; x < 192; x++) if (Video6K.colorBitsIn(pic, x, y) === 8) red++
        if (red) obstacles++
      }
      return { withCar: withCar / frames, obstacles: obstacles / frames }
    }
    const original = watch('original')
    const steady = watch('steady')
    expect(original.withCar).toBeLessThan(0.6) // the game erases the car for most of its loop
    expect(steady.withCar).toBeGreaterThan(0.95)
    expect(original.obstacles).toBeGreaterThan(0.2)
    expect(steady.obstacles).toBeGreaterThan(original.obstacles * 0.7)
  }, 30000)

  test('typing in or loading a program counts as a load (the keyboard badge changes)', () => {
    const { emu } = boot('es40')
    const n = emu.loads
    emu.loadListing('10 PRINT "A"')
    emu.typeListing('10 PRINT "B"', true)
    emu.loadImage(softwareImage('es40', softwareFor('es40')[0]))
    expect(emu.loads).toBe(n + 3)
  })

  test('both display modes run games at the same speed (the P32 wait stays)', () => {
    const moves = (mode: 'original' | 'steady') => {
      const { emu, m } = boot('es40')
      m.video6k!.setMode(mode)
      const img = softwareImage('es40', softwareFor('es40').find((e) => e.name === 'Ball')!)
      emu.loadImage(img)
      emu.startImage(img)
      emu.player.run(5)
      let n = 0
      const step = m.cpu.step.bind(m.cpu)
      m.cpu.step = () => {
        if (m.cpu.pc === 0x1f00) n++
        return step()
      }
      emu.player.run(4)
      return n
    }
    const original = moves('original')
    const steady = moves('steady')
    expect(original).toBeGreaterThan(20)
    expect(Math.abs(steady - original)).toBeLessThanOrEqual(original * 0.1)
  }, 30000)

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

  const bundled = (['2k', 'es23', 'es40'] as const).flatMap((id) => softwareFor(id).map((e) => [`${id} ${e.name}`, id, e] as const))
  test.each(bundled)('bundled software: %s starts and draws', (_, id, e) => {
    const { emu, m, run } = boot(id)
    const img = softwareImage(id, e)
    expect(img.kind).toBe('basic')
    expect(emu.loadImage(img).fits).toBe(true)
    // games that keep player buffers at 8000h and up get the 32 KByte machine they were written on
    if (img.usesFrom !== undefined) expect(0x10000 - m.ramSize).toBeLessThanOrEqual(img.usesFrom)
    expect(emu.readProgram()).not.toBeNull() // the program is in RAM
    expect(emu.startImage(img)).toBe(true)
    run(6)
    expect(m.cpu.lastIllegal).toBe(-1)
    if (id === 'es40') {
      expect(m.screenText()!.split('\n').some((l) => /^E\d/.test(l.trim()))).toBe(false)
      // something besides the background colour is on the screen
      let other = 0
      for (let y = 0; y < 192; y += 4) for (let x = 0; x < 320; x += 4) if (m.video6k!.colorBits(x, y) !== 2) other++
      expect(other).toBeGreaterThan(10) // a few text lines at least
    } else {
      // the game's title or board, not the editor: plenty of lit pixels
      let lit = 0
      for (let y = 0; y < m.height; y++) for (let x = 0; x < m.width; x++) if (m.pixel(x, y)) lit++
      expect(lit).toBeGreaterThan(150)
    }
  })

})
