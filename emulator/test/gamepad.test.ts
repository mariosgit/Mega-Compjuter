import { afterEach, describe, expect, test, vi } from 'vitest'
import { Emulator } from '../src/emu/runner'
import { SYSTEMS } from '../src/emu/systems'
import { PadKeys, anyPadConnected, padMapFor, padTaps, readPads, touchScreen, type PadButton } from '../src/gamepad'
import { SOFTWARE, softwareFor } from '../src/software'

/** A fake standard-layout pad on navigator.getGamepads. */
function fakePad(pressed: number[], axes = [0, 0, 0, 0], mapping = 'standard') {
  const pad = {
    connected: true,
    mapping,
    axes,
    buttons: Array.from({ length: 17 }, (_, i) => ({ pressed: pressed.includes(i), value: pressed.includes(i) ? 1 : 0 })),
  }
  vi.stubGlobal('navigator', { getGamepads: () => [pad, null] })
}

describe('gamepad', () => {
  afterEach(() => vi.unstubAllGlobals())

  test('standard buttons, the left stick and a hat switch become buttons', () => {
    fakePad([0, 9, 14])
    expect([...readPads()].sort()).toEqual(['a', 'left', 'start'])
    fakePad([], [0.9, -0.8, 0, 0])
    expect([...readPads()].sort()).toEqual(['right', 'up'])
    fakePad([], [0, 0, 0, 0, 0, 0, -1, 1], 'xinput')
    expect([...readPads()].sort()).toEqual(['down', 'left'])
  })

  test('touch buttons by default only on touch screens without a gamepad', () => {
    vi.stubGlobal('navigator', { maxTouchPoints: 5, getGamepads: () => [null] })
    expect(touchScreen()).toBe(true)
    expect(anyPadConnected()).toBe(false)
    vi.stubGlobal('navigator', { maxTouchPoints: 0 })
    vi.stubGlobal('matchMedia', () => ({ matches: false }))
    expect(touchScreen()).toBe(false)
    vi.stubGlobal('matchMedia', (q: string) => ({ matches: q === '(any-pointer: coarse)' }))
    expect(touchScreen()).toBe(true)
    fakePad([])
    expect(anyPadConnected()).toBe(true)
  })

  test('default keys, with the games\' own buttons on top', () => {
    expect(padMapFor('es40')).toMatchObject({ left: 'left', a: 'enter', b: 'up', select: 'esc' })
    expect(padMapFor('2k').select).toBe('X')
    const eier = softwareFor('es40').find((e) => e.name === 'Eier-Hannes')!
    expect(padMapFor('es40', eier.pad)).toMatchObject({ up: 'A', down: 'Y', rb: 'K', a: 'M', select: 'esc' })
  })

  test('every key a game uses exists on its keyboard', () => {
    for (const [id, games] of Object.entries(SOFTWARE)) {
      const emu = new Emulator(undefined, SYSTEMS[id as keyof typeof SYSTEMS])
      for (const g of games!) {
        for (const [b, k] of Object.entries(padMapFor(emu.profile.id, g.pad))) {
          expect(padTaps(emu.keys, k!).length, `${g.name}: ${b} = ${k}`).toBeGreaterThan(0)
        }
      }
    }
  })

  test('the last button pressed wins; letting it go brings back the one still held', () => {
    const log: string[] = []
    const keys = new PadKeys((b) => {
      log.push(`+${b}`)
      return () => log.push(`-${b}`)
    })
    const all = () => true
    const press = (...b: PadButton[]) => keys.update(new Set(b), all)
    press('left')
    press('left', 'a')
    press('left')
    press()
    expect(log).toEqual(['+left', '-left', '+a', '-a', '+left', '-left'])
  })

  test('ESC (end of game) reaches the ES 4.0 keyboard matrix', () => {
    const emu = new Emulator(undefined, SYSTEMS.es40)
    emu.player.run(2)
    const release = emu.hold(padTaps(emu.keys, 'esc'))
    emu.player.run(0.05)
    expect([...emu.machine.keyCols].some((c) => c !== 0)).toBe(true)
    release()
    emu.player.run(0.3)
    expect([...emu.machine.keyCols].every((c) => c === 0)).toBe(true)
  })
})
