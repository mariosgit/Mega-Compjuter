import { Emulator } from '../src/emu/runner'
import { SYSTEMS, type SystemId } from '../src/emu/systems'

/** A powered-on machine of the given system, with helpers in emulated time. */
export function boot(id: SystemId) {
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
