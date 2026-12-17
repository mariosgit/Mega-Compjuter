import { useEffect, useRef } from 'react'
import type { Emulator } from '../emu/runner'
import { PALETTE_6K, Video6K } from '../emu/video6k'

/**
 * The TV picture. Mono systems (2K: 64 x 64 at FE00h, ES 2.3: 128 x 128 at F800h) glow in
 * bluish white on a B/W TV; the 6K system (ES 4.0) shows its four colour planes, 320 x 192.
 */
export function Screen({ emu }: { emu: Emulator }) {
  const canvas = useRef<HTMLCanvasElement>(null)
  const m = emu.machine
  const { width: W, height: H, id } = { width: m.width, height: m.height, id: emu.profile.id }

  useEffect(() => {
    const c = canvas.current
    if (!c) return
    const ctx = c.getContext('2d')
    if (!ctx) return
    const img = ctx.createImageData(W, H)
    const on = parse(getComputedStyle(c).getPropertyValue('--phosphor')) ?? [226, 234, 255]
    const vbytes = (W * H) >> 3
    const base = emu.profile.vramBase
    let lastSig = ''

    const draw = () => {
      const m = emu.machine
      const lit = m.screenOn
      // cheap change detection: skip the redraw if the picture memory and power state are unchanged
      let sig = lit ? '1' : '0'
      const pic = m.video6k?.picture(m.cpu.totalCycles)
      if (pic) sig += pic.stamp
      else if (lit) for (let a = 0; a < vbytes; a++) sig += String.fromCharCode(m.peek(base + a))
      if (sig === lastSig) return
      lastSig = sig
      const d = img.data
      if (pic) {
        // 6K: the picture the TV shows (see Video6K.picture), not necessarily the memory right now
        for (let y = 0, i = 0; y < H; y++) {
          for (let x = 0; x < W; x++, i += 4) {
            const rgb = PALETTE_6K[Video6K.colorBitsIn(pic.planes, x, y)]
            d[i] = rgb[0]
            d[i + 1] = rgb[1]
            d[i + 2] = rgb[2]
            d[i + 3] = 255
          }
        }
        ctx.putImageData(img, 0, 0)
        return
      }
      for (let y = 0; y < H; y++) {
        for (let x = 0; x < W; x++) {
          const i = (y * W + x) * 4
          const rgb = m.rgb(x, y)
          if (rgb) {
            d[i] = rgb[0]
            d[i + 1] = rgb[1]
            d[i + 2] = rgb[2]
            d[i + 3] = 255
          } else {
            // unlit pixels stay transparent so only the phosphor glows
            d[i] = on[0]
            d[i + 1] = on[1]
            d[i + 2] = on[2]
            d[i + 3] = lit && m.pixel(x, y) ? 255 : 0
          }
        }
      }
      ctx.putImageData(img, 0, 0)
    }
    draw()
    return emu.subscribe(draw)
  }, [emu, W, H])

  return (
    <div className="tv" aria-label={`TV picture of the JU+TE computer, ${W} × ${H} pixels`}>
      <div className="tv-glass">
        <canvas ref={canvas} width={W} height={H} className={`tv-canvas tv-${id}`} />
      </div>
    </div>
  )
}

function parse(css: string): [number, number, number] | null {
  const m = /#([0-9a-f]{6})/i.exec(css.trim())
  if (!m) return null
  const v = parseInt(m[1], 16)
  return [(v >> 16) & 255, (v >> 8) & 255, v & 255]
}
