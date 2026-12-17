// Program files for the RAM: plain memory images (.bin, .tiny) and the KC format (.jtc) that
// JTCEMU and the hc-ddr.hucki.net archives use.

/** A block of bytes for the RAM and how to start it. */
export interface ProgramImage {
  name: string
  /** Load address. */
  addr: number
  bytes: Uint8Array
  /** 'basic': a BASIC program at E000h, started with RUN; 'mc': machine code, started at `start`. */
  kind: 'basic' | 'mc'
  start: number
  /** Lowest RAM address the program uses besides its own bytes (e.g. buffers at 8000h), if lower. */
  usesFrom?: number
}

/** BASIC program start after reset (registers 06h/07h). */
export const BASIC_START = 0xe000

/**
 * A BASIC program begins with a line header: line number with bit 15 set, then a keyword letter
 * (the RAM format of TINY-MP-BASIC). Machine code at E000h usually starts with an opcode instead.
 */
export function looksLikeBasic(bytes: Uint8Array): boolean {
  if (bytes.length < 4 || !(bytes[0] & 0x80)) return false
  const num = ((bytes[0] & 0x7f) << 8) | bytes[1]
  return num > 0 && bytes[2] >= 0x41 && bytes[2] <= 0x5a
}

/**
 * Lowest address in 8000h-DFFFh that a BASIC program names as a constant (`%8080`). Games keep
 * buffers there, e.g. the background under a player (SHOWPLAYER saves it at Z): the machine needs
 * RAM down to that address, or HIDEPLAYER puts back FFh (white blocks).
 */
export function basicUsesFrom(bytes: Uint8Array): number | undefined {
  const text = String.fromCharCode(...bytes)
  let low: number | undefined
  for (const m of text.matchAll(/%([0-9A-F]{4})/g)) {
    const a = parseInt(m[1], 16)
    if (a >= 0x8000 && a < BASIC_START && (low === undefined || a < low)) low = a
  }
  return low
}

function image(name: string, addr: number, bytes: Uint8Array, start: number): ProgramImage {
  const basic = addr === BASIC_START && looksLikeBasic(bytes)
  const usesFrom = basic ? basicUsesFrom(bytes) : undefined
  return { name, addr, bytes, kind: basic ? 'basic' : 'mc', start, ...(usesFrom !== undefined && { usesFrom }) }
}

/**
 * Read a program file. KC files (.jtc) carry name, load and end address (and an optional start
 * address) in a 128-byte header. Other files are raw images for `addr` (default E000h).
 */
export function parseProgramFile(fileName: string, data: Uint8Array, addr = BASIC_START): ProgramImage {
  const base = fileName.replace(/\.[^.]*$/, '')
  if (/\.jtc$/i.test(fileName) && data.length > 0x80) {
    const args = data[0x10]
    const load = data[0x11] | (data[0x12] << 8)
    const end = data[0x13] | (data[0x14] << 8)
    const start = args >= 3 ? data[0x15] | (data[0x16] << 8) : load
    // the end address is inclusive in some files, exclusive in others: the data length decides
    const length = Math.min(data.length - 0x80, end >= load ? end - load + 1 : data.length - 0x80)
    const bytes = data.slice(0x80, 0x80 + length)
    const name = String.fromCharCode(...data.subarray(0, 11)).replace(/[\0 ]+$/, '') || base
    return image(name, load, bytes, start)
  }
  return image(base, addr, data.slice(), addr)
}

export function fromBase64(s: string): Uint8Array {
  const bin = atob(s)
  const out = new Uint8Array(bin.length)
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i)
  return out
}

export const hex4 = (n: number) => n.toString(16).toUpperCase().padStart(4, '0')
