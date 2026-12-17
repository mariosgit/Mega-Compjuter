/**
 * Virtual cassette recorder for the 2K OS.
 *
 * SAVE writes a ~5 kHz tone on P36 (with P37 low) and keys it on and off; the
 * recorder's output is rectified so that P30 = 1 means "tone present" (on-off
 * keying, see J+T 11/1987 "Magnetband-Anschluss"). The OS starts with a 5 s leader.
 *
 * Recording: tone envelope from the edges of the cassette output, stored as
 * alternating durations in CPU cycles [on, off, on, off, ...].
 * Playback: P30 follows that envelope, evaluated at the exact cycle the CPU reads it.
 */
import type { JuTe } from './jtc'
import type { SystemId } from './systems'
import { CPU_HZ } from './ub8830'

/** Edges closer than this belong to the same tone burst (tone half period ~400). */
const TONE_GAP = 1200
/** Silence that ends an automatic recording. */
const END_SILENCE = CPU_HZ * 1.5

export interface Tape {
  id: string
  name: string
  created: number
  /** Alternating on/off durations in cycles, starting with "on". */
  segments: number[]
  /** System that wrote it (missing on tapes from before: 2K). Formats are not interchangeable. */
  system?: SystemId
  /** The BASIC program in RAM when it was recorded ('' = none); missing on older tapes. */
  program?: string
}

/**
 * ES 2.3 / ES 4.0 (FSK: 5 kHz leader, one cycle of 2 kHz = 1, 4 kHz = 0): the tape holds the raw
 * signal, as alternating durations of P36 high/low. A gap longer than this starts a new recording.
 */
const PHASE_BREAK = CPU_HZ / 4
/** A phase recording shorter than this is a key beep, not a SAVE (the leader alone is 5 s). */
const PHASE_MIN = CPU_HZ * 2
/** Half-wave length of a "1" bit (one cycle of 2 kHz), with margin. */
const PHASE_ONE_MIN = CPU_HZ / 4400
const PHASE_ONE_MAX = CPU_HZ / 3600
/**
 * SAVE leader: a steady ~5 kHz tone (half waves of ~250-400 cycles) for 5 s. Only a sound with
 * a leader that steady for this long counts as a recording; game sounds and beeps on the same
 * pin don't light the recorder and are not kept.
 */
const LEADER_MIN = 150
const LEADER_MAX = 470
const LEADER_SECONDS = 1

/**
 * Make a raw envelope tape-like: start at the leader (drops key clicks before it)
 * and give every burst its last half wave back (the envelope is measured from
 * edge to edge). Returns null if there is no leader (not a SAVE).
 */
function cleanUp(raw: number[], halfWave: number): number[] | null {
  let lead = -1
  for (let i = 0; i < raw.length; i += 2) {
    if (raw[i] > CPU_HZ) { lead = i; break }
  }
  if (lead < 0) return null
  const out = raw.slice(lead)
  const hw = Math.round(halfWave)
  for (let i = 0; i < out.length; i += 2) {
    out[i] += hw
    if (i + 1 < out.length) out[i + 1] = Math.max(1, out[i + 1] - hw)
  }
  return out
}

export class TapeDeck {
  /** Called when an automatic recording is complete. */
  onRecorded: ((tape: Tape) => void) | null = null
  /** Called when playback ends. */
  onPlaybackEnd: (() => void) | null = null

  private edgeIndex = 0
  private rec: { segments: number[]; burstStart: number; lastEdge: number; gapSum: number; gapN: number } | null = null

  private playing: { segments: number[]; start: number; idx: number; segEnd: number; on: boolean } | null = null

  /** 'phase': ES 2.3/4.0 raw signal; 'envelope': 2K tone present/absent. */
  readonly mode: 'envelope' | 'phase'
  private phaseRec: {
    start: number
    last: number
    segments: number[]
    /** Cycles of steady leader tone in a row; `leader` once that reached LEADER_SECONDS. */
    steady: number
    leader: boolean
  } | null = null

  constructor(private readonly machine: JuTe) {
    machine.tapeSource = (cycle) => this.levelAt(cycle)
    this.mode = machine.profile.tape
  }

  /** True once a SAVE leader tone is being recorded (key clicks alone don't count). */
  get isRecording(): boolean {
    if (this.mode === 'phase') return !!this.phaseRec?.leader
    const r = this.rec
    if (!r) return false
    const leader = CPU_HZ / 2
    if (r.lastEdge - r.burstStart > leader) return true
    for (let i = 0; i < r.segments.length; i += 2) if (r.segments[i] > leader) return true
    return false
  }

  get isPlaying(): boolean {
    return this.playing !== null
  }

  /** Playback progress 0..1. */
  get progress(): number {
    const p = this.playing
    if (!p) return 0
    const total = p.segments.reduce((a, b) => a + b, 0)
    return Math.min(1, (this.machine.cpu.totalCycles - p.start) / total)
  }

  play(tape: Tape): void {
    const now = this.machine.cpu.totalCycles
    this.playing = { segments: tape.segments, start: now, idx: 0, segEnd: now + (tape.segments[0] ?? 0), on: true }
  }

  stop(): void {
    this.playing = null
    this.machine.tapeIn = false
  }

  private levelAt(cycle: number): boolean {
    const p = this.playing
    if (!p) return false
    while (cycle >= p.segEnd) {
      p.idx++
      if (p.idx >= p.segments.length) {
        this.playing = null
        this.onPlaybackEnd?.()
        return false
      }
      p.on = !p.on
      p.segEnd += p.segments[p.idx]
    }
    return p.on
  }

  /** Call regularly: turns new cassette-output edges into a recording. */
  update(): void {
    // the tape runs on even when the OS no longer reads it (e.g. after LOAD is done)
    if (this.playing) this.levelAt(this.machine.cpu.totalCycles)
    if (this.mode === 'phase') return this.updatePhase()
    const m = this.machine
    const edges = m.tapeOutEdges
    for (; this.edgeIndex < edges.length; this.edgeIndex++) {
      const t = edges[this.edgeIndex]
      const r = this.rec
      if (!r) {
        this.rec = { segments: [], burstStart: t, lastEdge: t, gapSum: 0, gapN: 0 }
        continue
      }
      const gap = t - r.lastEdge
      if (gap > TONE_GAP) {
        // previous burst ended at lastEdge (+ its last half wave); silence until t
        r.segments.push(r.lastEdge - r.burstStart, gap)
        r.burstStart = t
      } else {
        r.gapSum += gap
        r.gapN++
      }
      r.lastEdge = t
    }
    // don't let the edge list grow forever
    if (this.edgeIndex > 100_000) {
      edges.splice(0, this.edgeIndex)
      this.edgeIndex = 0
    }
    const r = this.rec
    if (r && m.cpu.totalCycles - r.lastEdge > END_SILENCE) {
      r.segments.push(r.lastEdge - r.burstStart)
      this.rec = null
      const segments = cleanUp(r.segments, r.gapN ? r.gapSum / r.gapN : 0)
      if (segments) {
        const created = Date.now()
        this.onRecorded?.({
          id: created.toString(36),
          name: 'Tape ' + new Date(created).toLocaleString(),
          created,
          segments,
          system: m.profile.id,
        })
      }
    }
  }

  /** ES 2.3/4.0: every edge of P36 goes onto the tape; a recording ends after 1.5 s of silence. */
  private updatePhase(): void {
    const m = this.machine
    const edges = m.tapeOutEdges
    for (; this.edgeIndex < edges.length; this.edgeIndex++) {
      const t = edges[this.edgeIndex]
      const p = this.phaseRec
      if (!p || t - p.last > PHASE_BREAK) {
        this.finishPhase()
        this.phaseRec = { start: t, last: t, segments: [], steady: 0, leader: false }
        continue
      }
      const d = t - p.last
      p.last = t
      if (!p.leader) {
        const prev = p.segments[p.segments.length - 1] ?? d
        const steady = d >= LEADER_MIN && d <= LEADER_MAX && Math.abs(d - prev) < prev * 0.15
        p.steady = steady ? p.steady + d : 0
        if (p.steady >= LEADER_SECONDS * CPU_HZ) p.leader = true
        // no leader yet: keep only the recent sound (a game may beep for minutes)
        else if (p.segments.length > 50_000) p.segments.splice(0, 25_000)
      }
      p.segments.push(d)
    }
    if (this.edgeIndex > 100_000) {
      edges.splice(0, this.edgeIndex)
      this.edgeIndex = 0
    }
    const p = this.phaseRec
    if (p && m.cpu.totalCycles - p.last > END_SILENCE) this.finishPhase()
  }

  private finishPhase(): void {
    const p = this.phaseRec
    this.phaseRec = null
    if (!p || !p.leader || p.last - p.start < PHASE_MIN) return
    // a SAVE always writes at least one block: "1" bits are half waves of ~1000 cycles (2 kHz).
    // A long beep (same pin) has none of them and is not a tape.
    if (p.segments.filter((d) => d > PHASE_ONE_MIN && d < PHASE_ONE_MAX).length < 16) return
    // segments[i] = time from edge i to edge i+1; level after the first edge counts as "on"
    // (the loader looks at edges only, so the polarity does not matter)
    const segments = [...p.segments, Math.round(CPU_HZ / 1000)]
    const created = Date.now()
    this.onRecorded?.({
      id: created.toString(36),
      name: 'Tape ' + new Date(created).toLocaleString(),
      created,
      segments,
      system: this.machine.profile.id,
    })
  }
}
