# JU+TE Tiny emulator

A browser emulator of the original **JU+TE computer** ("Tiny") from *Jugend+Technik* 7/1987 – 2/1988:
UB 8830 D single-chip computer at 8 MHz, 2 KByte operating system (the same image as
[`../src/rom.cpp`](../src/rom.cpp)), TINY-MP-BASIC in the chip's mask ROM, a 64 × 64 pixel software-generated
TV picture and the 4-row matrix keyboard.

A switch at the top turns it into one of the **later systems** (the choice is kept in the URL: `#2k`, `#es23`, `#es40`):

| | 2K system (1987) | ES 2.3 (1989) | ES 4.0, 6K system (1990) |
|---|---|---|---|
| OS | Dr. H. Hoyer, 2 KByte, 0800–0FFF | H. Scheutzow, 4 KByte, 0800–17FF | H. Scheutzow, 6 KByte, 0800–1FFF |
| Picture | 64 × 64 at FE00h, made by the CPU | 128 × 128 at F800h, made by the CPU | 320 × 192, 16 colours, separate video board (4 planes at 4000h, select register 6000h) |
| Editor | one key per keyword | full-screen, keyword letters (`00010P"HI"`) | full-screen, keyword letters (`10P"HI"`) |
| Keyboard | SHIFT as prefix key, table at 0F00h | SHIFT/CTRL held, tables at 0F00h/0F40h | SHT1–3 held, levels at 1D00h |
| Cassette | on/off-keyed 5 kHz tone | FSK 2/4 kHz, 128-byte blocks | FSK, twice as fast |
| Graphics in ROM | – | PLOT `C%17FD`, DRAW `C%17F7`, PTEST `C%17FA` | the same, colour 0–15 in Z |

It doubles as a reference for the Arduino shield in this repo. The debugger shows every external bus
cycle after reset, in the same terms (/AS address, /DS data, R/W) as the hardware logs in the main README.

**Online:** <https://mariosgit.github.io/Mega-Compjuter/>, built and deployed by
[`../.github/workflows/pages.yml`](../.github/workflows/pages.yml) on every push to `main` that touches
`emulator/` or `src/rom.cpp` (or manually via *Actions → Run workflow*).

## Run

```sh
npm install
npm run dev            # http://localhost:5173
npm test               # CPU unit tests + machine tests per system (boot, typing, RUN, SAVE/LOAD, graphics)
npm run build          # static site in dist/ (relative paths, works on any static host)
npm run build:artifact # single self-contained HTML in dist-artifact/
```

`npm run roms` (run automatically before dev/build/test) generates `src/emu/roms/*.ts` from
`../src/rom.cpp`, `roms/ub8830.bin`, `roms/es23_0800.bin` and `roms/es40_0800.bin` (see `roms/SOURCE.md`).

## Using it

2K system:

- **K** after the cursor: command mode. `CLR` = NEW, `−` = LIST, `+` = RUN, `*` = CONT,
  `SHIFT P` = SAVE, `SHIFT O` = LOAD. A letter key shows that variable.
- Line number + `ENTER` gives an **A** cursor: one key per keyword (P = PRINT, G = GOTO, F = IF, `,` = THEN, …),
  then the rest of the statement, `ENTER`.
- The PC keyboard types too. A key stays down as long as you hold it (games poll the keyboard); the PC's
  own key repeat is ignored, and a new key lets go of the previous one. *Programs* types a listing in key by key (at 10× speed), or *Load into RAM*
  puts it there directly, as LOAD from tape would. Programs that don't fit switch the RAM to 8 KByte.
- Examples from the articles: Zählprogramm, Mittelwert, Kreisberechnung, Mondlandung (J+T 12/1987) and
  Turm von Hanoi (J+T 9/1989, 2 KByte, graphics via `PROC SETEW`, melody via timer T1).
  *Grafik: Smiley* (new, not from the articles) shows pixel graphics from BASIC: a set-pixel subroutine with
  `GETEB`/`SETEB` on the picture memory and a Bresenham circle routine.
  *Grafik: Smiley (MC)* draws the same with the point graphics machine code from J+T 3/1988 (poked to FCA0h by
  the program: `CALL %FCA0` set, `%FCB0` clear, `%FCBB` read pixel X,Y), about 7× faster; needs 8 KByte RAM.
  An example's `minRam` makes *Type*/*Load* switch the RAM first.
- *Cassette*: press **Record**, then SAVE (`SHIFT P`): that SAVE becomes a tape (kept in the browser) and
  the deck stops by itself. Without Record nothing is kept; if a SAVE tone is heard the panel says so (Record
  pressed during the 5 s leader still gets the whole SAVE). To load, press `SHIFT O`, then Play.

ES 2.3 and ES 4.0:

- The full-screen editor takes any line the cursor is on with `RET`. EDI commands (each + `RET`): `N` NEW,
  `E` list (`Space` for the next line, `E120` from line 120), `R` RUN, `C` CONT, `S` SAVE, `L` LOAD,
  `?X` show variable, `M` monitor (`Q` back). There is no `LIST`: `L` (or `LIST`) loads from tape and waits
  for a signal; press Play or RESET (the program stays in RAM).
- BASIC keywords are single letters, as stored in RAM: `P` PRINT, `L` LET, `F…;…` IF…THEN, … *Type* converts
  the long-keyword listings of the examples; ES 2.3 wants five-digit line numbers. An `INPUT` number must start
  at the left edge of the line, so the 2K examples with `INPUT "TEXT"X` are listed for the 2K system only.
- Examples: *Smiley (PLOT)* and *Linien (DRAW)* for ES 2.3; *Farbfächer*, *Smiley (Farbe)* and the three
  graphics examples of the ES 4.0 booklet (section 14.1) for ES 4.0, plus *Mystify* (a bouncing line with an
  erased trail, non-blocking key check via `CALL %81B` and register 6Dh), *Moiré* and *Fadengrafik*.
  `CALL %17F4` waits for a key.
- *Software*: games by Wolfgang Kott (WOKO-Soft, 2015–2021, free to use), 24 in colour for ES 4.0 and 2 for
  the 2K system (Ballerspiel, Einarmiger Bandit); one click loads and starts one (`software/<system>/`, see
  `software/SOURCE.md`). *Load file…* takes `.bin` / `.jtc` images from the [hc-ddr software page](https://hc-ddr.hucki.net/wiki/doku.php/tiny/software): raw images load at E000h
  (8000h for files named `…_8…`, switching to 32 KByte), KC files at the address in their header. BASIC
  starts with `R` (2K: `+`), machine code with `M` and `J<address>`. A BASIC program that names RAM below E000h (many
  games keep the background under a player at `Z=%8080` and up) gets enough RAM for it, usually 32 KByte:
  with less, HIDEPLAYER reads the buffer back as FFh and leaves white blocks. Tetris, Sokoban, Mine, Life, Wurmi, Apollo 2021 and
  the ES 4.0 cassette programs all run this way.
- *Gamepad mode* (button at the top, or Start on a gamepad): just the TV, full screen if the browser allows
  (a tap on ⛶ does), for handhelds and gamepads (browser Gamepad API, standard layout). Start opens the list
  of games (ES 4.0 and 2K; another system boots first), ✚ chooses, A plays, B goes back; the list also leads
  back to the page (or Esc). In a game the D-pad and the left stick are the arrow keys, A = RET, B = fire
  (↑, or ↓ / → for the games that fire that way), Select = end (ESC; 2K games: X). Games with letter keys
  get their own layout (Eier-Hannes: left hand A/Y, right hand K/M; Angeln and Frosch: Y X C V B N M on
  L2 L1 ← ↑ → R1 R2), shown below the TV (`pad` in `src/software.ts`, defaults in `src/gamepad.ts`).
  *Keyboard* shows the JU+TE keyboard beside the TV for anything else.
  On a touch screen (iPad, phone) without a gamepad, on-screen buttons sit beside the TV (below it in
  portrait), like RetroArch's overlays: a D-pad you can slide across, the buttons the game uses with their
  keys, Select and Start (games). They press the same buttons as a real pad, so the per-game layouts apply.
  They go away once a real gamepad is used; *Touch* switches them on or off for good
  (`src/components/TouchControls.tsx`).
- A sticker or a moulded marking sits in the free corner left of the keys: little jokes after GDR type
  plates, car badges, quality seals and emblems (`src/components/Badges.tsx`, all drawn as SVG; the
  tooltip explains each one). A new one comes with every program typed in or loaded, or on a click.
- *Display* (Machine panel, ES 4.0 only): the ROM's players (SHOWPLAYER/HIDEPLAYER) erase and redraw in
  software, so a moving player blinks. The video board tells the CPU on P32 when it draws the picture, and
  PLOT, PTEST and the players wait for the border, so games and graphics run at about the real speed (JTCEMU
  leaves P32 at 0: about twice as fast). Both settings use this timing. *Original* shows one
  picture per 50 Hz frame, so each move of a player is on screen for at least one frame, and players blink
  as they did on the TV. *Steady players* (default) also keeps an erased player's 16 × 16 area as it was until the
  player is drawn again, so players don't blink; everything else is shown as in *Original*. Some games
  blink by design: Autorennen shows the car for 50 ms per loop (`C%830;W50` … `C%833`) and draws the
  obstacles only while the car is erased, so with *Steady players* the car stays and the obstacles
  still blink. The choice is saved in the browser.
- Tapes are tagged with their system; the cassette panel lists only tapes of the current one. Record works
  as on 2K (`S RET` = SAVE). The beeper is on the cassette pin too, so only a steady ~5 kHz leader counts as
  a SAVE; an ES tape starts at its leader (older tapes are played from there).
- *The originals*: the J+T articles and booklets from `public/ref/` open in a PDF popup (on GitHub Pages and
  `npm run dev`). The single-file artifact leaves the 27 MB out and links to hc-ddr.hucki.net instead.

## Code map

| File | What |
|---|---|
| `src/emu/z8core.ts` | Z8 CPU core: register file, control registers, stack, interrupts, fetch/execute |
| `src/emu/z8ops.ts` | Opcode table (16 × 16 matrix), addressing modes, ALU, cycle counts |
| `src/emu/z8ports.ts` | Ports P0–P3 (P01M/P2M/P3M modes, P3 IRQ edges) and the UART |
| `src/emu/z8timers.ts` | Counter/timers T0/T1 with prescalers, TOUT |
| `src/emu/z8irq.ts` | IRQ0–5 priority logic (IPR groups) |
| `src/emu/z8disasm.ts` | Disassembler for the debugger |
| `src/emu/ub8830.ts` | The UB 8830 D: Z8 + 2K mask ROM |
| `src/emu/systems.ts` | The three systems: OS ROM, RAM sizes, picture, keyboard, tape and editor kind |
| `src/emu/jtc.ts` | The board: memory map, keyboard matrix at 6000h/7000h, RAM mirroring, picture, P3 sound/tape, bus trace |
| `src/emu/video6k.ts` | The 6K colour video board: four planes, plane select, palette, P32 timing, what the TV shows |
| `src/emu/keyboard.ts` | Key tables from the OS ROM (2K 0F00h; ES 2.3 0F00h/0F40h; ES 4.0 levels at 1D00h), timed key taps |
| `src/emu/tape.ts` | Virtual cassette (2K: tone envelope on P36 → P30; ES: raw FSK signal) |
| `src/emu/basic.ts` | Listing → keystrokes or letter form, RAM → listing |
| `src/emu/runner.ts` | Real-time loop, speed control, sound, loading memory images |
| `src/emu/programfile.ts` | `.bin` / `.jtc` (KC) program files → memory image, BASIC or machine code |
| `src/software.ts` | Catalogue of the bundled programs (`software/`, embedded by `scripts/gen-roms.mjs`) |
| `src/components/*` | React UI |

## Hardware facts the emulation relies on

- Memory map (J+T 7/1987): 0000–07FF internal ROM, 0800–0FFF EPROM, 6000–7FFF keyboard (/CS3),
  E000–FFFF RAM (/CS7, 1 KByte mirrored when only 2 × U214 are fitted), picture memory FE00–FFFF.
- Keyboard: latched A0–A3 → 74154 column select, rows S0–S3 read on D4–D7 (V 40098).
- Picture: the OS's interrupt routine (via 080Ch) reads the picture memory in step with the TV lines, and
  2 × D195 shift each byte out at 2 MHz. A 0 bit is a lit pixel.
- After reset the mask ROM probes for RAM at 0812h (read, write 72h, read, write back) and then jumps there.
- Key timing: the OS beeps ~80 ms per key and needs ~0.2 s per keystroke; faster taps get lost.
- Cassette (2K OS): on-off keyed ~5 kHz tone, ~1.66 ms units, 5 s leader; P30 = tone present.
- ES 2.3 (manual, JTCEMU): same board with a 3.2 MHz pixel clock; picture F800h, 16 bytes per row, the same
  video IRQ entry 080Ch. SHIFT and CTRL in keyboard column 0 (rows S0, S1). Cassette: P36 is the signal itself,
  P30 reads it back raw. Text copy of the screen at F400h.
- ES 4.0 (booklet section 10, JTCEMU): keyboard at 7000h; a write to 6000–63FFh selects planes by A4–A7
  (0 = active), writes go to all active planes, reads AND them. Offset `(y/3)*128 + (y%3)*40 + x/8`. A 1 bit
  turns its colour on (V brightness, B, G, R as Z bits 0–3; colours as in JTCEMU). The video board's own MCU
  is not emulated. Text copy at FC00h. BASIC starts at the address in registers 06h/07h (E000h).
  P32 = 1 while the board draws the picture: 14 ms of every 20 ms frame (manual 14.2: SHOW/HIDEPLAYER wait
  "im ungünstigsten Fall etwa 14 ms"; the exact timing is not documented). The ROM waits for P32 = 0
  in PLOT (083Ah), PTEST (0F0Ah), SHOWPLAYER and HIDEPLAYER (each of the 16 rows). JTCEMU leaves P32 at 0.

## Credits

- Hardware and 2K system: Dr. Helmut Hoyer, *JU+TE Computer selbst gebaut*, Jugend+Technik 1987/88
  (`public/ref/jutecomp1.pdf`).
- TINY-MP-BASIC mask ROM: VEB Mikroelektronik Erfurt. Image from JTCEMU (Jens Müller), see `roms/SOURCE.md`.
  The ROM contents are not under an open-source license.
- Z8 behaviour and timing: Zilog Z8 datasheet, cross-checked against MAME's z8 core (BSD-3-Clause).
- Example programs: J+T 12/1987; ES 4.0 graphics examples from its booklet (section 14.1).
- ES 4.0 games: Wolfgang Kott (WOKO-Soft), from hc-ddr.hucki.net (`software_tiny6k.zip`, `software_12_2022.zip`).
- ES 2.3 and ES 4.0: Harun Scheutzow (SWB), `public/ref/es_2_3.pdf`, `public/ref/6k_es_40.pdf`. ROM images and
  the 6K machine model from JTCEMU 2.1c.
