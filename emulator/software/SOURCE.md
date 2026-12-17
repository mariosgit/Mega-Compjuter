# Bundled software

## `es40/`: games for ES 4.0 (6K system, colour) by Wolfgang Kott ("WOKO-Soft"), 2015–2021

RAM images for address E000h: a TINY-MP-BASIC program (some with machine code and sprite data
behind it), started with `R` from the EDI. Most run with 8 KByte RAM; those that keep player buffers at
8000h and up (`Z=%8080`) need 32 KByte, which the loader switches to.

Source: hc-ddr.hucki.net, JU+TE Tiny software page (https://hc-ddr.hucki.net/wiki/doku.php/tiny/software):

- `software_tiny6k.zip` → `Software/Wolfgang/*.BIN` (program collection from tiny-computer.de)
- `software_12_2022.zip` → `Soft/*.BIN` (newer versions of some games)
- `tiny_programme_wolfgang.zip` → `TROPF_PC.BIN` (Tropfen fangen, his version for the emulator)

The author's note in `tiny_programme_wolfgang.zip` (`Programme.txt`):

> Alle Programme sind kostenlos und zur freien Verwendung für diejenigen, welche Spass mit dem JU+TE Tiny haben!

("All programs are free of charge and free to use for anyone who enjoys the JU+TE Tiny.")

| File | Original | SHA-1 |
|---|---|---|
| 17und4.bin | Wolfgang/17UND4.BIN | 41146266faf2df2c85fc467a143623c7d183bc20 |
| aliens.bin | Wolfgang/ALIEN.BIN | 8776b3d172b7079522852da63cfbf38a409a8ed2 |
| angeln.bin | Soft/ANGELN.BIN | 889e50cc6c3ec4fd413ab7d324054738ce2d004e |
| autorennen.bin | Soft/AUTOFAHRT.BIN | 8bb2491dc5ca115e5ef3e29aa75ac58699095f80 |
| ball.bin | Soft/BALL.BIN | 097913257edd2d4df9213e362c8f9c3d3f0a431e |
| bomber.bin | Wolfgang/BOMBER.BIN | 206f125d6ed39f89b7cf66bd0af2cfb8668ffd04 |
| bonk.bin | Wolfgang/BONK.BIN | fd165d49c6ac603560ac8320356432b7ac9ef0a8 |
| bowling.bin | Wolfgang/BOWLING.BIN | 0596f4a63cb8ecc2b5e0e616e014e8f99333a0f4 |
| bruecke.bin | Wolfgang/BRUECKE.BIN | 7dc71e7e72d789707dae9e5ed63d133d33b05008 |
| colormastermind.bin | Wolfgang/COLORMA.BIN | 8042b81c3f532e2d08d41eebcf773b764dfff931 |
| eierhannes.bin | Soft/EIERHANNES.BIN | a010b2d9ab72f919acd10926dee32d19cb1b96cb |
| entenjagd.bin | Wolfgang/ENTENJAGD.BIN | 9e35cd580c7154dcb93ebdacc9f737b78d4ee5ac |
| fledermaus.bin | Soft/FLEDERMAUS.BIN | 06ee635ed462f29cfacec192ac3180066c78a88d |
| flieger.bin | Wolfgang/FLIEGER.BIN | a4bb3203d768adce1222206d6f33e849913aff20 |
| frosch.bin | Soft/FROSCH.BIN | 773ef952c2c2b03deb15bc52bfe0b173eb36f8c1 |
| jumping.bin | Wolfgang/JUMPER.BIN | d6c306214db8e9ba3c04ca6386c3b59f47cb9b80 |
| mondlandung.bin | Soft/LANDER.BIN | dc4a4e34f5b3a7e9039e1dc68e114d4068ee7252 |
| opa_sinclair.bin | Soft/OPA_SINCLAIR.BIN | 09744ab341afb77212a3600a6be74c9d5c35625f |
| pilot_paul.bin | Wolfgang/PAUL.BIN | 04986fe397595865ccba232c79bdc140e1be50f9 |
| pinguin.bin | Soft/PINGUIN.BIN | 5b44f5c388b561c3a453df0e10affb894e79ef7b |
| skarabaeus.bin | Wolfgang/SKARA.BIN | e6e1da87aaf6b8e497d0c59fb5bf1f84d48da256 |
| skeet.bin | Wolfgang/SKEET.BIN | 77afee5d1300836f86d9ed89f43a360eb122ca8e |
| wuerfel.bin | Wolfgang/WURF.BIN | 321bb4c4e4b990bf6a1285f4fae2cd7d3ccd14aa |
| tropfen.bin | TROPF_PC.BIN | f5d0e237de162f361e3d7367544302d10e45af6b |

Also in `tiny_programme_wolfgang.zip`, not bundled: `ALIEN_PC.BIN` and `Wurf-PC.BIN` (2016 versions of
Aliens-Krieg and Würfelspiel; the newer ones above are bundled), and `Neue_Spiele_6k.BIN`, an 8 KByte EPROM
image with the hardware versions of the three games (copied to E000h with the monitor, `M2000 E000 08DE`;
the EPROM socket at 2000h is not emulated).

## `2k/`: games for the 2K system by Wolfgang Kott, 2016

From `tiny_programme_wolfgang.zip`, the part he calls "4k-System" (the 2K OS with 4 KByte RAM): BASIC
programs for E000h that use the 2K OS routines (`CALL %8DD` clear screen, `CALL %C56` keyboard). They
are larger than 2 KByte RAM allows, so the loader switches to 8 KByte. Started with `+` (RUN). Same
permission as above.

| File | Original | SHA-1 |
|---|---|---|
| ballern.bin | ballern.bin | ee87b5574233429d22ab442855257a82bbe08f98 |
| bandit.bin | BanditV3.bin | b2150556626f75eb33531ccbe1cab63746799579 |

`scripts/gen-roms.mjs` embeds them as base64 in `src/emu/roms/software.ts` (generated, gitignored).

## Not bundled

The same page has more ES 4.0 software that runs in the emulator, loaded with *Load file* (`.bin` / `.jtc`):
Tetris, Sokoban, Mine, Steine (Thomas Singer), Life, Uhr, Wurmi, Ghost Town and more (Rolf, "WeRo",
for 8000h, 32 KByte RAM), Apollo 2021 (perser), and the ES 4.0 cassette (H. Scheutzow: Hase und Wolf,
Master Mind, BITMAN, …). No licence is stated for those, so they are not part of this repository.
