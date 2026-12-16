/** Example programs from the original articles (Jugend+Technik 1987-1990) and new ones. */
import type { RamSize, SystemId } from './emu/systems'

export interface Example {
  name: string
  note: string
  listing: string
  /** Needs more than the default RAM (the panel switches RAM before loading). */
  minRam?: RamSize
  /** Systems it runs on (default: the 2K system only; most use its picture memory or INPUT style). */
  systems?: SystemId[]
  /** Shown in the listing box when the panel opens. */
  start?: boolean
}

/**
 * Point graphics routines from J+T 3/1988 (pp. 232-235), 96 bytes at FCA0h. The OS has no pixel
 * routines of its own (only CALL %8DD, clear screen). They take the BASIC variables X, Y straight
 * from the Z8 registers (4Fh, 51h); Y = 0 is the bottom row.
 *   CALL %FCA0  set pixel (X,Y)      CALL %FCB0  clear pixel (X,Y)
 *   CALL %FCBB  read pixel (X,Y) into Z (1 = lit)
 */
export const PIXEL_MC_ADDR = 0xfca0
export const PIXEL_MC = `
70 FD 31 70 D6 FC CE 60 E2 52 32 92 30 50 FD AF
70 FD 31 70 D6 FC CE 42 32 8B F0 70 FD 31 70 D6
FC CE B0 52 B0 53 72 23 EB E3 20 53 8B DF 0C FF
1C F8 B0 E2 38 51 56 E3 3F 90 E3 90 E3 10 E3 10
E2 22 13 32 02 2C 01 38 4F 56 E3 3F 3E 00 E3 E0
E2 76 E3 07 EB F7 90 E3 F0 E3 02 13 82 30 AF 00`
  .trim()
  .split(/\s+/)
  .map((h) => parseInt(h, 16))

/** BASIC lines that poke `bytes` at `addr` with PROC SETEW, `perLine` words per line, ending in RETURN. */
function setewLines(first: number, step: number, addr: number, bytes: number[], perLine = 3): string {
  const hex = (n: number, w: number) => n.toString(16).toUpperCase().padStart(w, '0')
  const stmts: string[] = []
  for (let i = 0; i < bytes.length; i += 2) stmts.push(`PROC SETEW[%${hex(addr + i, 4)},%${hex((bytes[i] << 8) | (bytes[i + 1] ?? 0), 4)}]`)
  const lines: string[] = []
  for (let i = 0; i < stmts.length; i += perLine) lines.push(`${first + (i / perLine) * step} ${stmts.slice(i, i + perLine).join(';')}`)
  lines[lines.length - 1] += ';RETURN'
  return lines.join('\n')
}

export const EXAMPLES: Example[] = [
  {
    name: 'Hallo',
    note: 'Smallest test: prints a greeting.',
    systems: ['2k', 'es23', 'es40'],
    listing: `10 PRINT "HALLO TINY"
20 END`,
  },
  {
    name: 'Zählprogramm',
    note: 'Counts from an input value up to 50.',
    listing: `5 PRINT
10 INPUT "A:"A
20 LET A=A+1
30 PRINT "A="A
40 IF A<50 THEN GOTO 20
100 END`,
  },
  {
    name: 'Mittelwert',
    note: 'Running sum and mean of the numbers you enter (OFF = SHIFT+ENTER stops).',
    listing: `10 LET I=0
20 LET S=0
30 INPUT "WERT:"A
40 LET I=I+1
50 LET S=S+A
60 PRINT "SUMME="S
70 PRINT "MITTEL="S/I
80 GOTO 30`,
  },
  {
    name: 'Kreisberechnung',
    note: 'Circumference and area for a radius (integer maths, π ≈ 314/100).',
    listing: `10 PRINT "KREIS"
20 INPUT "RADIUS:"R
30 LET U=R*314/50
40 LET A=R*314/100*R
50 PRINT "UMFANG="U
60 PRINT "INHALT="A
70 PRINT "============="
80 END`,
  },
  {
    name: 'Mondlandung',
    start: true,
    note: 'Lunar landing: enter fuel (0–100) per step; land softly with fuel left.',
    listing: `10 PRINT "MONDLANDUNG"
20 LET V=90,H=900,T=500
30 PRINT "V="V
40 PRINT "H="H
50 PRINT "T="T
60 INPUT "EINSATZ:"E
70 IF E>100 THEN GOTO 60
80 IF T=0 THEN GOTO 130
90 IF T<E THEN GOTO 60
100 LET T=T-E,H=H-V-5+(E/2),V=V+10-E
110 IF H>0 THEN GOTO 30
120 LET H=ABS[V]/3-H
130 IF H>9 THEN PRINT "BRUCH";GOTO 160
140 IF H>4 THEN PRINT "HARTE";GOTO 160
150 PRINT "WEICHE"
160 PRINT "LANDUNG!";END`,
  },
  {
    name: 'Grafik: Smiley',
    note: 'Pixel graphics from BASIC: a smiley drawn straight into the picture memory (FE00h, 8 bytes per row, a 0 bit is a lit pixel). 500 sets one pixel with GETEB/SETEB, 300 draws a Bresenham circle (F=1: only the lower arc, for the mouth). Takes ~50 s, since the CPU spends most of its time making the TV picture. Any key clears the screen.',
    listing: `10 CALL %8DD
20 LET P=32,Q=32,R=20,F=0;GOSUB 300
30 LET R=12,F=1;GOSUB 300
40 LET V=21
50 LET U=24
60 GOSUB 500;LET U=U+14;GOSUB 500;LET U=U-13;IF U<27 THEN GOTO 60
70 LET V=V+1;IF V<26 THEN GOTO 50
80 PROC SETR[%5B,%7B];LET K=GTC;IF K=0 THEN GOTO 80
90 CALL %8DD;END
300 LET X=0,Y=R,D=3-(2*R)
310 LET U=P+X,V=Q+Y;GOSUB 500;LET U=P-X;GOSUB 500
320 IF F=1 THEN GOTO 350
330 LET V=Q-Y;GOSUB 500;LET U=P+X;GOSUB 500
340 LET U=P+Y,V=Q-X;GOSUB 500;LET U=P-Y;GOSUB 500
350 IF X<(F*4) THEN GOTO 370
360 LET U=P+Y,V=Q+X;GOSUB 500;LET U=P-Y;GOSUB 500
370 IF D<0 THEN LET D=D+(4*X)+6;GOTO 390
380 LET D=D+(4*(X-Y))+10,Y=Y-1
390 LET X=X+1;IF X<=Y THEN GOTO 310
400 RETURN
500 LET A=%FE00+(V*8)+(U/8),M=%80,K=U$M8
510 IF K>0 THEN LET M=M/2,K=K-1;GOTO 510
520 PROC SETEB[A,GETEB[A]$ANOT[M]];RETURN`,
  },
  {
    name: 'Grafik: Smiley (MC)',
    note: 'The smiley again, with the point graphics machine code from J+T 3/1988: GOSUB 900 pokes the 96 bytes to FCA0h with PROC SETEW, then CALL %FCA0 sets the pixel (X,Y): done in ~7 s instead of ~50 s. The routine reads the variables X and Y itself (Y = 0 is the bottom row); CALL %FCB0 clears a pixel, CALL %FCBB reads it into Z. Needs 8 KByte RAM: with 2 KByte, FCA0h is a mirror of E4A0h, inside the BASIC program.',
    minRam: 8192,
    listing: `10 CALL %8DD;GOSUB 900
20 LET P=32,Q=32,R=20,F=0;GOSUB 300
30 LET R=12,F=1;GOSUB 300
40 LET Y=39
50 LET X=24
60 CALL %FCA0;LET X=X+14;CALL %FCA0;LET X=X-13;IF X<27 THEN GOTO 60
70 LET Y=Y+1;IF Y<44 THEN GOTO 50
80 PROC SETR[%5B,%7B];LET K=GTC;IF K=0 THEN GOTO 80
90 CALL %8DD;END
300 LET I=0,J=R,D=3-(2*R)
310 LET X=P+I,Y=Q-J;CALL %FCA0;LET X=P-I;CALL %FCA0
320 IF F=1 THEN GOTO 350
330 LET Y=Q+J;CALL %FCA0;LET X=P+I;CALL %FCA0
340 LET X=P+J,Y=Q+I;CALL %FCA0;LET X=P-J;CALL %FCA0
350 IF I<(F*4) THEN GOTO 370
360 LET X=P+J,Y=Q-I;CALL %FCA0;LET X=P-J;CALL %FCA0
370 IF D<0 THEN LET D=D+(4*I)+6;GOTO 390
380 LET D=D+(4*(I-J))+10,J=J-1
390 LET I=I+1;IF I<=J THEN GOTO 310
400 RETURN
${setewLines(900, 10, PIXEL_MC_ADDR, PIXEL_MC)}`,
  },
  {
    name: 'Turm von Hanoi',
    note: 'J+T 9/1989: move the 5-stone tower from left to right. Press 1, 2 or 3 for the source, then the target stand. Needs 2 KByte for the program, so the RAM is set to 8 KByte.',
    minRam: 8192,
    listing: `10 CALL %8DD;PRINT "TURM V. HANOI";PRINT "NR:"
20 LET A=1,B=0,C=0,D=1;LET E=2,F=3,G=4,H=5;LET I=0,J=0,K=0,L=0
30 LET M=0,N=0,O=0,P=0;LET Q=0,R=0,Z=1,U=1;LET T=%FF58
40 GOSUB 720;LET U=U+1,T=T+16;IF U<6 THEN GOTO 40
50 PROC SETEB[%FE76,%FB];PROC SETEB[%FE7E,%FD];PROC SETEB[%FE86,0]
60 PROC SETEB[%FE8E,%FD];PROC SETEB[%FE96,%FB]
70 PROC SETR[%5B,%18];LET Y=GTC$A%7F;IF Y=%31 THEN IF A>0 THEN LET U=A;GOTO 110
80 IF Y=%32 THEN IF B>0 THEN LET U=B;GOTO 170
90 IF Y=%33 THEN IF C>0 THEN LET U=C;GOTO 230
100 GOTO 70
110 IF U=H THEN LET S=%FFD8,H=0,A=0
120 IF U=G THEN LET S=%FFB8,G=0,A=H
130 IF U=F THEN LET S=%FF98,F=0,A=G
140 IF U=E THEN LET S=%FF78,E=0,A=F
150 IF U=D THEN LET S=%FF58,D=0,A=E
160 GOTO 280
170 IF U=M THEN LET S=%FFDA,M=0,B=0
180 IF U=L THEN LET S=%FFBA,L=0,B=M
190 IF U=K THEN LET S=%FF9A,K=0,B=L
200 IF U=J THEN LET S=%FF7A,J=0,B=K
210 IF U=I THEN LET S=%FF5A,I=0,B=J
220 GOTO 280
230 IF U=R THEN LET S=%FFDC,R=0,C=0
240 IF U=Q THEN LET S=%FFBC,Q=0,C=R
250 IF U=P THEN LET S=%FF9C,P=0,C=Q
260 IF U=O THEN LET S=%FF7C,O=0,C=P
270 IF U=N THEN LET S=%FF5C,N=0,C=0
280 PROC SETR[%5B,%1C];LET Y=GTC$A%7F;IF Y=%31 THEN GOTO 320
290 IF Y=%32 THEN GOTO 390
300 IF Y=%33 THEN GOTO 460
310 GOTO 280
320 IF H=0 THEN LET H=U,T=%FFD8;GOTO 380
330 IF G=0 THEN IF H>U THEN LET G=U,T=%FFB8;GOTO 380
340 IF F=0 THEN IF G>U THEN LET F=U,T=%FF98;GOTO 380
350 IF E=0 THEN IF F>U THEN LET E=U,T=%FF78;GOTO 380
360 IF D=0 THEN IF E>U THEN LET D=U,T=%FF58;GOTO 380
370 GOTO 280
380 LET A=U;GOTO 530
390 IF M=0 THEN LET M=U,T=%FFDA;GOTO 450
400 IF L=0 THEN IF M>U THEN LET L=U,T=%FFBA;GOTO 450
410 IF K=0 THEN IF L>U THEN LET K=U,T=%FF9A;GOTO 450
420 IF J=0 THEN IF K>U THEN LET J=U,T=%FF7A;GOTO 450
430 IF I=0 THEN IF J>U THEN LET I=U,T=%FF5A;GOTO 450
440 GOTO 280
450 LET B=U;GOTO 530
460 IF R=0 THEN LET R=U,T=%FFDC;GOTO 520
470 IF Q=0 THEN IF R>U THEN LET Q=U,T=%FFBC;GOTO 520
480 IF P=0 THEN IF Q>U THEN LET P=U,T=%FF9C;GOTO 520
490 IF O=0 THEN IF P>U THEN LET O=U,T=%FF7C;GOTO 520
500 IF N=0 THEN IF O>U THEN LET N=U,T=%FF5C;GOTO 520
510 GOTO 280
520 LET C=U
530 LET Z=Z+1;GOSUB 700
540 IF Z>99 THEN CALL %8DD;END
550 IF N<>1 THEN GOTO 70
560 PROC SETR[%5B,%20];IF Z=32 THEN PRINT " ";PRINT " R E K O R D";LET W=8,Y=0;GOTO 620
570 IF Z<37 THEN PRINT " * G U T *";PRINT "ABER ES GEHT";PRINT "NOCH BESSER !";GOTO 610
580 IF Z<43 THEN PRINT " ";PRINT " UEBEN !!";GOTO 610
590 IF Z<50 THEN PRINT " WO BLEIBT";PRINT " DIE LOGIK ?";GOTO 610
600 PRINT " GEH' LIEBER";PRINT " MURMELN !"
610 LET W=3,Y=10
620 GOSUB 900;LET Y=GTC;GOTO 10
700 LET V=%FFFF,W=1
710 PROC SETEW[S,V];LET W=W+1;IF W<4 THEN LET S=S+8;GOTO 710
720 PROC SETR[%5B,%13];IF Z/10=0 THEN PROC PTC[%1B];GOTO 740
730 PROC PTC[Z/10+48]
740 PROC PTC[Z$M10+48]
750 IF U=1 THEN LET V=%FC7F
760 IF U=2 THEN LET V=%F83F
770 IF U=3 THEN LET V=%F01F
780 IF U=4 THEN LET V=%E00F
790 IF U=5 THEN LET V=%0007
800 LET W=1
810 PROC SETEW[T,V];LET W=W+1;IF W<4 THEN LET T=T+8;GOTO 810
820 PROC SETEW[%FFF8,%280];PROC SETEW[%FFFA,%540];PROC SETEW[%FFFC,%AA0]
830 RETURN
900 PROC SETRR[%F2,%23];PROC SETR[%F1,10]
910 LET X=240;PROC SETR[%F1,%8A]
920 PROC SETR[%F2,X];WAIT Y;LET X=X-20;IF X>0 THEN GOTO 920
930 LET W=W-1;IF W>0 THEN GOTO 910
940 PROC SETR[%F1,10];RETURN`,
  },
  // ---- ES 2.3 (128 x 128, PLOT/DRAW in ROM) ------------------------------------------------
  {
    name: 'Smiley (PLOT)',
    systems: ['es23'],
    start: true,
    note: 'The smiley with the ES 2.3 graphics routines in ROM: CALL %17FD plots the point (X,Y), CALL %17F7 draws a line from (V,W) to (X,Y); Z = 0 is white. 128 × 128 pixels, Y counts down from the top. CALL %17F4 waits for a key.',
    listing: `10 PROC PTC[12];LET Z=0
20 LET P=64,Q=64,R=40,F=0;GOSUB 300
30 LET R=24,F=1;GOSUB 300
40 LET W=44,Y=54,V=46
50 LET X=V;CALL %17F7;LET V=V+32,X=V;CALL %17F7;LET V=V-31;IF V<51 THEN GOTO 50
60 CALL %17F4;PROC PTC[12];END
300 LET I=0,J=R,D=3-(2*R)
310 LET X=P+I,Y=Q+J;CALL %17FD;LET X=P-I;CALL %17FD
320 IF F=1 THEN GOTO 350
330 LET Y=Q-J;CALL %17FD;LET X=P+I;CALL %17FD
340 LET X=P+J,Y=Q-I;CALL %17FD;LET X=P-J;CALL %17FD
350 IF I<(F*8) THEN GOTO 370
360 LET X=P+J,Y=Q+I;CALL %17FD;LET X=P-J;CALL %17FD
370 IF D<0 THEN LET D=D+(4*I)+6;GOTO 390
380 LET D=D+(4*(I-J))+10,J=J-1
390 LET I=I+1;IF I<=J THEN GOTO 310
400 RETURN`,
  },
  {
    name: 'Linien (DRAW)',
    systems: ['es23'],
    note: 'String art with the DRAW routine of ES 2.3 (CALL %17F7, line from V,W to X,Y): 32 straight lines make two curves. A key clears the screen.',
    listing: `10 PROC PTC[12];LET Z=0,I=0
20 LET V=0,W=I,X=I,Y=127;CALL %17F7
30 LET V=127,W=127-I,X=127-I,Y=0;CALL %17F7
40 LET I=I+8;IF I<128 THEN GOTO 20
50 CALL %17F4;PROC PTC[12];END`,
  },
  // ---- ES 4.0 (6K system, 320 x 192, 16 colours) ---------------------------------------------
  {
    name: 'Farbfächer',
    systems: ['es40'],
    start: true,
    note: 'A fan of lines in all 15 colours with the ES 4.0 DRAW routine (CALL %17F7, from V,W to X,Y, colour in Z: bit 0 brightness, 1 blue, 2 green, 3 red). A key clears the screen.',
    listing: `10 PROC PTC[12]
20 LET V=160,W=191,X=0,Y=0,Z=1
30 CALL %17F7;LET X=X+4,Z=Z+1;IF Z>15 THEN LET Z=1
40 IF X<320 THEN GOTO 30
50 CALL %17F4;PROC PTC[12];END`,
  },
  {
    name: 'Smiley (Farbe)',
    systems: ['es40'],
    note: 'The smiley in colour: yellow face (Z=13), white eyes (15), red mouth (9), with PLOT (CALL %17FD) and DRAW (CALL %17F7). X is stretched by 5/4 because the 6K pixels are taller than wide. A key clears the screen.',
    listing: `10 PROC PTC[12]
20 LET P=160,Q=96,R=80,F=0,Z=13;GOSUB 300
30 LET R=50,F=1,Z=9;GOSUB 300
40 LET Z=15,W=58,Y=74,V=126
50 LET X=V;CALL %17F7;LET V=V+68,X=V;CALL %17F7;LET V=V-67;IF V<135 THEN GOTO 50
60 CALL %17F4;PROC PTC[12];END
300 LET I=0,J=R,D=3-(2*R)
310 LET X=P+(I*5/4),Y=Q+J;CALL %17FD;LET X=P-(I*5/4);CALL %17FD
320 IF F=1 THEN GOTO 350
330 LET Y=Q-J;CALL %17FD;LET X=P+(I*5/4);CALL %17FD
340 LET X=P+(J*5/4),Y=Q-I;CALL %17FD;LET X=P-(J*5/4);CALL %17FD
350 IF I<(F*16) THEN GOTO 370
360 LET X=P+(J*5/4),Y=Q+I;CALL %17FD;LET X=P-(J*5/4);CALL %17FD
370 IF D<0 THEN LET D=D+(4*I)+6;GOTO 390
380 LET D=D+(4*(I-J))+10,J=J-1
390 LET I=I+1;IF I<=J THEN GOTO 310
400 RETURN`,
  },
  {
    name: 'Mystify',
    systems: ['es40'],
    note: 'A line whose ends bounce off the screen edges, with a trail of 16 lines in changing colours. The oldest line is drawn again in the background colour (Z=2) to erase it; the 16 line positions are kept in a ring buffer in free RAM at F400h (PROC SETEW / GETEW). CALL %81B reads the keyboard without waiting (key code in register 6Dh, 0 = none): any key stops.',
    listing: `10 PROC PTC[12];LET A=40,B=20,C=250,D=160,E=7,F=5,G=-6,H=4,K=0,N=0,Q=13,R=0
15 CALL %81B;IF GETR[%6D]<>0 THEN GOTO 15
20 LET M=%F400+(K*8)
30 IF N=1 THEN LET V=GETEW[M],W=GETEW[M+2],X=GETEW[M+4],Y=GETEW[M+6],Z=2;CALL %17F7
40 LET V=A,W=B,X=C,Y=D,Z=Q;CALL %17F7
50 PROC SETEW[M,A];PROC SETEW[M+2,B];PROC SETEW[M+4,C];PROC SETEW[M+6,D]
60 LET K=K+1;IF K>15 THEN LET K=0,N=1
70 LET A=A+E;IF A<0 THEN LET A=0-A,E=0-E
71 IF A>319 THEN LET A=638-A,E=0-E
72 LET B=B+F;IF B<0 THEN LET B=0-B,F=0-F
73 IF B>191 THEN LET B=382-B,F=0-F
74 LET C=C+G;IF C<0 THEN LET C=0-C,G=0-G
75 IF C>319 THEN LET C=638-C,G=0-G
76 LET D=D+H;IF D<0 THEN LET D=0-D,H=0-H
77 IF D>191 THEN LET D=382-D,H=0-H
80 LET R=R+1;IF R>5 THEN LET R=0,Q=Q+2;IF Q>15 THEN LET Q=5
90 CALL %81B;IF GETR[%6D]=0 THEN GOTO 20
100 PROC PTC[12];END`,
  },
  {
    name: 'Moiré',
    systems: ['es40'],
    note: 'Lines from the centre to every 5th point of the border, each in the next colour. Where the lines crowd together, the eye sees moiré patterns. A key clears the screen.',
    listing: `10 PROC PTC[12];LET V=160,W=96,X=0,Y=0,Z=3
20 CALL %17F7;GOSUB 100;LET X=X+5;IF X<319 THEN GOTO 20
30 LET X=319;CALL %17F7;GOSUB 100;LET Y=Y+4;IF Y<191 THEN GOTO 30
40 LET Y=191;CALL %17F7;GOSUB 100;LET X=X-5;IF X>0 THEN GOTO 40
50 LET X=0;CALL %17F7;GOSUB 100;LET Y=Y-4;IF Y>0 THEN GOTO 50
60 CALL %17F4;PROC PTC[12];END
100 LET Z=Z+1;IF Z>15 THEN LET Z=3
110 RETURN`,
  },
  {
    name: 'Fadengrafik',
    systems: ['es40'],
    note: 'String art: straight lines between evenly spaced points on two edges form a curve (a parabola), here in all four corners in four colours. A key clears the screen.',
    listing: `10 PROC PTC[12];LET I=0
20 LET V=0,W=I*6,X=I*10,Y=191,Z=7;CALL %17F7
30 LET V=319,W=191-(I*6),X=319-(I*10),Y=0,Z=13;CALL %17F7
40 LET V=I*10,W=0,X=0,Y=191-(I*6),Z=11;CALL %17F7
50 LET V=319-(I*10),W=191,X=319,Y=I*6,Z=5;CALL %17F7
60 LET I=I+1;IF I<32 THEN GOTO 20
70 CALL %17F4;PROC PTC[12];END`,
  },
  {
    name: 'DRAW (Heft)',
    systems: ['es40'],
    note: 'Example 1 from the ES 4.0 booklet (section 14.1): text crossed out with two DRAW lines in colour 15.',
    listing: `10 PROC PTC[12]
20 PRINT "DIESER TEXT WIRD MIT EINEM"
30 PRINT "KREUZ DURCHGESTRICHEN"
40 LET Z=15,V=0,W=0,X=200,Y=16;CALL %17F7
50 LET W=16,Y=0;CALL %17F7;END`,
  },
  {
    name: 'PLOT (Heft)',
    systems: ['es40'],
    note: 'Example 2 from the ES 4.0 booklet: a dotted underline, every other point in colour 15 (Z=X AND 1 * 15).',
    listing: `10 PROC PTC[12]
20 PRINT "UNTERSTREICHUNG MIT PUNKTEN"
30 LET X=0,Y=10
40 LET Z=X$A1*15;CALL %17FD
50 LET X=X+1;IF X<216 THEN GOTO 40
60 END`,
  },
  {
    name: 'PTEST (Heft)',
    systems: ['es40'],
    note: 'Example 3 from the ES 4.0 booklet: PTEST (CALL %17FA) reads each point of a line through the text, PLOT writes it back with the colour inverted (Z=NOT[Z]).',
    listing: `10 PROC PTC[12]
20 PRINT "UMKEHRUNG DER FARBWERTE IN HALBER"
30 PRINT "ZEICHENHOEHE IN DER ERSTEN ZEILE"
40 LET X=0,Y=4
50 CALL %17FA;LET Z=NOT[Z];CALL %17FD
60 LET X=X+1;IF X<270 THEN GOTO 50
70 END`,
  },
]

/** Examples for a system, in the order above. */
export function examplesFor(id: SystemId): Example[] {
  return EXAMPLES.filter((e) => (e.systems ?? ['2k']).includes(id))
}
