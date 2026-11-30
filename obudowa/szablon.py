from reportlab.pdfgen import canvas
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
import glob
f = [p for p in glob.glob('/usr/share/fonts/**/DejaVuSans.ttf', recursive=True)][0]
pdfmetrics.registerFont(TTFont('DV', f))
W, H = 210, 297
c = canvas.Canvas('/home/claude/szablon/szablon_plyta_fr4_A4.pdf', pagesize=(W*mm, H*mm))
c.setTitle('GOLlidar - szablon plyty FR4 A4 1:1')
def P(x, y): return x*mm, (H-y)*mm
def rect(x0, y0, x1, y1, dash=None, lw=0.3):
    c.setLineWidth(lw); c.setDash(*dash) if dash else c.setDash()
    c.rect(x0*mm, (H-y1)*mm, (x1-x0)*mm, (y1-y0)*mm); c.setDash()
def txt(x, y, s, size=2.6, center=True):
    c.setFont('DV', size*2.83)
    (c.drawCentredString if center else c.drawString)(*P(x, y), s)
def hole(x, y, d, lab=None, lab_dy=None):
    c.setDash(); c.setLineWidth(0.25)
    c.circle(*P(x, y), d/2*mm)
    k = max(d/2+1.5, 3)
    c.setLineWidth(0.15); c.line(*P(x-k, y), *P(x+k, y)); c.line(*P(x, y-k), *P(x, y+k))
    if lab: txt(x, y + (lab_dy if lab_dy is not None else d/2+3.2), lab, 2.0)

# narożniki płyty (krawędź płyty = krawędź kartki)
c.setLineWidth(0.4)
for (x, y, sx, sy) in [(5,5,1,1),(205,5,-1,1),(5,292,1,-1),(205,292,-1,-1)]:
    c.line(*P(x, y), *P(x+8*sx, y)); c.line(*P(x, y), *P(x, y+8*sy))
txt(105, 6, 'GOLlidar – płyta montażowa FR4 1,2 mm, A4 pionowo, widok od środka wieka – DRUKOWAĆ 100 % (bez skalowania)', 2.2)

# uchwyt L2 v3d: Ø33 w ściance -> Ø40 w płycie; M6 48 x 76 (otwór 18 mm nad dolną parą, 58 pod górną)
hole(105, 70, 40); txt(105, 68, 'Ø40 kolumna L2', 2.6); txt(105, 73, '(otwór Ø33 w ściance)', 2.0)
for x in (81, 129):
    for y in (12, 88): hole(x, y, 6.5, 'M6 Ø6,5')
# Raspberry Pi 3B+ (GPIO u góry, USB/Ethernet w prawo)
rect(40, 100, 125, 156, (2, 1)); rect(47, 100.5, 98, 105.5, (0.6, 0.6), 0.2)
txt(72, 110, 'GPIO', 2.0); txt(82, 126, 'Raspberry Pi 3B+', 3.0); txt(82, 131, 'dystanse M2,5 × 10, wiertło Ø2,7', 2.0)
txt(118, 141, 'Ethernet →', 2.0); txt(58, 153.5, 'micro USB ↓', 1.8)
for x in (43.5, 101.5):
    for y in (103.5, 152.5): hole(x, y, 2.7)
# przetwornica 5 V YJ-240505X
rect(16.5, 170, 62.5, 202, (2, 1)); rect(8, 180, 71, 192, (0.6, 0.6), 0.2)
txt(39.5, 184, 'Przetwornica 5 V', 2.6); txt(39.5, 189, 'YJ-240505X', 2.0)
for x in (13, 66): hole(x, 186, 3.2, 'M3', 6)
# step-down 12 V (XL4016, 300 W / 8 A): PCB 37 x 67, radiatory do 48
rect(160.5, 170, 197.5, 237, (2, 1)); rect(155, 175, 203, 232, (0.6, 0.6), 0.2)
txt(179, 198, 'Step-down', 2.6); txt(179, 203, '12 V (XL4016)', 2.6)
txt(179, 208, 'otwory: PRZYŁÓŻ', 1.8); txt(179, 211, 'moduł przed wierceniem', 1.8)
for x in (165.75, 192.25):
    for y in (174.75, 232.25): hole(x, y, 3.2)
# XH-M609
rect(10, 240, 67, 282, (2, 1)); rect(27, 255, 49.6, 269, (0.6, 0.6), 0.2)
txt(38.5, 250, 'Odcięcie XH-M609', 2.4); txt(38.5, 263, 'wyświetlacz', 1.8); txt(38.5, 275, 'próg 16,0 V', 2.0)
for x in (13.2, 63.8):
    for y in (243.2, 278.8): hole(x, y, 3.2)
# Wago
rect(82, 247, 138, 280, (2, 1)); txt(110, 262, 'Wago 221 (+ / −)', 2.6); txt(110, 267, 'opaska przez otwory obok', 1.8)
for p in [(78, 255), (78, 272), (142, 255), (142, 272)]: hole(*p, 4)
# BMP280
rect(10, 15, 26, 28, (2, 1)); txt(18, 22.5, 'BMP280', 2.0)
# mocowanie płyty do wieka M4
for p in [(8, 289), (202, 289), (8, 160), (202, 160)]: hole(*p, 4.5, 'M4', -4.2)
# otwory na opaski (Ø4) wzdłuż tras
for p in [(149, 120), (157, 120), (149, 145), (157, 145),      # Ethernet do kolumny
          (171, 120), (179, 120), (171, 95), (179, 95),        # DC do L2
          (70, 220), (78, 220),                                # Wago -> 5 V
          (151, 258), (151, 266),                              # Wago -> step-down
          (100, 289), (110, 289)]:                             # wejście zasilania
    hole(*p, 4)
txt(105, 294, '↑ zasilanie z baterii (zawias) – Ø4 = otwory na opaski', 2.0)
# kontrola skali
rect(160, 245, 200, 285, None, 0.4); txt(180, 263, 'kontrola skali', 2.2); txt(180, 268, '40,0 × 40,0 mm', 2.2)
c.setLineWidth(0.4); c.line(*P(140, 40), *P(200, 40))
for i in range(0, 61, 10): c.line(*P(140+i, 38.5), *P(140+i, 41.5))
txt(170, 36, '60 mm', 2.0)
c.showPage(); c.save()
