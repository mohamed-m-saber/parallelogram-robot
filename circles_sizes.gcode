; Play test: circles of 40, 20, 10, 6 and 4 mm diameter, all CLOCKWISE, drawn at F400.
; Draw it where the face of a caricature usually goes (same placement), once per
; play setting (Motor settings -> Apply corrections), and photograph it next to a ruler.
; Look at whether each circle is round, flat-sided or square, and at its width.
; Size 40 x 96 mm, (0,0) = lower-left; centres on X20, from the bottom up.
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

; 40 mm, centre X20 Y20
G0 X40 Y20
G1 Z0 F300
G2 X40 Y20 I-20 J0 F400
G0 Z5

; 20 mm, centre X20 Y55
G0 X30 Y55
G1 Z0 F300
G2 X30 Y55 I-10 J0 F400
G0 Z5

; 10 mm, centre X20 Y75
G0 X25 Y75
G1 Z0 F300
G2 X25 Y75 I-5 J0 F400
G0 Z5

; 6 mm (a pupil), centre X20 Y86
G0 X23 Y86
G1 Z0 F300
G2 X23 Y86 I-3 J0 F400
G0 Z5

; 4 mm, centre X20 Y94
G0 X22 Y94
G1 Z0 F300
G2 X22 Y94 I-2 J0 F400
G0 Z5

G0 X0 Y-10   ; Move clear of the drawing
M30         ; End program
