; Two-way radial ruler — measures lost motion when the arm reverses towards/away from the base.
; Rotate XY = 0 (G-code X points AWAY from the base). Same origin as radial_ruler.gcode.
; Row A (Y=0):  ticks at X = 10,20..100, each reached moving OUTWARDS.
; Row B (Y=10): ticks at the same X, each reached moving TOWARDS the base.
; Measure how far each B tick is from the A tick at the same X (along X):
;   0 mm = no play;  about 1 mm = the arm loses ~1 mm when it reverses.
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

; Row A — approach from the base side (outwards)
G0 X0 Y-3
G0 X10 Y-3
G1 Z0 F300
G1 X10 Y3 F400
G0 Z5
G0 X20 Y-3
G1 Z0 F300
G1 X20 Y3 F400
G0 Z5
G0 X30 Y-3
G1 Z0 F300
G1 X30 Y3 F400
G0 Z5
G0 X40 Y-3
G1 Z0 F300
G1 X40 Y3 F400
G0 Z5
G0 X50 Y-3
G1 Z0 F300
G1 X50 Y3 F400
G0 Z5
G0 X60 Y-3
G1 Z0 F300
G1 X60 Y3 F400
G0 Z5
G0 X70 Y-3
G1 Z0 F300
G1 X70 Y3 F400
G0 Z5
G0 X80 Y-3
G1 Z0 F300
G1 X80 Y3 F400
G0 Z5
G0 X90 Y-3
G1 Z0 F300
G1 X90 Y3 F400
G0 Z5
G0 X100 Y-3
G1 Z0 F300
G1 X100 Y3 F400
G0 Z5

; Row B — approach from the far side (towards the base)
G0 X110 Y7
G0 X100 Y7
G1 Z0 F300
G1 X100 Y13 F400
G0 Z5
G0 X90 Y7
G1 Z0 F300
G1 X90 Y13 F400
G0 Z5
G0 X80 Y7
G1 Z0 F300
G1 X80 Y13 F400
G0 Z5
G0 X70 Y7
G1 Z0 F300
G1 X70 Y13 F400
G0 Z5
G0 X60 Y7
G1 Z0 F300
G1 X60 Y13 F400
G0 Z5
G0 X50 Y7
G1 Z0 F300
G1 X50 Y13 F400
G0 Z5
G0 X40 Y7
G1 Z0 F300
G1 X40 Y13 F400
G0 Z5
G0 X30 Y7
G1 Z0 F300
G1 X30 Y13 F400
G0 Z5
G0 X20 Y7
G1 Z0 F300
G1 X20 Y13 F400
G0 Z5
G0 X10 Y7
G1 Z0 F300
G1 X10 Y13 F400
G0 Z5

M30         ; End program
