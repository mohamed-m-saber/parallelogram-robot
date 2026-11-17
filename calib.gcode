; Calibration test — 40 mm square, both diagonals, 40 mm circle
; Measure the drawing with a ruler (see the numbers below) to find geometry errors.
;   square sides ....... 40.0 mm each
;   diagonals .......... 56.6 mm each (must be EQUAL)
;   circle ............. 40.0 mm across, in every direction
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

; Square
G0 X0 Y0
G1 Z0 F300  ; Pen down
G1 X40 Y0 F600
G1 X40 Y40
G1 X0 Y40
G1 X0 Y0
G0 Z5       ; Lift pen

; Diagonal 1
G0 X0 Y0
G1 Z0 F300
G1 X40 Y40 F600
G0 Z5

; Diagonal 2
G0 X40 Y0
G1 Z0 F300
G1 X0 Y40 F600
G0 Z5

; Circle touching the middle of each side
G0 X40 Y20
G1 Z0 F300
G3 X40 Y20 I-20 J0 F600
G0 Z5

M30         ; End program
