; "saber" — plain lowercase letters (lines + G2/G3 arcs)
; Size 81 x 30 mm, (0,0) = lower-left, baseline Y0, letter height 16 mm, b height 30 mm
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

; s — two half circles
G0 X7.464 Y14
G1 Z0 F300  ; Pen down
G3 X4 Y8 I-3.464 J-2 F800        ; top curve, counter-clockwise
G2 X0.536 Y2 I0 J-4              ; bottom curve, clockwise
G0 Z5       ; Lift pen

; a — stem down to the middle, round bowl, stem to the baseline
G0 X28 Y16
G1 Z0 F300  ; Pen down
G1 X28 Y8 F800                   ; stem top half
G3 X28 Y8 I-8 J0                 ; bowl (full circle)
G1 X28 Y0                        ; stem bottom half
G0 Z5       ; Lift pen

; b — tall stem, round bowl
G0 X32 Y30
G1 Z0 F300  ; Pen down
G1 X32 Y8 F800                   ; tall stem down to the middle
G2 X32 Y8 I8 J0                  ; bowl (full circle)
G1 X32 Y0                        ; stem to the baseline
G0 Z5       ; Lift pen

; e — middle bar, then round the top and left, open at the lower right
G0 X52 Y8
G1 Z0 F300  ; Pen down
G1 X68 Y8 F800                   ; middle bar
G3 X66.128 Y2.858 I-8 J0         ; around the top, left and bottom
G0 Z5       ; Lift pen

; r — stem, then shoulder arc
G0 X72 Y0
G1 Z0 F300  ; Pen down
G1 X72 Y10 F800                  ; stem up
G2 X81 Y15.196 I6 J0             ; shoulder
G0 Z5       ; Lift pen

M30         ; End program
