; "ROBOX" — plain capital letters (lines + G2/G3 arcs)
; Size 120 x 30 mm, (0,0) = lower-left, letter height 30 mm
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

; R — stem, top, bowl, back to the stem
G0 X0 Y0
G1 Z0 F300  ; Pen down
G1 X0 Y30 F800                   ; stem up
G1 X10 Y30                       ; top
G2 X10 Y14 I0 J-8                ; bowl (clockwise half circle)
G1 X0 Y14                        ; back to the stem
G0 Z5       ; Lift pen
; R — leg
G0 X9 Y14
G1 Z0 F300  ; Pen down
G1 X18 Y0 F800                   ; diagonal leg
G0 Z5       ; Lift pen

; O — rounded top and bottom, straight sides
G0 X44 Y10
G1 Z0 F300  ; Pen down
G1 X44 Y20 F800                  ; right side up
G3 X24 Y20 I-10 J0               ; top half circle
G1 X24 Y10                       ; left side down
G3 X44 Y10 I10 J0                ; bottom half circle
G0 Z5       ; Lift pen

; B — one closed stroke: lower bowl, stem, upper bowl
G0 X50 Y16
G1 Z0 F300  ; Pen down
G1 X60 Y16 F800                  ; middle bar
G2 X60 Y0 I0 J-8                 ; lower bowl
G1 X50 Y0                        ; bottom
G1 X50 Y30                       ; stem up
G1 X59 Y30                       ; top
G2 X59 Y16 I0 J-7                ; upper bowl
G1 X50 Y16                       ; back to the stem
G0 Z5       ; Lift pen

; O — same as the first O
G0 X94 Y10
G1 Z0 F300  ; Pen down
G1 X94 Y20 F800                  ; right side up
G3 X74 Y20 I-10 J0               ; top half circle
G1 X74 Y10                       ; left side down
G3 X94 Y10 I10 J0                ; bottom half circle
G0 Z5       ; Lift pen

; X — two diagonals
G0 X100 Y0
G1 Z0 F300  ; Pen down
G1 X120 Y30 F800                 ; diagonal /
G0 Z5       ; Lift pen
G0 X100 Y30
G1 Z0 F300  ; Pen down
G1 X120 Y0 F800                  ; diagonal \
G0 Z5       ; Lift pen

M30         ; End program
