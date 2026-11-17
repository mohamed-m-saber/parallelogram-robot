the; "ROBOX" — capital letters, straight lines only (no arcs)
; Size 120 x 30 mm, (0,0) = lower-left, letter height 30 mm
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

; R — stem, top, angled bowl, back to the stem
G0 X0 Y0
G1 Z0 F300  ; Pen down
G1 X0 Y30 F800
G1 X14 Y30
G1 X18 Y26
G1 X18 Y18
G1 X14 Y14
G1 X0 Y14
G0 Z5       ; Lift pen
; R — leg
G0 X8 Y14
G1 Z0 F300
G1 X18 Y0 F800
G0 Z5

; O — octagon
G0 X28 Y0
G1 Z0 F300
G1 X40 Y0 F800
G1 X44 Y4
G1 X44 Y26
G1 X40 Y30
G1 X28 Y30
G1 X24 Y26
G1 X24 Y4
G1 X28 Y0
G0 Z5

; B — one closed stroke: middle, lower bowl, stem, upper bowl
G0 X50 Y15
G1 Z0 F300
G1 X63 Y15 F800
G1 X68 Y11
G1 X68 Y4
G1 X64 Y0
G1 X50 Y0
G1 X50 Y30
G1 X63 Y30
G1 X67 Y26
G1 X67 Y19
G1 X63 Y15
G0 Z5

; O — octagon
G0 X78 Y0
G1 Z0 F300
G1 X90 Y0 F800
G1 X94 Y4
G1 X94 Y26
G1 X90 Y30
G1 X78 Y30
G1 X74 Y26
G1 X74 Y4
G1 X78 Y0
G0 Z5

; X — two diagonals
G0 X100 Y0
G1 Z0 F300
G1 X120 Y30 F800
G0 Z5
G0 X100 Y30
G1 Z0 F300
G1 X120 Y0 F800
G0 Z5

M30         ; End program
