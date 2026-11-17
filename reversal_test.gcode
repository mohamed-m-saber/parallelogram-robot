; Reversal test — measures J1 lost motion directly
; Same placement as ROBOX (Rotate XY = 270). Run with BACKLASH_DEG = [0, 0, 0].
; Line 1 is drawn one way, line 2 (5 mm above it) the other way.
; Measure how far the LEFT ends of the two lines are apart (sideways):
;   0 mm  = no lost motion
;   L mm  = J1 loses L mm every time it reverses
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

; Approach from the left so J1 is already moving the same way as line 1
G0 X-10 Y0
G0 X0 Y0

; Line 1 — left to right
G1 Z0 F300  ; Pen down
G1 X80 Y0 F600
G0 Z5       ; Lift pen

; Line 2 — right to left, 5 mm above (J1 reverses at its start)
G0 X80 Y5
G1 Z0 F300
G1 X0 Y5 F600
G0 Z5

M30         ; End program
