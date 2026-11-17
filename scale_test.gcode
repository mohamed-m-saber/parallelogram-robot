; Scale test — three straight lines, each drawn in ONE direction only
; Use the same placement as ROBOX (Rotate XY = 270). Measure each line with a ruler.
;   A  sideways, near the base ........ 80.0 mm
;   B  sideways, 60 mm further out .... 80.0 mm
;   C  towards/away from the base ..... 60.0 mm
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

; A — sideways line, near the base
G0 X0 Y0
G1 Z0 F300  ; Pen down
G1 X80 Y0 F600
G0 Z5       ; Lift pen

; B — sideways line, 60 mm further from the base (same direction as A)
G0 X0 Y60
G1 Z0 F300
G1 X80 Y60 F600
G0 Z5

; C — line pointing away from the base
G0 X-10 Y0
G1 Z0 F300
G1 X-10 Y60 F600
G0 Z5

M30         ; End program
