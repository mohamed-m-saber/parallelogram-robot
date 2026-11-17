; Heart — 2 arcs + 2 lines, one continuous stroke
; Size 50 x 47 mm, (0,0) = lower-left of the bounding box, tip at X25 Y0
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

G0 X25 Y0   ; Move to the bottom tip
G1 Z0 F300  ; Pen down
G1 X3.787 Y21.213 F800           ; Left side up to the left lobe
G2 X25 Y42.426 I10.607 J10.607   ; Left lobe (clockwise arc) to the top dip
G2 X46.213 Y21.213 I10.607 J-10.607  ; Right lobe (clockwise arc)
G1 X25 Y0                        ; Right side back down to the tip
G0 Z5       ; Lift pen

M30         ; End program
