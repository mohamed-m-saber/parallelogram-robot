; Circle drawn CLOCKWISE at F1200 (3× circle_cw.gcode) — speed test with the tuned motors
; Draw both on the same sheet with the same placement (ideally different pen colours)
; and compare where the flat parts are.
; 40 mm diameter, centre X20 Y20; drawing F1200, pen down F300.
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

G0 X40 Y20             ; Start on the right side of the circle
G1 Z0 F300             ; Pen down
G2 X40 Y20 I-20 J0 F1200    ; Full circle, CLOCKWISE
G0 Z5                  ; Lift pen

M30         ; End program
