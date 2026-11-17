; Circle drawn CLOCKWISE — identical to circle_mit.gcode but G2 instead of G3.
; Draw both on the same sheet with the same placement (ideally different pen colours)
; and compare where the flat parts are.
; 40 mm diameter, centre X20 Y20; drawing F400, pen down F300.
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

G0 X40 Y20             ; Start on the right side of the circle
G1 Z0 F300             ; Pen down
G2 X40 Y20 I-20 J0 F400    ; Full circle, CLOCKWISE
G0 Z5                  ; Lift pen

M30         ; End program
