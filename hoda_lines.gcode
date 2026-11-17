; "HODA" — capital letters, straight lines only (no arcs)
; Size 96 x 30 mm, (0,0) = lower-left, letter height 30 mm
G21         ; Use millimeters
G90         ; Absolute positioning
G0 Z5       ; Lift pen

; H — left stem
G0 X0 Y0
G1 Z0 F300  ; Pen down
G1 X0 Y30 F800
G0 Z5       ; Lift pen
; H — right stem
G0 X20 Y30
G1 Z0 F300
G1 X20 Y0 F800
G0 Z5
; H — crossbar
G0 X0 Y15
G1 Z0 F300
G1 X20 Y15 F800
G0 Z5

; O — octagon
G0 X30 Y0
G1 Z0 F300
G1 X42 Y0 F800
G1 X46 Y4
G1 X46 Y26
G1 X42 Y30
G1 X30 Y30
G1 X26 Y26
G1 X26 Y4
G1 X30 Y0
G0 Z5

; D — one closed stroke: stem, top, angled right side, bottom
G0 X52 Y0
G1 Z0 F300
G1 X52 Y30 F800
G1 X64 Y30
G1 X70 Y24
G1 X70 Y6
G1 X64 Y0
G1 X52 Y0
G0 Z5

; A — two slanted sides in one stroke
G0 X76 Y0
G1 Z0 F300
G1 X86 Y30 F800
G1 X96 Y0
G0 Z5
; A — crossbar
G0 X80 Y12
G1 Z0 F300
G1 X92 Y12 F800
G0 Z5

M30         ; End program
