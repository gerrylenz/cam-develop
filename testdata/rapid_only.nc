( rapid-only probe path - no stock removal )
( All moves are G0 - height-field milling ignores Rapid )
( Footprint roughly matches sample.nc / small stock boxes )
G0 X0 Y0 Z40
G0 X40 Y0 Z40
G0 X40 Y30 Z40
G0 X0 Y30 Z40
G0 X0 Y0 Z40
( low pass above table / near stock top )
G0 Z8
G0 X40 Y0 Z8
G0 X40 Y30 Z8
G0 X0 Y30 Z8
G0 X0 Y0 Z8
( dip toward table / clamps for collision checks )
G0 X20 Y15 Z2
G0 X-12 Y15 Z5
G0 X52 Y15 Z5
G0 X20 Y-12 Z5
G0 X20 Y42 Z5
G0 X20 Y15 Z2
( retract )
G0 Z40
G0 X0 Y0 Z40
