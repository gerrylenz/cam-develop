( clearance XY probe - Rapid only, no stock removal )
( Expect: lateral G0 below Safe-Z over stock XY -> Rapid unter Sicherheitsebene )
( Expect: vertical G0 retract/plunge -> NO clearance warning )
G0 X0 Y0 Z40
( approach above clearance )
G0 X20 Y15 Z40
( vertical plunge - should NOT warn for clearance )
G0 Z5
( lateral Rapids below clearance over part - SHOULD warn )
G0 X35 Y15 Z5
G0 X35 Y25 Z5
G0 X10 Y25 Z5
G0 X10 Y10 Z5
G0 X20 Y15 Z5
( vertical retract - should NOT warn )
G0 Z40
G0 X0 Y0 Z40
