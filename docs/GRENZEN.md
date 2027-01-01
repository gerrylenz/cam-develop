# Grenzen von CAMbene im Detail

**Deutsch** · [English](LIMITATIONS.md)

Die Kurzfassung steht in der [README](../README.de.md#programm-einschränkungen).
Hier sind alle Grenzen aufgeführt, die der Code zeigt.

## Maschine und Achsen

- **In der Regel 3+1 Achsen.** Beim Schneiden bewegen sich nur X, Y und Z. Die
  eine Drehachse (A, B oder C) positioniert nur und wird dann geklemmt.
- **4-Achs-simultan nur um die Drehachse**, mit Mantel abtragen, Profil
  drehfräsen, Rundum 3D, Abwickeln, V-Carving abgewickelt und Gravieren
  abgewickelt.
- **Mantel abtragen:**
  - nur Zylinder um die Drehachse; Kegel und freie Formen bleiben stehen
  - an den Futterbacken bleiben rund 4 mm Abstand; was dort und in den Backen
    steht, wird nicht abgetragen
  - nur mit Schaftfräser, ohne Schlichtgang
  - der Auto-Plan setzt es bei einer Welle ohne Abwickel-Features nur ein,
    wenn einer ihrer Zylinder das ganze Teil umschließt, und nicht in einer
    weiteren Aufspannung; sonst über die Kachel
  - ein Rohr gilt als voller Stab
  - nur ohne Achsgrenzen dreht die Achse immer in eine Richtung, und nur in
    den Lagen, die rundum gehen; die Lagen über den Ecken eines Quaders
    laufen längs der Achse in festen Winkeln
- **Profil drehfräsen:**
  - nur die Außenseite um die Drehachse, das Werkzeug steht immer radial;
    Hohlkehlen, die schmaler als der Fräser sind, werden nur so weit
    geschlichtet, wie der Kugelfräser hineinreicht
  - Schruppen mit Schaft- oder Torusfräser bis Ø16, Schlichten nur mit einem
    Kugelfräser aus der Werkzeugtabelle; ohne Kugelfräser wird nur geschruppt
  - stehen bleiben Kämme von rund 0,02 mm, an scharfen Profilwechseln bis
    etwa 0,08 mm
  - ebene und nicht runde Flächen (Vierkante) dreht es nur auf ihren
    Umkreis ab; die Flächen selbst brauchen eine 3+1-Strategie
  - braucht eine endlos drehende Achse oder mindestens 360° Weg und ein
    Teil, das auf der Drehachse gespannt ist
  - nur ohne Achsgrenzen dreht die Achse immer in eine Richtung (Schlichten
    als Schraubenlinie); sonst wechselt sie mit jedem Ring die Richtung.
    Gleichlauf oder Gegenlauf wird dabei nicht gewählt
  - das Material wird rotationssymmetrisch nachgebildet: ein Quader als
    Rohteil zählt an jeder Stelle mit seinem größten Radius
  - lange Programme: ein Baluster von 300 mm hat rund 150 000 Zeilen, bei
    1200 mm/min rund 2 h Schruppen und gut 1 h Schlichten
  - der Auto-Plan setzt es nur ein, wenn mehr als ein Viertel der Länge
    gekrümmte Drehflächen sind; sonst über die Kachel
- **Rundum 3D:**
  - das Werkzeug steht immer radial: Hinterschnitte, also Stellen, die von
    außen radial verdeckt sind (etwa zwischen den Beinen einer Figur), werden
    nicht erreicht; je Winkel und Stelle zählt nur der äußerste Punkt
  - Schruppen mit Schaft- oder Torusfräser bis Ø16 (höchstens 40 % des
    Teildurchmessers), Schlichten mit dem größten Kugelfräser bis 10 % des
    Teildurchmessers, sonst dem kleinsten; ohne Kugelfräser nur Schruppen
  - der Auto-Plan lässt es weg, wenn höchstens 0,1 mm Rohmaterial über dem
    Mantel steht und alle Vertiefungen zu einer erkannten Schrift mit eigener
    Operation gehören. Eine Fase am freien Ende, ein versenktes Relief oder
    eine Schrift ohne passendes Werkzeug: dann plant er es wie sonst
  - das Schlichten kennt das Restmaterial des Schruppens nicht: wo das
    Schruppen vor den Backen höher blieb als das Schlichten, nimmt der
    Kugelfräser den Rest in einem Zug
  - vor Futter und Backen bleibt Material stehen, wo der Halter sonst
    anstoßen würde; mit kurz gespanntem Teil und kurzer Auskragung bleibt
    das Teilende an der Backenseite unbearbeitet
  - das Rohteil zählt rotationssymmetrisch: bei einem Quader beginnt das
    Schruppen an seinen Ecken und fährt über den Flächen durch Luft
  - braucht eine endlos drehende Achse oder mindestens 360° Weg und ein
    Teil, das auf der Drehachse gespannt ist; Gleichlauf oder Gegenlauf wird
    nicht gewählt
  - die Karte des Teils hat höchstens 4 Millionen Zellen (mindestens 0,1 mm):
    bei großen Teilen wird sie gröber
  - lange Programme: das Schlichten eines Stabs Ø30 × 120 mit Kugel Ø6 hat
    rund 90 000 Punkte; die Kollisionsprüfung beim Export dauert dann bis zu
    einer Minute
  - der Auto-Plan setzt es nur für ein Netz (STL-Relief) ein, ein STEP-Teil
    über die Kachel
- **Abwickeln:**
  - Nuten, Taschen und Ringnuten auf dem Mantel einer Welle, höchstens 10 mm
    tief, mit einem Boden konzentrisch zur Achse
  - Wände nur radial zur Achse (Ebenen quer zur Achse oder durch die Achse,
    bei Schrift gekrümmte Flächen aus Strahlen von der Achse); Rillen mit
    V-förmigen Flanken fräst V-Carving abgewickelt, andere schräge Wände
    werden nicht erkannt
  - nur mit Schaftfräser, die Werkzeugachse zeigt immer durch die Drehachse
  - an den Seitenwänden (längs der Achse) bleibt etwas Material stehen: in der
    Ecke am Boden bei einer Welle Ø50 rund 0,75 mm hoch mit Fräser Ø12, 0,2 mm
    mit Ø6 und 0,05 mm mit Ø3, darüber ein schmaler Keil, der nach außen
    breiter wird; für genaue Seitenwände einen kleinen Fräser nehmen
  - die Welle muss auf der Drehachse gespannt und die Achsmitte bekannt sein
  - ist die Welle nicht gespannt, plant der Auto-Plan diese Features nicht und
    weist darauf hin
- **V-Carving abgewickelt:**
  - nur mit spitzem Werkzeug (Gravierstichel, Fasen-, V- oder Kegelfräser mit
    Winkel bis 150°); die Tiefe folgt der Breite der Striche und reicht
    höchstens so weit, wie der Kegel des Werkzeugs breit ist
  - an radialen Wänden entstehen V-Flanken; für gerade Wände Abwickeln nehmen
  - der Auto-Plan nimmt es nur für Rillen, Schrift und Bilder mit
    V-Flanken: am STEP-Teil und an einem eingespannten Rundstab aus STL
  - am STEP-Teil müssen beide Flanken gleich steil sein (höchstens 10 mm
    tief); ein Werkzeug, das spitzer ist als die Rille, fährt nur bis auf
    deren Tiefe, die Flanken schneidet es dann nicht fertig (mit Hinweis)
- **Gravieren abgewickelt:**
  - fährt jeden Strich nur einmal in der Mitte ab; breite Stellen und das
    Übermaß über dem Mantel werden nicht ausgeräumt
  - die Tiefe ist überall gleich; bei spitzem Werkzeug wird sie flacher, wo
    der Strich schmaler ist als die Rille; Schaft- und Kugelfräser müssen in
    den Strich passen, sonst fragt das Programm nach
  - der Auto-Plan setzt es nur für aufgelegte Zeichnungen ein, die den Linien
    folgen, sonst nur die Kachel „G-Wickeln“
- **Zeichnung um den Mantel wickeln:**
  - nur zum Gravieren und nur auf zylindrischen Mänteln, die längs X oder Y
    liegen und bis zur höchsten Stelle des Teils reichen; nicht auf Kegeln
    und nicht auf Netzen (STL)
  - die Zeichnung muss ganz auf den Mantel passen und reicht höchstens einmal
    herum
- Für V-Carving und Gravieren abgewickelt muss die Welle ebenso auf der
  Drehachse gespannt sein.
- **Keine 5-Achs-Bearbeitung** und keine zweite Drehachse. Lagen, die nur mit
  einer zweiten Drehachse erreichbar wären, werden abgelehnt.
- **Kein Drehen, kein Drahterodieren, kein Biegen.**
- Ohne eingerichtete Drehachse werden Taschen, Nuten, Zapfen und Fasen nur
  von oben (+Z) erkannt. Das Teil muss dann von Hand umgelegt werden („Seite
  auf Tisch“).

## Import

- **Kein IGES, OBJ, Parasolid** und kein natives CAD-Format.
- Eine STL speichert keine Einheit: Ihre Zahlen gelten in der Maßeinheit aus dem
  Setup (Sprache → Maßeinheit). Passt die nicht zur Datei, ist das Teil 25,4-mal
  zu klein oder zu groß. Zum Volumenkörper wird nur ein geschlossenes Netz,
  das nach dem Ausdünnen (Abweichung bis 0,02 mm) höchstens 400 Flächen hat.
  Jedes andere, dazu kantige Reliefs und lange Figuren ohne Bohrung oder runde
  Wand, wird als Relief geladen: nur 3D-Schruppen und 3D-Schlichten von
  oben oder Rundum 3D auf der 4. Achse, keine Bohrungen oder Taschen.
- DXF nur als ASCII-Datei und nur als 2D-Zeichnung, aus der eine Platte
  wird. Offene Linienzüge werden ignoriert, Text, Maße und Schraffuren nicht
  gelesen.
- G-Code-Import nur als vereinfachte Teilmenge:
  - Bögen nur in XY, sie werden in kurze Geraden zerlegt
  - M6 wird ignoriert
  - keine Zyklen, keine Variablen und Unterprogramme
- Die STEP-Datei wird nicht ins Projekt eingebettet; sie muss am
  gespeicherten Ort liegen.
- **Teile anordnen:**
  - nur STEP-Dateien mit geschlossenen Körpern, keine Reliefs aus STL
  - hinzugefügte Teile stehen wie in ihrer Datei und werden nur um Z gedreht;
    nur das zuerst geladene behält eine Seite, auf die du es gelegt hast
  - alle Teile haben ein gemeinsames NC-Programm. Wählst du im Rohteil-Fenster
    „Ein Block je Teil“, gilt für alle Blöcke dasselbe Aufmaß. Teile, die von
    oben gesehen ineinander liegen, kommen aus einem Block
  - eigene Nullpunkte je Block: höchstens neun (G54 bis G59.3), mehr lässt der
    RS274NGC-Standard nicht zu; außer bei LinuxCNC sechs (G54 bis G59). Sie
    zählen über alle Blöcke und Aufspannrichtungen, nicht mit einer Stellung der Drehachse. Bestehen
    mehrere Setups, gelten sie nur im ersten; danach gibt es wieder einen
    gemeinsamen Nullpunkt
  - die Prüfungen rechnen mit den Blöcken so, wie sie gezeichnet sind. Stehen
    sie auf der Maschine enger, kann das Werkzeug den Nachbarn treffen
  - Auto-Plan für nur ein Teil gibt es beim Fräsen auf dem Tisch, nicht auf der
    Drehachse und nicht beim Plasmaschneiden
  - bei „Teil für Teil“ prüft das Programm nicht, ob ein schon freigefrästes
    Teil noch hält, während das nächste bearbeitet wird
  - der Abstand zählt zwischen den Umrissen ohne Einbuchtungen: In die Ecke
    eines L-förmigen Teils passt kein zweites
  - über einem niedrigen Teil neben einem hohen wird das Rohmaterial bis auf
    seine Höhe abgetragen; das dauert bei großen Unterschieden lange
  - wird neu angeordnet oder ein Teil entfernt, sind Rohteil und Plan neu
    anzulegen
  - Körper aus einer gemeinsamen Datei lassen sich nur zusammen entfernen
- **Modell neu laden:** nur STEP-Dateien. Die Features werden nach Art,
  Richtung, Lage und Größe zugeordnet. Bei mehreren gleich großen Bohrungen,
  die alle verschoben sind, gilt die nächstgelegene; bei gleichen Operationen
  ist das ohne Folgen. Alle Bahnen und die späteren Einspannungen fallen weg,
  ebenso Mantel abtragen, Profil drehfräsen, Rundum 3D und von Hand aus
  Flächen gebildete Features ohne Gegenstück.
- **Noch einmal gesendet:** Ein zweiter Start mit einer Datei geht nur an
  ein offenes Fenster, wenn dort eine STEP-Datei geladen ist und die neue
  auch eine ist. Ob sie zu diesem Teil gehört, entscheidest du in der Frage.
  Ob das Fenster nach vorn kommt oder nur in der Taskleiste auf sich
  aufmerksam macht, entscheidet der Desktop.

## Erkennung

- Bohrungen nur aus zylindrischen Innenflächen.
- Zapfen nur zylindrisch.
- Nuten nur gerade oder D-förmig.
- Durchbrüche nur mit senkrechten Wänden.
- Fasen aus dem Modell nur zwischen 10° und 80° zur Spindelachse.
- Gravuren nur als flache Rillen mit geraden Wänden (bis 3 mm breit, 2 mm
  tief).
- Freiformflächen (B-Spline, Kugel, Torus) werden nur als zusammenhängende
  „Freiform“-Features erkannt; dafür gibt es nur das 3D-Schruppen, das
  3D-Schlichten, das 3D-Restschlichten und das Kehlen nachfahren.
- Flächen, die keine Erkennung nimmt (etwa die Außenzylinder eines
  Drehteils), werden als „Fläche …“ zusammengefasst: auswählbar, aber ohne
  Strategie; die automatische Planung lässt sie aus.
- Features werden Körper für Körper erkannt. Körper, die sich berühren (eine
  Bodenplatte im Durchbruch eines Rahmens), vereinigt das Programm nicht: Es
  plant jeden für sich und verwirft die Bahnen, die in den Nachbarkörper
  laufen, mit dem Hinweis, die Körper im CAD zu vereinigen.

## Bahnen und Werkzeuge

- **2,5D-Bahnen** plus 3D-Schruppen und 3D-Schlichten.
- **Stufenfräsen:** zwischen den Stufen bleibt eine Treppe so hoch wie die
  Stufenhöhe; glatt wird die schräge Fläche erst mit 3D-Schlichten. Beide
  gehen bis etwa 60° Neigung. Es
  rechnet wie das 3D-Schruppen und braucht dessen B-Rep des Teils.
- **3D-Schruppen nur in Ebenen:**
  - nur mit senkrechter Werkzeugachse und auf einem Rohteil
  - „3D Teil“ nur bei einem Modell mit einem Körper; die Einfahr-Helix kann
    bei „3D Feature“ etwas über den Bereich des Features hinausragen
  - Schaft- oder Torusfräser; ein Kugelfräser geht, lässt aber zwischen den
    Ebenen mehr stehen
  - von oben offene Taschen im Teil werden mitgeräumt (Einstieg von innen,
    Helix); Hohlräume unter einem Dach (Hinterschnitte) bleiben stehen
  - was frühere Operationen schon weggenommen haben, wird ausgelassen; kurze
    Wege durch die Luft bleiben, wo Abheben und Wiedereintauchen länger wäre
    oder das Eintauchen nicht erlaubt ist
  - die Stufen zwischen den Ebenen werden danach auf Zwischenebenen (⅓
    Zustellung Abstand) mit Ringen um das Teil nachgeräumt; es bleiben Stufen
    bis zu ⅓ Zustellung stehen, die das 3D-Schlichten nimmt. Wo der
    Nachräumgang keine Einfahrt findet (frei von oben, neben dem Rohteil mit
    dem Sicherheitsabstand) oder die Ebenen mehr als eine Zustellung haben
    stehen lassen, bleibt die volle Stufe stehen (mit Hinweis). Auch eine
    enge Stelle ohne Platz zum Eintauchen (etwa der Grund einer Mulde) bleibt
    mit Hinweis stehen. Steht mehr
    da, als ein Durchgang des Schlichtens nehmen darf, fährt das Schlichten
    parallele Zeilen in Lagen; geht auch das nicht, lehnt die
    Eingriffsprüfung die Schlichtbahn ab
  - ein Hinterschnitt zwischen zwei Schnitten (alle 0,5 mm) kann um weniger
    als das Aufmaß angefahren werden; die Bauteilprüfung prüft das danach
  - Auto-Plan legt es nur für Freiform-Features an (mit 3D-Schlichten);
    sonst über die Kachel
- **3D-Schlichten nur 3-achsig:**
  - Kugel- und Torusfräser folgen der Fläche; ein Schaftfräser auch, lässt
    aber auf Schrägen Stufen zwischen den Bahnen stehen
  - Gravierstichel und Kegelfräser mit bekanntem Winkel gehen auch, in
    parallelen Zeilen; andere Werkzeuge werden abgelehnt
  - Restschlichten: Der Automatikplan legt es nach der Form der Fläche an;
    Rillen zwischen den Zeilen davor (bis 0,3 mm) zählen nicht als Rest. An
    Wänden steiler als etwa 80° wird kein Rest berechnet
  - auf Reliefs und STEP-Flächen kommt ein Kugelfräser bis auf wenige
    Hundertstel an das Modell heran; neben steilen Wänden steht die Bahn 0,03
    bis 0,1 mm höher, ebenso mit Schaft- und Torusfräser oder Stichel
  - Schaft- und Torusfräser schneiden steile Flanken bergauf und fahren dort
    hin und zurück, die Bahn wird dadurch länger; an den Flanken bleiben
    Stufen stehen. In seltenen Fällen verwirft die Prüfung so eine Bahn
    weiterhin. Besser geeignet ist dafür der Kugelfräser
  - Stufen Grob / Gut / Fein: Die Rillenhöhen je Material sind
    Erfahrungswerte und gelten auf ebener Fläche; Drehzahl, Vorschub und
    Fräser wählt die Stufe nicht aus. Nur mit Kugel- und Torusfräser
  - Zeilenrichtung: ein anderer Winkel als 0° oder der Durchgang quer dazu
    fährt an einer STEP-Fläche Zeilen statt Z-Ebenen; der Auto-Plan lässt die
    Zeilen immer entlang X laufen. Der Abstand der Zeilen gilt von oben
    gesehen, an steilen Flanken eines Reliefs wird er auf der Fläche größer.
    „Gleichmäßiger Abstand auch an Flanken“ legt dort Zeilen dazwischen: nur
    auf Reliefs, mit Kugelfräser und ohne den Durchgang quer dazu; der
    Auto-Plan schaltet es nicht ein. Zeilen, die enger als ein Viertel des
    eingestellten Abstands lägen, kommen nicht dazu. Wo die Kugel zu groß für
    eine Rille ist, hilft es nicht
  - Kehlen nachfahren: nur auf Features, die auch das 3D-Schlichten nimmt
    (Freiform, Relief, Tasche, schräge Fläche). Der Auto-Plan legt es nur auf
    Freiformflächen und Reliefs an, ab 20 mm Innenkanten. Flanken, die sich um weniger als etwa 20° knicken,
    zählen nicht als Kehle, auch keine Kehle kürzer als 1 mm. Den Umriss
    eines Reliefs fährt das 3D-Schlichten ab. Neben senkrechten Wänden
    bleibt rund 0,1 mm Abstand, auf großen Teilen mehr. Kurze, steile
    Kehlen, in denen noch zu viel Material für eine Einfahrt steht, bleiben
    aus (mit Hinweis)
  - Hinterschnitte gelten als unerreichbar und werden ausgelassen
  - nach einem 3D-Schruppen wird angenommen, dass höchstens eine
    Zwischenstufe (⅓ Zustellung) plus Aufmaß (und 0,6 mm) über dem Teil
    stehen geblieben ist; die Einfahrten beginnen darüber. Hat der
    Nachräumgang Stücke ausgelassen, gilt eine ganze Zustellung
- **Bohrerspitze:**
  - Bohrer und Zentrierbohrer tragen als Kegel ab (Spitzenwinkel aus der
    Werkzeugtabelle, sonst 118° bzw. 90°); Gewindefräser nur als flache
    Scheibe.
  - Durchgangsbohrungen werden um Spitzenlänge plus 0,5 mm tiefer gebohrt,
    höchstens bis zur Rohteilunterseite. Endet die Bohrung an der
    Unterseite, geht es nur mit Opferplatte tiefer; ohne bleibt unten ein
    Kegelring stehen, den die Restmaterialprüfung zeigt.
  - Ein Sackloch mit flachem Boden wird nach dem Bohren mit einem
    Schaftfräser ohne Eckenradius plan gefräst („Bohrungsgrund planen“:
    Helix ab der Tiefe, bis zu der die Bohrung den vollen Ø hat). Der Fräser
    muss mindestens 0,1 mm kleiner als der Bohrer sein und die Helix fahren
    können; fehlt ein solcher, bleibt der Kegel der Bohrerspitze stehen (mit
    Hinweis). Reiben, Gewindefräsen und Gewindebohren gehen danach bis auf
    den Boden; ohne Bodenfräsen (oder wenn dessen Bahn verworfen wurde) nur
    so tief, wie die Bohrung vom Bohrer her den vollen Durchmesser hat.
- **Gewindebohren nur einfach:**
  - nur Innengewinde, rechtsgängig und zylindrisch (kein NPT), ein Zug ohne
    Spanbruch
  - Das Maschinenprofil sagt, wie die Maschine gewindebohrt („Maschine und
    Achsen“ → „Gewindebohren“). Mit Spindelgeber schreibt der Export
    `G33.1`. Ohne Geber fährt er im Ausgleichsfutter: G1 hinein, M4, G1
    heraus, M3, dazwischen Override aus (M49/M48). Ist nichts eingestellt,
    wird der Export abgelehnt.
  - Der Planer bohrt ein Gewinde nur, wenn die STEP-Datei es nennt und ein
    passender Gewindebohrer (Nenn-Ø, Steigung, Länge) in der Tabelle ist.
    Sonst bohrt er nur das Kernloch; das Gewinde legt man von Hand an. Der
    Knopf „Kernloch …?“ im Featurebaum legt Gewindebohren an, wenn ein
    passender Gewindebohrer da ist, sonst Gewindefräsen.
  - Der Anschnitt gilt immer als Form C (3 Gänge). Im Sackloch endet das
    volle Gewinde 3 Steigungen über der Tiefe, bis zu der die Bohrung den
    vollen Ø hat. In einer Durchgangsbohrung ohne Platz darunter bleiben die
    letzten Gänge unvollständig; das steht als Hinweis an der Bahn.
  - Die Drehzahl ist eine Annahme (vc 8 m/min); über 30 m/min wird
    abgelehnt. Kraft und Leistung werden nicht geprüft.
  - Der Materialabtrag nimmt nur das Kernloch weg; der Gewindering bleibt
    für spätere Operationen stehen.
- **Reiben nur einfach:**
  - ein Zug mit Vorschub hinein und heraus, ohne Verweilzeit
  - Passungen (H7 usw.) werden nicht aus STEP gelesen. Der Planer reibt nur,
    wenn kein Bohrer im Bohrungsmaß, aber eine Reibahle da ist; sonst legt
    man „Reiben“ von Hand an.
  - Die Schnittwerte sind eine Annahme aus den Bohrwerten (40 % der
    Schnittgeschwindigkeit, 2,5-facher Vorschub je Umdrehung).
  - Die Reibzugabe (0,05–0,5 mm) prüft das Programm aus den Werkzeugdaten.
    Der Materialabtrag ist dafür zu grob; er erkennt nur eine nicht oder zu
    flach vorgebohrte Bohrung.
- Kein Taschenräumen mit Kegelfräser.
- Ecken nacharbeiten geht nur nach einer Tasche oder Kontur am selben Feature
  und nur mit Schaft- oder Torusfräser. Der Auto-Plan legt es nur mit einem
  vorhandenen kleineren Fräser an, der tief genug reicht.
- Rohteile nur als Quader, gedrehter Quader, Zylinder oder grobes Voxelmodell,
  nicht als beliebiger Körper.
- Ist trochoidales Räumen nicht möglich, weicht das Programm auf Stock-Räumen
  aus (mit Hinweis).

## NC-Export

- **Postprozessoren als JavaScript** im Datenordner (`posts`): mitgeliefert
  LinuxCNC, Fanuc, Haas, Heidenhain, Grbl 1.1, grblHAL, FluidNC, Mach3, Mach4,
  UCCNC und QtPlasmaC; kein Skript für Siemens oder WinPC-NC.
  Gewindebohren gibt es nur für LinuxCNC, UCCNC, Fanuc (dort nur starr mit
  M29), Haas (nur starr, ohne M29) und Heidenhain (nur starr, Zyklus 207), 4-Achs-simultan nur für LinuxCNC, Haas
  und UCCNC, die Drehachse nicht für die Grbl-Familie und Heidenhain und M6 nicht für Grbl und FluidNC. Die Ausgabe eines Skripts
  muss beim Zurücklesen dasselbe tun wie das geprüfte Programm; Zeilen mit
  Parametern, Ausdrücken oder Bedingungen (QtPlasmaC-Tube-Modus) müssen
  dafür wörtlich gleich bleiben. Der Rückleser kennt keine Makros (`G65`),
  kein `G28`/`G30`, keine Radiuskorrektur und keine Zyklen außer G81/G83
  und G84 als starres Gewindebohren nach Fanuc-Art.
  Ein neues Programm zuerst in der Luft fahren.
- **Heidenhain:** nur Klartext, nur Millimeter, nur drei Achsen (kein
  `PLANE`, kein `M128`), nur mit M6 und Werkzeuglänge aus der
  Werkzeugtabelle. Die Nullpunkte liegen fest in den Zeilen 1 bis 6 der
  Preset-Tabelle. Beim Tiefbohren mit Zyklus 200 endet der erste Hub wie im
  geprüften Programm, die weiteren sind bis zu 0,2 mm kürzer. Der Rückzug
  mit `M91` rechnet ab dem Maschinennullpunkt; ob er oben liegt, hängt von
  der Maschine ab. Das Programm trägt den vorgeschlagenen Dateinamen, nicht
  einen im Speicherfenster geänderten.
- **G0/G1**, dazu `G33.1` beim Gewindebohren mit Spindelgeber; `G2`/`G3`
  und `G81`/`G83`, wenn das im Maschinenprofil eingeschaltet ist.
- **Radiuskorrektur (G41/G42)** nur zum Nachstellen des Maßes, höchstens
  0,2 mm je Seite, nur mit LinuxCNC, Fanuc und Haas und in Millimetern: für
  Außenkonturen mit
  Anfahrbogen und fürs Helixbohren. Nicht für Innenkonturen, Taschen, Nuten,
  Haltestege und adaptives Konturfräsen. Die Bahn enthält den Fräserradius
  weiterhin. Geprüft und simuliert wird sie mit der Korrektur 0; was der
  eingetragene Wert verschiebt, prüft niemand. Bei Fanuc und Haas steht der Wert
  in der Tabelle der Maschine, dort begrenzt ihn auch niemand. An einer Fanuc
  oder Haas ist das nicht erprobt. Das Programm zuerst in der Luft fahren.
- **Kreisbögen nur in XY** (G17), mit Mittelpunkt `I J`, auf Wunsch
  helikal. Kein `R`, kein voller Kreis (`P`), kein Bogen über 350°. Die
  Bahnen bleiben intern Polygone. Ein Bogen ersetzt eine Folge von
  Vorschüben nur, wenn jeder Punkt höchstens 0,002 mm und jede Sehne
  höchstens 0,005 mm vom Bogen entfernt liegt. Dafür werden Kreise feiner
  zerlegt (0,004 mm Sehnenfehler), auch die Konturen aus der STEP-Datei (außer an Fasen); das
  macht Bahnen ohne Bögen länger. Ellipsen, Splines und Freiformbahnen
  bleiben Geraden.
- **Bohrzyklen nur G81 und G83**, immer mit G98 (zurück auf die
  Starthöhe) und danach G80; kein G73 (Spanbruch), keine Zyklen beim Reiben
  oder Helixbohren. Wie weit G83 nach dem Ausspanen im Eilgang wieder in die
  Bohrung fährt, legt `G83_PECK_CLEARANCE` in der INI der Maschine fest. Das
  Programm kennt den Wert nicht und prüft nur, dass dieser Eilgang in der
  schon gebohrten Strecke bleibt; der Wert muss positiv und kleiner als die
  Zustellung sein. Die Zwischentiefen rechnet die Steuerung aus R und Q; sie
  weichen höchstens 0,001 mm von der geprüften Bahn ab. Passt eine Bohrung
  nicht genau in einen Zyklus, bleibt sie als einzelne Bewegungen stehen.
- Nur absolut (G90), kein G91. Fräsprogramme in Millimetern (G21) oder Zoll
  (G20), Plasmaprogramme nur in Millimetern.
- Das Vorausschauen (Look-ahead) der Steuerung wird nicht nachgebildet.
- Ein 3+1-Programm lässt sich nur exportieren, wenn die Drehachsausgabe im
  Setup eingeschaltet ist.
- Eine Drehachse ohne eingetragene Grenzen gilt als endlos drehend. Ob die
  Maschine das kann (Kabel, Schläuche am Futter), prüft das Programm nicht.
- Drehlagen werden nur geplant, wenn das Teil im Futter der Drehachse
  gespannt ist. Ein Teil, das auf dem Tisch liegt, bekommt für seine
  Unterseite einen Befund (Umspannen nötig).
- Unsichere oder nicht prüfbare Bahnen werden nicht exportiert.
- Operationen ohne Bahn fehlen im NC-Programm. Es wird trotzdem geschrieben;
  ein Fenster und der Programmkopf nennen die fehlenden Operationen.

## Plasmaschneiden

- Nur ebene Platten mit senkrechten Wänden und Ausschnitte in der Wand von
  runden, Vierkant- und Rechteckrohren auf der Drehachse. Die Konturen kommen
  aus einem Schnitt in halber Platten- oder Wanddicke. Fasen und schräge
  Schnitte gibt es nicht.
- Abgelängt wird nur an Enden, über die das Rohteil hinausreicht. Vierkant-
  und Rechteckrohre nur mit ebenen Enden (gerade oder Gehrung) und nur im
  Tube-Modus; ohne ihn kann die Höhenregelung den Ecken nicht folgen. Der
  Brenner steht senkrecht zur Oberfläche, eine Gehrung ist also keine
  Fasenfläche. Das Rohr muss mittig auf der Drehachse sitzen; andere Teile im
  Futter werden abgelehnt.
- Geschnitten wird nur von oben; ein gekippter Nullpunkt wird abgelehnt.
  Beim Rohr dreht die Achse dafür den Ausschnitt nach oben.
- Vervielfältigen ordnet gleiche Teile im Raster an. Verschachteln ordnet
  verschiedene, gleich dicke Teile automatisch an: gut, aber nicht garantiert am
  engsten, und ohne Verschieben von Hand. Gemeinsame Schnitte gibt es nur an
  geraden Kanten ab 10 mm. Die Tafel gilt für den Schnittspalt, mit dem sie
  angeordnet wurde; liegen Teile für ein anderes Material zu eng, werden ihre
  Umrisse abgelehnt. Eine STEP-Datei mit mehreren Körpern bleibt als Ganzes zusammen.
- **Rollen der Körper** (Fertigteil, Rohteil, Spannmittel, Hilfsgeometrie):
  - das Programm rät keine Rolle; bei mehreren Körpern legst du sie fest
  - Spannmittel aus der Datei bewegen sich mit dem Modell, auch beim Umspannen
  - eine Hilfsgeometrie wird nirgends geprüft; ob der Körper auf der Maschine
    wirklich fehlt, weißt nur du
  - hat ein Körper eine andere Rolle als Fertigteil (oder keine), öffnet eine
    ältere Programmversion das Projekt nicht
- Die Werte für langsameres Schneiden hängen von der Plasmaquelle ab; ab Werk
  sind diese Regeln aus.
- Gemeinsamer Schnitt beim Vervielfältigen nur bei Teilen mit geraden Kanten
  an allen vier Seiten (Ecken dürfen rund, gefast oder ausgeklinkt sein);
  sonst wird mit Steg angeordnet. Bei solchen Teilen, die keine Rechtecke
  sind, beginnen die weiteren Schnittstücke im schon geschnittenen Spalt
  (Einstich im Spalt), und die Restecken zwischen vier Teilen fallen
  heraus.
- Löcher, die kleiner als der Schnittspalt sind, werden nicht geschnitten.
- Das Programm ist nur für QtPlasmaC (LinuxCNC). Höhe und THC regelt
  QtPlasmaC; das Programm enthält kein Z. Ausnahme sind Rohre im Tube-Modus
  (LinuxCNC ab 2.10): Z kommt aus dem Programm, THC ist aus.
- Rohrprogramme zuerst ohne Lichtbogen fahren.
- Mit Plasma wird kein Maschinentisch dargestellt oder geprüft.

## Laserschneiden

- Der Laser nutzt die Planung vom Plasma; die Grenzen oben gelten auch hier.
- Leistung, Gas, Druck, Fokus und Pulsfrequenz schaltet das Programm nicht. Sie
  stehen als Text im Programmkopf.
- Das Einstechen kennt nur Höhe und Zeit, keine Leistungsstufen.
- Graviert werden aufgelegte Texte und Zeichnungen auf ebenen Flächen von oben
  und rund um runde Rohre und Wellen im Futter, keine Vierkantrohre im Futter
  und keine Fotos. Gravieren und Schneiden kommen in zwei
  Programme. Die Tiefe wird nicht berechnet.
- QtPlasmaC behandelt jede gravierte Linie wie einen Schnitt mit eigenem Start.
  Viele kurze Linien dauern deshalb lange.
- Der kleinste Schnittspalt ist 0,1 mm.
- Im Tube-Modus tastet das Programm das Rohr mit `G38.2` an. Dafür braucht der
  Laserkopf ein Schaltsignal.
- Die Werte ab Werk sind Beispiele, keine Angaben eines Herstellers.

## Kollision und Simulation

- Werkzeuge, deren Schneidengeometrie nicht abgebildet ist, bekommen keine
  Freigabe.
- Reicht die Rechengenauigkeit für ein Segment nicht, gilt es als unsicher
  und wird gesperrt.
- Die Maschine wird nur als Tisch, Spindelnase und Arbeitsraum
  berücksichtigt, nicht als vollständiges Maschinenmodell.
- In gedrehten 3+1-Setups prüft die Simulation entlang der Werkzeugachse
  des Setups. Tisch und Arbeitsraum drehen dabei nicht mit. Ist die Achsmitte
  nicht bekannt, entfällt dort die Prüfung gegen Tisch und Arbeitsraum (wie
  beim Export).
- Beim Abwickeln prüft die Simulation an jeder Stelle Spannmittel, Tisch und
  Arbeitsraum. Eilgänge im Material werden beim Berechnen der Bahn und beim
  Export geprüft, nicht beim Abspielen.
- **Prüfung gegen das Fertigteil:**
  - schmale Rippen und Stifte findet sie auch zwischen den Strahlen ihres
    0,5-mm-Rasters; niedriger als 0,1 mm zählen sie als Flächenkrümmung
  - seitliche Schnitte in eine Wand meldet sie erst ab rund 0,25 mm
  - Reliefs aus STL prüft sie nur im 0,5-mm-Raster
- **Oberfläche messen:**
  - gemessen wird entlang der senkrechten Strahlen der Simulation (rund 0,2 mm
    Abstand, bei großen Teilen gröber), bei Stäben auf der Drehachse quer zur
    Achse
  - Flächen, die steiler als 80° dazu stehen, und verdeckte Flächen werden
    nicht gemessen
  - die Zahlen dienen dem Vergleich, der Export hängt nicht davon ab
- Für die Zustellungsprüfung späterer Operationen gilt das beim Abwickeln
  entfernte Material als noch vorhanden (sichere Seite).

## Plattform

- **Entwickelt und getestet unter Linux** (x86-64). Für Windows gibt es ein
  portables ZIP; dort laufen die Vergleichstests am Referenzteil, aber nicht
  bei jeder Änderung alle Tests. Die Skripte sind Bash (unter Windows in Git
  Bash).
- **macOS ist ein Versuch:** ein ZIP nur für Macs mit Apple-Chip, ab macOS
  13.3. Beim Bau werden Start, Import und Planen an einem Testteil automatisch
  geprüft, die übrigen Tests laufen dort nicht. Die App ist nicht bei Apple angemeldet und muss beim
  ersten Start in den Systemeinstellungen erlaubt werden. Updates lädt das
  Programm dort nicht selbst.
- Unter Wayland läuft das Fenster über XWayland. Mit `CAM_DEVELOP_WAYLAND=1`
  läuft es nativ unter Wayland.
- Der CAD-Kern (Open CASCADE) ist nicht threadsicher. Deshalb laufen der
  Import in einem eigenen Prozess und die Tests einzeln.
