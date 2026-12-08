# Grenzen von cam-develop im Detail

**Deutsch** · [English](LIMITATIONS.md)

Die Kurzfassung steht in der [README](../README.md#was-das-programm-nicht-kann).
Hier sind alle Grenzen aufgeführt, die der Code zeigt.

## Maschine und Achsen

- **Höchstens 3+1 Achsen.** Beim Schneiden bewegen sich nur X, Y und Z. Die
  eine Drehachse (A, B oder C) positioniert nur und wird dann geklemmt.
- **Keine Simultanbearbeitung mit 4 oder 5 Achsen** und keine zweite
  Drehachse. Lagen, die nur mit einer zweiten Drehachse erreichbar wären,
  werden abgelehnt.
- **Nur Fräsen.** Kein Drehen, kein Drahterodieren, keine Blechbearbeitung.
- Ohne eingerichtete Drehachse werden Taschen, Nuten, Zapfen und Fasen nur
  von oben (+Z) erkannt. Das Teil muss dann von Hand umgelegt werden („Seite
  auf Tisch“).

## Import

- **Nur STEP** als CAD-Format. Kein IGES, STL, OBJ, Parasolid und kein
  natives CAD-Format.
- G-Code-Import nur als vereinfachte Teilmenge:
  - Bögen nur in XY, sie werden in kurze Geraden zerlegt
  - M6 wird ignoriert
  - keine Zyklen, keine Variablen und Unterprogramme
- Die STEP-Datei wird nicht ins Projekt eingebettet; sie muss am
  gespeicherten Ort liegen.

## Erkennung

- Bohrungen nur aus zylindrischen Innenflächen.
- Zapfen nur zylindrisch.
- Nuten nur gerade oder D-förmig.
- Durchbrüche nur mit senkrechten Wänden.
- Fasen aus dem Modell nur zwischen 10° und 80° zur Spindelachse.
- Gravuren nur als flache Rillen mit geraden Wänden (bis 3 mm breit, 2 mm
  tief).
- Freiformflächen werden nicht als Feature erkannt; dafür gibt es nur das
  3D-Schruppen und das 3D-Schlichten.

## Bahnen und Werkzeuge

- **2,5D-Bahnen** plus 3D-Schruppen und 3D-Schlichten.
- **3D-Schruppen nur in Ebenen:**
  - nur mit senkrechter Werkzeugachse und auf einem Rohteil
  - Schaft- oder Torusfräser; ein Kugelfräser geht, lässt aber zwischen den
    Ebenen mehr stehen
  - von oben offene Taschen im Teil werden mitgeräumt (Einstieg von innen,
    Helix); Hohlräume unter einem Dach (Hinterschnitte) bleiben stehen
  - zwischen den Ebenen bleiben Stufen bis zu einer Zustellung stehen; die
    nimmt das 3D-Schlichten. Ist dessen Zustellung kleiner als die Stufen
    plus Aufmaß, lehnt die Eingriffsprüfung die Schlichtbahn ab
  - ein Hinterschnitt zwischen zwei Schnitten (alle 0,5 mm) kann um weniger
    als das Aufmaß angefahren werden; die Bauteilprüfung prüft das danach
  - Auto-Plan legt es nur für Freiform-Features an (mit 3D-Schlichten);
    sonst über die Kachel
- **3D-Schlichten nur 3-achsig:**
  - Kugel- und Torusfräser folgen der Fläche; ein Schaftfräser auch, lässt
    aber auf Schrägen Stufen zwischen den Bahnen stehen
  - andere Werkzeuge werden abgelehnt
  - Hinterschnitte gelten als unerreichbar und werden ausgelassen
  - nach einem 3D-Schruppen wird angenommen, dass höchstens eine Zustellung
    plus Aufmaß (und 0,3 mm) über dem Teil stehen geblieben ist; die
    Einfahrten beginnen darüber
- **Bohrerspitze:**
  - Bohrer und Zentrierbohrer tragen als Kegel ab (Spitzenwinkel aus der
    Werkzeugtabelle, sonst 118° bzw. 90°); Gewindefräser nur als flache
    Scheibe.
  - Durchgangsbohrungen werden um Spitzenlänge plus 0,5 mm tiefer gebohrt,
    höchstens bis zur Rohteilunterseite. Endet die Bohrung an der
    Unterseite, geht es nur mit Opferplatte tiefer; ohne bleibt unten ein
    Kegelring stehen, den die Restmaterialprüfung zeigt.
  - Ein Sackloch mit flachem Boden bekommt keinen flachen Boden: die
    Bohrerspitze lässt einen Kegel stehen. Reiben und Gewindefräsen gehen
    dort nur so tief, wie die Bohrung den vollen Durchmesser hat.
- **Kein Gewindebohren** (kein G84/G33); Gewinde werden nur gefräst.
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
- Rohteile nur als Quader, gedrehter Quader, Zylinder oder grobes Voxelmodell,
  nicht als beliebiger Körper.
- Ist trochoidales Räumen nicht möglich, weicht das Programm auf Stock-Räumen
  aus (mit Hinweis).

## NC-Export

- **Nur LinuxCNC.** Kein Postprozessor für Fanuc, Heidenhain, Siemens, GRBL
  oder andere Steuerungen.
- **Nur G0/G1.** Keine Kreisbögen (G2/G3) im Programm, keine
  Fräserradiuskorrektur (G41/G42), keine Bohrzyklen (G81–G83). Tieflochbohren
  wird als einzelne Bewegungen ausgeschrieben.
- **Nur Millimeter** (G21) und absolut (G90). Kein Zoll-Programm, kein G91.
- Das Vorausschauen (Look-ahead) der Steuerung wird nicht nachgebildet.
- Ein 3+1-Programm lässt sich nur exportieren, wenn die Drehachsausgabe im
  Setup eingeschaltet ist.
- Drehlagen werden nur geplant, wenn das Teil im Futter der Drehachse
  gespannt ist. Ein Teil, das auf dem Tisch liegt, bekommt für seine
  Unterseite einen Befund (Umspannen nötig).
- Unsichere oder nicht prüfbare Bahnen werden nicht exportiert.

## Kollision und Simulation

- Werkzeuge, deren Schneidengeometrie nicht abgebildet ist, bekommen keine
  Freigabe.
- Reicht die Rechengenauigkeit für ein Segment nicht, gilt es als unsicher
  und wird gesperrt.
- Die Maschine wird nur als Tisch, Spindelnase und Arbeitsraum
  berücksichtigt, nicht als vollständiges Maschinenmodell.

## Plattform

- **Entwickelt und getestet unter Linux** (x86-64). Windows ist im Prinzip
  möglich, aber nicht getestet; die Skripte sind Bash. macOS wird nicht
  unterstützt.
- Unter Wayland läuft das Fenster über XWayland. Mit `CAM_DEVELOP_WAYLAND=1`
  läuft es nativ unter Wayland.
- Der CAD-Kern (Open CASCADE) ist nicht threadsicher. Deshalb laufen der
  Import in einem eigenen Prozess und die Tests einzeln.
