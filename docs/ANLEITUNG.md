# CAMbene – Anleitung

**Deutsch** · [English](MANUAL.md)

Diese Anleitung erklärt zuerst alle Einstellungen im Setup. Danach führt sie
vom Start des Programms bis zum fertigen NC-Programm.
Sie zeigt zwei Beispiele:

- ein eckiges Werkstück: `testdata/feature_gallery.step`
- ein rundes Werkstück auf der 4. Achse: `testdata/stl/rundstab_berlin.stl`

Beide Dateien liegen im Repository im Ordner `testdata`.

> **Wichtig:** Das Programm ist in Entwicklung. Prüfe jedes NC-Programm,
> bevor es an einer echten Maschine läuft. Sieh es dir in der Simulation an.
> Fahre den ersten Lauf über dem Werkstück und mit wenig Vorschub.

---

## Inhalt

1. [Das Setup: jede Einstellung erklärt](#1-das-setup-jede-einstellung-erklärt)
2. [Was das Programm macht](#2-was-das-programm-macht)
3. [Installieren und starten](#3-installieren-und-starten)
4. [Der erste Start nach einer neuen Installation](#4-der-erste-start-nach-einer-neuen-installation)
5. [Das Programmfenster](#5-das-programmfenster)
6. [Einmal einrichten: Maschine und Werkzeuge](#6-einmal-einrichten-maschine-und-werkzeuge)
7. [Beispiel 1: ein eckiges Werkstück](#7-beispiel-1-ein-eckiges-werkstück)
8. [Beispiel 2: ein rundes Werkstück auf der 4. Achse](#8-beispiel-2-ein-rundes-werkstück-auf-der-4-achse)
9. [Beispiel 3: ein Relief](#9-beispiel-3-ein-relief)
10. [Das NC-Programm lesen](#10-das-nc-programm-lesen)
11. [Projekt speichern und neu beginnen](#11-projekt-speichern-und-neu-beginnen)
12. [Wenn etwas nicht geht](#12-wenn-etwas-nicht-geht)
13. [Wo die Dateien liegen](#13-wo-die-dateien-liegen)

---

## 1. Das Setup: jede Einstellung erklärt

Klicke oben auf **Setup**. Es öffnet sich ein Fenster. Links stehen die
Seiten, in drei Gruppen:

- **Maschine:** Maschine und Achsen, Plasma, Laser, Standard-Halter, Arbeitsraum,
  Sicherheit
- **Werkstück:** Spannen und Opferplatte, Nullpunkt (WCS), Lage beim Import
- **Anzeige und Prüfung:** Anzeige, Simulation (Raster), Prüfung und
  Diagnose, Restmaterial und Export, Sprache, Updates

Rechts stehen die Einstellungen der gewählten Seite. Eine Änderung gilt
sofort. Das Programm merkt sie sich auch für den nächsten Start. Fährst du
mit der Maus über ein Feld, erscheint ein Hinweis mit mehr Text.

Viele Einstellungen ändern die Bahnen. Dann steht unten eine Meldung, zum
Beispiel „Bahnen neu berechnen“. Berechne die Bahnen dann neu.

### 1.1 Setups unter eigenem Namen

Oben im Fenster kannst du alle Einstellungen unter einem Namen sichern. Das
hilft, wenn du mehrere Maschinen hast.

- **Gespeicherte Setups:** Liste der gesicherten Setups.
- **Laden:** Übernimmt das gewählte Setup. Die jetzigen Einstellungen werden
  ersetzt. Sichere sie vorher, wenn du sie noch brauchst.
- **Speichern unter…:** Sichert die jetzigen Einstellungen unter einem Namen.
  Gibt es den Namen schon, wird das alte Setup ersetzt.
- **Löschen:** Löscht das gewählte Setup. Das Programm fragt vorher.

Gesichert werden: die Maschine mit Achsen, Steuerung, Verfahrgrenzen und
Plasma, der Standard-Halter, die Sicherheit, die Lage beim Import, die
Anzeige und das Raster. Nicht gesichert werden: Opferplatte, Bestätigung der
Spannmittel, Nullpunkt, Sprache und Update-Suche. Die Setups liegen als
Dateien im Ordner `setups` des Datenordners.

### 1.2 Maschine und Achsen

Hier beschreibst du deine Fräsmaschine. Diese Werte bestimmen die
Schnittwerte, das NC-Programm und die Kollisionsprüfung.

**Name und Spindel**

- **Name:** Der Name der Maschine. Er dient nur zur Anzeige. Er steht auch in
  der Werkzeugtabelle.
- **Drehzahl von … bis:** Die kleinste und die größte Drehzahl der Spindel.
  Rechnet das Programm eine Drehzahl außerhalb aus, nimmt es die Grenze.
- **Leistung:** Die Nennleistung der Spindel in kW. Daraus folgt, wie viel
  Material je Minute abgetragen werden darf. Danach richtet sich die
  Zustellung aller Fräsoperationen. 0 heißt: unbekannt.
- **Wirkungsgrad η:** Der Anteil der Leistung, der an der Schneide ankommt.
  Der Rest geht in Motor und Antrieb verloren. Nutzbar ist Leistung × η.
  Üblich ist 0,8.
- **Drehmoment:** Das größte Drehmoment der Spindel in Nm. Braucht ein
  Schnitt mehr, gibt es eine Warnung. 0 heißt: keine Prüfung.
- **Hochlauf:** Wartezeit nach dem Einschalten der Spindel, bis sie ihre
  Drehzahl hat. Das NC-Programm schreibt dafür `G4 P…` nach `M3`/`M4`.
  0 heißt: nicht warten.
- **Steifigkeit:** Wie steif das Gestell der Maschine ist, in Prozent. Das
  Programm rechnet die Zustellung zuerst aus der vollen Leistung. Dann senkt
  es sie auf diesen Anteil. Vorschub und Spandicke bleiben gleich.
  - 100 %: Werte für Industriemaschinen. Adaptives Räumen mit 15 % des
    Werkzeug-Ø seitlich. Bohren mit der Schnittgeschwindigkeit aus der
    Tabelle.
  - unter 100 %: Werte für Portalmaschinen. Adaptives Räumen mit 10 % des
    Werkzeug-Ø seitlich. Bohren 25 % langsamer.

**Steuerung und NC-Programm**

- **Steuerung:** Der Postprozessor. Er schreibt das NC-Programm für deine
  Steuerung. Mitgeliefert sind LinuxCNC, Fanuc, Haas, Heidenhain, Grbl 1.1, grblHAL,
  FluidNC, Mach3, Mach4 und UCCNC. Es sind JavaScript-Dateien im Ordner
  `posts`. Eigene Dateien dort erscheinen auch in der Liste.
  - Unter der Auswahl steht, was die Steuerung kann. Was sie nicht kann,
    schaltet das Programm ab oder sperrt es mit Grund.
  - Das Programm liest jede Ausgabe zurück. Sie muss genau dasselbe tun wie
    das geprüfte Programm. Sonst wird der Export gesperrt.
  - `G53` setzt voraus, dass die Maschine referenziert ist.
  - **Heidenhain** bekommt Klartext in einer Datei mit der Endung `.h`.
    Stelle dafür den Werkzeugwechsel auf M6 mit `G43 H…` und die Einheit auf
    Millimeter. Setze den Nullpunkt an der Steuerung in der Preset-Tabelle:
    G54 ist Zeile 1, G55 ist Zeile 2 und so weiter bis G59 in Zeile 6. Der
    Rückzug fährt mit `M91` auf die Rückzugshöhe aus dem Setup. Prüfe, dass
    diese Höhe an deiner Maschine oben liegt.
- **Einstellungen für …:** Manche Steuerungen haben eigene Einstellungen,
  zum Beispiel Fanuc, Haas und Heidenhain: Programmnummer, Satznummern, Endlage und mehr.
  Sie stehen direkt unter der Steuerung. **Alle auf Standard** setzt sie
  zurück. Ab Werk sind sie aus.
- **Einheit im NC-Programm:** Millimeter oder Zoll. Das betrifft nur die
  geschriebene Datei. Geplant und geprüft wird immer in Millimetern. Für Zoll
  rechnet das Programm um: Wege mit 5 Nachkommastellen, Vorschub in Zoll je
  Minute. Plasma bleibt in Millimetern. Die Einheit der Anzeige stellst du
  unter **Sprache** ein.

**Werkzeugwechsel**

- **Werkzeugwechsel:** Wie das NC-Programm Werkzeuge wechselt.
  - „Manuell: anhalten, einspannen, Z antasten“: Das Programm hält mit `M0`
    an. Eine Meldung nennt das nächste Werkzeug. Du spannst es ein und tastest
    Z an. Das ist die Grundeinstellung.
  - **Längensensor:** Nur bei „Manuell“ und nur für LinuxCNC. Mit dem Haken
    „Werkzeuglänge am Sensor messen“ misst das Programm jedes Werkzeug nach
    dem Einspannen selbst. Ab Werk ist er aus. Alles dazu steht in
    [6.3](#63-werkzeuglänge-am-sensor-messen).
  - „M6 Werkzeugwechsel“: Das Programm schreibt `T… M6`. Die Länge kommt aus
    der Werkzeugtabelle der Steuerung.
- **Befehl:** Nur bei M6. Ein eigener M-Code statt `M6`, zum Beispiel `M106`
  für ein eigenes Wechselmakro. Er steht hinter der T-Nummer: `T5 M106`.
  Leer heißt: `M6`.
- **Werkzeuglänge:** Nur bei M6. „G43 H… nach M6 schreiben“ schreibt nach
  jedem Wechsel die Längenkorrektur. Schalte es aus, wenn das M6 deiner
  Steuerung die Länge selbst setzt (Remap). Wie M6 und ein
  Werkzeuglängensensor zusammenarbeiten, steht in
  [6.4](#64-messen-mit-m6-und-einem-eigenen-messmakro).

**Bögen und Bohren**

- **Kreisbögen:** „Kreise und Helixe als G2 / G3 ausgeben“. Das Programm wird
  kürzer und die Bewegung gleichmäßiger. Ein Bogen weicht höchstens 0,007 mm
  von der Bahn ab. Aus: viele kurze `G1`. Ab Werk aus.
- **Bohrzyklen:** „Bohren als G81 / G83 ausgeben“. `G81` bohrt in einem Zug,
  `G83` bohrt tief mit Spanbrechen. Aus: einzelne `G0`/`G1`. Ab Werk aus.
  Bei LinuxCNC fährt `G83` zwischen den Zustellungen bis `G83_PECK_CLEARANCE`
  aus der INI-Datei zurück. Dieser Wert muss größer als 0 und kleiner als die
  Zustellung sein.
- **Zentrieren:** „Vor dem Bohren zentrieren“. Der Auto-Plan setzt dann vor
  das Bohren eine Operation mit dem Zentrierbohrer. Er geht mit dem
  Zapfen und 0,5 mm vom Kegel hinein, das reicht, damit der Bohrer nicht
  verläuft. Ohne Zapfen wird der Kegel so breit wie die Bohrung, höchstens so
  breit wie das Werkzeug. Die Spitze geht nicht tiefer als die Bohrung. Eine
  andere Tiefe trägst du in der Operation ein. Ausgefräste Bohrungen werden nicht zentriert. Gilt beim
  nächsten Planen.
- **Außenkontur:** Wann die Außenkontur des Teils gefräst wird. Solange sie
  fehlt, sitzt das Teil fest im Rohteil.
  - „Nach dem Bohren“: Erst werden alle Bohrungen der Aufspannung gebohrt,
    dann kommt die Außenkontur. Danach folgen noch Gewinde, Gravuren,
    3D-Schlichten und Fasen. Das ist die Grundeinstellung.
  - „Ganz zum Schluss“: Die Außenkontur kommt nach allen anderen
    Operationen. Nur die Fasen folgen ihr, weil sie ihre fertige Kante
    brauchen.
  - „Frei“: Keine Regel. Die Außenkontur ordnet sich nach ihrer Art ein,
    also nach den Taschen und vor dem Bohren.

  Die Reihenfolge ändert sich sofort, ohne neuen Plan. Berechne danach die
  Bahnen neu. Die Regel gilt auch, wenn du die Reihenfolge von Hand
  änderst.
  Unabhängig davon wird jede Bohrung zuerst gebohrt und erst danach gerieben
  oder mit einem Gewinde versehen.
- **Gewindebohren:** Wie Gewinde gebohrt werden.
  - „Spindelgeber vorhanden (G33.1)“: starres Gewindebohren.
  - „Kein Geber, Ausgleichsfutter (G1 / M4)“: hinein mit `G1`, Spindel
    umkehren mit `M4`, heraus mit `G1`.
  - „Nicht eingestellt“: Es werden keine Gewinde gebohrt. Der Auto-Plan lehnt
    Gewindebohren dann ab.

**Aufnahme**

- **Aufnahme:** Die Werkzeugaufnahme der Spindel, zum Beispiel ISO 20, SK 30
  oder ER direkt in der Spindel. Sie bestimmt, welche Halter aus dem Katalog
  passen. Sie bestimmt auch die Kontur über dem Halter für die
  Kollisionsprüfung.
- **Flansch/Bund am Halter gemessen:** Erscheint nur, wenn es für die Aufnahme
  keine Herstellerzeichnung gibt. Ohne Messung rechnet das Programm mit
  angenommenen Maßen. Miss dann am Halter nach und trage ein:
  - **Flansch Ø:** der Außendurchmesser des Flanschs.
  - **Flansch Dicke:** die Dicke entlang der Spindelachse.
  - **Spindelanlage → Flansch:** der Abstand von der Anlagefläche der Spindel
    bis zum Flansch.

**Achsen**

- **Anzahl:** 3 Linearachsen oder 4 (X/Y/Z und eine Drehachse). Mit 4 Achsen
  erscheint unten der Abschnitt **Drehachse**. Nach einer Änderung plane neu.
- **Rückzug (G53 Z):** Die Maschinen-Höhe, auf die das Werkzeug vor jedem
  Werkzeugwechsel und vor jeder Drehung fährt. Bei LinuxCNC meist 0, das ist
  ganz oben.

**Drehachse** (nur bei 4 Achsen)

- **Achse:** Um welche Linearachse sich die Drehachse dreht: A um X, B um Y
  oder C um Z. „nicht eingerichtet“ heißt: Die Achse ist da, wird aber nicht
  benutzt. Das ist die Grundeinstellung.
- **Verfahrgrenzen:** „begrenzt“ mit **von** und **bis** in Grad, zum
  Beispiel wegen Kabeln. Oder „endlos drehbar“.
- **Achsmitte:** Ob du weißt, wo die Drehachse im Nullpunkt G54 liegt.
  - „bekannt (in G54)“: Trage **Mitte X/Y/Z** ein, einen Punkt auf der Achse.
    Dann gilt ein Nullpunkt für alle Drehlagen. Das Programm rechnet um.
  - nicht bekannt: Jede Drehlage hat ihren eigenen Nullpunkt. Du tastest nach
    jedem Drehen neu an.
- **Drehsinn:** „umgekehrt“, wenn deine Achse gegen die Rechte-Hand-Regel
  dreht. Die Regel: Der Daumen zeigt in +X (bei A). Eine positive Drehung geht
  in Richtung der Finger. Prüfe das im Zweifel ohne Werkstück.

**Futter / Achslage** (nur bei 4 Achsen)

- **Backenfutter eingetragen:** Schalte es ein, wenn ein Backenfutter auf der
  Drehachse sitzt. Nur dann kannst du ein Teil auf der 4. Achse spannen. Das
  Futter zählt dann auch in der Kollisionsprüfung. Typisch ist ein K11-100.
  Miss die Werte trotzdem an deinem Futter nach.
- **Achshöhe über Tisch:** Wie hoch die Mitte der Achse über der Tischfläche
  liegt. Steht im Datenblatt des Teilapparats.
- **Lage quer zur Achse:** Wie weit die Achse quer von der Tischmitte
  entfernt ist.
- **Futter-Planfläche:** Wo die vordere Fläche des Futters entlang der Achse
  liegt, gemessen von der Tischmitte.
- **Futter-Ø:** Der Außendurchmesser des Futters. So weit reichen auch die
  Backen höchstens.
- **Futterlänge:** Die Länge des Futterkörpers hinter der Planfläche.
- **Backenüberstand:** So weit ragen die Backen vor die Planfläche.
- **Futter-Modell:** Das 3D-Modell des Futters für Anzeige und Kollision.
  **Standard** ist das mitgelieferte K11-100. Mit **Futter-STEP…** wählst du
  eine eigene Datei. Ihre Achse muss in +X zeigen, die Planfläche bei X 0
  liegen.
- **Futter-Lage:** **Futter ausrichten** zeigt Pfeile am Futter. Damit
  schiebst du es, bis es zum echten passt. Raster 1 mm, mit Shift 0,1 mm.
  **Esc** oder **Fertig** beendet. Sonst steht das Futter fest wie der Tisch.
- **Klemmen:** Der M-Befehl, der die Drehachse vor dem Fräsen klemmt, zum
  Beispiel `M64 P0`. Leer heißt: keine Klemmung.
- **Lösen:** Der M-Befehl, der die Klemmung vor dem Drehen löst, zum Beispiel
  `M65 P0`.
- **Ausgabe:** „NC-Programm gibt die Drehachse aus“. Das Programm schreibt die
  Bewegungen der Drehachse. Aus: Du drehst die Achse von Hand in die
  angezeigten Lagen.
- **Einspannlänge:** Wie weit das Werkstück im Futter steckt, in mm. 0 heißt:
  so weit, wie die Backen überstehen.
- **Werkstück spannen:** „anderes Ende ins Futter“ dreht das Teil um. Dann
  kommt das andere Ende in die Backen.

Spannmittel auf der Drehachse drehen mit dem Teil mit. Tisch, Arbeitsraum
und Opferplatte drehen nicht mit.

**Maschinentisch** (nur beim Fräsen)

- **Tisch-Modell:** Das 3D-Modell des Tischs. **Standard** ist `tisch.step`
  aus dem Ordner `fixtures`. Mit **Tisch-STEP…** wählst du eine eigene Datei.
  Sie wird in den Ordner `fixtures` kopiert. Fehlt die Datei, zeigt das
  Programm eine glatte Platte.
- **Tischgröße:** Länge in X, Breite in Y und Dicke. Anzeige und
  Kollisionsprüfung rechnen damit. **Maße aus der Datei** übernimmt die Maße
  des Modells.

Die vordere linke Tischecke liegt unten auf X0 Y0 Z0. Die T-Nuten zählen in
der Kollisionsprüfung als volles Material.

### 1.3 Plasma

Diese Seite gilt nur, wenn auf der Karte links neben den Reitern der Prozess
Plasma gewählt ist. Beim Plasma gibt es keinen Maschinentisch.

**Schneidtabelle**

- Jede Zeile ist ein Material mit den Werten aus der Schneidtabelle deines
  Brenners: Material, Dicke, Schnittspalt, Vorschub, Einstechhöhe,
  Einstechzeit, Schnitthöhe und Strom. Um den halben Schnittspalt wird die
  Bahn versetzt, damit das Teil maßhaltig wird.
- **Der Punkt links** wählt das Material, mit dem geplant wird.
- **Zeile hinzufügen** und **Zeile löschen** ändern die Tabelle.
- Einstechhöhe, Einstechzeit und Schnitthöhe gehen ins Programm. Die Höhe
  regelt dann QtPlasmaC mit der THC.

**Langsamer schneiden** (je Material)

Alle Werte sind ein Anteil vom Schnittvorschub. 100 % heißt: aus. An diesen
Stellen ist die THC aus. Sonst würde sie den Brenner absenken.

- **An Ecken … % ab … °:** Ab diesem Richtungswechsel gilt eine Stelle als
  Ecke. Dort wird langsamer geschnitten, damit die Ecke scharf bleibt.
  **davor** und **danach** sagen, wie viele mm vor und nach der Ecke.
- **In engen Bögen … % bis Radius:** Bögen bis zu diesem Radius werden
  langsamer geschnitten.
- **Am Schnittende … % auf den letzten … mm:** Am Ende wird langsamer
  geschnitten, damit der Schnitt sauber schließt.

**Anfahren und Wegfahren**

- **Anfahrbogen:** Der Radius des Viertelkreises. Der Brenner sticht im
  Abfall ein und fährt im Bogen auf die Kontur. In Löchern wird der Bogen
  kleiner, bis er passt.
- **Wegfahrbogen:** Der Radius am Ende der Kontur, bei Außenkonturen und
  eckigen Löchern. 0 heißt: keiner.

**Kleine runde Löcher**

- **Bis Ø:** Runde Löcher bis zu diesem Durchmesser werden besonders
  geschnitten. QtPlasmaC nimmt 32 mm.
- **Geschwindigkeit:** Der Vorschub in diesen Löchern als Anteil, ohne THC.
  QtPlasmaC nimmt 60 %.
- **Überbrennen:** Am Kreisende geht der Brenner aus und fährt noch so weit
  weiter. So schließt das Loch sauber. QtPlasmaC nimmt 4 mm.

**Brenner**

- **Brenner (Ø):** Der Durchmesser des Brennerschafts.
- **Länge:** Die Länge des Schafts bis zur Halterung.

Daraus entsteht das Brennermodell für Anzeige und Kollision.

**Steuerung**

- **Postprozessor:** Die Datei, die das Plasma-Programm schreibt.
  Mitgeliefert ist QtPlasmaC. Auch hier wird die Ausgabe zurückgelesen.

**Rohre auf der Drehachse**

- **Tube-Modus (LinuxCNC ab 2.10):** Das Programm tastet jeden Einstich mit
  `G38.2` an und fährt alle Höhen selbst. Die THC ist aus. In der Steuerung
  muss `plasmac.probe-out` mit `motion.probe-input` verbunden sein.
- **Höhe durch QtPlasmaC (LinuxCNC 2.9):** Kein Z im Programm, wie bei
  Platten. QtPlasmaC sieht das für Rohre nicht vor. Prüfe es zuerst ohne
  Lichtbogen.

### 1.3 b Laser

Diese Seite gilt, wenn auf der Karte links neben den Reitern der Prozess
**Laser** gewählt ist. Geplant wird wie beim Plasma: Platten und Rohre,
Vervielfältigen und Verschachteln. Der Laser hat aber eine eigene
Schneidtabelle und eigene Werte zum Anfahren. Die Werte vom Plasma bleiben
davon unberührt.

- **Schneidtabelle:** wie beim Plasma, mit **Leistung** in Prozent statt
  Strom. Die Zeile ab Werk ist nur ein Beispiel. Die richtigen Werte findest
  du mit Probeschnitten, auch den Schnittspalt.
- **Am Laser einstellen:** Schneidgas, Druck, Düse, Fokus und Pulsfrequenz des
  gewählten Materials. 0 Hz heißt Dauerstrich. Beim Fokus heißt Minus: im
  Blech.
- **Diese Werte und die Leistung schaltet das Programm nicht.** Sie stehen als
  Text im Programmkopf. Einstellen musst du sie am Laser, oder deine Steuerung
  macht es.
- **Kleine runde Löcher** und **Langsamer schneiden:** wie beim Plasma, nur
  bleibt die Höhenregelung an. Der Abstandssensor misst auch bei langsamer
  Fahrt richtig. Die Leistung wird dort nur kleiner, wenn deine Steuerung sie
  an die Geschwindigkeit koppelt.
- **Laserkopf:** Breite und Länge für Anzeige und Kollision. Miss deinen Kopf
  nach und trage die Werte ein.
- **Steuerung:** Geschrieben wird für QtPlasmaC, mit `M3 $0 S1` für Strahl an
  und `M5 $0` für Strahl aus. QtPlasmaC muss dafür auf Laserquelle und
  Abstandssensor eingerichtet sein.

**Gravieren mit dem Laser**

1. Unter FORMEN einen **Text** oder eine **Zeichnung** auflegen und
   **Gravieren** wählen. **Linien nachfahren** fährt genau auf den Linien,
   **Flächen** füllt die Schrift mit dicht liegenden Linien.
2. Unter Setup → Laser → **Gravieren** die Werte für das Material eintragen:
   Linienbreite, Vorschub, Leistung, Höhe, Fokus und Gas. Probiere sie an einem
   Reststück aus. Wie tief die Gravur wird, hängt von Leistung und Vorschub ab.
3. Unter PLANEN **Plan** wählen, dann wird graviert und geschnitten. Mit
   **Gravieren** wird nur graviert.
4. Beim Export fragt das Programm nach zwei Dateien, wenn beides geplant ist:
   eine zum Gravieren und eine zum Schneiden. Fahre zuerst die Gravur, stelle
   dann den Laser um und fahre das Schneidprogramm. Der Nullpunkt bleibt.

Zwischen den Linien bleibt der Kopf auf Gravierhöhe, nur der Strahl geht aus.
Er hebt ab, wenn das Rohteil höher steht als die gravierte Fläche. Auf Platten
und beim Export für 2.9 steht im Programm kein Z: Dort bestimmt QtPlasmaC, ob
der Kopf zwischen den Linien abhebt.

**Rund um ein Rohr oder eine Welle gravieren**

1. Das Teil unter VORBEREITEN mit **4. Achse** ins Futter spannen. Das
   Rohteil ohne Aufmaß anlegen, denn graviert wird auf der Oberfläche des
   Teils.
2. Unter FORMEN den Text oder die Zeichnung auflegen, **Gravieren** und **Um
   den Mantel wickeln** wählen. Die Ansicht zeigt den Mantel abgewickelt.
3. Unter PLANEN **Gravieren** und dann **Bahnen** wählen. Die Drehachse dreht
   jede Stelle nach oben unter den Laserkopf.

Im Tube-Modus (LinuxCNC 2.10) tastet das Programm die Oberfläche am Anfang an
und wieder, wenn eine Linie mehr als 10 mm von der letzten Antastung entfernt
beginnt. Beim Export für 2.9 regelt QtPlasmaC die Höhe.

Vierkantrohre im Futter und andere gewölbte Flächen werden nicht graviert.

Nach dem Wechsel zwischen Plasma und Laser musst du neu planen, denn
Schnittspalt und Vorschub sind andere. Alte Bahnen werden nicht exportiert.

Fahre jedes neue Programm zuerst ohne Laserstrahl. Not-Halt und
Schutztür müssen den Laser über die Verdrahtung abschalten, nicht über das
Programm.

### 1.4 Standard-Halter

- **Standard-Halter:** Der Halter für alle Werkzeuge, die keinen eigenen
  Halter haben. Mit ihm rechnet das Programm Länge, Auskragung und Kollision.
  Die Liste zeigt die Halter aus dem Katalog, die zur **Aufnahme** der
  Maschine passen. Eigene Halter holst du über die Werkzeugtabelle mit
  **Import…** aus einer Fusion-Bibliothek.
- Steht beim Werkzeug keine Auskragung, rechnet das Programm mit der
  kürzesten. Der Halter sitzt dann direkt über der Schneide. Spanne das
  Werkzeug an der Maschine mindestens so lang aus, nie kürzer.

**Spindelgehäuse** (nur bei ER direkt in der Spindel)

- **Gehäuse Ø:** Der Außendurchmesser des Spindelgehäuses unten.
- **Mutter → Gehäuse:** Der Abstand von der Oberkante der Spannmutter bis zur
  Unterkante des Gehäuses.
- **Gehäuselänge:** So lang zählt das Gehäuse in der Kollisionsprüfung.

Die Kollisionsprüfung nimmt dann Spannmutter, Spindelnase und Gehäuse.

### 1.5 Arbeitsraum (Soft-Limits)

Hier trägst du ein, wie weit die Maschine fahren kann.

- **prüfen:** Das Programm prüft die Bahnen gegen den Verfahrbereich.
- **Raum anzeigen:** Der Arbeitsraum erscheint in der Ansicht als Kasten.
- **Maschinennullpunkt:** Wo der Nullpunkt der Maschine liegt (X0 Y0 Z0 in
  `G53`). Gemessen wird von der vorderen linken Tischecke, Z von der
  Tischunterseite. Ein Beispiel: Die Werkzeugspitze steht genau an dieser
  Ecke. Die Maschine zeigt dort X = a. Dann trägst du −a ein. Ohne Eintrag
  gilt die Ecke selbst. Bei Plasma gilt für X und Y dasselbe, mit Länge
  und Breite des Tisches aus dem Fräsen. Eine Tischhöhe gibt es dort nicht:
  Z zählt ab der Auflage der Platte. Ohne Eintrag gilt bei Plasma die
  Tischmitte.
- **X von / bis, Y von / bis:** Der kleinste und der größte Weg der
  Werkzeugspitze, so wie die Steuerung ihn anzeigt.
- **Z bis:** Die größte Höhe der Werkzeugspitze über dem Maschinenboden.
- **Grenzen:** Zeigt den Arbeitsraum, so wie er geprüft wird.

Ohne Eintrag prüft der Export den Arbeitsraum nicht. Im NC-Programm steht
dann ein Hinweis. Mit Eintrag sperrt der Export Bahnen, die herausfahren.
Das Rohteil verschiebt den Arbeitsraum nicht.

### 1.6 Sicherheit

**Sicherheitshöhe (Safe-Z)**

- **aktiv:** Seitliche Eilgänge laufen mindestens auf dieser Höhe, zwischen den
  Bearbeitungen und zwischen den Schnitten einer Bearbeitung. Ist der
  **Sicherheitsabstand** einer Operation (Seite **Höhen**) größer, gilt er.
  Ausgeschaltet gilt nur der Sicherheitsabstand der Operation. Berechne die
  Bahnen nach einer Änderung neu. Nicht für Plasma und Bearbeitungen mit
  drehender Achse.
- **Ebene anzeigen:** Zeigt die Höhe als Fläche in der Ansicht.
- **Höhe:** Das Z der Sicherheitshöhe im Werkstück-Nullpunkt.
- **Abstand über Rohteil:** Derselbe Wert, gemessen ab der Oberkante des
  Rohteils. Änderst du eines von beiden, geht das andere mit. Der Abstand
  bleibt: Er gilt auch für das nächste Rohteil und nach einem Neustart.
- **aus Rohteil:** Setzt die Höhe wieder auf die Oberkante des Rohteils plus
  **Abstand über Rohteil**.

**Einfahren von außen**

- **Sicherheitsabstand:** So weit bleibt die Werkzeugkante vom Rohteil weg,
  bevor das Werkzeug neben dem Rohteil senkrecht absenkt. Ohne eigenen Wert
  nimmt das Programm 1 × Werkzeug-Ø. Mit **eigener Wert** trägst du ein Maß
  ein. Das gilt für alle Strategien. Berechne die Bahnen danach neu.

**Anzeige**

- **Keepouts:** Zeigt Sperrbereiche, in die kein Werkzeug fahren darf.
- **Inseln:** Zeigt Material, das stehen geblieben ist.
- **Unsichere Bereiche:** Zeigt Stellen, die das Programm nicht sicher
  bewerten konnte.

Nach einer Neuinstallation sind **Keepouts** und **Inseln** ausgeschaltet.
Das Programm merkt sich, was du hier einstellst.

Alle drei gehören zur gewählten Operation und erscheinen, sobald ihre Bahn
berechnet ist. Im Reiter **SIMULATION** sind sie ausgeblendet, damit sie das
Teil und den Fräser nicht verdecken.

### 1.7 Spannen und Opferplatte

**Rohteil unten**

- **Durchbrüche:** Zeigt, wie viele Operationen nicht ganz durchgehen. Der
  Grund ist das Aufmaß des Rohteils unter dem Teil.
- **Rohteil unten bündig:** Das Rohteil hat unten kein Aufmaß. Wähle das nur,
  wenn es beim echten Rohteil so ist. Berechne die Bahnen danach neu. Lege
  dann meist auch eine Opferplatte ein.

**Opferplatte**

- **Status:** Sagt, ob eine Opferplatte nötig ist. Sie ist nötig, wenn eine
  Bahn die Unterseite des Rohteils erreicht. Ohne Platte würde das Werkzeug
  in den Tisch schneiden.
- **Einlegen (MDF 10 mm):** Legt eine Platte unter das Rohteil.
- **Dicke:** Die Dicke der Platte.
- **Überstand:** So weit ragt die Platte rundum über das Rohteil.
- **Überstand 0:** Erscheint, wenn die Platte an Spannmittel stößt. Die
  Platte wird dann so groß wie das Rohteil.
- **Entfernen:** Nimmt die Platte wieder weg.

Berechne die Bahnen nach jeder Änderung neu.

**Spannmittel**

- **Im Arbeitsbereich:** Wie viele Spannmittel im Arbeitsbereich stehen.
  Neue legst du im Reiter VORBEREITEN unter **Spann** an.
- **Bestätigung:** Damit bestätigst du, dass die Spannmittel an der Maschine
  so stehen wie in der Ansicht. Das ist freiwillig. Das Datum steht dann im
  NC-Programm. Der Export hängt nicht davon ab. Jede Änderung an Rohteil,
  Spannmitteln oder Aufspannung hebt die Bestätigung auf.

### 1.8 Nullpunkt (WCS)

- **X, Y, Z:** Die Lage des Werkstück-Nullpunkts in Weltkoordinaten. Auf ihn
  beziehen sich alle Bahnen und das NC-Programm. An der Maschine ist das
  `G54`.
- **Null:** Setzt den Nullpunkt auf den Weltnullpunkt.

Die Felder erscheinen nur, wenn der Nullpunkt in der Ansicht eingeblendet
ist (Setup → Anzeige → Nullpunkt (WCS)). Meist setzt du den Nullpunkt
bequemer im Reiter VORBEREITEN.

### 1.9 Lage beim Import

- **Beim Import mitten auf den Tisch legen:** Ein neues Teil kommt mit seiner
  Mitte auf die Tischmitte. Seine Unterseite liegt auf dem Tisch. Features
  und Nullpunkt wandern mit. Aus: Das Teil bleibt an den Koordinaten aus der
  Datei. Das ist sinnvoll, wenn es schon in Maschinenkoordinaten gezeichnet
  ist.

### 1.10 Anzeige

Diese Seite ändert nur, was du siehst. Bahnen, Restmaterial und Prüfungen
bleiben gleich.

**Werkzeug**

- **Werkzeug:** Das Werkzeug an der aktuellen Stelle, schattiert.
- **Halter:** Der Halter über der Schneide.
- **Drahtmodell:** Der Umriss des Werkzeugs als Linien.

**Rohteil und Restmaterial**

- **Rohteil-Rahmen:** Der Umriss des Rohteils.
- **Rahmen bei leerem Rest:** Zeigt den Umriss, wenn kaum Material übrig ist.
- **Restmaterial:** Das Material, das nach den Bahnen noch steht.
- **Restmaterial fein:** Feinere Säulen und weichere Wände. Aus ist schneller
  bei großen Rohteilen.
- **Soll-Ist-Farben:** Grün ist fertig. Gelb bis orange ist zu viel Material.
  Rot heißt: Das Teil ist verletzt.

**Maschine und Aufspannung**

- **Maschinentisch:** Der Tisch unter dem Rohteil.
- **Spannmittel:** Die Spannbacken im Arbeitsbereich.
- **Nullpunkt (WCS):** Das Achsenkreuz des Werkstück-Nullpunkts.

**Werkzeugbahn**

- **Fortschritt:** Die schon gefahrene Bahn hat eine andere Farbe.
- **Vorschub-Farben:** Die Bahn ist nach dem Vorschub F gefärbt.
- **Programmhalt (M0/M1):** Marken an den Programmhalten.
- **Werkzeugwechsel:** Marken an den Werkzeugwechseln.

**Prüfung und Kollision**

- **Kollisionen:** Bestätigte Kollisionen in Rot.
- **Kollisionszone:** Der Umriss des getroffenen Hindernisses.
- **Unsichere Stellen:** Stellen, die nicht sicher geprüft werden konnten.
- **Knappe Abstände:** Beinahe-Kollisionen in Gelb oder Orange.
- **Kritische Segmente:** Bahnstücke mit einem Befund sind hervorgehoben.
- **Scan-Marken:** Treffer der Bahnprüfung.
- **Soll/Ist-Punkte:** Abweichungen als Punkte: Rest, Verletzung, Rohteil.

**Rechenraster (Diagnose)**

- **Höhenfeld-Gitter, Voxel, Octree:** Zeigen die Rechenraster des
  Programms. Das brauchst du nur zur Fehlersuche.

### 1.11 Simulation (Raster)

- **Auflösung:** Wie fein das Programm das Restmaterial rechnet, in mm je
  Zelle. Feiner zeigt kleinere Reste, rechnet aber länger. Je Achse gibt es
  höchstens 128 Zellen. Wünschst du feiner, steht dort „gekappt“.
- Darunter stehen Zahlen zum Raster: Zellgröße, wie viel abgetragen ist und
  wie viel Rest bleibt.

### 1.12 Prüfung und Diagnose

Diese Seite zeigt Befunde. Du stellst hier nichts ein.

- **Kollisionsdiagnose:** Zeigt jede gefundene Kollision einzeln. **Nächster**
  springt zur nächsten. Zu jeder steht: Art, Quelle, Operation, Werkzeug,
  getroffenes Teil, Position, Bahnsegment, Abstand und Eindringtiefe.
- **Werkzeugmontage:** Mit welchem Halter das Werkzeug gerechnet wird.
- **Kennzahlen:** Zahlen zur letzten Prüfung.

### 1.13 Restmaterial und Export

- **Vergleichen:** Vergleicht das Restmaterial mit dem Teil aus der
  STEP-Datei. Es zeigt drei Mengen in mm³: Rest (zu viel Material), Gouge (zu
  viel weggefräst) und Rohteil− (Rohteil zu klein). Ändern sich die Bahnen,
  steht dort „veraltet“. Dann klicke erneut.
- Darunter steht der Stand des Exports: ob er frei ist und welches Hindernis
  im Weg ist.

### 1.14 Sprache

- **Oberfläche:** Die Sprache der Oberfläche und der Texte im NC-Programm.
  Sie gilt sofort. Beim ersten Start gilt die Sprache des Systems. Schon
  erzeugte Meldungen bleiben in der alten Sprache, bis sie neu entstehen.
- **Maßeinheit:** Millimeter oder Zoll für Felder und Texte. Bei Zoll stehen
  Vorschübe in Zoll je Minute und Schnittgeschwindigkeiten in ft/min.
  Gewindenamen wie M8 bleiben. Auch eine STL wird in dieser Einheit gelesen,
  denn sie speichert selbst keine. Intern rechnet das Programm in mm. Die Einheit
  des NC-Programms stellst du unter **Maschine und Achsen** ein.
- **Komma oder Punkt:** In Zahlenfeldern kannst du Dezimalstellen mit Komma oder
  Punkt eingeben (`12,5` oder `12.5`). Angezeigt wird immer der Punkt.
- **Sprachdateien:** Im Ordner `lang` des Datenordners kannst du eigene Texte
  ablegen. Eine Datei `de.toml` ersetzt die Texte, die sie enthält. Eine Datei
  mit neuem Code, zum Beispiel `fr.toml`, ist eine neue Sprache. Fehlende
  Texte kommen dann auf Englisch. Die Liste zeigt, welche Dateien gelesen
  wurden.
- **Neu laden:** Liest die Sprachdateien jetzt neu, ohne Neustart.
- **Vorlagen speichern:** Schreibt die eingebauten Texte (`de.toml`,
  `en.toml`) in den Unterordner `templates`. Davon kannst du eigene Dateien
  ableiten.

### 1.15 Updates

- **Beim Start nach Updates suchen:** Das Programm fragt beim Start auf
  GitHub nach einer neuen Version. github.com sieht dabei deine IP-Adresse.
  Ein Fenster erscheint nur, wenn es eine neue Version gibt. Ab Werk aus.
- Von Hand suchst du mit **Hilfe → Nach Updates suchen**. Das AppImage
  ersetzt sich dann selbst. Vorher prüft es die Prüfsumme der neuen Datei.

---

## 2. Was das Programm macht

CAMbene ist ein CAM-Programm für Fräsmaschinen, Plasma- und Laserschneider.
Bis Version 0.7.96 hieß es cam-develop. Werkzeuge und Einstellungen von dort
übernimmt es beim ersten Start in den Ordner `~/.config/cambene`; der alte
Ordner `~/.config/cam-develop` bleibt liegen und wird nicht mehr benutzt.
Diese Anleitung behandelt das Fräsen.

Der Ablauf ist immer gleich:

1. Du lädst ein Modell (STEP, STL oder DXF).
2. Das Programm erkennt die Bearbeitungen am Modell. Das sind zum Beispiel
   Taschen, Bohrungen, Nuten und Planflächen. Sie heißen **Features**.
3. Du legst das Rohteil und den Nullpunkt fest.
4. Der **Auto-Plan** wählt für jedes Feature eine Bearbeitung und ein
   Werkzeug. Jede Bearbeitung heißt **Operation**.
5. Das Programm berechnet die **Bahnen**. Das sind die Wege des Werkzeugs.
6. Das Programm prüft die Bahnen. Du siehst sie dir in der Simulation an.
7. Das Programm schreibt das **NC-Programm** (G-Code) für deine Steuerung.

Ein Grundsatz gilt überall: Kann das Programm nicht sicher sagen, dass eine
Bahn in Ordnung ist, sperrt es sie. Es nennt dann den Grund.

---

## 3. Installieren und starten

Das Programm läuft unter Linux (x86_64). Lade die Datei
`CAMbene-x86_64.AppImage` von der
[Release-Seite](https://github.com/gerrylenz/cambene/releases/latest).

Mach die Datei ausführbar und starte sie:

```bash
chmod +x CAMbene-x86_64.AppImage
./CAMbene-x86_64.AppImage
```

Eine Installation ist nicht nötig. Die Version steht oben links in der
Titelleiste, zum Beispiel `0.6.12`.

---

## 4. Der erste Start nach einer neuen Installation

Beim ersten Start gibt es noch keine Einstellungen. Das Programm richtet
alles selbst ein. Das passiert der Reihe nach:

### 4.1 Der Datenordner wird angelegt

Das Programm legt den Datenordner `~/.config/cambene` an. Darin legt es
fünf Unterordner an:

| Ordner | Inhalt |
|---|---|
| `tools` | Werkzeug- und Halterbibliotheken aus Fusion 360 |
| `fixtures` | Modelle von Tisch, Futter und Spannbacken (STEP) |
| `lang` | eigene Texte und weitere Sprachen |
| `posts` | die Postprozessoren, also eine Datei je Steuerung |
| `standard` | die Werkzeugtabelle für eine neue Installation |

In der Statuszeile unten steht dann: „Ordner für die App-Daten angelegt in …“.

### 4.2 Das Programm bietet die App-Daten zum Download an

Die Ordner sind am Anfang leer. Das Programm vergleicht sie mit einer Liste
der Dateien, die dazugehören. Dann öffnet es das Fenster **„Werkzeuge,
Spannmittel und Sprachen“**. Es zeigt, welche Dateien fehlen und wie groß sie
zusammen sind.

- **Herunterladen** lädt die Dateien von GitHub. Jede Datei wird gegen ihre
  Prüfsumme geprüft. Eine Datei mit falscher Prüfsumme wird nicht
  übernommen.
- **Nicht jetzt** schließt das Fenster. Beim nächsten Start fragt das
  Programm wieder. Du kannst es auch jederzeit mit **Hilfe → App-Daten
  laden…** wieder öffnen.

Lade die Dateien herunter. Ohne sie fehlen wichtige Teile:

- Ohne `posts/linuxcnc.js` gibt es kein NC-Programm. Der Export wird
  gesperrt.
- Ohne die Modelle in `fixtures` fehlen Tisch und Futter.
- Ohne `standard/cam_tools.json` bleibt es bei einer kleinen eingebauten
  Werkzeugtabelle.

Später prüft das Programm bei jedem Start, ob Dateien fehlen. Mit
eingeschalteter Update-Suche vergleicht es dabei mit GitHub und findet auch
neuere Fassungen. Sonst vergleicht es mit seiner eigenen Liste.

**Hilfe → App-Daten laden…** macht denselben Vergleich sofort und immer mit
GitHub, auch wenn die Update-Suche aus ist. Fehlt etwas oder gibt es Neueres,
erscheint dasselbe Fenster. Sonst meldet die Statuszeile „alle Dateien sind
aktuell“. Ist GitHub nicht erreichbar, steht das in der Statuszeile.

Eine Datei, die du selbst geändert hast, ersetzt das Programm nie.

### 4.3 Die Standard-Werkzeugtabelle wird übernommen

Nach dem Download übernimmt das Programm die Standard-Werkzeugtabelle. Die
Statuszeile meldet: „Standard-Werkzeugtabelle geladen: 35 Werkzeuge, 6
Halter“.

Darin sind unter anderem:

- Schaftfräser von Ø2 bis Ø12
- Kugelfräser von Ø2 bis Ø8
- Fasenfräser 90° von Ø4 bis Ø10
- Bohrer und Spiralbohrer für die Kernlöcher M3 bis M12
- ein Zentrierbohrer Ø3

Der Standardhalter ist „Spindel ER20 (Spannmutter)“.

Gravierstichel stehen in der Werkzeugtabelle in einem eigenen Abschnitt
**Gravierstichel**. Einen neuen legst du dort mit **+ Neu** an. Fasenfräser mit
nur einer Schneide zeigt das Programm von selbst dort; über den **Typ** im
Editor stellst du es um. Zum Rechnen sind beide gleich: ein Kegel mit Spitze.

Auf einem Relief und auf Freiformflächen eines STEP-Teils kannst du
Gravierstichel und Kegelfräser auch für das 3D-Restschlichten wählen: Sie fahren dann nur dort, wo der Kugelfräser davor
Material stehen ließ, mit ihrer echten Kegelform. Die Schrittweite stellt das
Programm beim Werkzeugwechsel passend zur Spitze ein, zum Beispiel 0,11 mm bei
20° und 0,1 mm Spitze. So feine Zeilen dauern lange. Der Auto-Plan nimmt zum
Schlichten weiter nur Kugelfräser.

Wie du ein Relief Schritt für Schritt schlichtest, steht in
[Abschnitt 9](#9-beispiel-3-ein-relief).

Die Standardtabelle wird nur übernommen, solange deine Tabelle noch die
eingebaute ist. Eine Tabelle, die du geändert hast, bleibt immer, wie sie ist.

### 4.4 Die Grundeinstellungen

Nach einer neuen Installation gilt:

| Einstellung | Wert | Wo ändern |
|---|---|---|
| Prozess | Fräsen | Karte links neben den Reitern |
| Steuerung | LinuxCNC | Setup → Maschine und Achsen → Steuerung |
| Werkzeugwechsel | von Hand: Halt mit `M0` und Meldung | Setup → Maschine und Achsen → Werkzeugwechsel |
| Kreisbögen `G2`/`G3` | aus | Setup → Maschine und Achsen |
| Bohrzyklen `G81`/`G83` | aus | Setup → Maschine und Achsen |
| Werkstoff | Alu EN AW-6061 / 6082 (AlMgSi1) | Titelleiste oder Rohteil-Dialog |
| Arbeitsraum | nicht eingetragen | Setup → Arbeitsraum (Soft-Limits) |
| Drehachse | vorhanden, aber nicht eingerichtet | Setup → Maschine und Achsen |
| Update-Suche | aus | Setup → Updates |

Ohne deinen Auftrag nimmt das Programm keinen Kontakt nach außen auf.
Ausnahmen sind der Download der App-Daten, wenn du ihn bestätigst, und
**Hilfe → App-Daten laden…**.

### 4.5 Der Tisch erscheint

Zum Schluss legt das Programm den Maschinentisch in die Ansicht. Die
Statuszeile meldet „Tisch geladen“. Der Tisch steht mit seiner vorderen
linken Ecke und seiner Unterseite im Maschinennullpunkt (X0 Y0 Z0).

Alle Einstellungen speichert das Programm in `~/.config/cambene`. Beim
nächsten Start sind sie wieder da. Fensteraufteilung, Anzeige und Kacheln
speichert es beim Beenden.

---

## 5. Das Programmfenster

### 5.1 Die Bereiche

- **Titelleiste** ganz oben:
  - das Menü **Projekt** und der Knopf **Setup**
  - Knöpfe zum Öffnen, Speichern, Rückgängig und Wiederholen
  - der Name der geladenen Datei
  - der Werkstoff. Ein Klick darauf öffnet die Liste der Werkstoffe.
- **Prozesskarte** links unter der Titelleiste: Sie zeigt **Fräsen**,
  **Plasma** oder **Laser**. Ein Klick wechselt den Prozess.
- **Reiter** daneben: VORBEREITEN, FORMEN, PLANEN, PRÜFEN, SIMULATION,
  EXPORT und ANSICHT. Jeder Reiter hat seine Kacheln. Innerhalb ihrer Gruppe kannst du
  sie mit gedrückter Maustaste verschieben; Esc bricht ab. Die Reihenfolge
  bleibt gespeichert. Zurücksetzen kannst du sie im Menü der Gruppe (Klick
  auf den Gruppennamen, bei Gruppen mit mehr als zwei Befehlen).
- **Browser** links: Er zeigt das Teil mit seinen Features, den Tisch, das
  Rohteil, das Futter und später die Operationen. Neben dem Reiter
  „Modell“ hat jedes Setup seinen eigenen Reiter: „Setup 1“, „Setup 2“ und
  so weiter. Ein Setup ist eine Einspannung des Teils, mit eigener Lage,
  eigenem Rohteil, eigenem Plan und eigenem NC-Programm. Der Reiter zeigt
  den Plan dieses Setups mit den Laufzeiten. Der gewählte Reiter ist
  hinterlegt, wie in einem Webbrowser. Ein Klick auf einen anderen
  Reiter arbeitet an diesem Setup weiter. Das **+** hinter dem letzten
  Reiter legt das nächste Setup an: Das gefräste Teil wird das neue
  Rohteil. Das geht, sobald alle Bahnen des Setups berechnet sind.
  Das **×** am letzten Reiter löscht dieses Setup nach einer Rückfrage.
  Frühere Setups lassen sich erst löschen, wenn die späteren weg sind: Deren
  Rohteil ist das, was das frühere übrig lässt.
- **Ansicht** in der Mitte: das Modell in 3D.
- **Statuszeile** unten: Hier meldet das Programm, was es getan hat.

### 5.2 Die Maus in der Ansicht

| Eingabe | Wirkung |
|---|---|
| rechte Taste ziehen | Ansicht drehen |
| Rechtsklick auf ein Teil | Menü des Teils, dasselbe wie im Browser: Auto-Plan, Rolle, Entfernen; fehlt das Rohteil noch, auch **Rohteil anlegen…** |
| mittlere Taste ziehen | Ansicht verschieben |
| Mausrad | zum Mauszeiger hin zoomen |
| Klick auf eine Fläche | Fläche oder Feature wählen |
| Strg oder Shift beim Klick | Auswahl erweitern |
| Klick auf eine aufgelegte Zeichnung | Zeichnung markieren: Sie bekommt einen Rahmen mit Griffen an Ecken und Seiten; ein weiterer Klick wählt, was darunter liegt |
| linke Taste auf einer aufgelegten Zeichnung ziehen | Zeichnung verschieben, auch um ein Rohr herum; Esc bricht ab |
| linke Taste an einer Ecke des Rahmens ziehen | Zeichnung größer oder kleiner machen, im gleichen Verhältnis |
| linke Taste in der Mitte einer Rahmenseite ziehen | Zeichnung nur in dieser Richtung strecken oder stauchen |
| linke Taste am Teil ziehen | Teil auf dem Tisch verschieben; liegen mehrere Teile da, nur das angefasste |
| Shift und linke Taste am Teil ziehen | alle Teile gemeinsam verschieben |
| linke Taste neben dem Teil ziehen | Rahmen aufziehen und Features markieren |

Ragt eine flach aufgelegte Zeichnung über das Teil hinaus, endet sie am
Teilerand: Graviert wird nur, was auf dem Teil liegt. Das gilt auch an
durchgehenden Löchern. Die Zeichnung behält ihre Größe. Verschiebst du sie,
kommt das Abgeschnittene wieder zum Vorschein.

Um ein Rohr gewickelt geht eine Zeichnung höchstens einmal herum. Kommen sich
Anfang und Ende beim Ziehen am Rahmen nahe, rasten sie genau aufeinander ein.

### 5.3 Nützliche Tasten

| Taste | Wirkung |
|---|---|
| S oder Strg+K | Befehlssuche: jeden Befehl nach Namen finden |
| Strg+Z / Strg+Y | Rückgängig / Wiederholen |
| Leertaste | Simulation abspielen oder anhalten |
| Pos1 / Ende | zum Anfang / zum Ende der Bahn |
| ← / → | ein Stück zurück / vor |

Jeder Knopf und jedes Feld erklärt sich, wenn du mit der Maus darüber
stehen bleibst.

---

## 6. Einmal einrichten: Maschine und Werkzeuge

Diese Einstellungen machst du nur einmal. Sie gelten dann für alle Teile.
Hier stehen nur die wichtigsten. Alle Einstellungen erklärt der
[Abschnitt 1](#1-das-setup-jede-einstellung-erklärt).

### 6.1 Die Maschine

Klicke oben auf **Setup** und wähle links **Maschine und Achsen**.

1. **Steuerung:** Wähle deine Steuerung. Mitgeliefert sind LinuxCNC, Fanuc,
   Haas, Heidenhain, Grbl 1.1, grblHAL, FluidNC, Mach3, Mach4 und UCCNC. Unter der Auswahl
   steht, was die Steuerung kann.
2. **Werkzeugwechsel:**
   - „Manuell: anhalten, einspannen, Z antasten“: Das Programm hält mit `M0`
     an. Eine Meldung sagt, welches Werkzeug du einspannen sollst.
   - „M6 Werkzeugwechsel“: Das Programm schreibt `T… M6` und `G43 H…`. Die
     Längen kommen aus der Werkzeugtabelle der Steuerung.
   - Hast du einen festen Werkzeuglängensensor, kann er bei jedem Wechsel
     messen, siehe [6.3](#63-werkzeuglänge-am-sensor-messen).
3. **Kreisbögen:** Schalte sie ein, wenn deine Steuerung `G2`/`G3` kann. Das
   Programm wird dann viel kürzer.
4. **Bohrzyklen:** Schalte sie ein, wenn deine Steuerung `G81`/`G83` kann.
5. **Spindel:** Trage Leistung und Drehmoment ein. Dann rechnet das Programm
   die Zustellung aus der Leistung.

Wähle dann links **Arbeitsraum (Soft-Limits)**. Trage die Verfahrwege deiner
Maschine ein. Ohne sie prüft das Programm nicht, ob die Bahnen in den
Arbeitsraum passen. Im NC-Programm steht dann ein Hinweis.

### 6.2 Die Werkzeuge

Klicke im Reiter VORBEREITEN auf **Tabelle…**. Links stehen zwei Bäume:

- **Standard** enthält die mitgelieferten und die importierten Werkzeuge.
- **Eigene** enthält deine Werkzeuge. Nur mit ihnen plant das Programm.

In beiden Bäumen beginnen die Nummern bei T1. Ins NC-Programm kommen nur die
Nummern deiner eigenen Werkzeuge.

Beide sind zuerst nach dem Werkstoff geordnet, für den das Werkzeug gedacht ist,
und dann nach der Art. Werkzeuge für mehrere Werkstoffe stehen unter
**Alle Werkstoffe**. Mit **Für Werkstoff** ordnest du ein Werkzeug anders ein.

Mehrere Werkzeuge auf einmal:

- **Strg** + Klick nimmt einzelne dazu, **Umschalt** + Klick alle dazwischen.
- Ein Rechtsklick auf einen Ordner gilt für alle Werkzeuge darin.
- Kopieren, Löschen und das Häkchen **Vorhanden** gelten für alle ausgewählten.
- Das Suchfeld über den Bäumen nimmt mehrere Wörter, z. B. „holz 6“.

Die Linie zwischen Liste und Eigenschaften lässt sich mit der Maus verschieben.
Ein Doppelklick darauf stellt die ursprüngliche Breite wieder her.

So legst du deine Werkzeuge an:

1. Wähle unter **Standard** deine Werkzeuge aus und klicke auf **Nach Eigene
   kopieren**. Mit **Hinzufügen** legst du ein ganz neues an.
2. Prüfe Durchmesser, Schneidenlänge und Auskragung aus dem Halter.
3. Trage deine T-Nummer ein. Sie steht so im NC-Programm. Nummern von
   Werkzeugen, die im Plan benutzt werden, lassen sich nicht ändern.
4. Klicke auf **Speichern**. Die Tabelle liegt in
   `~/.config/cambene/cam_tools.json`.

Klickst du nach einer Änderung ein anderes Werkzeug an, bleibt die Änderung
erhalten. In die Datei kommt sie mit **Speichern**.

Das Häkchen vor einem eigenen Werkzeug heißt **Vorhanden**. Der Auto-Plan nimmt
nur eigene Werkzeuge mit Häkchen. Fehlt ein passendes, meldet er es. Solange
**Eigene** leer ist, plant das Programm mit den Standard-Werkzeugen. Legst du
dann dein erstes eigenes an, kommen die Werkzeuge des vorhandenen Plans mit
ihren Nummern dazu.

Der Auto-Plan achtet auf den **Werkstoff** des Rohteils. Er sucht in dieser
Reihenfolge und nimmt die nächste Gruppe erst, wenn in der davor keines passt:

1. Werkzeuge für diesen Werkstoff. Steht „Alu“ im Namen, gilt es als
   Alu-Werkzeug, egal was noch im Namen steht. Bei Holz, Kupfer, Stahl und den
   anderen ist es genauso. Was du mit **Für Werkstoff** einstellst, geht vor.
2. Werkzeuge unter **Alle Werkstoffe**.
3. Werkzeuge für einen anderen Werkstoff. Die Statuszeile sagt dann, wie viele
   Operationen das betrifft, und im Fenster der Operation steht ein Hinweis.

Der Werkstoff geht vor der Größe: Ein Alu-Fräser Ø 6 mm kommt vor einem Fräser
Ø 12 mm für alle Werkstoffe. Bei Bohrungen zählt zuerst der Durchmesser, beim
Gravieren zuerst die Form. Zum Fasen nimmt das Programm immer zuerst einen
Fasenfräser. Ein Gravierstichel kommt nur dran, wenn kein Fasenfräser passt.

Wählst du eine Bearbeitung selbst, nimmt das Programm zuerst ein vorhandenes
eigenes Werkzeug und sonst ein anderes eigenes. Im Fenster der Operation
kannst du jedes eigene Werkzeug wählen. Wählst du dort über die Tabelle eines
aus **Standard**, kopiert das Programm es nach **Eigene**.

Steht beim Laden eines Projekts unter einer T-Nummer ein anderes Werkzeug in
deiner Tabelle, meldet das die Statuszeile.

Mit dem Import übernimmst du Werkzeuge aus einer Fusion-360-Bibliothek. Der
Dialog öffnet den Ordner `tools` des Datenordners.

**Zentrierbohrer**

Der Durchmesser ist der des dünnen Zapfens, z. B. 3,15. Zapfenlänge und
Schaft-Ø nimmt das Programm von den üblichen Größen nach DIN 333, solange du
keine eigenen Maße einträgst. Miss bei deinem Werkzeug nach. Für einen spitzen
Anbohrer ohne Zapfen setzt du das Häkchen bei **Ohne Zapfen**.

**Eigene Werkstoffe**

Fehlt dein Werkstoff, legst du ihn selbst an. Den Knopf **Eigene…** gibt es im
Rohteil-Fenster, oben in der Titelleiste beim Werkstoff und in der
Werkzeugtabelle neben **Für Werkstoff**.

In der Werkzeugtabelle geht es auch mit Rechtsklick auf **Eigene** oder einen
Ordner darin: **Neuer Werkstoff…**. Er steht dort gleich als Ordner.

1. Wähle unter **Ähnlich wie** den Werkstoff, der deinem am nächsten kommt. Von
   ihm kommen die Startwerte und die Hinweise.
2. Gib einen Namen ein, z. B. „Birke Multiplex“.
3. Passe die Schnittwerte an und klicke auf **Speichern**.

Der Werkstoff steht danach oben in der Liste und bekommt in der Werkzeugtabelle
einen eigenen Ordner, sobald ein Werkzeug für ihn gedacht ist. Änderst du seine
Werte, werden die Operationen des Werkstücks neu berechnet. In einer
gespeicherten Projektdatei steht er mit drin.

### 6.3 Werkzeuglänge am Sensor messen

Dieser Abschnitt ist für Maschinen mit LinuxCNC und einem fest montierten
Werkzeuglängensensor. Das Messen ist freiwillig und ab Werk aus. Ohne Sensor
tastest du Z bei jedem Werkzeug selbst an.

Mit dem Sensor tastest du Z am Werkstück nur **einmal** an. Alle weiteren
Werkzeuge misst das NC-Programm nach dem Einspannen selbst. Ein Makro in der
Steuerung brauchst du dafür nicht.

**Einmal einrichten**

1. Schließe den Sensor an den Tastereingang der Steuerung an. Drücke ihn von
   Hand und prüfe, ob LinuxCNC das Signal anzeigt.
2. Referenziere die Maschine. Fahre die Spindel über die Mitte des Sensors und
   lies X und Y in Maschinenkoordinaten (`G53`) ab.
3. Öffne **Setup → Maschine und Achsen**. Lass den Werkzeugwechsel auf
   „Manuell“ und setze den Haken „Werkzeuglänge am Sensor messen“.
4. Trage die Werte ein:

| Feld | Bedeutung |
|---|---|
| Position (Maschine) | Mitte des Sensors, X und Y in Maschinenkoordinaten |
| Im Eilgang nach unten | So weit geht es über dem Sensor schnell nach unten, bevor langsam gemessen wird. 0 misst von ganz oben. Auch das längste Werkzeug darf den Sensor dabei nicht erreichen. |
| Messweg höchstens | Löst der Sensor bis dahin nicht aus, hält die Steuerung mit einem Fehler an |
| Messvorschub | erste schnelle und zweite genaue Berührung |
| Bezugshöhe Z | Maschinen-Z, bei dem die Spindel ohne Werkzeug den Sensor auslösen würde. Dann zeigt die Steuerung die echte Werkzeuglänge. 0 geht auch. |
| Seitlich ab Durchmesser | Für Planfräser, deren Mitte nicht schneidet: Ab diesem Durchmesser steht das Werkzeug neben dem Sensor und setzt mit einer Schneide auf. 0 heißt: alle mittig. |

Klicke zum Schluss auf **Messprogramm speichern…**. Dieses kurze Programm misst
nur das eingespannte Werkzeug. Du brauchst es bei jedem neuen Werkstück. Hast
du Werte am Sensor geändert, speichere es neu und exportiere auch die
NC-Programme neu.

**Bei jedem neuen Werkstück**

1. Maschine referenzieren, Werkstück spannen, X und Y antasten.
2. Ein Werkzeug einspannen, das mittig misst, und das Messprogramm starten.
3. Prüfen, ob die Steuerung jetzt eine Werkzeuglänge anzeigt. Steht dort 0,
   taste Z noch nicht an.
4. Mit diesem Werkzeug Z am Werkstück antasten und auf null setzen.
5. Das NC-Programm starten.

**Bei jedem Werkzeugwechsel**

1. Das Programm fährt hoch und hält mit `M0` an. Die Meldung nennt das
   Werkzeug.
2. Du spannst es ein. Bei einem breiten Werkzeug drehst du eine Schneide in
   die Richtung, die in der Meldung steht.
3. Du drückst **Resume**. Die Maschine misst und fräst weiter. **Z tastest du
   nicht mehr an.** Sonst stimmt der Nullpunkt für die anderen Werkzeuge nicht.

Auch das erste Werkzeug im NC-Programm wird gemessen.

**Achtung**

- Der Weg zum Sensor geht in der Rückzugshöhe quer über den Tisch. Dort oben
  darf nichts im Weg sein, auch nicht für das längste Werkzeug. CAMbene prüft
  diesen Weg nicht.
- CAMbene prüft, ob der Sensor im Arbeitsraum liegt. Das geht nur, wenn
  Arbeitsraum und Maschinennullpunkt eingetragen sind.
- Nach einem Werkzeugbruch startest du zuerst das Messprogramm.
- Mach den ersten Lauf ohne Werkstück, mit kleinem Eilgang und der Hand am
  Not-Aus. Drücke den Sensor beim ersten Messen einmal von Hand: Die Maschine
  muss sofort anhalten und ein Stück zurückfahren. Danach meldet die
  Steuerung einen Fehler, weil die zweite Berührung fehlt. Das ist richtig so.

### 6.4 Messen mit M6 und einem eigenen Messmakro

Diesen Abschnitt brauchst du nur, wenn die Steuerung bei `M6` selbst messen
soll, zum Beispiel mit einem automatischen Wechsler. Für den Wechsel von Hand
ist [6.3](#63-werkzeuglänge-am-sensor-messen) einfacher.

CAMbene schreibt hier nur den Wechsel, zum Beispiel
`T5 M6`. Das Messen übernimmt ein Makro in der Steuerung. Nur sie weiß, wo der
Sensor steht und wie er geschaltet ist.

**So läuft ein Wechsel ab**

1. Das NC-Programm ruft `T5 M6` auf.
2. Die Steuerung startet dafür dein Makro. Es fährt hoch und lässt das
   Werkzeug wechseln.
3. Das Makro fährt über den Sensor und misst mit `G38.2`.
4. Es speichert die Länge oder setzt sie gleich.
5. Das NC-Programm läuft weiter. Ist der Haken bei **Werkzeuglänge** gesetzt,
   folgt zuerst `G43 H5`.

**Einstellen in CAMbene**

Wähle unter **Setup → Maschine und Achsen** den „M6 Werkzeugwechsel“. Der
Haken „G43 H… nach M6 schreiben“ muss zu deinem Makro passen:

| Was das Makro mit der Länge macht | Haken |
|---|---|
| Es schreibt sie in die Werkzeugtabelle (LinuxCNC: `G10 L1`) | an |
| Es setzt sie nur direkt (LinuxCNC: `G43.1`), die Tabelle bleibt alt | aus |

**Achtung:** Ist der Haken im zweiten Fall an, überschreibt `G43 H…` die
gemessene Länge mit dem alten Wert aus der Tabelle. Das Werkzeug kann dann ins
Teil oder in den Tisch fahren.

Startet dein Makro mit einem eigenen M-Code, trage ihn bei **Befehl** ein.
Dann steht zum Beispiel `T5 M106` im Programm.

**Einrichten in LinuxCNC**

Lege das Makro auf M6. Das geht mit einer Zeile in der INI-Datei der Maschine,
im Abschnitt `[RS274NGC]`:

```ini
REMAP=M6 modalgroup=6 ngc=wechsel_messen
```

`wechsel_messen` ist hier der Name deiner Makrodatei `wechsel_messen.ngc`. Sie
liegt in einem Ordner, der bei `SUBROUTINE_PATH` steht. Ein `M6` im Makro
selbst ist der normale Wechsel der Steuerung.

Darauf muss das Makro achten:

- Es fährt vor jeder Bewegung zur Seite nach oben, in Maschinenkoordinaten
  (`G53`).
- Es bricht ab, wenn der Sensor nicht auslöst.
- Es stellt am Ende `G90` und die Einheit wieder her. Sonst fährt das
  NC-Programm falsch weiter.
- Jedes Werkzeug steht mit derselben T-Nummer in der Werkzeugtabelle der
  Steuerung und in CAMbene.

Probe Basic bringt eine Messroutine mit: `tool_touch_off.ngc`. Sie schreibt die
Länge mit `G10 L1` in die Werkzeugtabelle, der Haken bleibt also an. Sensor und
Messwerte stellst du in Probe Basic ein. Ein gewöhnliches `M6` misst dort
nicht von selbst. Dafür brauchst du ein Makro, das nach dem Wechsel die
Messroutine aufruft.

**Nullpunkt in Z**

Taste Z am Werkstück erst an, wenn das Werkzeug gemessen und seine Länge aktiv
ist. Danach gilt dieser Nullpunkt für alle gemessenen Werkzeuge. Hast du
vorher mit „Manuell“ gearbeitet, taste Z neu an.

**Erster Test**

Schreibe ein kurzes Programm mit zwei Werkzeugen. Setze den Nullpunkt in Z
weit über den Tisch und lass es ohne Werkstück laufen, mit kleinem Eilgang und
der Hand am Not-Aus. Prüfe nach jedem Wechsel, ob die angezeigte
Werkzeuglänge stimmt.

**Andere Steuerungen:** Für Grbl 1.1 und FluidNC gibt CAMbene kein `M6` aus.
Dort bleibt nur der Wechsel von Hand mit Antasten. Bei grblHAL geht `M6`, aber der Haken
muss aus sein.

---

## 7. Beispiel 1: ein eckiges Werkstück

Die Datei `testdata/feature_gallery.step` ist eine Platte von 220 × 140 ×
25 mm. Sie hat Taschen, Nuten, Bohrungen, Senkstufen, einen Zapfen und eine
schräge Fläche.

### Schritt 1: Datei öffnen

1. Klicke auf **Projekt → STEP / DXF öffnen…**.
2. Wähle `feature_gallery.step`.

Der Import läuft im Hintergrund. Das Programm legt das Teil mitten auf den
Tisch, mit der Unterseite auf der Tischoberseite.

Danach erkennt es die Features. Im Browser steht unter dem Teil
„Features (24)“. Gefunden werden unter anderem:

- 4 Bohrungen: Ø10 durchgehend, Ø8 als Sackloch, zweimal Ø6 unter einer
  Senkstufe
- 2 Nuten: 53 × 8 × 6 mm und 40 × 10 × 6 mm
- 2 Senkstufen: Ø12 × 4 mm und Ø14 × 3 mm
- 5 Taschen, davon eine runde Tasche Ø32 × 6 mm
- 1 Zapfen Ø16 × 10 mm
- die Außenkontur 140 × 220 mm
- 8 Planflächen

Klicke ein Feature im Browser an. Die Ansicht zeigt es farbig. Mit dem
Haken davor schließt du es von der Planung aus.

**Ein Feature löschen:** Klicke es im Browser unter „Modell“ mit der rechten
Maustaste an und wähle **Feature löschen**. Seine Operationen und deren Bahnen
gehen mit, das Modell bleibt gleich. Sind mehrere Features markiert (Strg oder
Shift beim Klick), gilt es für alle markierten. Strg+Z holt alles zurück.

**Kanten anklicken:** Mit einem Klick auf eine Kante in der Ansicht wählst du
den ganzen Kantenzug. Gehört er noch zu keinem Feature, steht er zuerst im
Browser oben unter **Auswahl**. Dort entscheidest du:

- **Übernehmen** macht daraus ein Feature. Der Auto-Plan plant es dann mit.
- **✕** verwirft ihn. Strg+Z holt ihn zurück.
- Gibst du ihm gleich eine Bearbeitung, zum Beispiel mit der Kachel **Kontur**,
  kommt er von selbst zu den Features.

Was unter **Auswahl** steht, lässt der Auto-Plan aus.

**Mehrere Körper in der Datei:** Das Programm weiß dann nicht, was das Teil
und was zum Beispiel der Schraubstock ist. Jeder Körper steht im Bauteilbaum
mit „⚠ Ohne Rolle“. Rechtsklick auf den Körper und die Rolle wählen (auf der
Baugruppe gilt sie für alle, ebenso für mehrere markierte Körper):

| Rolle | Bedeutung |
|---|---|
| Fertigteil | Das Teil, das entsteht. Kein Werkzeug darf hineinschneiden. |
| Rohteil | Rohmaterial, Abtrag erlaubt. Das angelegte Rohteil muss den Körper ganz enthalten. |
| Spannmittel | Weder Werkzeug noch Halter darf es berühren. Es wird nicht bearbeitet. |
| Hilfsgeometrie | Weder Hindernis noch Material. Nur für Körper, die auf der Maschine nicht da sind. |
| Ohne Rolle | Wird wie das Fertigteil geschützt. Es gibt kein NC-Programm. |

Eine Datei mit nur einem Körper ist sofort Fertigteil. Eine geänderte Rolle
löscht die Bahnen, weil sie gegen die alten Rollen geprüft waren. Das Projekt
speichert die Rollen mit.

**Körper, die sich berühren:** Die Features erkennt das Programm Körper für
Körper. Ist ein Teil in zwei Körper aufgeteilt, die aneinanderliegen, etwa
ein Rahmen und eine Bodenplatte, die genau in seinem Durchbruch sitzt, plant
es jeden für sich: Die Bahnen der Platte laufen dann außen um die Platte
herum, also durch die Wand des Rahmens. Das Programm verwirft solche Bahnen
und schreibt dazu „Bahn läuft in den Körper „…“, der an „…“ anliegt: jeder
Körper wird für sich geplant — die beiden im CAD zu einem Körper vereinigen“.
Vereinige die Körper im CAD (meist „Kombinieren“ oder „Vereinigen“) und lade
die Datei neu. Als berührend gilt ein Körper, dessen Ecke auf der Oberfläche
des anderen liegt (bis 0,01 mm) oder in ihm.

**Mehrere verschiedene Teile auf einmal fräsen:** So liegen sie nebeneinander
auf dem Tisch und bekommen ein gemeinsames Programm.

1. Lade das erste Teil mit **Projekt → STEP / DXF öffnen…**.
2. Klicke auf **Projekt → Datei hinzufügen…** und wähle eine oder mehrere
   STEP-Dateien. Die Teile kommen an freie Plätze neben dem ersten. Dieselbe
   Datei noch einmal ergibt ein zweites Stück.
3. Lege Rohteil, Nullpunkt und Plan wie gewohnt an. Gab es sie schon, fragt
   das Programm vor dem Hinzufügen und entfernt sie.

Das Programm speichert alle Teile zusammen als STEP-Datei neben dem ersten
Teil, zum Beispiel `halter_anordnung1.step`. Beim nächsten Hinzufügen
aktualisiert es diese Datei. Hast du das Projekt gespeichert oder das Programm
neu gestartet, legt es eine neue an.

**Jedes Teil aus einem eigenen Rohblock:** Liegen auf dem Tisch einzelne Blöcke
statt einer Platte, stelle das im Rohteil-Fenster (Schritt 2) ein.

1. Wähle bei „Teile“ **Ein Block je Teil**. Jedes Teil bekommt einen Block mit
   dem eingestellten Aufmaß. Unten im Fenster stehen die Maße aller Blöcke.
   Überschneiden sich zwei Blöcke, meldet das Programm das. Öffne dann
   **Anordnen**, schalte **Eigenes Rohteil je Teil** ein und klicke auf
   **Automatisch anordnen**: Die Teile liegen danach so, dass jeder Block
   Platz hat.
2. Lass **Eigener Nullpunkt je Block** eingeschaltet, wenn du jeden Block
   einzeln antastest. Der erste Block hat dann G54, der zweite G55 und so
   weiter. Klickst du im Tab **VORBEREITEN** auf einen Punkt eines Blocks, bekommt
   nur dieser Block dort seinen Nullpunkt, die anderen behalten ihren. Mit
   **Umschalt+Klick** und mit den Schaltflächen für den Nullpunkt gilt er an
   derselben Stelle jedes Blocks. Im Browser und am Anfang des
   NC-Programms steht, welcher Nullpunkt zu welchem Teil gehört.
   Ohne den Haken zählen alle Teile von einem gemeinsamen Nullpunkt aus.
   Eigene Nullpunkte gibt es für höchstens neun Blöcke (G54 bis G59.3), mehr
   lässt der RS274NGC-Standard nicht zu. Außer bei LinuxCNC sind es sechs.
3. Die Spannbacken kommen an jeden Block, links und rechts. Steht dort der
   Nachbar im Weg, kommen sie vorn und hinten hin. Ist auch da kein Platz,
   meldet das Programm, wie viel Abstand nötig ist.

Stelle die Blöcke auf der Maschine so auf, wie sie in der Ansicht stehen, oder
weiter auseinander, nie enger: Die Kollisionsprüfung rechnet mit dem
gezeichneten Abstand.

**Ein Teil wieder entfernen:** Klicke in der Ansicht oder im Browser unter „Modell“
mit der rechten Maustaste auf das Teil und wähle **Dieses Teil entfernen…**. Die anderen bleiben
liegen; Rohteil und Plan legst du danach neu an. **Alle Teile löschen…**
entfernt das ganze Modell.

**Ein Teil verschieben:** Ziehe es in der Ansicht mit der linken Maustaste an
seinen neuen Platz. Die anderen bleiben liegen; Körper aus derselben Datei
bewegen sich zusammen. Wird das Teil rot, liegt es zu nah an einem anderen
oder nicht auf dem Tisch, und beim Loslassen springt es zurück. Gibt es schon
Rohteil oder Plan, fragt das Programm vorher, denn beide sind danach neu
anzulegen. Mit gedrückter Umschalttaste bewegst du alle Teile gemeinsam; dabei
bleiben Rohteil und Plan erhalten.

**Teile genau anordnen, drehen oder mehr Stücke einstellen:**

1. Wähle den Reiter **VORBEREITEN** und klicke in der Gruppe „Lage“ auf
   **Anordnen**.
   Die Teile auf dem Tisch stehen schon im Fenster.
2. Mit **Teile hinzufügen…** kommen weitere STEP-Dateien dazu. In der
   Liste stellst du unter „Stück“ ein, wie oft jedes Teil gefräst wird.
   **Duplizieren** legt dort ein weiteres Stück dazu.
   Zum Entfernen markierst du Teile: in der Draufsicht mit einem Klick,
   weitere mit **Strg+Klick** oder mit einem gezogenen Rahmen, alle Stücke
   eines Teils mit einem Klick auf seinen Namen. **Entfernen** und
   **Duplizieren** unter der Draufsicht und im Menü der rechten Maustaste
   gelten nur für die markierten Teile. Ziehst du eines davon, bewegen sich
   alle markierten.
3. Stelle den **Mindestabstand** ein. Er muss größer sein als der Fräser, der
   zwischen den Teilen hindurch soll.
4. Ziehe die Teile in der Draufsicht an ihren Platz. Am Punkt über dem
   gewählten Teil drehst du es. **Automatisch anordnen** legt alle dicht
   nebeneinander. Rot heißt: zu nah an einem anderen Teil oder nicht auf der
   Fläche.
5. Klicke auf **Anordnung laden**. Ein vorhandener Plan wird dabei entfernt.

Danach geht es weiter wie mit einem einzelnen Teil: Rohteil, Nullpunkt,
Auto-Plan. Alle gelten für alle Teile zusammen. Jedes Teil steht so, wie es in
seiner Datei steht. Soll eines auf einer anderen Seite liegen, drehe es vorher
im CAD. Willst du später anders anordnen, öffne das Fenster
wieder; der Plan wird danach neu berechnet.

### Schritt 2: Rohteil anlegen

1. Wähle den Reiter **VORBEREITEN**.
2. Klicke in der Gruppe „Rohteil“ auf **Modell**. Das Fenster
   „Rohteil anlegen“ öffnet sich.
3. Wähle:
   - **Form:** Rechteckig
   - **Größe:** Aus Werkstück + Aufmaß
   - **Aufmaß:** 2 mm an allen Seiten und oben, 0 mm unten
4. Wähle den **Werkstoff**, zum Beispiel Alu EN AW-6061 / 6082. Aus dem
   Werkstoff rechnet das Programm Drehzahl, Vorschub und Zustellung.
5. Unten steht das Ergebnis: 224 × 144 × 27 mm.
6. Klicke auf **Anlegen**.

Das Rohteil erscheint als Umriss um das Teil.

**Später ändern:** Doppelklicke im Browser im Tab **Modell** auf das Rohteil,
oder klicke es mit der rechten Maustaste an und wähle **Rohteil bearbeiten…**.
Das Fenster geht mit den jetzigen Werten auf. Nach **Übernehmen** erzeugst du
die Bahnen neu. Ein Rohteil, das aus einem früheren Setup übrig ist, lässt sich
so nicht ändern.

Tipp: Den Werkstoff kannst du auch später in der Titelleiste ändern. Ein
Klick auf den Werkstoff öffnet die Liste. Alle Operationen bekommen dann
neue Schnittwerte.

### Schritt 3: Nullpunkt setzen

Der Nullpunkt (WCS) ist der Punkt, an dem du an der Maschine antastest.

Klicke in der Gruppe „WCS“ auf:

- **Roh Min:** die vordere linke untere Ecke des Rohteils, oder
- **Roh Ztr:** die Mitte des Rohteils.

Die Ansicht zeigt das Achsenkreuz „WCS“ an dieser Stelle. Alle Koordinaten im
NC-Programm beziehen sich auf diesen Punkt.

### Schritt 4: Spannmittel (wahlweise)

In der Gruppe „Maschine“ gibt es:

- **Spann:** zwei Spannbacken an das Rohteil legen
- **Platte:** eine Opferplatte unter das Rohteil legen
- **Entfernen:** Spannmittel wieder entfernen

Das Programm prüft später, dass kein Werkzeug und kein Halter die
Spannmittel trifft. Bohrungen und Konturen gehen durch das ganze Teil. Mit
einer Opferplatte dürfen die Bahnen ein kleines Stück hineinfahren.

### Schritt 5: Auto-Plan

1. Wähle den Reiter **PLANEN**.
2. Klicke auf **Auto-Plan**.

Der Plan läuft im Hintergrund. Eine Karte zeigt den Fortschritt. Danach
meldet die Statuszeile zum Beispiel:

> Plan: 18 Operationen · 2 ausgeschlossen · 18 mit Werkzeug · 1 Setups neu ·
> 24 Features · 35 Werkzeuge · schräge Fläche(n) Planfläche F12 als
> Stufenfräsen (Maschine kann nicht schwenken)

Die 18 Operationen stehen im Browser in der Reihenfolge, in der sie laufen:

| Nr. | Operation | Werkzeug |
|---|---|---|
| 1 | Stufenfräsen der schrägen Fläche F12 | Schaftfräser Ø12 |
| 2 | Planfräsen der Fläche F5 | Schaftfräser Ø12 |
| 3 | Nutfräsen der ersten Nut | Schaftfräser Ø7 |
| 4–5 | Taschenfräsen der beiden Senkstufen | Schaftfräser Ø8 |
| 6 | Nutfräsen der zweiten Nut | Schaftfräser Ø8 |
| 7 | Taschenfräsen der Tasche 50 × 40 × 10 mm mit Insel | Schaftfräser Ø8 |
| 8–11 | Taschenfräsen der übrigen Taschen und der runden Tasche | Schaftfräser D12 VHM |
| 12 | 3D-Schlichten der schrägen Fläche F12 | Kugelfräser Ø6 |
| 13 | Helixbohren der Bohrung Ø10 | Schaftfräser Ø7 |
| 14 | Bohren Ø8 | Bohrer Ø8 |
| 15 | Bohrungsgrund des Sacklochs Ø8 plan fräsen | Schaftfräser Ø6 |
| 16–17 | Bohren der beiden Bohrungen Ø6 | Bohrer Ø6 |
| 18 | Konturfräsen der Außenkontur | Schaftfräser Ø12 |

**Kurze Wege:** Operationen mit demselben Werkzeug laufen hintereinander.
Unter ihnen kommt immer die nächstgelegene als nächste, damit der Fräskopf
nicht hin und her fährt. Zusätzliche Werkzeugwechsel entstehen dadurch nicht.
Das gilt für Taschen, Nuten, Konturen, Bohrungen, Gewinde, Gravuren, Fasen
und abgewickelte Schrift. Enthält eine Operation mehrere Buchstaben, sortiert
das Programm beim V-Carving und beim Abwickeln auch diese. Beim Abwickeln
wird jeder Buchstabe erst fertig, bevor der nächste kommt.
Räumen, Planfräsen, 3D-Bearbeitungen und Drehfräsen behalten ihren Platz. Liegen zwei Features übereinander, zum Beispiel eine Tasche in einer
Tasche, bleibt ihre Reihenfolge. Eine Reihenfolge, die du von Hand festgelegt
hast, ändert das Programm nicht.

Drei Dinge fallen auf:

- Für die Bohrung Ø10 gibt es keinen Bohrer Ø10. Der Bohrer Ø10,2 ist zu
  groß. Deshalb fräst der Plan die Bohrung mit einem Fräser als Helix aus.
- Das Sackloch Ø8 soll einen flachen Boden haben. Nach dem Bohren fräst ein
  Schaftfräser die Bohrerspitze plan.
- Die Fläche F12 ist schräg. Die Maschine kann nicht schwenken. Deshalb
  fräst der Plan sie in waagerechten Stufen. Zwischen den Stufen bleiben
  kleine Treppen stehen. Ein Kugelfräser fährt sie danach glatt
  (3D-Schlichten). Er fräst nur auf dieser Fläche.

**Eine Operation ändern:** Doppelklicke die Operation im Browser. Das
Operationsfenster öffnet sich. Dort änderst du zum Beispiel das Werkzeug,
den Vorschub, die Zustellung oder das Aufmaß. Klicke danach auf **OK**: Das
übernimmt die Änderungen und schließt das Fenster. **Anwenden** übernimmt sie
auch, lässt das Fenster aber offen.

**Mehrere Teile auf dem Tisch:** Auto-Plan plant alle zusammen.

- **Nur ein Teil planen:** Klicke in der Ansicht oder im Browser unter
  „Modell“ mit der rechten Maustaste auf das Teil und wähle **Auto-Plan nur für dieses Teil**. Die
  Operationen der anderen Teile bleiben. Bahnen, die danach gefräst werden,
  sind veraltet: Klicke noch einmal auf **Bahnen**.
- **Reihenfolge:** Über der Liste der Operationen wählst du „nach Werkzeug“
  oder „Teil für Teil“. Nach Werkzeug laufen gleiche Arbeiten aller Teile
  hintereinander, das spart Werkzeugwechsel. Bei „Teil für Teil“ ist ein Teil
  ganz fertig, bevor das nächste beginnt. Spanne dann so, dass ein schon
  freigefrästes Teil weiter hält.

**Selbst planen statt Auto-Plan:** Markiere Features in der Ansicht oder im
Browser. Klicke dann eine Strategie an, zum Beispiel **Tasche**, **Bohren**
oder **Kontur**.

**Ecken nacharbeiten:** Ein großer Fräser räumt eine Tasche schnell, lässt in
den Innenecken aber Material stehen. Das holt ein kleinerer Fräser danach:

1. Plane die Tasche oder Kontur, zum Beispiel mit der Kachel **Tasche**.
2. Lass das Feature markiert und klicke unter PLANEN → 2D-Fräsen auf
   **Ecken**.
3. Klicke auf **Bahnen**.

Die neue Operation läuft nach der Tasche oder Kontur und fährt nur in die
Ecken, die der große Fräser nicht erreicht hat. Den kleineren Fräser wählt das
Programm aus der Werkzeugtabelle, du kannst ihn in der Operation ändern. Eine
spitze Innenecke behält immer den Radius des kleineren Fräsers. An einem
Haltesteg bleibt die Ecke stehen. Steht in den Ecken nichts mehr, sagt das
Programm das und legt keine Bahn an. Änderst du den großen Fräser, berechne
die Bahnen neu.

**Ecken im Auto-Plan:** Der Auto-Plan legt das Nacharbeiten selbst an, wenn
ein passender kleinerer Fräser zur Verfügung steht (unter **Eigene** mit
Häkchen bei **Vorhanden**):

- Räumt ein großer Fräser die Tasche und schlichtet ein kleinerer die Wand,
  holt der kleinere zuerst nur die Ecken. Danach fährt er einmal an der ganzen
  Wand entlang. Ein Fräser unter Ø 4 mm fährt dort zwei oder mehr Gänge.
- Lässt der letzte Fräser einer Tasche oder Kontur in den Innenecken Material
  stehen, kommt am Ende **Ecken nacharbeiten** mit einem kleineren dazu.
- Steht in den Ecken kaum noch etwas, lässt er es weg. Das gilt auch, wenn die
  Prüfung die Bahn ablehnt; der Grund steht dann bei der Operation davor.

Willst du die Ecken nicht, lösche die Operation und berechne die Bahnen neu.
Nach einer Außenkontur muss das Teil für die Ecken noch fest sitzen. Setze
dafür in der Kontur **Haltestege**, wenn es sonst frei wird.

Stock-Räumen und Stufenfräsen einer ausgewählten Fläche bleiben bei dieser
Fläche. Das Aufmaß auf den Nachbarseiten und auf der Oberseite daneben bleibt
stehen, bis auf einen Streifen von etwa einem Fräserradius. Den Rest nehmen
die Operationen der Nachbarflächen weg, etwa Planfräsen oder die Kontur.

**Stock-Räumen mit Schlichtgang:** Doppelklicke die Operation und schalte
unter „Schlichten im letzten Gang“ **Mit Schlichtgang** ein. Das Räumen lässt
dann Aufmaß stehen, das die letzten Gänge abnehmen. Vorgegeben ist je ein Gang
mit 0,3 mm am Boden und an der Wand (am Boden höchstens die Zustellung).
Anzahl und mm je Gang kannst du ändern. Die Zeile für die Wand erscheint nur,
wenn neben oder auf der Fläche eine Wand oder Insel steht.

Was beim Stock-Räumen stehen bleibt:

| | Ohne Schlichtgang | Mit Schlichtgang (Boden und Wand) |
|---|---|---|
| Boden | nichts, er wird auf Maß gefräst | nichts, der letzte Gang fräst auf Maß |
| Wand oder Insel | 0,75 mm, ein fester Sicherheitsabstand | etwa 0,05 mm |

Soll die Wand ohne Schlichtgang fertig werden, fräse sie mit einer eigenen
Operation, zum Beispiel mit **Kontur**.

### Schritt 6: Bahnen berechnen

Klicke im Reiter PLANEN auf **Bahnen** (die erste Kachel). Die Berechnung
läuft im Hintergrund. Danach meldet die Statuszeile:

> Bahnen erzeugt: 18/18 · 4 × Eingriff größer als geplant

Die Bahnen erscheinen farbig in der Ansicht. Der Hinweis „Eingriff größer als
geplant“ ist eine Warnung. An einigen Stellen nimmt der Fräser mehr Material
als geplant, zum Beispiel in einer Ecke.

Kann eine Bahn nicht sicher entstehen, fehlt sie. Die Statuszeile nennt
dann den Grund.

### Schritt 7: Prüfen

1. Wähle den Reiter **PRÜFEN**.
2. Klicke auf **Prüfen** (Machbarkeit). Die Statuszeile meldet:

   > Machbarkeit: 17 ok · 1 eingeschränkt · 0 unmöglich

3. Klicke auf **Befunde**. Das Fenster zeigt, was eingeschränkt ist und
   warum. Hier ist es die Tasche 50 × 40 mm mit ihrer Insel. Mit
   **Leeren** oben im Fenster entfernst du alle Befunde. Das Fenster
   schließt sich. Neue Befunde erscheinen beim nächsten Planen oder Prüfen.
4. Wähle eine Operation und klicke auf **Kollision**. Das Programm prüft
   Schneide, Schaft, Halter und Spindel gegen Tisch, Spannmittel, Rohteil
   und Teil. Mit **Nächster** springst du zum nächsten Treffer.

### Schritt 8: Simulation

1. Wähle den Reiter **SIMULATION**.
2. Klicke auf **Play** oder drücke die Leertaste.

Das Werkzeug fährt die Bahn ab und nimmt Material weg. Mit den Kacheln
springst du:

- **Start** / **Ende**: zum Anfang oder Ende der Bahn
- **◀T** / **T▶**: zum vorigen oder nächsten Werkzeugwechsel
- **◀Op** / **Op▶**: zur vorigen oder nächsten Operation

Sieh dir besonders die Stellen an, an denen das Werkzeug ins Material
taucht.

### Schritt 9: NC-Programm schreiben

1. Wähle den Reiter **EXPORT**.
2. Klicke auf **Programm** (NC-Programm exportieren, alle Operationen).
3. Wähle Ordner und Dateiname. Für LinuxCNC schlägt das Programm die
   Endung `.ngc` vor.

> **Wichtig für LinuxCNC und Probe Basic:** Die Datei muss auf `.ngc` enden.
> Lass die vorgeschlagene Endung stehen. Eine Datei mit `.nc` öffnet
> Probe Basic nicht. Andere Endungen gehen nur, wenn sie in der INI-Datei
> deiner Maschine unter `[FILTER]` als `PROGRAM_EXTENSION` eingetragen sind.
> Speicherst du mit einer anderen Endung, schreibt das Programm die Datei
> trotzdem und zeigt danach eine Warnung.

Das Programm schreibt die Datei. Dann liest es die Datei wieder ein und
vergleicht sie mit den geprüften Bahnen. Nur wenn alles übereinstimmt, ist
der Export fertig. Die Statuszeile meldet:

> NC-Programm exportiert: …/feature_gallery.ngc · Arbeitsraum nicht
> eingetragen (Setup) — nicht geprüft

Der zweite Teil erscheint nur, solange der Arbeitsraum fehlt (siehe
[6.1](#61-die-maschine)).

Das Programm hat für dieses Teil rund 55 000 Zeilen. Mit der Grundeinstellung
„Werkzeugwechsel von Hand“ steht vor jedem neuen Werkzeug ein Halt mit `M0`.
Hier sind es 9. Wie du das Programm liest, steht in
[Abschnitt 10](#10-das-nc-programm-lesen).

### Schritt 10: Umspannen (wahlweise)

Hat das Teil auch auf einer anderen Seite etwas zu fräsen, spannst du es
nach der ersten Einspannung um:

1. Berechne zuerst alle Bahnen der ersten Einspannung. Eine veraltete Bahn
   sperrt das Umspannen.
2. Klicke im Browser auf das **+** hinter dem letzten Setup-Reiter. Es
   entsteht der Reiter „Setup 2“. Das Teil bleibt zuerst so liegen wie
   bisher.
3. Lege das Teil anders hin: Klicke die Fläche an, die unten liegen soll,
   und dann im Reiter **VORBEREITEN** auf **Seite auf Tisch**. Zum Umdrehen
   ist das die Oberseite. **±90°** dreht das Teil auf dem Tisch. Das
   Rohteil dreht dabei jedes Mal mit.

Jedes Setup ist eine eigene Einspannung. Ein Klick auf seinen Reiter im
Browser arbeitet an ihm weiter.

Das gefräste Teil ist jetzt das Rohteil der neuen Einspannung. Es liegt auf
der Tischmitte. Die Einspannung beginnt ohne Plan: Klicke wieder auf
**Auto-Plan** und **Bahnen**.

So entsteht das neue Rohteil:

- **Außen** ist es das Modell plus das Aufmaß, das stehen geblieben ist.
  Eine Seite, deren Aufmaß die erste Einspannung weggefräst hat, liegt genau
  auf dem Maß des Teils, z. B. die plangefräste Oberseite. Wo das Aufmaß
  noch steht, liegt die Seite genau auf dem Maß des alten Rohteils, z. B. die
  Unterseite.
- **Innen** übernimmt das Programm aus der Simulation, was schon gefräst
  ist. Eine durchgehende Bohrung bleibt also offen, und eine Tasche auf der
  Unterseite ist noch voll.
- Reicht die Außenkontur nur bis zur Unterseite des Teils, bleibt im Aufmaß
  darunter ein Rand in der Breite des Rohteils stehen. Nach dem Umdrehen
  liegt er oben, und die zweite Einspannung fräst ihn weg.
- Maße und Aufmaß im Browser gelten dann für den Quader um das äußerste
  Material, etwa um diesen Rand, nicht rundum. Die Kollisionsprüfung nimmt
  die echte Form: Ein Werkzeug über dem gefrästen Teil stößt nicht an, nur
  weil der Rand weiter weg höher steht.
- Legst du das Teil in der neuen Einspannung auf eine Seite, liest das
  Programm das Rohteil in der neuen Lage neu ein. Kanten werden dabei auf
  etwa eine Rasterspalte genau, also 0,2 bis 0,5 mm.

Geplant wird nur, was noch zu fräsen ist:

- Auto-Plan lässt in jeder Einspannung nach der ersten die Features weg,
  an denen die Einspannungen davor nichts vom Rohteil stehen gelassen haben.
- Hat eine Einspannung davor ein Feature gefräst und dabei Rest stehen
  lassen, etwa in den Ecken einer Tasche, die der Fräserradius nicht
  erreicht, plant Auto-Plan eine **Rest-Operation**. Sie heißt „Rest: …“,
  nimmt ein Werkzeug, das kleiner ist als das kleinste von damals, und ihre
  Bahn fährt nur dort, wo noch Rohteil steht. Getaucht wird daneben, in der
  schon leeren Tasche. Als Rest zählt Rohteil, das dicker als 0,5 mm ist.
  Gibt es kein kleineres Werkzeug, meldet der Plan „Rest bleibt stehen“.
  Erreicht das kleinere Werkzeug den Rest nicht, meldet die Operation
  „nichts zu fräsen: das Werkzeug erreicht den Rest nicht“.
- Bleibt gar nichts mehr zu tun, meldet Auto-Plan „Nichts mehr zu planen“.
- Taschen und Nuten werden von oben erkannt. Eine Tasche, die in der
  aktuellen Lage zur Seite offen ist, gilt deshalb nicht als Tasche. Ihre
  nach oben zeigende Wand liegt unter dem Bauteil und ist kein Boden. Eine
  solche Wand wird als Planfläche „vom Bauteil darüber verdeckt“ gemeldet
  und nicht plangefräst. Die Tasche wird in der Einspannung erkannt, in der
  ihre Öffnung nach oben zeigt.
- Auto-Plan lässt auch die Features weg, die die Spindel in dieser Lage
  nicht erreicht, zum Beispiel eine Bohrung, die jetzt zur Seite zeigt. Sie
  zählen zu den ausgeschlossenen Features. Für sie brauchst du eine weitere
  Einspannung.
- Eine Bahn, die die Spindel nicht fahren kann, gilt im übernommenen
  Rohteil nicht als gefräst. Das Material bleibt für die nächste
  Einspannung stehen.
- Eine Bohrung, die eine Einspannung davor schon auf ganzer Tiefe gebohrt
  hat, plant das Programm nicht noch einmal. Die Operation meldet dann
  „nichts zu fräsen: schon fertig: Einspannung 1: …“ mit dem Namen der
  Operation von damals.
- Eine Bahn, die vom übernommenen Rohteil nichts mehr berührt, wird nicht
  erzeugt. Die Operation meldet dann „nichts zu fräsen: schon in der
  Einspannung davor gefräst“.

Zum Wechseln und Exportieren:

- Über der Operationsliste stehen die Einspannungen. Ein Klick wechselt
  zwischen ihnen. Jede hat ihre eigene Lage, ihr eigenes Rohteil, ihren
  eigenen Plan und ihr eigenes NC-Programm. Im Viewport steht immer nur die
  gewählte Einspannung: ihr Teil, ihr Rohteil und ihre Bahnen.
- Exportiert wird immer die Einspannung, an der du gerade arbeitest. Das
  Programm schlägt dafür einen eigenen Dateinamen vor, z. B.
  `toolpath_einspannung_2.ngc`. Die erste Zeile des Programms nennt die
  Einspannung.
- Das Projekt speichert alle Einspannungen.
- Umspannen geht bisher nur mit STEP-Dateien, nur beim Fräsen und nur für
  Teile auf dem Tisch, nicht auf der Drehachse.

---

## 8. Beispiel 2: ein rundes Werkstück auf der 4. Achse

Die Datei `testdata/stl/rundstab_berlin.stl` ist ein Rundstab mit Ø50 mm und
160 mm Länge. Auf seinem Mantel steht eine Schrift mit 144 Zeichen, 1 mm
tief. Das Netz hat 712 116 Dreiecke.

Das Teil wird im Backenfutter der Drehachse gespannt. Die Drehachse dreht
beim Fräsen mit. Das Werkzeug steht immer senkrecht auf dem Mantel.

### Schritt 1: Drehachse und Futter einrichten (einmal)

1. Klicke oben auf **Setup** und wähle **Maschine und Achsen**.
2. Unter **Achsen** wähle „4 (X/Y/Z + Drehachse: positionierend 3+1 und
   simultan)“. Nach einer neuen Installation ist das schon gewählt.
3. Unter **Drehachse** wähle die Achse deiner Maschine, zum Beispiel
   **A um X**. Damit schaltet das Programm auch „NC-Programm gibt die
   Drehachse aus“ ein.
4. Setze den Haken bei **Backenfutter eingetragen**. Das Programm stellt
   ein Futter K11-100 an den Tischrand.
5. Prüfe die Maße des Futters:
   - **Achshöhe über Tisch:** Mitte der Drehachse über der Tischoberseite
   - **Lage quer zur Achse** und **Futter-Planfläche:** wo das Futter steht
   - Futter-Ø, Futterlänge und Backenlänge
   Miss diese Werte an deiner Maschine nach.
6. Trage die **Einspannlänge** ein, zum Beispiel 15 mm. So weit steckt das
   Rohteil im Futter.

Dasselbe findest du im Reiter VORBEREITEN unter der Kachel **Futter**. Ein
Klick auf den Pfeil ▾ unten rechts öffnet das Futter-Menü, sonst schaltet die
Kachel das Futter ein und aus. Dort kannst du auch ein
anderes Futtermodell wählen, zum Beispiel K11-160 oder eines mit vier
Backen.

Die Achshöhe muss zum gespannten Rohteil passen. Die Backen öffnen sich auf
den Durchmesser des Rohteils. Bei einem K11-100 und einem Rohteil von Ø50
reichen sie etwa 62 mm von der Achse nach außen. Die Achshöhe muss also
größer sein, sonst stehen die Backen im Tisch.

### Schritt 2: Datei öffnen

1. Klicke auf **Projekt → STEP / DXF öffnen…** und wähle
   `rundstab_berlin.stl`.
2. Das Programm erkennt an der Endung `.stl`, dass es ein Netz ist, und lädt
   es ohne Nachfrage. Eine STL speichert keine Einheit. Ihre Zahlen
   gelten in der Einheit unter **Setup → Sprache → Maßeinheit**. Dort muss hier
   **Millimeter** stehen: Das Teil misst dann 160 × 50 × 50 mm.
3. Das Netz ist sehr fein und hat keine Bohrungen oder Taschen. Das Programm
   lädt es deshalb als Relief.

Das Programm speichert neben der STL zwei Dateien:
`rundstab_berlin_relief.step` und `rundstab_berlin_relief.stl`. Lösch sie
nicht. Ein gespeichertes Projekt braucht sie.

### Schritt 3: Auf die 4. Achse spannen

Nach dem Laden erkennt das Programm einen langen Stab. Es fragt:

> **Welle erkannt** – Das Teil sieht aus wie eine Welle. Auf die 4. Achse
> spannen?

Klicke auf **Auf 4. Achse spannen**.

- Das Teil liegt jetzt auf der Drehachse und steckt im Futter.
- Der Nullpunkt G54 liegt auf der Achsmitte an der freien Stirnseite.
- Im Browser stehen jetzt drei Features:
  - „Relief (712116 Dreiecke)“: die Form des Stabs
  - „Schrift im Netz abgewickelt: 144 Zeichen, 1.00 tief auf Ø50.0,
    V-Flanken 102°“: die Schrift auf dem Mantel
  - „Rundum Ø50.0 × 141.0“: der Bereich, der rundum gefräst wird

Hast du „Auf dem Tisch lassen“ gewählt, spannst du später im Reiter
VORBEREITEN mit **4. Achse**.

### Schritt 4: Rundes Rohteil anlegen

1. Klicke im Reiter VORBEREITEN auf **Modell**.
2. Wähle:
   - **Form:** Rund. Die Achse des Rohteils folgt der Drehachse.
   - **Größe:** Aus Werkstück + Aufmaß
   - **Aufmaß Radius:** 2 mm
3. Klicke auf **Anlegen**.

Das Rohteil hat jetzt Ø54 mm. Die Backen des Futters schließen sich auf das
Rohteil.

Wähle unbedingt **Rund**. Mit einem rechteckigen Rohteil würde das Programm
die Ecken eines Quaders abfräsen.

### Schritt 5: Auto-Plan

Klicke im Reiter PLANEN auf **Auto-Plan**. Der Plan legt zwei Operationen an:

| Nr. | Operation | Werkzeug |
|---|---|---|
| 1 | Rundum 3D (Schruppen) | Schaftfräser Ø12 |
| 2 | V-Carving abgewickelt | Fasenfräser D4 90° |

- **Rundum 3D** fräst den Stab rundum auf seine Form. Das Teil dreht sich.
  Der Fräser steht radial und fährt die Form in Ebenen ab.
  Ist das Rohteil nicht dicker als das Teil (**Aufmaß Radius** 0) und liegt
  unter dem Mantel nur die Schrift, lässt der Auto-Plan Rundum 3D weg. Die
  Statuszeile sagt das. Über die Kachel **Rundum 3D** legst du es trotzdem an.
- **V-Carving abgewickelt** fräst die Schrift. Die Spitze des Fasenfräsers
  steht radial. Die Tiefe folgt der Breite der Buchstaben.

Hat eine Schrift gerade Wände statt V-Flanken, plant Auto-Plan **Abwickeln**
mit Schaftfräsern. Jeder Buchstabe bekommt den größten Schaftfräser, der
durch alle seine Striche passt. Ist keiner schmal genug für alle Striche,
nimmt der Plan den kleinsten, der eine Bahn hat, und ein Hinweis an der
Operation sagt, dass schmale Stellen stehen bleiben.

**Nur die Mittellinie gravieren:** Markiere die Schrift und klicke unter
PLANEN → 4. Achse auf **G-Wickeln** (Gravieren abgewickelt). Das Werkzeug fährt
jeden Strich einmal in der Mitte ab, breite Stellen räumt es nicht aus.

- Die Tiefe stellst du in der Operation ein. Sie ist überall gleich. Nur wo
  der Strich schmaler ist als die Rille, bleibt eine Spitze flacher.
- Ist die eingestellte Zustellung kleiner als die Tiefe, fährt das Werkzeug
  die Linie mehrmals ab.
- Passt ein selbst gewähltes Werkzeug nicht in den Strich, fragt das Programm
  vor dem Berechnen, ob es die Bahn trotzdem anlegen soll.
- Trage vorher das Übermaß rundum ab (Rundum 3D oder Mantel abtragen). Sonst
  fräst das Gravieren nur eine Rille in das Rohmaterial.
- Der Auto-Plan legt diese Operation für Schrift im Modell nicht von selbst an.

**Das Ende eines runden Rohrs fräsen:**

1. Spanne das Rohr unter VORBEREITEN mit **4. Achse**. Das Ende, das du fräsen
   willst, zeigt vom Futter weg.
2. Leg das Rohteil an. Für ein rundes Rohr auf der 4. Achse ist **Rund** schon
   gewählt. Gib ihm den Durchmesser des Rohrs und mach es auf der freien Seite
   länger als das Teil, zum Beispiel um 30 mm. Bei **Wandstärke** steht schon die dünnste Wand, in die das Teil passt. Ist dein
   Rohr dicker, trage seine Wand ein.
3. Ein schräges oder geformtes Ende plant **Auto-Plan** von selbst. Für ein
   gerades Ende klicke auf PLANEN → 4. Achse → **Rohrende**.
4. Lies die Hinweise an der Operation. Dort steht, wie viel am Rand stehen
   bleibt, weil der Fräser immer zur Rohrmitte zeigt.
5. Das Reststück fällt am Schluss ab. Stütze es. Eine dünne Wand schwingt und
   kann einreißen; ein Stopfen im Rohr hilft.

Mit Wandstärke 0 rechnet das Programm das Rohteil als volle Stange. In der
Simulation bleibt dann innen ein Kern stehen, den es bei einem Rohr nicht gibt.

Die Wandstärke gilt für jedes runde Rohteil. Ist eine Gravur um ein solches
Rohr tiefer als die Wand, steht das als Hinweis an der Operation. Für die
Eilgänge gilt das Rohr weiter als voll: Durch die Bohrung fährt das Werkzeug
nicht im Eilgang.

**Fenster und Löcher in der Wand eines runden Rohrs:**

Spanne das Rohr wie oben und klicke auf **Auto-Plan**. Jedes Fenster wird eine
Taschenbahn: Die 4. Achse dreht das Rohr, bis das Fenster oben liegt, und hält
still. Dann räumt der Fräser das Fenster gerade durch die Wand aus. Es fällt
kein Reststück ab.

- Die Ecken behalten den Radius des Fräsers. Der Radius steht als Hinweis an
  der Operation. Auto-Plan nimmt, wenn vorhanden, einen Fräser, der höchstens
  ein Drittel so breit ist wie das Fenster.
- Von Hand geht es auch: Klicke auf eine Kante des Fensters, außen oder innen.
  Das Programm markiert den ganzen Rand. **Tasche** räumt das Fenster aus.
  **Kontur** schneidet es nur innen am Rand aus. Das geht schneller, das
  ausgeschnittene Stück fällt aber am Ende ins Rohr. Soll es hängen bleiben,
  setze in der Operation auf der Seite **Durchgänge** die **Haltestege** und brich es danach
  heraus.
- Die Wand ist gewölbt. Der Fräser fährt deshalb in jeder Tiefe nur dort, wo
  die Wand noch steht.
- Löcher werden immer von außen gemacht und gehen ganz durch die gewölbte Wand.
- Reicht ein Fenster zu weit um das Rohr herum oder passen seine Kanten nicht
  zu einem geraden Schnitt, plant das Programm es nicht und nennt den Grund.
- Fenster plant das Programm nur in der ersten Einspannung.
- Eine dünne Wand schwingt. Ein Stopfen im Rohr hilft auch hier.

**Eine Zeichnung um ein Rohr oder eine Welle wickeln:**

1. Klicke unter FORMEN auf **Vorlage** und wähle eine DXF- oder SVG-Datei. Das
   Teil braucht schon ein Rohteil.
2. Das Fenster zeigt den Mantel abgewickelt, die Oberseite liegt in der Mitte.
   Der Haken **Um den Mantel wickeln** ist gesetzt. Lege Breite, Lage und
   Tiefe fest und klicke auf **Übernehmen**.
3. Spanne das Teil unter VORBEREITEN mit **4. Achse**, falls es noch auf dem
   Tisch liegt. Die Zeichnung geht mit.
4. Markiere die Zeichnung und wähle **Gravieren**, bei Flächen auch V-Carving.

**Einen Text schreiben und gravieren** (auf einer Platte oder um eine Welle):

1. Klicke unter FORMEN auf **Text**. Zum Gravieren braucht das Teil schon ein
   Rohteil.
2. Tippe den Text ein, auch mehrere Zeilen. Wähle **Schriftart** und Schnitt.
   Zur Wahl stehen die Schriften deines Computers und eine eingebaute, aber
   nur solche, die alle Zeichen deines Textes haben. Jeder Name steht in
   seiner eigenen Schrift da. Die
   Draufsicht zeigt sofort, wie der Text liegt.
3. Stelle die **Schrifthöhe** ein (Höhe der Großbuchstaben). Änderst du
   stattdessen die Breite, wächst die Schrift mit. **Abstand** rückt die
   Buchstaben auseinander oder zusammen.
4. Lege Lage und Tiefe fest und klicke auf **Übernehmen**. Statt Gravieren
   gehen auch Tasche, Durchbruch und Ausschneiden.
5. Wähle **V-Carving** oder **Gravieren** wie bei einer Zeichnung.

**Einlinien-Schriften** sind zum Gravieren gemacht: Ihre Buchstaben bestehen
aus einzelnen Linien, und der Fräser fährt jeden Strich einmal ab. In der
Schriftauswahl steht rechts „Einlinie“ dabei; der Haken **nur
Einlinien-Schriften** blendet die anderen aus. Danach wählst du **Gravieren**.
Für V-Carving, Tasche, Durchbruch und Ausschneiden brauchst du eine normale
Schrift. Schriften mit dem Hinweis „nur Zahlen“ haben keine Buchstaben.

**Eigene Schriften** musst du nicht im System installieren. Öffne die
Schriftauswahl, klicke auf **Eigene Schriften …** und kopiere die Dateien in
den Ordner, der aufgeht (`~/.config/cambene/fonts`). Es gehen TTF und OTF
und Einlinien-Schriften als SVG-Schrift. Sie erscheinen gleich in der Liste.

**Text oder Zeichnung später ändern:** Klicke im Browser im Tab **Modell** mit
der rechten Maustaste auf die Auflage und wähle **Bearbeiten…**. Das Fenster
geht wieder auf; ändere Text, Schriftart, Größe, Lage oder Tiefe und klicke auf
**Übernehmen**. Die Operationen bleiben, ihre Bahnen erzeugst du neu. Bei
Auflagen aus Version 0.7.42 und älter ist der Text nicht gespeichert: Dort
gehen nur Größe, Lage und Tiefe. Das gilt für Gravuren; Tasche, Durchbruch und
Ausschneiden werden Teil des Modells.

Die Statuszeile meldet außerdem:

> abgelehnt: Rundum Ø50.0 × 141.0: kein Kugelfräser zum Schlichten, dessen
> Schneiden bis zur tiefsten Stelle reichen

Das Schlichten mit einem Kugelfräser fehlt also. Die Kugelfräser der
Standardtabelle sind dafür zu kurz. Lege für ein geschlichtetes Teil einen
Kugelfräser mit längerer Schneide in die Werkzeugtabelle und plane neu.

### Schritt 6: Werkzeug für die Schrift prüfen

Der Auto-Plan nimmt aus der mitgelieferten Tabelle den „Fasenfräser D4
90 Grad Z3 VHM“. Du kannst ihn so lassen. Prüfe nur, ob der **Spitzen-Ø** in
der Werkzeugtabelle zu deinem Fräser passt: Ist die echte Spitze breiter als
eingetragen, werden die Buchstaben zu breit.

Willst du ein anderes Werkzeug nehmen:

1. Doppelklicke im Browser die Operation **V-Carving abgewickelt**.
2. Wähle im Bereich **Werkzeug** den Fräser oder Gravierstichel. Je spitzer
   das Werkzeug, desto länger wird die Bahn.
3. Klicke auf **Werkzeugwerte übernehmen** und dann auf **OK**.

### Schritt 7: Bahnen berechnen

Klicke auf **Bahnen**. Die Statuszeile meldet:

> Bahnen erzeugt: 2/2

Fehlt eine Bahn, steht der Grund in der Statuszeile. Eine häufige Ursache:
Der Halter kommt dem Futter zu nah. Dann hilft eine kürzere Einspannlänge
(Schritt 1). Mit 30 mm Einspannlänge war die Schrift in diesem Beispiel
gesperrt, mit 15 mm ging sie.

### Schritt 8: Simulation

Wähle den Reiter **SIMULATION** und klicke auf **Play**. Das Teil dreht
sich in der Ansicht mit. Du siehst, wie der Schaftfräser den Stab rundum
schruppt und der Fasenfräser die Schrift fräst.

Die Leiste unten zeigt X, Y und Z so, wie sie im NC-Programm stehen: Z ist
die Höhe des Werkzeugs an der Maschine, auch wenn die Drehachse gedreht ist.

Du kannst die Drehachse auch von Hand drehen:

- Klick auf das Futter dreht um +90°, Shift+Klick um −90°.
- Ziehen am Futter dreht in 5°-Schritten.
- Doppelklick stellt die Achse auf 0° zurück.

### Schritt 9: NC-Programm schreiben

Klicke im Reiter EXPORT auf **Programm** und speichere die Datei. Das
Programm hat in diesem Beispiel rund 134 000 Zeilen.

Darin stehen zusätzlich:

- `G0 A…`: die Drehachse fährt in eine Lage.
- `G93`: Vorschub in inverser Zeit. Die Drehachse dreht beim Schneiden mit.
  Danach schaltet `G94` zurück auf mm/min.
- ein Kommentar „Spannmittel gelten als mitdrehend [Futter/Reitstock]“

Fehlt die Ausgabe der Drehachse, sperrt das Programm den Export. Es meldet
dann: „der Postprozessor gibt die Drehachse nicht aus (Maschine →
Drehachse)“. Setze dann unter Setup → Maschine und Achsen → Drehachse den
Haken bei „NC-Programm gibt die Drehachse aus“.

Nicht jede Steuerung kann 4-Achs-simultan fräsen. LinuxCNC, Haas und UCCNC
können es. Fanuc, Grbl, grblHAL, FluidNC, Mach3 und Mach4 sperren solche
Bahnen mit Grund.

---

## 9. Beispiel 3: ein Relief

Ein Relief ist eine Form auf einer Platte, zum Beispiel ein Tierkopf oder ein
Ornament aus einer STL-Datei. Dieses Beispiel zeigt, wie du es schlichtest,
Innenkanten sauber bekommst und die Oberfläche glatter machst.

### Schritt 1: Datei öffnen und Rohteil anlegen

1. Öffne die STL-Datei wie in [Beispiel 1](#schritt-1-datei-öffnen). Das
   Programm erkennt sie als Relief.
2. Klicke im Reiter VORBEREITEN auf **Modell** und lege ein rechteckiges
   Rohteil an.

### Schritt 2: Auto-Plan

Klicke im Reiter PLANEN auf **Auto-Plan**. Je nach Relief legt er diese
Operationen an:

| Operation | Was sie macht |
|---|---|
| 3D-Schruppen | räumt das Rohteil in Ebenen |
| 3D-Restschruppen | räumt mit einem kleineren Fräser, wo der große nicht hinkam |
| 3D-Schlichten | fährt mit einem Kugelfräser in Zeilen über das ganze Relief |
| 3D-Restschlichten | fährt mit einem kleineren Kugelfräser nur dort, wo noch Material steht |
| Kehlen nachfahren | fährt einmal entlang der Innenkanten |

Die beiden Reste und **Kehlen nachfahren** kommen nur dazu, wenn sie sich
lohnen. An **Kehlen nachfahren** steht dann ein Hinweis, wie viele Millimeter
Innenkanten das Programm gefunden hat.

### Schritt 3: Bahnen berechnen und ansehen

1. Klicke auf **Bahnen**. Bei einem feinen Relief dauert das einen Moment.
2. Sieh dir die Oberfläche im Reiter **SIMULATION** an.

### Schritt 4: Kehlen von Hand (wahlweise)

Eine Kehle ist eine Innenkante, an der der Fräser auf zwei Seiten zugleich
anliegt, zum Beispiel am Fuß einer Wand oder im Grund einer engen Rille. Hat
der Auto-Plan **Kehlen nachfahren** nicht angelegt, geht es auch von Hand:

1. Markiere das Relief.
2. Klicke unter PLANEN → 3D-Fräsen auf **Kehlen**.
3. Klicke auf **Bahnen**.

Ein kleinerer Kugelfräser ist voreingestellt. Du kannst in der Operation auch
einen Gravierstichel wählen. Die Bahn läuft nach dem Schlichten und ist viel
kürzer als feine Zeilen über die ganze Fläche. Planst du das 3D-Schlichten mit
seiner Kachel neu, bleibt sie stehen. Ein neuer Auto-Plan legt alles neu an.

Willst du die Kehlen erst mit dem Kugelfräser und danach mit einem Stichel
nachfahren:

1. Klicke im Browser mit der rechten Maustaste auf **Kehlen nachfahren** und
   wähle **Duplizieren**. Dahinter steht jetzt eine zweite, gleiche Operation,
   und ihr Fenster ist offen.
2. Wähle auf der Seite **Werkzeug** den Stichel und klicke auf **OK**.
3. Klicke mit der rechten Maustaste auf die Kopie und wähle **Bahnen
   erzeugen**. Das Programm rechnet dann nur diese Bahn, die anderen
   bleiben unberührt. Nur bei einem frisch geladenen Projekt oder wenn sich
   davor etwas geändert hat, rechnet es die Operationen davor einmal mit.

**Duplizieren** gibt es für jede Operation. Die Kopie läuft immer nach ihrem
Original. Klickst du noch einmal auf die Kachel **Kehlen**, ersetzt das nur die
Operation mit dem vorgeschlagenen Kugelfräser. Kopien und Kehlen-Operationen
mit einem anderen Werkzeug bleiben stehen.

### Schritt 5: Richtung der Zeilen ändern (wahlweise)

Am schnellsten geht es mit einer Stufe. Das Programm rechnet dann den
Zeilenabstand aus dem Material des Rohteils und dem Fräser aus:

1. Stelle das Material des Rohteils ein.
2. Doppelklicke im Browser die Operation **3D-Schlichten** und öffne die Seite
   **Durchgänge**.
3. Wähle unter **Oberfläche** die Stufe **Grob**, **Gut** oder **Fein**. Fährst
   du mit der Maus über eine Stufe, siehst du ihre Werte.
4. Klicke auf **OK** und dann auf **Bahnen**.

Auf einem Relief legt die Stufe auch die Zeilen so, dass sie die meisten
Schrägen hinauf und hinunter laufen. Wechselst du später Fräser oder Material,
wird der Zeilenabstand neu gerechnet. Gibst du selbst einen anderen Abstand
ein, gilt deiner und die Stufe ist aus. Ein Restschlichten hat seine eigene
Stufe. Die Stufen gibt es nur mit Kugel- und Torusfräser.

Du kannst die Zeilen auch von Hand einstellen.

Die Zeilen des 3D-Schlichtens laufen entlang X. An Flanken, die längs dazu
liegen, werden die Rillen gröber. Dann hilft eine andere Richtung:

1. Doppelklicke im Browser die Operation **3D-Schlichten**.
2. Öffne die Seite **Durchgänge**.
3. Stelle unter **Zeilen** die **Richtung zu X** ein, zum Beispiel 45° oder
   90°.
4. Soll es glatter werden, setze den Haken bei **Danach noch einmal quer
   dazu**. Ein zweiter Durchgang läuft dann rechtwinklig zum ersten. Die Bahn
   wird dadurch länger.
5. Auf einem Relief geht es oft auch kürzer: Setze stattdessen den Haken bei
   **Gleichmäßiger Abstand auch an Flanken**. Zeilen kommen dann nur dort
   dazwischen, wo sie auf der Fläche zu weit auseinander liegen. Das geht nur
   mit einem Kugelfräser.
6. Klicke auf **OK** und dann auf **Bahnen**.
7. Vergleiche die Oberfläche: in der Simulation mit dem Auge oder in Zahlen
   mit Schritt 6.

Dasselbe geht auf Freiformflächen eines STEP-Teils. Dort fährt das Schlichten
dann Zeilen statt Z-Ebenen.

### Schritt 6: Oberfläche messen (wahlweise)

Das Programm sagt dir in Zahlen, wie viel Material nach dem Schlichten noch
über dem Modell steht. So vergleichst du zwei Einstellungen:

1. Wähle im Reiter **SIMULATION** die letzte Operation und spiele sie bis zum
   Ende ab. Gemessen wird immer an der Stelle, an der die Simulation steht.
2. Klicke im Reiter **PRÜFEN** auf **Messen** (Oberfläche). Ein Fenster zeigt:
   - wie viel Prozent der Fläche höchstens 0,05, 0,1, 0,2 und 0,5 mm zu viel
     haben
   - wie viel auf 90 % der Fläche höchstens stehen bleibt
   - den größten Rest und wo er liegt
   - ob irgendwo zu tief gefräst wurde
3. Ändere etwas, zum Beispiel die Richtung der Zeilen, und berechne die Bahnen
   neu.
4. Spiele wieder bis zum Ende ab und klicke auf **Neu messen**. Die alten Werte
   stehen dann unter „zuvor“ daneben.

Gemessen wird quer zur Fläche. Wände über 80° bleiben außen vor, ihre Größe
steht unter „zu steil, nicht gemessen“. Wo das Material steht, zeigen die
**Soll-Ist-Farben** in der Ansicht.

Danach prüfst du und schreibst das NC-Programm wie in
[Beispiel 1](#schritt-7-prüfen).

---

## 10. Das NC-Programm lesen

Ein Programm für LinuxCNC beginnt so (gekürzt):

```
(Teil: feature_gallery.step  Datum: 2026-12-22 22:41)
( CAMbene program: 18 operations, LinuxCNC )
(CAMbene section 1: Stufenfraesen )
G21 (mm)
G90 (absolute)
G17 (XY)
G64 P0.0100 Q0
(MSG, T11 Schaftfraeser Z3 D12, Spindel ER20 [Spannmutter] Auskragung 55.0 mm: eingespannt und Z angetastet? Weiter mit Resume)
M0
G54
S5000
M3
...
```

Die Zeilen bedeuten:

| Zeile | Bedeutung |
|---|---|
| `(Teil: …)` | geladene Datei und Datum des Exports |
| `(CAMbene section 1: …)` | Beginn einer Operation |
| `G21` | Maße in Millimetern |
| `G90` | absolute Koordinaten |
| `G17` | Arbeitsebene XY |
| `G64 P0.0100` | die Steuerung darf höchstens 0,01 mm von der Bahn abweichen |
| `(MSG, …)` und `M0` | Werkzeugwechsel von Hand: Die Steuerung hält an und zeigt die Meldung |
| `(CAMbene tool sensor: start)` bis `(… end)` | Die Maschine misst das Werkzeug am Längensensor (`G38.2`) und nimmt seine Länge (`G43.1`) |
| `T11 M6` und `G43 H11` | Werkzeugwechsel mit M6: Werkzeug 11 holen und seine Länge nehmen |
| `G54` | Nullpunkt G54 |
| `S5000` und `M3` | Spindel mit 5000 1/min rechts herum starten |
| `G0` | Eilgang |
| `G1 … F…` | Vorschub mit F mm/min |
| `M5`, `M9` | Spindel aus, Kühlung aus |
| `G53 G0 Z…` | Rückzug in Maschinenkoordinaten |
| `M2` | Programmende |

Vor dem ersten Befehl stehen etwa 20 Zeilen Kopf mit Kommentaren. Das
erste `M0` oder `T… M6` kommt danach.

Folgt eine Operation mit demselben Werkzeug direkt auf die vorige, gibt es
keinen neuen Wechsel. Dort steht nur der Kommentar „Werkzeug bleibt
eingespannt, wie im Abschnitt davor“.

---

### Ein Maß an der Maschine nachstellen (G41/G42)

Für eine Passung reicht das gerechnete Maß oft nicht: Der Fräser ist etwas
dünner als sein Nennmaß oder drückt sich weg. Mit der Radiuskorrektur stellst
du das Maß an der Maschine nach, ohne neu zu rechnen. Das geht mit LinuxCNC,
Fanuc und Haas, an Außenkonturen und beim Helixbohren.

**LinuxCNC:** Der Wert steht im Programm.

1. Öffne die Operation, gehe auf die Seite mit den Durchgängen und schalte
   **Radiuskorrektur (G41/G42)** ein. Bei einer Kontur stellt das Programm die
   Anfahrt dabei auf „Bogen“.
2. Klicke auf **Bahnen** und schreibe das NC-Programm. Bei dieser Operation
   steht jetzt die Zeile `#<korrektur>=0.0000`.
3. Fräse das Teil und miss es.
4. Trage die halbe Abweichung in die Zeile ein und lass das Programm noch
   einmal laufen.

| Gemessen | Eintragen |
|---|---|
| Zapfen 0,04 mm zu dick | `#<korrektur>=-0.0200` |
| Zapfen 0,04 mm zu dünn (nächstes Teil) | `#<korrektur>=0.0200` |
| Bohrung 0,04 mm zu eng | `#<korrektur>=-0.0200` |
| Bohrung 0,04 mm zu weit (nächstes Teil) | `#<korrektur>=0.0200` |

Merke: Plus lässt mehr Material stehen, Minus nimmt mehr weg. Denselben Wert
kannst du auch in der Operation eintragen, dann steht er beim nächsten Export
schon im Programm. Die Bahn bleibt dabei gültig.

**Fanuc und Haas:** Der Wert steht in der Korrekturtabelle der Maschine.

1. Schalte die Radiuskorrektur in der Operation ein wie oben und lass
   **Korrektur je Seite** auf 0.
2. Schreibe das NC-Programm. Darin steht zum Beispiel `G41 D55` und als
   Kommentar, welches D zu welchem Werkzeug gehört (`T5: D55`).
3. Setze an der Maschine bei diesem D vor dem ersten Lauf Geometrie **und**
   Verschleiß auf 0.
4. Fräse das Teil, miss es und trage die halbe Abweichung als Verschleiß ein,
   mit demselben Vorzeichen wie in der Tabelle oben. Rechnet deine Maschine D
   als Durchmesser, trage den doppelten Wert ein.

> **Achtung:** In dieses D gehört nie der Fräserradius. Er steckt schon in der
> Bahn und würde doppelt gerechnet. Anders als bei LinuxCNC hält die Maschine
> bei einem zu großen Wert nicht an.

Die D-Nummer ist die Werkzeugnummer plus 50, damit du keinen schon belegten
Wert erwischst. Hat deine Steuerung nicht so viele Korrekturnummern, ändere das
unter Setup → Maschine bei den Einstellungen der Steuerung. Haben H und D bei
deiner Fanuc eine gemeinsame Tabelle, darf D nicht die Nummer einer
Werkzeuglänge sein.

Gut zu wissen:

- Mehr als 0,2 mm je Seite sind nicht vorgesehen. Bei LinuxCNC hält die
  Maschine dann mit einer Meldung an, bevor sie fährt. Bei Fanuc und Haas musst
  du selbst darauf achten.
- Geprüft und simuliert ist die Bahn mit dem Wert 0. Halte zu Spannmitteln
  deshalb mehr als 0,2 mm Abstand.
- Bei LinuxCNC hat jede Operation im Programm ihre eigene Zeile, du trägst den
  Wert bei jeder einzeln ein. Bei Fanuc und Haas gilt ein D für alle
  Operationen mit diesem Werkzeug.
- Probiere es zuerst über dem Teil in der Luft aus.

## 11. Projekt speichern und neu beginnen

### Projekt speichern

Klicke auf **Projekt → CAM-Projekt speichern…** oder auf das
Diskettensymbol. Das Projekt (`.camproj`) enthält Plan, Bahnen, Werkzeuge,
Rohteil, Werkstoff und Ansicht.

Mit **Projekt → CAM-Projekt laden…** öffnest du es wieder. Das Programm
liest dabei die Modelldatei neu ein. Hat sie sich geändert, fragt es nach
und überträgt den Plan auf das neue Teil, wie im nächsten Abschnitt
beschrieben.

### Das Modell wurde im CAD geändert

Speichere die STEP-Datei im CAD unter demselben Namen und klicke auf
**Projekt → Modell neu laden**. Du musst den Plan nicht neu anlegen:

- Das Teil bleibt in seiner Lage und an seinem Platz auf dem Tisch.
- Jede Operation geht auf das passende Feature des neuen Teils über, mit
  Werkzeug und Schnittwerten. Das gilt auch, wenn eine Bohrung jetzt größer
  ist, eine Tasche tiefer oder beides an anderer Stelle liegt. Ging eine
  Operation bis auf den Grund, geht sie bis auf den neuen Grund.
- Operationen, deren Feature es nicht mehr gibt, fallen weg.
- Alle Bahnen fallen weg. Klicke danach auf **Bahnen**.
- Hat sich die Größe des Teils geändert, legt das Programm das Rohteil mit
  demselben Aufmaß neu an.

Danach zeigt ein Fenster, was geändert, verschoben, entfallen und neu ist.
Sieh dir die geänderten Features an: Das Programm behält das Werkzeug, auch
wenn die Bohrung jetzt einen anderen Durchmesser hat. Neue Features haben noch
keine Operation.

Gut zu wissen:

- Rückgängig geht das Neuladen nicht. Speichere vorher das Projekt, wenn du
  unsicher bist.
- Bei mehreren Einspannungen bleibt nur die erste. Das Rohteil der späteren
  hängt vom alten Teil ab.
- Mantel abtragen, Profil drehfräsen, Rundum 3D und Rohrende fräsen fallen weg
  und werden mit ihrer Kachel oder dem Auto-Plan neu angelegt.
- Eine geänderte STL- oder DXF-Datei öffnest du wie bisher neu.

### Das Teil direkt aus dem CAD schicken

Kann dein CAD ein Teil an ein anderes Programm senden, trage dort CAMbene
ein, als Argument nur den Platzhalter für die Datei und als Format STEP. In
SolidCraft (ab 0.75) geht das im Register **Einfügen**, Gruppe **Dateien**,
mit **An App senden → Neue App…**; der Platzhalter heißt `{file}`. Nimm nicht
**An Slicer senden**: Von dort kommt meist ein Netz (STL oder 3MF) statt STEP.

- Beim ersten Senden öffnet sich CAMbene mit dem Teil.
- Sendest du dasselbe Teil nach einer Änderung wieder, kommt das Fenster nach
  vorn, das es schon offen hat, und fragt, ob es das Modell neu laden soll.
  Läuft dort gerade eine Berechnung oder ist ein Dialog offen, kommt die
  Frage danach.
- Kommt eine andere Datei, fragt das offene Fenster, was sie ist. **Als
  geänderten Stand laden** überträgt deine Operationen auf das neue Teil.
  **In neuem Fenster öffnen** lässt dein offenes Projekt, wie es ist.

Als „dasselbe Teil“ gilt dieselbe Datei am selben Ort. SolidCraft legt eine
andere Datei an, sobald du andere Körper mitschickst; meist ist dann **Als
geänderten Stand laden** richtig. Sind mehrere Fenster offen, fragt das mit
demselben Design, sonst das, in dem zuletzt ein Teil geladen wurde. Die
gleiche Frage kommt, wenn du eine STEP-Datei im Dateimanager mit CAMbene
öffnest.

SolidCraft löscht gesendete Dateien nach sieben Tagen aus seinem eigenen
Ordner; ein Projekt findet sein Modell dann nicht mehr. Lege die Datei deshalb in einem festen
Ordner ab, wenn du das Projekt länger brauchst.

### Rückgängig

Fast jeder Schritt lässt sich mit Strg+Z zurücknehmen: Operationen, der
Auto-Plan, das Rohteil, der Nullpunkt, der Werkstoff und das Verschieben des
Teils. Es gehen bis zu 50 Schritte zurück.

### Neu beginnen

**Projekt → Neu beginnen** schließt Teil, Rohteil, Operationen und Bahnen.
Das Programm steht dann da wie nach dem Start. Einstellungen und die
gespeicherte Werkzeugtabelle bleiben. Vorher fragt das Programm nach. Ein
Projekt, das du nicht gespeichert hast, geht verloren.

---

## 12. Wenn etwas nicht geht

| Meldung | Was tun |
|---|---|
| „Postprozessor … nicht gefunden“ | Die App-Daten fehlen. Wähle **Hilfe → App-Daten laden…** und klicke auf **Herunterladen**. |
| „Export verweigert: … der Postprozessor gibt die Drehachse nicht aus“ | Setup → Maschine und Achsen → Drehachse: „NC-Programm gibt die Drehachse aus“ einschalten. |
| „Export gesperrt: Kollision: Halterkollision“ | Der Halter trifft ein Spannmittel. Spannmittel versetzen, die Einspannlänge kürzen oder ein Werkzeug mit längerer Auskragung wählen. |
| „Bauteilverletzung: Werkzeug schneidet … mm ins Bauteil“ | Ein kleineres Werkzeug wählen und die Bahnen neu berechnen. |
| „Bahn läuft in den Körper „…“, der an „…“ anliegt“ | Zwei Körper der Datei liegen aneinander und werden getrennt geplant. Im CAD zu einem Körper vereinigen und die Datei neu laden, siehe [Schritt 1](#schritt-1-datei-öffnen). |
| „kein Kugelfräser zum Schlichten …“ | Einen Kugelfräser mit längerer Schneide in die Werkzeugtabelle legen und neu planen. |
| „1 von 2 Operationen fehlen (ohne Bahn)“ | Eine Operation hat keine Bahn. Das Programm wird trotzdem geschrieben, ohne diese Operation. Der Kopf des Programms nennt sie. |
| „Arbeitsraum nicht eingetragen (Setup) — nicht geprüft“ | Setup → Arbeitsraum (Soft-Limits) ausfüllen. |
| LinuxCNC oder Probe Basic zeigt oder öffnet die Datei nicht | Die Datei muss auf `.ngc` enden. Umbenennen oder neu exportieren, siehe [Schritt 9](#schritt-9-nc-programm-schreiben). |
| Operation ist „veraltet“ | Etwas an Rohteil, Werkzeug oder Maschine hat sich geändert. Klicke auf **Bahnen**. |

Was das Programm grundsätzlich nicht kann, steht in
[GRENZEN.md](GRENZEN.md).

---

## 13. Wo die Dateien liegen

| Was | Wo |
|---|---|
| Werkzeugtabelle, Maschine, Werkstoffe | `~/.config/cambene/cam_tools.json` |
| Fenster und Anzeige | `~/.config/cambene/app.ron` |
| App-Daten | `~/.config/cambene/tools`, `fixtures`, `lang`, `posts`, `standard` |
| Setups unter eigenem Namen | `~/.config/cambene/setups/` |
| Eigene Schriften | `~/.config/cambene/fonts/` |
| Zwischenspeicher | `~/.cache/cam-develop/` |
| Aus einer STL erzeugte Modelle | neben der STL-Datei (`…_relief.step`, `…_relief.stl`) |

Beim Speichern legt das Programm die vorige Werkzeugtabelle als
`cam_tools.json.bak` daneben. Ist die Tabelle einmal unlesbar, legt es
eine Kopie als `cam_tools.json.unreadable` an und startet mit der
eingebauten Tabelle.
