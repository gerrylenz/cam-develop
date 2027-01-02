# CAMbene

**Deutsch** · [English](README.md)

Webseite mit Videos: **[cambene.de](https://cambene.de)**

> [!WARNING]
> **Benutzung auf eigene Gefahr.** CAMbene ist in Entwicklung. Jedes
> erzeugte NC-Programm muss vor dem Einsatz an einer echten Maschine geprüft
> werden: in der Simulation, mit einem Probelauf über dem Werkstück und mit
> reduziertem Vorschub. Für Schäden an Maschine, Werkzeug, Werkstück oder
> Personen wird keine Haftung übernommen (Abschnitte 7 und 8 der
> [Lizenz](LICENSE)).

Das Programm hieß bis Version 0.7.96 cam-develop. Werkzeuge und Einstellungen
übernimmt CAMbene beim ersten Start.

*Am schönsten finde ich den Moment, wenn aus einer Idee etwas entsteht. So
entstand auch CAMbene: ein CAM-Programm für CNC-Maschinen, das dabei
hilft, Ideen Wirklichkeit werden zu lassen. Frei für alle, besonders für die,
denen gewisse andere Programme einfach zu teuer sind. Beste Grüße an
Autodesk ;)*

CAM-Programm für Fräsmaschinen und Plasmaschneider, geschrieben in Rust. Es
lädt ein STEP- oder STL-Modell, erkennt die Bearbeitungsfeatures, plant die
Bearbeitung, erzeugt Werkzeugbahnen, prüft und simuliert sie und schreibt ein
NC-Programm für LinuxCNC, Fanuc, Haas, Heidenhain, Grbl, grblHAL, FluidNC, Mach3, Mach4
oder UCCNC. Für den Plasmaschneider plant es Platten aus STEP oder DXF sowie
runde und rechteckige Rohre auf der Drehachse und schreibt ein Programm für
QtPlasmaC.

![Ablauf: Modell laden, Rohteil, Auto-Plan, Bahnen, Simulation](docs/demo.gif)

*Modell laden → Rohteil aus dem Modell → Auto-Plan → Bahnen berechnen
(Zeitraffer) → Simulation mit Materialabtrag.*

![Welle auf der 4. Achse: einspannen, Rohteil, Auto-Plan, Bahnen, Simulation](docs/demo_wrap.gif)

*4. Achse: Welle ins Futter spannen → rundes Rohteil → Auto-Plan → Mantel
abtragen und Nuten und Tasche abwickeln, Simulation mit drehender Achse.*

![Baluster auf der 4. Achse: einspannen, Rohteil, Auto-Plan, Profil drehfräsen, Vierkante planfräsen](docs/demo_baluster.gif)

*Drehteil auf der 4. Achse: Baluster ins Futter spannen → rundes Rohteil →
Auto-Plan → Profil drehfräsen (schruppen und schlichten, die Achse dreht
durchgehend in eine Richtung) → Seiten der Vierkante planfräsen.*

![Rundstab mit Schrift auf der 4. Achse: einspannen, Rohteil, V-Carving abgewickelt, Simulation](docs/demo_berlin.gif)

*Schrift auf einem Rundstab aus einer STL-Datei: Stab ins Futter spannen →
Schrift und Bilder werden aus dem Netz gelesen → V-Carving abgewickelt mit
einem Fasenfräser 90°, Simulation mit drehender Achse.*

Ein Grundsatz zieht sich durch das ganze Programm: Wenn eine Prüfung nicht
sicher sagen kann, dass eine Bahn in Ordnung ist, wird sie gesperrt. Das
Programm gibt dann den Grund an, statt still eine Ersatzlösung zu wählen.

**Download:** [CAMbene-x86_64.AppImage](https://github.com/gerrylenz/cambene/releases/latest/download/CAMbene-x86_64.AppImage) – die neueste Version für
Linux x86_64 (glibc ≥ 2.39, z. B. Debian 13, Ubuntu 24.04, Fedora 40). Start:
`chmod +x CAMbene-x86_64.AppImage && ./CAMbene-x86_64.AppImage`.
Ältere Versionen und Prüfsummen stehen unter
[Releases](https://github.com/gerrylenz/cambene/releases). Für Windows
liegt bei einigen Versionen ein portables ZIP dabei, zuletzt bei
[v0.7.292](https://github.com/gerrylenz/cambene/releases/tag/v0.7.292): entpacken und
`CAMbene.exe` starten. Entwickelt und getestet wird unter Linux; die
Vergleichstests am Referenzteil laufen auch unter Windows.

**macOS (Versuch):** Bei [v0.7.292](https://github.com/gerrylenz/cambene/releases/tag/v0.7.292) liegt ein ZIP für Macs
mit Apple-Chip ab macOS 13.3: entpacken und `CAMbene.app` starten. macOS
blockiert die App beim ersten Start, weil sie nicht bei Apple angemeldet ist;
erlaubt wird sie unter Systemeinstellungen → Datenschutz & Sicherheit. Start,
Import und Planen sind automatisch geprüft.

**Anleitung:** [`docs/ANLEITUNG.md`](docs/ANLEITUNG.md) erklärt in einfachen
Sätzen jede Einstellung im Setup und führt an zwei Beispielen vom ersten
Start bis zum fertigen NC-Programm.

### Neu in Version 0.7 (gegenüber 0.6)

- **Ohne CAD-Datei anfangen:** Der Reiter **FORMEN** erstellt Rechteck,
  Rahmen, Dreieck, Vieleck, Kreis, Welle und Rohr aus Maßen, mit passendem
  Rohteil.
- **Zeichnungen auflegen (DXF oder SVG):** als Gravur, Tasche, Durchbruch oder
  ausgeschnittenes Teil. In der 3D-Ansicht verschiebst, vergrößerst und
  streckst du eine aufgelegte Gravur mit der Maus.
- **Text schreiben:** im Reiter **FORMEN** eintippen, Schriftart wählen und wie
  eine Zeichnung auflegen.
- **Um Rohr und Welle wickeln:** Die Zeichnung wird mit der 4. Achse graviert.
  Einmal ganz herum rasten Anfang und Ende aufeinander ein.
- **Rohrenden:** Gerade, schräge und geformte Enden runder Rohre werden auf der
  Drehachse abgetrennt, mit dem Fräser oder dem Plasmaschneider.
- **Fenster und Löcher in runden Rohren:** werden von außen gefräst, das Rohr
  dreht sich dafür passend. Klicke auf eine Kante des Fensters und räume es aus
  oder schneide es nur am Rand aus.
- **Eigene Werkzeuge und Werkstoffe:** In der Werkzeugtabelle stehen deine
  getrennt von den Standard-Werkzeugen. Geplant wird nur mit deinen eigenen, und
  der Auto-Plan nimmt nur die, die du als vorhanden markiert hast, zuerst die für
  den Werkstoff des Rohteils. Werkstoffe mit eigenen Schnittwerten legst du selbst
  an.
- **Werkzeuglängensensor (LinuxCNC):** Beim Wechsel von Hand kann das Programm
  jedes Werkzeug an einem festen Sensor messen.
- **Gravieren:** genau den Linien nach und so tief, wie es in der Operation
  steht. Ragt eine Zeichnung über das Teil hinaus, endet die Gravur am
  Teilerand.
- **Sicherheitshöhe:** Seitliche Eilgänge laufen mindestens auf der Höhe aus
  Setup → Sicherheit.
- **Schneller:** Die Prüfung gegen das fertige Teil rechnet auf mehreren
  Kernen.

Sieh dir jedes neue Programm zuerst in der Simulation an und fahre es an der
Maschine zuerst in der Luft.

**Umstieg von 0.6 oder älter:** Klicke in bestehenden Projekten einmal auf
**Bahnen**, gespeicherte Bahnen ändern sich nicht von selbst. Prüfe vorher die
Sicherheitshöhe und bei Gravuren die Tiefe unter **Höhen**. Alle Änderungen
stehen bei den [Releases](https://github.com/gerrylenz/cambene/releases).

### Neu in Version 0.6 (gegenüber 0.5)

- **Mehrere verschiedene Teile auf dem Tisch:** anordnen, mit der Maus
  verschieben und in einem Durchgang fräsen, nach Werkzeug oder Teil für Teil.
- **Geändertes Modell neu laden:** Die Operationen gehen auf das neue Teil
  über. Ab 0.6.50 schickt das CAD ein Teil direkt an CAMbene, zum
  Beispiel SolidCraft mit „An App senden“; das offene Fenster fragt dann, ob
  es neu laden soll.
- **3D-Fräsen für Reliefs und Freiformen:** Restschlichten, Kehlen nachfahren
  (Pencil), Zeilen in wählbarer Richtung, drei Stufen für die Oberfläche und
  eine Messung, wie viel Material nach dem Schlichten noch steht. Das
  Schruppen lässt aus, was frühere Operationen schon weggenommen haben.
- **Schrift auf der Drehachse:** Gravieren entlang der Mittellinie, und
  V-förmige Nuten im Mantel erkennt das Programm auch an STEP-Teilen.
- **Maß an der Maschine nachstellen:** Radiuskorrektur (G41/G42) für
  Außenkonturen und Helixbohren mit LinuxCNC, Fanuc und Haas.
- **Heidenhain:** Postprozessor für Klartext.
- **Gravierstichel** haben in der Werkzeugtabelle einen eigenen Abschnitt.
- **Schneller:** Auto-Plan und Bahnen großer Teile rechnen auf mehreren
  Kernen (ab 0.6.50).

⭐ **Gefällt dir CAMbene?** Ein Stern oben rechts auf dieser Seite hilft
anderen, das Projekt zu finden, und zeigt mir, dass sich die Weiterentwicklung
lohnt.

---

## Was das Programm kann

### Import

- **STEP** (`.step`, `.stp`). Baugruppen werden in ihre Körper zerlegt. Der
  Import läuft in einem eigenen Prozess; stürzt der CAD-Kern ab, bleibt die
  Oberfläche offen.
- **Gewindeangaben aus STEP:** AP242-PMI wie `4X M12x1.75-6H` und
  kosmetische Gewinde ohne Text. Bei Letzteren nimmt das Programm
  Regelgewinde an und weist darauf hin. `LH` im Text ergibt ein
  Linksgewinde.
- **DXF** (ASCII, R12 bis aktuell): Eine 2D-Zeichnung wird zur Platte.
  - Gelesen werden Linien, Bögen, Kreise, Polylinien mit Bögen, Ellipsen und
    Splines, auch in Blöcken.
  - Die Elemente werden zu geschlossenen Konturen verkettet; Lücken bis
    0,01 mm schließt das Programm.
  - Äußere Konturen werden Material, innere Durchbrüche. Ein Fenster zeigt
    Größe, Teile und Durchbrüche und fragt nach der Dicke, beim Plasma nach
    der Zeile der Schneidtabelle, mit der dann auch geplant wird.
  - Die Platte wird als STEP neben der DXF gespeichert und dann wie jedes
    STEP-Modell geladen.
- **STL** (binär oder ASCII, in Millimetern oder Zoll):
  - Ein geschlossenes Netz wird zum Volumenkörper mit echten Ebenen und
    Zylindern, sodass Bohrungen und Taschen erkannt werden. Er wird als STEP
    neben der STL gespeichert.
  - Ein offenes Netz oder eines mit zu vielen Flächen (mehr als 400 nach dem
    Ausdünnen) wird als **Relief** geladen und von oben in 3D gefräst,
    auf der 4. Achse gespannt auch rundum (Rundum 3D).
  - Auch ein geschlossenes Netz mit wenigen Flächen wird ein Relief, wenn es
    keine Bohrung oder andere runde Wand hat und seine Oberseite aus vielen
    kantigen Facetten besteht oder es eine lange Figur ist.
  - Das entscheidet das Programm selbst, ohne Nachfrage. Eine STL speichert
    keine Einheit; ihre Zahlen gelten in der Einheit, die unter Setup →
    Sprache → Maßeinheit eingestellt ist.
- **Werkzeugbahnen und G-Code** (`.nc`, `.ngc`, `.gcode`, `.cnc`, `.txt`, …)
  zum Anzeigen und Prüfen fremder Bahnen. Unterstützt werden G0/G1, G2/G3 in
  der XY-Ebene, F, S, T, M3–M5, M7–M9, M0/M1 und reine XYZ-Tabellen.
  Programme in Zoll (`G20`) werden in Millimeter umgerechnet.
- **Werkzeugbibliothek aus Fusion 360** (`tools.json`, mit Haltern). Die Bibliotheken liegen im Ordner `tools` des Datenordners `~/.config/cambene`, Futter und Spannbacken in `fixtures`; fehlen sie oder gibt es neuere Fassungen, bietet das Programm beim Start den Download von GitHub an (siehe [Daten](#daten)).
- **Projekte** (`.camproj`).

### Feature-Erkennung

Das Programm erkennt die Features aus der exakten B-Rep des Modells:

- **Planflächen**
- **Taschen:** geschlossen, offen und durchgehend (Durchbrüche)
- **Bohrungen:** Durchgangs- und Sacklöcher, Stufenbohrungen, Senkungen,
  Bohrungsfasen, Bohrspitze von Sacklöchern
- **Gewinde** aus STEP: metrisch ISO, UNC, UNF, NPT. Ist die Bohrung mit dem
  Nennmaß modelliert, wird das Kernloch gebohrt.
- **Nuten:** gerade und D-förmig
- **Zapfen:** zylindrisch, auch Flanschnaben
- **Konturen:** außen und innen
- **Fasen:** aus dem Modell oder über eine Kantenwahl im Viewport
- **Gravuren:** flache Rillen bis 3 mm breit und 2 mm tief, zu Zeichen und
  Wörtern zusammengefasst
- **Freiformflächen**, auch eine gewölbte Fläche aus vielen kleinen Facetten
  einer STL, und **Reliefs**
- **Auf dem Mantel einer Welle:** Nuten, Taschen und Ringnuten bis 10 mm tief,
  deren Boden konzentrisch zur Achse liegt, auch Schrift, die sich um die
  Welle wickelt (Wände radial zur Achse); ebenso Rillen und Schrift mit
  V-förmigen Flanken

Mit eingerichteter Drehachse erkennt es Features auch auf den Seiten des
Teils, also aus jeder Richtung, die die Achse erreicht (3+1). Erkannte
Features lassen sich im Browser bearbeiten, ausschließen oder von Hand
anlegen.

### Vorbereitung

- **Rohteil:** quader- oder rundförmig, aus dem Modell mit Aufmaß, mit
  festen Maßen oder aus einer Auswahl. Mit einer Wandstärke ist ein rundes
  Rohteil ein Rohr, auch in der Simulation innen hohl.
- **Werkstücknullpunkte** G54–G59, bei LinuxCNC auch G59.1–G59.3: aus Auswahl, Rohteilecke oder
  Rohteilmitte. Ein Nullpunkt am Rohteil folgt einem neu angelegten Rohteil;
  im Futter der 4. Achse liegt er auf der Achse an dessen freier Stirnseite.
- **Maschine:**
  - T-Nuten-Tisch, Spannbacken und Opferplatte (Bahnen dürfen nur um eine
    feste Tiefe hineinfahren)
  - Größe und STEP-Datei des Tischs im Setup unter „Maschine“; eine eigene
    Datei wird in den Ordner `fixtures` kopiert, der Tisch kommt immer von
    dort
  - Arbeitsraum mit Softlimits
  - Backenfutter auf der Drehachse, mitgeliefert als K11-65, -100, -160,
    -200 und -250 mit drei oder vier Backen (Maße am eigenen Futter
    nachmessen); es lässt sich mit einem
    Verschiebe-Werkzeug ausrichten
- **Lage beim Import:** Das Teil kommt auf die Tischmitte, mit der Unterseite
  auf die Tischoberseite. Der Tisch steht mit der vorderen
  linken Ecke und der Unterseite im Maschinennullpunkt (X0 Y0 Z0). Im Setup abschaltbar, dann bleibt es an den
  Koordinaten der Datei.
- **Rollen der Körper:** Enthält die Datei mehrere Körper, legst du im
  Bauteilbaum per Rechtsklick fest, was sie sind: Fertigteil, Rohteil,
  Spannmittel oder Hilfsgeometrie. Ein Körper ohne Rolle wird wie das
  Fertigteil geschützt; solange einer offen ist, gibt es kein NC-Programm.
- **Einfache Teile ohne CAD-Datei** (Reiter **Formen**): Rechteck, Rahmen,
  Dreieck, Vieleck und Kreis als Platte, dazu Welle und Rohr. Du gibst die
  Maße ein und bekommst ein normales Teil, auch neben ein geladenes. Ein neues
  Teil bringt sein Rohteil ohne Aufmaß gleich mit, rechteckig oder rund. Die
  STEP-Datei dazu liegt im Ordner `shapes` im Datenordner der App.
- **Datei hinzufügen** (**Projekt → Datei hinzufügen…**): Ein weiteres Teil aus
  einer STEP-Datei kommt neben das geladene auf den Tisch, an einen freien
  Platz mit Abstand. Dieselbe Datei noch einmal ergibt ein zweites Stück.
- **Teile anordnen** (Vorbereiten → **Anordnen**): Verschiedene Teile aus
  STEP-Dateien, je mit Stückzahl, liegen nebeneinander auf dem Tisch und
  werden in einem Durchgang gefräst.
  - Das Fenster beginnt mit dem, was schon auf dem Tisch liegt.
  - In der Draufsicht schiebst und drehst du jedes Teil mit der Maus oder
    gibst Lage und Winkel als Zahl ein. „Automatisch anordnen“ legt alle dicht
    nebeneinander.
  - Teile, die näher als der eingestellte Mindestabstand beieinander oder
    neben der Fläche liegen, werden rot; laden lässt sich die Anordnung dann
    nicht.
  - Die Anordnung wird als ein Modell geladen. Auto-Plan, Simulation,
    Kollisionsprüfung und NC-Programm gelten für alle Teile zusammen.
    Gewindeangaben und Namen aus den Dateien bleiben erhalten.
  - Ein einzelnes Teil lässt sich neu planen, die anderen behalten ihren Plan
    (Rechtsklick auf das Teil im Browser).
  - Die Reihenfolge geht nach Werkzeug über alle Teile (wenige
    Werkzeugwechsel) oder Teil für Teil.
  - Die Teile kommen aus einer gemeinsamen Platte oder aus einzelnen
    Rohblöcken mit Luft dazwischen. Jeder Block bekommt seine eigenen
    Spannbacken und auf Wunsch seinen eigenen Nullpunkt (G54, G55 …).
- **Teil ausrichten:** „Seite auf Tisch“ legt eine Fläche nach unten,
  außerdem ±90° um Z drehen oder ins Futter der 4. Achse spannen. Erkennt das
  Programm beim Import eine Welle und steht ein Futter auf dem Tisch, fragt
  es, ob sie auf die 4. Achse soll. Bei flachen, länglichen Teilen fragt es
  nicht. Das Futter hält das Rohteil: Die Backen
  öffnen auf dessen Maß, die Einspannlänge zählt ab dessen Ende (ohne Rohteil
  gilt beides für das Teil). Ein Klick auf eine Fläche wählt die Spannachse,
  solange das Futter zu sehen ist.
- **Werkzeuge:**
  - Tabelle mit bis zu 199 Werkzeugen
  - Typen: Planfräser, Schaftfräser, Torusfräser, Kugelfräser, Fasfräser,
    Kegelfräser, Bohrer, Zentrierbohrer, Reibahle, Gewindefräser,
    Gewindebohrer
  - Schneidstoffe HM, HSS und Keramik
  - Halterkatalog mit 29 Spindelaufnahmen (ER, ISO, SK, BT, CAT, HSK, TTS)
    und Spannarten (Spannzange, Weldon, Schrumpf)
- **Aufspannungen:** jede mit eigenem Nullpunkt und optional einer Lage der
  Drehachse.
- **Umspannen:** Ist eine Einspannung fertig geplant, lässt „Spannen+“
  (neue Einspannung) das Teil zuerst liegen. Danach legst du jede beliebige Seite
  nach unten, und das Rohteil dreht mit. „Umdrehen“ dreht das Teil direkt um
  180° um X. Das gefräste Teil wird zum Rohteil der neuen Einspannung: das
  Modell plus das Aufmaß, das stehen geblieben ist. Was durchgefräst ist,
  bleibt offen. Auto-Plan lässt Features weg, die schon fertig sind, und
  solche, die die Spindel in dieser Lage nicht erreicht. Wo eine Einspannung
  davor Rest stehen ließ, etwa in Taschenecken, plant es eine
  Rest-Operation mit kleinerem Werkzeug, die nur dort fräst. Jede Einspannung hat ihre eigene Lage, ihren eigenen Plan und ihr
  eigenes NC-Programm. Gewechselt wird über der Operationsliste, und der
  Viewport zeigt nur die gewählte Einspannung.
- **Maschinenprofil:** Hobby oder Industrie, Spindelleistung und Drehmoment,
  Werkzeugwechsel manuell (M0) oder per M6.

### Planung

- **Auto-Plan:**
  - ordnet jedem Feature eine Bearbeitung zu und wählt passende Werkzeuge
  - bevorzugt auf der Drehachse ein Werkzeug, dessen Halter am Futter
    vorbeikommt
  - legt bei Bedarf Aufspannungen an
  - läuft im Hintergrund mit Fortschrittsanzeige
  - wenn kein Werkzeug passt, erscheint ein Befund mit Alternativen statt
    einer Notlösung
- **Strategie nicht geplant:** Kann eine von Hand gewählte Strategie nichts
  planen, zeigt ein Fenster groß den Grund, darunter die Abhilfe (etwa
  welches Werkzeug fehlt) und die betroffenen Features.
- **Reihenfolge:** Schruppen vor Schlichten, Planfräsen vor Taschen, Bohren
  auf der fertigen Fläche, Fasen zuletzt. Die Außenkontur kommt wahlweise
  nach dem Bohren (Standard), ganz zum Schluss (nur Fasen danach) oder frei
  nach ihrer Art (Setup → Maschine und Achsen → Außenkontur). Die Regeln
  gelten auch, wenn du die Reihenfolge von Hand änderst.
- **Strategien** (einzeln auf markierte Features): Planfräsen, Stock-Räumen,
  Adaptives Räumen (trochoidal), Taschenfräsen, Konturfräsen, Nutfräsen,
  Zentrieren, Bohren, Reiben, Gewindefräsen, Gewindebohren, Fasen, Gravieren, V-Carving,
  3D-Schruppen,
  3D-Schlichten, Mantel abtragen, Profil drehfräsen, Rundum 3D, Rohrende
  fräsen und Abwickeln (4-Achs-simultan).
- **Nutfräsen:** nimmt den nächstkleineren Fräser und fräst die Nut in jeder
  Lage von der Mitte bis an beide Wände (maßhaltige Breite, kein Vollschnitt);
  einen Fräser so breit wie die Nut nur, wenn kein kleinerer da ist.
  Wahlweise Schlichtgänge an den Wänden (Anzahl und ae je Gang) in jeder Lage.
- **Optionen je Operation:**
  - Schruppen und Schlichten, Aufmaß, Schlichtgänge an Boden und Wand
  - Eintauchen senkrecht, per Rampe oder Helix; An- und Abfahren auf Bogen
    oder von außen
  - Haltestege, Dogbones
  - Radiuskorrektur (G41/G42) zum Nachstellen des Maßes an der Maschine, bei
    Außenkonturen und beim Helixbohren; LinuxCNC, Fanuc und Haas
  - Muster beim Planfräsen: Zickzack, Spirale oder trochoidal
- **Schnittwerte:**
  - aus Formeln (vc, fz, ae, ap, Zeitspanvolumen, Spanungsdicke)
  - Schnittkraft nach Kienzle; Leistung und Drehmoment werden gegen die
    Spindel geprüft
  - rund 40 Werkstoffe in den ISO-Gruppen P, M, K, N, S, H und O, von Holz
    und Kunststoff über Aluminium und Stahl bis Titan und Inconel
- **Werkzeugwechsel in einer Operation:** Ein anderes Werkzeug bringt seine
  Schnittdaten mit; beim Wandschlichten passt sich auch die Anzahl der
  Wanddurchgänge an.

### Werkzeugbahnen

- **Planfräsen:** Zickzack, Spirale oder adaptive Schruppbahnen, Einfahrt
  von außen oder per Rampe.
- **Seitenplanen:** eine Fläche parallel zur Werkzeugachse (Stirnseite einer
  Welle auf der Drehachse, Seitenwand) mit dem Umfang des Fräsers, Ebene für
  Ebene, abgesenkt neben dem Rohteil.
- **Räumen und Taschen:**
  - adaptives Räumen mit eigenem Kern, um Inseln herum
  - Spiral- oder Zickzack-Taschen nach Kostenvergleich
  - Wandschlichtgänge
- **Kontur:** Bogen-Anfahrt, Rampe, Haltestege, optional adaptives
  Profilieren. Auch innen an Fenstern, Ausschnitten und Taschenrändern.
- **Bohren:**
  - Tieflochbohren mit Ausspanen (Rückzug über die Bohrung); auf Wunsch als
    Bohrzyklus G81/G83 im Programm
  - Helixbohren mit einem Fräser, wenn kein passender Bohrer da ist
  - Sacklöcher mit flachem Boden: nach dem Bohren die Bohrerspitze mit einem
    Schaftfräser plan gefräst
- **Zentrieren:** mit dem Zentrierbohrer auf Zapfenlänge plus 0,5 mm Kegel, ohne
  Zapfen so tief, bis der Kegel so breit ist wie die Bohrung, oder bis zur
  eingestellten Tiefe, als G81. Als eigene Operation auf markierte Bohrungen,
  oder mit „Vor dem Bohren zentrieren“ (Setup → Maschine) für jede Bohrung,
  die mit einem Bohrer gebohrt wird – alle nacheinander vor dem Bohren.
  Ausgefräste Bohrungen bekommen keine Zentrierung.
- **Reiben:** mit einer Reibahle in die vorgebohrte Bohrung, mit Vorschub
  hinein und heraus. Fehlt ein Bohrer im Bohrungsmaß, aber eine Reibahle ist
  da, bohrt der Planer mit Reibzugabe vor und reibt danach.
- **Gewindefräsen:** innen und außen, helikal mit tangentialem An- und
  Abfahren, mehrere radiale Zustellungen und ein Leerschnitt.
- **Gewindebohren:** mit einem Gewindebohrer ins gebohrte Kernloch, Vorschub
  = Drehzahl × Steigung. Mit Spindelgeber als `G33.1`, sonst im
  Ausgleichsfutter (G1, M4, G1); das wird im Maschinenprofil eingestellt.
  Nennt die STEP-Datei das Gewinde und ist ein passender Gewindebohrer da,
  bohrt der Planer das Kernloch und danach das Gewinde. Bei Linksgewinde
  bohrt er nur das Kernloch und weist auf Gewindefräsen hin.
- **Fasen:** geschlossene und offene Kantenzüge, außen und an Öffnungen.
- **Gravieren:**
  - auf der Mittellinie der Schrift, mit Pendelrampe je Lage
  - mit Schaftfräser, Kegelfräser oder Gravierstichel
  - passt kein Werkzeug genau, wird das nächstbeste Spitzwerkzeug genommen,
    mit dem Hinweis, dass die Gravur nur annähernd wird
- **V-Carving:**
  - mit einem Kegelfräser oder Gravierstichel (Spitzenwinkel bis 150°) auf
    der Mittellinie, so tief, wie die Strichbreite es verlangt
  - breite Stellen werden bis zur Feature-Tiefe in Lagen flach ausgeräumt
- **Werkzeug passt nicht:** Ist beim Gravieren, V-Carving, bei Taschen oder
  Nuten von Hand ein unpassendes Werkzeug gewählt, fragt das Programm vor dem
  Berechnen, ob die Bahn trotzdem entstehen soll, und nennt die Breite, die
  es schneidet. Die Prüfung gegen das fertige Teil lässt dann nur diesen
  Schnitt zu.
- **Zeichnung auflegen** (FORMEN → **Auflegen**, oder **Vorlage** gleich zum
  Gravieren): Umrisse aus einer DXF- oder SVG-Datei kommen auf das geladene
  Teil. In der Draufsicht schiebst du sie mit der Maus oder gibst Lage,
  Breite, Drehung und Spiegelung ein. Daraus wird:
  - **Gravieren:** eine Gravur auf der Oberseite, entweder den gezeichneten
    Linien nach oder als Flächen für Schrift (V-Carving, Strichmitte). Die
    Tiefe änderst du später in der Operation unter **Höhen → Tiefe**. Auf
    einem Rohr oder einer Welle wird die Zeichnung um den Mantel gewickelt und
    auf der 4. Achse graviert (Haken „Um den Mantel wickeln“). Ein Klick in
    der 3D-Ansicht markiert die Gravur: Dann verschiebst du sie mit der Maus
    und änderst am Rahmen ihre Größe. Flach aufgelegt wird nur graviert, was
    auf dem Teil liegt.
  - **Tasche fräsen:** Taschen mit eigener Tiefe im Teil
  - **Durchbruch:** Öffnungen ganz durch das Teil, auch per Plasma
  - **Ausschneiden:** Die Zeichnung wird das Teil, das geladene Teil seine
    Platte, zum Fräsen oder für den Plasmaschneider
  - Außer beim Gravieren entsteht neben dem Modell eine neue STEP-Datei
    (`…_zeichnung1.step`); die alte bleibt, wie sie ist.
  - der Automatikplan graviert Flächen mit V-Carving, wenn ein Spitzwerkzeug da
    ist, sonst wie eine Gravur
  - SVG: nur gefüllte Flächen; Schrift vorher in Pfade umwandeln
- **Text auflegen** (FORMEN → **Text**): Du tippst eine oder mehrere Zeilen und
  wählst eine TrueType- oder OpenType-Schrift des Computers; eine ist
  eingebaut. Zur Wahl stehen nur Schriften, die alle Zeichen des Textes haben,
  jeder Name steht in seiner eigenen Schrift da. Schrifthöhe, Buchstaben- und
  Zeilenabstand und Ausrichtung sind einstellbar. Danach wird der Text wie eine
  Zeichnung aufgelegt: graviert, mit V-Carving, als Tasche, als Durchbruch,
  ausgeschnitten oder um eine Welle gewickelt. Buchstaben, die sich
  überlappen, werden ein Umriss. Fehlende Zeichen nennt das Fenster
  - **Einlinien-Schriften:** 17 Schriftfamilien zum Gravieren sind eingebaut,
    alle mit Umlauten. Ihre Buchstaben sind Linien statt Umrisse: Der Fräser
    fährt jeden Strich einmal ab
  - **Eigene Schriften:** Die Schriftauswahl öffnet einen Ordner des
    Programms. TTF, OTF und Einlinien-Schriften als SVG, die du dorthin
    kopierst, erscheinen sofort, ohne Installation im System
- **3D-Schruppen:** räumt in Ebenen, adaptiv wie das Räumen, mit zwei
  Kacheln: „3D Feature“ nur über den markierten Features (rundum einen
  Werkzeugradius größer), „3D Teil“ ohne Auswahl das ganze Rohteil um das
  Bauteil bis zu dessen tiefstem Punkt. Bereich und größte Tiefe lassen sich
  im Operationsfenster ändern. Je Ebene bleibt die Silhouette des Teils
  darüber plus Aufmaß (0,5 mm) als Insel stehen; von oben offene Taschen
  darin werden mit Helix von innen mitgeräumt.
- **Stufenfräsen:** eine schräge Planfläche auf einer Maschine, die nicht
  schwenken kann, in waagerechten Stufen mit senkrechter Spindel. Die
  Stufenhöhe ist die Zustellung (Standard 1 mm), die Stufen reichen bis an
  die Fläche (Aufmaß wählbar, Standard 0); dazwischen bleibt eine Treppe
  stehen. Eigene Kachel „Stufen“; Planfräsen, Stock-Räumen und Adaptiv
  werden auf so einer Fläche, auch im Auto-Plan, von selbst zu Stufenfräsen.
- **3D-Schlichten:** Z-Ebenen in steilen und parallele Bahnen in flachen
  Bereichen; Zustellung auch aus der Rauhtiefe. Mit Kugel-, Torus- oder
  Schaftfräser. Nach einem 3D-Schruppen fährt es über dem Material ein, das
  das Schruppen stehen gelassen hat. Hat das Schruppen in einer engen Mulde
  mehr stehen lassen, als ein Durchgang nehmen darf, fährt es stattdessen
  parallele Zeilen in Lagen.
- **3D-Restschlichten:** ein kleinerer Kugelfräser fährt nur dort, wo der
  große Material stehen ließ, zum Beispiel in Innenecken und engen Mulden.
  Auto-Plan und Kachel „3D-Schlichten“ ergänzen es bei Freiformflächen und
  Reliefs, wenn es sich lohnt. Von Hand gehen auch Gravierstichel und
  Kegelfräser.
- **Ecken nacharbeiten:** nach einer Tasche oder Kontur mit einem großen Fräser
  fährt ein kleinerer Schaftfräser nur in die Innenecken, die der große nicht
  erreicht hat, über die Kachel „Ecken“ oder gleich im Auto-Plan.
- **Kehlen nachfahren (Pencil):** fährt nach dem Schlichten einmal entlang der
  Innenkanten, an denen der Fräser auf zwei Seiten zugleich anliegt, zum
  Beispiel am Fuß einer Wand oder im Grund einer engen Rille. Auf
  Freiformflächen und Reliefs, über die Kachel „Kehlen“; der Auto-Plan
  ergänzt es, wenn es sich lohnt. Steht dort noch Material, geht es in Lagen
  hinunter.
- **Reliefs:** geschruppt wird in Ebenen, geschlichtet in parallelen Zeilen
  mit einem Kugelfräser, hin und her ohne unnötiges Abheben; zuletzt fährt er
  um den Umriss. Die Richtung der Zeilen ist wählbar, auf Wunsch folgt ein
  zweiter Durchgang quer dazu, oder an steilen Flanken kommen Zeilen
  dazwischen. Der Auto-Plan wählt die Kugel nach der Feinheit des Reliefs
  und ergänzt bei Bedarf ein Restschlichten mit einer kleineren.
- **Mantel abtragen (4-Achs-simultan):** fräst das Übermaß rund um eine Welle
  auf der 4. Achse ab, Lage für Lage bis auf den Fertigdurchmesser, bei
  abgesetzten Wellen je Absatz. Bei einem Quader fallen zuerst die Ecken, die
  letzte Lage geht rundum. Ohne Achsgrenzen läuft jede Lage, die rundum geht,
  als eine Schraubenlinie, und die Achse dreht immer in eine Richtung. Der
  Bereich an den Futterbacken bleibt stehen. Steht Rohmaterial über
  der Welle, plant der Auto-Plan es immer als Erstes; alle anderen Operationen
  beginnen dann am fertigen Mantel.
- **Profil drehfräsen (4-Achs-simultan):** für gedrehte Teile wie Baluster,
  Spindeln und Knäufe. Das Teil dreht sich, der Fräser steht radial und folgt
  dem Profil Ring für Ring: erst Schruppen in Lagen mit einem Schaftfräser
  (0,5 mm Aufmaß), dann Schlichten mit einem Kugelfräser, das nur noch das
  Material nimmt, das die Schruppbahn wirklich stehen ließ. Hat die Drehachse
  keine Grenzen, dreht sie wie an einer Drehbank immer in eine Richtung, und
  das Schlichten läuft als eine Schraubenlinie am Profil entlang; mit Grenzen
  geht jeder Ring hin und zurück. Das Profil kommt aus dem CAD-Modell; ebene
  Flächen (etwa die Vierkante eines Balusters) bleiben den anderen
  Strategien. Der Auto-Plan setzt es ein, wenn ein Teil
  auf der 4. Achse überwiegend gekrümmte Drehflächen hat, sonst über die
  Kachel „Profil“.
- **Rundum 3D (4-Achs-simultan):** für frei geformte Teile auf der 4. Achse,
  etwa eine Figur aus einer STL oder ein Stab mit V-Gravur. Das Programm
  bildet das Netz (oder die Dreiecke eines STEP-Modells) um die Drehachse ab;
  der Fräser steht radial und folgt der Form rundum. Erst Schruppen in
  radialen Ebenen mit einem Schaft- oder Torusfräser (0,5 mm Aufmaß), dann
  Schlichten mit einem Kugelfräser, Ringe so dicht, dass rund 0,02 mm Kamm
  stehen bleibt. Ohne Achsgrenzen läuft jede Ebene als eine Schraubenlinie
  mit einem vollen Ring an beiden Enden; mit Grenzen (mindestens 360°) geht
  jeder Ring hin und zurück. Vor Futter und Backen hebt die Bahn den Fräser so
  weit an, dass der Halter frei bleibt, und sagt, wie viel dort stehen
  bleibt. Nach dem Import bietet das Programm für ein langes, etwa so dickes wie breites Netz das
  Einspannen auf der 4. Achse an; der Auto-Plan fräst ein eingespanntes Netz
  dann rundum statt von oben, sonst über die Kachel „Rundum“.
- **Rohrende fräsen (4-Achs-simultan):** trennt das freie Ende eines runden
  Rohrs auf der 4. Achse ab, gerade, auf Gehrung oder geformt. Das Rohr dreht
  sich, der Schaftfräser folgt der Kante in mehreren Tiefen, bis das Reststück
  ab ist. Der Fräser steht immer zur Rohrmitte: Wo das Ende schräg durch die
  Wand läuft, bleibt etwas stehen, und das Programm sagt, wie viel. Kürzer als
  gezeichnet wird das Rohr nirgends. Das Rohteil muss über das Ende
  hinausstehen. Der Auto-Plan nimmt es für geformte Enden, ein gerades Ende
  geht über die Kachel „Rohrende“.
- **Abwickeln (4-Achs-simultan):** Nuten, Taschen und Ringnuten auf dem Mantel
  einer Welle. Die Drehachse dreht beim Schneiden mit, der Schaftfräser steht
  immer senkrecht auf dem Mantel. Lage für Lage mit Pendelrampe, innerhalb der
  Grenzen der Drehachse; bei einem Quader als Rohteil nur dort, wo noch
  Material steht. Der Auto-Plan setzt das Abwickeln ein, sobald die Welle auf
  der 4. Achse gespannt ist.
- **Gravieren abgewickelt (4-Achs-simultan):** fährt einmal die Mittellinie der
  Schrift im Mantel einer Welle ab, in der Tiefe, die du einstellst; breite
  Stellen werden nicht ausgeräumt. Mit Fasenfräser, Gravierstichel, Schaft-
  oder Kugelfräser. Nur von Hand; der Auto-Plan bleibt beim Abwickeln und beim
  V-Carving abgewickelt.
- **Bahnen berechnen** läuft im Hintergrund mit Fortschrittsanzeige.

### Prüfungen

- **Machbarkeit** je Operation: Werkzeug passt, Länge reicht, Werkstoff,
  Leistung.
- **Feste Regeln auf jeder Bahn:**
  - nicht tiefer als die Zustellung schneiden, nicht ins Material tauchen
  - nicht tiefer unter stehendem Material, als das Werkzeug reicht
  - Bauteilverletzung auf einem Strahlenraster von etwa 0,5 mm
- **Kollision:** Schneide, Hals, Schaft, Halter und Spindelnase gegen Tisch,
  Spannmittel, Rohteil, Bauteil, Restmaterial und Arbeitsraum.
  - Treffer lassen sich der Reihe nach anspringen.
  - Bericht als `.txt` oder `.csv`.
  - Notiz: Spannmittel und Futter werden als die angezeigten Körper geprüft
    (Dreiecksnetz, Abtastung 0,5 mm), die Futterbacken auf den Spann-Ø des
    Teils geöffnet. Es gilt ein Sicherheitszuschlag aus Netzabweichung und
    Abtastlücke, beim Futter rund 0,5 mm, bei Quaderbacken rund 0,3 mm: Ein
    Werkzeug, das näher kommt, gilt schon als Kollision. Zugänglichkeit und
    sichere Höhen rechnen weiterhin mit den Hüllquadern (sichere Seite).
- **Restmaterial:** mitlaufend für jede Bewegung (Höhenfeld, 3D-Voxel,
  Z-Dexel).
- **Eingriffswinkel** als Warnung.
- **Verworfene Taschenbahn:** Verwirft die Eingriffsprüfung die Bahn einer
  Tasche (Eintauchen, Helix, Zustellung), rechnet die Bahnerzeugung sie mit dem
  nächstkleineren passenden Fräser und dessen Schnittwerten neu, bis zu dreimal.
  Die Operation nennt den Wechsel und den Grund.
- **Körper, die sich berühren:** Jeder Körper wird für sich geplant. Läuft
  eine Bahn deshalb in den Nachbarkörper, etwa bei einer Bodenplatte im
  Rahmen, wird sie verworfen. Die Meldung nennt beide Körper und rät, sie im
  CAD zu einem Körper zu vereinigen.
- **Exportsperre:** Geschrieben wird nur bei uneingeschränkter Freigabe. Die
  geschriebene Datei wird zurückgelesen und mit den Bahnen verglichen.
- **Bestätigungen:** Werkzeugeinbau und Spannung bestätigt der Nutzer; das
  Datum steht im NC-Programm.

### Simulation

- Abspielen mit Materialabtrag, schrittweise vor und zurück.
- Sprung zu Programmhalt, Werkzeugwechsel oder zur vorigen bzw. nächsten
  Operation.
- Werkzeug und Halter maßstäblich.
- Farbige Anzeige von Vorschub, Fortschritt und Kollisionszonen.
- Restmaterial grob oder fein. Wie fein es beim Abspielen gezeigt wird, stellst
  du in der Abspielleiste über das Zahnrad ein (grob, mittel, fein);
  angehalten ist es immer fein.
- **Oberfläche messen:** zeigt nach dem 3D-Schlichten in Zahlen, wie viel
  Material noch über dem Modell steht (Anteile bis 0,05, 0,1, 0,2 und 0,5 mm,
  größter Rest mit Ort, zu tief gefräste Fläche), daneben die Messung davor.
- **Stäbe auf der Drehachse:** Solange nur 4-Achs-simultan gefräst wurde,
  zeigt die Simulation das Restmaterial rundum gleich fein (0,1 mm, grob
  0,2 mm; große Teile gröber). Auch die Soll/Ist-Farben sind dann quer zur
  Achse gerechnet.
- **3+1-Ansicht:** Das Teil steht in der Lage der Drehachse, die Spindel
  bleibt senkrecht. Beim Abwickeln dreht das Teil beim Abspielen mit.
- **Drehachse von Hand:**
  - Klick aufs Futter dreht +90°, Shift+Klick −90°
  - Ziehen dreht im 5°-Raster, Doppelklick zurück auf 0°
  - Die Ansicht dreht automatisch mit der gewählten Operation, Aufspannung
    oder dem gewählten Feature mit.

### NC-Export (LinuxCNC und andere Steuerungen)

- Einzelne Bahn in Welt- oder Werkstückkoordinaten, das ganze Programm oder
  eine Aufspannung.
- **Dateiendung bei LinuxCNC und Probe Basic:** Die Datei muss auf `.ngc`
  enden (wird so vorgeschlagen). `.nc` öffnet Probe Basic nicht; andere
  Endungen gehen nur, wenn sie in der INI-Datei der Maschine unter `[FILTER]`
  als `PROGRAM_EXTENSION` eingetragen sind. Für die anderen Steuerungen wird
  `.nc` vorgeschlagen.
- **Programmaufbau:**
  - erste Zeile: Name der geladenen Datei (DXF/STL, nicht die daraus
    erzeugte STEP-Datei) und Exportdatum
  - G21, G90, G17, G64
  - Verweilzeit nach dem Spindelstart, sicherer erster Anfahrweg
  - zwischen den Operationen Spindel und Kühlung aus, Rückzug mit G53
- **Werkzeugwechsel:** manuell mit M0 und Meldung, oder `T… M6` mit
  `G43 H…`. `G43` ist abschaltbar, wenn das M6 der Steuerung (Remap) die
  Werkzeuglänge selbst setzt. Statt `M6` lässt sich ein eigener M-Code
  schreiben (Setup → M6 Werkzeugwechsel → Befehl, z. B. `T5 M106`); geprüft
  wird mit M6, beim Rücklesen gilt der eigene Code als Werkzeugwechsel.
  Folgt ein Abschnitt mit demselben Werkzeug direkt auf den vorigen, kommt
  kein neuer Wechsel (kein `T… M6`, kein Halt), nur ein Kommentar.
- **3+1:** `G0 A…` mit Lösen und Klemmen. Die Achse dreht nur bei stehender
  Spindel und zurückgezogenem Werkzeug. Eine Achse ohne eingetragene
  Grenzen gilt als endlos und dreht auf dem kürzesten Weg in die nächste Lage.
- **4-Achs-simultan:** `G1 X… Y… Z… A…` mit gelöster Achse und Vorschub in
  inverser Zeit (`G93`), nur als NC-Programm, nicht als Einzelbahn.
- **Kreisbögen** (im Maschinenprofil einschaltbar): Kreise, Helices und runde
  Konturen gehen als `G2`/`G3` mit `I J` ins Programm, höchstens 0,007 mm
  neben der geprüften Bahn. Das Programm wird damit deutlich kürzer.
- **Programme in Zoll** (Setup → Maschine und Achsen → Einheit im
  NC-Programm): Fräsprogramme werden in `G20` geschrieben, Wege mit
  5 Nachkommastellen, Vorschub in Zoll/min. Planung und Prüfung bleiben in
  Millimetern; das Zoll-Programm wird zurückgelesen und mit dem
  geprüften verglichen.
- **Postprozessoren als JavaScript** (Setup → Maschine und Achsen →
  Steuerung, für Plasma Setup → Plasma → Steuerung): Jede Steuerung ist eine
  Datei im Ordner `posts` des Datenordners. Mitgeliefert werden
  `linuxcnc.js`, `fanuc.js`, `haas.js`, `heidenhain.js`, `grbl.js` (Grbl 1.1), `grblhal.js`,
  `fluidnc.js`, `mach3.js`, `mach4.js`, `uccnc.js` (UCCNC, etwa Stepcraft)
  und `qtplasmac.js`; eigene Dateien
  erscheinen in der Auswahl, ohne dass das Programm neu gebaut wird.
  - `fanuc.js` schreibt `%`, eine Programmnummer `O1000`, jede Koordinate
    und jeden Vorschub mit Dezimalpunkt (geprüft, denn ohne ihn liest Fanuc
    unter Umständen Tausendstel), Kommentare in Großbuchstaben,
    Gewindebohren starr als `M29 S…` mit `G98 G84 … R… F…`, Verweilen als
    `G4 X…` und kein Überschleifwort. Drehachse ja; 4-Achs-simultan und
    der Ausgleichsfutter-Gewindebohrer werden abgelehnt.
    Steht Parameter 1401 Bit 1 auf 0, fährt eine Fanuc `G0` nicht
    geradlinig: Schräge Eilgänge unterhalb der sicheren Höhe stehen deshalb
    als `G1 F5000` im Programm (Einstellung: `G0`, wenn das Bit auf 1
    steht). Die übrigen Einstellungen (Setup → Maschine, unter der
    Steuerung) sind anfangs aus: Satznummern, 3 oder 4 Nachkommastellen,
    Werkzeugliste, `M1`, vorgewähltes Werkzeug, ausblendbare Sätze `/`,
    `G53` oder `G28`, Endposition, Bahnsteuerung `G05.1 Q1` oder `G08 P1`,
    Bögen mit `R`, Gewinde mit `G95`.
  - `haas.js` (Haas-Fräsmaschinen, klassische Steuerung und neuere) schreibt
    eine fünfstellige Programmnummer, Verweilzeiten in Millisekunden, starres
    Gewindebohren als `G84` ohne `M29` und 4-Achs-simultan mit `G93`. Eine
    Haas fährt `G0` nicht unbedingt geradlinig: schräge Eilgänge stehen als
    `G1 F5000` im Programm. Einstellungen (Setup → Maschine, unter der
    Steuerung): Programm- und Satznummern, Werkzeugliste, `M1`, vorgewähltes
    Werkzeug, ausblendbare Sätze `/`, `G53` oder `G28`, Endposition, `G187`,
    Späneförderer, Kühlung (`M8`, `M88`, `M83`, `M73`), Bögen mit `R`, Gewinde
    mit `G95`. Nicht dabei: Messtaster, Werkzeugvermessung, 5 Achsen. Ein neues
    Programm zuerst in der Luft fahren.
  - `heidenhain.js` (iTNC 530, TNC 320/620/640, TNC 7) schreibt Klartext
    (`.h`) statt G-Code: `TOOL CALL`, `L … FMAX`, Kreise als `CC`/`C`,
    Schraubenlinien als `CP IPA`, Bohren als Zyklus 200, Gewindebohren als
    Zyklus 207, Rückzug mit `M91`. G54 bis G59 sind die Zeilen 1 bis 6 der
    Preset-Tabelle (Zyklus 247). Nötig ist Werkzeugwechsel M6 mit `G43 H…`,
    denn `TOOL CALL` nimmt die Länge immer aus der Werkzeugtabelle. Nur in
    Millimetern und dreiachsig; Drehachse, 4-Achs-simultan und
    Ausgleichsfutter werden abgelehnt. Einstellungen: Hinweise,
    Werkzeugliste, `M1`, `TOOL DEF`, Bahntoleranz mit Zyklus 32. Ein neues
    Programm zuerst in der Luft fahren.
  - Ein Skript kann eigene Einstellungen nennen (`properties`, gelesen mit
    `property(id)`); sie stehen dort und bleiben im Maschinenprofil.
  - `uccnc.js` schreibt `G4 P` in Millisekunden (Voreinstellung von UCCNC),
    ein schlichtes `G64`, keine o-Wörter, kein `(MSG, …)` und kein `G91.1`
    und jedes modale Wort in eine eigene Zeile, `T` getrennt von `M6`.
    Gewindebohren starr (`G33.1`, Spindelgeber) und im Ausgleichsfutter,
    Drehachse und 4-Achs-simultan bleiben, wie sie sind.
  - Das Programm baut und prüft das NC-Programm zuerst in seiner eigenen
    Form (LinuxCNC-Wörter). Das Skript bekommt es als Folge von Ereignissen
    (`onRapid`, `onToolChange`, `onDrill`, …) und schreibt daraus das
    Programm seiner Steuerung. `linuxcnc.js` listet alle Ereignisse.
  - Die Ausgabe wird zurückgelesen und muss genau dasselbe tun wie das
    geprüfte Programm: jede Bewegung, jeder Zyklus, jede Verweilzeit und
    jeder Halt, im selben Nullpunkt, mit demselben Werkzeug, derselben
    Spindel, Kühlung und demselben Vorschub. Sonst wird der Export
    gesperrt. Ein Skript darf auf 3 Nachkommastellen runden (0,0005 mm) und
    Vorschübe ganzzahlig schreiben.
  - Jedes Skript nennt, was seine Steuerung kann (`capabilities`). Was sie
    nicht kann, wird vorher abgeschaltet (Bohrzyklen, Kreisbögen) oder mit
    Grund gesperrt (M6, G43, Gewindebohren, Drehachse, 4-Achs-simultan).
  - Die Skripte laufen in einer eingebauten JavaScript-Engine ohne Zugriff
    auf Dateien oder Netz, mit Zeitgrenze.
  - Grbl 1.1 und FluidNC: Werkzeugwechsel von Hand (M0), Bohrungen als
    G0/G1, höchstens 79 Zeichen je Zeile. grblHAL: `T… M6` ohne `G43`,
    Bohrzyklen G81/G83. Mach3 und Mach4: `T… M6` mit `G43 H…`, Bohrzyklen,
    Drehachse positioniert, `G64` ohne Toleranz. Gewindebohren
    geht mit LinuxCNC, Fanuc, Haas, Heidenhain und UCCNC, 4-Achs-simultan mit LinuxCNC,
    Haas und UCCNC.
  - Fehlt das gewählte Skript im Datenordner, gibt es keinen Export, bis die
    App-Daten geladen sind (siehe [Daten](#daten)).

### Plasmaschneiden

- **Prozess wählen:** Die Karte links neben dem Ribbon zeigt den aktiven
  Prozess. Ein Klick klappt **Fräsen** und **Plasma** darunter auf. Mit
  Plasma zeigt das Ribbon nur die Befehle für den Plasmaschneider.
- **Schneidtabelle** (Setup → Plasma): je Material Dicke, Schnittspalt,
  Vorschub, Einstechhöhe, Einstechzeit, Schnitthöhe und Strom. Geplant wird
  mit der markierten Zeile. Passt deren Dicke nicht zum Teil, warnt das
  Programm beim Verschachteln und beim Planen, ebenso wenn die Tafel für einen
  anderen Schnittspalt verschachtelt wurde. Bahnen und Programm gibt es dann
  erst, wenn das behoben ist. Nach einer Änderung an der Zeile sind die Bahnen
  veraltet und werden neu berechnet (**Bahnen**).
- **Plattenplanung:** Ein Querschnitt in halber Plattenhöhe liefert die
  Außenkonturen und Löcher.
  - Die Bahn wird um den halben Schnittspalt versetzt, sodass das Teil maßhaltig
    bleibt.
  - Anfahrbogen vom Einstich im Abfall, Wegfahrbogen an Außenkonturen und
    eckigen Löchern.
  - Löcher werden vor der Außenkontur geschnitten.
  - Kleine runde Löcher werden langsamer und ohne Höhenregelung geschnitten,
    mit Überbrennen am Kreisende.
  - Löcher, die kleiner als der Schnittspalt sind, werden nicht geschnitten;
    das Programm weist darauf hin.
- **Vervielfältigen:** Eine Anzahl gleicher Teile wird möglichst quadratisch
  auf einer Tafel angeordnet. Die Tafel bekommt die Größe des Blocks, und die
  Kopien werden in der Ansicht dort gezeigt, wo sie geschnitten werden.
  - **Mit Steg:** Zwischen den Teilen bleibt ein einstellbarer Steg; jedes
    Teil wird für sich geschnitten.
  - **Gemeinsamer Schnitt** (Teile mit geraden Kanten an allen vier Seiten,
    Ecken auch rund oder gefast): Nachbarn liegen einen Schnittspalt
    auseinander und teilen sich ihre geraden Kanten; das spart Schnittweg und
    Einstiche. Rechtecke: erst die Löcher, dann die Trennlinien, zuletzt der
    Rahmen. Andere Teile werden nach den Löchern Teil für Teil umfahren, jede
    gemeinsame Kante nur einmal; die weiteren Stücke beginnen im schon
    geschnittenen Spalt, die Restecken zwischen den Teilen fallen heraus.
- **Teile verschachteln** (Planen → **Tafeln**): Verschiedene Teile aus
  STEP- und DXF-Dateien, je mit Stückzahl, werden nach ihrer Kontur auf Tafeln
  angeordnet.
  - **Optimal verschachteln** probiert bis zu 30 Sekunden lang viele
    Anordnungen durch und behält die beste.
  - **Gemeinsame Schnitte:** Gerade Kanten liegen einen Schnittspalt
    auseinander und werden nur einmal geschnitten, erst die Trennlinien, zuletzt
    der Rahmen um die Gruppe.
  - Tafelgröße, Randabstand und Drehung sind einstellbar; kleine Teile
    kommen auch in große Ausschnitte und werden dann zuerst geschnitten.
  - Was nicht auf eine Tafel passt, kommt auf die nächste. Jede Tafel wird
    einzeln geladen und bekommt ihr eigenes Programm.
- **Langsamer schneiden** (Setup → Plasma), je Material: an Ecken, in engen
  Bögen und am Schnittende, mit abgeschalteter Höhenregelung. Ab Werk aus.
- **Rohre:** Ein rundes, Vierkant- oder Rechteckrohr wird ins Futter der
  Drehachse gespannt.
  - **Rundes Rohr:** Die Ausschnitte werden abgewickelt; das Rohr dreht beim
    Schneiden unter dem Brenner, der immer senkrecht darüber steht.
  - **Ablängen:** Ist das Rohteil länger als das Teil, wird jedes Ende, über
    das es hinausreicht, nach den Ausschnitten einmal rundum abgetrennt, auch
    ein schräges Ende (Gehrung). Zuerst das freie Ende, zuletzt das am Futter;
    danach fällt das Teil. Die Drehachse muss dafür eine volle Umdrehung am
    Stück fahren können.
    - Rundes Rohr: auch geformte Enden.
    - Vierkant- und Rechteckrohr: ebene Enden, nur im Tube-Modus. An den
      Ecken dreht A, während der Brenner in Y und Z folgt und senkrecht über
      der Oberfläche bleibt.
  - **Vierkant- und Rechteckrohr:** Jede ebene Seite wird nach oben gedreht,
    dann werden ihre Ausschnitte wie Löcher einer Platte geschnitten.
  - Liegt ein Ausschnitt zu nah an den Backen, nennt das Programm die passende
    Einspannlänge. Ein Teil im Futter, das kein Rohr ist, wird abgelehnt.
- **Einzelne Konturen:** Jede Kontur ist eine eigene Operation und lässt sich
  abschalten. Sind Flächen oder Features markiert, wird nur dafür geplant.
- **Brenner statt Spindel:** Der Brenner wird mit Düse auf Schnitthöhe
  gezeichnet, der Lichtbogen ist das Werkzeug. Ø und Länge des Brenners
  stehen im Setup.
- **Prüfung:** Mit Plasma gibt es keinen Maschinentisch, weder in der Ansicht
  noch in den Prüfungen. Der Lichtbogen darf 0,2 mm durch die Platte gehen.
- **Programm für QtPlasmaC:**
  - Platten ohne Z; die Höhe regelt QtPlasmaC
  - Material als Kommentar im Programmkopf (Einstechhöhe, Einstechzeit,
    Schnitthöhe, Vorschub, Schnittspalt, Strom)
  - `M3 $0 S1` / `M5 $0` je Schnitt
  - kleine Löcher und langsame Stellen mit verringerter Geschwindigkeit
    (`M67 E3`) und abgeschalteter Höhenregelung (`M62 P2`)
  - Rohre im Tube-Modus (`#<tube-cut>=1`): Das Programm tastet jeden Einstich
    mit `G38.2` an und fährt alle Höhen selbst. Dafür braucht es LinuxCNC ab
    2.10 (Entwicklungsversion) und `plasmac.probe-out` an
    `motion.probe-input`. Für LinuxCNC 2.9 lässt sich unter Setup → Plasma ein
    Programm ohne Z wählen. Den ersten Lauf ohne Lichtbogen fahren.

### Projekt und Bedienung

- **Projekt** speichern und laden (`.camproj`): Plan, Bahnen, Werkzeuge,
  Rohteil, Werkstoff und Ansicht. Die STEP-Datei wird in der gespeicherten
  Lage neu eingelesen; hat sie sich geändert, fragt das Programm nach.
- **Modell neu laden:** Nach einer Änderung im CAD gehen die Operationen auf
  das neue Teil über; ein Fenster nennt, was geändert, verschoben, entfallen
  und neu ist. Die Bahnen werden danach neu berechnet. Schickt das CAD
  dieselbe Datei noch einmal (`cam-develop teil.step`), fragt das
  schon offene Fenster, ob es neu laden soll. Bei einer anderen Datei fragt
  es, ob sie ein geänderter Stand ist oder ein eigenes Fenster bekommt. Wie
  du das im CAD einrichtest, steht in der
  [Anleitung](docs/ANLEITUNG.md#das-teil-direkt-aus-dem-cad-schicken).
- **Setup-Fenster** mit Maschine (darin die Steuerung, für die das
  NC-Programm geschrieben wird), Achsen, Arbeitsraum, Sicherheit,
  Spannmitteln, Nullpunkt, Anzeige und Prüfungen. Jeder Parameter erklärt
  sich im Tooltip über seiner Beschriftung.
  - **Setups unter eigenem Namen:** Im Kopf des Fensters speichert
    „Speichern unter…“ die Einstellungen des Fensters (Maschine mit Achsen,
    Steuerung, Verfahrgrenzen und Plasma, Standardhalter, Sicherheit,
    Import, Ansicht, Raster) als `setups/<Name>.json` im Datenordner.
    „Laden“ übernimmt ein gespeichertes Setup, „Löschen“ fragt nach. Nicht
    dabei ist, was zum Teil oder Projekt gehört (Opferplatte,
    Spannbestätigung, WCS-Nullpunkt), sowie Sprache und Update-Suche.
- **Rückgängig und Wiederherstellen** (Strg+Z, Strg+Y) für den Plan:
  Operationen anlegen, ändern, verschieben, abschalten und löschen,
  Auto-Plan, Features und Aufspannungen, bis zu 50 Schritte. Entfernte
  Bahnen kommen mit zurück, wenn ihre Eingaben wieder genau stimmen; sonst
  ist die Operation veraltet. Aufgehoben werden bis zu 500 MB entfernter
  Bahnen, die ältesten fallen zuerst heraus. Auch Rohteil, Opferplatte,
  Spannbacken, Nullpunkt, Werkstoff und das Verschieben des Teils auf dem
  Tisch gehen zurück; eine bestätigte Spannung ist danach neu zu bestätigen.
  Nach einer Änderung an Maschine, Futter oder Aufspannlage gehen ältere
  Schritte nicht mehr zurück.
- **Befehlssuche** (S oder Strg+K): Nicht verfügbare Befehle bleiben grau in
  der Liste, mit Begründung.
- **Browser:** Mehrfachauswahl von Operationen mit Strg/Shift; Aktivieren,
  Deaktivieren, Duplizieren (dieselbe Bearbeitung noch einmal, zum Beispiel
  mit einem feineren Werkzeug) und Löschen per Rechtsklick. Er zeigt die geschätzte Laufzeit
  jeder Operation und der Aufspannung und wechselt nach dem Erzeugen der
  Bahnen in den Tab „Setup“. Im Tab „Modell“ löscht ein Rechtsklick ein
  Feature samt seinen Operationen und Bahnen; aufgelegte Texte und Zeichnungen
  öffnet er mit **Bearbeiten…** wieder in ihrem Fenster. Doppelklick oder
  Rechtsklick auf das Rohteil öffnet dessen Fenster mit den jetzigen Werten.
- **Eine einzelne Bahn rechnen:** Rechtsklick auf eine Operation → **Bahnen
  erzeugen** rechnet nur diese Operation. Bahnen danach bleiben stehen,
  solange sie noch passen, sonst werden sie als veraltet markiert. Nach dem
  Laden eines Projekts oder einer Änderung davor rechnet es die Operationen
  davor einmal mit.
- **Sprachen:** Deutsch und Englisch, umschaltbar unter Setup → Sprache oder
  mit `CAM_DEVELOP_LANG=en`. Die Texte stehen in `lang/de.toml` und
  `lang/en.toml` und sind ins Programm eingebaut. Dateien im Ordner `lang`
  des Datenordners ändern sie ohne Neubau: `de.toml` bzw. `en.toml` ersetzt
  die Texte, die sie enthält, eine Datei mit neuem Code (z. B. `fr.toml`)
  ist eine weitere Sprache, fehlende Texte auf Englisch. Gelesen werden sie
  beim Start und bei jedem Sprachwechsel; Setup → Sprache zeigt, was jede
  Datei beigetragen hat, und speichert die eingebauten Dateien als Vorlage.
- **Schrift der Oberfläche:** wie in den Programmen des Systems: Segoe UI unter
  Windows, Noto Sans unter Linux. Fehlt sie (und unter macOS), gilt die
  eingebaute Schrift.
- **Dezimaltrennzeichen:** Zahlenfelder nehmen Komma oder Punkt (`12,5` oder
  `12.5`), getippt oder eingefügt; angezeigt wird der Punkt.
- **Maßeinheit:** Millimeter oder Zoll (Setup → Sprache → Maßeinheit). Felder
  und Texte zeigen und nehmen Längen in Zoll, Vorschübe in in/min und
  Schnittgeschwindigkeiten in ft/min; intern rechnet das Programm weiter in
  Millimetern, Projekte, Werkzeuge und Setups bleiben also gleich. Selbst
  vergebene Namen (ein Material „S235 3 mm“, Werkzeugnamen) und Gewindenamen
  (M8) bleiben, wie sie sind. Das NC-Programm hat seine eigene Einheit im
  Maschinenprofil.
- Einstellungen wie Einspannlänge und Fensteraufteilung bleiben über einen
  Neustart erhalten.
- **Updates:** Hilfe → „Nach Updates suchen…“ fragt die Releases auf GitHub
  ab. Als AppImage gestartet lädt das Programm die neue Version, prüft ihre
  SHA-256 und ersetzt sich selbst; sonst verweist es auf die Release-Seite.
  Die Suche beim Start ist unter Setup → Updates einschaltbar (aus
  Werkseinstellung: ohne Auftrag nimmt das Programm keinen Kontakt nach außen
  auf). Das AppImage trägt außerdem Update-Informationen für
  [AppImageUpdate](https://github.com/AppImageCommunity/AppImageUpdate).

---

## Bauen und starten

**Voraussetzungen:**

- Rust stable (Edition 2024)
- CMake ≥ 3.16 und ein C++-Compiler
- ein GPU-Treiber mit Vulkan- oder OpenGL-Unterstützung für wgpu

Open CASCADE 8.0.2 holt und baut `scripts/build-occt.sh` beim ersten Build
statisch nach `~/.cache/cam-develop/occt-V8_0_2` (dafür braucht es `git`).
Der erste Build dauert entsprechend lange.

```bash
bash scripts/build.sh                    # Release-Build → ~/.cache/cam-develop/dist/cam-develop
bash scripts/run.sh                      # starten
bash scripts/run.sh --open teil.step     # mit Datei starten
```

**Windows:** Die Skripte laufen in Git Bash mit der Rust-Toolchain
`x86_64-pc-windows-gnu`. `cargo`, `git`, MinGW-`gcc`, `cmake` und `ninja`
müssen im `PATH` liegen (zum Beispiel aus WinLibs). OCCT wird dort mit Ninja
gebaut, die Binary heißt `cam-develop.exe`, im ZIP `CAMbene.exe`. `bash scripts/build-windows-zip.sh`
packt sie als portables ZIP (`CAMbene-<version>-windows-x86_64.zip`):
entpacken und `CAMbene.exe` starten, ohne Installation und ohne MinGW.

In der Titelleiste steht die Version: Haupt- und Nebenversion aus
`Cargo.toml`, dahinter die fortlaufende Build-Nummer (z. B. `0.7.12`).
Jeder Rechner zählt selbst; `build-appimage.sh` und `build-windows-zip.sh`
gleichen die Nummer vor dem Bau mit den Releases auf GitHub ab.
`bash scripts/release.sh <notizen.md>` veröffentlicht das zuletzt gebaute
AppImage und bricht ab, wenn die Nummer nicht höher ist als alle vorhandenen
(`--check` prüft nur).
Build-Artefakte liegen immer unter `~/.cache/cam-develop/`, auch wenn der
Quellcode auf einem Netzlaufwerk liegt. Ein anderer Ort geht nur bewusst mit
`CARGO_TARGET_DIR`.

**Startoptionen** (Auswahl, alle in [`src/main.rs`](src/main.rs)):

| Option | Wirkung |
|---|---|
| `<datei>` oder `--open <datei>` | Datei beim Start öffnen |
| `--auto-plan` | nach dem Laden Rohteil, Plan und Bahnen erzeugen |
| `--self-test-import <step>` | Import ohne Oberfläche prüfen |
| `--self-test-plan <step>` | Import, Erkennung, Plan und Bahnen ohne Oberfläche |
| `--camera-view <ansicht>` | Startansicht |
| `--new-window` | mit `--open`: nicht an ein offenes Fenster geben |
| `--auto-exit-ms <n>` | nach n ms beenden |
| `--record-demo <ordner>` | Ablauf selbst durchspielen und Bilder für eine Animation schreiben (`scripts/record-demo.sh`) |

## Bedienung

**Typischer Ablauf beim Fräsen:**

1. **Projekt → STEP / DXF öffnen…** (auch für STL): Die Features werden beim
   Import erkannt.
2. **VORBEREITEN:** Rohteil, Nullpunkt, Spannmittel und Werkzeuge festlegen;
   einmalig unter Setup → Maschine und Achsen die Steuerung wählen (Standard LinuxCNC).
3. **PLANEN:** Auto-Plan oder einzelne Strategien, dann **Bahnen**.
4. **PRÜFEN:** Machbarkeit, Befunde und Kollision ansehen.
5. **SIMULATION:** Bahnen mit Materialabtrag abspielen.
6. **EXPORT:** NC-Programm schreiben, Projekt speichern.

**Typischer Ablauf beim Plasmaschneiden:**

1. Prozesskarte links neben dem Ribbon → **Plasma**.
2. **Setup → Plasma:** Schneidtabelle prüfen und das Material wählen.
3. **Projekt → STEP / DXF öffnen…**: Bei einer DXF das Blech aus der
   Schneidtabelle wählen.
4. **PLANEN:** **Vervielfältigen** (falls mehrere Teile), dann **Platte
   planen** und **Bahnen**.
5. **SIMULATION** ansehen, dann **EXPORT:** Programm für QtPlasmaC
   schreiben.

**Rohre auf der Drehachse einrichten:**

1. Die Drehachse ist in LinuxCNC eine echte Winkelachse (A, B oder C, in
   Grad), keine lineare Achse mit umgerechnetem Umfang.
2. **Setup → Maschine und Achsen:** Drehachse und Futter eintragen. Dreht sie
   verkehrt herum, hier **umgekehrt** wählen. Die Verfahrgrenzen gelten immer
   für den Winkel, den die Steuerung bekommt, auch bei umgekehrtem Drehsinn.
3. **Setup → Plasma → Rohre auf der Drehachse:** Tube-Modus für LinuxCNC ab
   2.10, sonst „Höhe durch QtPlasmaC“ (nur ein Notbehelf: Das Handbuch von
   QtPlasmaC verlangt bei einer Winkelachse Z im Programm).
4. Für den Tube-Modus in der HAL-Datei `plasmac.probe-out` mit
   `motion.probe-input` verbinden. Ist der Eingang schon belegt, etwa durch
   einen Messtaster, beide Signale mit `or2` zusammenführen.
5. Den ersten Lauf ohne Lichtbogen fahren und Antasten, Höhen und Drehrichtung
   prüfen.

**Maus im Viewport:**

| Eingabe | Wirkung |
|---|---|
| rechte Taste ziehen | Ansicht drehen |
| Rechtsklick auf ein Teil | Menü des Teils, wie im Browser (Rolle, nur dieses Teil planen, entfernen) |
| mittlere Taste ziehen | verschieben |
| Mausrad | zum Mauszeiger hin zoomen |
| Klick | Fläche/Feature wählen; Strg oder Shift erweitert die Auswahl |
| Klick auf eine Kante | Kantenzug wählen (mit Alt einzelne Kanten für Fasen); er wartet im Browser unter „Auswahl“, bis du ihn übernimmst oder eine Operation dafür planst |
| Klick auf eine aufgelegte Gravur | markieren; sie bekommt einen Rahmen mit Griffen |
| linke Taste auf der Gravur ziehen | Gravur verschieben, auch um ein Rohr herum |
| linke Taste an einem Griff ziehen | Größe ändern: an den Ecken im gleichen Verhältnis, an den Seiten nur in eine Richtung |
| linke Taste am Teil ziehen | Werkstück auf dem Tisch verschieben |
| linke Taste neben dem Teil ziehen | Rahmen aufziehen und Features markieren; Strg oder Shift erweitert die Auswahl |
| Klick / Ziehen am Futter | Drehachse drehen (siehe Simulation) |

**Tastatur** (wirkt nur, wenn kein Eingabefeld aktiv ist):

| Taste | Wirkung |
|---|---|
| S, Strg+K | Befehlssuche |
| Leertaste | Abspielen / Pause |
| Pos1 / Ende | Bahnanfang / Bahnende |
| ← / → | Segment zurück / vor |
| `[` / `]` | voriger / nächster Programmhalt |
| `,` / `.` | voriger / nächster Werkzeugwechsel |
| Strg+F | Suche im Operations- und Setup-Fenster |
| Esc | Futter ausrichten beenden |

## Daten

- **Werkzeugtabelle und Einstellungen:** `~/.config/cambene/`
- **App-Daten** im selben Ordner: `tools` (Werkzeug- und Halterbibliotheken),
  `fixtures` (Tisch, Futter und Spannbacke als STEP), `lang` (eigene Texte und
  weitere Sprachen), `posts` (Postprozessoren als JavaScript), `standard` (Werkzeuge und Halter,
  mit denen eine neue Installation beginnt; eine selbst geänderte Tabelle bleibt). Beim Start legt das Programm fehlende Ordner an und
  vergleicht sie mit `appdata/manifest.json`. Mit eingeschalteter
  Update-Suche gilt das Manifest auf GitHub, sonst das eingebaute. Fehlende
  Dateien und neuere Fassungen bietet es zum Download an; jede Datei wird
  gegen ihre SHA-256 geprüft. Ersetzt wird eine Datei nur, solange sie so ist
  wie installiert (`.installed.json`); selbst geänderte Dateien bleiben.
  **Hilfe → App-Daten laden…** macht denselben Vergleich jederzeit, immer
  gegen das Manifest auf GitHub; ist nichts zu laden, sagt es die Statuszeile.
- **Zwischenspeicher:** `~/.cache/cam-develop/`

Mit `bash scripts/userdata.sh save` bzw. `restore` lassen sich Werkzeuge und
Einstellungen über `userdata/` im Repository sichern und zurückspielen.

### Eigener Postprozessor

1. Eine mitgelieferte Datei aus `~/.config/cambene/posts` unter neuem
   Namen kopieren, zum Beispiel `grbl.js` nach `meine_fraese.js`. Mit neuem
   Namen bleibt sie bei Updates der App-Daten unberührt. `linuxcnc.js`
   beschreibt alle Ereignisse und ihre Felder, `grbl.js` zeigt Umschreiben
   und Ablehnen.
2. Oben `description` (Name in der Auswahl) und `capabilities` anpassen:
   `manualToolChange`, `m6`, `lengthOffset`, `drillCycles`, `arcs`,
   `rigidTapping`, `floatingTapping`, `rotary`, `simultaneous`,
   `decimalPoint` (jede Koordinate und jeder Vorschub mit Punkt),
   `dwellMilliseconds` (`G4 P` in Millisekunden),
   `maxLineLength` (0 = ohne Grenze) und für Plasma `plasma: true`.
3. Für jedes Ereignis eine Funktion `on…(e)` schreiben, etwa
   `onRapid(e)`, `onToolChange(e)` oder `onEnd(e)`. `e.raw` ist die Zeile
   des geprüften Programms; `writeln(e.raw)` übernimmt sie unverändert.
   Statt einzelner Funktionen geht auch `onEvent(e)` für alle (`e.type`
   nennt das Ereignis). `onOpen(program)` und `onClose(program)` laufen am
   Anfang und Ende; `program` enthält Maschine, Rückzugshöhe, Drehachse und
   die Operationen mit Werkzeug und Nullpunkt. Steht die Maschine auf Zoll
   (`program.unit` ist `"inch"` statt `"mm"`), bekommt das Skript alle Längen
   und Vorschübe schon in Zoll, auch in `e.raw`.
4. Hilfen: `writeln(text)`, `fixed(wert, stellen)` (ohne „-0“; im
   Zoll-Programm werden aus 3 oder 4 Stellen 5),
   `trim(text)` (Nullen am Ende weg), `ascii(text)` (nur druckbare Zeichen,
   ohne Klammern) und `refuse(grund)`, das den Export mit dem Grund sperrt.
   Fehlt für ein Ereignis die Funktion, wird der Export ebenfalls gesperrt.
5. Setup → Maschine und Achsen → Steuerung: Die Datei erscheint nach
   wenigen Sekunden in der Auswahl, mit dem, was sie kann. Ein Fehler im
   Skript wird dort angezeigt.

Beispiel: Kommentare mit Semikolon statt Klammern.

```js
function onComment(e) { writeln("; " + e.text); }
```

Was das Skript schreibt, wird beim Export zurückgelesen und mit dem
geprüften Programm verglichen (siehe
[NC-Export](#nc-export-linuxcnc-und-andere-steuerungen)). Weicht eine
Bewegung ab oder fehlt ein Satz, gibt es keinen Export, sondern eine
Meldung mit der Zeile.

## Entwicklung

| Pfad | Inhalt |
|---|---|
| `src/cad` | Open-CASCADE-Anbindung, STEP-Import (eigener Prozess), STL- und DXF-Import, Tessellation |
| `src/cam` | Features, Planung, Strategien, Bahnen, Abtrag, Prüfungen, Export (`linuxcnc_post.rs`, `nc_program.rs`; Postprozessoren, Ereignisse und Rückleser in `nc_post/`) |
| `src/geometry` | Geometrietypen, Toleranzen und Rechenhilfen ohne CAD-Kern, darunter das auf allen Systemen gleiche Runden (`portable.rs`) |
| `src/scene` | Szenengraph, unabhängig von CAD-Kern und Grafik |
| `src/renderer`, `src/viewport` | wgpu-Darstellung, Kamera, Picking |
| `src/ui`, `src/app` | Oberfläche (egui), Zustand, Befehle |
| `lang` | Texte der Oberfläche je Sprache |
| `appdata` | App-Daten zum Download (`tools`, `fixtures`, `lang`, `posts`, `standard`) und ihr Manifest; nach einer Änderung `bash scripts/appdata-manifest.sh` |

**Tests:** Open CASCADE ist prozessglobal, deshalb läuft jeder Test in einem
eigenen Prozess:

```bash
bash scripts/test.sh                  # nacheinander
bash scripts/test-parallel.sh -j 8    # parallel, ein Prozess je Test
```

Beide Skripte nehmen Filter wie `cargo test`. Testdaten und die Testmodelle,
die die Tests brauchen, liegen in [`testdata/`](testdata/); ihre Herkunft
steht in [`testdata/SOURCES.md`](testdata/SOURCES.md). Nach einem Push auf
`main` laufen alle Tests auch auf GitHub, in acht Gruppen nebeneinander
([`tests.yml`](.github/workflows/tests.yml)).

---

## Programm-Einschränkungen

| Bereich | Nicht möglich |
|---|---|
| Verfahren | Drehen mit Drehmeißel, Drahterodieren, Biegen |
| Achsen | 5-Achs-Fräsen, eine zweite Drehachse |
| Fräsen | Hinterschnitte; 3D-Schruppen mit geneigter Werkzeugachse; sich berührende Körper gemeinsam planen |
| Gewindebohren | Linksgewinde, kegelige Gewinde (Gewindefräsen kann beides) |
| Plasma | Fasen und andere Schnitte mit gekipptem Brenner; geformte Enden an Vierkant- und Rechteckrohren; verschachtelte Teile von Hand verschieben |
| Import | IGES, OBJ, native CAD-Formate, DXF als 3D-Modell; Bohrungen und Taschen in offenen oder sehr feinen STL-Netzen erkennen; Passungen (H7) aus STEP lesen |
| NC-Export | Plasmaprogramme in Zoll, Radiuskorrektur (G41/G42) außer zum Nachstellen des Maßes mit LinuxCNC, Fanuc und Haas |
| Plattform | Macs mit Intel-Prozessor (kein fertiges Programm); macOS mit Apple-Chip ist ein Versuch |

Unsichere Bahnen sperrt das Programm absichtlich, statt sie auszugeben. Alle
Grenzen im Einzelnen stehen in [`docs/GRENZEN.md`](docs/GRENZEN.md).

---

## Lizenz

Der eigene Code steht unter der **Apache License 2.0**, siehe
[`LICENSE`](LICENSE). Wer das Programm oder darauf aufbauende Werke
weitergibt, muss die Datei [`NOTICE`](NOTICE) mit der Urheberangabe
(„Copyright 2026 Gernot Lenz“) mitliefern und sichtbar machen (Abschnitt 4 d
der Lizenz). Geänderte Dateien müssen als geändert gekennzeichnet werden.

Die Modelle in `assets/` sind eigene Geometrie und stehen ebenfalls unter
Apache-2.0 (siehe [`assets/SOURCES.md`](assets/SOURCES.md)).

### Fremdkomponenten

| Komponente | Lizenz | Hinweis |
|---|---|---|
| [Open CASCADE Technology](https://dev.opencascade.org/) 8.0.2 (über `opencascade` und `opencascade-sys` aus dem Fork [gerrylenz/opencascade-rs](https://github.com/gerrylenz/opencascade-rs/tree/occt-8), Branch `occt-8`) | LGPL-2.1 mit OCCT-Ausnahme | wird **statisch** gelinkt, siehe unten |
| [`clipper2-rust`](https://github.com/larsbrubaker/clipper2-rust) (Rust-Port von [Clipper2](https://github.com/PolyClipping/Clipper2)) | BSL-1.0 | Polygon-Offsets |
| egui-Standardschriften (`epaint_default_fonts`) | OFL-1.1, Ubuntu Font Licence | in die Binary eingebettet |
| Einlinien-Schriften zum Gravieren: Relief SingleLine, EMS, Twin Sans, Hershey (in `assets/fonts/single_line/`) | OFL-1.1, Hershey-Lizenz | in die Binary eingebettet; Urheber und Quellen in [`assets/SOURCES.md`](assets/SOURCES.md) |
| Werkzeuge und Farbpalette zum Zeichnen der Icons (in `third_party/`) | MIT oder Apache-2.0 | Lizenztexte im Ordner; die Icons selbst sind eigene Arbeit |
| [`boa_engine`](https://github.com/boa-dev/boa) (JavaScript-Engine der Postprozessoren) | MIT oder Unlicense | in die Binary gelinkt |
| Mozilla-Stammzertifikate ([`webpki-roots`](https://github.com/rustls/webpki-roots), für die Update-Suche) | CDLA-Permissive-2.0 | in die Binary eingebettet |
| übrige Rust-Crates (egui, wgpu, glam, serde, spade, …) | MIT, Apache-2.0, Zlib, BSD, ISC, Unicode-3.0, CC0 | vollständige Liste über `Cargo.lock` |

**Open CASCADE und die LGPL:** Weil OCCT statisch in die Binary gelinkt wird,
muss jeder, der eine fertige Binary weitergibt, den Empfängern das Neu-Linken
gegen eine geänderte OCCT-Fassung ermöglichen. Das ist hier über den offenen
Quellcode gegeben. Der Weitergabe sind außerdem der LGPL-2.1-Lizenztext und
der Copyright-Hinweis von OCCT beizulegen. Für die reine Nutzung und für den
Quellcode gilt keine zusätzliche Pflicht.
