# Gehäuse für das ESP32-S31-Korvo-1 – ENTWURF

[English](README.md)

> **Entwurf (Draft).** Bisher ist nichts gedruckt oder anprobiert. Einige Höhen sind nur aus Fotos
> abgelesen (etwa ±0,5 mm). Zuerst `fit_test.stl` drucken, nicht das ganze Gehäuse.

![Vorschau](preview.png)

Ein zweiteiliges Gehäuse aus dem 3D-Drucker für das ESP32-S31-Korvo-1 V1.1 mit seinem
4,3"-Display-Board (ESP32-S3-LCD-EV-Board-SUB3) und zwei kleinen Lautsprechern unter dem Display.
Außen: 114 × 133 × 28 mm. Die Kamera wird abgesteckt und hat keine Öffnung.

## Dateien

| Datei | Inhalt |
| --- | --- |
| `case.py` | das Modell; alle Maße stehen oben. Schreibt die STL-Dateien und prüft sie |
| `render.py` | schreibt `preview.png` oder sechs Ansichten in einen Ordner: `python3 render.py views` |
| `fit_test.stl` | flacher Rahmen mit den vier Säulen zum Anprobieren |
| `front.stl`, `back.stl` | die beiden Schalen, liegen schon richtig auf dem Druckbett |

    pip install manifold3d numpy pillow
    python3 case.py      # endet mit "no collisions", Exit-Code 0
    python3 render.py

`case.py` prüft, dass nichts mit einem vereinfachten Modell der Platinen und Lautsprecher kollidiert
und dass sich diese von hinten in die Vorderschale einsetzen lassen. Die Prüfung ist nur so gut wie
die Maße unten.

## Maße

Nullpunkt: linke untere Ecke der Hauptplatine, von der Displayseite gesehen. z = 0 ist ihre Oberseite.

| Maß | Wert | Quelle |
| --- | --- | --- |
| Umriss, Bohrungen, Buchsen, Tasten (x, y) | siehe `case.py` | Zeichnungen von Espressif |
| Lautsprecher | 35 × 25 × 9 mm | gemessen |
| Öffnung des Lautsprechers | 30,5 × 22 mm | Foto |
| Oberseite Hauptplatine bis Oberkante Glas | 18,1 mm | Foto, ±0,5 mm |
| Oberseite Hauptplatine bis Oberseite Display-Platine | 12,6 mm (Abstandshalter 11 mm) | Foto, ±0,5 mm |
| Glas, linke/untere/rechte/obere Kante | 0 / 7,8 / 106,5 / 74,6 mm | Foto, ±0,5 mm |
| Muttern auf der Display-Platine | 3 mm hoch, 6,4 mm über Eck | Foto |
| Gewinde über der Display-Platine | 6 mm | Foto |
| Lötstellen unter der Hauptplatine | bis 2 mm; 3,5 mm sind frei gehalten | Foto |
| Höhe USB-C / Schalter / USB-A | 3,6 / 7,0 / 7,8 mm | Foto |
| Lautsprecherstecker auf der Platine | 9 mm hoch | Foto |

## Zusammenbau

1. Kamera abstecken.
2. Lautsprecher mit Klebeband oder etwas Kleber hinter den Gittern fixieren; die Ränder halten sie nur seitlich.
3. Etwa 0,5 mm dünnes Schaumklebeband zwischen Glas und Vorderschale kleben und die Platinen in die Vorderschale legen.
4. Rückwand oben rechts einhaken und schließen.
5. Board von unten durch die Rückwand in die Abstandshalter schrauben: 4 × M3×8.
6. Schalen verschrauben: 5 × M3×10, sie schneiden ihr Gewinde in den Kunststoff.
   Die Schraubenköpfe dürfen höchstens 6 mm breit sein.

## Nächste Schritte

- [ ] `fit_test.stl` drucken und anprobieren: Fenster, Muttern, Höhe des Glases, Lautsprecher, Löcher für RESET, BOOT und Power-LED
- [ ] Mit dem Messschieber nachmessen und die Werte aus den Fotos oben in `case.py` ersetzen, vor allem `GLASS_TOP`, `SUB_TOP` und `GLASS`
- [ ] Prüfen, ob das Fenster die ganze aktive Fläche des Displays zeigt; ihre Lage ist noch nicht bekannt
- [ ] Prüfen, ob M3-Schrauben von unten in die Abstandshalter passen und ob M3×8 die richtige Länge ist
- [ ] Prüfen, ob die Lautsprecherkabel bis zu den Anschlüssen reichen und nicht eingeklemmt werden
- [ ] `front.stl` und `back.stl` drucken, dann USB-Stecker, Schalter, SD-Karte, Haken und Lippe prüfen
- [ ] Selbst geschnittene Gewinde (`SCREW_CORE`, 2,6 mm) mit dem verwendeten Material prüfen
- [ ] Temperatur im geschlossenen Gehäuse nach längerem Spielen und den Empfang des Bluetooth-Controllers prüfen
- [ ] Entscheiden: eine Halterung für die Lautsprecher ohne Kleber
- [ ] Entscheiden: Ständer oder Füße, damit die Lüftungsschlitze hinten frei bleiben
- [ ] Draft-Kennzeichnung entfernen, das Gehäuse in der Haupt-README erwähnen und mergen

## Quellen

- [Handbuch des ESP32-S31-Korvo-1](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s31/esp32-s31-korvo-1/user_guide.html)
- [Maße des Boards (DXF)](https://dl.espressif.com/schematics/esp32-s31-korvo-1-dimensions.dxf)
- [Handbuch des Display-Boards](https://espressif-docs.readthedocs-hosted.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-lcd-ev-board/user_guide.html)
