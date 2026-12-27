# esp-mgba

Dies ist ein auf den ESP32-S31 angepasstes mGBA-Emulator-Projekt. Die Standardkonfiguration zielt auf die `esp32_s31_korvo1`-Boardumgebung ab und führt GBA-Spiele mit RGB-LCD, Touchscreen, SD-Karte und Audio-Codec aus.

Das Projekt reduziert mGBA auf den GBA-Kern und enthält Anpassungen für ESP32-S31: einen JIT, der den ARM-Code der Spiele in RISC-V übersetzt, einen nativen Sound-Mixer, das Zeichnen auf dem zweiten CPU-Kern, PSRAM, PPA-Skalierung für die Anzeige, Audio-Resampling, SD-Karten-ROM-Zugriff und virtuelle Touch-Tasten.

## Laufende Spiele

| Harvest Moon | Pokémon Rubin |
| --- | --- |
| ![Harvest Moon](image/image0.jpg) | ![Pokémon Rubin](image/image1.jpg) |

| Ace Attorney | Zelda: The Minish Cap |
| --- | --- |
| ![Ace Attorney](image/iamge2.jpg) | ![Zelda: The Minish Cap](image/iamge3.jpg) |

## Funktionen

- GBA-ROMs werden unterstützt.
- JIT: Spiele laufen immer von ARM/Thumb in RISC-V-Code übersetzt, mit demselben Timing wie in einem Interpreter.
- Native RISC-V-Schleifen für den MP2K-Sound-Mixer („Sappy“), den viele Spiele verwenden, in Mono und Stereo.
- Das Bild wird auf dem zweiten CPU-Kern gezeichnet.
- Das Verzeichnis `/roms/gba` auf der SD-Karte wird automatisch nach `.gba`-Dateien und `.zip`-Archiven mit genau einer `.gba`-ROM durchsucht.
- `.zip`-ROMs werden automatisch entpackt; die enthaltene `.gba`-ROM wird direkt gestartet.
- Batterie- und Schnellspeicherstände werden neben der jeweiligen ROM in `/roms/gba` gespeichert.
- Eine optionale GBA-BIOS-Datei wird unterstützt: `/bios/gba_bios.bin`.
- USB-Host-Gamepad-Unterstützung (PS5 DualSense / DualSense Edge, DualShock 4, generische USB-HID-Gamepads und kabelgebundene XInput-Controller).
- PS5 DualSense über Bluetooth.
- Laufzeitoptionen: 1x/2x/Vollbild-Skalierung, linearer/Nächster-Nachbar-Filter, Audio-Umschalter, Lautstärkeregelung, 60 FPS oder maximale Geschwindigkeit, Frame-Skip, FPS-Anzeige.
- Einstellungen werden in `/sdcard/esp-mgba.cfg` gespeichert.

## Hardware und Umgebung

Standardkonfiguration:

- Chip-Ziel: ESP32-S31
- Board-Konfiguration: `esp32_s31_korvo1`
- Flash: 16 MB
- PSRAM: Octal PSRAM 250 MHz
- Peripherie: RGB-LCD, I2C-Touchscreen, SDMMC-SD-Karte, ES8389-Audio-Codec
- ESP-IDF: `>= 6.1.0`

## Release flashen

Jedes [Release](https://github.com/Jason2866/esp-mgba/releases) enthält eine `firmware.factory.bin` mit Bootloader, Partitionstabelle und Firmware in einer Datei. Sie wird an Offset `0x0` geschrieben, entweder mit dem [ESP32Tool-Webflasher](https://jason2866.github.io/esp32tool/) oder mit esptool:

```sh
esptool --chip esp32s31 write-flash 0x0 firmware.factory.bin
```

Dabei geht auch die Kopplung eines Bluetooth-Controllers verloren: Er muss danach neu gekoppelt werden.

Danach die SD-Karte wie unter [SD-Karten-Dateien](#sd-karten-dateien) beschrieben vorbereiten.

## Kompilieren und Flashen

Das Projekt baut mit [pioarduino](https://github.com/pioarduino/platform-espressif32). Eine manuelle ESP-IDF-Installation ist nicht erforderlich.

Die mGBA-Quellen (der ESP32-Port) liegen direkt in `main/thirdparty/mgba`, ein Submodul muss nicht eingerichtet werden.

Mit PIO bauen und flashen:

```sh
pio run                        # nur bauen
pio run -t upload              # bauen und flashen
pio run -t upload -t monitor   # bauen, flashen und seriellen Monitor öffnen
```

Der Board-Code in `components/gen_bmgr_codes/` liegt im Repository. `scripts/pre_build_bmgr.py` erzeugt ihn aus den Board-YAML-Dateien in `components/esp32_s31_korvo1/`.

Nach Änderungen an folgenden Board-Dateien `components/gen_bmgr_codes/` löschen und neu bauen:

```text
components/esp32_s31_korvo1/board_info.yaml
components/esp32_s31_korvo1/board_peripherals.yaml
components/esp32_s31_korvo1/board_devices.yaml
components/esp32_s31_korvo1/sdkconfig.defaults.board
components/esp32_s31_korvo1/setup_device.c
```

Neu generieren:

```sh
rm -rf components/gen_bmgr_codes
pio run
pio run
```

`managed_components/espressif__esp_board_manager/boards/esp32_s31_korvo1` nicht manuell bearbeiten – `managed_components` wird vom Komponentenmanager verwaltet und kann beim nächsten Pull überschrieben werden. Board-Konfigurationen immer in `components/esp32_s31_korvo1` pflegen.

### Tests

`SelfTest/gba_jit_sim` prüft den JIT und den nativen Mixer am Computer, ohne Board. Der Test sollte nach jeder Änderung an CPU-Kern, JIT oder Mixer laufen, siehe [README](SelfTest/gba_jit_sim/README.md) (englisch).

### Release erstellen

Die neue Version als `PROJECT_VER` in `CMakeLists.txt` eintragen, committen und einen Tag mit derselben Version pushen, zum Beispiel `v1.1.0`. Der GitHub-Workflow [build.yml](.github/workflows/build.yml) baut dann die Firmware und veröffentlicht das Release. Von Hand im Actions-Tab gestartet, baut er nur und legt die Firmware als Artefakt ab.

## SD-Karten-Dateien

GBA-ROMs in das Verzeichnis `/roms/gba` auf der SD-Karte legen. Unterstützt werden `.gba`-Dateien oder `.zip`-Archive mit genau einer `.gba`-ROM:

```text
/sdcard/roms/gba/game.gba
/sdcard/roms/gba/game.zip
```

Optionales BIOS:

```text
/sdcard/bios/gba_bios.bin
```

Zur Laufzeit automatisch erstellt:

```text
/sdcard/roms/gba/<ROM-Dateiname>.sav      Batteriespeicherstand
/sdcard/roms/gba/<ROM-Dateiname>.ss0      Schnellspeicher-Slot S1
/sdcard/roms/gba/<ROM-Dateiname>.ss1      Schnellspeicher-Slot S2
/sdcard/roms/gba/<ROM-Dateiname>.ss2      Schnellspeicher-Slot S3
/sdcard/roms/gba/<ROM-Dateiname>.ss3      Schnellspeicher-Slot S4
/sdcard/roms/gba/<ROM-Dateiname>.ss4      Schnellspeicher-Slot S5
/sdcard/esp-mgba.cfg             Emulator-Einstellungen
```

## Verwendung

Nach dem Einschalten erscheint die ROM-Auswahlseite. Auf einen ROM-Namen tippen, um das Spiel zu laden. Bei mehr als 8 ROMs erscheinen rechts Blätter-Schaltflächen.

Im Spiel werden virtuelle GBA-Tasten auf dem Bildschirm angezeigt. Die entsprechenden Schaltflächen antippen, um zu spielen. Mehrfach-Touch wird unterstützt – z. B. Steuerkreuz kombiniert mit A/B.

## Spieltasten

| Bildschirmtaste | Funktion |
| --- | --- |
| `UP` / `DOWN` / `LEFT` / `RIGHT` | GBA-Steuerkreuz |
| `A` | GBA A-Taste |
| `B` | GBA B-Taste |
| `L` | GBA linke Schultertaste |
| `R` | GBA rechte Schultertaste |
| `SELECT` | GBA Select-Taste |
| `START` | GBA Start-Taste |
| `MENU` | Spiel pausieren und Spielmenü öffnen |

## USB-Controller-Unterstützung (PS5 DualSense & Gamepads)

Per USB-OTG angeschlossene Gamepads werden parallel zu den virtuellen Touch-Tasten unterstützt:

- **Unterstützte Controller**: Sony PS5 DualSense (`054C:0CE6`), DualSense Edge (`054C:0DF2`), DualShock 4 (`054C:05C4`, `054C:09CC`), generische USB-HID-Gamepads sowie kabelgebundene XInput-Controller.

### DualSense über Bluetooth

Bluetooth ist ab Werk aus und wird in der Titelleiste der ROM-Liste bedient:

1. `BT OFF` antippen, die Taste wechselt auf `BT ON`.
2. `PAIR` antippen (zeigt etwa 30 Sekunden lang `SEARCHING`).
3. USB-Kabel vom Controller abziehen und **Create + PS** halten, bis die Lichtleiste schnell blinkt. Die Taste wechselt auf `CONNECTED`.

Ein gekoppelter Controller verbindet sich mit einem Druck auf **PS** wieder, auch nach einem Neustart. `BT ON` antippen schaltet Bluetooth wieder aus: Es kostet dann keine Rechenzeit und gibt etwa 43 KB internes RAM frei. Ein verbundener Controller belegt etwa 10 % von Kern 0: Die Firmware begrenzt ihn auf eine Meldung alle 7,5 ms. Über Bluetooth geht nur ein Controller gleichzeitig, USB-Gamepads funktionieren daneben weiter.

### Tastenbelegung

| PS5 DualSense / Controller | GBA-Funktion |
| --- | --- |
| `Steuerkreuz (D-Pad)` / `Linker Stick` | GBA-Steuerkreuz (`UP` / `DOWN` / `LEFT` / `RIGHT`) |
| `Kreis` / `Dreieck` (East / North) | GBA `A` |
| `Kreuz` / `Viereck` (South / West) | GBA `B` |
| `L1` / `L2` | GBA `L` |
| `R1` / `R2` | GBA `R` |
| `Create` (Share / Select) | GBA `SELECT` |
| `Options` (Start) | GBA `START` |
| `PS`-Taste (Home) | Spiel pausieren und `MENU` öffnen, Menü wieder schließen |

## Spielmenü

Auf `MENU` im Spielbereich tippen oder am Gamepad `PS` (Home) drücken, um die Emulation zu pausieren und das Menü zu öffnen.

Mit einem Gamepad, per USB oder Bluetooth, bewegt das Steuerkreuz oder der linke Stick den gelben Cursor, und `Kreuz`, `Kreis` oder `Options` (Süd, Ost, Start) wählt aus. `PS` schließt das Menü. Wurde das Menü per Touch geöffnet, blendet der erste Tastendruck nur den Cursor ein.

| Menü-Schaltfläche | Funktion |
| --- | --- |
| `RESUME` | Zurück zum Spiel |
| `ROMS` | Zurück zur ROM-Auswahl |
| `SAVE` | Aktuellen Schnellspeicher-Slot speichern und zurück zum Spiel |
| `LOAD` | Aktuellen Schnellspeicher-Slot laden und zurück zum Spiel |
| `DELETE` | Aktuellen Schnellspeicher-Slot löschen |
| `SLOT-` / `SLOT+` | Zwischen Schnellspeicher-Slots S1 bis S5 wechseln |
| `AUDIO` | Audio ein-/ausschalten |
| `VOL-` / `VOL+` | Lautstärke um 10 % verringern oder erhöhen |
| `60 FPS` / `MAX` | Geschwindigkeit: `60 FPS` = wie die Originalkonsole, `MAX` = so schnell, wie die Bilder gezeichnet und angezeigt werden können |
| `FSKIP` | Frame-Skip-Stufe umschalten, Bereich 0 bis 5 |
| `FPS` | FPS-Anzeige ein-/ausschalten |
| `SCALE` | Bildschirmskalierung umschalten: `1x`, `2x` und `FULL`. `1x` zeigt das originale 240×160-Bild ohne Vergrößerung, `FULL` füllt den Bildschirm ohne Touch-Tasten, dafür ist ein Gamepad nötig |
| `LIN` / `NN` | 2x-Skalierungsfilter umschalten: `LIN` = PPA-linearer Filter, `NN` = Nächster-Nachbar-Pixel-Vergrößerung |
| `BIOS` | BIOS-Überspringen/Ausführen-Modus umschalten |
| `ASYNC` | Audio-Synchronisierungsoption umschalten |
| `VSYNC` | Video-Synchronisierungsoption umschalten |

Der Schnellspeicherbereich zeigt den Status des aktuellen Slots, z. B.:

```text
S1 EMPTY
S2 USED
```

`EMPTY` bedeutet, dass der Slot noch keinen Speicherstand enthält. `USED` bedeutet, dass eine Schnellspeicherdatei vorhanden ist.

`FSKIP` legt die manuelle Frame-Skip-Untergrenze fest: `0` zeigt jedes Bild, `1` (Standard) jedes zweite. Bei `60 FPS` erhöht dieser Build den effektiven Frame-Skip außerdem automatisch vorübergehend, wenn die tatsächliche FPS-Rate abfällt, und senkt ihn schrittweise wieder auf den manuellen Wert, sobald sich die Leistung erholt.

## Konfigurationsdatei

Die Einstellungen werden in `/sdcard/esp-mgba.cfg` gespeichert. Gängige Optionen:

```ini
audio_enabled=0
fast_forward=0
audio_volume=80
frameskip=1
skip_bios=1
audio_sync=0
video_sync=0
show_fps=0
bluetooth=0
scale_linear=1
game_scale=2
```

`game_scale=1` steht für die originale 1x-Darstellung ohne Vergrößerung; `game_scale=2` steht für 2x-Vergrößerung, `game_scale=3` für Vollbild. `fast_forward=1` steht für die Geschwindigkeit `MAX`. Bei `scale_linear=1` verwendet die 2x-Vergrößerung den linearen Filter, bei `scale_linear=0` den Nächster-Nachbar-Filter.

## Hinweise

- Die ROM-Auswahlseite durchsucht nur `/roms/gba` auf der SD-Karte nach `.gba`- und `.zip`-Dateien.
- Jedes `.zip`-Archiv sollte genau eine `.gba`-ROM enthalten.
- Größere ROMs werden zunächst vollständig in den PSRAM geladen; bei Speichermangel wird ein seitenbasierter ROM-Cache verwendet.
- Ohne `/bios/gba_bios.bin` läuft der Emulator bei den meisten Spielen trotzdem, aber einzelne Spiele oder das BIOS-Intro-Verhalten können abweichen.
