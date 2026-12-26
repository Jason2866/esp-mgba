# Case for the ESP32-S31-Korvo-1 – DRAFT

[Deutsch](README.de.md)

> **Draft.** Nothing has been printed or tried on yet. Some heights were only read from photos
> (about ±0.5 mm). Print `fit_test.stl` first, not the whole case.

![Preview](preview.png)

A two-part 3D printed case for the ESP32-S31-Korvo-1 V1.1 with its 4.3" display board
(ESP32-S3-LCD-EV-Board-SUB3) and two small speakers below the display.
Outside: 114 × 133 × 28 mm. The camera is unplugged and has no opening.

## Files

| File | Content |
| --- | --- |
| `case.py` | the model; all dimensions are at the top. Writes the STL files and checks them |
| `render.py` | writes `preview.png`, or six views into a folder: `python3 render.py views` |
| `fit_test.stl` | flat frame with the four pillars, for trying on |
| `front.stl`, `back.stl` | the two shells, already lying the right way on the print bed |

    pip install manifold3d numpy pillow
    python3 case.py      # ends with "no collisions", exit code 0
    python3 render.py

`case.py` checks that nothing collides with a simplified model of the boards and speakers, and that
these can be put into the front from behind. The check is only as good as the dimensions below.

## Dimensions

Origin: lower left corner of the main board, seen from the display side. z = 0 is its top side.

| Dimension | Value | Source |
| --- | --- | --- |
| Outline, holes, connectors, buttons (x, y) | see `case.py` | Espressif's drawings |
| Speaker | 35 × 25 × 9 mm | measured |
| Speaker opening | 30.5 × 22 mm | photo |
| Top of the main board to top of the glass | 18.1 mm | photo, ±0.5 mm |
| Top of the main board to top of the display board | 12.6 mm (11 mm standoffs) | photo, ±0.5 mm |
| Glass, left/bottom/right/top edge | 0 / 7.8 / 106.5 / 74.6 mm | photo, ±0.5 mm |
| Nuts on the display board | 3 mm high, 6.4 mm across the corners | photo |
| Thread above the display board | 6 mm | photo |
| Solder pins below the main board | up to 2 mm; 3.5 mm are kept free | photo |
| Height of USB-C / switch / USB-A | 3.6 / 7.0 / 7.8 mm | photo |
| Speaker plugs on the board | 9 mm high | photo |

## Assembly

1. Unplug the camera.
2. Fix the speakers behind the grilles with tape or a little glue; the rims only hold them sideways.
3. Put about 0.5 mm of thin foam tape between the glass and the front, and lay the boards into the front.
4. Hook the back in at the upper right corner and close it.
5. Screw the board from below, through the back, into its standoffs: 4 × M3×8.
6. Screw the shells together: 5 × M3×10, which cut their thread into the plastic.
   Screw heads may be up to 6 mm wide.

## Next steps

- [ ] Print `fit_test.stl` and try it on: window, nuts, height of the glass, speakers, holes for RESET, BOOT and the power LED
- [ ] Measure with a caliper and replace the photo values at the top of `case.py`, above all `GLASS_TOP`, `SUB_TOP` and `GLASS`
- [ ] Check that the window shows the whole active area of the display; its position is not known yet
- [ ] Check that M3 screws fit into the standoffs from below, and that M3×8 is the right length
- [ ] Check that the speaker cables reach the connectors and are not pinched
- [ ] Print `front.stl` and `back.stl`, then check the USB plugs, the switch, the SD card, the hook and the lip
- [ ] Check the self-cut threads (`SCREW_CORE`, 2.6 mm) with the material used
- [ ] Check the temperature in the closed case after a longer game, and the reception of the Bluetooth controller
- [ ] Decide: a way to hold the speakers without glue
- [ ] Decide: a stand or feet, so that the air slots in the back stay free
- [ ] Remove the draft mark, mention the case in the main README and merge

## Sources

- [User guide of the ESP32-S31-Korvo-1](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s31/esp32-s31-korvo-1/user_guide.html)
- [Dimensions of the board (DXF)](https://dl.espressif.com/schematics/esp32-s31-korvo-1-dimensions.dxf)
- [User guide of the display board](https://espressif-docs.readthedocs-hosted.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-lcd-ev-board/user_guide.html)
