# WhereFiCYD-2

A two-screen, folding, handheld 2.4 GHz WiFi locator built from two "Cheap Yellow Display" ESP32 boards (E32R28T). Pick a network or device, walk, and the screens tell you whether you are getting warmer or colder.

By Deamonmist.

**Pictures, parts list, wiring and full instructions are in the PDF:**
[Documentation/WhereFiCYD2_Documentation.pdf](Documentation/WhereFiCYD2_Documentation.pdf)

## Legal use

Do not use this device or its code to do anything illegal. Use it only on networks and devices that are yours or that you have permission to locate. Do not use it to follow, monitor or harass anyone, or to get into anything that is not yours. Provided as is, with no warranty; you build and use it at your own risk.

## What is here

| Folder | Contents |
|---|---|
| `3D-PrintFiles/` | TopCase, BottomCase and four braces (STL) |
| `ArduinoFiles/` | `User_Setup.h` and the two sketches, `WhereFiCYD2_Alecto` (left) and `WhereFiCYD2_Tisiphone` (right) |
| `AssemblyPics/` | Assembly renders |
| `Documentation/` | The PDF manual, cover, parts overview and exploded views |

## Hardware

- 2 x E32R28T 2.8" CYD (ILI9341, resistive touch)
- 1 x single-cell 3.7 V LiPo (the build shown uses 3000 mAh)
- 1 x SS12F15 slide switch
- 8 x M3x10 bolts, 2 x M3x16 bolts, 10 x M3 nuts, 4 x M3 washers
- 6 printed parts, wire and solder
- Optional: a small speaker for the SOUND feature

## Flashing, short version

1. Arduino IDE 2 with **esp32 by Espressif Systems 4.0.0** and the **TFT_eSPI** library.
2. Copy `ArduinoFiles/User_Setup.h` over `User_Setup.h` in your TFT_eSPI library folder. No other library edits are needed.
3. Board: **ESP32 Dev Module**, default settings.
4. Upload the Alecto sketch to the left board and the Tisiphone sketch to the right. Flash both from the same release.

If the device is already assembled, turn the battery switch off before plugging in USB. Charge through the Tisiphone port with the switch on.
