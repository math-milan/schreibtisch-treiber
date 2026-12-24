# Schreibtisch-Treiber

Motorsteuerung für einen höhenverstellbaren Schreibtisch auf Basis des RP2040.
Jedes Tischbein bekommt eine eigene Platine, die ihren Motor regelt. Die beiden Platinen
halten sich über RS485 im Gleichlauf. Das Repository enthält die KiCad-Daten der Platine und die Firmware.

![Platine, schräg von oben](docs/images/pcb-iso.png)

> **Stand:** Entwicklung. Die Firmware lief bisher nur in Tests und in einer Simulation,
> **noch nie auf der Platine**. Alle Regler- und Motorwerte sind Schätzungen.
>
> **Vor einer Bestellung der Platine:** `TESTEN` (U1 Pin 19) muss an GND und `USB_VDD`
> (Pin 48) an 3,3 V. Im aktuellen Layout sind beide Pins nicht angeschlossen.

## Funktionen

- Homing auf den unteren Anschlag, Anfahren einer Höhe in mm, Tippbetrieb auf/ab
- Synchronlauf beider Beine: die führende Platine gibt den Sollwert vor
- Schutz bei Kollision, Blockade, Schieflage, Ausfall der anderen Platine, Unterspannung und Übertemperatur
- Parameter im Flash, über den Bus lesbar und änderbar
- Firmware-Update über RS485
- Bedienung vom PC mit `desk.py`

Die Kollisionserkennung ist **kein Personenschutz**.

## Hardware

| Oberseite | Unterseite |
|---|---|
| ![Oberseite](docs/images/pcb-top.png) | ![Unterseite](docs/images/pcb-bottom.png) |

4 Lagen, etwa 37 × 32 mm, zwei Befestigungslöcher.

| Ref. | Bauteil | Aufgabe |
|---|---|---|
| U1 | RP2040 | Mikrocontroller, 12-MHz-Quarz (Y1) |
| U2 | W25Q128JVS | 16 MB Flash |
| U3 | MX5050 | ideale Diode am Eingang (Verpolschutz) |
| U4 | TPS62177 | Abwärtswandler 24 V → 3,3 V |
| U5 | TLV9002 | Verstärker für Motorstrom und Busspannung |
| U6 | DRV8231 | H-Brücke für den Motor |
| U7 | AS5600 | magnetischer Drehwinkelgeber (Unterseite) |
| U8 | TMP102 | Temperatursensor |
| U9 | THVD1424 | RS485-Transceiver |
| F1 | 4 A | Sicherung |
| D2 | SMBJ24A | Überspannungsschutz |

Der Strom wird an R9 (0,1 Ω) gemessen. Die Hardware begrenzt auf 3,3 A, die Firmware auf höchstens 3 A.

### Anschlüsse

| Pad | Beschriftung | Funktion |
|---|---|---|
| J2 | `24V` | Versorgung +24 V |
| J3 | `G` | Masse |
| J6 | `M-` | Motor − |
| J7 | `M+` | Motor + |
| J5 | `D-` | RS485 D− |
| J4 | `D+` | RS485 D+ |
| TP1 | `CLK` | SWCLK |
| TP2 | `SWD` | SWDIO |

Der AS5600 braucht einen Magneten auf der Motorwelle.

## Firmware

Voraussetzungen: CMake, Arm-GNU-Toolchain und die Submodule (Pico SDK).

```sh
git clone --recurse-submodules git@github.com:math-milan/schreibtisch-treiber.git
cd schreibtisch-treiber/software
cmake -S . -B build
cmake --build build
```

Tests auf dem PC (ohne Hardware):

```sh
pip install ziglang pyserial
python tests/run.py
```

Das erste Flashen geht per SWD an TP1, TP2 und GND, spätere Updates über RS485:

```sh
python tools/desk.py -p COM5 flash build/app.bin
```

Den SWD-Befehl und alles Weitere zur Firmware enthält [software/README.md](software/README.md).

## Inbetriebnahme und Bedienung

Im Alltag (Befehle im Ordner `software`, Beispiel-Port `COM5`):

```sh
python tools/desk.py -p COM5 home       # einmal: unteren Anschlag suchen
python tools/desk.py -p COM5 move 100   # auf 100 mm über dem Nullpunkt fahren
python tools/desk.py -p COM5 status     # Zustand beider Beine
```

## Aufbau des Repositorys

| Pfad | Inhalt |
|---|---|
| `hardware/` | KiCad-Projekt (Schaltplan mit Unterblättern, Layout, Umriss als DXF) |
| `software/` | Firmware, Bootloader, PC-Werkzeug und Tests |
| `software/PROTOCOL.md` | RS485-Protokoll |
| `docs/images/` | Render der Platine |

## Geplant

- Bedienteil am RS485-Bus (Adresse 3 ist dafür reserviert)