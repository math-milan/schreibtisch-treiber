# Schreibtisch-Treiber – Firmware

Höhenverstellbarer Tisch mit zwei Beinen, je eine Platine (RP2040, DRV8231, AS5600, RS485).

- [INBETRIEBNAHME.md](INBETRIEBNAHME.md) – erste Schritte, Parameter, Bedienung
- [PROTOCOL.md](PROTOCOL.md) – RS485-Protokoll

| Ordner | Inhalt |
|---|---|
| `core/` | Regler, Zustandsmaschine, Synchronlauf, Speicherung (ohne Hardwarezugriff) |
| `common/` | Rahmenformat, Flash-Aufteilung |
| `drivers/` | RP2040-Peripherie |
| `src/`, `boot/` | App und Bootloader |
| `tools/desk.py` | Bedienung und Update vom PC |
| `tests/` | Einheitentests und Tisch-Simulation |

## Bauen

```
cmake -S . -B build
cmake --build build
```

Ergebnis: `build/bootloader.elf` und `build/app.bin` (für `desk.py flash`).

## Testen (am PC)

```
pip install ziglang pyserial
python tests/run.py
```

## Erstes Flashen per SWD

```
openocd -f interface/cmsis-dap.cfg -f target/rp2040.cfg -c "adapter speed 5000" \
  -c "program build/bootloader.elf verify" -c "program build/app.elf verify" \
  -c "flash erase_address 0x10010000 0x1000" -c "reset run" -c "shutdown"
```

Das Löschen von `0x10010000` entfernt die Prüfsumme eines früheren RS485-Updates, sonst
startet der Bootloader die neu geflashte App nicht.
