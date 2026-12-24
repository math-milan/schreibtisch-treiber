# RS485-Protokoll

460800 Baud, 8N1, halbduplex. Alle Zahlen little-endian.

## Rahmen

`0x00` · COBS( `dst src typ seq nutzdaten… crc16` ) · `0x00`

- CRC-16/CCITT-FALSE (Start 0xFFFF, Polynom 0x1021) über `dst` bis Ende der Nutzdaten.
- Nutzdaten höchstens 272 Byte.
- Adressen: 0 PC, 1 führende Platine, 2 folgende Platine, 3 Bedienteil, 255 alle.
- Antworten tragen dieselbe `seq` wie die Anfrage. Keine Antwort: Anfrage wiederholen.
- Vor dem Senden 100 µs Ruhe auf dem Bus abwarten.

## Befehle (PC oder Bedienteil → Platine)

| Typ | Name | Nutzdaten | Antwort |
|---|---|---|---|
| 0x01 | PING | – | ACK |
| 0x02 | DISCOVER | – (an 255) | 0x82: uid[8], addr u8, modus u8 (0 App, 1 Bootloader), version u32 |
| 0x03 | SET_ADDR | uid[8], addr u8 (an 255) | ACK |
| 0x04 | GET_STATUS | – | 0x84 STATUS |
| 0x05 | PARAM_GET | index u8 | 0x85: index u8, anzahl u8, wert f32, name[16] |
| 0x06 | PARAM_SET | index u8, wert f32 | ACK |
| 0x07 | PARAM_SAVE | – | ACK |
| 0x10 | HOME | – | ACK |
| 0x11 | MOVE | höhe i32 in µm | ACK |
| 0x12 | JOG | richtung i8 (+1 auf, −1 ab) | ACK |
| 0x13 | STOP | – | ACK; an die Adresse: sanft anhalten, an 255: sofort aus |
| 0x14 | KEEPALIVE | – | keine |
| 0x15 | CLEAR_FAULT | – | ACK |
| 0x20 | TELEMETRY_CFG | rate u8 in Hz (0 aus, max. 50) | ACK, dann 0xA0 |
| 0x30 | ENTER_BOOTLOADER | – | ACK, Neustart |

HOME, MOVE und JOG nimmt nur die führende Platine an.

**Während HOME, MOVE und JOG muss alle 100 ms ein KEEPALIVE kommen.** Nach 500 ms ohne hält der Tisch an (beim Homing wird abgebrochen).

ACK (0x7F): `befehl u8, code u8`. Codes: 0 ok, 1 beschäftigt, 2 nicht gehomt, 3 Fehler aktiv, 4 außerhalb, 5 unbekannt, 6 nicht führend, 7 andere Platine antwortet nicht, 8 fehlgeschlagen.

### STATUS (0x84)

`state u8, fault u8, flags u8, peer_state u8, peer_fault u8, pos i32 µm, peer_pos i32 µm, strom i16 mA, vbus u16 mV, temp i16 0,1 °C, version u32`

flags: Bit 0 gehomt, Bit 1 andere Platine erreichbar, Bit 2 andere Platine gehomt.

state: 0 bereit, 1 fährt, 2 folgt, 3 Homing abwärts, 4 Homing freifahren, 5 wartet auf andere, 6 Rückfahrt nach Kollision, 7 Fehler.

fault: 0 keiner, 1 Encoder/Magnet, 2 Unterspannung, 3 Übertemperatur, 4 Blockade, 5 Kollision, 6 Drehrichtung, 7 Schieflage, 8 andere Platine weg, 9 Fehler der anderen Platine, 10 Homing.

### TELEMETRY (0xA0)

`t u32 ms, pos i32 µm, soll i32 µm, v i32 µm/s, i_soll i16 mA, i_ist i16 mA, tastgrad i16 ‰, vbus u16 mV, state u8, fault u8`

## Zwischen den Platinen

- **SYNC 0x40** (1 → 2), 100 Hz während der Fahrt, sonst 10 Hz: `modus u8 (0 ruht, 1 folgen, 2 homen, 3 abbrechen), fahrt_nr u8, soll i32, soll_v i32, profil_v i32` (Encoder-Counts, Counts/s)
- **SYNC_RSP 0x41** (2 → 1): `state u8, fault u8, flags u8 (1 gehomt, 2 Kollision), fahrt_nr u8, pos i32`

## Bootloader

Jeder Befehl geht an 255 und beginnt mit der uid[8] der Zielplatine.

| Typ | Name | nach der uid | Antwort |
|---|---|---|---|
| 0x50 | INFO | – | 0xD0: uid[8], bl_version u32, app_ok u8, app_version u32, max_größe u32 |
| 0x51 | ERASE | größe u32 | ACK (kann Sekunden dauern) |
| 0x52 | WRITE | offset u32, daten ≤ 256 | ACK |
| 0x53 | VERIFY | größe u32, crc32 u32, version u32 | ACK |
| 0x54 | BOOT | – | ACK, Start der App |

Ein INFO **ohne** uid hält jede Platine im Bootloader, die es innerhalb von 300 ms nach dem Einschalten empfängt.
