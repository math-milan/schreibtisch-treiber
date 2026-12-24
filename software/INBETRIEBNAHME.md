# Inbetriebnahme

Die Firmware ist nur in Tests und in einer Simulation gelaufen, **noch nie auf der Platine**.
Alle Regler- und Motorwerte sind Schätzungen. Deshalb Schritt für Schritt, zuerst ohne Last,
und immer eine Hand am Netzstecker. Die Kollisionserkennung ist kein Personenschutz.

Beispiel-Port `COM5`, alle Befehle im Ordner `software`.

## 1. Eine Platine, ohne Motor

1. Netzteil auf 24 V, Strombegrenzung 0,3 A.
2. Bootloader und App per SWD flashen (Befehl in `BUILD_LOCAL.md`).
3. LED blinkt schnell im Takt von etwa 2 Hz: läuft, noch nicht gehomt.
4. USB-RS485-Adapter (mit automatischer Richtungsumschaltung): A → `J4` (D+), B → `J5` (D−), GND → `J3`. Keine Terminierung am Adapter. Kommt nichts an, A und B tauschen.

```powershell
py tools/desk.py -p COM5 discover
```

```powershell
py tools/desk.py -p COM5 status
```

`vbus_v` muss etwa 24 zeigen, `fault` muss `-` sein. `encoder/magnet` heißt: Magnet fehlt oder sitzt zu weit weg.
Motorwelle von Hand drehen: `pos_mm` ändert sich.

## 2. Adressen vergeben

Beide Platinen kommen mit Adresse 1. Deshalb **nur eine** einschalten und die zweite umstellen:

```powershell
py tools/desk.py -p COM5 set-addr <uid aus discover> 2
```

## 3. Motor einstellen (eine Platine, Adresse 1, Motor ohne Last)

Einzelbetrieb einschalten:

```powershell
py tools/desk.py -p COM5 param set dual 0 --addr 1
```

Motorwerte eintragen:

- `motor_r_ohm`: Wicklungswiderstand, mit dem Multimeter gemessen.
- `motor_ke`: ungefähr 24 V / (Leerlaufdrehzahl in 1/min / 60).

```powershell
py tools/desk.py -p COM5 param set motor_r_ohm 5.0 --addr 1
```

```powershell
py tools/desk.py -p COM5 param save --addr 1
```

Netzteil auf 1,5 A. Drehrichtung prüfen:

```powershell
py tools/desk.py -p COM5 home
```

Der Motor muss in Richtung **„Tisch runter“** drehen und `pos_mm` dabei kleiner werden.

| Beobachtung | Abhilfe |
|---|---|
| sofort `direction` oder Motor läuft weg | `enc_invert` umschalten |
| dreht „rauf“, ohne Fehler | `motor_invert` **und** `enc_invert` umschalten |

Nach einem Fehler: `py tools/desk.py -p COM5 clear-fault`.
Dann die Welle vorsichtig festhalten (Tuch): das ist der „Anschlag“, die Platine gilt danach als gehomt.
`Strg+C` hält jederzeit an.

## 4. Regler ansehen

`home`, `move`, `up` und `down` schreiben mit `--log` die Messwerte der führenden Platine mit (50 Hz):

```powershell
py tools/desk.py -p COM5 move 50 --log fahrt.csv
```

Spalten: Position, Sollposition, Geschwindigkeit, Stromsollwert, Strom, Tastgrad, Busspannung.
Schwingt der Motor: `vel_kp`, `vel_ki`, `pos_kp` halbieren. Folgt er träge: `vel_kp` erhöhen.

## 5. Am Tisch

1. `max_height_mm` auf den echten Hub setzen (etwas darunter).
2. `home`, dann zuerst nur `move 20` und nachmessen.
3. `counts_per_mm` korrigieren: neu = alt × Sollweg / gemessener Weg. Danach erneut `home`.
4. Beide Platinen: `dual 1` und dieselben Werte für `counts_per_mm`, `max_height_mm`; Richtungen je Bein prüfen.

```powershell
py tools/desk.py -p COM5 param set dual 1
```

```powershell
py tools/desk.py -p COM5 param save
```

```powershell
py tools/desk.py -p COM5 home
```

```powershell
py tools/desk.py -p COM5 move 100
```

## 6. Schutzfunktionen prüfen (leerer Tisch)

- Weicher Gegenstand im Fahrweg: Tisch stoppt, fährt 2 cm zurück, Fehler `collision`. Schwelle: `collision_a`.
- RS485-Kabel zwischen den Platinen während der Fahrt ziehen: beide stoppen.
- Netz während der Fahrt ausschalten, wieder ein, `status`: steht `homed: True`, hat das Sichern gereicht. Sonst ist neues Homing nötig.
- Lange Fahrt mit Last: Temperatur in `status` beobachten.

## Firmware-Update über RS485

```powershell
py tools/desk.py -p COM5 flash build/app.bin
```

Antwortet eine Platine nicht mehr, `--wait` anhängen und erst dann die Versorgung einschalten.
Der Bootloader selbst wird nur per SWD ersetzt.

## Bedienung im Alltag

`home` (einmal), `move <mm>`, `up` / `down` (Taste halten), `status`, `clear-fault`.
