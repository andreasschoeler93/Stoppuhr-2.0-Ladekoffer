# Ladekoffer-Controller (v0.7.31)

Firmware für die Ladeplatine des Ladekoffers (Seeed XIAO ESP32-C3, PlatformIO, Arduino-Framework).
Sie überwacht 10 Ladeplätze (TP4056), zeigt den Zustand mit Ampel und Pieper und meldet ihn per WLAN an den Koffer-Pi
(Repository `Stoppuhr`). Die Taster bleiben unverändert; sie laden nur im Koffer und haben keine Verbindung zur Platine.

Versionsverlauf: [CHANGELOG.md](CHANGELOG.md). Verdrahtung: [docs/wiring.md](docs/wiring.md). Fehlersuche: [docs/troubleshooting.md](docs/troubleshooting.md).

## Hardware (Schaltplan V3)

- MCU: XIAO ESP32-C3
- MCP23017 `U2` (0x20): STAT der 10 TP4056, Pieper, Treiber für externe LEDs
- 2× 74HC4051 (`U3`, `U4`): Akkuspannung der Slots auf 2 ADC-Pins (Teiler 200 k / 100 k, Faktor 3)
- AHT20: Temperatur und Feuchte
- Optional INA226 mit R002-Shunt (0,002 Ω), I²C-Adresse `0x40`: Gesamtstrom
- Ampel (Rot/Gelb/Grün) direkt am ESP, Taster `TRIG_ALL` quittiert den Alarm

Der U5 (0x21) schaltet über `MAG_TRIG` die Magnetkontakte der Slots und weckt damit die Taster (siehe „Taster aufwecken“).

Der INA226 benötigt eine geeignete Versorgung und I²C-Pegel passend zur Platine; seine tatsächliche Adresse
muss `0x40` sein. Für die Strommessung muss der Shunt im zu messenden Strompfad liegen – die gemeinsame
I²C-Verbindung mit dem AHT20 allein misst keinen Strom. Die Firmware ist auf R002 (0,002 Ω) ausgelegt;
der rechnerische INA226-Messbereich endet bei etwa ±40,96 A.
Am Messbereichsende und bei fehlender frischer Messung meldet der Koffer keinen Stromwert; Pi ab v0.41.10
zeigt Zustand und Verlauf. Abgetastete Messwerte und das Erkennen des Bereichsendes erfassen kurze Spitzen
und Überlast nicht zuverlässig. Stromwarnschwellen werden nicht ausgewertet; es gibt keine Abschaltung und
keinen Überstromschutz durch diese Software. Strompfad, Sensor und Sicherung müssen unabhängig davon für
die tatsächliche Last geeignet sein.

## Hardware-Unterlagen

- [Interaktiven Bestückungsplan (iBOM) öffnen](https://andreasschoeler93.github.io/Stoppuhr-2.0-Ladekoffer/ibom.html)
- [Bestellliste herunterladen](docs/Stoppuhr_2_0_Ladeplatine_Bestellliste.xlsx)

## Taster aufwecken

Den Quittiertaster `TRIG_ALL` 1,5 bis unter 5 s halten und loslassen (Kurzdruck quittiert den Pieper). Dann werden die Magnet-Trigger
in der im Pi-Dashboard konfigurierten Slot-Reihenfolge angesteuert: je 3 s lang, der nächste startet 1 s nach dem vorherigen
(die Impulse überlappen). Jeder Trigger ist ein 2N7000: Ausgang HIGH = Trigger an, im Ruhezustand liegen die Ausgänge auf LOW. Auch per seriellem Befehl `wake`.
Die Aufweckreihenfolge, Impulslänge und Abstand stellt man im Pi-Dashboard unter Einstellungen ein; der Koffer erhält sie in der Antwort
auf `POST /api/charger` (`{"ok":true,"wake":{"pins":[..10 Werte..],"order":[1,..,10],"ms":3000,"gap_ms":1000}}`).
Die Pin-Zuordnung ist durch die Platine fest vorgegeben (Schaltplan V3, Start_A..J) und wird in der aktuellen Firmware nicht aus der Pi-Einstellung übernommen.
Slot 1..10 = U5-Pin `11,4,12,3,13,2,14,1,15,0` (0–7 = GPA0–7, 8–15 = GPB0–7).
Die Weckreihenfolge enthält jede Slotnummer 1 bis 10 genau einmal (Pi ab v0.41.4, Koffer-Firmware ab v0.7.21).

Wird `TRIG_ALL` 5 s gehalten, fordert der Koffer den Pi auf, Taster ohne zugeordnete oder vorgemerkte Rolle
auszuschalten. Die Warn- und Bestätigungssignale sowie ihre Priorität stehen unter „Ampel und Pieper“.
Die Bestätigung gilt nur für die **Anforderung**, nicht für die erfolgreiche Abschaltung. Diese benötigt Pi v0.41.3
oder neuer. Ohne Verbindung bleibt die Anforderung bis zur Bestätigung durch den Pi im RAM vorgemerkt;
ein Neustart des Koffers löscht sie.
Die Firmware puffert außerdem die letzten 24 Diagnoseereignisse im RAM und überträgt den Ringpuffer mit den Statusmeldungen an den Pi (Diagnose-Download ab Pi v0.41.6); ein Neustart setzt ihn zurück. WLAN-Wiederverbindungen werden alle 5 s versucht, und die Diagnose protokolliert Abbruchgrund, Signalstärke und Kanal (ab v0.7.23).

Die Spannungsmessung am Ladeausgang kann einen leeren Platz nicht sicher von einem eingesetzten Akku unterscheiden. Sie wird weiterhin für den Verlauf angezeigt, aber nicht mehr als Überspannungsfehler bewertet (ab v0.7.23).

Im Pi-Dashboard kann zusätzlich ein einzelner belegter Ladeplatz geweckt werden. Der Pi sendet
`"manual_wake":{"id":"<32 Hex-Zeichen>","slot":1}` in der Antwort; der Koffer pulst nur den Pin dieses Slots
für die eingestellte Impulslänge und bestätigt den Abschluss beim nächsten `POST /api/charger` mit `"wake_ack":"<id>"`.
`wake_active` im Status verhindert, dass ein Einzelbefehl während einer laufenden Wecksequenz angenommen wird.
Ab v0.7.24 startet `"manual_wake":{"id":"<32 Hex-Zeichen>","slot":0}` die gesamte konfigurierte Sequenz wie ein langer Tastendruck; die Bestätigung erfolgt erst nach deren Abschluss. Der Pi bietet diese Funktion ab v0.41.9 an.

Bei WLAN- oder Pi-Ausfall puffert der Koffer die Spannungsmessungen im RAM (bis zu einer Stunde, Messung alle 5 s)
und liefert sie nach Wiederverbindung in kleinen Paketen nach. Der Pi muss dafür ab v0.41.2 laufen. Der Puffer übersteht
keinen Neustart oder Stromausfall des Koffers; bei längeren Ausfällen werden die ältesten Werte verworfen.

## Ampel und Pieper

### Ampel

| Priorität | Anzeige | Bedeutung |
| --- | --- | --- |
| 1 | Rot dauerhaft | Übertemperatur oder MCP23017 U2 antwortet nicht |
| 2 | Rot blinkend | AHT20 fehlt oder liefert keine gültigen Werte |
| 3 | Gelb blinkend | `TRIG_ALL` wird mindestens 3 s gehalten; Schlafanforderung steht bevor |
| 4 | Gelb dauerhaft | Mindestens ein Platz lädt (rote LED des Lademoduls) |
| 5 | Grün dauerhaft | Kein Fehler und kein Ladevorgang |

Die höchste zutreffende Priorität bestimmt die Grundanzeige, auch nach dem Quittieren eines Fehlers. Blinkend bedeutet
je 500 ms an und aus. Kurze Bedien- und Dashboard-Signale unterbrechen die Grundanzeige, auch Rot, und zeigen danach
wieder den tatsächlichen Zustand. Es leuchtet immer nur eine Farbe. Die LEDs sind aktiv-low angesteuert; die externe
Ampel wird über U2 gespiegelt.

Das TP4056-Modul liefert nur „lädt“ (rote LED). „Taster da“ und „voll“ sind nicht erkennbar, weil der Ausgang ohne Akku bei ca. 4 V liegt.

### Bedienung und Töne

| Ereignis | Signal / Aktion |
| --- | --- |
| Start ohne Fehler | LED-Test: Rot, Gelb, Grün nacheinander. Danach zwei Pieptöne à 100 ms mit 100 ms Pause, sobald die erste Temperaturmessung gültig ist |
| Kurzer Tastendruck unter 1,5 s | Beim Loslassen aktuelle lokale und Dashboard-Töne quittieren; einmal grün blinken, kein Bestätigungston |
| Halten von 1,5 bis unter 5 s | Ab 1,5 s zweimal grün blinken; beim Loslassen alle Taster in der konfigurierten Reihenfolge wecken |
| Halten ab 3 s | Gelb blinkt; bei 3 und 4 s ertönt jeweils ein 100-ms-Warnton |
| Halten ab 5 s | Schlafanforderung einmalig senden, dreimal gelb blinken und 300 ms piepsen; beim anschließenden Loslassen nicht wecken |
| Übertemperatur | 200 ms Ton, 800 ms Pause |
| AHT20 ohne gültigen Wert | 80 ms Ton, 920 ms Pause |
| MCP23017 U2 ausgefallen | 100 ms Ton, 1.900 ms Pause, sofern der Pieper noch ansteuerbar ist |
| Neue Dashboard-Meldung | Einmal kurz in der Meldungsfarbe blinken; Pieper: Gelb einmal, Rot nach Vorgaben des Pi wiederholt |

Die Zeiten gelten für den entprellten Taster (40 ms Entprellung) und sind Näherungswerte. Ein **nicht quittierter
lokaler Fehler** hat beim Pieper Vorrang vor Start-, Taster- und Dashboard-Tönen, auch in den Tonpausen. Bei mehreren
nicht quittierten lokalen Fehlern gilt die Reihenfolge Übertemperatur, AHT20, MCP U2. Bei einem Fehler entfällt die
Startfolge; sie wird auch nicht nachgeholt, wenn die erste gültige Temperaturmessung erst nach einer Sekunde eintrifft.
Die erste Temperaturmessung wird direkt angestoßen und ein fehlender Messwert nach etwa einer Sekunde akustisch
gemeldet. Die Ampel kann während des Wartens bereits rot blinken.

Die kurzen Blinkfolgen beginnen und enden jeweils mit 150 ms Dunkelheit; jeder Farbpuls und jede Pause dauern 150 ms.
Bei gleichzeitig neuen roten und gelben Dashboard-Meldungen wird zuerst Rot und dann Gelb gezeigt; mehrere neue
Meldungen gleicher Farbe innerhalb eines Abrufintervalls werden zusammengefasst. Taster-Rückmeldungen haben Vorrang
und unterbrechen gegebenenfalls die optische Dashboard-Meldung, die anschließend erneut gezeigt wird. Während der
Taster gehalten wird, warten neue Dashboard-Signale bis zum Loslassen. Die kurzen optischen Signale werden nicht als
Koffer-Grundzustand an den Pi zurückgemeldet.

Für die optische Anzeige **aller** neuen Dashboard-Meldungen, auch bei abgeschaltetem oder quittiertem Dashboard-Ton,
werden Pi v0.44.14 und Koffer v0.7.31 benötigt. Im Zwei-Pi-Betrieb zuerst beide Pis aktualisieren, anschließend den
Koffer. Mit älteren Pis werden nur Meldungen angezeigt, die der Pi für den
Pieper freigibt. Ohne geöffnetes Dashboard oder ohne Verbindung können Meldungen nicht zeitnah übertragen werden.
Meldungen können zusammengefasst werden oder bei längeren Ausfällen verloren gehen; die Anzeige ersetzt keine
Prüfung des Dashboards.

Der Pieper hängt selbst an U2 und kann bei dessen Ausfall nicht zuverlässig warnen; die direkt angeschlossene rote
LED zeigt den Fehler weiterhin an. Quittierte Fehler bleiben sichtbar; neu auftretende Fehler sind wieder hörbar.
Dashboard-Warnungen lassen sich auch zwischen den Intervalltönen quittieren. Zusammen mit Pi v0.44.11 bleibt eine
quittierte rote Warnung bei schwankenden Messwerten still; neue Warnungen dürfen wieder piepen. Ohne frische Antwort
vom Pi verstummt der rote Dashboard-Ton nach 60 s. Ab Pi v0.44.12 und Koffer v0.7.29 können Übertemperatur- und
MCP-Fehler auch einzeln im Dashboard quittiert werden; andere nicht quittierte Fehler bleiben hörbar.

## Bauen und flashen

```text
pio run
pio run -t upload
pio device monitor -b 115200
```

### Zugangsdaten (`src/secrets.h`)

`src/secrets.example.h` nach `src/secrets.h` kopieren (wird nicht hochgeladen) und eintragen:
`SECRET_WIFI_SSID`/`SECRET_WIFI_PASS` (Koffer-WLAN, der Zugangspunkt des Koffer-Pi, versteckt – SSID exakt;
der Controller verbindet sich ausschließlich mit diesem WLAN),
`SECRET_PI_IP` (Standard `192.168.50.10`, die gemeinsame Adresse der Pis), optional `SECRET_API_KEY`.

## Update per WLAN (OTA)

Ab v0.4.0 aktualisiert sich der Koffer selbst. Im Dashboard unter **Einstellungen → Ladekoffer-Firmware** wählt man eine Version
aus der Liste der GitHub-Releases (wie bei den Tastern; der Pi lädt die Datei selbst). Alternativ lässt sich eine eigene
`.pio/build/seeed_xiao_esp32c3/firmware.bin` hochladen.
Zu jedem Versions-Tag baut ein GitHub-Workflow (`.github/workflows/release.yml`) die `firmware.bin` als Release.
Die Release-Datei enthält keine Zugangsdaten: ab v0.5.0 schreibt eine per USB mit `src/secrets.h` geflashte Version WLAN, Pi-Adresse
und Schlüssel in den Flash (NVS), und jede spätere Version ohne `secrets.h` nutzt diese Werte.
Der Pi liest die Version aus der Datei (Kennung `KOFFER-FW:vX.Y.Z`)
und bietet sie in der Antwort auf `POST /api/charger` an. Der Koffer lädt sie von `GET /api/charger/firmware`, prüft die MD5-Summe
und startet neu. Nach einem Fehler wartet er 5 Minuten bis zum nächsten Versuch. Mit „Bereitstellung beenden“ nimmt man das Angebot zurück.
Die erste Version mit Update muss einmal per USB geflasht werden.
Die `firmware.bin` darf höchstens 1.310.720 Bytes groß sein (eine OTA-Partition, `min_spiffs.csv`); der Pi lehnt größere Dateien ab.
Vor jedem Tag die Größe prüfen und bei Bedarf Code einsparen (z. B. kein `sscanf`/`printf` mit Fließkomma).

### Release veröffentlichen

1. Version in `src/config.h` und README sowie den Eintrag in `CHANGELOG.md` aktualisieren und die Änderungen committen.
2. `pio run -e seeed_xiao_esp32c3` ausführen und die Größe von `.pio/build/seeed_xiao_esp32c3/firmware.bin` prüfen.
   Ein lokaler Build kann Zugangsdaten aus `src/secrets.h` enthalten und darf nicht als öffentliche Release-Datei hochgeladen werden.
3. Den Commit zum gewünschten GitHub-Branch pushen. Ein Versions-Tag auf diesem Commit erstellen und pushen,
   z. B. `git tag v0.7.30` und `git push origin v0.7.30`. Der Tag muss mit der Firmware-Version übereinstimmen.
4. Den GitHub-Actions-Lauf „Release“ abwarten und das veröffentlichte Release samt `firmware.bin` prüfen.
   Der Workflow baut aus dem getaggten Repository-Stand ohne die lokale `src/secrets.h`; auch die veröffentlichte
   Datei muss das OTA-Größenlimit einhalten. Erst danach die Version im Pi-Dashboard auswählen und bereitstellen.

### Startkontakte beim Taster-Update (ab v0.7.17)

Aktualisiert der Pi (ab v0.36.0) gerade Taster, steht in seiner Antwort auf `POST /api/charger` die Restzeit `ota_hold_ms`.
Solange sie größer 0 ist, schaltet der Koffer alle 10 Startkontakte (Wake-Pins an `U5`) ein, damit sich die Taster beim Update nicht
ausschalten. Die Zeit stellt man im Dashboard ein (Standard 300 s, 0 = aus). Ein Weckablauf oder Pin-Test hat Vorrang:
Die gehaltenen Kontakte werden dafür zunächst freigegeben und anschließend wieder gehalten, sofern die Restzeit noch läuft.
Bleibt die Meldung aus, enden die Kontakte nach der zuletzt gemeldeten Restzeit.

## Versionierung

Schema `MAJOR.MINOR.PATCH`, die Version steht in `src/config.h` (`FW_VERSION_*`) und wird beim Start und mit jeder Meldung gesendet.
Bei jeder Änderung Version erhöhen und `CHANGELOG.md` ergänzen.

## Aufbau (`src/`)

| Datei | Aufgabe |
| --- | --- |
| `config.h` | Pins, Schwellwerte, Zeiten, Netz, Version |
| `board.*` | I2C, MCP23017, Multiplexer, LEDs, Pieper, Taster |
| `sensors.*` | Slots (lädt/Fehler/Spannung) und AHT20, ohne Wartezeiten |
| `signals.*` | Gesamtstatus, Ampel, Pieper, Quittieren |
| `netlink.*` | WLAN und Senden an den Pi in einem eigenen Task |
| `main.cpp` | Ablauf und serielle Befehle (`status`, `mute`, `unmute`) |

`loop()` wartet nie. Ohne WLAN oder Pi arbeiten Ampel, Pieper und Temperaturschutz unverändert weiter.

## Schnittstelle zum Pi

`POST http://<Pi>:1999/api/charger` (JSON, optional Header `X-Api-Key`), alle 5 s und sofort (frühestens nach 1 s) bei einer Änderung
von Slot-Zustand, Ampel, Alarm oder Quittierung. Der Pi bewertet den Koffer als offline, wenn 30 s nichts ankommt.

```json
{"mac":"AA:BB:..","fw":"v0.1.0","uptime_s":120,"rssi":-55,
 "temp":24.5,"humidity":40,"aht_ok":true,"temp_alarm":false,"i2c_ok":true,
 "light":"green","fault":false,"muted":false,"wake_active":false,
 "charging":0,
 "slots":[{"n":1,"charging":false,"fault":false,"vbat":4.12,"since_s":null}]}
```

`since_s`: Sekunden seit der letzten Änderung des Ladezustands, `null` wenn er sich seit dem Start nicht geändert hat.
`light`: `off`, `green`, `yellow`, `yellow_blink`, `red`, `red_blink`. Die Zeit stempelt der Pi selbst.
Ein optionales `wake_ack`-Feld bestätigt einen ausgeführten Einzel-Weckimpuls; die Pi-Antwort enthält bis zur Bestätigung
`manual_wake` (oder `null`) sowie die konfigurierten Wake-Pins und Impulszeiten.

## Kalibrierung

- `VBAT_DIV_RATIO` (3,0 bei 200 k / 100 k): mit Multimeter gegenprüfen, Kommando `status`.
- `VBAT_PRESENT_V`, `VBAT_FULL_V`, `TEMP_ALARM_ON_C`/`_OFF_C` in `config.h`.
