# Ruvion Host-Protokoll (Legatus) — UDP-Interface für Host/KI

**Version 1.0** (in Arbeit, wird mit dem ersten Release-Tag `v1.0.0` dieses Repos
eingefroren). Basis ist der am 2026-07-08 eingefrorene Stand; 1.0 ergänzt die
Versionsangabe in INFO und die Antriebsdienste (Zero/Kalibrierung einzelner
Antriebe, §3). Definiert das Kommando-Interface zwischen Host (KI-Policy,
Python-Tool, Gamepad) und dem Legatus-Master über den W5500 (embassy-net/smoltcp,
MACRAW). Ergänzt `legatus-torque-controller-reference.md` — die Torque-/Safety-Ebene
bleibt davon unberührt: **dieses Protokoll ist nur eine weitere Quelle für dieselbe
`HumanoidCommand`, die durch dieselben Wände, Leine und Guards läuft.**

Implementierung: **dieses Repository** (`ruvion-protocol`: Wire-Format, Session-
Zustandsmaschine, Antriebsdienst-Logik, Session-Config, Host-Client — pure,
no_std, host-getestet; die Tests sind die ausführbare Form dieses Dokuments).
Roboterseitig dazu: die Gain-Tür (§4) in `ruvion-robotics` (`protocol::gains`)
und je ein UDP-Task in der Firmware (`legatus-controller` für den EtherCAT-Arm,
`ruvion-robot-driver` für den CAN-FD-Arm).

## 0. Versionierung

Die Protokollversion ist `MAJOR.MINOR`:

- **MAJOR** = das Versionsbyte im Header **jedes** Datagramms (§3). Es steigt, wenn
  sich eine bestehende Nachricht ändert (Layout, Länge, Bedeutung). Ein Empfänger
  verwirft jedes Datagramm einer anderen Major-Version kommentarlos.
- **MINOR** zählt Erweiterungen, die niemanden brechen: neue Nachrichtentypen,
  neue Werte, neue Capability-Bits. Der Parser verwirft, was er nicht kennt — eine
  ältere Gegenstelle antwortet auf eine unbekannte Anfrage also mit **Stille**, nie
  mit einer falschen Antwort. Bestehende Nachrichten werden **nie verlängert**
  (alle Parser prüfen die exakte Länge).
- Der Robot meldet seine Version und was er kann in **INFO** (`protocol_minor`,
  `capabilities`, §3). Ein Host fragt einmal per QUERY und weiß Bescheid; eine
  optionale Funktion (z. B. die Antriebsdienste) nutzt er nur, wenn das
  Capability-Bit gesetzt ist.
- Die Crate-Version von `ruvion-protocol` folgt der Protokollversion: `1.0.x`
  implementiert 1.0, die letzte Stelle ist für Korrekturen, die auf dem Draht
  nichts ändern. Releases sind Git-Tags `vMAJOR.MINOR.PATCH`.

| Version | Inhalt |
|---|---|
| 1.0 | COMMAND, QUERY/INFO (mit Version + Capabilities), SESSION_CONFIG/ACK, TELEMETRY; optional DRIVE_SERVICE/SERVICE_ACK (`CAP_DRIVE_SERVICE`) |

## 1. Transport-Doktrin

- **Nur UDP, ein Socket** (Robot-Port **47700**), alle Nachrichten Little-Endian,
  feste Länge pro Typ. Kein TCP, kein Reliability-Layer:
  - Zyklisches (COMMAND/TELEMETRY) ist latest-wins — Verlust ist per Design egal.
  - Moduswechsel reiten als `desired_mode` in **jedem** COMMAND (idempotent,
    jede Wiederholung ist der Retry). Events reiten in jeder TELEMETRY.
  - Die zwei Einmal-Austausche (QUERY→INFO, SESSION_CONFIG→ACK) sind idempotent
    + Token-Echo: der **Host** wiederholt bis die Antwort kommt (50 ms Timeout).
    Der Robot ist dabei zustandslos: Paket rein → Antwort an den Absender raus.
- **Ein Kanal = eine Wahrheit:** die Zustandsmaschine definiert Lebendigkeit über
  den Kommandostrom. Ein zweiter Kanal (TCP) könnte dem Strom widersprechen
  (Split-Brain) und braucht Verbindungspflege auf dem µC — abgelehnt.
- Raten: **konfigurierbar per SESSION_CONFIG** — als **Divider** `stream_divider`
  = 2-kHz-Takte pro Nachricht, `∈ [4, 200]` (= **500**..10 Hz, Rate = 2000/divider;
  Default **8** = 250 Hz), gilt für COMMAND-Erwartung UND TELEMETRY (jeder
  `divider`-te 2-kHz-Takt). **Divider statt Hz, weil ehrlich:** es gibt nichts zu
  runden — der angefragte Wert IST die laufende Rate, exakt. (Hz sind ein
  Client-Komfort: der Host kann Hz → nächsten Divider umrechnen und dir die
  wirklich laufende Rate zeigen — der Draht bleibt exakt.) Der Watchdog ist
  ebenfalls exakt: `divider × cycles` Takte. **Wichtig:** die WIRE-Rate ist von
  der KI-Denkrate entkoppelt — der Host-Link-Prozess streamt bei `2000/divider`
  und wiederholt das letzte Ziel, während die KI beliebig langsamer
  `set_command`/`state` aufrufen darf. COMMAND ist latest-wins, eine höhere
  Ist-Rate schadet nie. Telemetrie-Ziel = Absenderadresse des letzten gültigen
  Pakets; versiegt 5 s nach dem letzten Empfang (QUERY reaktiviert).
- **Latenz: schneller IST besser — aber erst seit der SPI auf 50 MHz läuft.**
  Round-Trip = COMMAND auf den Draht → die TELEMETRY, die es zurückspiegelt
  (`last_cmd_seq`-Echo; der Client misst das selbst und meldet es als
  `state()["rtt_s"]` — kein Wire-Feld, kein Uhrenabgleich). Gemessen 2026-07-17
  gegen `host_link_idle`:

  | divider | Rate | RTT p50 @12,5 MHz | **RTT p50 @50 MHz** | p99 | Watchdog-Reserve |
  |---|---|---|---|---|---|
  | 8 | 250 Hz | 2,66 ms | 2,52 ms | 4,57 | 4,4× |
  | 5 | 400 Hz | 2,20 ms | 1,86 ms | 3,50 | 4,2× |
  | 4 | 500 Hz | 1,80 ms | 1,47 ms | 2,31 | 4,0× |
  | 3 | 667 Hz | 2,68 ms | 1,47 ms | 2,56 | 3,8× |
  | **2** | **1000 Hz** | **4,59 ms** | **1,07 ms** | **1,79** | **3,3×** |

  Bei 12,5 MHz hatte die Kurve ein **Minimum bei 500 Hz** und wurde darüber
  schlechter — der Link sättigte, und 1 kHz wäre um ein Haar aus dem Protokoll
  geflogen. Die Sättigung **war der SPI-Takt**: bei 50 MHz ist die Kurve monoton
  und 1 kHz schlicht das Beste. Lehre: eine Rate nicht gegen einen Engpass
  deckeln, den man nicht ausgereizt hat.
  (Der SPI lief übrigens nie auf den angeforderten 16 MHz — bei 100 MHz
  Kernel-Takt sind die Teiler /2, /4, /8, also fiel „≤16" auf **12,5 MHz**.
  Jetzt /2 = 50 MHz exakt. Der W5500 kann laut Datenblatt ~80 MHz auf sauberer
  Leiterplatte; die alten „≤4 MHz"-Funde galten für fliegende Dupont-Drähte.)
- **Die RTT-Untergrenze IST die Telemetrie-Publish-Kadenz (der `stream_divider`),
  nicht der Paketpfad.** Das Echo einer COMMAND wartet auf die nächste Telemetrie,
  die der Regelkreis alle `divider` Ticks publiziert — im Mittel eine halbe
  Publish-Periode plus ~0,5 ms Pfad, bei 1 kHz ⇒ ~1,1 ms. Die Firmware sitzt
  bereits auf dieser Grenze: eine ereignisgesteuerte Telemetrie-Pumpe (Signal
  statt 1-ms-Ticker) und RX_POLL 100 µs wurden 2026-07-17 sauber gegengemessen
  und brachten **nichts** (die Pumpe kostete sogar +0,2 ms bei 250/500 Hz). Unter
  ~1,1 ms käme man nur mit einer Rate > 1 kHz.
- **Client send-on-write (Standard an):** `set_command` legt den frischen Befehl
  sofort auf den Draht (Flut-Deckel ¼ Periode), statt bis zu eine TX-Periode auf
  den Heartbeat zu warten. Das senkt die Schreib→Sende-Verzögerung
  `state()["w2s_s"]` von ~⅓ Periode (0,7–1,5 ms) auf **~0** — der Teil der
  Schreib→Ausführungs-Latenz, den der Host selbst in der Hand hat, und damit der
  eigentliche Hebel für mehr Steifigkeit. Der Heartbeat füllt weiter jede Lücke
  (Watchdog-Feed bleibt intakt), die RTT bleibt unverändert.
- Parser ist fuzz-sicher: exakte Länge, Magic/Version, alle f32 endlich,
  Enums im Wertebereich — sonst wird das Datagramm kommentarlos verworfen
  (Zähler in der Diagnostik).
- **Adressierung: NUR Direktverbindung, feste Adresse.** Der Robot hat statisch
  **192.168.10.10/24** (Host-NIC 192.168.10.1/24, Kabel direkt in die NIC). Kein
  DHCP, keine Lease-Wartezeit, keine Discovery — der Stack ist konfiguriert,
  bevor das erste Paket kommt, also ist der Link nutzbar, sobald der PHY steht.
  (Vorher: DHCP zuerst mit 5 s Fallback plus Broadcast-Discovery. Beides ist
  2026-07-18 entfallen — bezahlte Komplexität und Startverzögerung für einen
  Fall, den es nicht gibt: die Adresse ist bekannt.)
- Sicherheit/Vertrauen: LAN wird als vertrauenswürdig angenommen (kein Auth,
  kein Crypto). Genau EIN Host zur Zeit ist vorgesehen — aber nicht erzwungen
  (§2): streamen zwei, gewinnt der letzte. Dass ein alter Host-Prozess nach einem
  Robot-Reboot wieder energisiert, verhindert die **Idle-first-Tür**.

## 2. Zustandsmaschine

Drei Zustände + ein Fault-Latch. **IDLE = Quick-Stop (Wirbelstrombremse der
Drives) ist der einzige unbeaufsichtigte Zustand** — identisch mit dem
Fail-Silent-Endzustand und dem Drive-Dead-Man: alle Ausfallpfade landen im
selben physischen Zustand. Kein aktives Halten ohne Aufsicht (unmodellierte
Payload + Modell als einzige Wahrheit = Vertrauen, das wir nirgends vergeben).

### Es gibt KEINE Verbindung (2026-07-17)

Bewusst entfernt: es gibt **kein CONNECT, keine Nonce, kein force/BUSY, keine
Verbindungs-Liveness**. Der Grund: der ganze Apparat existierte nur, damit die
Config einen *Eigentümer* hat, der sie beim Nutzerwechsel zurücksetzt. Ist die
Config stattdessen **klebriger Roboterzustand**, hat die Verbindung keinen Job
mehr. Wer ein wohlgeformtes COMMAND schickt, kommandiert; wer QUERY schickt,
liest. Kein Handshake, kein Token.

Was den Arm schützt, hing **nie** an der Verbindung und ist unverändert: die
**Tür** (Idle-first ∧ Strom stabil ≥100 ms ∧ Bus gesund ∧ Kalibrierung *sofern
`gravity_comp` scharf* ∧ kein Fault-Latch), der **Motor-Watchdog** (20 ms →
Quick-Stop) und die Fail-Silent-Kette — alles auf dem GEMESSENEN Zustand, im
2-kHz-Regelkreis.

Bewusst aufgegeben: der Single-Operator-Lock. Zwei Hosts, die gleichzeitig
streamen, gewinnen abwechselnd (latest-wins). Für einen KI-Controller irrelevant;
falls je nötig, ist das ein Ein-Zeilen-Guard, nicht der alte Apparat.

**Die Config ist klebriger Roboterzustand** (`SessionConfig`, kein Flash):
SESSION_CONFIG setzt sie, wenn der Arm NICHT energisiert ist; sie hält über
Bus-Reconnects und über kommende/gehende Hosts hinweg — bis sie geändert wird
oder der Roboter **rebootet**. Ein Reboot stellt die Defaults her. Genau daher
re-armt **`gravity_comp` bei jedem Power-Cycle auf ON**: nur die Hülle
(`gain_derate`, `vel_derate`) kann ausschließlich *enger* machen, `gravity_comp
= OFF` dagegen *nimmt* Sicherheit weg — ein Pure-Torque-Modus darf denjenigen,
der ihn wollte, niemals stillschweigend überleben.

**Kalibrierung wird nur verlangt, wo sie auch gelesen wird.** OPERATE ohne
Kalibrierung wird mit `REJ_NO_CALIB` abgewiesen, *solange `gravity_comp` scharf
ist* — bei `gravity_comp = OFF` (Pure Torque) öffnet die Tür ohne Fit. Der Grund:
in dem Modus rührt niemand die Gravitationsparameter an (`apply_session` nullt die
Confidence, und die Parameter einer unkalibrierten Einheit sind ohnehin alle
Null), ein Fit wäre also reine Zeremonie. Wogegen das Gate wirklich schützt, ist
der Host, der *glaubt*, Gravitation werde kompensiert, während nichts passiert —
und dieser Glaube existiert nur bei scharfem `gravity_comp`. Umgehen lässt es
sich nicht: SESSION_CONFIG ist IDLE-only (`CONFIG_NOT_IDLE`), `gravity_comp`
scharfzuschalten heißt also immer, erneut durch diese Tür zu gehen. Der
Fehlerpfad ist in beiden Fällen derselbe und hing nie am Fit: Quick-Stop → die
Wirbelstrombremse der Drives.

**Idle-first (der Zombie-Schutz).** Der Robot honoriert `desired = Operate`
(oder `Calibrate`) erst, nachdem er seit dem Boot **einmal `desired = Idle` vom
Host** gesehen hat. Ein Host, der beim Reboot des Roboters mitten im Operate war
und munter weiterstreamt, kann den Arm damit NICHT still wieder energisieren —
er muss explizit über Idle scharfschalten. Ein normaler Client streamt beim
Verbinden ohnehin zuerst Idle und merkt nichts davon. Nur ein echter Host-Befehl
armt; ein bloßes Verstummen (Stale-Rückfall auf Idle) tut es nicht. Zurückgesetzt
wird das ausschließlich durch einen Reboot — ein Watchdog-Trip oder Bus-Blip ist
kein Reboot und verlangt kein erneutes Scharfschalten.

Eine ungearmte Tür **schweigt**: sie wartet, wie beim Stabilitäts-Gate, und
sendet KEIN OPERATE_REJECTED (das ist kein Ablehnungsgrund, sondern ein noch
nicht erfülltes Vorbedingung). Wer also Operate streamt und weder Bewegung noch
Event sieht, hat nie Idle gestreamt.

QUERY + SESSION_CONFIG werden auf der **Host-Link-Seite** beantwortet, unabhängig
vom EtherCAT-Bus — man kann also **ohne/während hochfahrende Drives** abfragen und
konfigurieren; die Config greift, sobald der Regelkreis (Bus) läuft.

```
IDLE ── Quick-Stop aktiv. QUERY jederzeit; SESSION_CONFIG immer, solange nicht
  │     energisiert. Stille ist hier für immer okay (kein Motor-Watchdog).
  │
  ├─► CALIBRATING   desired=Calibrate ∧ Idle-first gearmt ∧ Strom stabil ≥100 ms ∧ Bus gesund
  │       Home → Gravity-Schedule → Fit; das Ergebnis wird
  │       sofort live angewendet (CALIB_DONE) → IDLE; der EINE Flash-Write läuft
  │       unmittelbar danach asynchron (Fehler latcht FAULT(CALIB_FLASH))
  │       Strom stale / desired=Idle / Fault → sofort Quick-Stop → IDLE
  │       (+ CALIB_FAILED, Flash unberührt, Fits verworfen)
  │       EINMAL pro Anschaltzyklus: nach einem erfolgreichen Lauf wird jedes
  │       weitere Calibrate bis zum Power-Reset mit CALIB_FAILED(6) abgewiesen;
  │       abgebrochene Läufe bleiben wiederholbar (es wurde nichts angewendet)
  │
  └─► OPERATING     desired=Operate ∧ Idle-first gearmt ∧ Strom stabil ≥100 ms ∧ Bus gesund
          │          ∧ (Kalibrierung vorhanden ∨ gravity_comp=OFF) ∧ Fault-Latch frei
          │          (Eintritt: CiA402-Enable + Gain-Ramp von 0, ~3 s)
          │
          ├─ desired=Idle ────► STOPPING-Flag: Referenzen bremsen (OTG),
          │                     |q̇| < ε oder 2 s Timeout → Quick-Stop → IDLE
          │                     (Stopp-Kategorie 2: kontrolliert, dann Bremse;
          │                      EINBAHN: ein Rückflip auf Operate bricht den
          │                      Stopp nicht ab — Wiedereintritt nur durch die Tür)
          ├─ Strom >20 ms stale ► sofort Quick-Stop → IDLE + FAULT-LATCH
          │                     (WATCHDOG_TRIPPED, fault_bits b5; Kategorie 0/1 —
          │                      die Drives bremsen aus jeder Geschwindigkeit, das
          │                      ist der validierte Pfad). Rückweg = Fault-Quittung:
          │                      Idle streamen, dann neu operieren.
          └─ Fault (Bus/Drive/Sensor) ► Quick-Stop → IDLE + FAULT-LATCH
```

**Fault-Latch:** gesetzt bei Fail-Silent-Trip, Drive-Fault/-Dropout, Bus tot,
anhaltend unplausiblen Sensoren, Flash-Fehler — **und beim Motor-Watchdog-Trip**
(`fault_bits` in TELEMETRY).
Solange gesetzt: kein Operate/Calibrate. Gelöscht, wenn die Ursache weg ist UND
der Host `desired=Idle` streamt (explizite Quittung) — DAS ist der Nachweis, dass
der Host den Fault gesehen hat. Es gibt nichts zu invalidieren und nichts neu zu
holen; wer weiter blind Operate streamt, kommt schlicht nicht durch die Tür.

**Motor-Watchdog** ist eine Eigenschaft der energisierten Zustände. Er **latcht
wie jeder Fault** (seit 2026-07-17): der Arm wurde gestoppt, OHNE dass der Host
darum gebeten hat — genau wie bei einem Fault, also derselbe Rückweg (Ursache weg
+ `desired=Idle` streamen). Vorher war er "kein Fault": die Maschine fiel nach
IDLE und derselbe Strom, der weiter Operate wollte, qualifizierte sich nach ~100 ms
von allein neu. Ein stotternder Host stoppt damit nicht, sondern **zykelt**
enable→trip→bremse→enable mit einigen Hz — auf der Hardware ein ruckelnder Arm.
Ein hartnäckiger Operate-Strom bekommt jetzt ein lautes
OPERATE_REJECTED(fault-latched) statt Schweigen. Timeout =
`WATCHDOG_CYCLES × stream_divider` (Takte), robot-seitig hart geklemmt auf
**4–300 ms**; 250 Hz × 5 = die eingefrorenen 20 ms. **`WATCHDOG_CYCLES` = 5 ist
eine Konstante der FIRMWARE** (`legatus-controller/host_link.rs`), kein
Protokollfeld (2026-07-19 entfernt): der Watchdog ist eine Zusage dieser Maschine,
keine Komforteinstellung des Streamers — und steht deshalb bewusst nicht im
geteilten Protokoll-Crate, das auch der Client kompiliert.
Ratenrelativ bleibt er trotzdem — wer schneller streamt, verspricht damit, auch
schneller zu sein, und bekommt die kürzere Frist (5 ms bei 1 kHz). Die 300-ms-Decke ist die bewusst akzeptierte maximale
Blindzeit der Langsam-KI-Raten (10 Hz: 200–300 ms; tiefere Raten gibt es
deshalb nicht — Verbindungsverlust muss in Sekundenbruchteilen erkannt sein). Die Referenz-Brems-Schwelle des Controllers folgt dem
Session-Watchdog (sonst würden langsame Streams zwischen den Paketen bremsen).
Preis akzeptiert: jeder Stream-Abriss kostet Re-Enable + 3-s-Ramp. Alle
messenden Safety-Schichten (Wände, Guard, Clamp) laufen davon unberührt intern
mit 2 kHz.

**Kein Steifigkeits-Governor (entfernt).** Der Robot regelt kp NICHT
selbsttätig herunter, wenn ein Gelenk schwingt — was du an Steifigkeit
kommandierst, bekommst du. Posen, die das Getriebe entlasten, lassen die
abtriebsseitige Lastmode (√(kp/J), J4 ≈ 6,8 Hz) nahezu ungedämpft, und
Getriebewelligkeit kann sie aufschaukeln; das Mittel dagegen ist der
per-Gelenk-`scale` im COMMAND (kp linear, kd mit √scale) bzw. das
`gain_derate` der SESSION_CONFIG — also eine Entscheidung des Hosts, nicht
eine stille Korrektur des Roboters. `state_flags` b4 ist damit FREI.

**Seq-Handling:** COMMAND akzeptiert, wenn `seq` neuer als das letzte akzeptierte
ist (wrapping-Vergleich). Der Merker wird beim Stale-Trip zurückgesetzt — ein neu
gestarteter Host (seq=0) läuft nach spätestens 20 ms Stille wieder.

## 3. Nachrichten

Gemeinsamer Header (4 B): `magic[2] = "LG"`, `version u8 = 1` (= MAJOR, §0),
`msg_type u8`.
Host→Robot: COMMAND 0x01, QUERY 0x02, SESSION_CONFIG 0x03, DRIVE_SERVICE 0x05.
Robot→Host: TELEMETRY 0x81, INFO 0x82, CONFIG_ACK 0x83, SERVICE_ACK 0x85.
Alles LE, exakte Länge.

0x04/0x84 (CONNECT/CONNECT_ACK) sind **zurückgezogen** und werden vom Parser
verworfen (und bewusst nicht neu vergeben). Die Nonce-Bytes in COMMAND und INFO (jeweils Offset 8..12) bleiben als
**reserviert, null** stehen: so ändert sich keine Länge und kein nachfolgender
Offset. Ein alter Client, der dort noch eine Nonce hineinschreibt, wird schlicht
ignoriert (sein Command gilt trotzdem).

### COMMAND (0x01, Host→Robot, 250 Hz, 240 B)

| Offset | Feld | Typ |
|---|---|---|
| 0 | Header | 4 B |
| 4 | seq | u32 |
| 8 | reserviert | u32 = 0 (war: nonce) |
| 12 | desired_mode | u8 (0 Idle, 1 Operate, 2 Calibrate) |
| 13 | flags | u8 = 0 (reserviert) |
| 14 | reserviert | u16 = 0 |
| 16 | left: pos[7], vel[7], τ_ff[7], scale[7] | 112 B (f32) |
| 128 | right: dito | 112 B |

`scale[k] ∈ [0,1]` ist die Steifigkeits-Skala PRO GELENK (→ §4; die Tür mappt
jedes Gelenk unabhängig, keine Querkopplung). Der nicht verbundene Arm wird
ignoriert (der Robot kennt `CONNECTED_SIDE`).

Jedes wohlgeformte COMMAND wird angenommen — es gibt kein Token zu prüfen. `desired
= Idle` ist dabei zugleich das Scharfschalten der Idle-first-Tür (§2).

### TELEMETRY (0x81, Robot→Host, 250 Hz, 253 B)

| Offset | Feld | Typ |
|---|---|---|
| 0 | Header | 4 B |
| 4 | tick | u32 (2-kHz-Takt) |
| 8 | state | u8 (0 Idle, 1 Operating, 2 Calibrating) |
| 9 | state_flags | u8 (b0 stopping, b1 fault_latched, b2 calib_present, b3 bus_healthy; b4 frei) |
| 10 | fault_bits | u16 (b0 BUS_DEAD, b1 DRIVE_FAULT, b2 DRIVE_DROPOUT, b3 SENSOR, b4 CALIB_FLASH) |
| 12 | last_cmd_seq | u32 (Echo → Host misst RTT/Verlust) |
| 16 | cmd_age_ticks | u16 |
| 18 | reserviert | u16 |
| 20 | evt_seq | u32 |
| 24 | evt_code | u8, +1 B Pad |
| 26 | evt_detail | u16 |
| 28 | left: q[7], q̇[7], τ_cmd[7], τ_act[7] | 112 B (f32) |
| 140 | right: dito | 112 B |
| 252 | calib_progress | u8, Prozent 0..100 — nur waehrend CALIBRATING, sonst 0 |

`calib_progress` ist das einzige ehrliche Fortschrittssignal eines mehrminuetigen
Laufs: das Posen-Schedule (der lange Teil, mit echtem Index) belegt 1..95, der
anschliessende inkrementelle Fit meldet 97. Ohne das ist ein 15-Minuten-Lauf von
einem Haenger nicht zu unterscheiden.

(Bis 2026-07-18 standen hier `tau_ext_left/right` — ein grober Extern-Moment-
Schätzer, der die identifizierte Reibung aus dem gemessenen Moment herausrechnete.
Er ist mit der Reibungsidentifikation ENTFALLEN.)

**Events** (latest-only, reitet in jeder TELEMETRY bis ersetzt; Host dedupliziert
per `evt_seq`): 1 WATCHDOG_TRIPPED, 2 FAULT_LATCHED (detail=fault_bits),
3 FAULT_CLEARED, 4 CALIB_DONE, 5 CALIB_FAILED (1 Strom-Abriss, 2 Fit schlecht,
3 Flash, 4 Host-Abbruch via desired=Idle, 5 reserviert, 6 bereits in diesem
Anschaltzyklus kalibriert — Rekalibrierung erst nach Power-Reset), 6 OPERATE_REJECTED (Bitmaske: 1 keine
Kalibrierung, 2 Bus, 8 Fault-Latch, 16 Antriebsdienst läuft; Bit 4 war Nonce und
ist zurückgezogen),
7 CONFIG_APPLIED, 8 CONFIG_REJECTED.
Dauerzustände (Fault-Ursachen) stehen zusätzlich persistent in `fault_bits`.

### QUERY (0x02, 8 B) → INFO (0x82, 237 B)

QUERY: Header + `token u32`. **READ-ONLY** — antwortet jederzeit (auch ohne Bus,
aus dem Boot-Template) und verpflichtet zu nichts. INFO echot das Token und
liefert die LIVE-Config: drives-off patcht der Host-Link die config-abhängigen
Felder (Derates, Rate, Watchdog, gravity_comp und die daraus folgenden
kp/kd/v_max) ins Boot-Template, drives-on schreibt der Serve-Loop dieselben Werte:

| Offset | Feld |
|---|---|
| 4 | token u32 |
| 8 | protocol_minor u8 (MINOR, §0; MAJOR steht im Header) |
| 9 | reserviert u8 = 0 |
| 10 | capabilities u16 (b0 `CAP_DRIVE_SERVICE`; übrige reserviert = 0) |
| 12 | state u8, state_flags u8, fault_bits u16 |
| 16 | build_id u32 (Firmware-Git-Kurzhash) |
| 20 | model_hash u32 (Hash der RobotSpec — Host verifiziert Modell) |
| 24 | connected u8 (b0 links, b1 rechts), calib_present u8, +2 B Pad |
| 28 | τ_limit[7] |
| 56 | v_max[7] (session-effektiv) |
| 84 | a_max[7] |
| 112 | kp_max[7] (session-effektiv) |
| 140 | kd_max[7] (session-effektiv) |
| 168 | pos_lo[7], pos_hi[7] |
| 224 | gain_derate f32, vel_derate f32 |
| 232 | stream_divider u16, watchdog_ticks u16 (session-effektiv) |
| 236 | gravity_comp u8 (1 = an, 0 = aus/reiner Torque-Mode) |

### SESSION_CONFIG (0x03, 19 B) → CONFIG_ACK (0x83, 23 B)

CONFIG: Header + `token u32` + `gain_derate f32` + `vel_derate f32` +
`stream_divider u16` + `gravity_comp u8`. Angewendet,
solange der Arm NICHT energisiert ist (Limits ändern sich nie unter einem
energisierten Arm) — **host-link-seitig, also ohne Bus** (man kann konfigurieren,
während die Drives aus sind oder hochfahren; die Werte greifen, sobald der
Regelkreis läuft). Kein Token, keine Verbindung nötig. Das Ergebnis ist
**klebrig** bis zum nächsten Reboot (§2). **Teil-Update → idempotent: `0` heißt
bei JEDEM Feld "aktuellen Wert behalten"** (Derates, `stream_divider`;
`gravity_comp` = 0). Das Benennen eines Feldes bewegt also nie ein anderes — was
bei klebriger Config zählt. `0` ist eindeutig, weil es außerhalb jedes gültigen
Bereichs liegt. Zulässig: `gain_derate ∈ [0.1, 1]`, `vel_derate ∈ [0.2, 1]`,
`stream_divider ∈ [2, 200]` (= **1000**..10 Hz, exakt),
`gravity_comp ∈ {0 behalten, 1 an, 2 aus}`.

**gravity_comp = 2 (aus) = reiner Torque-Mode:** der Controller addiert KEINEN
Gravity-Feedforward mehr — die Policy muss den Arm selbst halten. Das ändert nur
das energetisierte Torque-Gesetz; der **Ausfall-Pfad ist unberührt** (Watchdog/
Fault → Quick-Stop → die Eddy-Brake der Drives, ein modell-unabhängiger Dämpfer),
also schwächt der Torque-Mode den sicheren Zustand NICHT. Implementiert als
Nullen der Fit-Confidence im Live-Controller (genau der Faktor, mit dem der
Feedforward multipliziert wird); Masse/erstes Moment bleiben intakt.

ACK: Token-Echo + `status u8` (0 angewendet, 1 nicht-IDLE, 2 außerhalb Bereich) +
die **in Kraft befindlichen** Werte (Read-back: Derates @12/16, stream_divider
u16 @20, gravity_comp u8 @22). Boot-Default: 1.0/1.0, 250 Hz, gravity_comp an
(der Watchdog steht fest bei 5 Zyklen = 20 ms bei 250 Hz).

### DRIVE_SERVICE (0x05, 12 B) → SERVICE_ACK (0x85, 20 B)

Nur bei Robots mit `CAP_DRIVE_SERVICE`. Wartung **eines** Antriebs eines Arms:
Nullpunkt setzen oder kalibrieren. Gedacht für Antriebe, die das selbst können
und deren Host das anstößt (CAN-FD-Arm); ein Robot ohne das Bit verwirft die
Anfrage.

DRIVE_SERVICE:

| Offset | Feld |
|---|---|
| 4 | token u32 |
| 8 | arm u8 (0 links, 1 rechts) |
| 9 | drive u8 (1..7 — ein **Antrieb**, kein Gelenk: die beiden Motoren des Differential-Handgelenks sind Antrieb 6 und 7) |
| 10 | op u8: 0 STATUS, 1 ZERO, 2 CALIBRATE_ENCODERS, 3 CALIBRATE_MOTOR, 4 ABORT |
| 11 | reserviert u8 = 0 |

- **STATUS** meldet den Antrieb und seinen letzten Auftrag, startet nichts.
- **ZERO** speichert die aktuelle Abtriebsstellung als Nullpunkt (im Antrieb),
  startet den Antrieb neu und prüft, dass er danach ~0 liest. **Bewegt nichts.**
- **CALIBRATE_ENCODERS** kalibriert nur die Encoder und behält die gespeicherten
  Motorparameter — das, was ein montiertes Gelenk kann. **Der Antrieb bewegt
  sich:** ein Direktantrieb fährt in beide Anschläge, ein Getriebeantrieb dreht
  seinen Motor mindestens eine Umdrehung je Richtung (bei 1:19 rund ±19° am
  Abtrieb). Dass dieser Weg frei ist, kann das Protokoll nicht prüfen — das ist
  Sache dessen, der es anstößt.
- **CALIBRATE_MOTOR** kalibriert alles (auch Widerstand, Induktivität, …);
  schneller und weiter als die Encoder allein, für eine freie Welle.
- **ABORT** stoppt den laufenden Auftrag **dieses Antriebs** sofort (Neustart des
  Antriebs) — von jedem Host, unabhängig vom Token.

SERVICE_ACK:

| Offset | Feld |
|---|---|
| 4 | token u32 (Echo) |
| 8 | arm u8, drive u8, op u8 (Echo) |
| 11 | status u8: 0 NONE, 1 RUNNING, 2 DONE, 3 FAILED, 4 REFUSED, 5 ABORTED |
| 12 | reason u8 — bei REFUSED: 1 nicht IDLE/Fault gelatcht, 2 BUSY (anderer Auftrag läuft), 3 kein solcher Antrieb / antwortet nicht; bei FAILED: 1 Timeout, 2 Antrieb im Fault (Code in `drive_error`), 3 nicht gespeichert (Zero liest nach Neustart nicht ~0 / Kalibrierung beim Re-Check verworfen), 4 Host verstummt |
| 13 | progress u8 (Prozent, während RUNNING) |
| 14 | drive_state u8 (Zustandscode des Antriebs, 0xFF = keine Antwort) |
| 15 | drive_error u8 (Fehlercode des Antriebs, 0 = keiner) |
| 16 | position f32 (wie der Antrieb sie meldet, rad am Abtrieb, innerhalb ±½ Umdrehung um seinen Nullpunkt — nach ZERO der Nachweis) |

Regeln (`service::ServiceDesk`, für jeden Robot gleich):

- **Ein Auftrag zur Zeit, robot-weit.** Eine Kalibrierung bewegt ihren Antrieb, und
  an einem gekoppelten Gelenk (Differential) ist der andere Antrieb Teil dieser
  Bewegung. Jede weitere Anfrage wird mit BUSY abgewiesen, gleich welcher Antrieb.
- **Nur aus IDLE ohne Fault-Latch.** Solange ein Auftrag läuft, weist die Tür
  Operate/Calibrate ab (OPERATE_REJECTED, Bit 16).
- **Idempotent per Token** wie QUERY/CONFIG: ein neues Token startet einen Auftrag
  (Antwort RUNNING); der Host **wiederholt dasselbe Datagramm** (alle 50–100 ms),
  jede Wiederholung wird mit dem aktuellen Stand beantwortet und startet nichts —
  auch nach dem Ende nicht. Ein neues Token ist ein neuer Auftrag.
- **Die Wiederholungen sind der Totmann einer bewegenden Operation.** Bleiben sie
  länger als ~0,5 s aus, bricht der Robot die Kalibrierung ab (FAILED, Host
  verstummt). ZERO bewegt nichts und wird nicht überwacht.

## 4. Die Gain-Tür — der EINZIGE Ort, an dem aus `scale` Gains werden

Session-Envelope (nur enger als URDF, nie weiter):

```
kp_max_s = gain_derate · kp_max        kd_max_s = gain_derate · kd_max
v_max_s  = vel_derate  · v_max         a_guar   = a_max  (UNVERÄNDERT — die
                                       physische Bremsfähigkeit deratet nicht)
```

Pro Arm-Kommando (`s[k] = scale[k] ∈ [0,1]`, jedes Gelenk unabhängig):

```
kp[k] = s[k] · kp_max_s[k]
kd[k] = max(√s[k], 0.01) · kd_max_s[k]
```

kd hat einen WINZIGEN Boden (1 % des Envelopes, „Luftwiderstand"; per Hand
ertastet über 3 % / 1 % / 0,5 % / 0,8 % — 1 % ist der Sweet Spot): ein perfekt
kompensierter Float (scale 0) würde sonst nach jedem Anstoß endlos weitersegeln.
kp hat KEINEN Boden — scale 0 bleibt positionsfrei. (Der frühere große
Sicherheits-Floor τ/v_max bleibt entfernt — unbenutzbar zäh, und bei kp=0 ist
nichts aufgezogen.)

**Historie des kd-Bodens (zwei HW-Befunde):** Der ursprüngliche
Sicherheits-Boden τ/v_max (~35 % des Envelopes) machte scale-0-Handführen zur
Wirbelstrombremse (J1: 81.7 Nm·s/rad ⇒ ~22 Nm bei 0.27 rad/s) und wurde
ENTFERNT — bei kp=0 ist keine Feder gespannt, das Katapult bleibt durch
Leine (gespeicherte Kraft ≤ τ_limit) + 2×v_max_s-Guard + Wände gebunden. Der
heutige 1-%-Boden ist KEIN Sicherheitsmechanismus, sondern Physik-Hygiene:
ohne ihn segelt ein perfekt kompensierter Float nach jedem Anstoß endlos.

- Fortpflanzung ist automatisch und in sichere Richtung: Wände (v_cap, F_max,
  d_min), Guard (2×v_max_s), OTG und Boxing lesen dieselben Felder des
  (deratenen) `MotionController` — kein zweiter Satz Wahrheit.

## 5. τ_ff-Regeln (Ingestion-Shaping, im Controller)

τ_ff ist ZOH (zwischen zwei Kommandos gehalten). Es darf ein **kompletter
Regler-Ausgang** sein — im reinen Torque-Modus (`gravity_comp=off`, `scale=0`)
ist es der einzige Kraftpfad, und der Host schließt die Schleife selbst.

1. **In den task-Vektor** (arm_prepare), NICHT an den Wänden vorbei — Capsule-
   und Joint-Limit-Fades muten seine schließenden Komponenten automatisch.
2. **Clamp** auf ±τ_limit[k] (volle Autorität; der Gesamt-Clamp gilt ohnehin).
   Das ist die Begrenzung, die das Gelenk schützt — der Betrag, nicht die Rate.
3. **KEINE Ratenbegrenzung.** (Früher: Slew τ_limit/0.1 s, **entfernt
   2026-07-17** — Entscheidung des Nutzers: eine Ratenbegrenzung auf einem
   *Regler-Ausgang* gehört, wenn überhaupt, host-seitig; der Roboter erzwingt sie
   nicht.) Was dafür spricht: der interne PD-Pfad ist ebenfalls unbegrenzt, der
   Stromregler des Drives filtert einen Sprung selbst, und bei τ_limit/0.1 s
   sättigt jeder `kd·q̇`-Term ab ~6 mrad Klingeln bei 8 Hz — τ_ff war damit
   effektiv ein ~3-Hz-Kanal, mit dem keine geschlossene Schleife arbeiten kann.
   **NICHT der Grund** (frühere Behauptung, zurückgezogen): dass dies das
   beobachtete Aufschwingen verursacht hätte. Das war schlichte PD-Auslegung —
   Gains aus dem 2-kHz-Envelope des Roboters in eine 250-Hz-Host-Schleife
   übernommen, wo das nutzbare kd mit der Rate skaliert (kd ≲ 2·J/T).
4. **Richtungs-Fade nahe dem Guard:** die MIT der Bewegung drückende Komponente
   blendet 1→0 über [1.5, 2.0]×v_max_s; bremsendes τ_ff passiert immer. Der
   harte Guard bleibt Backstop, nie der operative Begrenzer (kein Guard-Riding).
5. **Stale/IDLE ⇒ 0**, sofort — ein toter Host kann keine Kraft stehen lassen.
   (Der Session-Watchdog quick-stoppt bei derselben Schwelle ohnehin.)

## 6. Was das Protokoll NICHT kann (Invarianten)

- Es erzeugt nur `HumanoidCommand`-Eingaben; **alle** Safety (Wände, Leine,
  Guard, Sanity, Clamp) liegt dahinter auf dem gemessenen Zustand und liest
  keinen Protokollzustand.
- Limits ändern sich nie im energisierten Zustand (Config nur in IDLE gelatcht).
- Es kann das URDF-Envelope nur verengen (Derates ≤ 1), nie erweitern.
- Kein Kommando kann den Quick-Stop verhindern: Watchdog/Fault führen
  bedingungslos dorthin; der Drive-Dead-Man liegt nochmals darunter.
- Antriebsdienste laufen nur aus IDLE, einer zur Zeit, und schließen das
  Energisieren aus, solange sie laufen.

## 7. Erwogen und VERWORFEN: kartesische (TCP-)Impedanz (2026-07-09)

Als Feel-Test gebaut und HW-erprobt (`control::cartesian` + Bin
`cartesian_hold` — bleiben als Experiment im Baum), aber als Protokoll-Modus
**verworfen**: das Verhalten hat im Handtest nicht überzeugt (zuletzt:
impuls-angeregtes Aufschwingen; Ursache analysiert als Phasenverzug des
τ_ff-Slew-Limiters gegenüber einer 2-kHz-Rückführung — eine Behebung hätte
das eingefrorene τ_ff-Shaping aufgeweicht und wurde nicht gewollt). Das
Protokoll bleibt beim Joint-Space-Kommando (v1). Falls je wiederbelebt:
NICHT über den τ_ff-Kanal injizieren, sondern als nativer Task-Term im
Controller; Rotationsgains im Tool-Frame; Envelope-Tür pro Gelenk.

Ursprünglicher Entwurf (Referenz): Pose-Ziel
(Position + Quaternion) + diagonale kartesische Steifigkeit `scale_cart[6]`
(3 Translation, 3 Rotation), auf dem MCU als `τ_task = Jᵀ·(K_x·Δx − D_x·ẋ)`
gerendert (nie invertiert; Gelenk-Gains können das nicht ausdrücken —
`K_q = Jᵀ·K_x·J` ist posenabhängig und gekoppelt). Kommt als neue
COMMAND-Variante/Versions-Bump; braucht zusätzlich: kartesische Leine
(Fehler-Clamp), kartesische Gain-Tür (induzierte Gelenksteifigkeit ≤ validiertes
Envelope), Nullraum-Politik. Der Safety-Unterbau (Wände, Guard, Budget, Clamp,
kd-Boden) ist quellen-agnostisch und bleibt unverändert.

## 8. Implementierungs-Landkarte

| Teil | Inhalt | Ort |
|---|---|---|
| Protokoll | Wire + Parser, Session-FSM, Antriebsdienst-Logik, Session-Config, Client-Kern, blockierender Host-Client (`std`) | **dieses Repo** (`ruvion-protocol`) |
| Gain-Tür, τ_ff-Shaping | Robot-seitig, braucht den Regler | `ruvion-robotics` (`protocol::gains`, `control/controller.rs`) |
| Python-Bindung | Host-Client für Python | `ruvion-robotics/python` |
| EtherCAT-Arm | UDP-Task + Supervisor/2-kHz-Loop | `ruvion-hardware`: `legatus-controller/src/host_link.rs`, `bus.rs` |
| CAN-FD-Arm | UDP-Task, Antriebsdienste über den CAN-Bus der Treiber | `ruvion-robot-driver/firmware` (in Arbeit) |
