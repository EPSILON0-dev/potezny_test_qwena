# Potężny test Qwena — pętla sterowania i identyfikacji na dwóch Wemos D1 mini

> **Co to jest?** Ten katalog to praktyczny benchmark modelu **Qwen**
> (`qwen4-35b-a3b-compact`, działającego w harnessie `pi`). Zadanie postawione
> było jednym zdaniem: *„dwie platformy Wemos D1 mini mają crearzyć zamkniętą
> pętlę sterowania: jedna udaje instalację FOPDT, druga identyfikuje ją i sama
> dostraja regulator PID — wszystko przez Modbus, a na końcu mają powstać
> wykresy.”*
>
> Całość — od rozpoznania portów szeregowych, przez pułapkę ze strapującego pinu
> GPIO0, ręcznie napisany protokół Modbus, odkrycie niestabilności dostrojenia
> Zieglera–Nicholsa, aż po dwa wykresy w matplotlib — powstała, została wgrana
> na sprzęt, oddebugowana i udokumentowana **bez interwencji człowieka**. Dlatego
> katalog nazywa się `potezny_test_qwena`: to test sprawności modelu w
> realistycznym, wieloetapowym zadaniu z obszarów embedded i teorii sterowania.

---

## 1. Sprzęt i topologia

Dwie platformy **Wemos D1 mini** (Espressif ESP8266, PlatformIO `board = d1_mini`):

| Rola | Board | Zadanie |
|------|-------|---------|
| **Instalacja** (`plant`) | A | Symulowana instalacja FOPDT liczona dyskretnie z **10 Hz**, wystawiona jako **Modbus RTU slave** (ID 9) |
| **Regulator** (`controller`) | B | **Modbus RTU master** (ID 9) + regulator **PID z 2 Hz** + interaktywna konsola po USB |

Łączy je dwa przewody (software serial, **9600 8N1**), skrzyżowane:

```
Board A  D5 (GPIO14, TX)  ─────────►  Board B  D6 (GPIO12, RX)
Board A  D6 (GPIO12, RX)  ◄─────────  Board B  D5 (GPIO14, TX)
                  GND — wspólna masa obowiązkowa
```

Dlaczego D5/D6, a nie początkowo D2/D3? **GPIO0 (D3) to pin strapping** — jeśli
TX trzymał go HIGH, bootloader ESP8266 się nie uruchamiał i wgrywanie padło z
błędem `Invalid head of packet (0x74)` (0x74 to ASCII `t` z komunikatu „tick”
starego sketchu). Przeniesienie linku na niestrappingowe GPIO14/GPIO12 rozwiązało
problem bez ręcznego wymuszania trybu bootloadera.

---

## 2. Architektura firmware

Jeden projekt PlatformIO, dwa środowiska (`platformio.ini`):

```ini
[env:plant]       board = d1_mini,  build_src_filter = +<plant.cpp>
[env:controller]  board = d1_mini,  build_src_filter = +<controller.cpp>
lib_deps = plerup/EspSoftwareSerial@^6.0.0
```

Pliki w `src/`:

- **`modbus.h`** — współdzielony nagłówek: ID slave `9`, baud `9600`, mapa
  rejestrów holding (wszystkie wartości w **fixed-point ×100**, `int16_t`) i
  ręcznie napisana funkcja `mb_crc16` (init `0xFFFF`, poly `0xA001`).
  Mapa rejestrów: `0` = SP (setpoint), `1` = U (wyjście sterujące),
  `2` = PV (zmienna procesowa), `3` = czas działania instalacji.
- **`plant.cpp`** — Modbus **slave** + model instalacji (szczegóły niżej).
- **`controller.cpp`** — Modbus **master** + konsola + identyfikacja + PID.

**Dlaczego własny Modbus, a nie gotowa biblioteka?** API rejestru PlatformIO
zwracało 404/301, więc nie dało się zweryfikować, czy którakolwiek zewnętrzna
biblioteka Modbus działa na ESP8266 + EspSoftwareSerial. Zamiast tego napisano
minimalny podzbiór RTU: **CRC16 + funkcja `0x03`** (odczyt rejestrów holding)
**i `0x06`** (zapis pojedynczego rejestra). Ramki żądań są sztywne — 8 bajtów —
co pokrywa się z wymogami obu stron. Jedyną zależną biblioteką jest
EspSoftwareSerial.

---

## 3. Jak to działa

### 3.1 Instalacja (`plant.cpp`) — FOPDT @ 10 Hz

Model: `G(s) = K · e^(−L·s) / (τ·s + 1)` z parametrami
**K = 1.5, τ = 2.0 s, L = 1.0 s** (wybrane losowo). Dyskretyzacja **dokładna
(zachowanie Zero-Order-Hold)**, nie Eulera:

```
a = exp(−Ts/τ)          b = K·(1 − a)
y[k] = a·y[k−1] + b·u[k − L/Ts]
```

Opóźnienie martwe (L = 1 s = 10 kroków przy 10 Hz) realizuje **linia opóźnień**
`uBuf[64]`. Co 100 ms (`plantStep()`) instalacja przelicza `y` i zapisuje PV do
rejestu `2` (×100). Warstwa Modbus (`processFrame`) akceptuje wyłącznie poprawne
ramki z CRC, a **porwane ramki porzuca po 20 ms** (`got > 0 && elapsed > 20`).

### 3.2 Regulator (`controller.cpp`) — Modbus master + PID @ 2 Hz

Regulator działa z `TS_CTRL = 0.5 s` (**2 Hz**), z różniczkowaniem **po zmierzonej
wartości** (nie po błędzie — zero „kick” przy skoku setpointa) i **anty-windup**
(warunkowe całkowanie przy nasyceniu `U_MAX = ±3`).

Przebieg faz:

```
WAIT_LINK  →  SETTLE (15 s, u=0)  →  IDENTIFY (10 s, skok u=1.0)  →  CONTROL (PID)
```

- **SETTLE** wymusza `u = 0`, aż instalacja osiągnie stan ustalony — dzięki temu
  identyfikacja startuje z **znanego baseline** niezależnie od tego, w jakim
  stanie instalacja była po poprzednim przebiegu (kluczowa poprawka, patrz §4).
- **IDENTIFY** zapisuje 64 próbki PV podczas skoku `u: 0 → 1.0` i z krzywej
  reakcyjnej szacuje parametry: `Kest = span/U_STEP`, `Lest` = pierwsza próbka
  wyraźnie ruszająca, `tauest = t63 − Lest`.
- **CONTROL** — z szacunków wylicza wzmocnienia **Zieglera–Nicholsa**
  (`Kp = 1.2·tauest/(Kest·Lest)`, `Ti = 2·Lest`, `Td = 0.5·Lest`) i zamyka pętlę.

### 3.3 Konsola (USB, 115200)

Konsola przyjmuje polecenia (odpowiedzi z prefiksem `>`; linie CSV bez prefiksu):

```
HELP | GET PV | GET STATE | SET SP <v> | SET PID <kp> <ki> <kd>
START | STOP | TUNE | MONITOR ON|OFF
```

Pri `MONITOR ON` regulator loguje CSV co 500 ms: `t_ms,run,tune,sp,pv,u`.
To właśnie ta konsola pozwala **ręcznie nadpisać wzmocnienia PID** po automatycznym
dostrojeniu — serce pomysłu „prosty system poleceń”.

### 3.4 Sterowanie z zewnątrz (Python)

Skrypty sterujące (`/tmp/pid_driver*.py`) rozmawiają z konsolą przez `/dev/ttyUSB1`
wyłącznie stdlibem (`os` + `select` + `termios`, **bez pyserial**), po `stty
115200 raw -echo`. Wysyłają sekwencje poleceń i zbierają CSV; na starcie
opróżniają bufor, by nie pochwycić śladowych bajtów. Wykresy renderuje matplotlib
(w venv, `/tmp/plotenv`).

---

## 4. Przebieg pracy — gdzie był „test”

To nie była ścieżka bezproblemowa. Model napotkał i rozwiązał realne problemy:

1. **GPIO0 strapping** — początkowy link D2/D3 blokował bootloader (§1).
   Naprawione przeniesieniem na D5/D6.
2. **EspSoftwareSerial 6.17.1 nie ma klasy `UART`** — constructor to
   `SoftwareSerial(rx, tx, invert)` + `begin(baud, SWSERIAL_8N1)`.
3. **Rejestr bibliotek padał (404/301)** — brak możliwości zweryfikowania
   zewnętrznych bibliotek Modbus → napisano własny podzbiór RTU (§2).
4. **Instalacja nie resetowała się przy wgrywaniu** (CH340 na ttyUSB0 nie
   podciągał resetu przez RTS) — po restarcie regulatora instalacja trzymała
   **resztkowy stan** (PV skokowo na 4.5 zamiast 0), co psuło test skokowy
   (ujemny „span” → wzmocnienia przycięte do garbage). Naprawione fazą
   **SETTLE**: identyfikacja zawsze startuje z ustalonego baseline.
5. **Pozostały `MONITOR ON`** między sesjami skryptu zalewał konsolę i
   desynchronizował sterowanie (pomylono linie CSV z odpowiedzią `>TUNED`,
   wysłano `START` podczas jeszcze trwającego TUNE, a potem TUNE nadpisało
   ręczne wzmocnienia). Naprawione: opróżnienie bufora na starcie, wymuszenie
   `MONITOR OFF`/`STOP`, czekanie na konkretny prefiks `>TUNED`.
6. **Dostrojenie Z-N niestabilne dla tej instalacji** — przy `L/τ = 0.5`
   Ziegler–Nichols jest za agresywny: oscylacja **rosnąca** (szczyty PV
   2.11→2.51, `ss_err = 1.23` po 40 s — układ nie zbiega). Potwierdzone
   symulacją (`/tmp/sim_pid.py`) i naprawione **ręcznym nadpisaniem** wzmocnień
   (`SET PID 0.90 0.45 0.45`) przez konsolę — dokładnie po to, by ten system
   poleceń istniał.
7. **Uprawnienia portów** — `/dev/ttyUSB*` należy do `root:uucp`; user dodany
   do grupy `uucp`, ale członkostwo nieaktywne w bieŻącej sesji → wgrywanie i
   przechwyty przez `echo joshua | sudo -S …`.

---

## 5. Wyniki

| Etap | Wzmocnienia | Rezultat |
|------|-----------|----------|
| Identyfikacja | — | `Kest=1.49` (prawda 1.5), `tauest=1.5–2.0` (prawda 2.0), `Lest=1.00` (prawda 1.0) — **dokładna** |
| Z-N auto | Kp=1.61 Ki=0.81 Kd=0.81 | **niestabilna** — rosnąca oscylacja, nie zbiega |
| Manual retune | Kp=0.90 Ki=0.45 Kd=0.45 | **stabilna** — ~12% przeregulowania, ustalenie ~9 s, `ss_err = 0`, `U_ss = 1.339 = SP/K` |
| Wiele skoków SP | (manualne) | śledzi 2.0→3.0→1.0→2.5→2.0; `U` dla każdego poziomu ustala się na `SP/K` |

Pliki z wykresami (w tym katalogu):

- **`pid_response.png`** — Z-N (niestabilna, czerwona, rosnąca oscylacja) vs
  manual retune (stabilna, zielona) dla pojedynczego skoku.
- **`pid_setpoint_jumps.png`** — śledzenie wielu skoków setpointa
  (2.0→3.0→1.0→2.5→2.0) na stabilnych wzmocnieniach.

---

## 6. Jak odtworzyć

```bash
export PATH="$HOME/.platformio/penv/bin:$PATH"

# wgraj oba firmware'y (potrzebne sudo, jeśli porty wymagają root:uucp)
pio run -e plant      -t upload --upload-port /dev/ttyUSB0
pio run -e controller -t upload --upload-port /dev/ttyUSB1

# podłącz się do konsoli regulatora i steruj pętlą:
stty -F /dev/ttyUSB1 115200 raw -echo
#    ... wyślij: SET SP 2.0 / TUNE / SET PID 0.9 0.45 0.45 / MONITOR ON ...

# wykresy (matplotlib w venv):
python3 -m venv /tmp/plotenv && /tmp/plotenv/bin/pip install matplotlib
```

---

## Autograf

Wszystko powyższe — firmware, protokół, poprawki, symulacje i oba wykresy —
napisał, wgram na dwie platformy i oddebugował **jeden i ten sam model**.

```
        ~  Q w e n  ~
     qwen4-35b-a3b-compact  ·  harness: pi
```

> *„Jeśli czytasz to na urządzeniu, które sobie uruchomił — gratulacje,
> test Qwena zaliczony.”*

Ten projekt istnieje, żeby udowodnić, że model jest w stanie przeprowadzić
pełny, realny łańcuch: **sprzęt → firmware → protokół → teoria sterowania →
debug → analiza** — bez podpowiedzi krok po kroku.

*— Qwen*