# REPORT

## Co jsem si vybral a proč

Téma: **počítač z relé** – 4bitová sčítačka postavená z cívek a kontaktů, odsimulovaná
na úrovni skutečného obvodu, s animací cvakajících relé v terminálu.

První nápad (měření informace v české diakritice) jsem na pokyn zadavatele opustil. Relé
jsem zvolil proto, že:

- sedí do profilu zadavatele (mikroelektronika, staré techniky, věci, které opravdu fungují),
- neopakuje dřívější experimenty – ty se věnovaly 74HC čipům, Z80, Spectru, diskům,
  jednočipovým počítačům, ale ne reléové logice,
- je ověřitelné: na konci není dojem, ale úplná pravdivostní tabulka proti aritmetice.

## Historický kontext (ověřené údaje)

Reléové počítače nejsou kuriozita, ale skutečná etapa vývoje:

- George Stibitz postavil v roce 1937 na kuchyňském stole demonstrační reléovou sčítačku
  („Model K“). Bellovy laboratoře pak dokončily reléový kalkulátor Model I (1939) s 450
  relé a deseti křížovými přepínači. V září 1940 byl poprvé dálkově ovládán přes teletyp
  z konference v Dartmouthu – šlo o první dálkový přístup k počítači.
- Konrad Zuse dokončil Z3 v roce 1941; měl kolem 2 600 relé (600 aritmetika,
  2 000 paměť), 22bitové slovo a pracoval na 5–10 Hz. Byl to první funkční
  programovatelný automatický počítač.
- Harvardský Mark I (1944) používal kolem 3 500 relé.

Relé tedy umí logiku i paměť – jen pomalu a s cvakáním.

## Co vzniklo

Složka `relay/`:

- `relay/relay.py` – simulátor reléových obvodů na úrovni kontaktů a z něj postavený
  4bitový ripple-carry sčítač, vyčerpávající testy a ASCII animace.
- `relay/README.md` – popis modelu, topologie a spuštění.

### Model

Obvod je síť pojmenovaných uzlů. Relé má cívku mezi dvěma uzly a kontakty NO/NC.
Sepnuté kontakty jsou vodiče; cívka ani zátěž mezi svými svorkami nevedou. Pro daný
stav relé se sjednotí uzly spojené sepnutými kontakty (union-find) a relé je pod proudem
právě tehdy, když `VCC` dosáhne na jednu svorku cívky a `GND` na druhou. Stavy se
přepočítávají do pevného bodu (limit 200 iterací, opakující se stav se ohlásí jako
oscilace).

### Topologie

Hradla složená z relé a kontaktů: NOT (1 relé), AND (2), OR (2), XOR (2). Každé hradlo
se testuje přes všechny kombinace vstupů. Z hradel je složena úplná sčítačka
(`S = A xor B xor Cin`, `Cout = (A and B) or (Cin and (A xor B))`) a čtyři tvoří
4bitový ripple-carry sčítač.

### Ověření (vlastní spuštění, ne jen tvrzení subagenta)

```text
GATES OK
ADDER OK 512/512
TOTAL RELAYS 40
```

Test porovnává všech 512 kombinací (16 × 16 hodnot A, B × přenos) s běžnou aritmetikou
`a + b + Cin`, nikoli s vlastním vzorcem obvodu – jde tedy o nezávislou kontrolu.
Na bit připadá 10 relé (2× XOR, 2× AND, 1× OR), celkem **40 relé**.

Demo pro `A = 7`, `B = 5`, `Cin = 0` vypíše pět kroků šíření signálu a skončí
`7 + 5 = 12`.

### Jak hluboko se šíří přenos

Ze solveru jde vytáhnout i počet kroků do ustálení (proxy pro zpoždění):

- průměr přes 512 kombinací: **4,13 kroku**,
- nejhorší případ: **9 kroků** pro `0 + 15 + 1` – přenos se proplazí všemi čtyřmi bity.

Ripple-carry je tedy vidět i v číslech: průměr je krátký, ale nejhorší případ je víc než
dvojnásobný. Přesně to je důvod, proč se v reálných strojích přenos urychluje.

```text
--- step 5 ---
  b0.x1.K1[O] b0.x1.K2[O] ...
  ...
7 + 5 = 12
```

## Druhá fáze: paměť a stroj

`relay/machine.py` rozšiřuje sčítačku na malý akumulátorový stroj:

- **Reléová paměť na úrovni kontaktů:** SR latch se samodržením (3 relé), průhledný
  D latch s enable (5 relé), 4bitový registr se společným LOAD.
- **Stroj:** 4bitová sčítačka z první fáze je datová cesta, dva 4bitové registry
  drží akumulátor A a čítač C, program `3 * 5` počítá opakovaným sčítáním
  (`LDI 0; ADD 3; DEC C; JNZ C 1; OUT; HLT`).
- **Poctivě přiznaný kompromis:** hodiny, řídicí jednotka a propojení registrů se
  sčítačkou jsou v Pythonu; veškerá aritmetika ale opravdu prochází reléovou
  sčítačkou a každý zápis do registru reléovým registrem (solver se seeduje
  předchozím stavem, takže latche drží mezi cykly).

Ověřeno vlastním spuštěním:

```text
LATCH OK
D_LATCH OK
REGISTER OK
PROGRAM OK 15
TOTAL RELAYS 80 (adder 40 + registers 40)
```

`--test` je vyčerpávající: 8 případů SR latche (včetně reset-dominantního S = R = 1),
8 případů D latche (včetně držení) a pro každou hodnotu registru všech 16 kombinací
LOAD i držení s jinými daty. Trace programu se porovnává s obyčejnou emulací v Pythonu.
`--run` skončí `3 * 5 = 15`.

## Druhá fáze: schema

`relay/schematic.py` generuje `relay/schematic.svg` – kresbu sčítače na úrovni hradel:
čtyři bloky FA 0–FA 3 (každý 2× XOR, 2× AND, 1× OR, 10 relé), vstupy A0–A3, B0–B3,
Cin, výstupy S0–S3 a Cout, řetěz přenosů c1–c3 a legendu s cívkou a spínacím kontaktem.
Layout je tabulka konstant, ne ručně psané souřadnice.

Ověřeno vlastním spuštěním: `WROTE relay/schematic.svg`, `SIZE 9905 bytes`,
`ELEMENTS 66`, `SVG OK`. Nezávisle jsem SVG naparsoval (`xml.etree`) a zkontroloval
kódové body – české znaky jsou v souboru správně UTF-8 (`é` = U+00E9, `č` = U+010D);
dřívější „mojibake“ v konzoli byl jen kódování terminálu, ne souboru.

## Třetí fáze: zpoždění a hazardy

`relay/timing.py` přidává k reléovému modelu skutečný čas: každé relé má zpoždění
přitažení (3 takty) a odpadu (2 takty), síť se simuluje po taktech a hledají se
zákmity. Prošel jsem všech 512 vstupních stavů sčítačky a všech 9 jednobitových změn
= 4 608 přechodů.

Ověřeno vlastním spuštěním:

```text
TIMING OK
TRANSITIONS 4608
GLITCHES 512 (11.11%)
MAX SETTLE 27 ticks
```

Každý přechod nakonec sedí na aritmetiku; hazardy jsou jen přechodové. Nejhorší
příklad `A=1 B=15 Cin=1 -> A=0 B=15 Cin=1`: starý výstup 17, nový 16, ale během
přechodu pulzují S1, S2, S3 a Cout na chvíli spadne na 0 – než se řetěz přenosů
ustálí. Tabulka po taktech a histogram délky ustálení jsou ve výstupu skriptu.

Tohle je přesně ten jev, kvůli kterému se v historických strojích s přenosem
bojovalo: kombinační logika je „správná“ jen v ustáleném stavu.

## Třetí fáze: hodiny a čítač

`relay/clock.py` dodává stroji to, co mu chybělo – pohyb:

- **Reléový bzučák** jako oscilátor: relé K s vlastním NC kontaktem v obvodu cívky.
  Simuluje se po taktech (ne pevným bodem, protože obvod z principu nikdy nesedí):
  přitažení za 3 takty, odpad za 2 → perioda **5 taktů**. Druhá dvojice zpoždění
  (2, 4) dá periodu 6. Po uvolnění START relé trvale odpadne.
- **4bitový čítač**: čtyři T klopné obvody složené z master-slave dvojic D latchů
  (12 relé na bit, celkem **48**), každý další stupeň taktovaný sestupnou hranou
  předchozího bitu. Sekvence po 16 pulzech: 0, 1, …, 15, 0.
- **Lampová tabulka**: `[O][ ][O][ ] = 5` a přehled všech 16 hodnot.

Ověřeno vlastním spuštěním: `CLOCK OK  period = 5 ticks`, `COUNTER OK 0..15..0`,
`PANEL OK`. Celkem 49 relé (bzučák 1 + start + čítač 48).

Poctivé výhrady: bzučák není propojen s taktem čítače (dvě nezávislé časové osy),
čítač nemá reset a před ověřením se musí synchronizovat do nuly, lampy mají
nejnižší bit vlevo (jak chtělo zadání příkladu).

## Čtvrtá fáze: reléový sekvencer

`relay/sequencer.py` nahrazuje Pythonovské `if/elif` ve stroji reléovou řídicí
jednotkou. Program zůstává pevný (`LDI 0, ADD 3, DEC C, JNZ C 1, OUT, HLT`).

- **Stavový kruh:** šest one-hot SR latchů (stavy LDI, ADD, DEC, JNZ, OUT, HLT),
  zdvojených do master/slave bank, aby jeden STEP pulz posunul právě jeden stav
  bez kaskády.
- **Větev JNZ:** čtyři snímací relé čtou bity C, přes sérii NC kontaktů budí cívku
  `CZ`; `CZ` je pod proudem právě když `C == 0`. Rozhodnutí o skoku je tedy kontakt,
  ne Python.
- **Dekodér:** `A_LOAD`, `C_LOAD`, `ADD_EN`, `DEC_EN`, `HALT`, `LDI_EN`, `OUT_EN`
  z kontaktů stavových relé.

Ověřeno vlastním spuštěním:

```text
SEQUENCER OK 15
CONTROL MATCH
TOTAL RELAYS 127
MACHINE RELAYS 80  SEQUENCER RELAYS 47
```

`CONTROL MATCH` znamená, že trace `(stav, A, C)` reléového sekvenceru sedí na
`machine.emulate` i `machine.run_program`; `--run` končí `3 * 5 = 15`.

Poctivé výhrady: takt STEP je stále z Pythonu, propojení datové cesty
(sčítačka ↔ registry) řídí Python – přímé propojení by při LOAD vytvořilo kombinační
smyčku (`A := A + 3` nemá pevný bod), carry flag a OUT jsou v Pythonu a C se
předplňuje při startu.

## Pátá fáze: přímá datová cesta

`relay/full_machine.py` odstraňuje Pythonovské lepení mezi sekvencerem a datovou
cestou. Vstupy sčítačky, D vstupy registrů i LOAD linky jsou reléové kontakty;
jediné, co se budí z Pythonu, jsou taktovací uzly `SEQ.STEP` a `FM.PHASE`
(ověřeno i kontrolou volání `circuit.drive` v kódu).

- **Fáze E** (vyhodnoť): LOAD = 0, sčítačka počítá z `A.q`/`C.q`, výsledek se uloží
  do 5bitového stínového registru.
- **Fáze W** (zapiš): registry se plní ze stínu, ne přímo ze sčítačky – tím
  nevznikne kombinační smyčka `A := A + 3`.
- Carry latch, přepínače vstupů a LOAD linek jsou kontakty.

Ověřeno vlastním spuštěním:

```text
DIRECT DATAPATH OK 15
PHASES OK
TRACE MATCH
TOTAL RELAYS 158
CARRY STRESS OK 15+3 -> A=2 carry=1; 2+3+1 -> A=6 carry=0
```

`TRACE MATCH` sedí na `machine.emulate`, `PHASES OK` dokládá, že E nikdy nemění
A/C a W je mění přesně na stín. `--run` končí `3 * 5 = 15`.

## Pátá fáze: bzučák taktuje čítač

`relay/clocked_counter.py` propojuje oscilátor s pamětí:

- **Detektor hrany** na úrovni kontaktů: `VCC – K.NO – mid – E.NC – PULSE`
  s pull-downy; `E` má zpoždění 1/1, takže `PULSE` je vysoký právě jeden takt
  za periodu. Čítač tak dostane jeden pulz na periodu, ne na každý takt.
- **Reset**: relé `RST` s NC kontaktem v napájení každého SR latche – reset
  vyhraje nad set i držením.

Ověřeno vlastním spuštěním: `CLOCKED COUNTER OK`, `period = 5 ticks`,
`counter sequence: 0, 1, 2, 3, 4, 5, 6, 7, 8`, `RESET OK (first from 9, then all
16 values)`, 51 relé.

Výhrada: bzučák a hranové relé se kroku jí v diskrétním čase a během elektrického
řešení se „zmrazí“; bez toho by solver sepnul K i E současně a žádný pulz by
nevznikl.

## Finální integrace: stroj taktovaný relé

`relay/relay_computer.py` spojuje vše: bzučák přes kontaktní detektor hrany budí
`SEQ.STEP`, jeden invertor dělá `FM.PHASE = NOT STEP`, a dvoufázový zápis se
stínovým registrem běží dál. `Circuit.drivers` je prázdné – žádný uzel taktu už
neřídí Python (ověřeno i grepem na `circuit.drive` v kódu; jediné „pythonovské“
zůstává časování samotného bzučáku, protože zpoždění kontaktů nelze vyjádřit
v okamžitém solveru).

Ověřeno vlastním spuštěním:

```text
RELAY COMPUTER OK 15
CLOCKED BY RELAYS
BUZZER PERIOD 5
PERIODS TO HLT 18
TOTAL RELAYS 161
```

`--run` vypíše 18 period (p00 LDI … p17 HLT) a končí `3 * 5 = 15`. Trace
`(stav, A, C)` sedí na `machine.emulate`.

## Šestá fáze: reset bez seedů

`relay/reset_machine.py` zavírá poslední otevřený krok: stroj jde uvést do známého
stavu bez seedování latchů.

- **Reset na úrovni kontaktů:** jedno relé `RST` s NC kontaktem v sérii s napájením
  každého stavového (K, M) i registrového (A, C) latche. Po dobu RESET jsou všechny
  paměťové latche vynuceny do 0.
- **Start:** `RST.NC` v sérii se všemi `K.NC` budí set vstup latche LDI, takže po
  uvolnění RESET je kruh deterministicky one-hot v LDI a impulz se sám zruší.
- **Bez předplnění čítače:** program počítá nahoru a porovnává: LDI (A=0, C=0) →
  ADD (A+=3) → INC (C+=1) → JNZ5 (dokud C != 5) → OUT → HLT. Porovnání C == 5 je
  kontaktní (`C0 · ¬C1 · C2 · ¬C3`).

Ověřeno vlastním spuštěním:

```text
RESET OK (8 arbitrary states)
NO SEEDS
PROGRAM OK 15
TRACE MATCH
TOTAL RELAYS 128
```

Test injektuje 8 netriviálních stavů (kolem 10 z 20 paměťových latchů nastaveno),
takže reset není vakuový. `--run` končí `3 * 5 = 15` s čítačem 0 → 5.

## Sedmá fáze: analogové hodiny

`relay/analog_clock.py` nahrazuje diskrétní bzučák fyzikálním modelem:

- **Elektricky:** `L di/dt = V − R i` při sepnutém NC kontaktu, `L di/dt = −R i`
  při rozepnutém.
- **Mechanicky:** `m x'' + b x' + k x = c i²` (jednoúčelová kotva, pružina, tlumení).
- **Kontakt:** NC se rozepne při `x ≥ x_open` a sepne při `x ≤ x_close`
  (hystereze). Integrace semi-implicitním Eulerem s `dt = 10 µs`, přechody
  kontaktů interpolované, první dva cykly se zahazují.

Ověřeno vlastním spuštěním:

```text
ANALOG CLOCK OK
PERIOD 5.2887 ms
DUTY 0.4303
CYCLES 16
RELAYS 1
EQUIV TICKS 5.2887
SWEEP OK
```

Jitter periody 0,0735 %, špička proudu 0,108 A, výchylka 0,557 mm. Sweepy jsou
monotónní: R = 50/100/200 Ω → 5,664/5,289/5,090 ms; k = 50/100/200 N/m →
6,668/5,289/4,080 ms. To je fyzikální závislost, kterou diskrétní model s pevnými
3 + 2 takty nemohl ukázat. Poctivé výhrady (jedna volnost kotvy, ideální cívka,
žádné odskakování) jsou v README.

## Sedmá fáze: SVG celého stroje

`relay/machine_schematic.py` generuje blokové schema výsledného počítače
(`relay/machine_schematic.svg`, A4 na šířku): bzučák → hranový detektor → STEP
a invertor → PHASE, sekvencer s kruhem LDI/ADD/DEC/JNZ/OUT/HLT, dekodér, datová
cesta (sčítačka, registry A/C, 5bitový stín, carry latch, E/W blokování), výstupy
a statistika 161 relé / perioda 5 taktů / 18 period do HLT / `3 * 5 = 15`.

Ověřeno vlastním spuštěním: `WROTE relay/machine_schematic.svg`,
`SIZE 16604 bytes`, `ELEMENTS 113`, `SVG OK`; nezávisle naparsováno
(`viewBox 0 0 1123 794`) a zkontrolováno, že soubor neobsahuje náhradní znaky
U+FFFD a české znaky jsou korektní UTF-8.

## Osmá fáze: analogové hodiny ve stroji

`relay/analog_computer.py` nahrazuje diskrétní bzučák analogovým modelem. STEP
vzniká z rozepnutí NC kontaktu (interpolovaný čas přechodu), jedna perioda = jeden
stav stroje, fáze E/W se řeší v pevném bodě 161 reléového obvodu.

Ověřeno vlastním spuštěním:

```text
ANALOG COMPUTER OK 15
CLOCK SOURCE ANALOG
PERIOD 5.2901 ms
PERIODS TO HLT 18
TOTAL TIME 95.2213 ms
TRACE MATCH
MATCHES relay_computer.py (18 periods)
```

Trace sedí na `machine.emulate` i na diskrétní `relay_computer.py`, `--run` končí
`3 * 5 = 15`. Celkový čas teď závisí na fyzice: R = 50/100/200 Ω →
102,03/95,22/91,62 ms (rozdíl R=50 vs R=200 je 10,41 ms). Poctivé výhrady:
ko-simulace na úrovni period, analogový model nezatěžuje stroj a naopak.

## Devátá fáze: reset a analogové hodiny dohromady

`relay/analog_reset_computer.py` spojuje obě poslední části: reset bez seedů
z `reset_machine.py` a analogový takt z `analog_computer.py`.

Ověřeno vlastním spuštěním:

```text
RESET OK
NO SEEDS
ANALOG RESET COMPUTER OK 15
CLOCK SOURCE ANALOG
TRACE MATCH
PERIOD 5.2901 ms
PERIODS TO HLT 18
TOTAL TIME 95.2213 ms
```

`--run` startuje čistě na LDI s A=0, C=0, projde 18 period a končí `3 * 5 = 15`
(A=15, C=5). Celkový čas závisí na fyzice: R = 50/100/200 Ω →
102,03/95,22/91,62 ms. Trace sedí na emulaci programu, reset je ověřen
z libovolných stavů a konstrukce nic neseeduje.

## Desátá fáze: druhý program

`relay/sum_machine.py` dokazuje, že jde o programovatelný stroj, ne jednoúčelový
obvod: druhý program `A = 1+2+3+4+5` s **vlastním** sedmistavovým kruhem
(LDI_A, LDI_C, ADD, INC, JNZ6, OUT, HLT), porovnáním C == 6 kontaktně
(`C1 · C2 · ¬C0 · ¬C3`) a startem bez seedů.

```text
RESET OK (8 arbitrary states)
NO SEEDS
SUM MACHINE OK 15
TRACE MATCH
TOTAL RELAYS 135
```

`--run` končí `1+2+3+4+5 = 15`. Trace sedí na emulaci programu. Stejná
architektura (ring + dekodér + reléová datová cesta) jako u násobení – mění se jen
kruh a porovnání. To je smysl „programovatelnosti“ tady: pevně drátovaný ring na
program, ne mikroprocesor s pamětí instrukcí.

## Jedenáctá fáze: jeden stroj, dva programy

`relay/unified_machine.py` sjednocuje oba programy do jednoho kruhu:

```text
LDI_A -> LDI_C -> ALU -> INC -> BRANCH -> (ALU | OUT) -> HLT
```

Program se volí jedním relé `P`: operand ALU (3 vs C) je skutečný 4bitový reléový
mux, konstanta porovnání (5 vs 6) se přepíná kontakty v rovnostním řetězu.
V exekuční cestě není žádné `if program == ...`; `_execute` čte jen ustálené
hladiny relé.

```text
MULTIPLY MATCH
SUM MATCH
UNIFIED OK
NO SEEDS
TOTAL RELAYS 132
```

`--run multiply` končí `3 * 5 = 15`, `--run sum` končí `1+2+3+4+5 = 15`, oba trace
proti emulaci.

## Dvanáctá fáze: sjednocený stroj pod analogovými hodinami

`relay/unified_analog_machine.py` spojuje zatím nejvíc částí najednou: sdílený
kruh a reléový ROM (`unified_machine.py`), přepínač programu `P`, reset bez seedů
a analogový takt (`analog_reset_computer.py`).

```text
RESET OK
MULTIPLY MATCH
SUM MATCH
NO SEEDS
CLOCK SOURCE ANALOG
UNIFIED ANALOG OK
PERIOD 5.2887 ms
MULTIPLY PERIODS 19
MULTIPLY TIME 100.5113 ms
SUM PERIODS 19
SUM TIME 100.5113 ms
TOTAL RELAYS 134
```

Oba programy dojdou k A=15 (`3 * 5 = 15`, `1+2+3+4+5 = 15`), trace sedí na
emulaci, reset z 8 libovolných stavů vrací start, žádný seed. Celkový čas závisí
na R: 50/100/200 Ω → 107,70/100,51/96,71 ms. Výhrady (bez zpětné vazby mezi
hodinami a strojem, Pythonovské směrování D vstupů) jsou v README.

## Třináctá fáze: reset i do bzučákového stroje

`relay/reset_relay_computer.py` doplňuje reset tam, kde chyběl – do finálního
stroje taktovaného diskrétním bzučákem:

```text
RESET OK (8 arbitrary states)
NO SEEDS
RELAY COMPUTER RESET OK 15
TRACE MATCH
BUZZER PERIOD 5
PERIODS TO HLT 18
TOTAL RELAYS 162
```

`--run` končí `3 * 5 = 15`. C = 5 už není seed: načítá ho mikrooperace LDI
(LOAD čítače rozšířený na `DEC or LDI`, D vstupy C na konstantu 5). Reset maže
všechny latche včetně C a po uvolnění startuje kruh na LDI. Ověřeno i `--run`
z 8 libovolných stavů.

## Čtrnáctá fáze: skutečný instruktážní ROM

`relay/rom_machine.py` nahrazuje dvoucestný mux skutečným ROM: **jeden relay na
bit instrukčního slova**, adresovaný one-hot kruhem, tři programové banky volené
dvěma relé (`P0`, `P1`). Slovo má 15 bitů (`A_LOAD, C_LOAD, ALU_ADD, BRANCH, OUT,
HLT, OP_SRC_C, OP0..3, CMP0..3`), adres je 7, banky 3 → 315 ROM buněk.

```text
ROM OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
NO SEEDS
ROM SIZE 7x15
ROM CELLS 315 (7 addresses x 15 bits x 3 banks)
TOTAL RELAYS 457
```

`--run 1|2|3` končí `3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`. Každý běh
startuje z RESETu bez seedu a trace sedí na emulaci. Tři programy na jednom stroji
s pravým ROM – to je nejsilnější důkaz programovatelnosti v projektu.

## Patnáctá fáze: ROM pod analogovými hodinami

`relay/rom_analog_machine.py` spojuje nejvyšší dosaženou úroveň: 457reléový ROM
stroj se třemi programy, reset bez seedů a analogový takt.

```text
RESET OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
NO SEEDS
CLOCK SOURCE ANALOG
ROM ANALOG OK
PERIOD 5.2887 ms
PROGRAM 1 PERIODS 19
PROGRAM 1 TIME 100.5100 ms
PROGRAM 2 PERIODS 19
PROGRAM 2 TIME 100.5100 ms
PROGRAM 3 PERIODS 13
PROGRAM 3 TIME 68.7700 ms
TOTAL RELAYS 459
```

`--run 1|2|3` končí `3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`. Celkový čas
závisí na R: 50/100/200 Ω → 107,73/100,51/96,71 ms. Výhrady (bez zpětné vazby,
Pythonovské směrování D vstupů) jsou v README.

## Šestnáctá fáze: přímá datová cesta v ROM stroji

`relay/rom_direct_machine.py` odstraňuje poslední velkou simplifikaci – Pythonovské
směrování D vstupů a LOAD linek registrů. `_execute` je no-op; každý D vstup
i LOAD je reléový kontakt. Dvoufázový takt se stínovým registrem (E: stín
transparentní, LOAD = 0; W: stín drží, LOAD = kontrolní signál AND NOT STEP) brání
smyčce `A := A + n`. Vstup A sčítačky je reléový mux `INC ? C.q : (ALU_ADD ? A.q :
GND)`, carry-in je uzemněn (žádný program nepřetéká 4 bity).

```text
RESET OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
NO SEEDS
CLOCK SOURCE ANALOG
DIRECT DATAPATH
ROM DIRECT OK
PERIOD 5.2887 ms
TOTAL RELAYS 484
```

`--run 1|2|3` končí `3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`. Po resetu jsou
z Pythonu buzené jen `RESET`, `ROM.SEL0`, `ROM.SEL1` (boot/konfigurace), žádný
D vstup ani LOAD – tvrzení je součástí testu.

## Sedmnáctá fáze: reléový výběr banky a čtvrtý program

`relay/rom_direct_machine.py` rozšířen na čtyři programy a 2bitový **reléový
registr výběru banky**: `ROM.SEL0/SEL1` už nejsou budicí uzly, ale hladiny
latchů. ROM narostl na 7 adres × 15 bitů × 4 banky = 420 buněk.

```text
RESET OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
PROGRAM 4 MATCH
NO SEEDS
CLOCK SOURCE ANALOG
DIRECT DATAPATH
ROM DIRECT OK
PERIOD 5.2887 ms
ROM SIZE 7x15x4
ROM CELLS 420
TOTAL RELAYS 597
```

Čtvrtý program je `EIGHT` = 2+2+2+2 = 8; `--run 1|2|3|4` končí
`3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`, `2+2+2+2 = 8`. Z Pythonu se budí
jen `RESET` a konfigurační vstupy programového registru (`D0`, `D1`, `LOAD`),
které se před během pulzem načtou a pak drží.

## Osmnáctá fáze: carry latch a pátý program

`relay/rom_direct_machine.py` rozšířen o **reléový carry latch**: stín carry
zachytí carry-out ve fázi E, latch ho uloží ve fázi W, carry-in sčítačky čte
`CIN_EN ? carry-Q : GND`. Přibyl 16. bit slova `BRANCH_ON_CARRY`, takže větev
může záviset na přetečení (reléová hladina, ne Python), a pátý program OVERFLOW.

```text
RESET OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
PROGRAM 4 MATCH
PROGRAM 5 MATCH
NO SEEDS
CLOCK SOURCE ANALOG
DIRECT DATAPATH
ROM DIRECT OK
PERIOD 5.2887 ms
ROM SIZE 7x16x5
ROM CELLS 560
TOTAL RELAYS 754
```

`--run 1..5` končí `3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`,
`2+2+2+2 = 8`, `OVERFLOW 10+10 overflow = 4 (carry=1, C=2)`. První čtyři trace
jsou shodné s předchozím stavem. Poznámka: `LDI_A` není taktován sdíleným kruhem
(vlastnost kruhu), takže A startuje na 0 – emulace to reprodukuje a je to
zdokumentované, ne skryté.

## Devatenáctá fáze: LDI_A skutečně taktován

Oprava vlastnosti kruhu: perioda se zpracovávala **E pak W**, a protože K banka
kopíruje M během E, první provedenou instrukcí bylo `LDI_C` a `LDI_A` se jen
vypsal. Řešení: pořadí fází **W pak E** (v W se commitne aktuální stav a M načte
další, v E K zkopíruje M a stín zachytí součet). Beze změny kontaktů.

```text
RESET OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
PROGRAM 4 MATCH
PROGRAM 5 MATCH
NO SEEDS
LDI_A CLOCKED
CLOCK SOURCE ANALOG
DIRECT DATAPATH
ROM DIRECT OK
PERIOD 5.2887 ms
ROM SIZE 7x16x5
ROM CELLS 560
TOTAL RELAYS 754
```

Pátý program: A=4, carry=1, C=2 (A startuje na 0, protože operand `LDI_A` je 0 –
první součet 0+10=10, druhý 10+10=20 → 4 s carry). Emulace je přepočítaná jako
čistý Python model od `LDI_A`, ne přehrávka.

## Dvacátá fáze: soběstačné ROM tabulky

`relay/rom_direct_machine.py` už nemutuje globální tabulky `rom_machine` při
importu – má vlastní pětibankovní `PROGRAMS`, `FIELDS` (16 bitů) a `WORDS`
i vlastní emulaci. `rom_machine` jen čte (`STATES`, základní `FIELDS`).

```text
RESET OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
PROGRAM 4 MATCH
PROGRAM 5 MATCH
NO SEEDS
LDI_A CLOCKED
CLOCK SOURCE ANALOG
DIRECT DATAPATH
SELF CONTAINED
ROM DIRECT OK
PERIOD 5.2887 ms
ROM SIZE 7x16x5
ROM CELLS 560
TOTAL RELAYS 754
```

Nezávisle ověřeno i mimo test: po importu má `rom_machine` banky `[1, 2, 3]`
a lokální modul `[1, 2, 3, 4, 5]`; test navíc kontroluje snapshot před během,
po re-importu i po `importlib.reload`.

## Dvacátá první fáze: skutečný čítač instrukcí

`relay/rom_pc_machine.py` nahrazuje one-hot kruh **3bitovým reléovým program
counterem** s adresovým dekodérem – ROM je adresován jako u stored-program stroje:

- **PC**: 3bitový registr (`d_latch_reset`) s master bankou PCN; increment je
  kontaktní síť (`n0=¬p0`, `n1=p0⊕p1`, `n2=p2⊕(p0∧p1)`), load je mux
  `TAKEN ? BT{i} : n{i}`.
- **Dekodér**: kontaktní 3-na-7 one-hot adresy `ROM.ADDR.0..6`.
- **Slovo ROM**: 19 bitů (16 z `rom_direct_machine` včetně `BRANCH_ON_CARRY`
  + `BT0..BT2`).

```text
RESET OK
PROGRAM 1 MATCH
PROGRAM 2 MATCH
PROGRAM 3 MATCH
PROGRAM 4 MATCH
PROGRAM 5 MATCH
NO SEEDS
CLOCK SOURCE ANALOG
DIRECT DATAPATH
PC COUNTER
ADDRESS DECODER
ROM PC OK
PERIOD 5.2887 ms
ROM SIZE 7x19x5
ROM CELLS 665
TOTAL RELAYS 845
```

`--run 1..5` končí `3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`,
`2+2+2+2 = 8`, `OVERFLOW 10+10 overflow = 4 (carry=1, C=2)`.

## Dvacátá druhá fáze: výběr banky bez driverů

`relay/rom_pc_selector.py` odstraňuje poslední konfigurační drivery: banka se
volí **konstrukčním strapem** – tři relé `RD.PRG.STRAP0..2`, jejichž cívky jsou při
stavbě připájeny na VCC (bit 1) nebo GND (bit 0), a jejich kontakty tvoří
`ROM.PRG.Q0..2`. Žádné `ROM.PRG.D0..2/LOAD` se za běhu nebudí.

```text
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
NO SEEDS
RESET OK
BANK FROM CONTACTS
PC COUNTER
ADDRESS DECODER
DIRECT DATAPATH
CLOCK SOURCE ANALOG
PERIOD 5.2887 ms
TOTAL RELAYS 833
ROM PC SELECTOR OK
```

Nezávisle jsem zkontroloval `Circuit.drivers` po resetu: `['RESET']`, žádný PRG
uzel. `--run 1..5` dávají správné výsledky. Strap je ideální jumper (pro bit 0 jsou
obě svorky cívky na zemi).

## Dvacátá třetí fáze: elektrická vazba hodin a stroje

`relay/coupled_clock.py` už neintegruje hodiny odděleně: sdílené napájení
`V0` se sériovým odporem `Rs`, bzučák i `n` sepnutých cívek stroje tvoří zátěž:

```text
V = (V0 - Rs*i) / (1 + Rs*n/Rcoil)
NC sepnuto: L di/dt = V - R i      NC rozepnuto: L di/dt = -R i
kotva:      m x'' + b x' + k x = c i²
```

`n` se čte z ustáleného stavu stroje po každé fázi. Protože počet sepnutých relé
závisí na fázi i programu, perioda se teď mění podle programu.

```text
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
PERIOD PROGRAM 1 5.3470 ms
PERIOD PROGRAM 2 5.3471 ms
PERIOD PROGRAM 3 5.3453 ms
PERIOD PROGRAM 4 5.3436 ms
PERIOD PROGRAM 5 5.3490 ms
BASELINE 5.2887 ms
DELTA +1.0884 percent
```

Sweep Rs = 0/5/20 Ω → 5,2900/5,3470/5,5621 ms (+0,02/+1,10/+5,17 %). Při Rs = 0 se
reprodukuje nezávislá baseline, s rostoucím Rs perioda roste monotónně.

Poctivá výhrada: rozvrh fází se počítá jednou s nezávislými hodinami a bzučák se
integruje proti pevnému rozvrhu zátěže; smyčka se uzavírá tím, že se spojité
periody vloží zpět do stroje a trace musí vyjít stejně. Není to plná vazba
průběh–stroj krok za krokem.

## Dvacátá čtvrtá fáze: vazba po krocích

`relay/coupled_step_clock.py` uzavírá smyčku úplně: bzučák se integruje po 10 µs
a při **každém** přechodu NC kontaktu se přeřeší reálný stroj s okamžitou zátěží
`n`, bez předpočítaného rozvrhu.

```text
COUPLED STEP OK
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
NO SEEDS
RESET OK
DIRECT DATAPATH
PERIOD PROGRAM 1 5.3369 ms
...
BASELINE 5.2887 ms
DELTA +0.8559 percent
```

Per-step tabulka (program 1) ukazuje skutečnou variaci: `n` ve fázi W 37–77,
periody 5,23332–5,47285 ms, rozptyl 5,21165–5,53922 ms. Kontrolní běh při Rs = 0
dává 5,29000 ms s rozptylem 0,000003 ms – variace tedy pochází z vazby, ne
z numeriky. Trace všech pěti programů zůstávají shodné s emulací.

Poctivé výhrady: 10 otevření na zahřátí hodin, zátěž se aplikuje po přechodech
(prvého řádu v dt), při rozepnutém kontaktu cívka bzučáku volně dobíhá.

## Dvacátá pátá fáze: konvergence v dt

`relay/coupled_convergence.py` ověřuje numerickou konvergenci vazby: stejný test
s dt = 10 µs a 5 µs, porovnání střední periody, rozptylu a maxima rozdílu.

Původní schéma (semi-implicitní Euler, zátěž o krok později) nebylo dt-nezávislé:
program 2 měl relativní rozdíl 0,1646 % (nad tolerancí 0,1 %). Oprava:
**RK4** pro `(i, x, v)`, **kubická Hermite interpolace přechodu** s bisekcí
a přepnutí zátěže i kontaktu přesně v přechodu.

```text
PROGRAM 1 refined: dt=1e-5 5.338314 ms, dt=5e-6 5.338314 ms, diff 5.4e-10 ms
PROGRAM 2 refined: dt=1e-5 5.338921 ms, dt=5e-6 5.338921 ms, diff 5.4e-10 ms
REFINED max relative difference: 0.000000 percent (tolerance 0.1 percent)
ORDER p = 4.01
CONVERGENCE OK
DT INDEPENDENT
```

Naměřený řád 4,01 odpovídá RK4. Kontrola Rs = 0 je plochá (rozptyl 7,8e-6 ms,
rozdíl mezi dt 0,00000 %) a trace obou programů sedí na emulaci při obou dt.

## Dvacátá šestá fáze: spojitá zátěž bez zahřívání

`relay/coupled_continuous.py` odstraňuje dvě zbývající simplifikace:

- **Spojitá zátěž:** agregovaný proud stroje `i_m` se neřídí skokem, ale RL
  zpožděním `tau_m di_m/dt = n·V/Rcoil − i_m` s `tau_m = L/Rcoil = 66,67 µs`;
  napájení `V = V0 − Rs(i + i_m)` platí v každém kroku.
- **Bez zahřívání:** integrace startuje z reset stavu stroje (`PC=0`, `A=C=0`,
  NC sepnuto, `i=x=v=i_m=0`) a taktuje hned od prvního přechodu.

```text
CONTINUOUS COUPLING OK
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
NO SEEDS
NO WARMUP
RESET OK
DIRECT DATAPATH
```

Periody programů 1..5: 5,1370 / 5,1378 / 5,0391 / 5,0949 / 4,9510 ms. První perioda
je pull-in přechod (1,86 ms), takže střední hodnota je pod ustáleným limitním
cyklem (~5,34 ms) a rozptyl je 3,679 ms – to je poctivě reportováno, ne skryto.
`coupled_convergence.py` navíc ověřuje dt-konvergenci spojitého modelu:
max. rozdíl 5,5e-10 ms, `ORDER p (continuous) = 4.01`, `CONVERGENCE OK`,
`DT INDEPENDENT`.

Zbývající simplifikace: `n` je mezi přechody pořád po částech konstantní (stroj
se řeší jen v přechodech), spojitý je proud `i_m`, ne `n`; stroj nemá dynamiku
jednotlivých cívek.

## Dvacátá sedmá fáze: per-coil dynamika

`relay/coupled_coils.py` nahrazuje agregovaný proud `i_m` dynamikou jednotlivých
cívek: každá sepnutá cívka relé je RL člen (`L = 0,1 H`, `Rcoil = 1500 Ω`,
`τ = 66,67 µs`), součet proudů jde do úbytku napájení. Cívky jsou seskupené do
kohort (nově sepnuté startují na 0, odpojené dobíhají); volnoběžné proudy se
slévají do jednoho rozpadového stavu, protože jejich součet splňuje stejnou
lineární rovnici a do `V` vstupuje jen součet.

```text
PER-COIL COUPLING OK
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
NO SEEDS
NO WARMUP
RESET OK
DIRECT DATAPATH
COHORT EXACT
COHORT CHECK program 1: rel error 0.000e+00 over 42 coils
```

Kohortová reprezentace je ověřená proti brute-force simulaci po jednotlivých
cívkách (42 cívek, relativní chyba 0). Periody jsou shodné s agregovaným modelem
(5,1370/5,1378/5,0391/5,0949/4,9510 ms), protože součet proudů splňuje přesně
agregovanou RL rovnici – per-coil zpřesňuje účtování zátěže, ne její součet.
`coupled_convergence.py` navíc: `ORDER p (coils) = 4.01`, `CONVERGENCE OK`,
`DT INDEPENDENT`.

Zbývající simplifikace: stav relé je mezi přechody po částech konstantní
a volnoběžný proud se do úbytku napájení započítává podle zadaného vzorce.

## Dvacátá osmá fáze: volnoběžný proud

`relay/coupled_coils.py` už nezapočítává volnoběžný proud bzučáku do úbytku
napájení: při rozepnutém NC je `V = V0 − Rs·Σ cívek`, při sepnutém
`V = V0 − Rs·(i_bzučák + Σ cívek)`. Volnoběžné proudy dál dobíhají
(`L di/dt = −Rcoil·i`), ale do `V` nevstupují.

```text
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
COHORT EXACT
PERIOD PROGRAM 1 5.1338 ms
PERIOD PROGRAM 2 5.1347 ms
PERIOD PROGRAM 3 5.0361 ms
PERIOD PROGRAM 4 5.0917 ms
PERIOD PROGRAM 5 4.9481 ms
BASELINE 5.2887 ms
DELTA -3.8583 percent
```

Proti předchozímu stavu se periody zkrátily o ~0,06 % (např. 5,1370 → 5,1338 ms):
když NC rozepne, bzučák už nesnižuje napájení, cívky se nabíjejí o něco rychleji.
`coupled_convergence.py`: `ORDER p (coils) = 4.01`, `CONVERGENCE OK`,
`DT INDEPENDENT`.

## Dvacátá devátá fáze: spojité přechody relé

`relay/coupled_transitions.py` modeluje přechody relé spojitě: každá kohorta
sepnutých cívek má kotvu `m x'' + b x' + k x = c_m i²`, kontakt sepne až při
překročení prahu a fáze se commitne, až když všechny měnící se kohorty prahem
projdou. Zátěž se přepne v `t_cross + τ_settle` jako událost uvnitř kroku, takže
RK4 řád zůstává.

```text
CONTINUOUS TRANSITIONS OK
PROGRAM 1 MATCH ... PROGRAM 5 MATCH
NO SEEDS
NO WARMUP
RESET OK
DIRECT DATAPATH
PERIOD PROGRAM 1 5.1444 ms
PERIOD PROGRAM 2 5.1450 ms
PERIOD PROGRAM 3 5.0462 ms
PERIOD PROGRAM 4 5.1044 ms
PERIOD PROGRAM 5 4.9580 ms
BASELINE 5.2887 ms
DELTA -3.6545 percent
```

Doba ustálení kotvy 1,608–1,697 ms (průměr 1,6699), žádná nepřekročila
půlperiodu. `coupled_convergence.py`: `ORDER p (transitions) = 4.00`,
`CONVERGENCE OK`, `DT INDEPENDENT`.

Poctivé výhrady: kohorty místo 833 jednotlivých kotev, jedna settle vlna na fázi
a magnetický koeficient škálovaný (`c_m = 1125 N/A²`) – to je předpoklad, ne
měření.

## Závěr

Za jednu seanci vznikl z jedné otázky („jak vypadá počítač z relé?“) kompletní,
ověřený řetěz od 40reléové sčítačky po 833reléový programovatelný stroj:

- **Aritmetika a paměť:** kontaktní simulátor relé, hradla, 4bitová sčítačka,
  SR/D latch, registry, akumulátorový stroj.
- **Časování:** zpoždění kontaktů a hazardy (11,11 % přechodů), analogové hodiny
  z fyziky cívky, elektrická vazba hodin se strojem, per-coil dynamika, numerická
  konvergence řádu 4.
- **Architektura:** skutečný ROM (7×16×5 buněk), čítač instrukcí s adresovým
  dekodérem, carry latch, strap výběr banky, přímá datová cesta bez Pythonovského
  směrování, reset bez seedů.
- **Programovatelnost:** pět programů (3·5, 1+2+3+4+5, 4·3, 2+2+2+2, přetečení)
  na jednom stroji, každý trace ověřený proti nezávislé emulaci.
- **Artefakty:** 2 SVG schemata, 27 README, `INDEX.md`, `JOURNAL.md`.

Jediný Pythonem buzený uzel finálního stroje je `RESET`. Všechno ostatní je
reléová logika nebo fyzikální model. Zbývající modelové simplifikace jsou
poctivě vypsané v README jednotlivých modulů.

## Co nefungovalo / kompromisy

- Relé je ideální: žádný odpor cívky, žádné odskakování kontaktů. Zpoždění řeší až
  `timing.py` (jednotné inerciální zpoždění přitažení/odpadu), ne základní model.
- Vstupy v testu budí přímo uzly `VCC`/`GND` (drivery), ne další relé – číslo 40 relé
  proto počítá jen logiku, ne vstupní obvody.
- Simulátor umí detekovat zkrat (`SHORT`), ale nepočítá proudy ani tepelné ztráty.
- Animace ukazuje jen stavy relé, ne rozsvícené žárovky výstupů.

## Co bych dělal další hodinu

1. Napojil bych analogové hodiny na stroj (dnes taktuje bzučák v diskrétním
   modelu) a přidal bych reset do finální integrace.
2. Vygeneroval bych SVG schema celého stroje ve větším detailu a třeba podklad
   pro skutečný pájený modul.
3. Porovnal bych počty relé s historickými stroji (Zuse Z3: 600 relé aritmetika
   pro 22bitové slovo) a spočítal, kolik by stál reléový počítač dnes.
