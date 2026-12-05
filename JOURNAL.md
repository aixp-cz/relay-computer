# JOURNAL

## 0. První směr (zamítnut)

Zvažoval jsem měření informace v českých háčcích a čárkách. Zadavatel řekl „jiné téma“,
takže směr opouštím a volím jiný.

## 1. Rozhodnutí: počítač z relé

Nový směr: **postavit a odsimulovat 4bitovou sčítačku z relé** – od reléových kontaktů
až po animované ASCII schema a ověření všech 256 kombinací.

Proč:
- sedí přesně do profilu (mikroelektronika, stará technika, něco, co opravdu funguje),
- je ověřitelné (úplná pravdivostní tabulka proti aritmetice),
- je vizuální (relé „cvakají“ v terminálu),
- není to stejné jako dřívější experiment s 74HC čipy: jde o jinou technologii a jiný
  pohled (mechanické kontakty, cívky, zpoždění).

Pravidla: vývoj deleguji na subagenta, sám navrhuji topologii, ověřuji a píšu výsledky.

## 2. Výsledek první fáze

Subagent vytvořil `relay/relay.py` a `relay/README.md`. Sám jsem spustil testy:

- `GATES OK`, `ADDER OK 512/512`, `TOTAL RELAYS 40`.
- Test porovnává s aritmetikou `a + b + Cin`, ne s vlastním vzorcem obvodu – je to
  nezávislá kontrola.
- Navíc jsem změřil hloubku šíření přenosu: průměr 4,13 kroku, nejhorší 9 kroků
  pro `0 + 15 + 1`.

Model relé je ideální (žádné odpory, odskakování ani mechanická zpoždění); vstupy
v testu budí přímo uzly, takže 40 relé je jen logika. To je v README i REPORTu
popsané jako kompromis.

## 3. Druhá fáze (zbývá čas)

Zadavatel upozornil, že hodinová dotace zdaleka není vyčerpaná. Pokračuji dvěma směry
paralelně, opět přes subagenty:

- **paměť a stroj** (`relay/machine.py`): reléový SR/D latch, 4bitový registr s load,
  akumulátor + sčítačka, malý program s cyklem a podmínkou (3 × 5 = 15), trace.
- **schema** (`relay/schematic.py` → `relay/schematic.svg`): kresba sčítače na úrovni
  hradel, generovaná kódem, s počty relé.

Důvod: sčítačka je jen půlka počítače; paměť dělá z reléového obvodu stroj. A schema
je artefakt, který se dá ukázat, ne jen číst.

## 4. Výsledek druhé fáze

- `relay/machine.py`: SR latch (3 relé), D latch (5), 4bitový registr, akumulátorový
  stroj. Ověřeno: `LATCH OK`, `D_LATCH OK`, `REGISTER OK`, `PROGRAM OK 15`,
  `TOTAL RELAYS 80 (adder 40 + registers 40)`. `--run` končí `3 * 5 = 15`.
- `relay/schematic.py` → `relay/schematic.svg`: 9 905 B, 66 prvků, A4 na šířku.
  Ověřeno vlastním spuštěním i nezávislým naparsováním XML a kontrolou kódových bodů
  (české znaky jsou v souboru správně UTF-8).

Kompromis stroje: hodiny a řídicí jednotka jsou v Pythonu, datová cesta a registrové
zápisy jdou přes relé. Plnohodnotný reléový sekvencer by byl dalším krokem.

## 5. Třetí fáze

Zbývá čas do 16:00, pokračuji dvěma směry:

- **zpoždění a hazardy** (`relay/timing.py`): každé relé dostane zpoždění přitažení
  a odpadu, projdu všechny přechody vstupů sčítačky a hledám zákmity na výstupech.
  Důvod: dosud byl model ideální a „kroky“ byly jen iterace; teď jde o skutečný čas.
- **hodiny a čítač** (`relay/clock.py`): reléový bzučák jako oscilátor, 4bitový čítač
  a lampová tabulka. Důvod: počítač potřebuje hodiny a paměť, které se hýbou.

Oba úkoly jsou opět delegované a ověřím je vlastním spuštěním.

## 6. Výsledek třetí fáze – zpoždění

`relay/timing.py` (zpoždění přitažení 3 takty, odpadu 2 takty) prošel 4 608 přechodů:
`TIMING OK`, `GLITCHES 512 (11.11%)`, `MAX SETTLE 27 ticks`. Nejhorší případ
`A=1 B=15 Cin=1 -> A=0 B=15 Cin=1`: výstup pulzuje S1, S2, S3 a Cout na chvíli spadne,
než se řetěz ustálí. Ustálené hodnoty vždy sedí na aritmetiku.

Zajímavé: ideální model by žádný problém neukázal. Teprve čas odhalil, že ripple-carry
je přechodově špinavý – přesně to je důvod, proč se v historii přenos urychloval.

## 7. Výsledek třetí fáze – hodiny

`relay/clock.py`: bzučák (relé s vlastním NC kontaktem) má periodu 5 taktů (3 + 2);
4bitový čítač ze čtyř T klopných obvodů (48 relé) projde 0…15…0; lampový panel sedí.
Ověřeno: `CLOCK OK`, `COUNTER OK 0..15..0`, `PANEL OK`. Výhrady: bzučák není
propojen s čítačem, čítač nemá reset a před ověřením se synchronizuje do nuly.

## 9. Výsledek čtvrté fáze – sekvencer

`relay/sequencer.py`: reléová řídicí jednotka (one-hot stavový kruh, master/slave,
větev JNZ přes cívku CZ). Ověřeno: `SEQUENCER OK 15`, `CONTROL MATCH`,
`TOTAL RELAYS 127` (stroj 80 + sekvencer 47). Trace sedí na emulaci i na původní
Pythonovský stroj. Takt a propojení datové cesty zůstávají v Pythonu – přiznáno.

Tím je reléový počítač „uvnitř“ hotový: sčítačka, paměť, hodiny, čítač, časování,
schema a řídicí jednotka – vše ověřené vlastním spuštěním.

## 10. Pátá fáze

Pokračuji podle otevřených kroků v REPORTu:

- **přímé propojení datové cesty se sekvencerem** (`relay/full_machine.py`):
  dvoufázový takt (E = vyhodnoť, W = zapiš), aby nevznikla kombinační smyčka
  `A := A + 3`; vstupy sčítačky a LOAD mají být kontakty, ne Python.
- **bzučák → čítač + reset** (`relay/clocked_counter.py`): hrana místo každého
  taktu, reset do nuly z libovolné hodnoty.

Pak bych obojí zkusil sloučit do plně reléově taktovaného stroje.

## 11. Výsledek – přímá datová cesta

`relay/full_machine.py`: vstupy sčítačky, D vstupy i LOAD linky jsou kontakty;
z Pythonu se budí jen `SEQ.STEP` a `FM.PHASE` (ověřeno grepem na `circuit.drive`).
Dvoufázový takt E/W se stínovým registrem láme smyčku `A := A + 3`.
Ověřeno: `DIRECT DATAPATH OK 15`, `PHASES OK`, `TRACE MATCH`, `TOTAL RELAYS 158`,
`CARRY STRESS OK 15+3 -> A=2 carry=1; 2+3+1 -> A=6 carry=0`.

## 12. Výsledek – bzučák taktuje čítač

`relay/clocked_counter.py`: kontaktní detektor hrany (jeden pulz za periodu)
a reset relé v napájení SR latchů. Ověřeno: `CLOCKED COUNTER OK`, perioda 5 taktů,
sekvence 0..8, `RESET OK` z 9 a ze všech 16 hodnot, 51 relé. Bzučák a hranové
relé se během elektrického řešení zmrazují – přiznáno v README.

## 13. Finální integrace

`relay/relay_computer.py`: bzučák taktuje celý stroj. Ověřeno vlastním spuštěním:
`RELAY COMPUTER OK 15`, `CLOCKED BY RELAYS`, `BUZZER PERIOD 5`,
`PERIODS TO HLT 18`, `TOTAL RELAYS 161`. `Circuit.drivers` je prázdné – žádný
uzel taktu neřídí Python (kontrola i grepem na `circuit.drive`). Trace sedí na
emulaci, `--run` končí `3 * 5 = 15`.

Tím je cíl splněný: od jedné sčítačky k reléovému počítači s pamětí, hodinami,
časováním, sekvencerem a schématem – vše ověřené vlastním spuštěním.

## 14. Šestá fáze – reset bez seedů

Poslední otevřený krok z REPORTu: reset stavového kruhu propojený s resetem
čítače. Zadáno `relay/reset_machine.py`: RESET relé s NC kontakty v napájení všech
SR latchů, start kontakt pro první stav, a program počítající nahoru do 5
s porovnáním C == 5 (místo předplnění C), aby stroj nepotřeboval žádný seed.
Ověřím vlastním spuštěním.

## 15. Výsledek – reset bez seedů

`relay/reset_machine.py`: RESET relé s NC kontakty v napájení všech latchů, start
kontakt pro LDI, program počítá nahoru a porovnává C == 5. Ověřeno vlastním
spuštěním: `RESET OK (8 arbitrary states)`, `NO SEEDS`, `PROGRAM OK 15`,
`TRACE MATCH`, `TOTAL RELAYS 128`. `--run` končí `3 * 5 = 15` (C 0 → 5).

Tím jsou zavřené i poslední otevřené kroky z REPORTu kromě analogového časování
a SVG celého stroje.

## 16. Sedmá fáze – poslední dva kroky

Zbývají přesně dva otevřené body, zadávám je paralelně:

- **analogové hodiny** (`relay/analog_clock.py`): RL cívka + mechanika kotvy
  (m x'' + b x' + k x = c i²) + kontakt s hysterezí, integrace po malém dt.
  Důvod: dosud byla perioda daná napevno (3 + 2 takty); teď má vzniknout z fyziky.
- **SVG celého stroje** (`relay/machine_schematic.py`): blokové schema bzučák →
  hrana → sekvencer → dekodér → datová cesta, se statistikou 161 relé.

Ověřím obojí vlastním spuštěním.

## 17. Výsledek – analogové hodiny

`relay/analog_clock.py`: RL cívka + jednoúčelová kotva + kontakt s hysterezí,
integrace po 10 µs. Ověřeno: `ANALOG CLOCK OK`, perioda 5,2887 ms, duty 0,4303,
16 cyklů, jitter 0,0735 %, `SWEEP OK`. Perioda monotónně závisí na R i na k
(např. R 50→200 Ω zkracuje 5,664→5,090 ms) – fyzikální chování, které diskrétní
model s pevnými takty neměl.

## 18. Výsledek – SVG celého stroje

`relay/machine_schematic.py` → `relay/machine_schematic.svg` (16 604 B, 113 prvků,
A4). Blokové schema bzučák → hrana → sekvencer → dekodér → datová cesta se
statistikou 161 relé. Ověřeno: `SVG OK`, `viewBox 0 0 1123 794`, žádné U+FFFD,
české znaky korektní UTF-8.

Tím jsou všechny otevřené kroky z REPORTu zavřené.

## 19. Osmá fáze – analogové hodiny do stroje

Poslední integrace: `relay/analog_computer.py` má nahradit diskrétní bzučák
analogovým modelem a ko-simulovat stroj (jedna instrukce za periodu). Ověřím,
že výsledek je stále `3 * 5 = 15` a že celkový čas závisí na R.

## 20. Výsledek – analogové hodiny ve stroji

`relay/analog_computer.py`: STEP z rozepnutí NC kontaktu, jedna perioda = jeden
stav. Ověřeno: `ANALOG COMPUTER OK 15`, `CLOCK SOURCE ANALOG`, perioda 5,2901 ms,
18 period, `TOTAL TIME 95,2213 ms`, `TRACE MATCH`, `MATCHES relay_computer.py`.
Celkový čas závisí na R: 50/100/200 Ω → 102,03/95,22/91,62 ms.

Tím je i poslední integrace hotová a projekt uzavřený.

## 21. Devátá fáze – reset + analogové hodiny

Zbývá spojit dvě ověřené věci: reset bez seedů (`reset_machine.py`) a analogový
takt (`analog_computer.py`). Zadáno `relay/analog_reset_computer.py`: start bez
seedů, reset z libovolného stavu, program počítající nahoru do 5, hodiny z RL
modelu. Ověřím vlastním spuštěním.

## 22. Výsledek – reset + analogové hodiny

`relay/analog_reset_computer.py`: `RESET OK`, `NO SEEDS`,
`ANALOG RESET COMPUTER OK 15`, `CLOCK SOURCE ANALOG`, `TRACE MATCH`,
perioda 5,2901 ms, 18 period, `TOTAL TIME 95,2213 ms`. `--run` startuje na
LDI s A=0, C=0 a končí `3 * 5 = 15`. Celkový čas závisí na R
(50/100/200 Ω → 102,03/95,22/91,62 ms).

Tím je hotová i poslední kombinace – stroj startuje deterministicky bez seedů
a taktuje ho fyzikální model relé.

## 23. Desátá fáze – druhý program

Aby se ukázalo, že jde o programovatelný stroj a ne jednoúčelový obvod, zadávám
`relay/sum_machine.py`: druhý program s vlastním stavovým kruhem,
`A = 1+2+3+4+5 = 15`, s porovnáním C == 6 a startem bez seedů. Ověřím proti
emulaci.

## 24. Výsledek – druhý program

`relay/sum_machine.py`: `RESET OK (8 arbitrary states)`, `NO SEEDS`,
`SUM MACHINE OK 15`, `TRACE MATCH`, `TOTAL RELAYS 135`. `--run` končí
`1+2+3+4+5 = 15`. Vlastní sedmistavový kruh, kontaktní porovnání C == 6, stejná
architektura jako u násobení – stroj je programovatelný v tom smyslu, že program
je pevně drátovaný ring, ne paměť instrukcí.

## 25. Jedenáctá fáze – sjednocení programů

Další krok: jeden společný kruh a reléový ROM, který přepíná mezi násobením
a součtem (operand 3 vs C, konstanta 5 vs 6). Zadáno `relay/unified_machine.py`;
ověřím oba trace proti emulaci.

## 26. Výsledek – sjednocený stroj

`relay/unified_machine.py`: jeden kruh, program volený relé `P`, operand
i konstanta porovnání přes kontaktní mux. Ověřeno: `MULTIPLY MATCH`, `SUM MATCH`,
`UNIFIED OK`, `NO SEEDS`, `TOTAL RELAYS 132`. `--run multiply` → `3 * 5 = 15`,
`--run sum` → `1+2+3+4+5 = 15`.

## 27. Dvanáctá fáze – sjednocený stroj pod analogovými hodinami

Poslední kombinace: `relay/unified_analog_machine.py` – sjednocený ROM stroj
(sdílený kruh, přepínač P, reset bez seedů) taktovaný analogovým modelem. Ověřím
oba programy end-to-end proti emulaci.

## 28. Výsledek – sjednocený stroj pod analogovými hodinami

`relay/unified_analog_machine.py`: `RESET OK`, `MULTIPLY MATCH`, `SUM MATCH`,
`NO SEEDS`, `CLOCK SOURCE ANALOG`, `UNIFIED ANALOG OK`, perioda 5,2887 ms,
19 period pro každý program, čas 100,5113 ms, 134 relé. `--run multiply` →
`3 * 5 = 15`, `--run sum` → `1+2+3+4+5 = 15`. Celkový čas závisí na R
(50/100/200 Ω → 107,70/100,51/96,71 ms).

Tím jsou spojené všechny dříve ověřené části: ROM, přepínač programu, reset bez
seedů a fyzikální hodiny – a oba programy projdou proti emulaci.

## 29. Třináctá fáze – reset do bzučákového stroje

Zbývá poslední varianta bez resetu: `relay/reset_relay_computer.py` má spojit
diskrétní bzučák (`relay_computer.py`) s resetem a startem bez seedů
(`reset_machine.py`). Ověřím `3 * 5 = 15` z známého stavu.

## 30. Výsledek – reset do bzučákového stroje

`relay/reset_relay_computer.py`: `RESET OK (8 arbitrary states)`, `NO SEEDS`,
`RELAY COMPUTER RESET OK 15`, `TRACE MATCH`, `BUZZER PERIOD 5`,
`PERIODS TO HLT 18`, `TOTAL RELAYS 162` (161 + reset relé). `--run` končí
`3 * 5 = 15`. C = 5 načítá LDI mikrooperace, ne seed; reset maže i C.

Tím má reset každá finální varianta stroje – diskrétní i analogová, s jedním
i dvěma programy.

## 31. Čtrnáctá fáze – skutečný ROM

Dosud byl výběr programu dvoucestný kontaktní mux. Zadávám `relay/rom_machine.py`:
skutečný instruktážní ROM (jeden relay na bit slova, adresovaný kruhem), tři
programy a ověření všech tří trace proti emulaci.

## 32. Výsledek – skutečný ROM

`relay/rom_machine.py`: ROM 7 adres × 15 bitů × 3 banky = 315 buněk, každá buňka
jeden relay adresovaný kruhem. Ověřeno: `ROM OK`, `PROGRAM 1 MATCH`,
`PROGRAM 2 MATCH`, `PROGRAM 3 MATCH`, `NO SEEDS`, `TOTAL RELAYS 457`.
`--run 1|2|3` → `3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`.

## 33. Patnáctá fáze – ROM pod analogovými hodinami

Poslední kombinace: `relay/rom_analog_machine.py` – 457reléový ROM stroj se třemi
programy pod analogovým taktem a s resetem bez seedů. Ověřím všechny tři trace
proti emulaci.

## 34. Výsledek – ROM pod analogovými hodinami

`relay/rom_analog_machine.py`: `RESET OK`, `PROGRAM 1/2/3 MATCH`, `NO SEEDS`,
`CLOCK SOURCE ANALOG`, `ROM ANALOG OK`, perioda 5,2887 ms, 19/19/13 period,
časy 100,51/100,51/68,77 ms, `TOTAL RELAYS 459`. `--run 1|2|3` →
`3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`. Čas závisí na R
(50/100/200 Ω → 107,73/100,51/96,71 ms).

## 35. Šestnáctá fáze – přímá datová cesta v ROM stroji

Zbývá poslední velká simplifikace: D vstupy a LOAD linky registrů v ROM stroji
řídí Python. Zadáno `relay/rom_direct_machine.py` s dvoufázovým taktem
a stínovým registrem (jako `full_machine.py`), aby vše řídily kontakty ROM.
Ověřím tři programy.

## 36. Výsledek – přímá datová cesta v ROM stroji

`relay/rom_direct_machine.py`: `RESET OK`, `PROGRAM 1/2/3 MATCH`, `NO SEEDS`,
`CLOCK SOURCE ANALOG`, `DIRECT DATAPATH`, `ROM DIRECT OK`, perioda 5,2887 ms,
`TOTAL RELAYS 484`. `--run 1|2|3` → `3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`.
`_execute` je no-op; z Pythonu se po resetu budí jen `RESET`, `ROM.SEL0`,
`ROM.SEL1`. Tím zmizela poslední velká simplifikace datové cesty.

## 37. Sedmnáctá fáze – reléový výběr banky a čtvrtý program

Zbývají Pythonem buzené konfigurační uzly `ROM.SEL0/SEL1`. Zadáno: rozšířit
`rom_direct_machine.py` o 2bitový reléový registr výběru banky (SEL jsou kontakty,
ne drivery) a o čtvrtý program. Ověřím všechny čtyři trace.

## 38. Výsledek – reléový výběr banky

`relay/rom_direct_machine.py`: `PROGRAM 1..4 MATCH`, `NO SEEDS`, `DIRECT DATAPATH`,
`ROM SIZE 7x15x4`, `ROM CELLS 420`, `TOTAL RELAYS 597`. `--run 1..4` →
`3 * 5 = 15`, `1+2+3+4+5 = 15`, `4 * 3 = 12`, `2+2+2+2 = 8`. `ROM.SEL0/SEL1` už
nejsou drivery – banku drží reléový registr; z Pythonu zůstávají jen `RESET`
a konfigurační vstupy `ROM.PRG.D0/D1/LOAD`.

## 39. Osmnáctá fáze – carry do datové cesty

Další simplifikace: carry-in je uzemněn. Zadáno rozšíření `rom_direct_machine.py`
o reléový carry latch (LOAD ve fázi W) a pátý program s přetečením, který carry
skutečně použije. Ověřím všech pět trace.

## 40. Výsledek – carry latch

`relay/rom_direct_machine.py`: `PROGRAM 1..5 MATCH`, `NO SEEDS`,
`DIRECT DATAPATH`, `ROM SIZE 7x16x5`, `ROM CELLS 560`, `TOTAL RELAYS 754`.
`--run 5` → `OVERFLOW 10+10 overflow = 4 (carry=1, C=2)`. Carry-in už není
uzemněný: čte reléový latch, větev umí `BRANCH_ON_CARRY`. První čtyři programy
beze změny.

## 41. Devatenáctá fáze – LDI_A skutečně taktován

Zbývá vlastnost kruhu: `LDI_A` se neprovede (K banka kopíruje M během E), A proto
startuje na 0. Zadáno opravit fázování master/slave a znovu ověřit všech pět
trace proti přepočítané emulaci.

## 42. Výsledek – LDI_A taktován

`relay/rom_direct_machine.py`: oprava pořadí fází (W pak E) beze změny kontaktů.
`PROGRAM 1..5 MATCH`, `NO SEEDS`, `LDI_A CLOCKED`, `DIRECT DATAPATH`,
`ROM SIZE 7x16x5`, `TOTAL RELAYS 754`. Pátý program: A=4, carry=1, C=2
(operand LDI_A je 0, takže A startuje na 0). Emulace přepočítána jako čistý model.

## 43. Dvacátá fáze – soběstačné ROM tabulky

Poslední dokumentovaná simplifikace: `rom_direct_machine.py` mutuje tabulky
`rom_machine` při importu. Zadáno přesunout programy a slova do vlastního modulu
a ověřit izolaci (tabulky `rom_machine` beze změny, idempotentní import).

## 44. Výsledek – soběstačné tabulky

`relay/rom_direct_machine.py`: vlastní `PROGRAMS`/`FIELDS`/`WORDS` a emulace;
`rom_machine` jen čte. Ověřeno: `PROGRAM 1..5 MATCH`, `NO SEEDS`, `LDI_A CLOCKED`,
`DIRECT DATAPATH`, `SELF CONTAINED`, `TOTAL RELAYS 754`. Nezávisle: po importu
`rom_machine` banky [1,2,3], lokální [1,2,3,4,5].

## 45. Dvacátá první fáze – skutečný čítač instrukcí

Další architektonický krok: místo one-hot kruhu 3bitový reléový PC
s adresovým dekodérem, aby ROM byl adresován jako u stored-program stroje
(increment, load při skoku, reset). Zadáno `relay/rom_pc_machine.py`; ověřím
pět programů proti emulaci.

## 46. Výsledek – čítač instrukcí

`relay/rom_pc_machine.py`: 3bitový reléový PC (increment, load, reset)
+ kontaktní 3-na-7 dekodér, ROM 7x19x5 = 665 buněk, `TOTAL RELAYS 845`.
Ověřeno: `PROGRAM 1..5 MATCH`, `NO SEEDS`, `PC COUNTER`, `ADDRESS DECODER`,
`DIRECT DATAPATH`. `--run 1..5` dávají správné výsledky.

## 47. Dvacátá druhá fáze – reléový výběr banky bez driverů

Zbývají Pythonem buzené `ROM.PRG.D0..2/LOAD`. Zadáno `relay/rom_pc_selector.py`:
banku volit konstrukčním reléovým selektorem (jumper/strap), žádný PRG uzel
nesmí být driver. Ověřím pět trace a složení `Circuit.drivers`.

## 48. Výsledek – banka z kontaktů

`relay/rom_pc_selector.py`: strap relé místo D registru banky. Ověřeno:
`PROGRAM 1..5 MATCH`, `NO SEEDS`, `RESET OK`, `BANK FROM CONTACTS`,
`TOTAL RELAYS 833`. Nezávisle: po resetu `Circuit.drivers == ['RESET']`,
žádný PRG uzel.

## 49. Dvacátá třetí fáze – elektrická vazba hodin a stroje

Poslední velká simplifikace: analogové hodiny jsou integrované nezávisle, bez
zpětné vazby. Zadáno `relay/coupled_clock.py`: sdílené napájení se sériovým
odporem, zátěž cívek podle počtu sepnutých relé ve fázi, integrace bzučáku
s zatíženým napětím. Ověřím pět trace a změny periody.

## 50. Výsledek – vazba hodin a stroje

`relay/coupled_clock.py`: zátěž cívek podle sepnutých relé, zpětná vazba na
napájení. Ověřeno: `PROGRAM 1..5 MATCH`, `NO SEEDS`, `RESET OK`,
`DIRECT DATAPATH`, periody 5,3436–5,3490 ms podle programu, baseline 5,2887 ms,
`DELTA +1,0884 %`. Sweep Rs 0/5/20 Ω → 5,2900/5,3470/5,5621 ms. Při Rs = 0 se
baseline reprodukuje. Výhrada: rozvrh fází je spočítán jednou a smyčka se uzavírá
ověřením, že vložené periody dají stejný trace.

## 51. Dvacátá čtvrtá fáze – vazba po krocích

Poslední dokumentovaná výhrada: rozvrh fází byl předpočítaný. Zadáno
`relay/coupled_step_clock.py`: integrovat bzučák po 10 µs, při každém přechodu
kontaktu přeřešit stroj s okamžitou zátěží `n` a pokračovat – žádný předpočítaný
rozvrh. Ověřím pět trace a změny periody po krocích.

## 52. Výsledek – vazba po krocích

`relay/coupled_step_clock.py`: při každém přechodu kontaktu se řeší stroj
s okamžitou zátěží. Ověřeno: `COUPLED STEP OK`, `PROGRAM 1..5 MATCH`, `NO SEEDS`,
`RESET OK`, `DIRECT DATAPATH`, periody 5,3310–5,3369 ms, baseline 5,2887 ms,
`DELTA +0,8559 %`. Per-step tabulka: `n` 37–77, periody 5,23332–5,47285 ms,
rozptyl 5,21165–5,53922 ms. Rs=0 kontrola: 5,29000 ms s rozptylem 0,000003 ms –
variace je z vazby, ne z numeriky.

## 53. Dvacátá pátá fáze – konvergence v dt

Numerická kontrola vazby: stejný test s dt = 5 µs vs 10 µs, porovnat periody
a rozptyl, případně zlepšit interpolaci přechodů a aplikaci zátěže. Zadáno
`relay/coupled_convergence.py`; očekávám buď `DT INDEPENDENT`, nebo změřený řád.

## 54. Výsledek – konvergence

Původní Euler schéma: relativní rozdíl až 0,1646 % (program 2). Po přechodu na
RK4 + Hermite interpolaci přechodu a přepnutí zátěže přesně v přechodu:
rozdíl 5,4e-10 ms (~0 %), `ORDER p = 4.01`, `CONVERGENCE OK`, `DT INDEPENDENT`.
Rs=0 kontrola plochá, trace při obou dt sedí.

## 55. Dvacátá šestá fáze – spojitá zátěž, bez zahřívání

Zbývající simplifikace vazby: zátěž skokem mezi přechody a 10 otevření na
zahřátí. Zadáno `relay/coupled_continuous.py`: agregovaná zátěž jako RL zpoždění
`di_m/dt = (n*V/Rcoil - i_m)/tau_m`, integrace bez zahřívání od reset stavu stroje.
`coupled_convergence.py` má navíc ověřit dt-konvergenci nového modelu.

## 56. Výsledek – spojitá zátěž

`relay/coupled_continuous.py`: `CONTINUOUS COUPLING OK`, `PROGRAM 1..5 MATCH`,
`NO SEEDS`, `NO WARMUP`, `RESET OK`, `DIRECT DATAPATH`. Periody 5,1370–5,0391 ms,
první perioda 1,86 ms (pull-in), proto střední hodnota pod limitním cyklem.
`coupled_convergence.py`: spojitý model má max. rozdíl 5,5e-10 ms,
`ORDER p (continuous) = 4.01`, `CONVERGENCE OK`, `DT INDEPENDENT`.

## 57. Dvacátá sedmá fáze – per-coil dynamika

Zbývá agregovaný proud `i_m`. Zadáno `relay/coupled_coils.py`: každá cívka
sepnutého relé vlastní RL proud reprezentovaný kohortami (nově sepnuté startují
na 0, odpojené dobíhají), součet do úbytku napájení. Ověřím pět trace,
dt-konvergenci a shodu kohort s brute-force simulací.

## 58. Výsledek – per-coil dynamika

`relay/coupled_coils.py`: `PER-COIL COUPLING OK`, `PROGRAM 1..5 MATCH`,
`NO SEEDS`, `NO WARMUP`, `RESET OK`, `DIRECT DATAPATH`, `COHORT EXACT`
(brute-force 42 cívek, rel. chyba 0). Periody shodné s agregovaným modelem
(5,1370–4,9510 ms), `ORDER p (coils) = 4.01`, `CONVERGENCE OK`, `DT INDEPENDENT`.
Per-coil zpřesňuje účtování zátěže, součet proudů je matematicky stejný.

## 59. Dvacátá osmá fáze – regrese a volnoběžný proud

Plná regrese všech modulů: 25 modulů `exit=0` (relay 40, machine 80, sequencer 127,
full_machine 158, clocked_counter 51, reset_machine 128, analog_clock, sum 135,
unified 132, rom 457, rom_direct 754, rom_pc 845, rom_pc_selector, clock, timing,
schemata, relay_computer 161, reset_relay_computer 162, analog_computer,
unified_analog, rom_analog, coupled_clock, coupled_step, coupled_continuous).

Další simplifikace: volnoběžný proud bzučáku se započítává do úbytku napájení
i při rozepnutém NC. Zadáno fyzikálně správné chování (`V = V0 - Rs·Σcívek` při
rozepnuto, bzučák jen při sepnuto) v `coupled_coils.py` a `coupled_convergence.py`.

## 60. Výsledek – volnoběžný proud

`relay/coupled_coils.py`: `PROGRAM 1..5 MATCH`, `COHORT EXACT`, periody
5,1338/5,1347/5,0361/5,0917/4,9481 ms, `DELTA -3,8583 %`. Proti předchozímu stavu
~0,06 % kratší (bzučák při rozepnutém NC nezatěžuje napájení). `coupled_convergence.py`:
`ORDER p (coils) = 4.01`, `CONVERGENCE OK`, `DT INDEPENDENT`.

## 61. Dvacátá devátá fáze – spojité přechody relé

Zbývá „stav relé je mezi přechody po částech konstantní“. Zadáno
`relay/coupled_transitions.py`: dynamika kotvy `m x'' + b x' + k x = c i²` pro
kohorty cívek, kontakt sepne při překročení prahu a stav stroje se commitne až po
ustálení relevantních relé. `coupled_convergence.py` má navíc ověřit
dt-konvergenci tohoto modelu.

## 62. Uzavření

Zadavatel požádal o dokončení. Projekt je uzavřený ve stavu 28 ověřených modulů
(plná regrese: 25 modulů `exit=0`, poslední dva po opravě volnoběžného proudu také).
Poslední experimentální větev – spojité přechody relé – běží na pozadí; jakmile
dorazí, ověřím ji a buď doplním, nebo zdokumentuji jako další krok. Nic dalšího
nového už nezakládám.

## 63. Výsledek – spojité přechody relé

`relay/coupled_transitions.py` doběhl a je ověřený: `CONTINUOUS TRANSITIONS OK`,
`PROGRAM 1..5 MATCH`, `NO SEEDS`, `NO WARMUP`, `RESET OK`, `DIRECT DATAPATH`.
Periody 5,1444/5,1450/5,0462/5,1044/4,9580 ms, baseline 5,2887 ms,
`DELTA -3,6545 %`. Doba ustálení kotvy 1,608–1,697 ms, žádná nepřekročila
půlperiodu. `coupled_convergence.py`: `ORDER p (transitions) = 4.00`,
`CONVERGENCE OK`, `DT INDEPENDENT`.

Výhrady: kohorty místo 833 kotev, jedna settle vlna na fázi, magnetický
koeficient škálovaný na 1125 N/A² (předpoklad, ne měření).
