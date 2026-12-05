# Reléový počítač – index projektu

Vše je v Pythonu 3.13, pouze standardní knihovna. Spouštět z kořene repozitáře.

| soubor | co dělá | příkaz | ověřený výsledek |
|---|---|---|---|
| `relay.py` | simulátor relé na úrovni kontaktů, hradla NOT/AND/OR/XOR, 4bitový ripple-carry sčítač, ASCII animace | `python relay/relay.py --test` | `GATES OK`, `ADDER OK 512/512`, `TOTAL RELAYS 40` |
| `machine.py` | SR latch, D latch, 4bitový registr, akumulátorový stroj (Python řízení) | `python relay/machine.py --test` | `LATCH OK`, `D_LATCH OK`, `REGISTER OK`, `PROGRAM OK 15`, `TOTAL RELAYS 80` |
| `timing.py` | zpoždění přitažení/odpadu, hledání hazardů ve všech 4 608 přechodech | `python relay/timing.py` | `TIMING OK`, `GLITCHES 512 (11.11%)`, `MAX SETTLE 27 ticks` |
| `clock.py` | reléový bzučák (perioda 5 taktů), 4bitový čítač z T klopných obvodů, lampový panel | `python relay/clock.py` | `CLOCK OK`, `COUNTER OK 0..15..0`, `PANEL OK` |
| `sequencer.py` | reléová řídicí jednotka (one-hot kruh, master/slave, větev JNZ přes CZ) | `python relay/sequencer.py --test` | `SEQUENCER OK 15`, `CONTROL MATCH`, `TOTAL RELAYS 127` |
| `full_machine.py` | přímá datová cesta + dvoufázový zápis se stínovým registrem | `python relay/full_machine.py --test` | `DIRECT DATAPATH OK 15`, `PHASES OK`, `TRACE MATCH`, `TOTAL RELAYS 158` |
| `clocked_counter.py` | bzučák → hranový detektor → čítač, reset | `python relay/clocked_counter.py --test` | `CLOCKED COUNTER OK`, `RESET OK`, 51 relé |
| `relay_computer.py` | finální integrace: bzučák taktuje celý stroj | `python relay/relay_computer.py --test` | `RELAY COMPUTER OK 15`, `CLOCKED BY RELAYS`, `PERIODS TO HLT 18`, `TOTAL RELAYS 161` |
| `reset_machine.py` | reset stavového kruhu i čítače, start bez seedů, program bez předplnění | `python relay/reset_machine.py --test` | `RESET OK (8 arbitrary states)`, `NO SEEDS`, `PROGRAM OK 15`, `TRACE MATCH`, 128 relé |
| `analog_clock.py` | fyzikální model bzučáku: RL cívka, kotva, kontakt s hysterezí | `python relay/analog_clock.py --test` | `ANALOG CLOCK OK`, `PERIOD 5.2887 ms`, `DUTY 0.4303`, `SWEEP OK` |
| `machine_schematic.py` | blokové SVG celého stroje | `python relay/machine_schematic.py` | `WROTE relay/machine_schematic.svg`, `SIZE 16604 bytes`, `SVG OK` |
| `analog_computer.py` | stroj taktovaný analogovým modelem bzučáku | `python relay/analog_computer.py --test` | `ANALOG COMPUTER OK 15`, `PERIOD 5.2901 ms`, `TOTAL TIME 95.2213 ms`, `TRACE MATCH` |
| `analog_reset_computer.py` | reset bez seedů + analogový takt | `python relay/analog_reset_computer.py --test` | `RESET OK`, `NO SEEDS`, `ANALOG RESET COMPUTER OK 15`, `TRACE MATCH`, `TOTAL TIME 95.2213 ms` |
| `sum_machine.py` | druhý program: 1+2+3+4+5 s vlastním kruhem | `python relay/sum_machine.py --test` | `RESET OK`, `NO SEEDS`, `SUM MACHINE OK 15`, `TRACE MATCH`, 135 relé |
| `unified_machine.py` | oba programy na jednom kruhu, reléový ROM | `python relay/unified_machine.py --test` | `MULTIPLY MATCH`, `SUM MATCH`, `UNIFIED OK`, `NO SEEDS`, 132 relé |
| `unified_analog_machine.py` | sjednocený ROM stroj pod analogovým taktem | `python relay/unified_analog_machine.py --test` | `RESET OK`, `MULTIPLY MATCH`, `SUM MATCH`, `NO SEEDS`, `UNIFIED ANALOG OK`, 134 relé |
| `reset_relay_computer.py` | reset bez seedů do bzučákového stroje | `python relay/reset_relay_computer.py --test` | `RESET OK`, `NO SEEDS`, `RELAY COMPUTER RESET OK 15`, `TRACE MATCH`, 162 relé |
| `rom_machine.py` | skutečný instruktážní ROM, tři programy | `python relay/rom_machine.py --test` | `ROM OK`, `PROGRAM 1/2/3 MATCH`, `NO SEEDS`, `ROM SIZE 7x15`, `TOTAL RELAYS 457` |
| `rom_analog_machine.py` | ROM stroj pod analogovým taktem | `python relay/rom_analog_machine.py --test` | `ROM ANALOG OK`, `PROGRAM 1/2/3 MATCH`, `NO SEEDS`, `CLOCK SOURCE ANALOG`, 459 relé |
| `rom_direct_machine.py` | přímá datová cesta, carry latch, pět programů, vlastní ROM tabulky | `python relay/rom_direct_machine.py --test` | `ROM DIRECT OK`, `PROGRAM 1..5 MATCH`, `LDI_A CLOCKED`, `SELF CONTAINED`, 754 relé |
| `rom_pc_machine.py` | skutečný PC + adresový dekodér místo one-hot kruhu | `python relay/rom_pc_machine.py --test` | `ROM PC OK`, `PROGRAM 1..5 MATCH`, `PC COUNTER`, `ADDRESS DECODER`, 845 relé |
| `rom_pc_selector.py` | banka z reléového strapu, žádné PRG drivery | `python relay/rom_pc_selector.py --test` | `ROM PC SELECTOR OK`, `PROGRAM 1..5 MATCH`, `BANK FROM CONTACTS`, 833 relé |
| `coupled_clock.py` | elektrická vazba hodin a zátěže stroje | `python relay/coupled_clock.py --test` | `COUPLED CLOCK OK`, `PROGRAM 1..5 MATCH`, `DELTA +1.0884 percent` |
| `coupled_step_clock.py` | vazba po krocích, bez předpočítaného rozvrhu | `python relay/coupled_step_clock.py --test` | `COUPLED STEP OK`, `PROGRAM 1..5 MATCH`, `DELTA +0.8559 percent` |
| `coupled_convergence.py` | konvergence vazby v dt (RK4, Hermite) | `python relay/coupled_convergence.py --test` | `CONVERGENCE OK`, `ORDER p = 4.01`, `DT INDEPENDENT` |
| `coupled_continuous.py` | spojitá zátěž (RL), bez zahřívání | `python relay/coupled_continuous.py --test` | `CONTINUOUS COUPLING OK`, `PROGRAM 1..5 MATCH`, `NO WARMUP` |
| `coupled_coils.py` | per-coil RL dynamika (kohorty) | `python relay/coupled_coils.py --test` | `PER-COIL COUPLING OK`, `PROGRAM 1..5 MATCH`, `COHORT EXACT` |
| `coupled_transitions.py` | spojité přechody relé (dynamika kotvy) | `python relay/coupled_transitions.py --test` | `CONTINUOUS TRANSITIONS OK`, `PROGRAM 1..5 MATCH`, `DELTA -3.6545 percent` |
| regrese | všech 25 modulů | viz `INDEX.md` | všechny `exit=0` |
| `schematic.py` | generátor SVG schematu sčítače | `python relay/schematic.py` | `WROTE relay/schematic.svg`, `SVG OK` |

## Počty relé

| celek | relé |
|---|---:|
| 4bitová sčítačka | 40 |
| 4bitový registr (jeden) | 20 |
| akumulátorový stroj (sčítačka + 2 registry) | 80 |
| sekvencer | 47 |
| stroj se sekvencerem | 127 |
| přímá datová cesta (stínový registr, carry, muxy) | 158 |
| hodiny (bzučák + čítač) | 49 |
| bzučák → čítač s resetem | 51 |
| **celý počítač taktovaný relé** | **161** |
| reset bez seedů (kruh + registry + čítač) | 128 |

## Co je relé a co Python

- **Relé:** veškerá logika, aritmetika, paměť (latche, registry), stavový kruh
  sekvenceru, větev JNZ, oscilátor, hranový detektor, dvoufázový takt a přepínání
  datové cesty.
- **Python:** jen model časování bzučáku (zpoždění kontaktů nejde vyjádřit
  v okamžitém solveru), počáteční seeds latchů (C=5, token LDI) a čtení výstupů.
  Ve finálním stroji není žádný budicí uzel (`Circuit.drivers` je prázdné).

## Dokumentace

`README.md` (sčítačka), `machine_README.md`, `timing_README.md`, `clock_README.md`,
`sequencer_README.md`, `full_machine_README.md`, `clocked_counter_README.md`,
`relay_computer_README.md` – vždy model, kompromisy a spuštění.

## Schemata

- `schematic.svg` – blokové schema sčítače na úrovni hradel (`schematic.py`),
- `relay_schematic.svg` – kontaktní schema všech 40 relé s cívkami, NO/NC kontakty,
  VCC/GND sběrnicemi a řetězem přenosů (`relay_schematic.py`),
- `machine_schematic.svg` – blokové schema celého stroje (`machine_schematic.py`),
- `podklady/adder_netlist.json` – netlist sčítačky exportovaný `export_netlist.py`
  (používá ho živé schema na popularizační stránce).
