# Reléový 4bitový ripple-carry sčítač

Malý simulátor reléových obvodů na úrovni kontaktů a z něj postavený 4bitový
sčítač. Používá pouze standardní knihovnu Pythonu.

## Model

- Obvod tvoří pojmenované uzly, zvláštní uzly `VCC` a `GND`.
- Relé má cívku mezi dvěma uzly a libovolný počet kontaktů:
  - `NO` (normally open) – sepne, když je relé pod proudem,
  - `NC` (normally closed) – sepne, když relé pod proudem není.
- Sepnuté kontakty se chovají jako vodiče. Cívka ani zátěž (žárovka) mezi
  svými svorkami nevedou.
- Pro daný stav relé se sjednotí uzly spojené sepnutými kontakty
  (union-find). Relé je pod proudem právě tehdy, když `VCC` dosáhne na jednu
  svorku cívky a `GND` na druhou. Zátěž svítí, když `VCC` dosáhne na jednu její
  stranu a `GND` na druhou.
- Výpočet je pevný bod: začne se se všemi relé rozepnutými, přepočítají se
  kontakty a stavy relé, a opakuje se dokud se stav nemění. Limit je 200
  iterací; opakující se stav se ohlásí jako oscilace.

## Topologie

Hradla jsou složená z relé a kontaktů:

| hradlo | relé | princip |
|---|---:|---|
| NOT | 1 | cívka vstup–GND, NC kontakt výstup–VCC, NO výstup–GND |
| AND | 2 | sériové NO kontakty VCC–výstup, paralelní NC kontakty výstup–GND |
| OR | 2 | paralelní NO kontakty VCC–výstup, sériové NC kontakty výstup–GND |
| XOR | 2 | dvě sériové větve pro pull-up a dvě pro pull-down |

Každé hradlo se testuje vyčerpávajícím způsobem přes všechny kombinace vstupů.

Z hradel je složená úplná sčítačka:

- `S = A xor B xor Cin`
- `Cout = (A and B) or (Cin and (A xor B))`

Čtyři takové sčítačky zapojené za sebou tvoří 4bitový ripple-carry sčítač s
vstupy `A0..A3`, `B0..B3`, `Cin` a výstupy `S0..S3`, `Cout`.

## Počet relé

- 4bitový sčítač: **40 relé** (10 na jeden bit: 2× XOR, 2× AND, 1× OR).
- Samostatná hradla: NOT 1, AND 2, OR 2, XOR 2.

## Spuštění

```bash
python relay/relay.py --test
python relay/relay.py --demo
```

`--test` ověří všechna hradla a všech 512 kombinací vstupů sčítače proti
běžné aritmetice. `--demo` vykreslí průběh výpočtu pro `A = 7`, `B = 5`,
`Cin = 0` jako ASCII snímky stavů relé (`[ ]` rozepnuté, `[O]` pod proudem) a
skončí řádkem `7 + 5 = 12`.

## ROM programové banky (`rom_direct_machine.py`)

`rom_direct_machine.py` staví pět programových banků (MULTIPLY, SUM, THIRD,
EIGHT, OVERFLOW) nad vlastními tabulkami `PROGRAMS` a `WORDS`. Sdílený
`rom_machine.py` se jen čte (tvar kruhu a seznam polí); jeho tabulky se
nemění. `--test` proto ověřuje i to, že po importu, instanci a opětovném
importu zůstaly `rom_machine.PROGRAMS` / `rom_machine.WORDS` přesně tři
banky.

```bash
python relay/rom_direct_machine.py --test
python relay/rom_direct_machine.py --run 5
```
