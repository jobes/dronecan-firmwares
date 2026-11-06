# EasyEDA PCB – príručka promptov pre AI agenta

Táto príručka používa skill **`easyeda-pcb-review`**. Všetky pravidlá návrhu a výroby sú definované v `SKILL.md` a `checklist.md`, preto ich netreba opakovať v promptoch.

**Pred začiatkom:** Over, že agent má prístup k aktuálnemu EasyEDA projektu a k skillu `easyeda-pcb-review`. Jednotlivé fázy spúšťaj v rovnakom chate. Po každej kontrolnej fáze sa rozhodni, či pokračovať alebo najprv opraviť chyby.

## 1. Rozloženie súčiastok (Placement)

> Použi skill `easyeda-pcb-review` a optimalizuj rozloženie súčiastok na PCB.
>
> Ulož zmeny a zhrň výsledky po slovensky. Zatiaľ nezačínaj routovanie.

## 2. Kontrola rozloženia (Placement Review)

> Použi skill `easyeda-pcb-review` a dôkladne skontroluj aktuálne rozloženie súčiastok vrátane elektrických, mechanických a routovacích požiadaviek.
>
> Nič neupravuj. Po slovensky vypíš všetky problémy a zhodnoť, či je rozloženie pripravené na routovanie.

**Ak kontrola nájde problémy:** použi opravný prompt nižšie a potom zopakuj krok 2.

## 3. Routovanie PCB (Routing)

> Použi skill `easyeda-pcb-review` a dokonči a optimalizuj routovanie PCB. Zachovaj schválené rozloženie súčiastok.
>
> Ulož zmeny a zhrň výsledky po slovensky. Zatiaľ nezačínaj predvýrobnú kontrolu.

## 4. Kontrola routovania (Routing Review)

> Použi skill `easyeda-pcb-review` a dôkladne skontroluj všetky spoje, elektrickú konektivitu, signálovú integritu a napájanie PCB.
>
> Nič neupravuj. Po slovensky vypíš problémy, potrebné manuálne kontroly a zhodnoť, či je routing pripravený na predvýrobnú kontrolu.

**Ak kontrola nájde problémy:** použi opravný prompt a potom zopakuj krok 4.

## 5. Predvýrobná kontrola (Pre-Manufacturing Review)

> Použi skill `easyeda-pcb-review` a vykonaj kompletnú predvýrobnú kontrolu podľa `checklist.md`.
>
> Nič neupravuj. Po slovensky vypíš všetky problémy, potrebné manuálne kontroly a záverečný verdikt o pripravenosti PCB na výrobu.

**Ak kontrola nájde problémy:** použi opravný prompt a zopakuj krok 5. Ak agent nedokáže spustiť ERC, DRC alebo iný potrebný test, vykonaj ho ručne a poskytni mu výsledky. Bez overenia nesmie vyhlásiť kontrolu za úspešnú.

## Univerzálny opravný prompt

Použi ho po ľubovoľnej kontrolnej fáze, ak treba opraviť zistené problémy.

> Použi skill `easyeda-pcb-review` a oprav všetky problémy identifikované v predchádzajúcej kontrole, ktoré je možné vyriešiť bez porušenia obmedzení projektu.
>
> Ulož zmeny a po slovensky vypíš, čo bolo opravené a ktoré problémy zostávajú. Nepokračuj do ďalšej fázy.

## Rýchly postup

1. **Placement** → AI upraví rozloženie.
2. **Placement Review** → skontroluje rozloženie bez zmien.
3. **Routing** → AI dokončí spoje.
4. **Routing Review** → skontroluje routovanie bez zmien.
5. **Pre-Manufacturing Review** → vykoná `checklist.md` a vydá verdikt.

**Pri chybe:** opravný prompt → opakovať príslušnú kontrolu.

**Dôležité:** Samotná zmienka o skille nestačí, ak ho agent nemá dostupný. Agent musí mať aj reálny prístup k projektu a nástrojom potrebným na úpravy. Výrobu objednaj až po úspešnom overení povinných kontrol a vlastnom schválení.
