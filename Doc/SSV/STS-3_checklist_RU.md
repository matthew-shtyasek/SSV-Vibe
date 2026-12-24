# STS-3 (Columbia, OSS-1): чек-лист для SSV-Vibe

Сборка dev/next (после 1.17-dev.4) · редакция 31.10.2026

## Как пользоваться

Чек-лист сделан под **SSV-Vibe (Orbiter 2024)**, миссию **STS-3, Columbia** (Лусма и Фуллертон, третий полёт, 8 суток), сценарии из `Historic missions\STS-3`. Одна строка — одно действие. В начале строки **панель** (или экран), затем только само действие. Пояснения вынесены в блок «Заметки» после группы строк.

**Откуда процедуры.** Порядок и числа сверены с Crew Operations Manual (COM, USA007587 Rev. A) и с реальными документами из библиотеки ibiblio: план экипажа STS-3 (Crew Activity Plan, Final, 15.02.1982) и «летавшие» книги Post Insertion и Deorbit Prep STS-1 (общие процедуры ранних полётов), общий Entry Checklist Rev E. Что в реальном полёте было иначе, чем в игре, написано в заметках.

**В игре чек-лист целиком не проходился.** Что не проверено, помечено «?» и собрано в конце.

**Обозначения.** `R2` — панель. **ITEM n EXEC**, **OPS 201 PRO**, **SPEC 50 PRO** — кнопки виртуальной клавиатуры. **C2 LH** клавиатура IDP 1 (GNC), **C2 RH** клавиатура IDP 2 (SM). MM — основной режим. Клавиши Orbiter: **Ctrl+R** ATT REF (ADI); **Ctrl+G** / **G** шасси.

### Сценарии

| Файл | Состояние |
|---|---|
| STS-3 Launch T-31 seconds | LC-39A, T-31 с, MM 101, **три APU уже работают** (≈ 3000 psi), OMS ENG в ARM/PRESS |
| STS-3 Landing at White Sands | МЕТ ≈ 7 сут 23 ч 52 мин, MM 304, заход на White Sands (NOR17), APU работают, OMS ENG — OFF, NOSE WHEEL STEERING — OFF |

Сценария «In orbit» у STS-3 нет: орбитальную часть проходят из Launch (ускорением времени) или пропускают сразу к Landing.

Особенности: Columbia (OV-102), два человека (CDR и PLT), катапультные кресла. **В конфигурации игры манипулятора RMS, антенны Ku и груза OSS-1 нет**, в отсеке только стенд DFI (в реальном полёте была палета OSS-1 и работа с RMS). Тормозного парашюта нет. Старт 22.03.1982, 16:00:00 UTC, наклонение цели 38°. Посадка 30.03.1982 около 16:05 UTC на **White Sands** (Northrup Strip, полоса 17): единственная посадка шаттла там.

**Задняя панель (A6U) в сценариях выключена:** ANNUNCIATOR BUS SELECT — OFF, FLT CNTLR POWER — OFF. Включается в фазе 2.

### Кто где

| Фаза | Места | Где настраивается DAP и ADI |
|---|---|---|
| Подъём, OMS-1, OMS-2 | Командир и пилот в креслах | C3 (кнопки DAP), F6 / F8 (ADI) |
| После OMS-2 | Экипаж отстёгивается | + задний пост A6U |

### Реальный план первых 11 часов (сводный график 3-2 из плана экипажа STS-3)

| МЕТ | Событие |
|---|---|
| 0:00 | Старт, MECO, OMS-1 (0:11:32), OMS-2 (0:42:16) |
| ≈ 1:00 | Экипаж выходит из кресел |
| 1:05 | Разворот в положение для открытия дверей (-ZLV, Y-POP) |
| ≈ 1:30–2:30 | Испытания дверей грузового отсека (PLBD TESTS) |
| 2:35 | Следующий разворот, затем пассивный тепловой режим (PTC) |
| 0:52, 2:25, 3:59, 5:33, 7:07, 8:41 | Окна схода на Эдвардс по графику (в первые часы) |

---

## Фаза 0. Земля: проверка

Сценарий **Launch T-31 seconds**: до старта 31 с, APU уже запущены, ничего запускать не надо.

### Что проверить

- [ ] **GNC-дисплей** — MM 101
- [ ] **R2** — APU 1, 2, 3 работают, давление HYD ≈ 3000 psi
- [ ] **F7** — нет APU TEMP, OVERSPEED, UNDERSPEED, HYD PRESS
- [ ] **C3** — OMS ENG LEFT, RIGHT — ARM/PRESS
- [ ] **C3** — ET SEPARATION — AUTO, крышка закрыта
- [ ] **F6, F8** — FLT CNTLR POWER — ON
- [ ] **L2** — ANTISKID — ON
- [ ] **L2** — NOSE WHEEL STEERING — 1
- [ ] **L2** — ENTRY MODE — AUTO
- [ ] **O6** — ANNUNCIATOR BUS SELECT ACA 1, ACA 2/3 — MN A, MN B
- [ ] **A6U** — ANNUNCIATOR BUS SELECT — OFF, FLT CNTLR POWER — OFF (задний пост выключен)
- [ ] **C2** — IDP/CRT 1, 2, 3 — POWER ON, MAJ FUNC GNC (?)

> Значения взяты из файла сценария. Остальное (IDP/CRT) в сценарии не записано отдельно, проверьте глазами. Автоматы DDU LEFT MN A/B, DDU RIGHT MN B/C, DDU AFT MN A/C должны быть замкнуты.
>
> Дальше LCC делает сам: запуск SSME, подъём. Если нужен запуск APU с нуля (T-9), берите сценарий STS-1 T-9 minutes и фазу 0 чек-листа STS-1.

---

## Фаза 1. Подъём и выход на орбиту (MM 101 → 106)

Командир и пилот в креслах. Задняя панель выключена.

### Старт и первая ступень

- [ ] До T-0:00 (31 с) ничего не нажимать
- [ ] T-0:00 — подъём, MM 102
- [ ] ≈ T+2:00 — отделение SRB, MM 103 (автоматически)
- [ ] **C2 LH** — ASCENT TRAJ 1 или 2 на GNC-дисплее
- [ ] **F6, F8** — FLT INST → A/E PFD

> (Необязательно) ручное дросселирование: numpad − / + (шаг 5%), вернуть автомат — SPD BK/THROT на F2 / F4. Профиль дросселя в I-load миссии: `THROT 100 100 65 100` (65% около максимального скоростного напора).

### MECO и отделение бака (≈ T+8:30)

- [ ] MECO — автоматически
- [ ] **C3** — ET SEPARATION = AUTO, отделение автоматически, MM 104
- [ ] **R2** — MPS PRPLT DUMP SEQUENCE = GPC, слив автоматически

### OMS-1 (MM 104)

В OPS 1 манёвром управляет Transition DAP. Задний пост не нужен.

- [ ] **C2 LH** — убедиться, что MM 104, экран OMS 1 MNVR EXEC
- [ ] **C3** — ORBITAL DAP SELECT — A
- [ ] **C3** — ORBITAL DAP CONTROL — AUTO
- [ ] **F6, F8** — ADI ATTITUDE — INRTL
- [ ] **F6, F8** — ADI ERROR — MED
- [ ] **F6, F8** — ADI RATE — MED
- [ ] **OMS 1 MNVR EXEC** — проверить цели (I-load): значение HT записать (?)
- [ ] **C3** — OMS ENG LEFT, RIGHT — ARM/PRESS (проверить)
- [ ] **C2 LH** — ITEM 22 EXEC (LOAD)
- [ ] **C2 LH** — ITEM 23 EXEC (TIMER)
- [ ] **C2 LH** — ITEM 27 EXEC (MNVR)
- [ ] Дождаться окончания разворота на burn-аттитьюд
- [ ] Дождаться мигания EXEC за ≈ 15 с до TIG
- [ ] **C2 LH** — EXEC
- [ ] **O3, F7** — следить за давлением и запасом OMS и за C&W

> По плану экипажа STS-3 OMS-1 выполняется в МЕТ 0:11:32, OMS-2 в 0:42:16. Цели OMS-1 в файле миссии STS-3 не заданы, поэтому берите их с экрана. Если CUR HA больше TGT HA, PEG-4 может дать почти нулевой или ретроградный ΔV: пришлите значения CUR, TGT, VGO и burn ATT, разберём.

### После OMS-1

Останавливать APU по COM нужно в этой фазе.

- [ ] **R2** — APU OPERATE 1, 2, 3 — OFF
- [ ] **R2** — APU FUEL TK VLV 1, 2, 3 — CLOSE
- [ ] **R2** — APU CNTLR PWR 1, 2, 3 — OFF
- [ ] **R2** — BOILER CNTLR/HTR остаются в A (или B)

> Автоотключения APU в SSV нет, всё вручную.

### Двери ET-умбиликала (до OMS-2)

- [ ] **R2** — проверить талбаки LEFT DOOR, RIGHT DOOR, LEFT LATCH, RIGHT LATCH, CENTERLINE LATCH
- [ ] Если всё закрыто и защёлкнуто — блок пропустить
- [ ] **R2** — ET UMBILICAL DOOR MODE — GPC/MAN
- [ ] **R2** — CENTERLINE LATCH — STOW
- [ ] Ждать ≈ 12 с
- [ ] **R2** — LEFT DOOR — CLOSE
- [ ] **R2** — RIGHT DOOR — CLOSE
- [ ] Ждать ≈ 48 с
- [ ] **R2** — LEFT LATCH — LATCH
- [ ] **R2** — RIGHT LATCH — LATCH
- [ ] Ждать ≈ 12 с, проверить талбаки
- [ ] **R2** — MODE — GPC, остальные переключатели — OFF

### OMS-2 (MM 105)

- [ ] **C2 LH** — OPS 105 PRO
- [ ] **OMS 2 MNVR EXEC** — проверить цель: значение HT записать (?)
- [ ] **C3** — OMS ENG LEFT, RIGHT — ARM/PRESS
- [ ] **C3** — ORBITAL DAP CONTROL — AUTO
- [ ] **C2 LH** — ITEM 22 EXEC (LOAD)
- [ ] **C2 LH** — ITEM 23 EXEC (TIMER)
- [ ] **C2 LH** — ITEM 27 EXEC (MNVR)
- [ ] Дождаться окончания разворота
- [ ] Дождаться мигания EXEC за ≈ 15 с до TIG
- [ ] **C2 LH** — EXEC
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF (после жжения)
- [ ] **C2 LH** — OPS 106 PRO

> Файла FDO для STS-3 в игре нет (`Config\MFD\ShuttleFDOMFD\STS-3.txt`), поэтому цель OMS-2 берите с экрана.

---

## Фаза 2. После вставки (MM 201)

После OMS-2 вы в MM 106, затем переход в MM 201 (ниже). Экипаж отстёгивается (по плану МЕТ ≈ 1:00). С этого момента нужен задний пост.

### Переход в OPS 2

- [ ] **C2 LH** — OPS 201 PRO
- [ ] **C2** — IDP/CRT 2 MAJ FUNC — SM
- [ ] **C2 RH** — OPS 201 PRO

> В реальном полёте на МЕТ 0:55 сначала отключали BFS (`GNC OPS 000`), затем переходили в GNC OPS 201 и SM OPS 201 (Post Insertion STS-1, страница 1-5). BFS в SSV нет.

### Включить задний пост A6U

- [ ] **A6U** — ANNUNCIATOR BUS SELECT — MN C (или MN B)
- [ ] **A6U** — FLT CNTLR POWER — ON (сначала поднять фиксатор)
- [ ] **A6U** — DAP SELECT — A, лампа A должна загореться

> Пока ANNUNCIATOR BUS SELECT в OFF, лампы кнопок на A6U тёмные и не видно, нажалась ли кнопка. FLT CNTLR POWER питает задние RHC и THC. В реальном STS-1 на этом шаге включали MN C на A6U и освещение отсека (A7U PL BAY FLOOD).

### Настройка DAP

- [ ] **A6U** — DAP SELECT — A
- [ ] **A6U** — CONTROL — AUTO
- [ ] **A6U** — RCS JETS — NORM
- [ ] **A6U** — ROTATION ROLL, PITCH, YAW — DISC RATE
- [ ] **A6U** — TRANSLATION X, Y, Z — NORM
- [ ] **A6U** — ADI ATTITUDE — LVLH
- [ ] **A6U** — ADI ERROR — MED
- [ ] **A6U** — ADI RATE — MED

> Реальный STS-1 (МЕТ 1:05): DAP B / AUTO / VERN после «добро» с Земли, затем LVLH. ADI работает во всех MM и показывает одно и то же на A/E PFD и ORBIT PFD. Режимы: INRTL, LVLH, REF (ATT REF — Ctrl+R).

### Гидравлика и тепло

- [ ] **R2** — HYD CIRC PUMP 1, 2, 3 — GPC (?)
- [ ] **R2** — BOILER CNTLR/HTR оставить в A (или B), нагреватели вентиляции WSB греют ≈ 1,5 ч

> По COM примерно через 2 ч после старта циркуляционные насосы переходят под GPC. Положения переключателя на реальной панели не сверены.

### Ориентация отсека к Земле (разворот перед дверями, МЕТ ≈ 1:00)

- [ ] **UNIV PTG** — ITEM 8 +2 EXEC (TGT ID 2, центр Земли)
- [ ] **UNIV PTG** — ITEM 14 +3 EXEC (BODY VECT 3, грузовой отсек к Земле)
- [ ] **UNIV PTG** — ITEM 17 +0 EXEC (OM, подобрать по ADI и окну) (?)
- [ ] **UNIV PTG** — ITEM 19 EXEC (TRK)

> Реально: «AUTO MNVR TO PLBD OPENING ATTITUDE (−ZLV, Y-POP)», BODY VECTOR P +90, Y 0, OM 0 (Post Insertion STS-1, 1-7). Здесь это тот же приём, что в UNIV PTG STS-31: трёхосный разворот, потом слежение (LVLH-удержание, ≈ 0,065 °/с по тангажу).

### Ускорение времени

- [ ] **MFD настроек** — RCS full thrust to: 5x (при рывках) или None

> Выше заданного ускорения DAP ограничивает тягу RCS. Для дверей держать 1×.

---

## Фаза 3. Открытие грузового отсека

Двери закрыты, радиаторы сложены (после старта). Антенны Ku на STS-3 нет, поэтому блока KU ANTENNA здесь нет.

- [ ] **R13L** — PL BAY DOOR — STOP
- [ ] **C2 RH** — OPS 202 PRO
- [ ] **C2 RH** — ITEM 1 EXEC (AC POWER ON)
- [ ] **C2 RH** — ITEM 3 EXEC (AUTO MODE SEL, один раз)
- [ ] **R13L** — PL BAY MECH PWR SYS 1, SYS 2 — ON
- [ ] **R13L** — PL BAY DOOR SYS 1, SYS 2 — ENABLE
- [ ] **R13L** — PL BAY DOOR — OPEN
- [ ] Ждать ≈ 3 мин (защёлки ≈ 39 и ≈ 59 с, двери ≈ 125 с)
- [ ] **R13L** — PL BAY DOOR — STOP
- [ ] **R13L** — RADIATOR LATCH CONTROL SYS A, B — RELEASE
- [ ] Ждать ≈ 60 с
- [ ] **R13L** — RADIATOR LATCH CONTROL SYS A, B — OFF
- [ ] **R13L** — RADIATOR CONTROL SYS A, B — DEPLOY
- [ ] Ждать ≈ 100 с
- [ ] **R13L** — RADIATOR CONTROL SYS A, B — OFF
- [ ] **F7** — нет активных тревог

> Экран PL BAY DOORS на IDP 2 не закрывать: он нужен для закрытия отсека.
>
> **В реальном полёте** это были лётные испытания (PLBD TESTS в плане STS-3 примерно МЕТ 1:30–2:30): каждую группу защёлок и каждую дверь открывали и закрывали по очереди, записывая время. Перед этим включали охлаждение радиаторов: RAD BYP VLV MODE — AUTO, CNTLR LOOP — AUTO A, ждать ≈ 90 с, талбак RAD (панели L1, O1; в SSV не моделируется).

### Испытание дверей (по желанию, как в реальном плане)

- [ ] **R13L** — PL BAY DOOR — CLOSE
- [ ] Ждать ≈ 3 мин
- [ ] **R13L** — PL BAY DOOR — STOP
- [ ] **R13L** — PL BAY DOOR — OPEN
- [ ] Ждать ≈ 3 мин
- [ ] **R13L** — PL BAY DOOR — STOP

> Радиаторы при закрытии дверей должны быть сложены (фаза 9).

---

## Фаза 4. Звёздный датчик и COAS (МЕТ ≈ 2:20–3:00)

- [ ] **O6** — STAR TRACKER DOOR CONTROL SYS 1, SYS 2 — поднять крышки (?)
- [ ] **O6** — STAR TRACKER DOOR CONTROL SYS 1, SYS 2 — OPEN (?)
- [ ] Ждать, пока двери откроются, проверить талбаки (?)
- [ ] **F7** — нет активных тревог

> Реально (Post Insertion STS-1, 1-11 и 1-13): калибровка COAS по звезде Арктур (SPEC 22, `S TRK/COAS CNTL`), затем самопроверка и открытие дверей звёздного датчика, выставка одного и двух IMU по звёздам. Дрейфа IMU и выставки по звёздам в SSV нет (ориентация идеальная), поэтому из реального плана остаётся только открытие дверей. Звёздный датчик в игре питает REL NAV (SPEC 33): для него дверь -Z должна быть открыта.

---

## Фаза 5. Орбита (МЕТ ≈ 3 ч — 7 сут)

В SSV на этом участке нет обязательных действий. По реальному плану STS-3 в это время были пассивный тепловой режим (PTC, медленное вращение «шашлык»), научные эксперименты OSS-1 и работа с RMS.

- [ ] **MFD настроек** — RCS full thrust to: 5x (при ускорении времени)
- [ ] **O3, F7** — раз в несколько часов проверять запас OMS, RCS и C&W
- [ ] **R2** — BOILER CNTLR/HTR по необходимости A или B при предупреждении по температуре

> Реальная проверка поверхностей (FCS C/O, на одном APU) была в первый день полёта (Deorbit Prep STS-1, 3-10): запуск APU, проверка воздушных поверхностей, останов. Отдельной процедуры FCS C/O в SSV нет (?). Следите за расходом OMS и RCS при ускорении времени.

---

## Фаза 6. Расчёт схода (посадка White Sands, полоса 17)

Нужное время посадки STS-3: 30.03.1982 ≈ 16:05 UTC (МЕТ ≈ 8 сут 0 ч 5 мин). Файла FDO для STS-3 нет, значения вводятся вручную.

- [ ] **O3, F7** — проверить запас OMS на сход, тревог нет
- [ ] **FDO MFD** — F3 → Columbia, Ctrl+F4, SEL → Shuttle FDO MFD
- [ ] **FDO CFG** — DLO `1982:081`
- [ ] **FDO CFG** — TLO `16:00:00.000`
- [ ] **FDO DOP** — STA `07:20:00:00`, END `08:00:00:00` [E]
- [ ] **FDO DOP** — SIT ConUS, CLC
- [ ] **FDO DOP** — найти строку NOR17 с кодом освещения `ar` или `bs`
- [ ] **FDO DOP** — записать TIG MET и SITE
- [ ] **FDO DMP** — ITI «TIG fixed», TIG из DOP, WAS 0
- [ ] **FDO DMP** — TPR и TBU 2OMS, SIT `NOR17`, DTS, CLC
- [ ] **FDO DMP** — записать TIGMET, C1, C2, HT, THETA, PL, DVPR, TFF

> Номер площадки для HORIZ SIT (ITEM 41) берётся из таблицы площадок миссии: у STS-3 NOR17 / NOR23 = **20**, NOR05 / NOR35 = 21, EDW05R / EDW23L = 22, KSC15 / KSC33 = 1. Без файла миссии FDO MFD может не знать кодов этой миссии: тогда расчёт сделайте по любой площадке и сверьте с экраном DOP (?).

---

## Фаза 7. Уборка отсека (за ≈ 2–3 ч до TIG)

Реально по Deorbit Prep STS-1: радиаторы сложены, двери закрыты примерно за 3,5 ч до TIG.

- [ ] **R13L** — RADIATOR CONTROL SYS A, B — STOW
- [ ] Ждать ≈ 100 с
- [ ] **R13L** — RADIATOR CONTROL SYS A, B — OFF
- [ ] **R13L** — RADIATOR LATCH CONTROL SYS A, B — LATCH
- [ ] Ждать ≈ 60 с
- [ ] **R13L** — RADIATOR LATCH CONTROL SYS A, B — OFF
- [ ] **R13L** — PL BAY DOOR — STOP
- [ ] **C2 RH** — OPS 202 PRO, проверить `*` у AC POWER ON 1 и AUTO MODE SEL 3
- [ ] **R13L** — PL BAY MECH PWR SYS 1, SYS 2 — ON
- [ ] **R13L** — PL BAY DOOR SYS 1, SYS 2 — ENABLE
- [ ] **R13L** — PL BAY DOOR — CLOSE
- [ ] Ждать ≈ 3 мин
- [ ] **R13L** — PL BAY DOOR — STOP
- [ ] **C2 RH** — ITEM 2 EXEC (AC POWER OFF)
- [ ] **R13L** — PL BAY DOOR SYS 1, SYS 2 — DISABLE
- [ ] **R13L** — PL BAY MECH PWR SYS 1, SYS 2 — OFF
- [ ] **A7U** — PAYLOAD BAY FLOOD — OFF
- [ ] **O6** — STAR TRACKER DOOR CONTROL SYS 1, SYS 2 — CLOSE (?)
- [ ] **R2, O6, F7** — ET UMBILICAL DOOR закрыты, двери звёздного датчика закрыты, тревог нет

---

## Фаза 8. Сход с орбиты (OPS 301 → 303)

Командир и пилот возвращаются на места. DAP на C3.

### Подготовка (за ≈ 45 мин до TIG)

- [ ] **R2** — BOILER PWR n — ON, BOILER N2 SUPPLY n — ON (заправка воды)
- [ ] **R2** — APU CNTLR PWR n — ON
- [ ] **R2** — HYD MAIN PUMP PRESS n — LOW
- [ ] **R2** — APU FUEL TK VLV n — OPEN
- [ ] **R2** — дождаться трёх серых READY TO START, затем закрыть клапаны
- [ ] **C3** — OMS ENG LEFT, RIGHT — ARM/PRESS
- [ ] **O14, O16** — L, R OMS ENG VLV — ON
- [ ] **C3** — ORBITAL DAP CONTROL — AUTO
- [ ] **F6, F8** — FLT CNTLR POWER — ON

### Манёвр схода (MM 301)

- [ ] **C2 LH** — OPS 301 PRO
- [ ] **C2 LH** — ITEM 1 EXEC (OMS BOTH)
- [ ] **C2 LH** — ITEM 10–13 TIGMET (сутки, час, минута, секунда)
- [ ] **C2 LH** — ITEM 14–18 C1, C2, HT, THETA, PL (знак − для отрицательных)
- [ ] Сверить значения с FDO MFD
- [ ] **C2 LH** — ITEM 22 EXEC (LOAD)
- [ ] **C2 LH** — ITEM 23 EXEC (TIMER)
- [ ] **C2 LH** — ITEM 27 EXEC (MNVR)
- [ ] Дождаться разворота
- [ ] **R2** — за ≈ 5 мин до TIG запустить один APU (LOW)
- [ ] MM 302: дождаться мигания EXEC за ≈ 15 с до TIG
- [ ] **C2 LH** — EXEC
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF (после жжения ≈ 2–3 мин)

### К входу (MM 303)

- [ ] **C2 LH** — ITEM 27 EXEC (аттитьюд EI-5)
- [ ] **R2** — за ≈ 13 мин до EI запустить остальные два APU, насосы — NORM
- [ ] **C2** — SPEC 50 PRO
- [ ] **C2** — ITEM 41 +20 EXEC (NOR17 / NOR23)
- [ ] **C2** — RESUME
- [ ] **L2** — ANTISKID — ON
- [ ] **L2** — NOSE WHEEL STEERING — 1
- [ ] **L2** — ENTRY MODE — AUTO
- [ ] **F2, F4** — SPD BK/THROT AUTO горит
- [ ] **F6/F8 HYD/APU** — давление ≈ 3000 psi

### Конфигурация приборов перед входом (по списку Deorbit Prep STS-1, 3-8)

- [ ] **O14, O15, O16** — RGA 1, 2/4, 3 — ON (?)
- [ ] **O14, O15, O16** — ASA 1, 2, 3/4 — ON (?)
- [ ] **O7** — TACAN (три) MODE — GPC, ANT SEL — AUTO (?)
- [ ] **O8** — RADAR ALTM (два) — ON (?)
- [ ] **O8** — MLS (три) — ON (?)
- [ ] **F6, F8** — INST PWR — FLT (F6), ON (F8) (?)
- [ ] **F6, F8** — TRIM PNL — ON (?)
- [ ] **C3** — FCS CH (четыре) — AUTO

> Строки с «?» — реальный список из Deorbit Prep STS-1. В SSV эти переключатели, возможно, ни на что не влияют, их можно пропустить.

---

## Фаза 9. Вход и посадка (OPS 304 → 305)

Сценарий STS-3 Landing at White Sands начинается в MM 304, полоса 17 (`RWID 1`), три APU работают, шасси убрано. NOSE WHEEL STEERING в сценарии OFF: включите перед посадкой.

- [ ] **C2 LH** — OPS 304 PRO (≈ TFF 5:00; в сценарии Landing MM 304 уже включён)
- [ ] **C2 LH** — ENTRY TRAJ 1–5
- [ ] **F6, F8** — FLT INST → A/E PFD
- [ ] **C2 LH** — MM 305: VERT SIT, SPEC 50 HORIZ SIT
- [ ] **F7** — HYD PRESS в норме
- [ ] **L2** — NOSE WHEEL STEERING — 1
- [ ] Шасси — при `AutoActionLandingGear = TRUE` автоматически, вручную Ctrl+G (≈ 2000 ft) и G (≈ 300 ft)
- [ ] После касания плавно опустить переднюю стойку
- [ ] Тормозить до остановки
- [ ] **R2** — APU OPERATE 1–3 — OFF
- [ ] **R2** — APU FUEL TK VLV 1–3 — CLOSE
- [ ] **R2** — APU CNTLR PWR 1–3 — OFF
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF

> Парашюта на STS-3 нет. Смена знака крена на входе — норма. В реальном полёте посадка была на White Sands вместо Эдвардса (в игре это единственная посадка шаттла там).

---

## Нештатное

| Симптом | Причина | Что сделать |
|---|---|---|
| RCS не отвечает у командира | DDU LEFT MN A/B открыты или F6 FLT CNTLR POWER OFF | Замкнуть автоматы, F6 ON |
| RCS не отвечает у пилота | DDU RIGHT MN B/C открыты или F8 OFF | То же справа |
| RCS не отвечает на заднем посту | A6U FLT CNTLR POWER OFF или DDU AFT открыты | A6U ON, замкнуть DDU AFT |
| Лампы A6U не горят | ANNUNCIATOR BUS SELECT — OFF | MN C или MN B |
| Двери PLBD не двигаются | Нет AC POWER или AUTO MODE SEL, MECH PWR / ENABLE | Фазы 3 и 7 |
| Манёвры на ускорении дёргаются | Тяга RCS не ограничена | MFD настроек: RCS full thrust to 5x или None |
| Корабль раскручивается после подключения педалей | Конфигурация контроллера | `Config\SSV\Controllers\README.txt`, в логе «Hand controllers:» |

## Чего нет или не проверено

- В игре чек-лист не проходился. Предустановки STS-3 прочитаны из файлов сценариев.
- Сценария «In orbit» у STS-3 нет. Орбитальная часть (фазы 2–5) собрана по STS-1 и плану экипажа STS-3.
- Цели OMS-1 и OMS-2 в файле миссии STS-3 не заданы, файла FDO для STS-3 нет: значения берите с экрана, DOP вводите вручную (?).
- В конфигурации игры нет RMS и груза OSS-1 (в реальном полёте они были). Научные эксперименты и PTC в SSV не моделируются.
- FCS C/O, калибровка COAS, выставка IMU по звёздам, испытания защёлок с записью времени, ТВ и фотографирование отсека — в SSV не реализованы или не проверены.
- BFS не моделируется.
- Охлаждение радиаторов (RAD BYP VLV, FREON EVAP) не сверено с игрой.
- Ориентация идеальная: дрейфа IMU и выравнивания по звёздам нет.
- Свет: аварийное освещение и свет межпалубья есть, подсветка букв на панелях не реализована.
- Из реальных документов прочитаны лишь сводный график 3-2 и страница 4-134 плана экипажа STS-3, а также страницы Post Insertion и Deorbit Prep STS-1 (см. чек-лист STS-1): сканы с рукописными пометками, остальное не читалось.
