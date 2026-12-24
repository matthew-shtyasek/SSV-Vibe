# STS-1 (Columbia, OFT-1): чек-лист для SSV-Vibe

Сборка dev/next (после 1.17-dev.4) · редакция 31.10.2026

## Как пользоваться

Чек-лист сделан под **SSV-Vibe (Orbiter 2024)**, миссию **STS-1, Columbia** (Янг и Криппен, первый полёт), сценарии из `Historic missions\STS-1`. Одна строка — одно действие. В начале строки **панель** (или экран), затем только само действие. Пояснения вынесены в блок «Заметки» после группы строк.

**Откуда процедуры.** Порядок и числа сверены с Crew Operations Manual (COM, USA007587 Rev. A) и с реальными документами экипажа STS-1 из библиотеки ibiblio: Post Insertion «Flown» (03.02.1981), Deorbit Prep «Flown», общий Entry Checklist Rev E. Что в реальном полёте было иначе, чем в игре, написано в заметках.

**В игре чек-лист целиком не проходился.** Что не проверено, помечено «?» и собрано в конце.

**Обозначения.** `R2` — панель. **ITEM n EXEC**, **OPS 201 PRO**, **SPEC 50 PRO** — кнопки виртуальной клавиатуры. **C2 LH** клавиатура IDP 1 (GNC), **C2 RH** клавиатура IDP 2 (SM). MM — основной режим. Клавиши Orbiter: **Ctrl+R** ATT REF (ADI); **Ctrl+G** / **G** шасси.

### Сценарии

| Файл | Состояние |
|---|---|
| STS-1 T-9 minutes | LC-39A, T-9:00, APU выключены |
| In orbit | МЕТ 1 ч 30 мин, MM 201, двери грузового отсека закрыты («готов к первым операциям с дверями») |
| STS-1 Landing | МЕТ ≈ 54 ч 20 мин, MM 305, заход на HAC, Эдвардс, полоса 23L, воздушный тормоз 65% |

Особенности: Columbia (OV-102), два человека (CDR и PLT), катапультные кресла. **Манипулятора RMS нет, антенны Ku нет**, груза нет (только стенд DFI). Тормозного парашюта нет. Старт 12.04.1981, 12:00:03 UTC, наклонение цели ≈ 40,3°. Посадка 14.04.1981 около 18:20 UTC.

**Задняя панель (A6U) в сценариях выключена:** ANNUNCIATOR BUS SELECT — OFF, FLT CNTLR POWER — OFF. Включается в фазе 2.

### Кто где

| Фаза | Места | Где настраивается DAP и ADI |
|---|---|---|
| Подъём, OMS-1, OMS-2 | Командир и пилот в креслах | C3 (кнопки DAP), F6 / F8 (ADI) |
| После OMS-2 | Экипаж отстёгивается | + задний пост A6U |

### Реальный план первых 11 часов (график 1-2 из Post Insertion STS-1)

| МЕТ | Событие |
|---|---|
| 0:00 | Старт, MECO, OMS-1 (≈ 0:10), OMS-2 (≈ 0:40) |
| 0:55 | Отключение BFS, переход в OPS 2 (MM 201) |
| 1:00 | Разворот в положение для открытия дверей (-ZLV, Y-POP) |
| 1:05 | Экипаж выходит из кресел |
| 1:15 | Включение радиаторов |
| 1:20–2:15 | Операции с дверями грузового отсека (испытания открытия и закрытия) |
| 2:15 | Развёртывание радиаторов |
| 2:20 | Калибровка COAS (звезда Арктур) |
| 2:40 | Звёздный датчик: самопроверка, открытие дверей, выставка IMU |
| ≈ 6–7 | OMS-3 и OMS-4, затем проверка поверхностей (FCS C/O) на одном APU |

---

## Фаза 0. Земля: проверка и запуск APU

Сценарий Launch T-9. Отсчёт идёт сам. Подготовка APU по COM с T-6:15, запуск за 5 минут до старта.

### Дисплеи и компьютеры

- [ ] **C2** — IDP/CRT 1, 2, 3 POWER — ON
- [ ] **C2** — IDP/CRT 1, 2, 3 MAJ FUNC — GNC
- [ ] **R11L** — IDP/CRT 4 POWER — ON, MAJ FUNC — GNC
- [ ] **GNC-дисплей** — MM 101

### Предустановки сценария (только проверить)

- [ ] **O14** — L OMS ENG VLV — ON
- [ ] **O16** — R OMS ENG VLV — ON
- [ ] **O6** — ANNUNCIATOR BUS SELECT ACA 1, ACA 2/3 — MN A, MN B
- [ ] **O6** — STAR TRACKER DOOR CONTROL SYS 1, SYS 2 — OFF, крышки закрыты
- [ ] **C3** — OMS ENG LEFT, RIGHT — ARM/PRESS (?)
- [ ] **C3** — ET SEPARATION — AUTO, крышка закрыта (?)
- [ ] **F6, F8** — FLT CNTLR POWER — ON (?)
- [ ] **L2** — ANTISKID — ON (?)
- [ ] **L2** — NOSE WHEEL STEERING — 1 (?)
- [ ] **L2** — ENTRY MODE — AUTO (?)
- [ ] **R2** — ET UMBILICAL DOOR MODE — GPC (?)
- [ ] **A6U** — ANNUNCIATOR BUS SELECT — OFF (задний пост выключен)
- [ ] **A6U** — FLT CNTLR POWER — OFF

> Пункты с «?» взяты из сценария STS-31: в файле STS-1 эти переключатели не записаны отдельно, поэтому проверьте их глазами. Автоматы DDU LEFT MN A/B, DDU RIGHT MN B/C, DDU AFT MN A/C должны быть замкнуты. Питание ручек командира и пилота: DDU + FLT CNTLR POWER на F6 / F8.

### Запуск APU (повторить для APU 1, 2, 3)

- [ ] **R2** — APU CNTLR PWR n — ON (сначала поднять фиксатор)
- [ ] **R2** — APU FUEL TK VLV n — OPEN
- [ ] **R2** — HYD MAIN PUMP PRESS n — LOW
- [ ] **R2** — BOILER PWR n — ON
- [ ] **R2** — BOILER N2 SUPPLY n — ON
- [ ] **R2** — BOILER CNTLR/HTR n — A
- [ ] **R2** — Талбак APU/HYD READY TO START n — серый
- [ ] **R2** — APU OPERATE n — START/RUN
- [ ] Ждать ≈ 7 с, APU выходит на ≈ 100%
- [ ] **R2** — HYD MAIN PUMP PRESS n — NORM

### Контроль

- [ ] **F6 или F8** — SUBSYS STATUS → HYD/APU: давление ≈ 3000 psi у трёх систем
- [ ] **F7** — нет APU TEMP, OVERSPEED, UNDERSPEED, HYD PRESS

> По COM APU запускаются за 5 минут до старта. Если на HYD RSVR T или APU TEMP загорелся предупреждающий сигнал, переключите BOILER CNTLR/HTR с A на B. Количество гидравлической жидкости на старте около 60%, зелёная зона 40–80%.
>
> Дальше LCC делает сам: поддув MPS, отвод Access Arm, запуск SSME. Ваши действия не нужны.

---

## Фаза 1. Подъём и выход на орбиту (MM 101 → 106)

Командир и пилот в креслах. Задняя панель выключена.

### Старт и первая ступень

- [ ] До T-0:00 ничего не нажимать
- [ ] T-0:00 — подъём, MM 102
- [ ] ≈ T+2:00 — отделение SRB, MM 103 (автоматически)
- [ ] **C2 LH** — ASCENT TRAJ 1 или 2 на GNC-дисплее
- [ ] **F6, F8** — FLT INST → A/E PFD

> (Необязательно) ручное дросселирование: numpad − / + (шаг 5%), вернуть автомат — SPD BK/THROT на F2 / F4. На STS-1 использовался профиль с дросселем 65% около максимального скоростного напора (в I-load миссии: `THROT 100 100 65 100`).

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

> В реальном STS-1 OMS-1 пришёлся на МЕТ ≈ 0:10, OMS-2 на ≈ 0:40 (график 1-2). Цели OMS-1 в файле миссии STS-1 не заданы, поэтому берите их с экрана. Если CUR HA больше TGT HA, PEG-4 может дать почти нулевой или ретроградный ΔV: пришлите значения CUR, TGT, VGO и burn ATT, разберём.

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
- [ ] **OMS 2 MNVR EXEC** — проверить цель: HT ≈ 130 морских миль (файл FDO миссии)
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

> Цель 130 миль взята из файла `Config\MFD\ShuttleFDOMFD\STS-1.txt` (OMS-2, круговая орбита). Дальше в том же файле OMS-3 через 6 ч и OMS-4: в этом чек-листе они не описаны (см. «Чего нет»).

---

## Фаза 2. После вставки (MM 201)

Сценарий In orbit уже в MM 201, МЕТ 1:30. Экипаж отстёгивается. С этого момента нужен задний пост.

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

Сценарий In orbit: двери закрыты, радиаторы сложены. Антенны Ku на STS-1 нет, поэтому блока KU ANTENNA здесь нет.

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
> **В реальном STS-1** это были лётные испытания (FTO 151): каждую группу защёлок и каждую дверь открывали и закрывали по очереди, записывая время (по бортовой таблице защёлки открывались за 19–27 с). Перед этим включали охлаждение радиаторов: RAD BYP VLV MODE — AUTO, CNTLR LOOP — AUTO A, ждать ≈ 90 с, талбак RAD (панели L1, O1; в SSV не моделируется).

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

## Фаза 5. Орбита (МЕТ ≈ 3–50 ч)

В SSV на этом участке нет обязательных действий. По реальному плану в это время были сон, еда, испытания OMS (OMS-3, OMS-4) и проверка поверхностей.

- [ ] **MFD настроек** — RCS full thrust to: 5x (при ускорении времени)
- [ ] **O3, F7** — раз в несколько часов проверять запас OMS, RCS и C&W
- [ ] **R2** — BOILER CNTLR/HTR по необходимости A или B при предупреждении по температуре

> Реальная проверка поверхностей (FCS C/O, на одном APU) на МЕТ ≈ 7:45 (Deorbit Prep STS-1, 3-10): запуск APU, проверка воздушных поверхностей, останов. Отдельной процедуры FCS C/O в SSV нет (?). Запас по времени до схода: следите за расходом OMS и RCS при ускорении.

---

## Фаза 6. Расчёт схода (посадка Эдвардс, полоса 23L)

Нужное время посадки STS-1: 14.04.1981 ≈ 18:20 UTC (МЕТ ≈ 54:20).

- [ ] **O3, F7** — проверить запас OMS на сход, тревог нет
- [ ] **FDO MFD** — F3 → Columbia, Ctrl+F4, SEL → Shuttle FDO MFD
- [ ] **FDO CFG** — DLO `1981:102`
- [ ] **FDO CFG** — TLO `12:00:03.000` (в файле FDO миссии стоит 12:00:04, оставьте то, что подставил MFD) (?)
- [ ] **FDO DOP** — STA `02:04:00:00`, END `02:08:00:00` [E]
- [ ] **FDO DOP** — SIT ConUS, CLC
- [ ] **FDO DOP** — найти строку EDW с кодом освещения `ar` или `bs`
- [ ] **FDO DOP** — записать TIG MET и SITE
- [ ] **FDO DMP** — ITI «TIG fixed», TIG из DOP, WAS 0
- [ ] **FDO DMP** — TPR и TBU 2OMS, SIT `EDW23`, DTS, CLC
- [ ] **FDO DMP** — записать TIGMET, C1, C2, HT, THETA, PL, DVPR, TFF

> Номер площадки для HORIZ SIT (ITEM 41) берётся из таблицы площадок миссии, а не из чужой: у STS-1 EDW05R / EDW23L = **22**, EDW22 / EDW04 = 25, KSC15 / KSC33 = 1. Для STS-31 те же площадки имеют другие номера.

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
- [ ] **C2** — ITEM 41 +22 EXEC (EDW05R / EDW23L)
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

Сценарий STS-1 Landing начинается уже в MM 305 у HAC, полоса 23L (`RWID 2`), воздушный тормоз 65%, шасси убрано, три APU запущены.

- [ ] **C2 LH** — OPS 304 PRO (≈ TFF 5:00)
- [ ] **C2 LH** — ENTRY TRAJ 1–5
- [ ] **F6, F8** — FLT INST → A/E PFD
- [ ] **C2 LH** — MM 305: VERT SIT, SPEC 50 HORIZ SIT
- [ ] **F7** — HYD PRESS в норме
- [ ] Шасси — при `AutoActionLandingGear = TRUE` автоматически, вручную Ctrl+G (≈ 2000 ft) и G (≈ 300 ft)
- [ ] После касания плавно опустить переднюю стойку
- [ ] Тормозить до остановки
- [ ] **R2** — APU OPERATE 1–3 — OFF
- [ ] **R2** — APU FUEL TK VLV 1–3 — CLOSE
- [ ] **R2** — APU CNTLR PWR 1–3 — OFF
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF

> Парашюта на STS-1 нет. Смена знака крена на входе — норма. В реальном полёте STS-1 заход вёл экипаж практически вручную; в игре автомат работает так же, как на STS-31.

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

- В игре чек-лист не проходился. Предустановки пультов STS-1 частично взяты с STS-31 (помечены «?»).
- Цели OMS-1 в файле миссии STS-1 не заданы. OMS-2 (≈ 130 миль), OMS-3 (через 6 ч) и OMS-4 взяты из FDO-файла миссии, OMS-3 и OMS-4 в чек-листе не описаны: процедуры манёвров в OPS 2 не сверялись.
- FCS C/O на орбите (реальный план МЕТ ≈ 7:45), калибровка COAS по Арктуру, выставка IMU по звёздам, испытания защёлок с записью времени, ТВ и фотографирование отсека — в SSV не реализованы или не проверены.
- BFS не моделируется.
- Охлаждение радиаторов (RAD BYP VLV, FREON EVAP) не сверено с игрой.
- Ориентация идеальная: дрейфа IMU и выравнивания по звёздам нет.
- Свет: аварийное освещение и свет межпалубья есть, подсветка букв на панелях не реализована.
- Из реальных документов прочитаны лишь страницы Post Insertion STS-1 (1-2, 1-4…1-13) и Deorbit Prep STS-1 (3-4…3-10): сканы с рукописными пометками, остальное не читалось.
