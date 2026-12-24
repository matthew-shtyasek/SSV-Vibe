# STS-107 (Columbia, SPACEHAB RDM): чек-лист для SSV-Vibe

Сборка dev/next (после 1.17-dev.4) · редакция 01.11.2026

## Как пользоваться

Чек-лист сделан под **SSV-Vibe (Orbiter 2024)**, миссию **STS-107, Columbia** (Хазбанд, Маккул, Чавла, Андерсон, Браун, Кларк, Рамон), сценарии из `Historic missions\STS-107`. Одна строка — одно действие. В начале строки **панель** (или экран), затем только само действие. Пояснения вынесены в блок «Заметки» после группы строк.

**Откуда процедуры.** Порядок и числа сверены с Crew Operations Manual (COM, USA007587 Rev. A), с реальным планом полёта STS-107 (Flight Plan, Final; библиотека ibiblio; издание составлено на запуск 19.07.2002, сводный график 2-2) и с реальными книгами экипажа предыдущего полёта Columbia **STS-109** (Post Insertion JSC-48067-109, Entry Checklist Flight Supplement JSC-48020-109): шаги пост-вставки (OPS 2, задний пост, радиаторы, свет отсека, двери, звёздный датчик). Что в реальном полёте было иначе, чем в игре, написано в заметках.

**В игре чек-лист целиком не проходился.** Что не проверено, помечено «?» и собрано в конце.

**Обозначения.** `R2` — панель. **ITEM n EXEC**, **OPS 201 PRO**, **SPEC 50 PRO** — кнопки виртуальной клавиатуры. **C2 LH** клавиатура IDP 1 (GNC), **C2 RH** клавиатура IDP 2 (SM). MM — основной режим. Клавиши Orbiter: **Ctrl+R** ATT REF (ADI); **Ctrl+G** / **G** шасси.

### Сценарии

| Файл | Состояние |
|---|---|
| STS-107 launch scenario | LC-39A, T-9:00, MM 101, APU выключены, старт 16.01.2003 15:39 UTC, орбита вставки 150 × 150 морских миль |
| Post-insertion PLBD opening | МЕТ 43 мин, MM 106, двери закрыты, APU выключены, начало Post Insertion: GPC в OPS 2, задний пост, двери, Ku |
| De-orbit | МЕТ 15 сут 21 ч 26 мин, MM 302, до TIG 10 мин, ориентация схода выставлена, цель KSC33, ΔV ≈ 259,5 фт/с, время жжения 2:38, APU выключены |
| Entry Interface | МЕТ 15 сут 22 ч 03 мин, MM 304, сразу после EI-5, APU работают, цель KSC33 |

Особенности: Columbia (OV-102), семь человек, стеклянная кабина (MEDS), **модуль SPACEHAB RDM с тоннелем, FREESTAR, OARE**, комплект EDO (продлённая миссия, 16 суток), антенна Ku, SILTS, тормозной парашют **есть**, RMS нет. На подъёме включена помощь OMS (OMS assist). Реальный полёт закончился потерей корабля при входе 1 февраля 2003 года; сценарии De-orbit и Entry Interface воспроизводят штатный профиль входа на KSC33. Повреждение теплозащиты игра не моделирует (?).

**Задняя панель (A6U) в сценариях:** FLT CNTLR POWER — OFF, ANNUNCIATOR BUS SELECT — MN C. FLT CNTLR POWER включается в фазе 2.

### Кто где

| Фаза | Места | Где настраивается DAP и ADI |
|---|---|---|
| Подъём, OMS-2 | Командир и пилот в креслах | C3 (кнопки DAP), F6 / F8 (ADI) |
| После OMS-2 | Экипаж отстёгивается | + задний пост A6U |

### Реальный план первых 12 часов (сводный график 2-2 плана STS-107)

| МЕТ | Событие |
|---|---|
| 0:00 | Старт, **прямая вставка**, OMS-2 |
| ≈ 0:30–0:55 | Переход в OPS 2, отключение BFS, перенастройка IDP |
| ≈ 0:53–1:00 | Конфигурация заднего поста, включение радиаторов (RAD ACT) |
| ≈ 1:15–1:30 | Разворот в ориентацию открытия дверей (−ZLV, +YVV), открытие дверей, развёртывание радиаторов |
| ≈ 1:30–2:00 | Развёртывание и включение антенны Ku, затем SHAB ACT (включение SPACEHAB) |
| ≈ 1:50 | Звёздный датчик: питание и открытие дверей |
| дальше | Двухсменная работа SPACEHAB (RED/BLUE смены) 16 суток |

---

## Фаза 0. Земля: проверка и запуск APU

Сценарий STS-107 launch scenario (T-9:00). Отсчёт идёт сам. Подготовка APU по COM с T-6:15, запуск за 5 минут до старта.

### Дисплеи и компьютеры

- [ ] **C2** — IDP/CRT 1, 2, 3 POWER — ON
- [ ] **C2** — IDP/CRT 1, 2, 3 MAJ FUNC — GNC
- [ ] **R11L** — IDP/CRT 4 POWER — ON, MAJ FUNC — GNC
- [ ] **GNC-дисплей** — MM 101

### Предустановки сценария (только проверить)

- [ ] **C3** — OMS ENG LEFT — ARM/PRESS
- [ ] **C3** — OMS ENG RIGHT — ARM/PRESS
- [ ] **C3** — ET SEPARATION — AUTO, крышка закрыта
- [ ] **O14** — L OMS ENG VLV — ON
- [ ] **O16** — R OMS ENG VLV — ON
- [ ] **F6, F8** — FLT CNTLR POWER — ON
- [ ] **L2** — ANTISKID — ON
- [ ] **L2** — NOSE WHEEL STEERING — 1
- [ ] **L2** — ENTRY MODE — AUTO
- [ ] **R2** — ET UMBILICAL DOOR MODE — GPC
- [ ] **O6** — ANNUNCIATOR BUS SELECT ACA 1, ACA 2/3 — MN A, MN B
- [ ] **A6U** — ANNUNCIATOR BUS SELECT — MN C (уже включено в сценарии)
- [ ] **A6U** — FLT CNTLR POWER — OFF

> Автоматы DDU LEFT MN A/B, DDU RIGHT MN B/C, DDU AFT MN A/C замкнуты. Питание ручек командира и пилота: DDU + FLT CNTLR POWER на F6 / F8.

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

> По COM APU запускаются за 5 минут до старта. Если на HYD RSVR T или APU TEMP загорелся предупреждающий сигнал, переключите BOILER CNTLR/HTR с A на B. Количество гидравлической жидкости (HYDRAULIC QUANTITY) на старте около 60%, зелёная зона 40–80%, при нагреве растёт.
>
> Дальше LCC делает сам: поддув MPS, отвод Access Arm, запуск SSME. Ваши действия не нужны.

---

## Фаза 1. Подъём и выход на орбиту (MM 101 → 106)

Командир и пилот в креслах. Задняя панель выключена. Включена помощь OMS (`OMSASS 1` в I-load): OMS работают на первой ступени сами, если переключатели C3 OMS ENG стоят в ARM/PRESS.

### Старт и первая ступень

- [ ] До T-0:00 ничего не нажимать
- [ ] T-0:00 — подъём, MM 102
- [ ] ≈ T+2:00 — отделение SRB, MM 103 (автоматически)
- [ ] **C2 LH** — ASCENT TRAJ 1 или 2 на GNC-дисплее
- [ ] **F6, F8** — FLT INST → A/E PFD

> (Необязательно) ручное дросселирование: numpad − / + (шаг 5%), вернуть автомат — SPD BK/THROT на F2 / F4.

### MECO и отделение бака (≈ T+8:30)

- [ ] MECO — автоматически
- [ ] **C3** — ET SEPARATION = AUTO, отделение автоматически, MM 104
- [ ] **R2** — MPS PRPLT DUMP SEQUENCE = GPC, слив автоматически

### OMS-1 (MM 104)

**По реальному плану STS-107 OMS-1 не выполнялся (прямая вставка, график 2-2).** Если на экране OMS 1 MNVR EXEC нет ненулевого ΔV, блок пропустите и идите к блоку «Двери ET-умбиликала». В OPS 1 манёвром управляет Transition DAP. Задний пост не нужен.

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

> Если CUR HA больше TGT HA, PEG-4 может дать почти нулевой или ретроградный ΔV. Пришлите значения CUR, TGT, VGO и burn ATT, разберём.

### После OMS-1

Останавливать APU по COM нужно в этой фазе, сразу включать нагреватели линий.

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
- [ ] **OMS 2 MNVR EXEC** — проверить цель: HT ≈ 150 морских миль (орбита вставки по описанию сценария) (?)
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

---

## Фаза 2. После вставки (MM 201)

Экипаж отстёгивается. С этого момента нужен задний пост.

### Переход в OPS 2

- [ ] **C2 LH** — OPS 201 PRO
- [ ] **C2** — IDP/CRT 2 MAJ FUNC — SM
- [ ] **C2 RH** — OPS 201 PRO

> PDRS (рука) работает только при SM в MM 201 или 202.

### Включить задний пост A6U

- [ ] **A6U** — ANNUNCIATOR BUS SELECT — MN C (или MN B)
- [ ] **A6U** — FLT CNTLR POWER — ON (сначала поднять фиксатор)
- [ ] **A6U** — DAP SELECT — A, лампа A должна загореться

> Пока ANNUNCIATOR BUS SELECT в OFF, лампы кнопок на A6U тёмные и не видно, нажалась ли кнопка. FLT CNTLR POWER питает задние RHC и THC.

### Настройка DAP

- [ ] **A6U** — DAP SELECT — A
- [ ] **A6U** — CONTROL — AUTO
- [ ] **A6U** — RCS JETS — NORM
- [ ] **A6U** — ROTATION ROLL, PITCH, YAW — DISC RATE
- [ ] **A6U** — TRANSLATION X, Y, Z — NORM
- [ ] **A6U** — ADI ATTITUDE — LVLH
- [ ] **A6U** — ADI ERROR — MED
- [ ] **A6U** — ADI RATE — MED

> Реально в этом блоке (МЕТ 00:30–00:55) переходили в SM OPS 201, отключали BFS и перенастраивали IDP; BFS в SSV нет. ADI работает во всех MM и показывает одно и то же на A/E PFD и ORBIT PFD. Режимы: INRTL, LVLH, REF (ATT REF — Ctrl+R).

### Гидравлика и тепло

- [ ] **R2** — HYD CIRC PUMP 1, 2, 3 — GPC (?)
- [ ] **R2** — BOILER CNTLR/HTR оставить в A (или B), нагреватели вентиляции WSB греют ≈ 1,5 ч

> По COM примерно через 2 ч после старта циркуляционные насосы переходят под GPC. Положения переключателя на реальной панели не сверены.

### Ориентация носителя к Земле (UNIV PTG)

- [ ] **UNIV PTG** — ITEM 8 +2 EXEC (TGT ID 2, центр Земли)
- [ ] **UNIV PTG** — ITEM 14 +3 EXEC (BODY VECT 3, грузовой отсек к Земле)
- [ ] **UNIV PTG** — ITEM 17 +270 EXEC (OM по реальному листу STS-109) (?)
- [ ] **UNIV PTG** — ITEM 19 EXEC (TRK)

> Реально (Post Insertion STS-109, МЕТ 01:15): «MNVR TO PLBD OPENING ATT (−ZLV, +YVV)»: TGT ID +2, BODY VECT +3, P +90, Y +0, OM +270, затем DAP: A / AUTO / ALT и TRK. Трёхосный разворот, потом слежение (LVLH-удержание, ≈ 0,065 °/с по тангажу).

### Ускорение времени

- [ ] **MFD настроек** — RCS full thrust to: 5x (при рывках) или None

> Выше заданного ускорения DAP ограничивает тягу RCS. Для дверей и работ в отсеке держать 1×.

---

## Фаза 3. Открытие грузового отсека

Сценарий Post-insertion PLBD opening: МЕТ 43 мин, двери закрыты, фаза нужна (сначала фаза 2). Свет отсека и радиаторы по реальному порядку Post Insertion STS-109.

- [ ] **A6U** — ANNUNCIATOR BUS SELECT — MN C
- [ ] **A7U** — PAYLOAD BAY FLOOD AFT PORT, AFT STBD — ON
- [ ] **A7U** — PAYLOAD BAY FLOOD MID PORT, MID STBD — ON
- [ ] **A7U** — PAYLOAD BAY FLOOD FWD — OFF
- [ ] **F7** — C/W: сбросить параметры (RESET C/W) (?)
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
- [ ] **R13L** — KU ANTENNA — DEPLOY
- [ ] Ждать ≈ 46 с
- [ ] **A1U** — KU BAND POWER — ON (по желанию)
- [ ] **F7** — нет активных тревог

> Экран PL BAY DOORS на IDP 2 не закрывать: он нужен для закрытия отсека. Лампы отсека (прожекторы) выходят на полную яркость за ≈ 3 мин, после выключения их нельзя включать сразу снова (реально ≥ 10 мин пауза).
>
> Реально (STS-109, МЕТ 01:00): перед дверями включали охлаждение радиаторов: L1 RAD BYP VLV MODE — AUTO, CNTLR LOOP — AUTO A, ждать ≈ 90 с, талбак RAD; в SSV не моделируется (?).

---

## Фаза 4. Звёздный датчик и орбитальные работы

### 4.1 Звёздный датчик (по реальному плану МЕТ ≈ 1:50)

- [ ] **O6** — STAR TRACKER PWR SYS 1, SYS 2 — ON (?)
- [ ] **C2 LH** — I/O RESET (GNC)
- [ ] **O6** — STAR TRACKER DOOR CONTROL SYS 1, SYS 2 — поднять крышки, OPEN (запустить секундомер)
- [ ] Ждать 8–24 с, оба талбака OP
- [ ] **O6** — STAR TRACKER DOOR CONTROL SYS 1, SYS 2 — OFF
- [ ] **C2 LH** — SPEC 22 (S TRK/COAS CNTL): STAR TRK — ITEM 3, 4 EXEC (?)
- [ ] **F7** — нет активных тревог

> Реально (Post Insertion STS-109, 1-6): если талбак остаётся «barber pole» дольше 8 с, сообщить на Землю; затем SPEC 22 и выставка IMU по звёздам (SPEC 21). Выставки IMU в SSV нет (ориентация идеальная); звёздный датчик питает REL NAV (SPEC 33), для чего дверь -Z должна быть открыта.

### 4.2 Орбитальные работы (МЕТ 2 ч — 15 сут)

- [ ] **MFD настроек** — RCS full thrust to: 5x (при ускорении времени)
- [ ] **O3, F7** — раз в несколько часов проверять запас OMS, RCS и C&W
- [ ] **R2** — BOILER CNTLR/HTR A или B при предупреждении по температуре
- [ ] **UNIV PTG** — удерживать ориентацию отсека к Земле (TRK) между работами

> В реальном полёте 16 суток шли двухсменные эксперименты (SPACEHAB, FREESTAR, OARE, SILTS). Модули SPACEHAB, FREESTAR и OARE в игре — грузы без работающей электроники и не требуют действий. Общий реальный график: сон, еда, эксперименты, расчёт схода за сутки до посадки.

---

## Фаза 5. Расчёт схода (посадка KSC, полоса 33)

Нужное время посадки STS-107: 01.02.2003 ≈ 14:16 UTC (МЕТ ≈ 15 сут 22 ч 37 мин). Файла FDO для STS-107 нет, значения вводятся вручную. Если вы начинаете со сценария De-orbit, фазу пропустите.

- [ ] **O3, F7** — проверить запас OMS на сход, тревог нет
- [ ] **FDO MFD** — F3 → Columbia, Ctrl+F4, SEL → Shuttle FDO MFD
- [ ] **FDO CFG** — DLO `2003:016`
- [ ] **FDO CFG** — TLO `15:39:00.000`
- [ ] **FDO DOP** — STA `15:20:00:00`, END `16:00:00:00` [E]
- [ ] **FDO DOP** — SIT ConUS, CLC
- [ ] **FDO DOP** — найти строку KSC33 с кодом освещения `ar` или `bs`
- [ ] **FDO DOP** — записать TIG MET и SITE
- [ ] **FDO DMP** — ITI «TIG fixed», TIG из DOP, WAS 0
- [ ] **FDO DMP** — TPR и TBU 2OMS, SIT `KSC33`, DTS, CLC
- [ ] **FDO DMP** — записать TIGMET, C1, C2, HT, THETA, PL, DVPR, TFF

> Номер площадки для HORIZ SIT (ITEM 41) берётся из таблицы площадок миссии: у STS-107 KSC15 / KSC33 = **1**, EDW15 / EDW33 = 43, EDW18L = 44, EDW22 / EDW04 = 45. В сценариях De-orbit и Entry Interface стоит LSID 1, полоса 33 (RWID 2).

---

## Фаза 6. Уборка отсека (за ≈ 2–3 ч до TIG)

- [ ] **R13L** — KU ANTENNA — STOW
- [ ] Ждать ≈ 46 с
- [ ] **A1U** — KU BAND POWER — OFF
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
- [ ] **R2, O6, F7** — ET UMBILICAL DOOR закрыты, O6 STAR TRACKER DOOR CONTROL закрыты, тревог нет

---

## Фаза 7. Сход с орбиты (OPS 301 → 303)

Командир и пилот возвращаются на места. DAP на C3.

### Если вы начали со сценария De-orbit (MM 302, до TIG 10 мин)

- [ ] **C3** — OMS ENG LEFT, RIGHT — ARM/PRESS
- [ ] **O14, O16** — L, R OMS ENG VLV — ON (?)
- [ ] **C3** — ORBITAL DAP SELECT — A, CONTROL — AUTO
- [ ] **F6, F8** — ADI ATTITUDE — LVLH, ERROR — MED, RATE — MED
- [ ] **R2** — запустить один APU по порядку фазы 0 (за ≈ 5 мин до TIG, HYD MAIN PUMP PRESS — LOW)
- [ ] **C2 LH** — MM 302: проверить TGO и ΔV ≈ 259,5 фт/с, время жжения 2:38
- [ ] Дождаться мигания EXEC за ≈ 15 с до TIG
- [ ] **C2 LH** — EXEC
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF (после жжения ≈ 2–3 мин)
- [ ] Затем блок «К входу (MM 303)» ниже

> Данные сценария: цель KSC33, TIG через 10 минут, ориентация схода уже выставлена, APU выключены.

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
- [ ] **R2** — за ≈ 13 мин до EI запустить остальные два APU, насосы — NORM (в сценарии Entry Interface APU уже работают)
- [ ] **C2** — SPEC 50 PRO
- [ ] **C2** — ITEM 41 +1 EXEC (KSC15 / KSC33, полоса 33)
- [ ] **C2** — RESUME
- [ ] **L2** — ANTISKID — ON
- [ ] **L2** — NOSE WHEEL STEERING — 1
- [ ] **L2** — ENTRY MODE — AUTO
- [ ] **F2, F4** — SPD BK/THROT AUTO горит
- [ ] **F6/F8 HYD/APU** — давление ≈ 3000 psi

---

## Фаза 8. Вход и посадка (OPS 304 → 305)

Сценарий Entry Interface: MM 304 сразу после EI-5, три APU работают, площадка KSC33 (RWID 2), шасси убрано.

- [ ] **C2 LH** — OPS 304 PRO (≈ TFF 5:00)
- [ ] **C2 LH** — ENTRY TRAJ 1–5
- [ ] **F6, F8** — FLT INST → A/E PFD
- [ ] **C2 LH** — MM 305: VERT SIT, SPEC 50 HORIZ SIT
- [ ] **F7** — HYD PRESS в норме
- [ ] Шасси — при `AutoActionLandingGear = TRUE` автоматически, вручную Ctrl+G (≈ 2000 ft) и G (≈ 300 ft)
- [ ] После касания плавно опустить переднюю стойку
- [ ] **F2** — DRAG CHUTE DPY (если парашют не раскрылся сам)
- [ ] Тормозить до остановки
- [ ] **F4** — DRAG CHUTE JETT (при < 60 узлов, если не отцепился сам)
- [ ] **R2** — APU OPERATE 1–3 — OFF
- [ ] **R2** — APU FUEL TK VLV 1–3 — CLOSE
- [ ] **R2** — APU CNTLR PWR 1–3 — OFF
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF

> **На STS-107 тормозной парашют есть.** При `AutoActionDragChute = TRUE` он раскрывается сам при скорости ≤ 165 узлов после касания и отцепляется при < 60 узлов. Вручную: **F2** DRAG CHUTE ARM / DPY (поднять крышки) — раскрыть, **F4** DRAG CHUTE JETT — отцепить. При скорости > 230 узлов парашют рвётся. Смена знака крена на входе — норма.

---

## Нештатное

| Симптом | Причина | Что сделать |
|---|---|---|
| RCS не отвечает у командира | DDU LEFT MN A/B открыты или F6 FLT CNTLR POWER OFF | Замкнуть автоматы, F6 ON |
| RCS не отвечает у пилота | DDU RIGHT MN B/C открыты или F8 OFF | То же справа |
| RCS не отвечает на заднем посту | A6U FLT CNTLR POWER OFF или DDU AFT открыты | A6U ON, замкнуть DDU AFT |
| Лампы A6U не горят | ANNUNCIATOR BUS SELECT — OFF | MN C или MN B |
| Двери PLBD не двигаются | Нет AC POWER или AUTO MODE SEL, MECH PWR / ENABLE | Фазы 3 и 6 |
| Манёвры на ускорении дёргаются | Тяга RCS не ограничена | MFD настроек: RCS full thrust to 5x или None |
| Корабль раскручивается после подключения педалей | Конфигурация контроллера | `Config\SSV\Controllers\README.txt`, в логе «Hand controllers:» |

## Чего нет или не проверено

- В игре чек-лист не проходился. Предустановки STS-107 прочитаны из файлов сценариев. Реальный план STS-107 в библиотеке составлен на запуск 19.07.2002 (не на фактический 16.01.2003): времена даны по этому графику.
- Файла FDO нет, DOP вводится вручную (?). Цели OMS-2 в файле миссии не заданы (орбита вставки 150 × 150 по описанию сценария); OMS-1 реально не было (прямая вставка) (?).
- SPACEHAB, FREESTAR, OARE, SILTS как работающие системы не моделируются: эксперименты, питание модулей, тоннель, шлюз не нужны для чек-листа.
- Радиаторы: охлаждение L1 RAD BYP VLV и включение радиаторов не сверены с игрой; развёртывание радиаторов и антенны Ku описано по STS-31 (R13L).
- Звёздный датчик: переключатели питания STAR TRACKER PWR на панели O6 не проверялись (?). Выставки IMU по звёздам нет.
- ADI: рыскание не «прижимается» в LVLH на подъёме и спуске, на спуске всегда LVLH, ATT REF только Ctrl+R, ошибки от UNIV PTG не подаются.
- Свет: аварийное освещение и свет межпалубья есть, подсветка букв на панелях не реализована.
- Из реальных документов прочитаны: сводный график 2-2 плана STS-107, страницы 1-2…1-13 Post Insertion STS-109 (в том числе RAD ACT, свет отсека, звёздный датчик, двери). Общие процедуры схода и входа взяты из STS-31 и сверены с COM; Entry Checklist STS-109 в библиотеке содержит только лётное дополнение.
