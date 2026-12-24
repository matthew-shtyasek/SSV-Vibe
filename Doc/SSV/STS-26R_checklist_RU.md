# STS-26R (Discovery, TDRS-C / IUS): чек-лист для SSV-Vibe

Сборка dev/next (после 1.17-dev.4) · редакция 31.10.2026

## Как пользоваться

Чек-лист сделан под **SSV-Vibe (Orbiter 2024)**, миссию **STS-26R, Discovery** (возвращение к полётам после «Челленджера»; Хок, Ковей, Лаундж, Хилмерс, Нельсон), сценарии из `Historic missions\STS-26R`. Одна строка — одно действие. В начале строки **панель** (или экран), затем только само действие. Пояснения вынесены в блок «Заметки» после группы строк.

**Откуда процедуры.** Порядок и числа сверены с Crew Operations Manual (COM, USA007587 Rev. A), с реальным планом экипажа STS-26 (Crew Activity Plan, Final Rev B, 19.08.1988) и с реальным **IUS Deploy Checklist** (JSC-48065-93, STS-93, Final, 05.10.1998; библиотека ibiblio). Фазы 4–7 (выпуск IUS) написаны по IUS Deploy Checklist, переведённому на выключатели панелей L10 и L12U из игры. Что в реальном полёте было иначе, чем в игре, написано в заметках.

**В игре чек-лист целиком не проходился.** Что не проверено, помечено «?» и собрано в конце.

**Обозначения.** `R2` — панель. **ITEM n EXEC**, **OPS 201 PRO**, **SPEC 97 PRO** — кнопки виртуальной клавиатуры. **C2 LH** клавиатура IDP 1 (GNC), **C2 RH** клавиатура IDP 2 (SM). MM — основной режим. «Мгновенно» — переключатель с пружиной (momentary): отпустить сразу. Клавиши Orbiter: **Ctrl+R** ATT REF (ADI); **Ctrl+G** / **G** шасси.

### Сценарии

| Файл | Состояние |
|---|---|
| STS-26R T-31 seconds | LC-39B, T-31 с, MM 101, **три APU уже работают** (≈ 3000 psi), OMS ENG в ARM/PRESS |
| STS-26R IUS deploy | МЕТ ≈ 1 ч 52 мин, MM 201, двери отсека **открыты**, APU выключены, IUS с TDRS-C в отсеке на двух защёлках, стол наклона 0°, пуповины на месте, PANEL MODE — ALTERNATE |

Сценария посадки у STS-26R нет: сход и посадку проходят из T-31 s (ускорением времени), либо готовят из «IUS deploy».

Особенности: Discovery (OV-103), пять человек, **есть антенна Ku**, манипулятора RMS нет. Груз: двухступенчатый IUS (IUS-7) с TDRS-C на ASE (опорный механизм с наклонным столом), две защёлки PRLA. Тормозного парашюта нет. Старт 29.09.1988, 15:37 UTC, наклонение цели 28,5°. Посадка 03.10.1988 около 16:37 UTC на Эдвардс.

**Задняя панель (A6U):** в сценарии T-31 s FLT CNTLR POWER — OFF; в сценарии IUS deploy — ON. ANNUNCIATOR BUS SELECT — MN C в обоих.

### Кто где

| Фаза | Места | Где настраивается DAP и ADI |
|---|---|---|
| Подъём, OMS-2 | Командир и пилот в креслах | C3 (кнопки DAP), F6 / F8 (ADI) |
| После OMS-2, работа с IUS | Экипаж отстёгивается | + задний пост A6U, панели L10, L12U, R13L |

### Реальный план первых 12 часов (график 2-2 плана экипажа STS-26)

| МЕТ | Событие |
|---|---|
| 0:00 | Старт, **прямая вставка** (OMS-1 нет), OMS-2 |
| ≈ 1:15–2:00 | Разворот под открытие дверей, операции с дверями (PLBD MNVR, PLBD OPS) |
| ≈ 2:00–3:00 | Питание и проверка IUS (PCP/CIU ACT, ACT C/O, включение привода ACT ENGAGE) |
| ≈ 3:00–4:00 | IUS pre-deploy checkout, проверка связи с TDRS |
| ≈ 4:30–5:10 | Передача вектора состояния (XFER SV), стол наклона до 29°, IUS/PI LOCK |
| ≈ 5:50 | Обратный отсчёт выпуска (DEPLOY COUNTDOWN) |
| ≈ 6:13 | **Выпуск IUS с TDRS-C** (стол 58°) |
| ≈ 6:15–6:45 | Стол в −6°, затем OMS-манёвр отхода (OMS SEP BURN) |
| ≈ 7:00–9:00 | Манёвры защиты окон, IMU, затем сон |

---

## Фаза 0. Земля: проверка

Сценарий **T-31 seconds**: до старта 31 с, APU уже запущены, ничего запускать не надо.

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
- [ ] **A6U** — FLT CNTLR POWER — OFF, ANNUNCIATOR BUS SELECT — MN C
- [ ] **L10** — TILT TABLE ACTUATOR DRIVE ENABLE PRI 1, ALT 2 — OFF
- [ ] **R13L** — PL BAY MECH PWR SYS 1, SYS 2 — OFF

> Значения взяты из файла сценария. Автоматы DDU LEFT MN A/B, DDU RIGHT MN B/C, DDU AFT MN A/C должны быть замкнуты.
>
> Дальше LCC делает сам: запуск SSME, подъём. Если нужен запуск APU с нуля, возьмите фазу 0 чек-листа STS-1 или STS-31.

---

## Фаза 1. Подъём и выход на орбиту (MM 101 → 106)

Командир и пилот в креслах. Задняя панель выключена.

### Старт и первая ступень

- [ ] До T-0:00 (31 с) ничего не нажимать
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

**По реальному плану STS-26 OMS-1 не выполнялся (прямая вставка).** Если на экране OMS 1 MNVR EXEC нет ненулевого ΔV, блок пропустите и идите к блоку «Двери ET-умбиликала». В OPS 1 манёвром управляет Transition DAP. Задний пост не нужен.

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

---

## Фаза 2. После вставки (MM 201)

Экипаж отстёгивается. С этого момента нужен задний пост.

### Переход в OPS 2

- [ ] **C2 LH** — OPS 201 PRO
- [ ] **C2** — IDP/CRT 2 MAJ FUNC — SM
- [ ] **C2 RH** — OPS 201 PRO

> SM в MM 201 нужен для экранов дверей отсека (SPEC 202) и защёлок (SPEC 97).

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

> ADI работает во всех MM и показывает одно и то же на A/E PFD и ORBIT PFD. Режимы: INRTL, LVLH, REF (ATT REF — Ctrl+R).

### Гидравлика и тепло

- [ ] **R2** — HYD CIRC PUMP 1, 2, 3 — GPC (?)
- [ ] **R2** — BOILER CNTLR/HTR оставить в A (или B), нагреватели вентиляции WSB греют ≈ 1,5 ч

> По COM примерно через 2 ч после старта циркуляционные насосы переходят под GPC. Положения переключателя на реальной панели не сверены.

### Ориентация носителя к Земле (UNIV PTG)

- [ ] **UNIV PTG** — ITEM 8 +2 EXEC (TGT ID 2, центр Земли)
- [ ] **UNIV PTG** — ITEM 14 +3 EXEC (BODY VECT 3, грузовой отсек к Земле)
- [ ] **UNIV PTG** — ITEM 17 +0 EXEC (OM, подобрать по ADI и окну) (?)
- [ ] **UNIV PTG** — ITEM 19 EXEC (TRK)

> Трёхосный разворот, потом слежение (LVLH-удержание, ≈ 0,065 °/с по тангажу).

### Ускорение времени

- [ ] **MFD настроек** — RCS full thrust to: 5x (при рывках) или None

> Выше заданного ускорения DAP ограничивает тягу RCS. Для дверей и работ с IUS держать 1×.

---

## Фаза 3. Открытие грузового отсека

Сценарий IUS deploy начинается с открытыми дверями (MM 201, МЕТ 1:52): фазу можно пропустить. Из сценария T-31 s она нужна.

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

> Экран PL BAY DOORS на IDP 2 не закрывать: он нужен для закрытия отсека.

---

## Фаза 4. Подготовка IUS (МЕТ ≈ 2:00–5:30)

Сценарий IUS deploy: двери открыты, IUS-7 на двух защёлках PRLA, стол наклона в 0° (в сценарии TILT_TABLE 0,0896), пуповины на месте. Панели: **L10** (управление ASE и IUS) и **L12U**; защёлки — **A6U**.

### 4.1 Свет и питание панелей

- [ ] **A7U** — PAYLOAD BAY FLOOD AFT PORT, AFT STBD, MID PORT, MID STBD — ON (если отсек в тени)
- [ ] **A6U** — ANNUNCIATOR BUS SELECT — MN C (проверить)
- [ ] **L10** — PANEL MODE — PRIMARY (в сценарии стоит ALTERNATE; поднять фиксатор) (?)

> В реальной процедуре до этого включали питание IUS и связь (IUS CONV PWR, IUS POWER, BUS A/B BATT, CIU, PCP, SPEC 200) и проверяли IUS. В SSV эти переключатели на выпуск не влияют (в коде ASE их нет): их можно оставить как есть (?).

### 4.2 Передача вектора состояния и REL NAV

- [ ] **C2 LH** — GNC 33 REL NAV
- [ ] **C2 LH** — RNDZ NAV ENA — ITEM 1 EXEC (`*` появится)
- [ ] **C2 LH** — SV SEL — ITEM 4 EXEC (FLTR) (?)

> Реально: «ENABLE RNDZ NAV» на 20 минут до выпуска и передача вектора орбитера в IUS (XFER SV). В SSV фильтр REL NAV работает по цели при включении, IUS вектора не получает.

### 4.3 Снятие защёлок и подъём стола до 29° (по реальному плану ≈ МЕТ 4:20)

Реальный порядок (IUS Deploy Checklist, 4-4…4-6): сначала снять защёлки PRLA, затем поднять стол.

- [ ] **L10** — TILT TABLE ACTUATOR DRIVE ENABLE PRI 1 — INTERMEDIATE
- [ ] **A6U** — PL RETEN LOGIC POWER SYS 1, SYS 2 — ON
- [ ] **R13L** — PL BAY MECH PWR SYS 1, SYS 2 — ON
- [ ] **A6U** — PAYLOAD SELECT — 1
- [ ] **A6U** — PAYLOAD RETENTION LATCHES 1, 2 — RELEASE
- [ ] Ждать ≈ 30 с (до 60 с), талбаки REL у защёлок 1 и 2
- [ ] **A6U** — PAYLOAD RETENTION LATCHES 1, 2 — OFF
- [ ] **C2 RH** — SPEC 97 PRO: PL SEL 1, защёлки 1 и 2 в REL
- [ ] **A6U** — PL RETEN LOGIC POWER SYS 1, SYS 2 — OFF
- [ ] **R13L** — PL BAY MECH PWR SYS 1, SYS 2 — OFF
- [ ] **L10** — TILT TABLE ACTUATOR MOTION PRI 1 — RAISE (держать до гашения талбака MOTION, не более 3 с)
- [ ] Ждать, пока стол дойдёт до ≈ 28° (PRI INTERMEDIATE остановит его сам, при 0,1°/с это ≈ 4 мин 40 с)
- [ ] **L10** — TILT TABLE ACTUATOR POSITION PRI 1 — талбак gray
- [ ] **L10** — TILT TABLE ACTUATOR DRIVE ENABLE PRI 1 — OFF

> Если стол не двигается, проверьте: защёлки (обе в REL), IUS присоединён, DRIVE ENABLE не в OFF. Резервный привод ALT 2 в INTERMEDIATE останавливается на ≈ 30°. В SSV отдельного этапа «ACTUATOR ENGAGEMENT» (реально МЕТ ≈ 2:55: короткий подъём для включения привода) нет: привод работает сразу, а переключатели L12U ACT 1 / ACT 2 DISENG и ACT ORD ARM нужны только для аварийного отсоединения привода (?).

### 4.4 Ориентация выпуска

- [ ] **C2 LH** — GNC UNIV PTG (OPS 201)
- [ ] **UNIV PTG** — ориентация выпуска из бланка миссии, TRK (?)
- [ ] **F6, F8** — ADI ATTITUDE — INRTL, ждать окончания разворота

> Реально: разворот в ориентацию выпуска по данным из бланка (IUS DEPLOY PAD). В SSV параметры выпуска задаются в Mission Editor (орбита назначения, топливо IUS); ориентацию выпуска подберите по своему расчёту (?).

---

## Фаза 5. Обратный отсчёт и выпуск IUS (по реальному плану МЕТ ≈ 5:50–6:13)

Реально время выпуска задаётся бланком; в игре выбирайте его сами. Все переключатели PRI, при отказе повторите на ALT (ALT 2, UMBILICALS ALT, DEPLOYMENT ALT, PYRO BUS ALT).

### 5.1 Освободить пуповины

- [ ] **L10** — UMBILICALS ENA PRI — ENA (мгновенно)
- [ ] **L10** — UMBILICALS ENA PRI TB — gray
- [ ] **L10** — UMBILICALS REL PRI — REL (мгновенно)
- [ ] **L10** — UMBILICALS REL PRI TB — gray
- [ ] Посмотреть на камеры или снаружи: пуповины отошли
- [ ] **L10** — UMBILICALS ENA PRI — OFF

> Если пуповины не отделились, повторите на ALT. По реальной процедуре при застрявшей пуповине стол останавливается на ≈ 50°, и выпуск переносят на виток.

### 5.2 Поднять стол до 58°

- [ ] **L10** — TILT TABLE ACTUATOR DRIVE ENABLE PRI 1 — MAX
- [ ] **L10** — TILT TABLE ACTUATOR MOTION PRI 1 — RAISE (держать до гашения талбака MOTION, не более 3 с)
- [ ] Ждать, пока стол дойдёт до ≈ 58° (при 0,1°/с от 28° это ≈ 5 мин)
- [ ] **L10** — TILT TABLE ACTUATOR POSITION PRI 1 — талбак gray (≈ 58°)
- [ ] **L10** — TILT TABLE ACTUATOR MOTION PRI 1 — OFF (если стол не остановился сам)
- [ ] **L10** — TILT TABLE ACTUATOR DRIVE ENABLE PRI 1 — OFF
- [ ] Посмотреть на камеры: стол с IUS в 58°

> В режиме INTERMEDIATE подъём автоматически останавливается на ≈ 28° и ≈ 58°, поэтому можно вместо MAX и ручной остановки снова включить INTERMEDIATE и RAISE. Реально от 29° до 58° ≈ 3:25.

### 5.3 Выпуск

- [ ] **L10** — PYRO BUS PRI — ON (мгновенно)
- [ ] **L10** — PYRO BUS PRI TB — gray
- [ ] **L10** — IUS DEPLOYMENT ENA PRI — ENA (мгновенно)
- [ ] **L10** — IUS DEPLOYMENT ENA PRI TB — gray
- [ ] **L10** — IUS DEPLOYMENT DPY PRI — DEPLOY (мгновенно) в выбранное время выпуска
- [ ] Проверить: IUS ушёл со стола (камеры, внешний вид)
- [ ] **L10** — IUS DEPLOYMENT ENA PRI — OFF (мгновенно)
- [ ] **L10** — PYRO BUS PRI — OFF (мгновенно)

> По реальной процедуре при невыпуске после двух попыток на PRI: PYRO BUS — OFF, PANEL MODE — ALTERNATE и повтор на ALT; если и там не вышло — отложить выпуск (DEPLOY WAVEOFF). В SSV выпуск даёт разделение с небольшой скоростью (`IUS_JETTISON_VELOCITY`); двигатели IUS по плану миссии (?).

---

## Фаза 6. После выпуска (МЕТ ≈ 6:15–6:45)

### 6.1 Отход орбитера

- [ ] **A6U** — DAP: CONTROL — AUTO, ROTATION — DISC RATE
- [ ] **A6U THC** — импульс по −X ≈ 8 с (≈ 0,7 м/с)
- [ ] Ждать ≈ 1 мин, посмотреть на IUS в окно или внешним видом

> Реально: «AFT THC −X (in), 8 сек (2,2 фт/с)», затем DAP в свободный дрейф и контроль по ориентации.

### 6.2 Стол в −6°

- [ ] **L10** — TILT TABLE ACTUATOR DRIVE ENABLE PRI 1 — MAX
- [ ] **L10** — TILT TABLE ACTUATOR MOTION PRI 1 — LOWER (держать до гашения талбака MOTION, не более 3 с)
- [ ] Ждать, пока стол опустится до −6° (при 0,1°/с от 58° это ≈ 10 мин 40 с)
- [ ] **L10** — TILT TABLE ACTUATOR POSITION PRI 1, ALT 2 — талбаки gray
- [ ] **L10** — TILT TABLE ACTUATOR DRIVE ENABLE PRI 1 — OFF

> Движение стола ограничивается упором: пустой стол останавливается сам в −6°. Реально (7:49 по PRI).

### 6.3 OMS-манёвр отхода (SEP BURN)

- [ ] **C2 LH** — OPS 202 PRO
- [ ] **C3** — OMS ENG LEFT, RIGHT — ARM/PRESS
- [ ] **O14, O16** — L, R OMS ENG VLV — ON
- [ ] **C2 LH** — ORBIT MNVR EXEC: цель и TIG из бланка отхода (?)
- [ ] **C2 LH** — ITEM 22 EXEC (LOAD)
- [ ] **C2 LH** — ITEM 23 EXEC (TIMER)
- [ ] **C2 LH** — ITEM 27 EXEC (MNVR)
- [ ] Дождаться мигания EXEC за ≈ 15 с до TIG
- [ ] **C2 LH** — EXEC
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF (после жжения)
- [ ] **C2 LH** — OPS 201 PRO

> Реально отход нужен, чтобы выйти из зоны зажигания IUS и защитить окна от выхлопа. Параметры отхода в SSV определяет пользователь (?).

---

## Фаза 7. Закрытие работ с IUS

- [ ] **A7U** — PAYLOAD BAY FLOOD — OFF
- [ ] **A6U** — PL RETEN LOGIC POWER SYS 1, SYS 2 — OFF
- [ ] **R13L** — PL BAY MECH PWR SYS 1, SYS 2 — OFF
- [ ] **L10** — PYRO BUS PRI, ALT — OFF
- [ ] **L10** — UMBILICALS ENA PRI, ALT — OFF
- [ ] **L10** — IUS DEPLOYMENT ENA PRI, ALT — OFF
- [ ] **L10** — TILT TABLE ACTUATOR DRIVE ENABLE PRI 1, ALT 2 — OFF

> Реально закрытие: отключение приводов, питания CIU и PCP (CLOSEOUT 6-9…6-10).

---

## Фаза 8. Расчёт схода (посадка Эдвардс)

Нужное время посадки STS-26R: 03.10.1988 ≈ 16:37 UTC (МЕТ ≈ 4 сут 1 ч 0 мин). Файла FDO для STS-26R нет, значения вводятся вручную. Реальная полоса была 17, в таблице миссии её нет: ближайшие EDW15 / EDW33 (43), EDW18L (44), EDW22 / EDW04 (45).

- [ ] **O3, F7** — проверить запас OMS на сход, тревог нет
- [ ] **FDO MFD** — F3 → Discovery, Ctrl+F4, SEL → Shuttle FDO MFD
- [ ] **FDO CFG** — DLO `1988:273`
- [ ] **FDO CFG** — TLO `15:37:00.000`
- [ ] **FDO DOP** — STA `03:22:00:00`, END `04:03:00:00` [E]
- [ ] **FDO DOP** — SIT ConUS, CLC
- [ ] **FDO DOP** — найти строку EDW22 с кодом освещения `ar` или `bs`
- [ ] **FDO DOP** — записать TIG MET и SITE
- [ ] **FDO DMP** — ITI «TIG fixed», TIG из DOP, WAS 0
- [ ] **FDO DMP** — TPR и TBU 2OMS, SIT `EDW22`, DTS, CLC
- [ ] **FDO DMP** — записать TIGMET, C1, C2, HT, THETA, PL, DVPR, TFF

> Номер площадки для HORIZ SIT (ITEM 41) берётся из таблицы площадок миссии: у STS-26R EDW22 / EDW04 = **45**, EDW18L = 44, EDW15 / EDW33 = 43, KSC15 / KSC33 = 1 (и 32).

---

## Фаза 9. Уборка отсека (за ≈ 2–3 ч до TIG)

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
- [ ] **R2, O6, F7** — ET UMBILICAL DOOR закрыты, O6 STAR TRACKER DOOR CONTROL закрыты, тревог нет

---

## Фаза 10. Сход с орбиты (OPS 301 → 303)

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
- [ ] **C2** — ITEM 41 +45 EXEC (EDW22)
- [ ] **C2** — RESUME
- [ ] **L2** — ANTISKID — ON
- [ ] **L2** — NOSE WHEEL STEERING — 1
- [ ] **L2** — ENTRY MODE — AUTO
- [ ] **F2, F4** — SPD BK/THROT AUTO горит
- [ ] **F6/F8 HYD/APU** — давление ≈ 3000 psi

---

## Фаза 11. Вход и посадка (OPS 304 → 305)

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

> Парашюта на STS-26R нет, `AutoActionDragChute = FALSE`. Смена знака крена на входе — норма.

---

## Нештатное

| Симптом | Причина | Что сделать |
|---|---|---|
| RCS не отвечает у командира | DDU LEFT MN A/B открыты или F6 FLT CNTLR POWER OFF | Замкнуть автоматы, F6 ON |
| RCS не отвечает у пилота | DDU RIGHT MN B/C открыты или F8 OFF | То же справа |
| RCS не отвечает на заднем посту | A6U FLT CNTLR POWER OFF или DDU AFT открыты | A6U ON, замкнуть DDU AFT |
| Лампы A6U не горят | ANNUNCIATOR BUS SELECT — OFF | MN C или MN B |
| Двери PLBD не двигаются | Нет AC POWER или AUTO MODE SEL, MECH PWR / ENABLE | Фазы 3 и 9 |
| Манёвры на ускорении дёргаются | Тяга RCS не ограничена | MFD настроек: RCS full thrust to 5x или None |
| Корабль раскручивается после подключения педалей | Конфигурация контроллера | `Config\SSV\Controllers\README.txt`, в логе «Hand controllers:» |

## Чего нет или не проверено

- В игре чек-лист не проходился. Предустановки STS-26R прочитаны из файлов сценариев.
- Сценария посадки у STS-26R нет. Файла FDO нет, DOP вводится вручную (?). Реальная полоса Эдвардс 17 в таблице миссии отсутствует.
- Цели OMS-2 в файле миссии не заданы; реально OMS-1 не было (прямая вставка) (?).
- Фазы 4–7 написаны по реальному IUS Deploy Checklist (STS-93), но на выключатели игры переведены по коду ASE (`ASE_IUS.cpp`) и панелей L10, L12U: положения и талбаки в игре не проверялись. Не проверены: PANEL MODE (в коде влияния нет), положения PYRO BUS и DEPLOYMENT в режиме ALT, влияние питания IUS и связи.
- IUS и TDRS после выпуска: запуск двигателей IUS, доведение TDRS-C до орбиты по плану миссии не проверялись (?).
- Передача вектора состояния IUS, проверка связи, SPEC 200 и 205 в SSV не реализованы или не проверены.
- Автоматическое SAFING не нужно (рук нет).
- ADI: рыскание не «прижимается» в LVLH на подъёме и спуске, на спуске всегда LVLH, ATT REF только Ctrl+R, ошибки от UNIV PTG не подаются.
- Ориентация идеальная: дрейфа IMU и выравнивания по звёздам нет.
- Свет: аварийное освещение и свет межпалубья есть, подсветка букв на панелях не реализована.
- Из реальных документов прочитаны: сводный график 2-2 плана экипажа STS-26 и страницы IUS Deploy Checklist STS-93 (актуаторы, подъём стола до 29° и 58°, пуповины, выпуск, опускание стола). Остальные общие процедуры взяты из STS-31 и сверены с COM.
