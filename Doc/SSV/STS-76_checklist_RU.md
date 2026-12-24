# STS-76 (Atlantis, стыковка с «Миром»): чек-лист для SSV-Vibe

Сборка dev/next (после 1.17-dev.4) · редакция 01.11.2026

## Как пользоваться

Чек-лист сделан под **SSV-Vibe (Orbiter 2024)**, миссию **STS-76, Atlantis** (Чилтон, Серфосс, Сега, Клиффорд, Годвин, Люсид; третья стыковка шаттла со станцией «Мир»), сценарий из `Historic missions\STS-76`. Одна строка — одно действие. В начале строки **панель** (или экран), затем только само действие. Пояснения вынесены в блок «Заметки» после группы строк.

**Откуда процедуры.** Порядок и числа сверены с Crew Operations Manual (COM, USA007587 Rev. A), с реальным планом полёта STS-76 (Flight Plan, JSC-48000-76, Final, 28.02.1996) и с реальной книгой **Rendezvous** (JSC-48072-126, STS-126, Final; библиотека ibiblio): шаги встречи (REL NAV, UNIV PTG, радар Ku) и последовательность стыковки APDS (карточка «DOCKING SEQUENCE», разделы 8-4…8-9) переведены на панели и пункты экранов игры. Реальных документов именно по встрече с «Миром» в библиотеке нет, поэтому процедуры взяты у стыковки с МКС: в игре стыковка идёт через APDS, как у МКС. Что в реальном полёте было иначе, написано в заметках.

**В игре чек-лист целиком не проходился.** Что не проверено, помечено «?» и собрано в конце.

**Обозначения.** `R2` — панель. **ITEM n EXEC**, **OPS 201 PRO**, **SPEC 33 PRO** — кнопки виртуальной клавиатуры. **C2 LH** клавиатура IDP 1 (GNC), **C2 RH** клавиатура IDP 2 (SM). MM — основной режим. Панели стыковки: **A7A3** (реальная A6L: питание, свет, крюки PMA) и **A8A3** (реальная A7L: пульт APDS). «Мгновенно» — переключатель с пружиной. Клавиши Orbiter: **Ctrl+R** ATT REF (ADI); **Ctrl+G** / **G** шасси.

### Сценарии

| Файл | Состояние |
|---|---|
| STS-76 Launch T-31 seconds | LC-39B, T-31 с, MM 101, **три APU уже работают** (≈ 3000 psi), OMS ENG в ARM/PRESS, станция «Мир» уже на орбите (цель Target Vessel = Mir) |

Других сценариев у STS-76 нет: всё, включая встречу, стыковку и посадку, проходят из Launch (ускорением времени).

Особенности: Atlantis (OV-104), антенна Ku, внешний шлюз с ODS и туннельный адаптер (TAA), **тормозной парашют есть**, RMS нет, груза нет. Старт 22.03.1996, 08:13:04 UTC, наклонение цели 51,63°, «Мир» ≈ 400 км. Посадка 31.03.1996 около 13:30 UTC на Эдвардс, полоса 22.

**Задняя панель (A6U) в сценарии:** FLT CNTLR POWER — OFF, ANNUNCIATOR BUS SELECT — MN C. FLT CNTLR POWER включается в фазе 2.

### Кто где

| Фаза | Места | Где настраивается DAP и ADI |
|---|---|---|
| Подъём, OMS-2 | Командир и пилот в креслах | C3 (кнопки DAP), F6 / F8 (ADI) |
| Встреча и стыковка | Командир и пилот у заднего поста A6U | A6U (DAP и ADI), ручки у заднего окна |

### Реальный план первых суток (сводные графики 2-2…2-5 плана STS-76)

| МЕТ | Событие |
|---|---|
| 0:00 | Старт, **прямая вставка** (OMS-1 нет), OMS-2. Орбита после MECO 85 × 160 миль |
| ≈ 1:00–2:00 | Пост-вставка, операции с дверями отсека (PLBD OPS), развёртывание радиаторов и антенны Ku |
| ≈ 3:45 | Первый манёвр встречи NC1 (OMS) |
| 1 сут ≈ 12:00 | Начало встречи (RNDZ): манёвры NH, NC4, NCC, Ti, затем MC |
| 1 сут ≈ 17:00–19:00 | Подход по R-bar, финальный подход |
| **1 сут 19:01** | **Стыковка** |
| после стыковки | Давление в стыковочном узле, проверки утечек, ODS PREP FOR INGRESS, открытие люка («Приветствие / обмен подарками») |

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
- [ ] **F2** — DRAG CHUTE ARM COVER, DPY COVER — закрыты
- [ ] **F4** — DRAG CHUTE JETT COVER — закрыта
- [ ] **O6** — ANNUNCIATOR BUS SELECT ACA 1, ACA 2/3 — MN A, MN B
- [ ] **A6U** — FLT CNTLR POWER — OFF, ANNUNCIATOR BUS SELECT — MN C
- [ ] **A1U** — KU BAND POWER — OFF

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

**По реальному плану STS-76 OMS-1 не выполнялся (прямая вставка, график 2-2).** Если на экране OMS 1 MNVR EXEC нет ненулевого ΔV, блок пропустите и идите к блоку «Двери ET-умбиликала». В OPS 1 манёвром управляет Transition DAP. Задний пост не нужен.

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

> SM в MM 201 нужен для экранов дверей отсека (SPEC 202), антенны (SPEC 201) и стыковки (SPEC 167).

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

> Выше заданного ускорения DAP ограничивает тягу RCS. Для дверей, встречи у цели и стыковки держать 1×.

---

## Фаза 3. Открытие грузового отсека

Реально операции с дверями (PLBD OPS) шли в МЕТ ≈ 1:00–2:00, затем развёртывание радиаторов и антенны Ku. Радиаторы и Ku нужны до встречи.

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

## Фаза 4. Встреча: подготовка (по реальному плану МЕТ 1 сут ≈ 12:00)

Реальная книга встречи (RNDZ) использует шаги [4A]…[22A]. Ниже они переведены в игру. Манёвры (NC, NH, NCC, Ti, MC) — вручную по своим расчётам: бланков в игре нет (?).

### 4.1 Задний пост для встречи [4A]

- [ ] **O14, O16** — DDU AFT MN A, MN C — замкнуты
- [ ] **A6U** — ADI ATTITUDE — LVLH
- [ ] **A6U** — ADI ERROR — MED
- [ ] **A6U** — ADI RATE — MED
- [ ] **A6U** — SENSE — −Z
- [ ] **R13L** — KU ANTENNA — GND
- [ ] **A1U** — KU BAND POWER — STBY
- [ ] **A1U** — KU BAND STEERING MODE — MAN SLEW
- [ ] **A1U** — KU BAND MODE — RDR PASSIVE
- [ ] **A1U** — KU BAND RADAR OUTPUT — HIGH
- [ ] **A1U** — KU BAND POWER — ON (после ≈ 3 с)
- [ ] **A1U** — KU BAND STEERING MODE — GPC (антенна идёт по расчёту GPC) (?)
- [ ] **C2 RH** — SM SPEC 201 (SM ANTENNA): KU ANT ENA включить (?)

> Реально сначала запускается самопроверка радара ITEM 7 (≈ 3 мин) и проверяются сигналы SCAN WARN, TRACK, SEARCH; в SSV самопроверка на SPEC 201 не реализована, поэтому пункт пропущен. Для станции «Мир» радар работает в пассивном режиме (RDR PASSIVE), без ответчика.

### 4.2 Инициализация встречи [5A]

- [ ] **C2 RH** — SM 2 TIME: таймер SM счёт на время Ti по бланку (?)
- [ ] **A6U** — DAP: SELECT A, CONTROL AUTO, ROTATION DISC RATE, TRANSLATION NORM
- [ ] **A6U** — DAP: RCS JETS NORM, ROTATION VERNIER (для малых манёвров)
- [ ] **C2 LH** — GNC 55 GPS STATUS (если нужно для навигации) (?)

### 4.3 Включить навигацию встречи [7A]

- [ ] **C2 LH** — SPEC 33 PRO (REL NAV)
- [ ] **C2 LH** — RNDZ NAV ENA — ITEM 1 EXEC (`*`)
- [ ] **C2 LH** — S TRK — ITEM 12 EXEC (`*`) (звёздный датчик в навигацию)
- [ ] **C2 LH** — SV SEL — ITEM 4 EXEC (PROP или FLTR) (?)
- [ ] **O6** — STAR TRACKER DOOR CONTROL SYS 1, SYS 2 — OPEN (двери звёздного датчика)
- [ ] **C2 LH** — SPEC 34 (ORBIT TGT): TGT NO — ITEM 1 +1 EXEC (?)
- [ ] **C2 LH** — BASE TIME = Ti TIG, LOAD — ITEM 26 EXEC (?)

> ITEM 4 (SV SEL: PROP / FLTR) в SSV сейчас не реализован, SPEC 34 тоже может не соответствовать реальному (?). Бортовой вектор «Мира» загружается при включении REL NAV с ошибкой по настройке `RelNavTargetError`; фильтр уточняет его по радару и звёздному датчику.

### 4.4 Ориентация на цель [9A, 9B, 12A]

- [ ] **C2 LH** — SPEC 22 PRO (UNIV PTG)
- [ ] **UNIV PTG** — CNCL — ITEM 21 EXEC
- [ ] **UNIV PTG** — TGT ID — ITEM 8 +1 EXEC (цель: «Мир») (?)
- [ ] **UNIV PTG** — BODY VECT — ITEM 14 +3 EXEC (−Z)
- [ ] **UNIV PTG** — P — +90, Y — 0, OM — 0 (по реальному листу) (?)
- [ ] **UNIV PTG** — TRK — ITEM 19 EXEC
- [ ] **A6U** — DAP: A / AUTO / VERN
- [ ] Дождаться окончания разворота, ось −Z смотрит на «Мир»

> Реально разворот делают только после NC-манёвра («Do not INITIATE TARGET TRACK until post NC»).

### 4.5 Радар и навигация по радару [13B]

- [ ] **A1U** — следить за SCAN / TRACK / SEARCH: зелёный TRACK при захвате цели
- [ ] **C2 LH** — RR — ITEM 13 EXEC (`*`) (радар в навигацию)
- [ ] **C2 LH** — записать RESID RANGE и RDOT
- [ ] **C2 LH** — при RESID RANGE > 5,0 или RDOT > 3,0: SV SEL — ITEM 4 EXEC (PROP) (?)
- [ ] **C2 LH** — при дальности < 135 тыс. футов: RNG — ITEM 17 EXEC (`*`)
- [ ] **C2 LH** — RDOT — ITEM 20 EXEC (`*`)
- [ ] **C2 LH** — ANGLES — ITEM 23 EXEC (`*`)
- [ ] **C2 LH** — когда SV UPDATE POS < 0,3 и MARK ACPT > 9: SV SEL — ITEM 4 EXEC (FLTR) (?)

> Реально: при отсутствии захвата в течение 10 минут после начала поиска (KU OPS, шаг 2) FLTR TO PROP — ITEM 8 EXEC. Невязки и принятые измерения видны на SPEC 33: RESID, RATIO, ACPT, REJ.

### 4.6 Манёвры встречи

Порядок по реальному плану: NC1 (МЕТ ≈ 3:45, OMS), далее NH, NC4, NCC, Ti, затем коррекции MC1–MC4.

- [ ] **C2 LH** — OPS 202 PRO (ORBIT MNVR EXEC)
- [ ] **C3** — OMS ENG LEFT, RIGHT — ARM/PRESS
- [ ] **O14, O16** — L, R OMS ENG VLV — ON
- [ ] **C2 LH** — ITEM 22 EXEC (LOAD) после ввода цели манёвра (?)
- [ ] **C2 LH** — ITEM 23 EXEC (TIMER)
- [ ] **C2 LH** — ITEM 27 EXEC (MNVR)
- [ ] Дождаться мигания EXEC за ≈ 15 с до TIG
- [ ] **C2 LH** — EXEC
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF (после жжения)

> Малые манёвры (MC, часть Ti) выполняются струями RCS по +X (карточка RCS BURN) и ручкой THC. Параметры манёвров в игре рассчитываются пользователем (FDO MFD или собственный расчёт); готовых бланков для STS-76 нет (?).

---

## Фаза 5. Финальный подход и стыковка (МЕТ 1 сут ≈ 17:00–19:01)

### 5.1 Подготовка стыковочного механизма (APDS)

Реальные шаги разделов 8-4…8-7 книги Rendezvous: инициализация, включение, подготовка к стыковке. Панели: **A7A3** (питание и свет) и **A8A3** (пульт APDS).

- [ ] **A7A3** — SYSTEM POWER MN A, MN B — ON (держать ≈ 5 с)
- [ ] **A7A3** — PSU POWER MN A, MN B — ON
- [ ] **A7A3** — LIGHTS TRUSS FWD, AFT — ON
- [ ] **A7A3** — LIGHTS VESTIBULE PORT, STBD — ON (если нужно)
- [ ] **A8A3** — HEATERS/DCU POWER H1, H2/DCU, H3/DCU — ON
- [ ] **A8A3** — CONTROL PANEL POWER A, B, C — ON
- [ ] **A8A3** — APDS POWER ADS, BDS, CDS — ON, лампы ADS, BDS, CDS горят
- [ ] **A8A3** — LAMP TEST — нажать, все лампы STATUS загорелись
- [ ] **A8A3** — APDS CONTROL COMMANDS POWER ON — нажать
- [ ] **A8A3** — проверить лампы: ON, RING ALIGNED, INITIAL POSITION, HOOKS 1 и 2 OPEN, LATCHES CLOSED
- [ ] **C2 RH** — SM 167 DOCKING STATUS

> Реально в начале процедуры проверяются автоматы в панели A6L (MN A, MN B DOCK LT, LOGIC и т. д.) и коммутаторы PMA 2/3 (все в OPEN/ctr). В игре автоматы замкнуты по умолчанию (?).

### 5.2 Выдвинуть кольцо (за ≈ 1 ч до контакта)

- [ ] **A8A3** — APDS CONTROL COMMANDS APDS CIRC PROT OFF — нажать
- [ ] **A8A3** — лампа CIRCUIT PROTECT OFF горит
- [ ] **A8A3** — APDS CONTROL COMMANDS RING OUT — нажать
- [ ] Ждать ≈ 3 мин 40 с, лампа FINAL POSITION гаснет, затем INITIAL POSITION горит
- [ ] **A8A3** — APDS CONTROL COMMANDS POWER OFF — нажать
- [ ] **A8A3** — APDS CONTROL COMMANDS POWER ON — нажать (готовность к стыковке)

> Реально PETAL POS BASE (три значения) растут до ≈ 76 ± 3%, муфта CLUTCH в blank/SLIP.

### 5.3 Финальный подход по R-bar и V-bar

- [ ] **A6U** — DAP: A / AUTO / VERN, TRANSLATION PULSE, LO Z — по ситуации
- [ ] **C2 LH** — SPEC 33: RNG, RDOT, R, Y — следить за показаниями
- [ ] **A7U** — PAYLOAD BAY FLOOD DOCKING — ON (свет у стыковочного узла)
- [ ] **A6U THC** — подойти к «Миру» по R-bar, дальность < 600 футов
- [ ] **A6U THC** — выйти на V-bar, держать ось в коридоре цели
- [ ] **A6U THC** — скорость сближения на последних 30 футах ≈ 0,1 фт/с
- [ ] **A6U** — при отказе PWR, DAMPING, CAPTURE (< 30 футов) — NO-GO: отход по коридору

> Реально NO-GO за 30 футов при отказах: POWER FAILED OFF, DAMPING tlm FAILED ON, CAPTURE lt FAILED ON, FIXERS tlm FAILED ON.

### 5.4 Контакт и захват (карточка DOCKING SEQUENCE)

- [ ] **A8A3** — лампа INITIAL CONTACT горит
- [ ] **A8A3** — лампа CAPTURE горит, INITIAL POSITION гаснет
- [ ] **C2 RH** — SM 167: DAMPING — ON
- [ ] Ждать, пока PETAL POS BASE (три значения) не меняются 60 с
- [ ] **A8A3** — APDS CONTROL COMMANDS POWER ON — нажать
- [ ] **C2 RH** — SM 167: DAMPING — OFF
- [ ] Ждать, пока PETAL POS BASE не меняются 30 с
- [ ] **A8A3** — APDS CONTROL COMMANDS FIXER OFF — нажать
- [ ] **A8A3** — лампа FIXERS OFF горит
- [ ] **A8A3** — APDS CONTROL COMMANDS RING IN — нажать
- [ ] **C2 RH** — SM 167: RING DRV CMD — ON, PETAL POS BASE уменьшаются
- [ ] **A8A3** — APDS CONTROL COMMANDS POWER ON — нажать (через ≈ 5 с)
- [ ] **C2 RH** — SM 167: RING DRV CMD — OFF

> Допуск захвата в игре и реально строг: боковое смещение и угол должны быть в пределах допуска, иначе захват не произойдёт. Контакт и захват приходятся на МЕТ ≈ 1 сут 19:01.

### 5.5 Втянуть кольцо и закрыть крюки

- [ ] **Ожидание** — по команде MCC, когда RING ALIGNED горит и PETAL POS BASE не меняются 30 с
- [ ] **A8A3** — APDS CONTROL COMMANDS RING IN — нажать
- [ ] Ждать ≈ 3 мин 15 с, лампа READY TO HOOK горит (PETAL POS BASE ≈ 7%)
- [ ] **A8A3** — HOOKS 1, HOOKS 2 OPEN — лампы гаснут (начало закрытия)
- [ ] **A8A3** — APDS CONTROL COMMANDS CLOSE HOOKS — нажать (если крюки не пошли сами)
- [ ] Ждать ≈ 1 мин 30 с, лампа INTERF SEALED горит
- [ ] Ждать ≈ 2 мин 20 с, лампы HOOKS 1 CLOSED и HOOKS 2 CLOSED горят (HK1, HK2 POS ≈ 92–93%)
- [ ] **A8A3** — APDS CONTROL COMMANDS APDS CIRC PROT OFF — нажать
- [ ] **A8A3** — APDS CONTROL COMMANDS RING OUT — нажать (разгрузка защёлок, ≈ 10 с)
- [ ] **A8A3** — APDS CONTROL COMMANDS POWER ON — нажать
- [ ] **A8A3** — APDS CONTROL COMMANDS OPEN LATCHES — нажать
- [ ] **A8A3** — LATCHES CLOSED гаснет, LATCHES OPEN горит
- [ ] **A8A3** — APDS CONTROL COMMANDS RING IN — нажать (в конечное положение)
- [ ] Ждать ≈ 20 с, лампа FINAL POSITION горит
- [ ] **A8A3** — APDS CONTROL COMMANDS POWER OFF — нажать, лампы STATUS гаснут

> Всё это реальная последовательность карточки DOCKING SEQUENCE (СС 9-11, 9-12). Если крюки закрылись не полностью или лампа остаётся включённой, действуют разделы APDS OFF-NOMINAL (8-16…8-26); в SSV не проверено (?).

---

## Фаза 6. После стыковки (МЕТ 1 сут ≈ 19:01 и далее)

### 6.1 Отключить контроллер и вернуть управление

- [ ] **A6U** — DAP: B / FREE / ALT (после жёсткой стыковки орбитер и станция одно тело) (?)
- [ ] **A6U** — DAP TRANSLATION: PULSE, ROTATION: DISC RATE
- [ ] **F7** — нет активных тревог

### 6.2 Проверки утечки люка

Реальный раздел 8-11 «POST DOCKING HATCH LEAK CHECK» (для МКС; здесь он выступает образцом).

- [ ] **A7A3** — VESTIBULE DEPRESS VALVE SYS 1, SYS 2 VENT — CLOSE
- [ ] **A7A3** — VESTIBULE DEPRESS VALVE SYS 1, SYS 2 VENT ISOL — CLOSE
- [ ] **C2 RH** — SM 177 EXTERNAL AIRLOCK: записать EXT A/L PRESS и A/L-VEST P
- [ ] Ждать 20 мин
- [ ] **C2 RH** — SM 177: сравнить EXT A/L PRESS и A/L-VEST P с первыми записями (изменение < 0,16 psia / 0,16 psid) (?)

> В SSV давление в стыковочном узле и утечки не моделируются: SPEC 177 и клапаны могут быть только индикацией (?). Реально потом наддувают переходник, открывают люк (по графику после «ODS PREP FOR INGRESS» и «MIR SAFETY BRIEF»).

---

## Фаза 7. Расстыковка (по желанию)

Время расстыковки STS-76 по плану в прочитанных страницах не просматривалось (?). Порядок по разделу 2-6 «UNDOCKING OPERATIONS [6A]».

- [ ] **A7A3** — LIGHTS TRUSS FWD, AFT — ON
- [ ] **A8A3** — APDS CONTROL COMMANDS POWER ON — нажать
- [ ] **A8A3** — проверить лампы: ON, RING ALIGNED, READY TO HOOK, INTERF SEALED, HOOKS 1 и 2 CLOSED, LATCHES OPEN, FINAL POSITION
- [ ] **A6U** — DAP: B / FREE / ALT, TRANSLATION PULSE/PULSE/PULSE, NO LO Z
- [ ] **A8A3** — APDS CONTROL COMMANDS APDS CIRC PROT OFF — нажать
- [ ] **A8A3** — лампа CIRCUIT PROTECT OFF горит
- [ ] **A8A3** — UNDOCKING — нажать (крюки открываются)
- [ ] **A8A3** — HOOKS 1 и 2 OPEN горят, лампа UNDOCK COMPLETE горит
- [ ] **A6U THC** — +Z (от станции) импульс, потом через 10 с ещё, до скорости ≈ 0,15 фт/с
- [ ] **C2 LH** — SPEC 33: RNG растёт, RDOT > 0,2 фт/с
- [ ] **A8A3** — APDS CONTROL COMMANDS POWER OFF — нажать

> Если крюки не открылись: OPEN HOOKS pb — нажать, затем POWER OFF и POWER ON (реальный порядок 6A).

---

## Фаза 8. Расчёт схода (посадка Эдвардс, полоса 22)

Нужное время посадки STS-76: 31.03.1996 ≈ 13:30 UTC (МЕТ ≈ 9 сут 5 ч 17 мин). Файла FDO для STS-76 нет, значения вводятся вручную.

- [ ] **O3, F7** — проверить запас OMS на сход, тревог нет
- [ ] **FDO MFD** — F3 → Atlantis, Ctrl+F4, SEL → Shuttle FDO MFD
- [ ] **FDO CFG** — DLO `1996:082`
- [ ] **FDO CFG** — TLO `08:13:04.000`
- [ ] **FDO DOP** — STA `09:03:00:00`, END `09:08:00:00` [E]
- [ ] **FDO DOP** — SIT ConUS, CLC
- [ ] **FDO DOP** — найти строку EDW22 с кодом освещения `ar` или `bs`
- [ ] **FDO DOP** — записать TIG MET и SITE
- [ ] **FDO DMP** — ITI «TIG fixed», TIG из DOP, WAS 0
- [ ] **FDO DMP** — TPR и TBU 2OMS, SIT `EDW22`, DTS, CLC
- [ ] **FDO DMP** — записать TIGMET, C1, C2, HT, THETA, PL, DVPR, TFF

> Номер площадки для HORIZ SIT (ITEM 41) берётся из таблицы площадок миссии: у STS-76 EDW22 / EDW04 = **45**, EDW15 / EDW18L = 44, NOR05 / NOR35 = 43, NOR17 / NOR23 = 42, KSC15 / KSC33 = 1.

---

## Фаза 9. Уборка отсека (за ≈ 2–3 ч до TIG)

- [ ] **A8A3** — APDS CONTROL COMMANDS POWER OFF — нажать (кольцо в FINAL POSITION)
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
- [ ] **F2** — DRAG CHUTE DPY (если парашют не раскрылся сам)
- [ ] Тормозить до остановки
- [ ] **F4** — DRAG CHUTE JETT (при < 60 узлов, если не отцепился сам)
- [ ] **R2** — APU OPERATE 1–3 — OFF
- [ ] **R2** — APU FUEL TK VLV 1–3 — CLOSE
- [ ] **R2** — APU CNTLR PWR 1–3 — OFF
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF

> **На STS-76 тормозной парашют есть.** При `AutoActionDragChute = TRUE` он раскрывается сам при скорости ≤ 165 узлов после касания и отцепляется при < 60 узлов. Вручную: **F2** DRAG CHUTE ARM / DPY (поднять крышки) — раскрыть, **F4** DRAG CHUTE JETT — отцепить. Если скорость > 230 узлов, парашют рвётся. Смена знака крена на входе — норма.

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

- В игре чек-лист не проходился. Предустановки STS-76 прочитаны из файла сценария.
- Сценарий один (T-31 s). Файла FDO нет, DOP вводится вручную (?). Цель OMS-2 в файле миссии не задана; реально OMS-1 не было (прямая вставка) (?).
- **Встреча.** Реальных документов именно по «Миру» в библиотеке нет: шаги [4A]–[22A] и карточка DOCKING SEQUENCE взяты из книги Rendezvous STS-126 (ISS) и переведены на экраны SSV. Бланков манёвров NC, NH, NCC, Ti, MC нет (расчёт ваш). SPEC 33: ITEM 4 (SV SEL), 5 и 11 в SSV не реализованы, SPEC 34 не сверен, самопроверка радара ITEM 7 на SPEC 201 нет (?).
- Реальный STS-76 стыковался через ODS с адаптером APAS-89 и модулем «Мира»; в игре стыковочный механизм моделируется как APDS (кольцо, крюки, защёлки). Поведение «Мира» (динамика после стыковки, ориентация) упрощено.
- Давление в стыковочном узле, утечки люка, MIR SAFETY BRIEF, обмен грузом и экипажем не моделируются.
- Положения переключателей и ламп APDS в игре не проверялись (?). В реальной процедуре перед работой проверяют автоматы A6L и коммутаторы PMA 2/3; в SSV они могут быть замкнуты по умолчанию.
- ADI: рыскание не «прижимается» в LVLH на подъёме и спуске, на спуске всегда LVLH, ATT REF только Ctrl+R, ошибки от UNIV PTG не подаются.
- Ориентация идеальная: дрейфа IMU и выравнивания по звёздам нет.
- Свет: аварийное освещение и свет межпалубья есть, подсветка букв на панелях не реализована.
- Из реальных документов прочитаны: сводные графики 2-2 и 2-5 плана STS-76 (картинки), книга Rendezvous STS-126 (шаги встречи, APDS 8-4…8-11, карточка DOCKING SEQUENCE, раздел UNDOCKING OPERATIONS). Общие процедуры вставки и схода взяты из STS-31 и сверены с COM.
