# STS-126 (Endeavour, ISS ULF2): чек-лист для SSV-Vibe

Сборка dev/next (после 1.17-dev.4) · редакция 01.11.2026

## Как пользоваться

Чек-лист сделан под **SSV-Vibe (Orbiter 2024)**, миссию **STS-126, Endeavour** (Фергюсон, Бо, Петтит, Боуэн, Пайпер, Кимбро, Магнус; сборочный полёт к МКС), сценарии из `Historic missions\STS-126`. Одна строка — одно действие. В начале строки **панель** (или экран), затем только само действие. Пояснения вынесены в блок «Заметки» после группы строк.

**Откуда процедуры.** Порядок и числа сверены с Crew Operations Manual (COM, USA007587 Rev. A) и с реальными книгами экипажа STS-126 из библиотеки ibiblio: **Post Insertion** (JSC-48067-126), **Rendezvous** (JSC-48072-126; шаги встречи, APDS, стыковка, расстыковка), **Flight Plan** (Final; сводные графики FD01 и FD03). Шаги переведены на панели и экраны игры. Что в реальном полёте было иначе, написано в заметках.

**В игре чек-лист целиком не проходился.** Что не проверено, помечено «?» и собрано в конце.

**Обозначения.** `R2` — панель. **ITEM n EXEC**, **OPS 201 PRO**, **SPEC 33 PRO**, **SPEC 94 PRO** — кнопки виртуальной клавиатуры. **C2 LH** клавиатура IDP 1 (GNC), **C2 RH** клавиатура IDP 2 (SM). MM — основной режим. Панели стыковки: **A7A3** (реальная A6L: питание, свет, крюки PMA) и **A8A3** (реальная A7L: пульт APDS). «Мгновенно» — переключатель с пружиной. Клавиши Orbiter: **Ctrl+A** ручки ↔ рука; **Ctrl+Shift+A** рука через GPC / напрямую; **Ctrl+Enter** захват; **Ctrl+Backspace** отпускание; **Ctrl+O** Coarse/Vernier; **Ctrl+R** ATT REF (ADI); **Ctrl+G** / **G** шасси.

### Сценарии

| Файл | Состояние |
|---|---|
| STS-126 Launch | LC-39A, T-9:00, MM 101, APU выключены, OBSS на правой опоре, станция МКС уже на орбите (цель Target Vessel = ISS), орбита вставки 125,7 × 84,6 морских миль |
| STS-126 docking with ISS Nov 16 | МЕТ 1 сут 21 ч 35 мин, MM 201, двери открыты, антенна Ku включена, APU выключены, финальное выравнивание и подход к МКС |
| STS-126 Landing | МЕТ 15 сут 20 ч 20 мин, MM 304, заход на временную полосу 04L Эдвардса (EDT04L), воздушный тормоз 80%, APU работают |

Особенности: Endeavour (OV-105), семь человек, стеклянная кабина (MEDS), антенна Ku, внешний шлюз и ODS (APDS), **портовая рука RMS (SN 201)**, **OBSS** на правой опоре (инспекция теплозащиты), тормозной парашют **есть**. Старт 15.11.2008, 00:55:39 UTC, наклонение цели 51,64°. Посадка 30.11.2008 на Эдвардс (временная полоса 04L).

**Задняя панель (A6U) в сценариях:** в Launch FLT CNTLR POWER — OFF, ANNUNCIATOR BUS SELECT — MN C; в сценарии стыковки FLT CNTLR POWER — ON.

### Кто где

| Фаза | Места | Где настраивается DAP и ADI |
|---|---|---|
| Подъём, OMS-2 | Командир и пилот в креслах | C3 (кнопки DAP), F6 / F8 (ADI) |
| После OMS-2, встреча, стыковка | Командир и пилот у заднего поста A6U | A6U (DAP и ADI), рука — A8A1/A8A2 |

### Реальный план (сводные графики FD01 и FD03 плана STS-126)

| МЕТ | Событие |
|---|---|
| 0:00 | Старт, **прямая вставка**, OMS-2 |
| ≈ 1:00–1:35 | RAD ACT, разворот в ориентацию открытия дверей (−ZLV −XVV), открытие дверей, затем Ku |
| ≈ 3:15 | NC1 (OMS-манёвр встречи) |
| ≈ 5:00 | Проверка руки (RMS C/O) |
| 1 сут ≈ 16:00–19:00 | Манёвры NH, NC4, Ti (FD03) |
| 1 сут ≈ 20:30 | Подход и стыковка с RPM |
| **1 сут 21:01** | **Стыковка с МКС** |
| после стыковки | Проверка утечек люка, ODS PREP FOR INGRESS, открытие люка и обмен приветствиями |

---

## Фаза 0. Земля: проверка и запуск APU

Сценарий STS-126 Launch (T-9:00). Отсчёт идёт сам. Подготовка APU по COM с T-6:15, запуск за 5 минут до старта.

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

**По реальному плану STS-126 OMS-1 не выполнялся (прямая вставка, график FD01).** Если на экране OMS 1 MNVR EXEC нет ненулевого ΔV, блок пропустите и идите к блоку «Двери ET-умбиликала». В OPS 1 манёвром управляет Transition DAP. Задний пост не нужен.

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
- [ ] **OMS 2 MNVR EXEC** — проверить цель: HT ≈ 85 морских миль (файл FDO миссии, OMS-2) (?)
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

Реально (Post Insertion STS-126, МЕТ 01:00–01:35): RAD ACT, разворот в ориентацию открытия дверей (−ZLV −XVV), двери, затем антенна Ku. Радиаторы и Ku нужны до встречи. В сценарии стыковки двери уже открыты, фазу можно пропустить.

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

## Фаза 4. Манипулятор и инспекция OBSS

### 4.1 Камеры и свет

- [ ] **R14** — MNB TV RMS CAMR CAMR/PTU — CLOSE
- [ ] **R14** — WRIST ILLUM/CAMR HTR, ELB ILLUM/PTU HTR — CLOSE
- [ ] **R14** — MNA TV CONTR UNIT, MNB TV CONTR UNIT — CLOSE
- [ ] **R14** — MNA TV MON 1, MNB TV MON 2 — CLOSE
- [ ] **A7U** — TV POWER CONTR UNIT — ON
- [ ] **A7U** — CAMERA POWER RMS — ON
- [ ] **A7U** — VIDEO INPUT RMS — PBI
- [ ] **A7U** — VIDEO OUTPUT MON 1 — PBI
- [ ] **A7U** — RMS CAMERA PORT — ELBOW или WRIST
- [ ] **A7U** — RMS SPOTLIGHT PORT — ON
- [ ] **A7U** — PAYLOAD BAY FLOOD — ON (если отсек в тени)

> Картинка идёт на монитор A3.

### 4.2 Развёртывание порта RMS

- [ ] **R13L** — PL BAY MECH PWR SYS 1, SYS 2 — ON (держать до конца 4.2)
- [ ] **A8A2** — поднять крышку PORT RMS COVER
- [ ] **A8A2** — PORT RMS RETENTION LATCHES — RELEASE
- [ ] Ждать ≈ 8–18 с, талбак REL
- [ ] **A8A2** — PORT RMS RETENTION LATCHES — OFF
- [ ] **A8A2** — PORT RMS — DEPLOY
- [ ] Ждать ≈ 34–68 с, талбак DPY
- [ ] **A8A2** — PORT RMS — OFF
- [ ] **A8A2** — RMS SELECT — PORT
- [ ] **A8A2** — RMS POWER — PRIMARY (проверить)
- [ ] **A8A1** — MASTER ALARM — заглушить
- [ ] **A8A1** — SHOULDER BRACE RELEASE: потянуть рычаг, отклонить к PORT, держать ≈ 9 с
- [ ] Талбак REL

> REACH LIM и MASTER ALARM в позе укладки — норма. Рычаг тянуть левой кнопкой мыши, не отпуская сдвинуть курсор вправо на ≈ 20% ширины рычага.

### 4.3 Программа PDRS в GPC

- [ ] **C2 RH** — SM в MM 201 или 202 (фаза 2)
- [ ] **C2 RH** — SPEC 94 PRO (PDRS CONTROL)
- [ ] **C2 RH** — ITEM 5 EXEC (I/O ON), если стоит OFF
- [ ] **A8A1** — выбрать MODE
- [ ] **A8A1** — нажать ENTER

> Режимы SINGLE, END EFF, ORB UNL, ORB LD, PL, OPR CMD, AUTO 1–4 идут через GPC. DIRECT и BACKUP аппаратные. Режим принимается только по ENTER. Движение отстаёт от ручки на цикл программы (≈ 80 мс), это норма.
>
> Если рука не слушается: проверить SM MM, I/O ON, ENTER, RMS SELECT, BRAKES, SAFING, SHOULDER BRACE. Ctrl+Shift+A возвращает прямое управление.

### 4.4 Выход руки из позы укладки

В позе укладки плечо и локоть стоят за программными упорами (нужно SP ≥ +0,6°, EP ≤ −0,4°). В SINGLE упоры за пределом отключены.

- [ ] **A8A1** — MODE — SINGLE, ENTER
- [ ] **A8A1** — PARAMETER — JOINT ANGLE
- [ ] **A8A1** — JOINT — SHOULDER PITCH
- [ ] **A8A1** — SINGLE/DIRECT DRIVE вверх (+), держать до SP > +2,6°
- [ ] **A8A1** — JOINT — ELBOW
- [ ] **A8A1** — DRIVE вниз (−), держать до EP < −2,4°
- [ ] **A8A1** — SOFT STOP и REACH LIM погасли
- [ ] **A8A1** — MODE — END EFF, ENTER
- [ ] **A8A1** — END EFFECTOR MODE — AUTO
- [ ] **A8A1** — PARAMETER — POSITION X/Y/Z

> Vernier ≈ 0,42°/с (≈ 7 с на плечо), Coarse (Ctrl+O) ≈ 1,27°/с. Если лампы не погасли, добавить 1–2°.

### 4.5 Кому достаются ручки

> На заднем посту RMS ручки и клавиши управляют рукой автоматически, на остальных местах RCS. Снаружи (внешний вид): рука, если она выбрана и под питанием, иначе RCS. Ctrl+A переворачивает, на экране подпись «Controlling RMS» или «Controlling RCS». Для RCS с мест командира или пилота нужны замкнутые DDU и FLT CNTLR POWER.

### 4.6 Захват OBSS (по реальному плану инспекция теплозащиты)

OBSS стоит на правой опоре (в игре — «Payload MPM» с механизмом правого борта). По реальному плану STS-126 рука берёт OBSS, и экипаж осматривает теплозащиту (в игре сенсоры OBSS не моделируются).

- [ ] **A8A2** — STARBOARD RMS COVER — поднять крышку (?)
- [ ] **A8A2** — STARBOARD RMS RETENTION LATCHES — RELEASE (?)
- [ ] Ждать ≈ 8–18 с, талбак REL
- [ ] **A8A2** — STARBOARD RMS RETENTION LATCHES — OFF
- [ ] **A3, окно** — подвести EE к GF на OBSS (камера WRIST)
- [ ] **A8A1** — END EFFECTOR MODE — AUTO
- [ ] **Ctrl+Enter** — захват
- [ ] Ждать CAPTURE, CLOSE, RIGID (≈ 7 с)
- [ ] **A8A1** — MODE — ORB LD или PL
- [ ] **A8A1** — поднять OBSS плавно (vernier) и вывести из опоры на 1–2 м

> Допуск захвата: по осям ≤ 10,2 см, ось EE против оси GF ≤ 10°. Порядок высвобождения OBSS с опоры в SSV по реальной процедуре не сверен: если рука не берёт OBSS, проверьте латчи правой опоры и MRL (?). Перед работой руки время не ускорять.

---

## Фаза 5. Встреча: подготовка (по реальному плану FD03, МЕТ 1 сут ≈ 12:00)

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

> Реально сначала запускается самопроверка радара ITEM 7 (≈ 3 мин) и проверяются сигналы SCAN WARN, TRACK, SEARCH; в SSV самопроверка на SPEC 201 не реализована, поэтому пункт пропущен. Для МКС радар работает в пассивном режиме (RDR PASSIVE), без ответчика.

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

> ITEM 4 (SV SEL: PROP / FLTR) в SSV сейчас не реализован, SPEC 34 тоже может не соответствовать реальному (?). Бортовой вектор МКС загружается при включении REL NAV с ошибкой по настройке `RelNavTargetError`; фильтр уточняет его по радару и звёздному датчику.

### 4.4 Ориентация на цель [9A, 9B, 12A]

- [ ] **C2 LH** — SPEC 22 PRO (UNIV PTG)
- [ ] **UNIV PTG** — CNCL — ITEM 21 EXEC
- [ ] **UNIV PTG** — TGT ID — ITEM 8 +1 EXEC (цель: МКС) (?)
- [ ] **UNIV PTG** — BODY VECT — ITEM 14 +3 EXEC (−Z)
- [ ] **UNIV PTG** — P — +90, Y — 0, OM — 0 (по реальному листу) (?)
- [ ] **UNIV PTG** — TRK — ITEM 19 EXEC
- [ ] **A6U** — DAP: A / AUTO / VERN
- [ ] Дождаться окончания разворота, ось −Z смотрит на МКС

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

Порядок по реальному плану STS-126: NC1 (МЕТ ≈ 3:15, OMS), затем NH (≈ 1 сут 16:00), NC4 (≈ 17:00), Ti (≈ 19:00), затем MC. Файл FDO миссии (`Config\MFD\ShuttleFDOMFD\STS-126.txt`, MCT) перечисляет манёвры: OMS-2, NC-1, NC-2, NPC, NC-3, NH, NC-4, TI, MC-4.

- [ ] **C2 LH** — OPS 202 PRO (ORBIT MNVR EXEC)
- [ ] **C3** — OMS ENG LEFT, RIGHT — ARM/PRESS
- [ ] **O14, O16** — L, R OMS ENG VLV — ON
- [ ] **C2 LH** — ITEM 22 EXEC (LOAD) после ввода цели манёвра (?)
- [ ] **C2 LH** — ITEM 23 EXEC (TIMER)
- [ ] **C2 LH** — ITEM 27 EXEC (MNVR)
- [ ] Дождаться мигания EXEC за ≈ 15 с до TIG
- [ ] **C2 LH** — EXEC
- [ ] **C3** — OMS ENG LEFT, RIGHT — OFF (после жжения)

> Малые манёвры (MC, часть Ti) выполняются струями RCS по +X (карточка RCS BURN) и ручкой THC. TIG и ΔV берите из FDO MFD (план MCT этой миссии), бланков в игре нет (?).

---

## Фаза 6. Финальный подход и стыковка (по реальному плану МЕТ 1 сут ≈ 20:30–21:01)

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
- [ ] **A6U THC** — подойти к МКС по R-bar, дальность < 600 футов
- [ ] **A6U THC** — выйти на V-bar, держать ось в коридоре цели
- [ ] **A6U THC** — скорость сближения на последних 30 футах ≈ 0,1 фт/с
- [ ] **A6U** — при отказе PWR, DAMPING, CAPTURE (< 30 футов) — NO-GO: отход по коридору

> В реальном STS-126 подход идёт с кувырком RPM (разворот для съёмки теплозащиты станцией) и по V-bar. Реально NO-GO за 30 футов при отказах: POWER FAILED OFF, DAMPING tlm FAILED ON, CAPTURE lt FAILED ON, FIXERS tlm FAILED ON.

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

> Допуск захвата в игре и реально строг: боковое смещение и угол должны быть в пределах допуска, иначе захват не произойдёт. Контакт и захват приходятся на МЕТ ≈ 1 сут 21:01.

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

## Фаза 7. После стыковки (МЕТ 1 сут ≈ 21:01 и далее)

### 6.1 Отключить контроллер и вернуть управление

- [ ] **A6U** — DAP: B / FREE / ALT (после жёсткой стыковки орбитер и станция одно тело) (?)
- [ ] **A6U** — DAP TRANSLATION: PULSE, ROTATION: DISC RATE
- [ ] **F7** — нет активных тревог

### 6.2 Проверки утечки люка

Реальный раздел 8-11 «POST DOCKING HATCH LEAK CHECK» книги Rendezvous STS-126.

- [ ] **A7A3** — VESTIBULE DEPRESS VALVE SYS 1, SYS 2 VENT — CLOSE
- [ ] **A7A3** — VESTIBULE DEPRESS VALVE SYS 1, SYS 2 VENT ISOL — CLOSE
- [ ] **C2 RH** — SM 177 EXTERNAL AIRLOCK: записать EXT A/L PRESS и A/L-VEST P
- [ ] Ждать 20 мин
- [ ] **C2 RH** — SM 177: сравнить EXT A/L PRESS и A/L-VEST P с первыми записями (изменение < 0,16 psia / 0,16 psid) (?)

> В SSV давление в стыковочном узле и утечки не моделируются: SPEC 177 и клапаны могут быть только индикацией (?). Реально потом наддувают переходник, открывают люк (по графику FD03: HATCH LEAK CK, ODS PREP FOR INGRESS, HATCH OPEN около МЕТ 1 сут 22:00).

---

## Фаза 8. Расстыковка (по желанию)

Время расстыковки STS-126 по плану в прочитанных страницах не просматривалось (?). Порядок по разделу 2-6 «UNDOCKING OPERATIONS [6A]».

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

## Фаза 9. Укладка RMS

- [ ] **A8A1** — вести руку в pre-cradle по PARAMETER — JOINT ANGLE
- [ ] **A8A1** — MODE — SINGLE (с ENTER) или DIRECT для последних градусов
- [ ] **A8A1** — все шесть суставов в 0,0° ± 0,1°
- [ ] **A8A2** — талбаки PORT RMS RETENTION LATCHES READY FOR LATCH FWD, MID, AFT
- [ ] **A8A2** — PORT RMS RETENTION LATCHES — LATCH
- [ ] Ждать ≈ 8–18 с
- [ ] **A8A2** — PORT RMS RETENTION LATCHES — OFF
- [ ] **A8A2** — PORT RMS — STOW
- [ ] Ждать ≈ 34–68 с, талбак STO
- [ ] **A8A2** — PORT RMS — OFF
- [ ] **A8A2** — RMS SELECT — OFF
- [ ] **A8A2** — опустить крышку PORT RMS COVER

> END EFF останавливается на SOFT STOP (SP +0,6°, EP −0,4°), поэтому последние градусы только SINGLE или DIRECT. Камеры и свет оставить до закрытия дверей.

---

## Фаза 10. Расчёт схода (посадка Эдвардс, временная полоса 04L)

Нужное время посадки STS-126: 30.11.2008 ≈ 21:25 UTC (МЕТ ≈ 15 сут 20 ч 29 мин). Файл FDO миссии есть (`STS-126.txt`): DLO и TLO он задаёт сам.

- [ ] **O3, F7** — проверить запас OMS на сход, тревог нет
- [ ] **FDO MFD** — F3 → Endeavour, Ctrl+F4, SEL → Shuttle FDO MFD
- [ ] **FDO CFG** — DLO `2008:320`
- [ ] **FDO CFG** — TLO `00:55:39.000`
- [ ] **FDO DOP** — STA `15:17:00:00`, END `15:23:00:00` [E]
- [ ] **FDO DOP** — SIT ConUS, CLC
- [ ] **FDO DOP** — найти строку EDT04L (EDT22R / EDT04L) с кодом освещения `ar` или `bs`
- [ ] **FDO DOP** — записать TIG MET и SITE
- [ ] **FDO DMP** — ITI «TIG fixed», TIG из DOP, WAS 0
- [ ] **FDO DMP** — TPR и TBU 2OMS, SIT `EDT04L`, DTS, CLC
- [ ] **FDO DMP** — записать TIGMET, C1, C2, HT, THETA, PL, DVPR, TFF

> Номер площадки для HORIZ SIT (ITEM 41) берётся из таблицы площадок миссии: у STS-126 EDT22R / EDT04L = **40**, EDW22 / EDW04 = 45, EDW15 / EDW18L = 44, NOR17 / NOR23 = 42, KSC15 / KSC33 = 1. В сценарии Landing стоит LSID 40, RWID 2 (полоса 04L). Реально посадка на Эдвардс из-за погоды на KSC.

---

## Фаза 11. Уборка отсека (за ≈ 2–3 ч до TIG)

- [ ] **A8A3** — APDS CONTROL COMMANDS POWER OFF — нажать (кольцо в FINAL POSITION)
- [ ] **A8A3** — APDS POWER ADS, BDS, CDS — OFF, CONTROL PANEL POWER A, B, C — OFF (по книге: DOCKING MECHANISM POWERDOWN)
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

## Фаза 12. Сход с орбиты (OPS 301 → 303)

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
- [ ] **C2** — ITEM 41 +40 EXEC (EDT22R / EDT04L, полоса 04L)
- [ ] **C2** — RESUME
- [ ] **L2** — ANTISKID — ON
- [ ] **L2** — NOSE WHEEL STEERING — 1
- [ ] **L2** — ENTRY MODE — AUTO
- [ ] **F2, F4** — SPD BK/THROT AUTO горит
- [ ] **F6/F8 HYD/APU** — давление ≈ 3000 psi

---

## Фаза 13. Вход и посадка (OPS 304 → 305)

Сценарий STS-126 Landing: MM 304, APU работают, воздушный тормоз 80%, полоса 04L (RWID 2), шасси убрано.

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

> **На STS-126 тормозной парашют есть.** При `AutoActionDragChute = TRUE` он раскрывается сам при скорости ≤ 165 узлов после касания и отцепляется при < 60 узлов. Вручную: **F2** DRAG CHUTE ARM / DPY (поднять крышки) — раскрыть, **F4** DRAG CHUTE JETT — отцепить. Если скорость > 230 узлов, парашют рвётся. Смена знака крена на входе — норма.

---

## Нештатное

| Симптом | Причина | Что сделать |
|---|---|---|
| Рука не движется | SM не в MM 201/202, I/O OFF, не нажат ENTER, SHOULDER BRACE, BRAKES, SAFING | SPEC 94, ITEM 5; ENTER; проверить талбаки |
| RCS не отвечает у командира | DDU LEFT MN A/B открыты или F6 FLT CNTLR POWER OFF | Замкнуть автоматы, F6 ON |
| RCS не отвечает у пилота | DDU RIGHT MN B/C открыты или F8 OFF | То же справа |
| RCS не отвечает на заднем посту | A6U FLT CNTLR POWER OFF или DDU AFT открыты | A6U ON, замкнуть DDU AFT |
| Ручка идёт на руку, не на RCS | Ctrl+A или внешний вид | Ctrl+A, смотреть подпись «Controlling …» |
| Лампы A6U не горят | ANNUNCIATOR BUS SELECT — OFF | MN C или MN B |
| Нет картинки камер | R14 OPEN или не включены A7U | Замкнуть R14, фаза 4.1 |
| Двери PLBD не двигаются | Нет AC POWER или AUTO MODE SEL, MECH PWR / ENABLE | Фазы 3 и 11 |
| Манёвры на ускорении дёргаются | Тяга RCS не ограничена | MFD настроек: RCS full thrust to 5x или None |
| Корабль раскручивается после подключения педалей | Конфигурация контроллера | `Config\SSV\Controllers\README.txt`, в логе «Hand controllers:» |

## Чего нет или не проверено

- В игре чек-лист не проходился. Предустановки STS-126 прочитаны из файлов сценариев. Груза MPLM Leonardo в конфигурации игры нет (в отсеке только OBSS).
- Цели OMS-2 и манёвры встречи берутся из FDO MFD (файл миссии `STS-126.txt`); окно DOP введено как оценка `[E]`.
- **Встреча.** Шаги [4A]–[22A] и стыковка APDS взяты из реальной книги Rendezvous STS-126 и переведены на экраны SSV. SPEC 33: ITEM 4 (SV SEL), 5 и 11 в SSV не реализованы, SPEC 34 не сверен, самопроверка радара ITEM 7 на SPEC 201 нет (?). Кувырок RPM и съёмка теплозащиты станцией не моделируются.
- **OBSS.** Снятие OBSS с опоры (правый «Payload MPM»), положения переключателей правого борта на A8A2 и сенсоры OBSS в игре не проверены (?).
- Положения переключателей и ламп APDS в игре не проверялись (?). Давление в стыковочном узле, утечки люка и обмен грузом не моделируются.
- Автоматическое SAFING руки не реализовано. Нагрузки на руку от вращения корабля не моделируются.
- ADI: рыскание не «прижимается» в LVLH на подъёме и спуске, на спуске всегда LVLH, ATT REF только Ctrl+R, ошибки от UNIV PTG не подаются.
- Ориентация идеальная: дрейфа IMU и выравнивания по звёздам нет.
- Свет: аварийное освещение и свет межпалубья есть, подсветка букв на панелях не реализована.
- Из реальных документов прочитаны: Post Insertion STS-126 (RAD ACT, ориентация открытия дверей, звёздный датчик, двери, Ku), книга Rendezvous STS-126 (шаги встречи, APDS, DOCKING SEQUENCE, UNDOCKING OPERATIONS), сводные графики FD01 и FD03 плана полёта. Книги Ascent и Entry STS-126 загружены, но читались не полностью; общие процедуры подъёма, схода и входа взяты из STS-31 и сверены с COM.
