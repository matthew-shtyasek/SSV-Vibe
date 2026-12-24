# STS-8 (Challenger, PFTA): чек-лист для SSV-Vibe

Сборка dev/next (после 1.17-dev.4) · редакция 31.10.2026

## Как пользоваться

Чек-лист сделан под **SSV-Vibe (Orbiter 2024)**, миссию **STS-8, Challenger** (Трули, Брандинштейн, Блуфорд, Гарднер, Торнтон; ночной старт и ночная посадка), сценарии из `Historic missions\STS-8`. Одна строка — одно действие. В начале строки **панель** (или экран), затем только само действие. Пояснения вынесены в блок «Заметки» после группы строк.

**Откуда процедуры.** Порядок и числа сверены с Crew Operations Manual (COM, USA007587 Rev. A) и с реальным планом экипажа STS-8 (Crew Activity Plan, Final Rev A, 10.08.1983, библиотека ibiblio): таблица 9-3 «RMS and PFTA operation times» и сводный график 3-2 легли в основу фазы 6. Что в реальном полёте было иначе, чем в игре, написано в заметках.

**В игре чек-лист целиком не проходился.** Что не проверено, помечено «?» и собрано в конце.

**Обозначения.** `R2` — панель. **ITEM n EXEC**, **OPS 201 PRO**, **SPEC 94 PRO** — кнопки виртуальной клавиатуры. **C2 LH** клавиатура IDP 1 (GNC), **C2 RH** клавиатура IDP 2 (SM). MM — основной режим. Клавиши Orbiter: **Ctrl+A** ручки ↔ рука; **Ctrl+Shift+A** рука через GPC / напрямую; **Ctrl+Enter** захват; **Ctrl+Backspace** отпускание; **Ctrl+O** Coarse/Vernier; **Ctrl+R** ATT REF (ADI); **Ctrl+G** / **G** шасси.

### Сценарии

| Файл | Состояние |
|---|---|
| STS-8 Launch | LC-39A, T-9:00, ночь, APU выключены, PFTA в отсеке на защёлках, рука уложена |
| STS-8 Night Landing | МЕТ ≈ 6 сут 1 ч 3 мин, MM 305, заход на Эдвардс, полоса 22, ночь, воздушный тормоз 65%, PFTA в отсеке |

Сценариев «In orbit» и «Rendezvous» у STS-8 нет: орбитальную часть проходят из Launch (ускорением времени).

Особенности: Challenger (OV-099), пять человек, **есть антенна Ku**, портовый манипулятор SN 201, груз PFTA (Payload Flight Test Article, 3383 кг) на пяти защёлках (PL SEL 1) и двух захватных фиксаторах (GF). Тормозного парашюта нет. Старт 30.08.1983, 06:32 UTC, наклонение цели 28,5°. Посадка 05.09.1983 около 06:40 UTC на Эдвардс, полоса 22.

**Задняя панель (A6U) в сценарии Launch:** FLT CNTLR POWER — OFF, ANNUNCIATOR BUS SELECT — MN C (лампы уже работают). FLT CNTLR POWER включается в фазе 2.

### Кто где

| Фаза | Места | Где настраивается DAP и ADI |
|---|---|---|
| Подъём, OMS-1, OMS-2 | Командир и пилот в креслах | C3 (кнопки DAP), F6 / F8 (ADI) |
| После OMS-2 | Экипаж отстёгивается | + задний пост A6U (работа с рукой) |

### Реальный план STS-8 (график 3-2 и таблица 9-3 плана экипажа)

| МЕТ | Событие |
|---|---|
| 0:00 | Старт, OMS-1, OMS-2, затем пост-вставка и операции с дверями отсека |
| ≈ 1:00–3:00 | Пост-вставка, загрузка PCMMU, манёвр ZLV, выставка IMU |
| ≈ 6:40 | Проверка руки RMS C/O (55 мин, без груза) |
| 2 сут 0:00 | Включение руки, расстыковка PFTA на GF 2 (0:10, 20 мин) |
| 2 сут 0:30 | Испытание FCS/RMS (35 мин) |
| 2 сут 1:05 | Взаимодействие RMS и основных двигателей RCS (75 мин) |
| 2 сут 3:20 | Гашение колебаний (LSS vibration damping, 60 мин) |
| 2 сут 4:20 | Оценка автоматического режима (25 мин) |
| 2 сут 4:45 | Укладка PFTA на штатное место (25 мин) |
| 2 сут 5:10 | Расстыковка в режиме DIRECT DRIVE (25 мин) |
| 2 сут 5:35 | Оценка системы управления (65 мин) |
| 2 сут 6:40 | Укладка PFTA в режиме DIRECT DRIVE (40 мин) |
| 2 сут 7:20 | Выключение руки |
| 3 сут | Испытания с GF 5 (DTO 0503) |

---

## Фаза 0. Земля: проверка и запуск APU

Сценарий STS-8 Launch (T-9:00, ночь). Отсчёт идёт сам. Подготовка APU по COM с T-6:15, запуск за 5 минут до старта.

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

Командир и пилот в креслах. Старт ночной.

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

> Выше заданного ускорения DAP ограничивает тягу RCS. Для RMS и дверей держать 1×.

---

## Фаза 3. Открытие грузового отсека

Сценария In orbit у STS-8 нет: после старта двери закрыты, фаза нужна. Антенна Ku на STS-8 есть.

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

## Фаза 4. Подготовка к работе с манипулятором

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

---

## Фаза 5. Захват PFTA и снятие с защёлок

### 5.1 Захват

- [ ] **A3, окно** — подвести EE к GF (камера WRIST), у PFTA два GF (в плане реального полёта это GF 2 и GF 5)
- [ ] **A8A1** — END EFFECTOR MODE — AUTO
- [ ] **Ctrl+Enter** — захват
- [ ] Ждать CAPTURE, CLOSE, RIGID (≈ 7 с)

> Допуск проверяется в момент закрытия зажима: по осям ≤ 10,2 см, ось EE против оси GF ≤ 10°. Если CLOSE и RIGID есть, а CAPTURE нет — захвата не было: Ctrl+Backspace, отвести на 20–30 см, повторить.

### 5.2 Снятие с защёлок

Если груз держат защёлки и рука одновременно, RMS не двигается.

- [ ] **A6U** — PL RETEN LOGIC POWER SYS 1, SYS 2 — ON
- [ ] **A6U** — PAYLOAD SELECT — 1
- [ ] **A6U** — PAYLOAD RETENTION LATCHES 1–5 — RELEASE
- [ ] Ждать ≈ 30 с (до 60 с), все пять REL
- [ ] **A6U** — PAYLOAD RETENTION LATCHES 1–5 — OFF
- [ ] **C2 RH** — SPEC 97 PRO (PL RETENTION): PL SEL 1, у каждой защёлки «00/11»
- [ ] **C2 RH** — RESUME
- [ ] **A8A1** — режим ORB UNL, ORB LD или PL
- [ ] **A8A1** — поднять PFTA плавно (vernier) на 1–2 м

> Груз ≈ 3,4 т (PFTA), при `RMSPayloadMassEffect` рука реагирует медленнее.

---

## Фаза 6. Испытания руки с PFTA (по плану STS-8)

Реальный план (таблица 9-3): проверка руки без груза в МЕТ ≈ 6:40 первых суток, основные испытания с PFTA на GF 2 на третьих сутках, затем повтор на GF 5. В игре время во время движения руки ускорять нельзя.

### 6.1 Проверка руки без груза (RMS C/O)

- [ ] **A8A1** — MODE — SINGLE, ENTER
- [ ] **A8A1** — JOINT — SHOULDER YAW, DRIVE ± на 2–3°, вернуть
- [ ] **A8A1** — JOINT — SHOULDER PITCH, DRIVE ± на 2–3°, вернуть
- [ ] **A8A1** — JOINT — ELBOW, DRIVE ± на 2–3°, вернуть
- [ ] **A8A1** — JOINT — WRIST PITCH, YAW, ROLL по очереди, DRIVE ± на 2–3°, вернуть
- [ ] **A8A1** — MODE — DIRECT, ENTER
- [ ] **A8A1** — каждый сустав сдвинуть на 1–2° и вернуть (?)
- [ ] **A8A1** — MODE — END EFF, ENTER

> Реально: питание руки, проверка суставов, режимов и камер (RMS C/O 55 мин) и выключение (график 3-2). Режим DIRECT аппаратный, GPC в нём не участвует.

### 6.2 Расстыковка PFTA (МЕТ 2 сут 0:10)

- [ ] Захват GF 2 и снятие с защёлок — фаза 5
- [ ] **A8A1** — MODE — ORB LD или PL
- [ ] **A8A1** — вынуть PFTA из отсека на 1–2 м (vernier)
- [ ] **A8A1** — убедиться, что нет SOFT STOP и REACH LIM

### 6.3 Испытание FCS/RMS (35 мин)

- [ ] **A6U** — DAP SELECT — A, CONTROL — AUTO
- [ ] **A6U** — RCS JETS — NORM
- [ ] **F6, F8** — ADI ATTITUDE — LVLH
- [ ] **A8A1** — MODE — PL, ENTER
- [ ] **A8A1** — переместить PFTA по осям X, Y, Z на 1–2 м и вернуть
- [ ] **F6, F8** — следить за ошибкой ADI и работой струй RCS

> Проверка того, как автопилот держит ориентацию корабля, пока рука двигает груз. В SSV рука действует на корабль реакцией (`RMSReaction`), DAP её отрабатывает.

### 6.4 Взаимодействие RMS и PRCS (75 мин)

- [ ] **A6U** — TRANSLATION X, Y, Z — NORM
- [ ] **A6U** — CONTROL — AUTO
- [ ] **A6U THC** — короткий импульс по +X, следить за рукой и грузом
- [ ] **A6U THC** — короткий импульс по +Y, затем +Z
- [ ] **A6U RHC** — короткий импульс по тангажу, крену, рысканью
- [ ] **F7** — нет активных тревог

> Реально проверялось, как рука с грузом работает при включении основных двигателей RCS. Гашение колебаний (LSS vibration damping) в SSV не моделируется.

### 6.5 Оценка автоматического режима (25 мин)

- [ ] **A8A1** — MODE — AUTO 1, ENTER (?)
- [ ] Дождаться окончания движения по заданным точкам (?)
- [ ] **A8A1** — MODE — SINGLE, ENTER

> Содержимое последовательностей AUTO 1–4 в SSV не сверено с реальными для STS-8 (?).

### 6.6 Укладка PFTA и повторная расстыковка

- [ ] **A8A1** — MODE — PL, подвести PFTA к защёлкам отсека
- [ ] **A6U** — PAYLOAD RETENTION LATCHES 1–5 — LATCH (?)
- [ ] Ждать ≈ 30 с (до 60 с), все пять LAT
- [ ] **A6U** — PAYLOAD RETENTION LATCHES 1–5 — OFF
- [ ] **C2 RH** — SPEC 97 PRO: PL SEL 1, у каждой защёлки «11/00» (?)
- [ ] **A8A1** — MODE — DIRECT, ENTER
- [ ] **Ctrl+Backspace** — отпустить PFTA
- [ ] **A8A1** — повторить расстыковку (2 сут 5:10) и укладку (2 сут 6:40) в режиме DIRECT

> Реально DIRECT DRIVE — резервный режим (в SSV через GPC не идёт, сустав управляется напрямую).

### 6.7 Повтор на GF 5 (3 сут)

- [ ] **Ctrl+Backspace** — отпустить GF 2 (если держит)
- [ ] **A8A1** — подвести EE ко второму GF (камера WRIST)
- [ ] **A8A1** — END EFFECTOR MODE — AUTO
- [ ] **Ctrl+Enter** — захват
- [ ] Ждать CAPTURE, CLOSE, RIGID (≈ 7 с)
- [ ] **A8A1** — повторить 6.3–6.6

---

## Фаза 7. Укладка RMS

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

## Фаза 8. Расчёт схода (посадка Эдвардс, полоса 22, ночь)

Нужное время посадки STS-8: 05.09.1983 ≈ 06:40 UTC (МЕТ ≈ 6 сут 1 ч 8 мин). Файла FDO для STS-8 нет, значения вводятся вручную.

- [ ] **O3, F7** — проверить запас OMS на сход, тревог нет
- [ ] **FDO MFD** — F3 → Challenger, Ctrl+F4, SEL → Shuttle FDO MFD
- [ ] **FDO CFG** — DLO `1983:242`
- [ ] **FDO CFG** — TLO `06:32:00.000`
- [ ] **FDO DOP** — STA `05:21:00:00`, END `06:02:00:00` [E]
- [ ] **FDO DOP** — SIT ConUS, CLC
- [ ] **FDO DOP** — найти строку EDW22 (ночью свет `ar` и `bs` не подходят: нужен код ночной посадки) (?)
- [ ] **FDO DOP** — записать TIG MET и SITE
- [ ] **FDO DMP** — ITI «TIG fixed», TIG из DOP, WAS 0
- [ ] **FDO DMP** — TPR и TBU 2OMS, SIT `EDW22`, DTS, CLC
- [ ] **FDO DMP** — записать TIGMET, C1, C2, HT, THETA, PL, DVPR, TFF

> Номер площадки для HORIZ SIT (ITEM 41) берётся из таблицы площадок миссии: у STS-8 EDW22 / EDW04 = **45** (и 24), KSC15 / KSC33 = 25 (и 1), EDW05R / EDW23L = 21, NOR05 / NOR35 = 20. В сценарии Night Landing уже стоит 45. На ночную посадку в игре на EDW22 включены ксеноновые прожекторы полосы.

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
- [ ] **A7U** — PAYLOAD BAY FLOOD, RMS SPOTLIGHT PORT, CAMERA POWER RMS, TV POWER CONTR UNIT — OFF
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

> Парашюта на STS-8 нет, `AutoActionDragChute = FALSE`. Посадка ночная: полоса освещена ксеноновыми прожекторами, ориентируйтесь по ним. Смена знака крена на входе — норма.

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
| Двери PLBD не двигаются | Нет AC POWER или AUTO MODE SEL, MECH PWR / ENABLE | Фазы 3 и 9 |
| Манёвры на ускорении дёргаются | Тяга RCS не ограничена | MFD настроек: RCS full thrust to 5x или None |
| Корабль раскручивается после подключения педалей | Конфигурация контроллера | `Config\SSV\Controllers\README.txt`, в логе «Hand controllers:» |

## Чего нет или не проверено

- В игре чек-лист не проходился. Предустановки STS-8 прочитаны из файлов сценариев.
- Сценариев «In orbit» и «Rendezvous» у STS-8 нет. Цели OMS-1 и OMS-2 в файле миссии не заданы, файла FDO для STS-8 нет: значения берите с экрана, DOP вводите вручную (?).
- В реальном полёте на STS-8 развернули спутник INSAT-1B; в игре в отсеке только PFTA, спутника и PAM-D нет.
- Испытания 6.3–6.7 — это порядок по реальной таблице; конкретные органы управления (какие режимы руки и DAP) подобраны по аналогии с STS-31. Гашение колебаний (LSS vibration damping), последовательности AUTO 1–4 STS-8 и режим DIRECT DRIVE в реальном понимании в SSV не сверены (?).
- Защёлки PFTA при укладке: положение переключателя LATCH на A6U не проверялось (?).
- Автоматическое SAFING руки не реализовано.
- Нагрузки на руку от вращения корабля не моделируются.
- ADI: рыскание не «прижимается» в LVLH на подъёме и спуске, на спуске всегда LVLH, ATT REF только Ctrl+R, ошибки от UNIV PTG не подаются.
- Ориентация идеальная: дрейфа IMU и выравнивания по звёздам нет.
- Свет: аварийное освещение и свет межпалубья есть, подсветка букв на панелях не реализована.
- Из реальных документов прочитаны лишь сводный график 3-2, таблица 9-3 и страницы 90, 97 плана экипажа STS-8. Общие процедуры вставки и схода взяты из STS-31 и сверены с COM.
