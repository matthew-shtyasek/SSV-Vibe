# Архитектура доработок SSV-Vibe (ветка dev/next)

Файл описывает то, что добавлено в этом форке поверх upstream (GLS-SSV, ветка trunk). Список файлов с назначением каждого: [CODE_REFERENCE.md](CODE_REFERENCE.md) (генерируется из шапок файлов: `python tools/gen-code-reference.py`). Значения, взятые из документов, в коде привязаны к источнику в комментарии; оценки без документа помечены `[E]`.

## Слои

1. **Чистые модели** (заголовки `OV/*.h`, без вызовов Orbiter, проверяются юнит-тестами):

   | Область | Файлы |
   |---|---|
   | Гидравлика, APU | `HydModel.h`, `HydActuator.h`, `APUModel.h`, `Dispersion.h` |
   | Рука RMS | `RMSMath.h`, `RMSKin.h`, `RMSDynamics.h`, `RMSMotors.h`, `RMSReaction.h`, `MassProps.h`, `FreeMoveMath.h`, `PDRSLogic.h`, `PDRSProtocol.h` |
   | Двигатели ориентации и клапаны | `RCSJets.h`, `RCSValves.h`, `RCSMath.h` |
   | Электропитание | `EPSModel.h`, `EPSItems.h`, `EPSLines.h` |
   | Навигация и наведение | `RelNavFilter.h`, `PTGMath.h`, `ADIMath.h` |
   | Освещение кабины | `LightingMath.h`, `CabinLightingData.h` (генерируется `tools/gen-cabin-lighting-data.py`) |
   | Пульты и настройки | `ControllerMath.h`, `SettingsModel.h`, `FlightLog.h` |

   Правило: логика и числа живут здесь; Orbiter-часть только читает входы, вызывает модель и применяет результат.
2. **Связка с Orbiter** (`.cpp` рядом): `Atlantis`, `APU`, `WSB`, `AeroSurfaces`, `RMS`/`MPM`, `RCSFeed`, `eps/PowerSystem`, `eps/PRSD`, `CabinLighting`, `HandControllers`, `SettingsMFD`.
3. **ПО GPC** (`dps/`): `OrbitDAP`, `TransitionDAP`, `UniversalPointing` (SPEC 22), `StateVectorSoftware` (SPEC 33, REL NAV), `PDRS_SOP`, `SMDisplays` (SPEC 69, 78, 201 и др.).
4. **Кабина** (`vc/`): панели и компоненты (`DimmerKnob`, `F9Selector`, `PanelA14` и т.д.). Панели и ПО общаются только через дискретные шины.

## Шины (`DiscreteBundle`), введённые в этом форке

| Шина | Назначение |
|---|---|
| `KU_GNC`, `KU_GNC2` | данные радара Ku для GNC; `KU_GNC2`: 0 EL, 1 AZ факт, 2 RDR RNG MIN, 3 PTG INH, 4 PTG OVRD |
| `RMS_PYRO` | пиро сброса руки: линия 2i сброс, 2i+1 гильотина (рычаги 0-4); 10 GND RESET, 11 DEADFACE |
| `CABIN_LTG_SW` и соседние | выключатели и ручки освещения кабины (`CabinLighting.h`) |
| шины клапанов OMS/RCS | переключатели и таллбэки панелей O7, O8 (`RCSValves.h`) |

## Журналы и настройки

- Журналы пишутся в `SSV_FlightLogs\<тег>_<дата>_<время>.log` (`FlightLog.h`): гидравлика, RESP (поверхности), EPS, вращение Хаббла.
- Опции: `Config\SSV\Settings.cfg`, редактируются страницами SETTINGS, REALISM и CONTROLLERS в Settings MFD (`SettingsModel.h` — список и допустимые значения). Примеры: `RMSRandomFailures`, `RelNavTargetError`, `EPSTolerances`, `EPSRandomFailures`.
- Контроллеры: `Config\SSV\Controllers\*.cfg` (`HandControllers`).

## Сборка и тесты

- Сборка: `tools\build.ps1 -Orbiter <каталог Orbiter> -Threads 2 -Priority BelowNormal` (описание в `DEV_BUILD.md`, `DEV_BUILD_RU.md`).
- Тесты: `Orbitersdk\Space Shuttle Vessel\tests\run_tests.ps1 -SdkInclude <Orbiter>\Orbitersdk\include`. Сообщения LNK2019 при сборке тестов ожидаемы (линковка с `/FORCE`).
- Тесты покрывают только чистые модели; поведение в игре (панели, анимации, звук) проверяется вручную, список для проверки в `STATE.md` и `PLAN.md` (вне репозитория).

## Добавление нового кода

- Новое число или правило: сначала в чистую модель + тест, затем подключение в Orbiter-часть.
- Новая шина: описать в таблице выше и в шапке файла, который её создаёт.
- Новый файл: первой строкой комментарий о назначении (или блок лицензии с описанием), затем `python tools/gen-code-reference.py`.
