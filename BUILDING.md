# Building SSV from source / Сборка SSV из исходников

## Build and install from Git

From the checkout root, run:

```powershell
.\build-and-check.ps1 -Orbiter 'H:\!SSV\Orbiter2024' -Fdo 'H:\!SSV\FDO'
```

Set `SSV_ORBITER` and `SSV_FDO` for machine-specific paths. Explicit arguments take precedence. With neither set, the script looks for sibling directories named `Orbiter2024` and `FDO`. When changing SDKs, check that existing junctions under both projects' `Orbitersdk` directories point to the intended SDK.

Requirements are Orbiter 2024 x86 with its SDK and XRSound headers, a separate [Shuttle FDO MFD](https://github.com/indy91/Shuttle-FDO-MFD) checkout, Visual Studio Build Tools with x86 C++, ATL, a Windows SDK and AddressSanitizer support, plus Python 3 and PyInstaller (`python -m pip install pyinstaller`). For VS 2022 pass `-Toolset v143`, and select an installed `-WinSdk` if needed. No machine-local SSV script or config is required. The licensed HST(EX) dependencies are provided with SSV.

For a single-branch clone, if the code reference check cannot find its baseline, run `git fetch origin trunk:refs/remotes/origin/trunk`.

The script builds SSV, FDO and flight-report, runs both report self-tests and `check-all.ps1 -Tests -Asan`, then requires Orbiter to be closed before installing. Each run keeps its staged files, previous versions of overwritten files and a SHA-256 manifest under `build\install-*`. Every copied file is verified. For rollback, close Orbiter, restore the contents of `backup` and remove files introduced by that run, marked `Existed=False` in `manifest.csv`. The backup and manifest are also available after a copy or hash verification failure.

## Documentation and checklist resources

The public Markdown/PDF reference checklists are tracked under `Doc/SSV` and interactive checklist assets under `Doc/SSV/Checklists` and `Textures/SSV/ChecklistMFD`. `tools/distribution-content.json` lists mandatory files. The installation stage and release archive are checked against this list and the SHA-256 of every source file. Do not copy the local workspace documentation tree or third-party/private mission files into `Doc/SSV`.

Run `python tools/check-distribution.py <stage-or-archive>` to verify completeness independently. The same check runs before assembly, after staging and after packaging; GitHub also verifies the final ZIP.

## Development checks

The scripts support Windows PowerShell 5.1 and PowerShell 7. Build parallelism defaults to one fewer logical processor than available; specify `-Threads 1` for a low-impact build or `-Threads 8` on a suitable workstation. `-Workers` controls independent harness processes (default up to four). Use `-Clean` to force rebuilding; unchanged MSBuild targets and Flight Report are reused otherwise. Test executables and objects are cached locally by build inputs, headers, compiler configuration and output identity. Header changes rebuild the dependent suite conservatively. Do not copy these caches between machines.

```powershell
$sdk = 'H:\!SSV\Orbiter2024\Orbitersdk\include'
$tests = '.\Orbitersdk\Space Shuttle Vessel\tests\run_tests.ps1'
& $tests -SdkInclude $sdk -Suite harness -Filter eps_powerdown -Workers 4
& $tests -SdkInclude $sdk -Suite all -Workers 4
& $tests -SdkInclude $sdk -Suite all -Asan -Workers 4
& $tests -SdkInclude $sdk -Suite harness -Sequential
& $tests -SdkInclude $sdk -Suite all -Profile -Workers 4
.\tools\check-all.ps1 -Tests -Asan -SdkInclude $sdk -Workers 4
```

`-Profile` runs each test in a separate process, including the short math tests, and records wall time, process CPU time and peak working set where available. `-Sequential` retains the original registry-order run in a single process per suite. The default runs math in one process and harness in isolated processes when workers exceed one. The scheduler starts from baseline estimates and uses prior successful per-test timings, longest first, with dynamic dispatch. The 12 independent LVLH acceleration cases are separately registered (131 harness entries rather than 120; the same 30,909 checks are expected). JSON results, individual logs and timing history are in `build/tests` and `build/tests-asan`. Failure, missing summaries, crashes and zero-check tests fail the run. Remove old test run directories from these build folders only when no tests are active; timing history is optional. Build generated headers after changes to meshes or COMPOOL definitions (`tools/build.ps1 -HeadersOnly -Orbiter ...`).

CI selects tests against the last successful ancestor. Test-only changes run their affected suite, documentation and Flight Report changes run static and report checks, other inputs conservatively invoke full normal and ASan jobs. Manual full CI and release tags require clean normal and ASan verification. A tag may reuse the clean modules from a successful full workflow for the exact commit only when GitHub confirms both required jobs succeeded, the artifact is available and the configuration and every module hash match its manifest. Flight Report is built and self-tested during packaging. A missing prior qualifying run triggers fresh clean verification; `force_full` on manual release dispatch requests fresh checks even when reuse is available. The publication job checks the package checksum and exact tag commit after these gates. Working branch runs never publish; outdated runs are cancelled. Cache entries from other commits are used only for dependencies and timing estimates.

---

## Сборка и установка из Git

Из корня `H:\!SSV\SSV-current` запустите в PowerShell:

```powershell
.\build-and-check.ps1 -Orbiter 'H:\!SSV\Orbiter2024' -Fdo 'H:\!SSV\FDO'
```

Переменные окружения `SSV_ORBITER` и `SSV_FDO` задают пути для конкретной машины. Аргументы имеют приоритет. Если пути не заданы, скрипт ищет соседние каталоги `Orbiter2024` и `FDO`. При смене установки проверьте, что ранее созданные junction в `Orbitersdk` проектов SSV и FDO указывают на нужный SDK.

Нужны Orbiter 2024 x86 с SDK и XRSound headers, отдельный checkout [Shuttle FDO MFD](https://github.com/indy91/Shuttle-FDO-MFD), Visual Studio Build Tools с C++ x86, ATL, Windows SDK и поддержкой ASan, а также Python 3 и PyInstaller (`python -m pip install pyinstaller`). Для VS 2022 укажите `-Toolset v143`, при необходимости выберите установленный `-WinSdk`. Сборка не требует локального файла настроек или дополнительных скриптов SSV. Лицензионные зависимости HST(EX) поставляются вместе с SSV.

Если клонировали только рабочую ветку и справочник сообщает об отсутствии базы сравнения, выполните `git fetch origin trunk:refs/remotes/origin/trunk`.

Скрипт собирает SSV и FDO, собирает flight-report и выполняет оба его self-test, запускает полный `check-all.ps1 -Tests -Asan`, затем проверяет, что Orbiter закрыт. При сбое на этих этапах установка не начинается. Для каждого запуска создаётся `build\install-*`. Подкаталог `stage` содержит подготовленные файлы, `backup` — прежние версии всех заменяемых файлов, `manifest.csv` — относительные пути, признак существования до установки и SHA-256 новых файлов. После копирования SHA-256 каждого файла сверяется с манифестом.

Для отката с закрытым Orbiter скопируйте содержимое `backup` поверх папки игры и удалите только добавленные этим запуском файлы, отмеченные `Existed=False` в манифесте. Если установка остановилась при копировании или проверке хеша, каталог с резервной копией и манифестом сохраняется. Остальные файлы Orbiter не удаляются.

## Проверки при разработке

Скрипты совместимы с Windows PowerShell 5.1 и PowerShell 7. По умолчанию сборка использует на один логический процессор меньше, чем доступно. Для фоновой работы задайте `-Threads 1`, для рабочего ПК — подходящее число потоков. `-Workers` задаёт число отдельных процессов harness (по умолчанию до четырёх). `-Clean` принудительно пересобирает компоненты. В остальных случаях MSBuild и Flight Report используют предыдущие результаты при совпадении входных данных. Кэш тестовых объектов учитывает исходники, заголовки, конфигурацию компилятора и хеш исполняемого файла. Изменение заголовка консервативно пересобирает зависимый набор. Кэши между машинами не переносить.

Команды быстрого, полного, ASan, последовательного и профилировочного прогона приведены в английской части выше. `-Profile` запускает каждый тест отдельно, включая короткие math-тесты, сохраняет длительность, процессорное время и пиковый working set (если ОС предоставляет данные). `-Sequential` сохраняет прежний порядок регистрации и один процесс на набор. По умолчанию math выполняется одним процессом, harness — изолированными процессами при `-Workers` больше одного. Планировщик использует исходные оценки и накопленные длительности успешных тестов, динамически выдавая самые долгие первыми. 12 независимых сценариев LVLH при разном ускорении теперь зарегистрированы отдельно (131 тест harness вместо 120; число проверок ожидается прежним, 30 909). JSON, индивидуальные журналы и история времени сохраняются в `build/tests` и `build/tests-asan`. Ненулевой код возврата, падение процесса, отсутствие итоговой строки и нулевое количество проверок приводят к отказу. Старые каталоги прогонов можно удалять только после завершения тестов. При изменении meshes или COMPOOL обновите генерируемые заголовки (`tools/build.ps1 -HeadersOnly -Orbiter ...`).

CI определяет объём проверок по изменениям со времени последнего успешного предка. Изменения только тестов запускают соответствующий набор, документации и Flight Report — статические проверки и self-test отчёта, прочие изменения — полный normal и ASan. Ручной полный запуск и релизный тег требуют чистой сборки и всех тестов. При выпуске можно использовать модули чистой сборки предыдущего успешного полного workflow только для того же коммита: GitHub должен подтвердить успешные normal и ASan jobs, а конфигурация и хеш каждого модуля должны совпасть с манифестом артефакта. Flight Report собирается и проходит self-test при упаковке. При отсутствии подходящего прогона выполняется чистая проверка; `force_full` при ручном релизном запуске принудительно повторяет её. Публикация сверяет SHA-256 пакета и коммит тега после всех барьеров. Устаревшие прогоны рабочих веток отменяются, рабочие ветки не публикуются. Между коммитами кэшируются зависимости и оценки времени тестов.
