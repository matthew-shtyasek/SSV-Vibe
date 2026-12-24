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
