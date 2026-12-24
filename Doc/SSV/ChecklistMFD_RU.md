# Checklist MFD — руководство

Источник: [SSV-Checklist 1.2](https://github.com/airqualityanthony/SSV-Checklist), коммит `3780e563b812a29bd3624da70fe82962152c07f7`. Автор airqualityanthony; основа — Project Apollo NASSP. Лицензия и исходное руководство в `Checklists`. Таблицы содержат исходные процедуры, часть которых требует ручного подтверждения.

После установки SSV-Vibe с интегрированным Checklist MFD откройте обычный MFD или ExtMFD (Ctrl+F4, External MFD, если ExtMFD включён в Launchpad), выберите Checklist. NAV открывает список процедур, SEL выбирает, PRO подтверждает пункт вручную, UNDO возвращает предыдущий пункт, INFO показывает условие и текущее положение. AUTO позволяет отмечать подтверждённые положения переключателей автоматически; FLSH выделяет текущий орган управления, если поддерживается. Используйте PDF из Doc/SSV для полной процедуры и пояснений.

Автоматическое выполнение EXEC отключено в SSV-Vibe. AUTO проверяет фактическое положение доступного органа управления; пункт без подтверждаемого состояния требует PRO, а INFO показывает NOT FOUND, если орган недоступен. Навигация и прогресс объединены одним контроллером корабля и сохраняются в сценарии. Не подменяйте модуль SSV_OV.dll бинарником оригинального дополнения.


## Процедуры форка

Во всех таблицах доступны вручную выбираемые группы Fork Prelaunch, Ascent MECO ET, Post Insertion, OMS Maneuver, Orbit Operations, EPS Nominal, APU HYD Start, Deorbit Entry, Approach Landing, Postlanding Safing. Для STS-101 и STS-31 добавлены общие процедуры без переноса чужих I-loads, TIG или ΔV. В остальном сохранены исходные миссионные процедуры SSV-Checklist. Ссылки на однозначные органы управления приведены к формату панель:имя. Обновление из оригинала: `python tools/adapt-checklists.py <upstream-checklists-directory>` (xlrd, xlwt, xlutils в рабочем окружении).
