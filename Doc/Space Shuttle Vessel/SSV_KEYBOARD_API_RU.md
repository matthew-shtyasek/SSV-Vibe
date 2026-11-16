# Внешняя клавиатура DPS (плагин SSV_Keyboard) — окно, протокол, API

Плагин `SSV_Keyboard.dll` показывает клавиатуру DEU шаттла в отдельном окне и принимает нажатия
с клавиатуры ПК, из текстовой строки, по UDP (Stream Deck, Arduino, скрипты) и из других плагинов.
Он не имеет собственной логики DPS: каждое нажатие уходит в тот же `IDP::PutKey`, что и щелчок мышью
по клавиатуре в кабине. Поэтому всё, что зависит от питания и переключателей, работает как на шаттле.

## Включение

1. Launchpad → вкладка *Modules* → включить **SSV_Keyboard** (файл `Modules\Plugin\SSV_Keyboard.dll`).
2. В симуляции: `Ctrl+F4` → *SSV Keyboard*. Окно работает и в полноэкранном режиме.

Плагин ищет шаттл класса `SSV_OV`: сначала в фокусе, потом первый из найденных.

## Окно

* вверху — «экран» скретч-пэда: то, что набрано в IDP, который сейчас принимает клавиатуру
  (`ITEM 1 +5 EXEC`), и его SPEC/DISP; если питания нет — экран тёмный;
* селектор CDR / PLT / MS — какая из трёх клавиатур используется (кликом или командой `SELECT`);
* лампы IDP 1–4: зелёная — IDP запитан (переключатель IDP/CRT POWER и шина), янтарная рамка и `KBD` —
  этот IDP сейчас принимает клавиши выбранной клавиатуры (по селекторам KEYBOARD SELECT A/B на панелях);
* лампы GNC / SM / PL — главная функция принимающего IDP;
* 32 клавиши в раскладке настоящей клавиатуры (8 рядов × 4), каждая нажимается мышью;
* переключатель вида вверху справа: **MODERN** — тёмный с подсвеченными клавишами, **SHUTTLE** — как клавиатура в кабине
  (серая плата с винтами, чёрные клавиши с белыми надписями); вид можно менять в любой момент;
* строка быстрого ввода внизу: `Tab` (или `/`) включает её, `Enter` отправляет, `Esc` отменяет.

Клавиатура ПК: `F1…F6` — FAULT SUMM, SYS SUMM, MSG RESET, ACK, GPC/CRT, I/O RESET;
`Enter` — EXEC, `Backspace` — CLEAR; `I O S R P` — ITEM, OPS, SPEC, RESUME, PRO; `A…F`, цифры (в том числе
цифровой блок), `+ - .` — одноимённые клавиши.

### Какие клавиши ПК нажимают какие клавиши DEU

На каждой клавише окна, у которой название отличается от клавиши ПК, в правом верхнем углу стоит метка с клавишей ПК (на ITEM — `I`, на EXEC — `Ent`, на FAULT SUMM — `F1`, на CLEAR — `BS`...). По умолчанию:

| Клавиши DEU | Клавиша ПК |
|---|---|
| FAULT SUMM, SYS SUMM, MSG RESET, ACK, GPC/CRT, I/O RESET | `F1`…`F6` (в порядке расположения на DEU) |
| ITEM, OPS, SPEC, RESUME, PRO | `I`, `O`, `S`, `R`, `P` (первые буквы) |
| EXEC, CLEAR | `Enter`, `Backspace` |
| `A`…`F` | те же буквы |
| `0`…`9` | цифры основного ряда (без Shift) и цифрового блока |
| `+`, `-`, `.` | `=` (или `Shift`+`=`), `-`, `.`, а также `+ - .` цифрового блока |

Почему так: буквы `A`…`F` заняты шестнадцатеричными клавишами DEU, поэтому ITEM/OPS/SPEC/RESUME/PRO сидят на буквах,
которых среди них нет (`I O S R P`), а редкие служебные клавиши — на `F1…F6` (не мешают набору). Ввод вида
`ITEM 1 +5 EXEC` набирается подряд как на настоящей клавиатуре; `Tab` включает строку, куда можно вписать
всю последовательность и отправить её по `Enter`. `Tab`, `Esc`, `Shift`, `Ctrl`, `Alt` заняты окном.

Любую клавишу можно переназначить в `Config\SSV\Keyboard.cfg` строкой `Map.<клавиша DEU> = <клавиши ПК через запятую>`;
клавиши из списка забираются у тех, кому они принадлежали, пустой список снимает клавишу с клавиатуры ПК:

```
Map.ITEM  = I, F7        ; ITEM: I и F7
Map.EXEC  = Enter, Space ; EXEC: Enter и пробел
Map.PRO   = P, NUM0
Map.RESUME =             ; RESUME только мышью
```

Имена клавиш ПК: `A`…`Z`, `0`…`9`, `F1`…`F12`, `NUM0`…`NUM9`, `NUM+ NUM- NUM. NUM* NUM/`, `ENTER`, `BACKSPACE`, `SPACE`, `DELETE`,
`INSERT`, `HOME`, `END`, `PAGEUP`, `PAGEDOWN`, `= - . / [ ] \ \``, `COMMA` (запятая; в списке она разделитель), `;` в файле не
годится (после `;` идёт комментарий). Строка, которую плагин не понял, записывается в `Orbiter.log` (`(SSV_Keyboard) the line is not understood`),
остальные строки работают.

Нет питания у IDP, нет выбранной клавиатуры или IDP не получил клавишу — клавиша мигает красным в окне,
по UDP приходит `REJECTED`.

## Настройка — `Config\SSV\Keyboard.cfg`

```
UdpEnabled = 1            ; 0 — не слушать UDP
UdpAddress = 127.0.0.1    ; только эта машина; 0.0.0.0 — слушать по сети (команды без пароля!)
UdpPort    = 21500
Keyboard   = CDR          ; клавиатура окна при запуске: CDR, PLT, MS
Style      = Modern       ; вид окна при запуске: Modern или Shuttle (в окне переключается кнопкой вверху справа)
```

Файл не обязателен; строки после `;` — комментарии.

## Протокол UDP

Одна команда — одна датаграмма (до 512 байт), текст ASCII, регистр не важен. На каждую команду приходит
ответ одной датаграммой на адрес отправителя.

| Команда | Что делает | Ответ |
|---|---|---|
| `PING` | проверка связи | `PONG` |
| `SELECT <kbd>` | выбрать клавиатуру окна (`CDR`, `PLT`, `MS`; также `C2L`, `C2R`, `A12A2`) | `OK` |
| `KEY [<kbd>] <клавиши>` | нажать клавиши по очереди; без `<kbd>` — выбранная в окне | `OK`, `REJECTED n of m`, `ERR …` |
| `STATE [<kbd>]` | состояние | `STATE VESSEL=1 KEYBOARD=CDR IDP=1 POWERED=1100 MF=GNC SPEC=-1 DISP=-1 PAD="ITEM 1 +5"` |

Клавиши в `KEY`: имена и символы, через пробел или слитно: `KEY CDR ITEM 1 +5 EXEC`, `KEY OPS201PRO`,
`KEY plt spec 51 pro`. Самое длинное имя берётся первым (`ACK` — одна клавиша, не `A C K`).

Имена: `FAULT SUMM` (`FAULTSUMM`), `SYS SUMM`, `MSG RESET`, `ACK`, `GPC/CRT` (`GPCCRT`), `I/O RESET` (`IORESET`),
`ITEM`, `EXEC` (`ENTER`), `OPS`, `SPEC`, `RESUME`, `CLEAR` (`BACKSPACE`), `PRO`, `A`…`F`, `0`…`9`,
`PLUS` (`+`), `MINUS` (`-`), `DOT` (`.`).

`STATE`: `POWERED` — четыре цифры, IDP 1…4 (1 — запитан); `IDP=0` — клавиатуру сейчас не принимает ни один IDP;
`MF` — GNC, SM или PL; `SPEC`/`DISP` — -1, если страницы нет; `PAD` — скретч-пэд (пустой, если IDP без питания).
Без шаттла в сцене: `VESSEL=0`.

### Примеры

```
python Doc\Space Shuttle Vessel\KeyboardExamples\ssv_keyboard.py ping
python ssv_keyboard.py keys ITEM 1 +5 EXEC
python ssv_keyboard.py --keyboard PLT keys OPS 301 PRO
python ssv_keyboard.py state
```

В `KeyboardExamples\`:

* `ssv_keyboard.py` — клиент (модуль и командная строка), только стандартная библиотека;
* `serial_bridge.py` — мост COM-порт → UDP для Arduino/ESP32 (`pip install pyserial`);
* `arduino_keypad.ino` — скетч матричной клавиатуры 4×4 с лампой «принято / отвергнуто»;
* `streamdeck_example.py` — кнопки Stream Deck с макросами (`OPS 201 PRO` и т. п.); написан без устройства
  под рукой, формат команд проверен клиентом, кнопки и картинки — не проверены на железе.

## Для других плагинов (C++)

Заголовок `Orbitersdk\Space Shuttle Vessel\SSVlib\include\SSV_ExternalAPI.h`, вызовы только из потока Orbiter:

```cpp
#include <SSV_ExternalAPI.h>
ssvapi::KeyRequest r = {ssvapi::KEYBOARD_CDR, ssvapi::KEY_EXEC, 0};
static_cast<VESSEL3*>(oapiGetVesselInterface( hShuttle ))->clbkGeneric( ssvapi::MSG_KEYBOARD_KEY, 0, &r );
// r.accepted != 0: какой-то IDP взял клавишу

ssvapi::KeyboardState s = {ssvapi::API_VERSION, sizeof( s )};
vessel->clbkGeneric( ssvapi::MSG_KEYBOARD_STATE, 0, &s );   // s.idp[i].scratchPad, s.receivingIdp[kbd], ...
```

Класс шаттла — `ssvapi::VESSEL_CLASS` ("SSV_OV"). `clbkGeneric` возвращает 1, если шаттл ответил. Версия
интерфейса `ssvapi::API_VERSION` растёт при изменении структур. Плагин экспортирует ещё функцию
`int SSVKeyboard_PutKey( int keyboard, int key )` (через `GetProcAddress`).

## Питание

Клавиша принимается, только если у IDP есть напряжение (переключатель IDP/CRT POWER включён и его
шина под напряжением) и клавиатура выбрана селектором IDP (KEYBOARD SELECT на панелях C2 и A12A2). Окно показывает
это тем же состоянием: нет питания — лампа и экран гаснут, нажатия отвергаются. Окно ничего не решает
само: оно читает состояние шаттла и просит его принять клавишу.
