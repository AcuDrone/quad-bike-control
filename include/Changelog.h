#ifndef CHANGELOG_H
#define CHANGELOG_H

/**
 * @file Changelog.h
 * @brief User-facing release notes, shipped inside the firmware binary.
 *
 * Served verbatim by GET /api/changelog and rendered by the web UI ("What's new").
 * Lives in the firmware rather than in data/index.html so it can never drift from
 * FIRMWARE_VERSION: the firmware and the LittleFS image are flashed independently.
 *
 * Format: {"releases":[{version, date, uk:[...], en:[...]}, ...]}, newest first.
 * Keep entries short and plain — one line per change, read by the operator.
 * When bumping FIRMWARE_VERSION in Constants.h, add an entry here.
 */
static const char CHANGELOG_JSON[] = R"JSON({"releases":[
{"version":"1.6.11","date":"2026-12-20","uk":[
"Регулятор швидкості (квадроцикл): нові стартові значення, підібрані в полі на машині — Kp 7,0, Ki 2,0, розгін заданої швидкості 3,0 м/с², спад заданої швидкості 0,5 м/с², стартовий газ, макс. 40 %. Вони діють лише там, де значення ще не збережено: якщо налаштування вже зберігали на сторінці, вони лишаються як є — перевірте картку «Регулятор швидкості» і за потреби встановіть ці числа вручну. Регулятор швидкості на квадроциклі тепер типово УВІМКНЕНИЙ: це діє там, де перемикач ніколи не натискали; якщо його вже вимикали або вмикали на сторінці, збережений стан лишається. Без сигналу швидкості (зокрема від увімкнення до першого оберту коліс) газ, як і раніше, прямий. Перекалібрування і заливка образу LittleFS не потрібні"
],"en":[
"Speed governor (quad): new starting values, tuned in the field on the vehicle — Kp 7.0, Ki 2.0, setpoint acceleration 3.0 m/s², setpoint deceleration 0.5 m/s², start throttle limit 40 %. They apply only where no value has been saved: settings already saved from the page stay as they are — check the “Speed governor” card and set these numbers by hand if needed. The speed governor on the quad is now ON by default: this applies where the switch was never pressed; if it was already switched off or on from the page, the saved state stays. Without a speed signal (also from power-on until the wheels have turned) the throttle is still direct. No recalibration and no LittleFS upload needed"
]},
{"version":"1.6.10","date":"2026-12-18","uk":[
"Струм двигуна гальма (квадроцикл): у розділі «Тести» → «Ручне керування» під повзунком гальма і в картці «Калібрування» → «Гальмо» з'явився рядок «Струм гальма: N мВ (≈ X.X А)» з піком. Число — напруга на вході АЦП у мілівольтах; ампери лише приблизні. Якщо розширювач мультиплексора на платі не відповідає, рядок показує «датчик струму недоступний», а гальмо працює як завжди",
"Запис ходу гальма для стендових вимірювань: кнопка «Записати хід (8 с)» починає запис, щойно актуатор рушить, «Завантажити CSV» зберігає його (рядок кожні 10 мс). «Тестовий хід» (лише з веб-керуванням, колеса в повітрі): напрямок, % ШІМ і час, записується автоматично; рух повзунка гальма, втрата веб-керування або аварійний режим його перериває",
"Двигун гальма тепер вимикається щонайпізніше через 2 × час повного ходу після початку відпускання, а не лишається ввімкненим на втягування до наступного гальмування (датчик In5 на квадроциклі не працює). Перший такий випадок після запуску записується в журнал рядком BRAKE I retract_bound. Інакше поведінка гальма не змінилась, перекалібрування не потрібне. Потрібно залити оновлений образ LittleFS (спершу завантажте журнал подій — заливка образу його стирає)",
"Стенд гальма через USB: консоль на USB-порту (скрипт tools/brake_diag.py) показує струм гальма наживо, записує хід і видає запис тим самим CSV, що й сторінка, запускає тестовий хід і задає гальмо так само, як повзунок. Не виконується, коли керує MAVLink, під час перемикання передачі та в русі"
],"en":[
"Brake motor current (quad): Tests → Manual Control, under the brake slider, and the Calibration → Brake card show “Brake current: N mV (≈ X.X A)” with the peak. The number is the voltage at the ADC input in millivolts; the amps are only approximate. If the board's multiplexer expander does not answer, the line shows “current sensor unavailable” and the brake works as always",
"Brake stroke recording for bench measurements: “Record stroke (8 s)” starts recording as soon as the actuator moves, “Download CSV” saves it (one row every 10 ms). “Test stroke” (web control only, wheels off the ground): direction, % duty and time, recorded automatically; moving the brake slider, losing web control or a fail-safe aborts it",
"The brake motor is now switched off at the latest 2 × the full travel time after a release starts, instead of staying on at full retract until the next brake (the In5 sensor is broken on the quad). The first such stop after power-on is journaled as BRAKE I retract_bound. Brake behaviour is otherwise unchanged, no recalibration needed. Upload the updated LittleFS image (download the event journal first — uploading the image erases it)",
"USB brake bench: a console on the USB port (script tools/brake_diag.py) streams the brake current live, records a stroke and returns the recording as the same CSV as the page, runs a test stroke and sets the brake the same way as the slider. Refused while MAVLink has control, during a gear change and while moving"
]},
{"version":"1.6.9","date":"2026-12-18","uk":[
"Нова плата реле Relay_v2 (мікросхема TCA9554, на квадроциклі й на багі): прошивка керує нею так само, як платами PCA9557 і XL9535. У режимі «Авто» плата визначає її сама під час запуску: XL9535 і TCA9554 мають однакові адреси 0x20–0x27, тому прошивка розрізняє їх короткою перевіркою лише на читання, яка нічого не записує в плату. Призначення реле не змінилось: реле 7 і далі не використовується, омивач — на реле 8",
"Якщо перевірка не може визначити тип мікросхеми, у режимі «Авто» жодне реле не вмикається, а картка «Плата реле» показує «Не вдалося визначити тип плати» — тоді оберіть XL9535 або TCA9554 (Relay_v2) вручну й перезавантажте. Якщо вручну обрана одна плата, а перевірка явно знаходить іншу, плата не використовується («Вибрана плата не відповідає шині»). Наземна станція бачить нову плату як код 3 у версії апаратури",
"Перекалібрування не потрібне. Потрібно залити оновлений образ LittleFS (спершу завантажте журнал подій — заливка образу його стирає). На квадроциклі після 1.6.6 одразу йде 1.6.9 — версії 1.6.7 і 1.6.8 були лише для багі"
],"en":[
"New Relay_v2 relay board (TCA9554 chip, on the quad and on the buggy): the firmware drives it just like the PCA9557 and XL9535 boards. With “Auto” the board detects it at boot: the XL9535 and the TCA9554 share the addresses 0x20–0x27, so the firmware tells them apart with a short read-only check that writes nothing to the board. The relay assignment is unchanged: relay 7 stays unused, the washer stays on relay 8",
"If the check cannot tell the chip type, no relay is switched on under “Auto” and the “Relay board” card shows “Board type could not be determined” — then choose XL9535 or TCA9554 (Relay_v2) by hand and reboot. If one board is chosen by hand and the check clearly finds the other, the board is not used (“The selected board does not match the bus”). The ground station sees the new board as code 3 in the hardware version",
"No recalibration needed. Upload the updated LittleFS image (download the event journal first — uploading the image erases it). On the quad 1.6.9 follows 1.6.6 — versions 1.6.7 and 1.6.8 were buggy-only"
]},
{"version":"1.6.6","date":"2026-11-29","uk":[
"Усі повзунки веб-сторінки (на квадроциклі й на багі) тепер мають однаковий вигляд — як повзунки керма, газу й гальма в розділі «Тести»: широка смуга й великий бігунок, зручні для пальця. Змінились повзунки в розділі «Калібрування»: швидкість поштовху керма, затримка перед запуском і час роботи стартера, тривалість омивання, гальмо, регулятор швидкості. Вимкнений повзунок — блідий. Кнопки − / + регулятора швидкості вирівняні з повзунком",
"Нічого в поведінці машини не змінилось, перекалібрування не потрібне. Потрібно залити оновлений образ LittleFS (спершу завантажте журнал подій — заливка образу його стирає)"
],"en":[
"All web page sliders (on the quad and on the buggy) now look the same — like the steering, throttle and brake sliders in Tests: a wide track and a large thumb, easy to hit with a finger. Changed are the sliders in Calibration: steering jog speed, pre-crank delay and max starter time, wash duration, brake, speed governor. A disabled slider is dimmed. The speed governor − / + buttons line up with the slider",
"Nothing in the vehicle's behaviour changes, no recalibration needed. Upload the updated LittleFS image (download the event journal first — uploading the image erases it)"
]},
{"version":"1.6.5","date":"2026-11-29","uk":[
"Картка «Командні канали MAVLink» (на квадроциклі й на багі) читається з першого погляду: кермо й газ — смуги від центру (ліво / право, гальмо / газ) з числом у мкс; замість восьми чисел Кан1–Кан8 — органи керування активного пульта за назвами. DS-650: чотири «лампи» Передача / Запалювання / Arm / Фара, світяться, поки кнопку тримають. TX12: чотири рядки з поточним положенням — передача L / N / R, запалювання OFF / ACC / ON, Arm і фара вимк / ввімк. Під кожним — номер каналу й сире значення. Без пульта — сірий напис «Пульта немає»",
"Нічого в поведінці машини не змінилось, перекалібрування не потрібне. Потрібно залити оновлений образ LittleFS (спершу завантажте журнал подій — заливка образу його стирає)"
],"en":[
"The “MAVLink Command Channels” card (on the quad and on the buggy) reads at a glance: steering and throttle are bars from the centre (left / right, brake / throttle) with the µs value; the eight numbers Ch1–Ch8 are replaced by the active remote's controls by name. DS-650: four lamps Gear / Ignition / Arm / Headlight, lit while the button is held. TX12: four rows with the current position — gear L / N / R, ignition OFF / ACC / ON, Arm and headlight off / on. Each shows its channel number and raw value. With no remote, a grey “No remote”",
"Nothing in the vehicle's behaviour changes, no recalibration needed. Upload the updated LittleFS image (download the event journal first — uploading the image erases it)"
]},
{"version":"1.6.4","date":"2026-11-29","uk":[
"Кнопки й перемикачі пультів (на квадроциклі й на багі) тепер читаються з каналів самого пульта, а не з виходів автопілота. Пульт DS-650: CH3 — передача (L ↔ R; з N — L, з H — R), CH4 — запалювання (вимкнене → увімкнене з автозапуском стартера, увімкнене → вимкнене), CH5 — армування / розармування автопілота, CH6 — фара; кожне натискання перемикає один раз, утримання нічого не робить. N, H і ACC з DS-650 не вибираються. Пульт TX12: CH9 — передача (L / N / R), CH10 — запалювання (OFF / ACC / ON), CH12 — фара; діє лише рух перемикача. CH11 TX12 армує автопілот напряму",
"Зміна пульта (TX12 ↔ DS-650), втрата зв'язку пульта, failsafe і повернення керування з веб-сторінки більше не перемикають передачу, запалювання й фару і не крутять стартер: перемикач запалювання, залишений у ON, після failsafe чи перезавантаження плати двигун не заводить — посуньте перемикач (TX12) або натисніть кнопку (DS-650). Натискання передачі, яке не можна виконати (двигун не працює, машина рухається), відкидається; нове положення перемикача TX12 чекає, доки двигун заведеться",
"Виходи автопілота 3, 4 і 6 більше нічого не вмикають; на веб-сторінці рядки підписано просто «Кан3» … «Кан8». На автопілоті треба задати: RC_OPTIONS + біт 10 (кілька приймачів), RC5_OPTION = 0, RC11_OPTION = 153, MAVn_RC_CHAN = 25 для порту ESP32; запобіжний режим ELRS — «без імпульсів». Картка «Командні канали MAVLink» показує рядок «Пульт»: DS-650 / TX12 / немає, кількість каналів, частота, вік, армовано. Перекалібрування не потрібне. Потрібно залити оновлений образ LittleFS (спершу завантажте журнал подій — заливка образу його стирає)"
],"en":[
"Remote buttons and switches (on the quad and on the buggy) are now read from the remote's own channels, not from the autopilot's outputs. DS-650 remote: CH3 — gear (L ↔ R; from N → L, from H → R), CH4 — ignition (off → on with the starter auto-crank, on → off), CH5 — arm / disarm the autopilot, CH6 — headlight; each press toggles once, holding does nothing. N, H and ACC cannot be selected from the DS-650. TX12 remote: CH9 — gear (L / N / R), CH10 — ignition (OFF / ACC / ON), CH12 — headlight; only moving a switch acts. The TX12 CH11 arms the autopilot directly",
"Changing remotes (TX12 ↔ DS-650), losing the remote link, a fail-safe and taking control back from the web page no longer change the gear, the ignition or the headlight and no longer crank the starter: an ignition switch left in ON does not start the engine after a fail-safe or a board reboot — move the switch (TX12) or press the button (DS-650). A gear press that cannot be done (engine not running, vehicle moving) is dropped; a new TX12 switch position waits until the engine runs",
"Autopilot outputs 3, 4 and 6 no longer switch anything; the web page labels those rows just “Ch3” … “Ch8”. Set on the autopilot: RC_OPTIONS + bit 10 (multiple receivers), RC5_OPTION = 0, RC11_OPTION = 153, MAVn_RC_CHAN = 25 for the ESP32 port; ELRS fail-safe = “no pulses”. The “MAVLink Command Channels” card shows a “Remote” line: DS-650 / TX12 / none, channel count, rate, age, armed. No recalibration needed. Upload the updated LittleFS image (download the event journal first — uploading the image erases it)"
]},
{"version":"1.6.3","date":"2026-11-25","uk":[
"Омивач фар (новий, на квадроциклі й на багі): насос омивача підключається до реле 8. Кнопка «Омити фари» в розділі «Тести» → «Запалювання та освітлення», під блокуванням колеса: одне натискання вмикає насос на заданий час, далі він вимикається сам; нове натискання під час омивання починає відлік заново. Кнопка показує, скільки секунд лишилось. Працює лише з увімкненим запалюванням (ACC або двигун працює), ніколи під час запуску двигуна; вимкнення запалювання зупиняє омивач одразу",
"Після оновлення омивач ВИМКНЕНО: кнопка сіра. Увімкніть перемикач «Омивач встановлено» в розділі «Калібрування» → картка «Омивач фар» лише на машині, де насос справді підключено. Там же повзунок «Тривалість омивання» (2–20 с, крок 0,5; типово 3 с), значення зберігається окремо для кожної машини",
"Омивач можна ввімкнути й з наземної станції (кнопки в Mission Planner і QGC з'являться з оновленням плагіна). Реле 7 і далі не використовується. Потрібно залити оновлений образ LittleFS (спершу завантажте журнал подій — заливка образу його стирає)"
],"en":[
"Headlight washer (new, on the quad and on the buggy): the washer pump is wired to relay 8. A “Wash headlights” button in Tests → Vehicle Ignition & Lighting, under the wheel lock: one press runs the pump for the set time, then it stops by itself; a new press during a wash restarts it. The button shows the seconds left. It works only with the ignition on (ACC or engine running), never during an engine start; switching the ignition off stops the washer at once",
"After the update the washer is OFF: the button is greyed. Turn on “Washer fitted” in Calibration → card “Headlight washer” only on the vehicle that actually has the pump. The same card has the “Wash duration” slider (2–20 s, step 0.5; default 3 s), stored per vehicle",
"The washer can also be started from the ground station (Mission Planner and QGC buttons come with a plugin update). Relay 7 stays unused. Upload the updated LittleFS image (download the event journal first — uploading the image erases it)"
]},
{"version":"1.6.2","date":"2026-11-25","uk":[
"Веб-сторінка завантажується приблизно вп'ятеро швидше: плата надсилає її стиснутою.",
"Телефон на слабкому Wi-Fi більше не з'їдає пам'ять плати: показання на ньому відстають не більше ніж на секунду, а при поганому зв'язку оновлення лише призупиняються. Сторінка більше не від'єднується після команди на слабкому зв'язку. Перекалібрування не потрібне. Потрібно залити оновлений образ LittleFS (спершу завантажте журнал подій — заливка образу його стирає)",
"Версії 1.6.0 і 1.6.1 були лише для багі, тому на квадроциклі після 1.5.38 одразу йде 1.6.2"
],"en":[
"The web page loads about five times faster: the board sends it compressed.",
"A phone on a weak Wi-Fi link no longer eats the board's memory: its readings are no more than a second old, and on a bad link updates only pause. The page is no longer disconnected after a command on a weak link. No recalibration needed. Upload the updated LittleFS image (download the event journal first — uploading the image erases it)",
"Versions 1.6.0 and 1.6.1 were buggy-only releases, so on the quad 1.6.2 follows 1.5.38"
]},
{"version":"1.5.38","date":"2026-11-23","uk":[
"CAN тепер обслуговує окрема задача плати, яку будить лінія INT контролера CAN: кадри датчика кута керма більше не губляться, коли веб-сторінка, журнал подій чи оновлення прошивки займають плату. Якщо контролер CAN не був готовий при ввімкненні живлення, плата пробує знову кожні 5 с і CAN запрацьовує сам, без перезавантаження. Перезапуск контролера більше не пригальмовує роботу плати. У журналі щохвилини рядок «CAN I stats» (прийнято, втрачено, переповнення, пробуджень від INT)",
"Розділ «Діагностика», плитка «Стан CAN»: новий рядок «RX: переривання» (норма), «RX: опитування (INT не працює)» (жовтим — лінія INT не спрацьовує, CAN працює на опитуванні кожні 2 мс) або «RX: опитування (без INT)»; якщо кадри втрачались — «втрачено N», «переповнення N». Сніфер CAN показує ще й «втрачено в черзі». Перекалібрування не потрібне. Потрібно залити оновлений образ LittleFS"
],"en":[
"CAN is now served by its own board task, woken by the CAN controller's INT line: steering-angle sensor frames are no longer lost while the web page, the event journal or a firmware update keeps the board busy. If the CAN controller was not ready at power-on, the board retries every 5 s and CAN comes up by itself, without a reboot. Re-initialising the controller no longer stalls the board. The journal gets a “CAN I stats” line every minute (frames received, lost, overflows, INT wake-ups)",
"Diagnostics, “CAN Status” tile: a new line “RX: interrupt” (normal), “RX: polling (INT dead)” (yellow — the INT line does not fire, CAN runs on a 2 ms poll) or “RX: polling (no INT wire)”; if frames were lost, “dropped N”, “overflow N”. The CAN sniffer also shows “queue drops”. No recalibration needed. Upload the updated LittleFS image"
]},
{"version":"1.5.36","date":"2026-11-17","uk":[
"Макс. час роботи стартера: найдовше, скільки стартер крутить за одну спробу запуску, тепер задається в розділі «Калібрування → Запуск двигуна», повзунок «Макс. час роботи стартера» під затримкою стартера (2–10 с, крок 0,5). Типово 5 с, як і раніше. Діє для перемикача пульта, наземної станції і кнопки ПУСК; стартер, як і раніше, вимикається раніше, щойно двигун завівся (обороти). Зміна діє з наступної спроби. Значення зберігається окремо для кожної машини (квадроцикл, багі). Не ставте довше, ніж потрібно: довгий запуск гріє стартер і розряджає акумулятор, а якщо оберти читаються заниженими, стартер крутитиме заведений двигун до кінця межі. Потрібно залити оновлений образ LittleFS"
],"en":[
"Max starter time: the longest the starter turns in one start attempt is now set in Calibration → Engine start, slider “Max starter time” under the pre-crank delay (2–10 s, step 0.5). Default 5 s, as before. It applies to the RC switch, the ground station and the START button; the starter still stops earlier as soon as the engine runs (RPM). A change applies from the next attempt. The value is stored per vehicle (quad, buggy). Do not set it longer than needed: a long crank heats the starter and drains the battery, and if the engine RPM reads low, a running engine is cranked for the whole limit. Upload the updated LittleFS image"
]},
{"version":"1.5.35","date":"2026-11-17","uk":[
"Регулятор швидкості (новий, типово ВИМКНЕНО): нова картка «Регулятор швидкості» в розділі «Калібрування», одразу після «Обмеження швидкості та кермо». Коли його ввімкнено і задано обмеження швидкості (SPEED_MAX з наземної станції), стік газу (і повзунок газу на сторінці) задає не газ, а швидкість: до 5 % — стоп, далі приблизно від 5 км/год до обмеження при повному стіку; газ підбирає сама плата за датчиком швидкості колеса. Вимкнений регулятор — газ точно як раніше. Стартові значення квадроцикла: Kp 3,0, Ki 1,0, стартовий газ 10 %; налаштування зберігаються окремо на кожній машині",
"Регулятор не гальмує: з гори він лише закриває газ до холостого і показує «Регулятор на холостому, швидкість вища за задану — гальмуйте». Без сигналу датчика швидкості (також після увімкнення, доки колеса не повернулися) регулятор не діє: газ прямий, ПОВНИЙ СТІК = ПОВНИЙ ГАЗ — на сторінці червоне попередження, на наземній станції повідомлення «Gov: NO SPEED - direct throttle». Рядок «Плавність обмежувача» тепер називається «Плавність газу (обмежувач і регулятор)». Потрібно залити оновлений образ LittleFS"
],"en":[
"Speed governor (new, OFF by default): a new “Speed governor” card in the Calibration section, right after “Speed limit and steering”. With it on and a speed limit set (SPEED_MAX from the ground station), the throttle stick (and the web throttle slider) commands a speed instead of a throttle: up to 5 % is stop, then from about 5 km/h up to the limit at full stick; the board finds the throttle itself from the wheel-speed sensor. With the governor off the throttle is exactly as before. Quad starting values: Kp 3.0, Ki 1.0, start throttle limit 10 %; the settings are stored per vehicle",
"The governor does not brake: downhill it only closes the throttle to idle and shows “Governor at idle, speed above setpoint — brake”. Without a speed-sensor signal (also after power-up until the wheels have turned) the governor does not act: the throttle is direct, FULL STICK = FULL THROTTLE — a red warning on the page and “Gov: NO SPEED - direct throttle” on the ground station. The “Limiter throttle rate” row is now called “Throttle rate (limiter and governor)”. Upload the updated LittleFS image"
]},
{"version":"1.5.34","date":"2026-11-16","uk":[
"Блокування більше не вмикається перемикачем на пульті (канал 7): його можна випадково зачепити, і машина їхала з увімкненим блокуванням. Тепер блокування вмикається й вимикається лише з веб-сторінки (розділ «Тести» → «Блокування переднього колеса») або з наземної станції — на квадроциклі й на багі. Канал 7 тепер не використовується; на веб-сторінці рядок підписано просто «Кан7». Увімкнене блокування лишається ввімкненим, доки його не вимкнуть з веба чи наземної станції (також після failsafe); після перезавантаження плати блокування вимкнене. Потрібно залити оновлений образ LittleFS"
],"en":[
"The lock no longer follows the RC transmitter switch (channel 7): the switch could be knocked on by accident and the vehicle then drove with the lock engaged. The lock is now switched on and off only from the web page (Tests → Front Wheel Lock) or the ground station — on the quad and on the buggy. Channel 7 is now unused; the web page labels its row just “Ch7”. An engaged lock stays engaged until it is released from the web or the ground station (also through a fail-safe); after a board reboot the lock is released. Upload the updated LittleFS image"
]},
{"version":"1.5.33","date":"2026-11-15","uk":[
"Затримка стартера: скільки секунд запалювання (ЕБУ і паливний насос) увімкнене перед тим, як закрутиться стартер, тепер задається в розділі «Калібрування → Запуск двигуна», повзунок «Затримка стартера» (1–8 с, крок 0,5). Типово 3 с (було 2 с). Діє на автостарт із перемикача пульта і з наземної станції; кнопка ПУСК на веб-сторінці (розділ «Тести») крутить стартер одразу, як і раніше. Значення зберігається окремо для кожної машини (квадроцикл, багі). Якщо двигун не заводиться з перемикача — спершу збільште затримку",
"Автостарт більше не пропускається одразу після вимкнення двигуна на високих обертах: при вимкненні запалювання оберти двигуна скидаються в 0, тож швидке OFF → ON знову крутить стартер, а наземна станція й кнопка ПУСК не відповідають «двигун уже працює». Потрібно залити оновлений образ LittleFS"
],"en":[
"Pre-crank delay: how many seconds the ignition (ECU and fuel pump) is on before the starter turns is now set in Calibration → Engine start, slider “Pre-crank delay” (1–8 s, step 0.5). Default 3 s (was 2 s). It applies to the auto-start from the RC switch and from the ground station; the web START button (Tests section) still cranks at once. The value is stored per vehicle (quad, buggy). If the engine does not start from the switch, try a longer delay first",
"The auto-start is no longer skipped right after switching the engine off at high RPM: the engine RPM is reset to 0 when the ignition goes off, so a quick OFF → ON cranks again, and the ground station and the START button no longer answer “engine already running”. Upload the updated LittleFS image"
]},
{"version":"1.5.31","date":"2026-11-13","uk":[
"Плавне відкриття газу тепер типово ВИМКНЕНО (0): газ відкривається миттєво, як до 1.5.16 — глухнення квадроцикла спричинив перегрів двигуна, а не різкий газ. Якщо на платі вже збережено швидкість (наприклад 60), вона лишається після оновлення; щоб вимкнути, задайте 0 у картці «Обмеження швидкості та кермо» й збережіть. Обмеження й далі доступне (30–100 %/с) для м’якшого відкриття газу. Потрібно залити оновлений образ LittleFS"
],"en":[
"Smooth throttle opening is now OFF by default (0): the throttle opens instantly, as before 1.5.16 — the quad stall was caused by engine overheating, not by snapping the throttle. A unit with a saved rate (e.g. 60) keeps it after the update; to turn it off, set 0 in the Speed limit and steering card and save. The limit is still available (30–100 %/s) for a softer opening. Upload the updated LittleFS image"
]},
{"version":"1.5.30","date":"2026-11-13","uk":[
"Наземна станція (Mission Planner, QGC, кнопки на кермі): передача, запалювання, фара і блокування тепер керуються командами з наземної станції (MAV_CMD_USER_2). Плата перевіряє всі блокування й відповідає на кожну команду: передача — лише з працюючим двигуном і не швидше 1,4 м/с (нейтраль — на будь-якій швидкості); запалювання OFF працює завжди, ACC/ON і блокування — лише коли керує MAVLink (не у failsafe і не з веб-керуванням); фара — завжди.",
"Пульт і наземна станція рівноправні: діє остання зміна. Перемикач на пульті застосовується лише тоді, коли його положення змінилося, тож команда з наземної станції не скасовується наступним кадром. Канал поза діапазоном 880–2160 мкс більше не вмикає N / OFF / вимикає фару — стан лишається.",
"Після завантаження, після failsafe і після виходу з веб-керування (або коли пульт повернувся при відкритій веб-сторінці) перший кадр із пульта знову виставляє передачу, запалювання, фару й блокування — якщо перемикач запалювання в ON, запускається автостарт.",
"Для наземної станції: можливості плати (QB_CAPS кожні 10 с), стан запалювання (IGN_STATE: 0 OFF, 1 ACC, 2 ON, 3 прокрутка стартером), запити версії прошивки й обладнання. Без цієї прошивки станція нових кнопок не показує."
],"en":[
"Ground station (Mission Planner, QGC, steering-wheel buttons): gear, ignition, headlight and diff lock are now commanded from the ground station (MAV_CMD_USER_2). The board checks every interlock and answers each command: gear only with the engine running and at no more than 1.4 m/s (neutral at any speed); ignition OFF always works, ACC/ON and the lock only while MAVLink is in control (not in failsafe or under web control); headlight always.",
"RC and ground station are equal: the last change wins. An RC switch is applied only when its position changes, so a ground-station command is not undone by the next frame. A channel outside 880–2160 µs no longer forces N / OFF / light off — the state is kept.",
"After boot, after a failsafe and after leaving web control (or when RC returns while the web page is open) the first RC frame sets gear, ignition, headlight and lock again — with the ignition switch in ON this starts the auto-crank.",
"For the ground station: board capabilities (QB_CAPS every 10 s), ignition state (IGN_STATE: 0 OFF, 1 ACC, 2 ON, 3 cranking), firmware and hardware version queries. Without this firmware the ground station shows no new buttons."
]},
{"version":"1.5.28","date":"2026-11-12","uk":[
"Квадроцикл: на лінії прийому від VESC керма (X6, GPIO5) увімкнено внутрішню підтяжку до +3,3 В. На X6 уже є зовнішні підтяжки через перетворювачі рівнів, тож поведінка не змінюється — внутрішня додана для однаковості з багі. Якщо підтяжку не вдалося ввімкнути, у журналі з’являється запис «VESC W rx_pullup»",
"CAN: при вимкненому запалюванні (OFF) мовчання ECU більше не вважається збоєм — контролер CAN не перезапускається кожні 15 с, у журналі немає «obd_silent», лічильник can_reinit не росте (як уже було для датчика кута керма). Після перемикання в ACC/ON відлік 15 с починається заново"
],"en":[
"Quad: the internal pull-up to +3.3 V is enabled on the steering VESC receive line (X6, GPIO5). X6 already has external pull-ups through the level shifters, so behaviour does not change — the internal one is added for parity with the buggy. If the pull-up cannot be enabled, the journal shows “VESC W rx_pullup”",
"CAN: with the ignition OFF a silent ECU is no longer treated as a fault — the CAN controller is not restarted every 15 s, no “obd_silent” in the journal, the can_reinit counter does not grow (as already done for the steering-angle sensor). After switching to ACC/ON the 15 s window starts afresh"
]},
{"version":"1.5.27","date":"2026-11-12","uk":[
"Веб-панель: підтвердження без спливаючих вікон браузера — «Задати нуль датчика», «Скинути до типових» (коди передач), «Очистити» (журнал подій) і «Завантажити прошивку» тепер підтверджуються другим натисканням тієї ж кнопки протягом 5 с; попередження показується в рядку стану картки. Раніше у вікні входу в мережу на телефоні або після «заборонити сторінці створювати діалоги» в Chrome кнопка мовчки нічого не робила. Результат завантаження прошивки теж показується в картці. Потрібно залити оновлений образ LittleFS",
"Калібрування керма: «Задати ліво», «Задати право» і «Задати нуль датчика» без з’єднання з платою тепер показують у рядку стану картки «Немає з'єднання з платою», а не мовчать"
],"en":[
"Web panel: confirmations without browser pop-ups — “Set sensor zero”, “Reset to defaults” (gear codes), “Clear” (event journal) and “Upload Firmware” are now confirmed by pressing the same button again within 5 s; the warning is shown in the card’s status line. Before, in the phone’s network sign-in window or after Chrome’s “prevent this page from creating additional dialogs” the button silently did nothing. The firmware upload result is also shown in the card. Upload the updated LittleFS image",
"Steering calibration: “Set Left”, “Set Right” and “Set sensor zero” now show “No connection to the board” in the card’s status line when the board is not connected, instead of doing nothing"
]},
{"version":"1.5.26","date":"2026-11-10","uk":[
"Журнал подій: нова картка «Журнал подій» у розділі «Система» — останні 100 подій (запуски й перезапуски, failsafe, режим керма, втрата зв’язку з VESC керма, збої CAN і шини реле, нестача пам’яті, знімок стану щохвилини) з фільтром за джерелом, кнопками «Завантажити» (весь журнал одним файлом, ≈ 1–2 доби) та «Очистити». Журнал зберігається у флеші й переживає оновлення прошивки",
"Журнал подій: запис у флеш типово ВИМКНЕНО — вмикається перемикачем «Запис у flash» у картці «Журнал подій» (налаштування зберігається після перезапуску). Поки запис вимкнено, журнал тримається лише в пам’яті (останні ≈ 4 КБ рядків) і зникає після вимкнення живлення",
"Самовідновлення: зв’язок із VESC керма більше не «зависає» на хвилини після одного пошкодженого байта (відновлюється з наступною відповіддю); датчик кута керма на CAN перезапускається сам, якщо замовк при ввімкненому запалюванні (ACC/ON), а ECU відповідає; шина I2C плати реле звільняється й перезапускається сама. Кожне таке відновлення записується в журнал, лічильники показано в картці",
"Потрібно залити оновлений образ LittleFS. Увага: заливання образу файлової системи (uploadfs або оновлення LittleFS з веб-сторінки) стирає журнал — спершу завантажте його"
],"en":[
"Event journal: new “Event journal” card in the System section — the last 100 events (boots and resets, fail-safe, steering mode, steering VESC link loss, CAN and relay-bus faults, low memory, a status snapshot every minute) with a source filter, “Download” (the whole journal as one file, ≈ 1–2 days) and “Clear”. The journal is kept in flash and survives a firmware update",
"Event journal: writing to flash is OFF by default — switch it on with “Write to flash” in the “Event journal” card (the setting survives a reboot). While it is off, the journal is kept only in RAM (the last ≈ 4 KB of lines) and is lost at power-off",
"Self-recovery: the steering VESC link no longer stays stuck for minutes after one corrupted byte (it recovers with the next reply); the CAN steering-angle sensor is restarted automatically when it goes silent with the ignition on (ACC/ON) while the ECU still answers; the relay board I2C bus frees and restarts itself. Every such recovery is written to the journal and counted in the card",
"Upload the updated LittleFS image. Note: uploading the filesystem image (uploadfs or a LittleFS update from the web page) erases the journal — download it first"
]},
{"version":"1.5.24","date":"2026-11-07","uk":[
"Реле: підтримка плати реле XL9535-K8V5 (адреса 0x20–0x27) поряд із платою PCA9557 (0x1F). Плата визначається автоматично під час запуску; нова картка «Плата реле» в розділі «Система» дозволяє вибрати Авто / PCA9557 / XL9535 (діє після перезавантаження) і показує активну плату та помилку. Якщо відповідають обидві плати, жодна або кілька адрес XL9535 — жодне реле не вмикається. Кожне перемикання реле тепер перевіряється за станом виводів, а після збою живлення плати реле відновлюються самі приблизно за 1 с. Потрібно залити оновлений образ LittleFS"
],"en":[
"Relays: support for the XL9535-K8V5 relay board (address 0x20–0x27) alongside the PCA9557 board (0x1F). The board is detected automatically at boot; the new “Relay board” card in the System section selects Auto / PCA9557 / XL9535 (applies after reboot) and shows the active board and any error. If both boards, no board or several XL9535 addresses answer, no relay is switched on. Every relay write is now verified on the pins, and after a relay-board power glitch the relays recover by themselves within about 1 s. Upload the updated LittleFS image"
]},
{"version":"1.5.23","date":"2026-11-06","uk":[
"Гальмо: нова картка «Гальмо» — час повного ходу актуатора (повзунок 1000–3000 мс, типово 1500) і сила утримання (0–100, типово 30, 0 = без утримання) налаштовуються з веба для кожної машини окремо; показує стан кінцевика; плитка «Гальмо» на панелі тепер показує оцінене положення гальма замість 0. Потрібно залити оновлений образ LittleFS"
],"en":[
"Brake: new “Brake” card — the actuator full travel time (slider 1000–3000 ms, default 1500) and the hold drive (0–100, default 30, 0 = no hold push) are set from the web, per vehicle; it shows the endstop state; the panel “Brake” tile now shows the estimated brake position instead of 0. Upload the updated LittleFS image"
]},
{"version":"1.5.22","date":"2026-11-06","uk":[
"Запуск двигуна: стартер крутить до 5 с за одну спробу (було 2 с) і, як і раніше, відпускається одразу, щойно двигун завівся"
],"en":[
"Engine start: the starter cranks for up to 5 s per attempt (was 2 s) and, as before, is released immediately once the engine starts"
]},
{"version":"1.5.21","date":"2026-11-06","uk":[
"WiFi: назва мережі тепер унікальна для кожної плати — QuadBike-Control-XXXX (XXXX — останні 4 символи MAC чипа), тож кілька машин поруч не плутаються; після прошивки один раз підключіть телефон до нової мережі. Ім'я OTA теж з суфіксом (quadbike-control-xxxx), адреса 192.168.10.1 без змін"
],"en":[
"WiFi: the network name is now unique per board — QuadBike-Control-XXXX (XXXX = the last 4 hex digits of the chip MAC), so several vehicles nearby are no longer confused; after flashing, join the new network on the phone once. The OTA hostname gets the same suffix (quadbike-control-xxxx); the address 192.168.10.1 is unchanged"
]},
{"version":"1.5.20","date":"2026-11-06","uk":[
"Кермо: прибрано ривки на повороті (буст додається поверх мінімальної потужності, тримається до 2° від цілі й лише тоді скидається, мінімальна потужність 85) і недоїзд до центру на 0,3–0,4° (зупинка в межах 0,2°)"
],"en":[
"Steering: no stop-go jerks on a turn (the anti-stall boost adds on top of the duty floor, is held until 2° from the target and only then is shed, floor 85) and no 0.3–0.4° undershoot of centre (parks within 0.2°)"
]},
{"version":"1.5.19","date":"2026-11-06","uk":[
"Доводка центру: захист від петлі (переліт → перезапуск → знову імпульс); після занадто сильного імпульсу доводка чекає нової команди стіка"
],"en":[
"Steering park correction: loop protection (overshoot → restart → pulse again); after a too-strong pulse the correction waits for the next stick command"
]},
{"version":"1.5.18","date":"2026-11-06","uk":[
"Доводка керма в центр: якщо після повороту колесо зупинилось за 0,4–1,0° від цілі, прошивка через ≈1 с доводить його короткими імпульсами до 0,2° (до 5 імпульсів); налаштовується в новій картці «Доводка центру керма» (можна вимкнути)"
],"en":[
"Steering park correction: when the wheel parks 0.4–1.0° off target after a turn, the firmware finishes the move after ≈1 s with short pulses to within 0.2° (up to 5 pulses); set it in the new “Steering park correction” card (can be switched off)"
]},
{"version":"1.5.17","date":"2026-11-06","uk":[
"Поле точного кута керма на телефоні приймає від'ємні (ліві) кути: кнопка «±» змінює знак, а клавіатура тепер має мінус"
],"en":[
"The exact steering angle field accepts negative (left) angles on the phone: a “±” button flips the sign and the keyboard now has a minus key"
]},
{"version":"1.5.16","date":"2026-11-06","uk":[
"Плавне відкриття газу проти глухнення двигуна: газ відкривається не швидше заданої швидкості (типово 60 %/с — від холостих до повного за 1,7 с), скидання газу завжди миттєве; налаштовується у веб-панелі (картка «Обмеження швидкості та кермо», 0 = вимкнено, 30–100 %/с)"
],"en":[
"Smooth throttle opening against engine stalls: the throttle opens no faster than a set rate (default 60 %/s — idle to full in 1.7 s), closing is always instant; set it from the web (Speed limit and steering card, 0 = off, 30–100 %/s)"
]},
{"version":"1.5.15","date":"2026-11-06","uk":[
"Перемикання передач швидше: очікування в крайньому положенні та пауза між кроками закінчуються, щойно датчик ≈0,2 с стабільно показує потрібну передачу (N→L ≈2,6 с замість ≈6,7 с); без датчика — як раніше (2 с і 1 с), перегазовка/холостий хід тримаються лише на час очікування"
],"en":[
"Faster gear changes: the overshoot wait and the pause between steps end as soon as the gear sensor steadily reports the expected gear for ≈0.2 s (N→L ≈2.6 s instead of ≈6.7 s); without the sensor they time out as before (2 s and 1 s), and the RPM boost / idle hold only lasts for the wait"
]},
{"version":"1.5.14","date":"2026-11-06","uk":[
"Передача звіряється з датчиком положення: при старті вона береться з датчика (або зі збереженого стану, якщо датчик мовчить; інакше — один повний крок у нейтраль замість сліпого стрибка), а якщо в спокої датчик ≈1 с стабільно показує іншу передачу — прошивка приймає її; до ініціалізації передача показується як «?» і газ обмежено"
],"en":[
"The gear is reconciled with the gear sensor: at start it comes from the sensor (or the saved state if the sensor is silent; otherwise one full step into neutral instead of a blind jump), and when idle the firmware adopts the gear the sensor steadily reports for ≈1 s; until initialised the gear shows as “?” and throttle is capped"
]},
{"version":"1.5.13","date":"2026-11-05","uk":[
"Перегазовку при перемиканні передач можна вимкнути у веб-панелі (картка «Положення передач»); коли вимкнено, газ на час перемикання тримається на холостому ходу"
],"en":[
"The gear-change RPM boost can be switched off from the web (Gear Position Defaults card); when off, the throttle is held at idle while the gear shifts"
]},
{"version":"1.5.12","date":"2026-11-05","uk":[
"Діагностика керма через USB: консоль на USB-порту (скрипт tools/steer_diag.py) вимірює мінімальну потужність зрушення, вибіг, кут за імпульс і точність повернення в центр; поки вона увімкнена, інші команди керма не виконуються (лише на місці)",
"Налаштування керма за вимірами на машині: зона зупинки 0,4°, повторний рух від 1,0°, мінімальна потужність 80 (зрушення) / 70 (рух), точний імпульс 100 × 100 мс, ручний рух 120",
"Веб-панель: швидкість провороту 80–255 (типово 120), поле точного кута керма з кнопками «Перейти» та «0°», один Nudge ≈ 0,4°",
"Плавність обмежувача швидкості (як швидко він прибирає й повертає газ) налаштовується у веб-панелі: 10–200 %/с, типово 80"
],"en":[
"USB steering diagnostics: a console on the USB port (script tools/steer_diag.py) measures the break-away duty, coast, degrees per pulse and centring accuracy; while it is on, other steering commands are ignored (standing still only)",
"Steering tuning from measurements on the vehicle: park window 0.4°, restart beyond 1.0°, duty floors 80 (break-away) / 70 (tracking), nudge 100 × 100 ms, jog 120",
"Web UI: jog speed 80–255 (default 120), exact target angle input with Go and 0° buttons, one nudge ≈ 0.4°",
"Speed limiter throttle rate (how fast it closes and returns the throttle) adjustable from the web: 10–200 %/s, default 80"
]},
{"version":"1.5.7","date":"2026-11-03","uk":[
"Діагностика: кнопка «Сніфер CAN (10 с)» показує всі ID на шині CAN з лічильниками й даними (лише на місці)"
],"en":[
"Diagnostics: a “CAN sniffer (10 s)” button lists every ID on the CAN bus with counts and data (standing still only)"
]},
{"version":"1.5.6","date":"2026-11-03","uk":[
"Проба ЕБК показує сирі байти відповідей PID"
],"en":[
"ECU probe shows raw PID reply bytes"
]},
{"version":"1.5.5","date":"2026-11-03","uk":[
"Кермо від автопілота тепер плавно стежить за стіком, без ривків",
"Під час стеження мотор керма працює на нижчій потужності, повна потужність лише для зрушення з місця",
"Повторне калібрування не потрібне"
],"en":[
"Autopilot steering now follows the stick smoothly, without jerks",
"While tracking the steering motor runs at a lower minimum power; full break-away power only when starting from rest",
"No recalibration required"
]},
{"version":"1.5.4","date":"2026-11-02","uk":[
"Імпульси на оберт колеса тепер можна виміряти з веб-панелі (прокрутити колесо N обертів); картка датчика швидкості розділена на «Датчик швидкості» та «Обмеження швидкості та кермо»"
],"en":[
"Wheel pulses per revolution can now be measured from the web portal (turn the wheel N times); the speed sensor card is split into “Speed sensor” and “Speed limit and steering”"
]},
{"version":"1.5.3","date":"2026-11-02","uk":[
"Обмежувач швидкості тепер сам утримує ліміт: якщо швидкість вища — газ зменшується далі, аж до холостого ходу",
"Мінімальний газ обмежувача налаштовується в картці «Датчик швидкості» (0–20 %, типово 0 %)",
"На низьких лімітах газ знімається ближче до ліміту, а не з половини",
"Повторне калібрування не потрібне"
],"en":[
"The speed limiter now holds the limit itself: above it, throttle keeps closing down to idle",
"The limiter's minimum throttle is set in the Speed sensor card (0–20 %, default 0 %)",
"At low limits, throttle is withdrawn close to the limit instead of from half of it",
"No recalibration required"
]},
{"version":"1.5.2","date":"2026-10-31","uk":[
"Квадроцикл: кут керма тепер читається з датчика Bosch на шині CAN; AS5600 більше не використовується",
"Нова кнопка «Задати нуль датчика»; калібруються лише межі «ліво» та «право»",
"Без датчика кермо керується стіком як швидкістю (тільки MANUAL); перед рухом стік один раз у центр",
"Веб-панель — сервісна консоль за адресою 192.168.10.1 (було 192.168.4.1)",
"Перевірка реле у веб-панелі (лише при вимкненому запалюванні та відпущеному блокуванні колеса)",
"Калібрування газу приймає дзеркальний серво",
"Блокування переднього колеса, реле, датчики передач і VESC на X6 — без змін",
"Потрібне повторне калібрування керма: нуль датчика, потім «ліво» та «право»",
"Мінімальний кут ліміту керма від нуля датчика зменшено з 30° до 20°"
],"en":[
"Quad: steering angle now comes from the Bosch sensor on the CAN bus; the AS5600 is no longer used",
"New \"Set sensor zero\" button; only the left and right limits are calibrated",
"Without the sensor the stick steers by rate (MANUAL only); centre the stick once before moving",
"Web portal is a service console at 192.168.10.1 (was 192.168.4.1)",
"Relay test in the web portal (ignition off and wheel lock released only)",
"Throttle calibration accepts a mirrored servo",
"Front-wheel lock, relays, gear sensors and the VESC on X6 are unchanged",
"Steering recalibration required: sensor zero, then left and right",
"Minimum steering limit angle from the sensor zero lowered from 30° to 20°"
]},
{"version":"1.5.1","date":"2026-10-29","uk":[
"Напрямок датчика кута визначається автоматично при калібруванні лімітів; дзеркальний монтаж більше не потребує перемонтажу",
"Після першого ліміту перевірте: Jog ▶ збільшує кут",
"Повторне калібрування не потрібне"
],"en":[
"Steering sensor direction is detected at limit capture; a mirrored mount no longer needs re-fitting",
"After the first limit, check that Jog ▶ increases the angle",
"No recalibration required"
]},
{"version":"1.5.0","date":"2026-10-28","uk":[
"Без датчика кута кермо керується стіком як швидкістю: відхилення = обертання, центр = стоп; тільки в MANUAL",
"Перед початком руху стік потрібно один раз поставити в центр",
"Повзунок керма в веб-панелі блокується без датчика; Jog/Nudge працюють",
"Повторне калібрування не потрібне"
],"en":[
"Without the angle sensor the stick steers by rate: deflection = rotation, centre = stop; MANUAL only",
"Centre the stick once before the wheels will move",
"The web steering slider is locked without the sensor; Jog/Nudge still work",
"No recalibration required"
]},
{"version":"1.4.0","date":"2026-10-27","uk":[
"Веб-панель перероблена на сервісну консоль: розділи Діагностика, Калібрування, Тести, Система",
"Довідка до кожної картки за кнопкою ⓘ",
"Положення передач задаються одним повзунком і кнопками «Зберегти як»",
"Блок «Увага» показує низьку напругу VESC (<21.5 В), низьку напругу 12 В (<12.0 В) і втрату зв'язку з ЕБК",
"Повторне калібрування не потрібне"
],"en":[
"Web portal redesigned as a service console: Diagnostics, Calibration, Tests, System sections",
"Help for every card behind the ⓘ button",
"Gear positions are set with one slider and \"Save as\" buttons",
"The \"Attention\" box shows low VESC voltage (<21.5 V), low 12 V voltage (<12.0 V) and lost ECU link",
"No recalibration required"
]},
{"version":"1.3.0","date":"2026-10-27","uk":[
"Кут керма тепер читається з датчика Bosch на шині CAN; датчики AS5600 прибрано",
"Нова кнопка «Задати нуль датчика»: поточне положення коліс стає центром керма",
"Центр керма — це нуль датчика; калібруються лише межі «ліво» та «право», кожна зберігається одразу",
"Проворот і підштовхування керма працюють навіть без датчика (без захисту від заклинювання)",
"Датчик за межами діапазону (~600°) показує «перезапустіть машину»; автоматичне кермо зупиняється на 550°",
"Після оновлення потрібне повторне калібрування керма: нуль датчика (якщо треба), потім «ліво» та «право»",
"Адреса web-панелі змінена на 192.168.10.1 (було 192.168.4.1)"
],"en":[
"Steering angle now comes from the Bosch sensor on the CAN bus; the AS5600 sensors are removed",
"New \"Set sensor zero\" button: the current wheel position becomes the steering center",
"The steering center is the sensor zero; only Left and Right are captured, each saved at once",
"Steering jog and nudge work even without a sensor (no stall protection)",
"A sensor past its range (~600°) shows \"restart the vehicle\"; automatic steering stops at 550°",
"Steering must be recalibrated after this update: sensor zero (if needed), then Left and Right",
"Web portal address changed to 192.168.10.1 (was 192.168.4.1)"
]},
{"version":"1.2.0","date":"2026-10-19","uk":[
"Кермо баггі (ODES Junglecross 800): два датчики AS5600, положення на кілька обертів керма",
"Положення керма відновлюється після ввімкнення без пошуку нуля",
"Будь-яка помилка датчиків керма зупиняє кермо",
"Центр, ліву та праву межі керма можна фіксувати в будь-якому порядку (усі три за одне ввімкнення); після оновлення потрібне повторне калібрування керма",
"Реле баггі: 1 — запалювання, 2 — стартер, 3 — фара; реле 4–8 вимкнені (крім перевірки реле)",
"Блокування переднього колеса на баггі не встановлене — кнопка вимкнена",
"Перевірка всіх 8 реле у веб-інтерфейсі, лише при вимкненому запалюванні",
"Передача баггі визначається 3-бітним кодом на трьох входах; код видно в телеметрії",
"Коди датчика передач калібруються у веб-інтерфейсі: важіль у передачу → «Зберегти як»",
"Калібрування дроселя підтримує дзеркально встановлене серво: повний газ може бути меншим за холостий хід (µs)",
"VESC керма баггі підключено до роз'єму X1 (UART0); X6 звільнено"
],"en":[
"Buggy (ODES Junglecross 800) steering: two AS5600 sensors, multi-turn steering position",
"Steering position is recovered at power-up without homing",
"Any steering sensor fault stops the steering",
"Steering center, left and right can be captured in any order (all three in one power-on); steering must be recalibrated after this update",
"Buggy relays: 1 ignition, 2 starter, 3 front light; relays 4-8 off except in the relay test",
"Front wheel lock is not fitted on the buggy; its button is disabled",
"Relay test toggles for all 8 relays in the web UI, ignition OFF only",
"Buggy gear is read as a 3-bit code on three inputs; the code is shown in telemetry",
"Gear sensor codes are calibrated in the web UI: lever in gear, then \"Save as\"",
"Throttle calibration accepts a mirrored servo: full may be below idle (µs)",
"Buggy steering VESC moved to header X1 (UART0); X6 freed"
]},
{"version":"1.1.0","date":"2026-10-08","uk":[
"Нова плата керування Control_v0",
"Керування по MAVLink замість SBUS",
"Кермо на VESC, калібрування у веб-інтерфейсі",
"Повільніше кермо на швидкості в ручному режимі",
"Датчик швидкості колеса",
"Обмеження максимальної швидкості",
"Одометр, пробіг поїздки, мотогодини",
"Більше даних з двигуна, коди помилок DTC",
"Автовідновлення CAN-шини",
"Блокування переднього колеса, калібрування газу",
"Інтерфейс українською та англійською"
],"en":[
"New Control_v0 control board",
"MAVLink control instead of SBUS",
"VESC steering, calibration in the web UI",
"Slower steering at speed in manual mode",
"Wheel speed sensor",
"Maximum speed limit",
"Odometer, trip distance, engine hours",
"More engine data, DTC fault codes",
"CAN bus auto-recovery",
"Front wheel lock, throttle calibration",
"Ukrainian and English UI"
]},
{"version":"1.0.4","date":"2026-03-12","uk":[
"Перша версія: кермо, газ, гальмо, передачі, запалювання, світло"
],"en":[
"First release: steering, throttle, brake, gears, ignition, lights"
]}
]})JSON";

#endif // CHANGELOG_H
