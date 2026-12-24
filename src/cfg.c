/* Config: defaults, field table, ini reader and writer. */
#include "sim.h"
#include <ctype.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

int sim_lang = LANG_EN;

void cfg_defaults(Cfg *c) {
    memset(c, 0, sizeof *c);
    c->mass = 0.68; c->arm = 0.113; c->rotor_z = 0.015; c->leg_h = 0.025;
    c->Ixx = 1.4e-3; c->Iyy = 1.6e-3; c->Izz = 2.7e-3; c->cda_xy = 0.010; c->cda_z = 0.025;
    c->rotor_drag_k = 1.5e-5; c->rot_damp = 2e-5;
    c->cells = 6; c->cap_mah = 1100; c->c_rating = 120; c->r0_mohm = 4.0; c->r1_mohm = 2.5;
    c->tau1 = 8; c->soc0 = 1.0; c->batt_mass_g = 185; c->batt_rth = 4.0;
    c->lead_len_m = 0.12; c->lead_mohm_per_m = 5.2; c->xt60_mohm = 0.8; c->lead_nh_per_m = 700;
    c->cap_uf = 1000; c->cap_esr_mohm = 18; c->cap_ripple_a = 2.6; c->cap_v_rating = 35; c->cap_share = 0.5;
    c->esc_rds_mohm = 1.6; c->esc_rds_tc = 0.005; c->esc_fet_v = 40; c->esc_tr_ns = 60; c->esc_tf_ns = 60;
    c->esc_dead_ns = 300; c->esc_vf = 0.8; c->esc_qg_nc = 40; c->esc_vgs = 10; c->esc_pwm_khz = 48;
    c->esc_cont_a = 55; c->esc_burst_a = 65; c->esc_loop_nh = 5; c->esc_heat_cap = 6; c->esc_rth_still = 18;
    c->esc_rth_flow = 4; c->esc_tmax = 110; c->esc_fet_tj = 175; c->esc_fet_rth = 1; c->esc_fet_ias = 50;
    c->esc_lat_us = 15; c->dshot = 600; c->bidir = 1;
    c->esc_slew = 0.04; c->esc_slew_down = 0.08; c->esc_ilim = 0;
    c->kv = 1950; c->rm_mohm = 62; c->lm_uh = 14; c->i0 = 1.4; c->i0_v = 10; c->motor_heat_cap = 16;
    c->motor_rth_still = 12; c->motor_rth_spin = 2.5; c->motor_tmax = 120; c->motor_wire_t = 350; c->motor_imax = 48; c->poles = 14;
    c->prop_d_in = 5.1; c->ct0 = 0.13; c->cp0 = 0.075; c->j0 = 0.85; c->prop_j = 6e-6; c->imb_gmm = 0.3;
    c->gyro_hz = 8000; c->pid_denom = 2; c->gyro_noise = 0.2; c->gyro_bias = 0.5; c->gyro_lpf = 500;
    c->dterm_lpf = 100; c->rpm_harm = 3; c->rpm_q = 5; c->spi_mhz = 10; c->gyro_bytes = 15;
    static const double P[3] = {45, 47, 45}, I[3] = {80, 84, 80}, D[3] = {40, 46, 0}, F[3] = {120, 125, 120};
    for (int a = 0; a < 3; a++) {
        c->P[a] = P[a]; c->I[a] = I[a]; c->D[a] = D[a]; c->F[a] = F[a];
        c->rc_center[a] = 70; c->rc_max[a] = 670; c->rc_expo[a] = 0.54;
    }
    c->rates_type = 3;
    c->pidsum_lim = 500; c->iterm_lim = 400; c->idle = 0.055; c->airmode = 1; c->rc_smooth = 60;
    c->rx_hz = 500; c->rx_baud = 420000; c->rx_bytes = 26; c->rx_air_ms = 1.0;
    c->bec5_a_max = 2.0; c->bec5_eff = 0.85; c->load5_a = 0.45; c->bec9_a_max = 2.0; c->bec9_eff = 0.88;
    c->load9_a = 0.55; c->bec_vmax = 36;
    c->t_amb = 10; c->rho = 1.25; c->turb = 0.6; c->wall_x = 5.0; c->ceil_z = 0;
    c->duration = 21; c->dt_us = 5; c->log_hz = 1000; c->seed = 1;
    c->pk_pos = 1.2; c->pk_vel = 3.0; c->pk_posz = 2.0; c->pk_velz = 4.0; c->pk_iz = 1.0;
    c->p_vmax_xy = 6; c->p_vmax_up = 8; c->p_vmax_down = 6; c->p_att = 12; c->p_yaw = 3; c->p_tilt = 50;
    strcpy(c->log_path, "flight.csv");
}

enum { G_FRAME, G_BATT, G_WIRE, G_CAP, G_ESC, G_MOTOR, G_PROP, G_FC, G_RX, G_BEC, G_ENV, G_SIM, G_PILOT, G_N };
static const char *const groups[G_N][2] = {
    {"Frame", "Рама"}, {"Battery", "Батарея"}, {"Wiring", "Проводка"}, {"Bus capacitor", "Конденсатор шини"},
    {"ESC", "ESC"}, {"Motor", "Мотор"}, {"Prop", "Проп"}, {"Flight controller", "Польотник"},
    {"Receiver", "Приймач"}, {"Electronics power", "Живлення електроніки"}, {"Environment", "Середовище"},
    {"Simulation", "Симуляція"}, {"Autopilot", "Автопілот"}};
const char *cfg_group_name(int g) { return g >= 0 && g < G_N ? groups[g][sim_lang == LANG_UK] : NULL; }

#define F(key, f, g, en, uk, unit, hen, huk, lo, hi) \
    {key, g, {en, uk}, unit, {hen, huk}, (int)(sizeof(((Cfg *)0)->f) / sizeof(double)), offsetof(Cfg, f), lo, hi}
static const CfgField fields[] = {
    F("mass", mass, G_FRAME, "Mass", "Маса", "kg", "All-up weight with the battery. Sets hover throttle.", "Повна вага з батареєю. Визначає газ висіння.", 0.02, 5),
    F("arm", arm, G_FRAME, "Arm length", "Довжина променя", "m", "Centre to motor. Longer arm: more torque from the same thrust.", "Від центра до мотора. Довший промінь: більший момент за тієї ж тяги.", 0.02, 0.4),
    F("rotor_z", rotor_z, G_FRAME, "Prop height", "Висота пропів", "m", "Prop plane above the centre of mass.", "Площина пропів над центром мас.", -0.05, 0.1),
    F("leg_h", leg_h, G_FRAME, "Standing height", "Висота на землі", "m", "Centre of mass above ground when landed.", "Центр мас над землею, коли стоїть.", 0.005, 0.2),
    F("Ixx", Ixx, G_FRAME, "Roll inertia", "Інерція крену", "kg·m²", "Higher: slower roll response.", "Більша: повільніша реакція по крену.", 1e-6, 0.1),
    F("Iyy", Iyy, G_FRAME, "Pitch inertia", "Інерція тангажу", "kg·m²", "Higher: slower pitch response.", "Більша: повільніша реакція по тангажу.", 1e-6, 0.1),
    F("Izz", Izz, G_FRAME, "Yaw inertia", "Інерція рискання", "kg·m²", "Higher: slower yaw response.", "Більша: повільніша реакція по рисканню.", 1e-6, 0.2),
    F("cda_xy", cda_xy, G_FRAME, "Side drag area", "Площа опору збоку", "m²", "Drag coefficient times area, side or front. Limits top speed.", "Коефіцієнт опору на площу, збоку або спереду. Обмежує швидкість.", 0, 0.1),
    F("cda_z", cda_z, G_FRAME, "Top drag area", "Площа опору зверху", "m²", "Same, moving up or down.", "Те саме для руху вгору чи вниз.", 0, 0.2),
    F("rotor_drag_k", rotor_drag_k, G_FRAME, "Rotor drag", "Опір роторів", "", "Sideways drag of spinning props.", "Бічний опір пропів, що обертаються.", 0, 1e-3),
    F("rot_damp", rot_damp, G_FRAME, "Rotation damping", "Гальмування обертання", "N·m·s", "Air resistance to rotation.", "Опір повітря обертанню.", 0, 0.01),

    F("cells", cells, G_BATT, "Cells", "Банок", "S", "Cells in series.", "Банок послідовно.", 1, 14),
    F("cap_mah", cap_mah, G_BATT, "Capacity", "Ємність", "mAh", "Flight time and what 1C means.", "Час польоту і скільки це 1C.", 100, 30000),
    F("c_rating", c_rating, G_BATT, "C rating", "C-рейтинг", "C", "From the label. Real continuous C is about a third.", "З наклейки. Реальний тривалий C приблизно втричі менший.", 1, 200),
    F("r0_mohm", r0_mohm, G_BATT, "Cell resistance", "Опір банки", "mΩ", "Instant sag per cell. Measure with DC load, not 1 kHz.", "Миттєва просадка на банку. Міряти постійним струмом, не 1 кГц.", 0.2, 100),
    F("r1_mohm", r1_mohm, G_BATT, "Polarisation resistance", "Опір поляризації", "mΩ", "Slow sag per cell.", "Повільна просадка на банку.", 0, 100),
    F("tau1", tau1, G_BATT, "Polarisation time", "Час поляризації", "s", "How fast the slow sag builds up.", "Як швидко наростає повільна просадка.", 0.1, 200),
    F("soc0", soc0, G_BATT, "Starting charge", "Початковий заряд", "", "1.0 = full.", "1.0 = повна.", 0, 1),
    F("batt_mass_g", batt_mass_g, G_BATT, "Battery mass", "Маса батареї", "g", "Sets how fast it heats. Already part of mass.", "Визначає швидкість нагріву. Вже входить у mass.", 5, 3000),
    F("batt_rth", batt_rth, G_BATT, "Battery cooling", "Охолодження батареї", "K/W", "Lower: cools better.", "Менше: краще охолоджується.", 0.1, 50),

    F("lead_len_m", lead_len_m, G_WIRE, "Lead length", "Довжина дротів", "m", "Battery lead pair. Longer: more loss, bigger spikes.", "Пара дротів батареї. Довші: більші втрати і викиди.", 0.01, 2),
    F("lead_mohm_per_m", lead_mohm_per_m, G_WIRE, "Wire resistance", "Опір дроту", "mΩ/m", "AWG12 is about 5.2.", "AWG12 це близько 5.2.", 0.5, 300),
    F("xt60_mohm", xt60_mohm, G_WIRE, "Connector resistance", "Опір роз'єму", "mΩ", "Both contacts.", "Обидва контакти.", 0, 50),
    F("lead_nh_per_m", lead_nh_per_m, G_WIRE, "Lead inductance", "Індуктивність дротів", "nH/m", "Rings with the bus capacitor.", "Дзвенить разом з конденсатором шини.", 50, 2000),

    F("cap_uf", cap_uf, G_CAP, "Capacitance", "Ємність", "µF", "Smooths the bus.", "Згладжує шину.", 1, 10000),
    F("cap_esr_mohm", cap_esr_mohm, G_CAP, "ESR", "ESR", "mΩ", "Lower absorbs spikes better.", "Менший краще гасить викиди.", 0.5, 1000),
    F("cap_ripple_a", cap_ripple_a, G_CAP, "Ripple current limit", "Допустимі пульсації струму", "A", "RMS, from the datasheet.", "RMS, з даташиту.", 0.05, 30),
    F("cap_v_rating", cap_v_rating, G_CAP, "Voltage rating", "Номінальна напруга", "V", "Bus voltage must stay below it.", "Напруга шини має бути нижчою.", 4, 100),
    F("cap_share", cap_share, G_CAP, "Ripple share", "Частка пульсацій", "", "Share the electrolytic takes; board ceramics take the rest.", "Частка електроліта; решту бере кераміка на платі.", 0, 1),

    F("esc_rds_mohm", esc_rds_mohm, G_ESC, "MOSFET Rds(on)", "Rds(on) MOSFET", "mΩ", "One MOSFET at 25 °C.", "Один MOSFET при 25 °C.", 0.2, 50),
    F("esc_rds_tc", esc_rds_tc, G_ESC, "Rds(on) rise", "Ріст Rds(on)", "1/K", "Per degree.", "На градус.", 0, 0.02),
    F("esc_fet_v", esc_fet_v, G_ESC, "MOSFET voltage", "Напруга MOSFET", "V", "Maximum Vds.", "Гранична Vds.", 8, 150),
    F("esc_tr_ns", esc_tr_ns, G_ESC, "Rise time", "Час наростання", "ns", "Switching loss.", "Втрати перемикання.", 1, 500),
    F("esc_tf_ns", esc_tf_ns, G_ESC, "Fall time", "Час спаду", "ns", "Switching loss; faster gives a bigger Vds spike.", "Втрати перемикання; швидший дає більший викид Vds.", 1, 500),
    F("esc_dead_ns", esc_dead_ns, G_ESC, "Dead time", "Мертвий час", "ns", "Both FETs off; the body diode conducts.", "Обидва FET закриті, проводить діод.", 0, 2000),
    F("esc_vf", esc_vf, G_ESC, "Diode drop", "Падіння на діоді", "V", "Body diode during dead time.", "Діод FET у мертвий час.", 0, 2),
    F("esc_qg_nc", esc_qg_nc, G_ESC, "Gate charge", "Заряд затвора", "nC", "Gate drive loss.", "Втрати на керування затвором.", 0, 300),
    F("esc_vgs", esc_vgs, G_ESC, "Gate voltage", "Напруга затвора", "V", "", "", 2.5, 15),
    F("esc_pwm_khz", esc_pwm_khz, G_ESC, "PWM frequency", "Частота ШІМ", "kHz", "Higher: less ripple, more switching loss.", "Вища: менші пульсації, більші втрати перемикання.", 8, 200),
    F("esc_cont_a", esc_cont_a, G_ESC, "Continuous current", "Тривалий струм", "A", "Per channel.", "На канал.", 1, 300),
    F("esc_burst_a", esc_burst_a, G_ESC, "Burst current", "Піковий струм", "A", "Per channel, about 10 s.", "На канал, близько 10 с.", 1, 400),
    F("esc_loop_nh", esc_loop_nh, G_ESC, "Power loop inductance", "Індуктивність силової петлі", "nH", "Board layout. Drives the Vds spike.", "Розводка плати. Визначає викид Vds.", 0, 50),
    F("esc_heat_cap", esc_heat_cap, G_ESC, "Heat capacity", "Теплоємність", "J/K", "Per channel.", "На канал.", 0.05, 100),
    F("esc_rth_still", esc_rth_still, G_ESC, "Cooling, still air", "Охолодження без обдуву", "K/W", "", "", 0.5, 200),
    F("esc_rth_flow", esc_rth_flow, G_ESC, "Cooling, prop wash", "Охолодження з обдувом", "K/W", "", "", 0.2, 200),
    F("esc_tmax", esc_tmax, G_ESC, "Temperature limit", "Гранична температура", "°C", "", "", 50, 175),
    F("esc_fet_tj", esc_fet_tj, G_ESC, "Junction limit", "Гранична температура кристала", "°C", "Tj max of the MOSFET, from the datasheet.", "Tj max MOSFET, з даташиту.", 100, 200),
    F("esc_fet_rth", esc_fet_rth, G_ESC, "Junction to board", "Від кристала до плати", "K/W", "RthJC of one MOSFET, from the datasheet.", "RthJC одного MOSFET, з даташиту.", 0.1, 50),
    F("esc_fet_ias", esc_fet_ias, G_ESC, "Avalanche current", "Лавинний струм", "A", "Current the datasheet tests avalanche energy at.", "Струм, за якого в даташиті міряють лавинну енергію.", 0.5, 200),
    F("esc_lat_us", esc_lat_us, G_ESC, "Command latency", "Затримка команди", "µs", "Processing time in the ESC.", "Час обробки в ESC.", 0, 1000),
    F("dshot", dshot, G_ESC, "DShot speed", "Швидкість DShot", "kbit/s", "150, 300 or 600.", "150, 300 або 600.", 150, 1200),
    F("bidir", bidir, G_ESC, "Bidirectional DShot", "Двонапрямний DShot", "", "1 = the ESC reports RPM for the RPM filter.", "1 = ESC повертає оберти для RPM-фільтра.", 0, 1),
    F("esc_slew", esc_slew, G_ESC, "Duty rise limit", "Обмеження росту шпаруватості", "1/ms", "0.04 = 0 to 100% in 25 ms. 0 = instant.", "0.04 = від 0 до 100% за 25 мс. 0 = миттєво.", 0, 1),
    F("esc_slew_down", esc_slew_down, G_ESC, "Duty fall limit", "Обмеження спаду шпаруватості", "1/ms", "Fast cuts brake hard and push current back.", "Різкий спад гальмує і жене струм назад.", 0, 1),
    F("esc_ilim", esc_ilim, G_ESC, "Current limit", "Обмеження струму", "A", "0 = off.", "0 = вимкнено.", 0, 400),

    F("kv", kv, G_MOTOR, "Kv", "Kv", "rpm/V", "RPM per volt without load.", "Оберти на вольт без навантаження.", 50, 30000),
    F("rm_mohm", rm_mohm, G_MOTOR, "Winding resistance", "Опір обмотки", "mΩ", "Phase to phase at 25 °C.", "Фаза-фаза при 25 °C.", 2, 2000),
    F("lm_uh", lm_uh, G_MOTOR, "Winding inductance", "Індуктивність обмотки", "µH", "Phase to phase. Sets PWM ripple.", "Фаза-фаза. Визначає пульсації ШІМ.", 0.5, 500),
    F("i0", i0, G_MOTOR, "No-load current", "Струм холостого ходу", "A", "Gives iron losses.", "Дає втрати в залізі.", 0, 10),
    F("i0_v", i0_v, G_MOTOR, "No-load voltage", "Напруга холостого ходу", "V", "Voltage i0 was measured at.", "За якої напруги міряли i0.", 1, 60),
    F("motor_heat_cap", motor_heat_cap, G_MOTOR, "Heat capacity", "Теплоємність", "J/K", "Windings and stator.", "Обмотки і статор.", 0.2, 500),
    F("motor_rth_still", motor_rth_still, G_MOTOR, "Cooling, stopped", "Охолодження стоячи", "K/W", "", "", 0.2, 300),
    F("motor_rth_spin", motor_rth_spin, G_MOTOR, "Cooling, spinning", "Охолодження в русі", "K/W", "", "", 0.1, 300),
    F("motor_tmax", motor_tmax, G_MOTOR, "Temperature limit", "Гранична температура", "°C", "Magnets weaken above it.", "Вище слабшають магніти.", 50, 220),
    F("motor_wire_t", motor_wire_t, G_MOTOR, "Enamel melts at", "Емаль плавиться при", "°C", "Turns short above it: about 230 for class 180 wire, 320 for class 200, 350 for class 220.", "Вище витки замикаються: близько 230 для дроту класу 180, 320 для класу 200, 350 для класу 220.", 150, 450),
    F("motor_imax", motor_imax, G_MOTOR, "Peak current", "Піковий струм", "A", "From the datasheet.", "З даташиту.", 0.5, 400),
    F("poles", poles, G_MOTOR, "Magnet poles", "Полюси", "", "eRPM = RPM × poles / 2.", "eRPM = оберти × полюси / 2.", 2, 60),

    F("prop_d_in", prop_d_in, G_PROP, "Diameter", "Діаметр", "in", "Thrust grows with diameter to the 4th power.", "Тяга росте як діаметр у 4 степені.", 1, 20),
    F("ct0", ct0, G_PROP, "Static thrust coefficient", "Коефіцієнт тяги", "", "T = Ct·ρ·n²·D⁴.", "T = Ct·ρ·n²·D⁴.", 0.02, 0.4),
    F("cp0", cp0, G_PROP, "Static power coefficient", "Коефіцієнт потужності", "", "P = Cp·ρ·n³·D⁵.", "P = Cp·ρ·n³·D⁵.", 0.01, 0.4),
    F("j0", j0, G_PROP, "Zero-thrust advance ratio", "Хід нульової тяги", "", "Inflow at which thrust drops to zero; about pitch/diameter.", "За якого потоку тяга падає до нуля; близько крок/діаметр.", 0.2, 2),
    F("prop_j", prop_j, G_PROP, "Rotating inertia", "Інерція обертання", "kg·m²", "Prop and bell. Higher: slower throttle response.", "Проп і дзвін. Більша: повільніша реакція на газ.", 1e-9, 1e-2),
    F("imb_gmm", imb_gmm, G_PROP, "Imbalance", "Дисбаланс", "g·mm", "Source of vibration.", "Джерело вібрацій.", 0, 50),

    F("gyro_hz", gyro_hz, G_FC, "Gyro rate", "Частота гіро", "Hz", "", "", 500, 32000),
    F("pid_denom", pid_denom, G_FC, "PID divider", "Дільник PID", "", "PID rate = gyro rate / this.", "Частота PID = частота гіро / це число.", 1, 16),
    F("gyro_noise", gyro_noise, G_FC, "Gyro noise", "Шум гіро", "°/s", "RMS of the sensor itself.", "RMS самого датчика.", 0, 20),
    F("gyro_bias", gyro_bias, G_FC, "Gyro offset", "Зсув гіро", "°/s", "", "", 0, 20),
    F("gyro_lpf", gyro_lpf, G_FC, "Gyro low-pass", "ФНЧ гіро", "Hz", "Lower: less noise, more delay.", "Нижчий: менше шуму, більша затримка.", 0, 4000),
    F("dterm_lpf", dterm_lpf, G_FC, "D-term low-pass", "ФНЧ D-складової", "Hz", "Lower: cooler motors, more delay.", "Нижчий: холодніші мотори, більша затримка.", 0, 1000),
    F("rpm_harm", rpm_harm, G_FC, "RPM filter harmonics", "Гармоніки RPM-фільтра", "", "0 = off.", "0 = вимкнено.", 0, 3),
    F("rpm_q", rpm_q, G_FC, "RPM filter Q", "Q RPM-фільтра", "", "Higher: narrower notch.", "Вище: вужчий фільтр.", 1, 20),
    F("spi_mhz", spi_mhz, G_FC, "Gyro SPI clock", "Частота SPI гіро", "MHz", "", "", 0.5, 50),
    F("gyro_bytes", gyro_bytes, G_FC, "Bytes per gyro read", "Байтів за читання гіро", "", "", "", 1, 64),
    F("P", P, G_FC, "P gains", "Коефіцієнти P", "", "Roll, pitch, yaw, Betaflight scale.", "Крен, тангаж, рискання, шкала Betaflight.", 0, 250),
    F("I", I, G_FC, "I gains", "Коефіцієнти I", "", "Roll, pitch, yaw, Betaflight scale.", "Крен, тангаж, рискання, шкала Betaflight.", 0, 250),
    F("D", D, G_FC, "D gains", "Коефіцієнти D", "", "Roll, pitch, yaw, Betaflight scale.", "Крен, тангаж, рискання, шкала Betaflight.", 0, 250),
    F("F", F, G_FC, "Feedforward", "Feedforward", "", "Roll, pitch, yaw, Betaflight scale.", "Крен, тангаж, рискання, шкала Betaflight.", 0, 1000),
    F("rates_type", rates_type, G_FC, "Rates type", "Тип рейтів", "", "Betaflight numbering: 0 = Betaflight, 3 = Actual.", "Нумерація Betaflight: 0 = Betaflight, 3 = Actual.", 0, 3),
    F("rc_center", rc_center, G_FC, "Rates: centre", "Рейти: центр", "", "Actual: centre sensitivity, deg/s. Betaflight: rc_rate, 1.0 = 100 in the CLI.", "Actual: чутливість у центрі, °/с. Betaflight: rc_rate, 1.0 = 100 у CLI.", 0, 2000),
    F("rc_max", rc_max, G_FC, "Rates: maximum", "Рейти: максимум", "", "Actual: full-stick rate, deg/s. Betaflight: super rate, 0.7 = 70 in the CLI.", "Actual: швидкість на повному стіку, °/с. Betaflight: super rate, 0.7 = 70 у CLI.", 0, 2000),
    F("rc_expo", rc_expo, G_FC, "Rates: expo", "Рейти: експонента", "", "Softens the centre.", "Пом'якшує центр.", 0, 1),
    F("pidsum_lim", pidsum_lim, G_FC, "PID sum limit", "Обмеження суми PID", "", "", "", 100, 1000),
    F("iterm_lim", iterm_lim, G_FC, "I-term limit", "Обмеження I", "", "", "", 0, 500),
    F("idle", idle, G_FC, "Motor idle", "Холостий хід", "", "0.055 = dshot_idle_value 550.", "0.055 = dshot_idle_value 550.", 0, 0.2),
    F("airmode", airmode, G_FC, "Airmode", "Airmode", "", "1 = full control at zero throttle.", "1 = повний контроль на нульовому газі.", 0, 1),
    F("rc_smooth", rc_smooth, G_FC, "Stick smoothing", "Згладжування стіків", "Hz", "", "", 0, 500),

    F("rx_hz", rx_hz, G_RX, "Packet rate", "Частота пакетів", "Hz", "", "", 25, 1000),
    F("rx_baud", rx_baud, G_RX, "UART speed", "Швидкість UART", "baud", "CRSF: 420000.", "CRSF: 420000.", 9600, 5000000),
    F("rx_bytes", rx_bytes, G_RX, "Frame size", "Розмір кадру", "bytes", "", "", 4, 64),
    F("rx_air_ms", rx_air_ms, G_RX, "Air latency", "Затримка ефіру", "ms", "Radio and processing.", "Ефір і обробка.", 0, 100),

    F("bec5_a_max", bec5_a_max, G_BEC, "5 V BEC rating", "Номінал BEC 5 В", "A", "", "", 0.1, 20),
    F("bec5_eff", bec5_eff, G_BEC, "5 V BEC efficiency", "ККД BEC 5 В", "", "", "", 0.3, 1),
    F("load5_a", load5_a, G_BEC, "5 V load", "Навантаження 5 В", "A", "Flight controller, receiver, camera.", "Польотник, приймач, камера.", 0, 20),
    F("bec9_a_max", bec9_a_max, G_BEC, "9 V BEC rating", "Номінал BEC 9 В", "A", "", "", 0.1, 20),
    F("bec9_eff", bec9_eff, G_BEC, "9 V BEC efficiency", "ККД BEC 9 В", "", "", "", 0.3, 1),
    F("load9_a", load9_a, G_BEC, "9 V load", "Навантаження 9 В", "A", "Video transmitter.", "Відеопередавач.", 0, 20),
    F("bec_vmax", bec_vmax, G_BEC, "Highest input voltage", "Гранична вхідна напруга", "V", "Absolute maximum of the regulator that feeds the flight controller, from its datasheet: about 7 for a 1S board.", "Гранична напруга регулятора, що живить польотник, з даташиту: близько 7 для плати на 1S.", 4, 100),

    F("t_amb", t_amb, G_ENV, "Air temperature", "Температура повітря", "°C", "", "", -30, 50),
    F("rho", rho, G_ENV, "Air density", "Густина повітря", "kg/m³", "", "", 0.6, 1.5),
    F("wind", wind, G_ENV, "Wind", "Вітер", "m/s", "x, y, z.", "x, y, z.", -30, 30),
    F("turb", turb, G_ENV, "Gusts", "Пориви", "m/s", "", "", 0, 10),
    F("wall_x", wall_x, G_ENV, "Wall position", "Позиція стіни", "m", "0 = no wall.", "0 = стіни немає.", 0, 100),
    F("ceil_z", ceil_z, G_ENV, "Ceiling height", "Висота стелі", "m", "0 = no ceiling.", "0 = стелі немає.", 0, 100),

    F("duration", duration, G_SIM, "Duration", "Тривалість", "s", "", "", 0.1, 3600),
    F("dt_us", dt_us, G_SIM, "Physics step", "Крок фізики", "µs", "Motor electrics need a small one.", "Електрика мотора потребує малого кроку.", 0.5, 50),
    F("log_hz", log_hz, G_SIM, "Log rate", "Частота логу", "Hz", "", "", 1, 10000),
    F("seed", seed, G_SIM, "Random seed", "Зерно випадковості", "", "Same seed, same flight.", "Те саме зерно, той самий політ.", 0, 1e9),

    F("pilot_kp_pos", pk_pos, G_PILOT, "Position gain", "Коеф. позиції", "", "", "", 0, 20),
    F("pilot_kv", pk_vel, G_PILOT, "Speed gain", "Коеф. швидкості", "", "", "", 0, 20),
    F("pilot_kp_z", pk_posz, G_PILOT, "Height gain", "Коеф. висоти", "", "", "", 0, 20),
    F("pilot_kv_z", pk_velz, G_PILOT, "Climb rate gain", "Коеф. швидкості підйому", "", "", "", 0, 20),
    F("pilot_ki_z", pk_iz, G_PILOT, "Height integral", "Інтеграл висоти", "", "", "", 0, 20),
    F("pilot_vmax_xy", p_vmax_xy, G_PILOT, "Max horizontal speed", "Макс. горизонтальна швидкість", "m/s", "", "", 0.1, 60),
    F("pilot_vmax_up", p_vmax_up, G_PILOT, "Max climb", "Макс. підйом", "m/s", "", "", 0.1, 60),
    F("pilot_vmax_down", p_vmax_down, G_PILOT, "Max descent", "Макс. зниження", "m/s", "", "", 0.1, 60),
    F("pilot_att_kp", p_att, G_PILOT, "Attitude gain", "Коеф. кута", "", "", "", 0, 50),
    F("pilot_yaw_kp", p_yaw, G_PILOT, "Yaw gain", "Коеф. рискання", "", "", "", 0, 50),
    F("pilot_max_tilt", p_tilt, G_PILOT, "Max tilt", "Макс. нахил", "°", "", "", 1, 80),
};
#undef F

const CfgField *cfg_fields(int *count) { *count = (int)(sizeof fields / sizeof *fields); return fields; }
double *cfg_field_ptr(Cfg *c, const CfgField *f) { return (double *)((char *)c + f->off); }

static char *trim(char *s) {
    while (isspace((unsigned char)*s)) s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1])) *--e = 0;
    return s;
}

static void complain(char *err, size_t n, const char *fmt, ...) {
    size_t used = err ? strlen(err) : 0;
    if (!err || used + 1 >= n) return;
    va_list ap; va_start(ap, fmt); vsnprintf(err + used, n - used, fmt, ap); va_end(ap);
}

/* one line of the ini; got_events: whether this file has replaced the scenario yet */
static void load_line(Cfg *c, char *line, const char *name, int ln, int *got_events, char *err, size_t errlen) {
    char *h = strchr(line, '#'); if (h) *h = 0;
    char *eq = strchr(line, '='); if (!eq) return;
    *eq = 0;
    char *key = trim(line), *val = trim(eq + 1);
    if (!*key) return;
    if (!strcmp(key, "log")) { snprintf(c->log_path, sizeof c->log_path, "%s", val); return; }
    if (!strcmp(key, "event")) {
        Event e; char kind[16]; int n = 0, ok = 0;
        memset(&e, 0, sizeof e);
        if (sscanf(val, "%lf %15s%n", &e.t, kind, &n) == 2) {
            if (!strcmp(kind, "goto")) {
                e.type = EV_GOTO; ok = sscanf(val + n, "%lf %lf %lf", &e.a[0], &e.a[1], &e.a[2]) == 3;
            } else if (!strcmp(kind, "stick")) {
                e.type = EV_STICK;
                ok = sscanf(val + n, "%lf %lf %lf %lf %lf", &e.dur, &e.a[0], &e.a[1], &e.a[2], &e.a[3]) == 5;
            }
        }
        if (!*got_events) { c->nev = 0; *got_events = 1; }
        if (!ok) complain(err, errlen, TR("%s:%d: can't read event: %s\n", "%s:%d: не зрозумів подію: %s\n"), name, ln, val);
        else if (c->nev >= MAXEV) complain(err, errlen, TR("%s:%d: too many events (max %d)\n", "%s:%d: забагато подій (макс. %d)\n"), name, ln, MAXEV);
        else c->ev[c->nev++] = e;
        return;
    }
    for (size_t i = 0; i < sizeof fields / sizeof *fields; i++) {
        if (strcmp(fields[i].key, key)) continue;
        double v[3], *p = cfg_field_ptr(c, &fields[i]);
        if (sscanf(val, "%lf %lf %lf", &v[0], &v[1], &v[2]) < fields[i].n)
            complain(err, errlen, TR("%s:%d: %s needs %d number(s)\n", "%s:%d: %s потребує чисел: %d\n"), name, ln, key, fields[i].n);
        else memcpy(p, v, fields[i].n * sizeof *p);
        return;
    }
    complain(err, errlen, TR("%s:%d: unknown key '%s', skipped\n", "%s:%d: невідомий ключ '%s', пропускаю\n"), name, ln, key);
}

int cfg_load(Cfg *c, const char *path, char *err, size_t errlen) {
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    char line[1024]; int ln = 0, got = 0;
    while (fgets(line, sizeof line, f)) load_line(c, line, path, ++ln, &got, err, errlen);
    fclose(f);
    return 0;
}

int cfg_load_string(Cfg *c, const char *text, const char *name, char *err, size_t errlen) {
    char line[1024]; int ln = 0, got = 0;
    while (*text) {
        size_t n = strcspn(text, "\n");
        snprintf(line, sizeof line, "%.*s", (int)n, text);
        load_line(c, line, name, ++ln, &got, err, errlen);
        text += n + (text[n] == '\n');
    }
    return 0;
}

int cfg_save(const Cfg *c, const char *path) {
    FILE *f = fopen(path, "w");
    if (!f) return -1;
    int g = -1;
    for (size_t i = 0; i < sizeof fields / sizeof *fields; i++) {
        const CfgField *k = &fields[i];
        const double *p = (const double *)((const char *)c + k->off);
        if (k->group != g) fprintf(f, "\n# %s\n", cfg_group_name(g = k->group));
        fprintf(f, "%s =", k->key);
        for (int j = 0; j < k->n; j++) fprintf(f, " %.17g", p[j]);
        fprintf(f, "   # %s%s%s\n", k->label[sim_lang == LANG_UK], *k->unit ? ", " : "", k->unit);
    }
    fprintf(f, "log = %s\n\n", c->log_path);
    for (int i = 0; i < c->nev; i++) {
        const Event *e = &c->ev[i];
        if (e->type == EV_GOTO) fprintf(f, "event = %.17g goto %.17g %.17g %.17g\n", e->t, e->a[0], e->a[1], e->a[2]);
        else fprintf(f, "event = %.17g stick %.17g %.17g %.17g %.17g %.17g\n", e->t, e->dur, e->a[0], e->a[1], e->a[2], e->a[3]);
    }
    return fclose(f) ? -1 : 0;
}
