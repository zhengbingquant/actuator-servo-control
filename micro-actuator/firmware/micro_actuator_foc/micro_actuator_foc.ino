// SimpleFOC firmware for the Island Machines Micro Actuator
// (BE4108 380KV, 11 pole pairs, 7.385^2:1 = 54.538225:1 planetary gearbox,
//  DengFOC AS5047P SPI encoder, ESP32 FOC 20A driver board).
//
// Exposes SimpleFOC Commander ('M') + Bench telemetry/safety ('B'):
//   BI          info: fw, board, pp, imax, isense, vbus, temp, mtemp, id
//   BF          fast telemetry: iq;iq_setpoint;velocity;angle  (A, A, rad/s, rad)
//   BS          slow status: vbus;driver_temp;motor_temp;motor_status;faults;enabled
//   BW<s>       watchdog timeout in seconds (0 = off)
//   BK          feed watchdog
//   BO<rad/s>   overspeed trip (0 = off)
//   BL<tf>      angle/velocity LPF Tf (seconds)
//   BC          clear faults (returns remaining bitmask)
//   BA          re-run sensor alignment

#include <SimpleFOC.h>

#define BOARD_NAME "ESP32 FOC 20A"
#define FIRMWARE_VERSION "1.1-micro"
#define SERIAL_BAUD 115200

// --- Micro Actuator Motor (BE4108 380KV) ---
#define POLE_PAIRS 11
#define PHASE_RESISTANCE 0.193f
#define MOTOR_KV 380.0f
#define ALIGN_VOLTAGE 0.45f

#define VELOCITY_FILTER_TF 0.01f
#define ANGLE_FILTER_TF 0.015f
#define CURRENT_FILTER_TF 0.005f
#define POSITION_P_GAIN 8.0f
#define VELOCITY_P_GAIN 0.08f
#define VELOCITY_I_GAIN 0.5f
#define VELOCITY_STARTUP_SETTLE_MS 500

// --- Power Stage (FOC_ESP32_V1.1 / 5437314A) ---
#define PIN_PWM_A 16
#define PIN_PWM_B 17
#define PIN_PWM_C 5
#define PIN_ENABLE 4
#define SUPPLY_VOLTAGE 24.0f

// --- Current Sensing (inline, phases A and B) ---
#define SHUNT_OHM 0.02f
#define AMP_GAIN 50.0f
#define PIN_CS_A 39
#define PIN_CS_B 36
#define HARD_CURRENT_LIMIT 3.0f

// --- Position Sensor (AS5047P SPI on P2) ---
#define PIN_SPI_SCK 18
#define PIN_SPI_MISO 19
#define PIN_SPI_MOSI 23
#define PIN_SENSOR_CS 13
#define SENSOR_SPI_CLOCK_HZ 1000000L

// --- Optional Sensors (-1 = not fitted) ---
#define PIN_VBUS -1
#define VBUS_DIVIDER 11.0f
#define VBUS_MIN 10.0f
#define VBUS_MAX 36.0f
#define PIN_DRIVER_NTC -1
#define PIN_MOTOR_NTC -1
#define NTC_BETA 3950.0f
#define TEMP_LIMIT 90.0f

#define FAULT_WATCHDOG 0x01
#define FAULT_OVER_TEMPERATURE 0x02
#define FAULT_UNDER_VOLTAGE 0x04
#define FAULT_OVER_VOLTAGE 0x08
#define FAULT_OVER_CURRENT 0x10
#define FAULT_START_UP 0x20
#define FAULT_OVERSPEED 0x40

BLDCMotor motor = BLDCMotor(POLE_PAIRS, PHASE_RESISTANCE, MOTOR_KV);
BLDCDriver3PWM driver = BLDCDriver3PWM(PIN_PWM_A, PIN_PWM_B, PIN_PWM_C, PIN_ENABLE);
InlineCurrentSense current_sense = InlineCurrentSense(SHUNT_OHM, AMP_GAIN, PIN_CS_A, PIN_CS_B, _NC);
MagneticSensorSPI sensor = MagneticSensorSPI(AS5047_SPI, PIN_SENSOR_CS, SENSOR_SPI_CLOCK_HZ);
Commander command = Commander(Serial);

const float SENSE_RANGE_A = 1.65f / (SHUNT_OHM * AMP_GAIN);
const float MAX_CURRENT = min((float)HARD_CURRENT_LIMIT, 0.9f * SENSE_RANGE_A);

uint8_t faults = 0;
uint32_t watchdog_ms = 0;
uint32_t last_feed_ms = 0;
float overspeed_rad_s = 0.0f;
uint16_t overspeed_loops = 0;
uint16_t over_current_loops = 0;
uint32_t velocity_settle_until_ms = 0;
float vbus = SUPPLY_VOLTAGE;
float driver_temp = NAN;
float motor_temp = NAN;
uint32_t last_slow_ms = 0;

bool talking() { return command.verbose != VerboseMode::nothing; }
void number(float value) { Serial.print(value, (int)command.decimal_places); }

void reply_start(char sub) {
  if (command.verbose == VerboseMode::machine_readable) {
    Serial.print(sub);
  }
}

bool is_get(const char *value) {
  return value[0] == '\n' || value[0] == '\r' || value[0] == '\0';
}

float read_ntc(int pin) {
  float mv = analogReadMilliVolts(pin);
  if (mv <= 1.0f || mv >= 3299.0f) return NAN;
  float r = 10000.0f * mv / (3300.0f - mv);
  return 1.0f / (logf(r / 10000.0f) / NTC_BETA + 1.0f / 298.15f) - 273.15f;
}

void read_slow_sensors() {
  if (PIN_VBUS >= 0) vbus = analogReadMilliVolts(PIN_VBUS) / 1000.0f * VBUS_DIVIDER;
  if (PIN_DRIVER_NTC >= 0) driver_temp = read_ntc(PIN_DRIVER_NTC);
  if (PIN_MOTOR_NTC >= 0) motor_temp = read_ntc(PIN_MOTOR_NTC);
}

void trip(uint8_t fault) {
  faults |= fault;
  motor.disable();
}

uint8_t check_conditions() {
  uint8_t found = 0;
  if (PIN_VBUS >= 0 && vbus < VBUS_MIN) found |= FAULT_UNDER_VOLTAGE;
  if (PIN_VBUS >= 0 && vbus > VBUS_MAX) found |= FAULT_OVER_VOLTAGE;
  if (driver_temp > TEMP_LIMIT || motor_temp > TEMP_LIMIT) found |= FAULT_OVER_TEMPERATURE;
  return found;
}

void safety() {
  uint32_t now = millis();
  if (now - last_slow_ms >= 50) {
    last_slow_ms = now;
    read_slow_sensors();
    uint8_t found = check_conditions();
    if (found && motor.enabled) trip(found);
  }
  if (!motor.enabled) {
    over_current_loops = 0;
    overspeed_loops = 0;
    return;
  }
  if (watchdog_ms && now - last_feed_ms > (watchdog_ms + 500)) {
    trip(FAULT_WATCHDOG);
  }
  if (overspeed_rad_s > 0 && fabsf(motor.shaft_velocity) > (1.15f * overspeed_rad_s)) {
    if (++overspeed_loops > 60) trip(FAULT_OVERSPEED);
  } else {
    overspeed_loops = 0;
  }
  if (fabsf(motor.current.q) > 1.5f * MAX_CURRENT) {
    if (++over_current_loops > 100) trip(FAULT_OVER_CURRENT);
  } else {
    over_current_loops = 0;
  }
  if (faults) motor.disable();
}

void do_motor(char *cmd) {
  last_feed_ms = millis();
  if (cmd[0] == 'E' && !is_get(cmd + 1) && atof(cmd + 1) != 0) {
    velocity_settle_until_ms = last_feed_ms + VELOCITY_STARTUP_SETTLE_MS;
  }
  if (faults && cmd[0] == 'E' && !is_get(cmd + 1) && atof(cmd + 1) != 0) {
    char off[] = "E0\n";
    command.motor(&motor, off);
    return;
  }
  if (cmd[0] == 'L' && cmd[1] == 'C' && !is_get(cmd + 2) && atof(cmd + 2) > MAX_CURRENT) {
    char limited[20];
    snprintf(limited, sizeof(limited), "LC%.3f\n", MAX_CURRENT);
    command.motor(&motor, limited);
    return;
  }
  command.motor(&motor, cmd);
}

void do_bench(char *cmd) {
  last_feed_ms = millis();
  char sub = cmd[0];
  const char *value = cmd + 1;
  if (!talking()) return;
  reply_start(sub);
  switch (sub) {
  case 'I':
    Serial.print("fw=" FIRMWARE_VERSION ";board=" BOARD_NAME ";pp=");
    Serial.print(POLE_PAIRS);
    Serial.print(";imax=");
    number(MAX_CURRENT);
    Serial.print(";isense=");
    number(SENSE_RANGE_A);
    Serial.print(PIN_VBUS >= 0 ? ";vbus=measured" : ";vbus=set");
    Serial.print(PIN_DRIVER_NTC >= 0 ? ";temp=1" : ";temp=0");
    Serial.print(PIN_MOTOR_NTC >= 0 ? ";mtemp=1" : ";mtemp=0");
#if defined(ESP32)
    Serial.print(";id=");
    Serial.print((uint32_t)(ESP.getEfuseMac() >> 32), HEX);
    Serial.print((uint32_t)ESP.getEfuseMac(), HEX);
#endif
    Serial.println();
    break;
  case 'F':
    number(motor.current.q);
    Serial.print(';');
    number(motor.current_sp);
    Serial.print(';');
    number(millis() < velocity_settle_until_ms ? 0.0f : motor.shaft_velocity);
    Serial.print(';');
    number(motor.shaft_angle);
    Serial.println();
    break;
  case 'S':
    number(vbus);
    Serial.print(';');
    number(driver_temp);
    Serial.print(';');
    number(motor_temp);
    Serial.print(';');
    Serial.print((int)motor.motor_status);
    Serial.print(';');
    Serial.print((int)faults);
    Serial.print(';');
    Serial.println((int)motor.enabled);
    break;
  case 'W':
    if (!is_get(value)) {
      float seconds = atof(value);
      watchdog_ms = seconds > 0 ? (uint32_t)(seconds * 1000.0f) : 0;
      last_feed_ms = millis();
    }
    number(watchdog_ms / 1000.0f);
    Serial.println();
    break;
  case 'K':
    last_feed_ms = millis();
    Serial.println(1);
    break;
  case 'O':
    if (!is_get(value)) overspeed_rad_s = max(0.0f, (float)atof(value));
    number(overspeed_rad_s);
    Serial.println();
    break;
  case 'L':
    if (!is_get(value)) {
      float tf = constrain((float)atof(value), 0.002f, 0.15f);
      motor.LPF_angle.Tf = tf;
    }
    number(motor.LPF_angle.Tf);
    Serial.println();
    break;
  case 'C':
    read_slow_sensors();
    faults = check_conditions();
    if (motor.motor_status != FOCMotorStatus::motor_ready) faults |= FAULT_START_UP;
    Serial.println((int)faults);
    break;
  case 'A': {
    motor.disable();
    watchdog_ms = 0;
    motor.sensor_direction = Direction::UNKNOWN;
    motor.zero_electric_angle = NOT_SET;
    SimpleFOCDebug::enable(NULL);
    motor.linkCurrentSense(nullptr);
    int ok = motor.initFOC();
    motor.linkCurrentSense(&current_sense);
    SimpleFOCDebug::enable(&Serial);
    motor.disable();
    if (ok) faults &= ~FAULT_START_UP;
    else faults |= FAULT_START_UP;
    Serial.println(ok ? 1 : 0);
    break;
  }
  default:
    Serial.println("err");
  }
}

void on_motor(char *cmd) { do_motor(cmd); }
void on_bench(char *cmd) { do_bench(cmd); }

void setup() {
  Serial.begin(SERIAL_BAUD);
  SimpleFOCDebug::enable(&Serial);

  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SENSOR_CS);
  sensor.init(&SPI);
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = SUPPLY_VOLTAGE;
  driver.pwm_frequency = 25000;
  driver.init();
  motor.linkDriver(&driver);
  current_sense.linkDriver(&driver);

  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller = MotionControlType::angle;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.voltage_limit = SUPPLY_VOLTAGE / _SQRT3;
  motor.voltage_sensor_align = ALIGN_VOLTAGE;
  motor.current_limit = min(1.5f, MAX_CURRENT);
  motor.velocity_limit = 80.0f;
  motor.LPF_velocity.Tf = VELOCITY_FILTER_TF;
  motor.LPF_angle.Tf = ANGLE_FILTER_TF;
  motor.P_angle.P = POSITION_P_GAIN;
  motor.PID_velocity.P = VELOCITY_P_GAIN;
  motor.PID_velocity.I = VELOCITY_I_GAIN;
  motor.PID_velocity.D = 0.0f;

  motor.PID_current_q.P = 0.05f;
  motor.PID_current_q.I = 10.0f;
  motor.PID_current_d.P = 0.05f;
  motor.PID_current_d.I = 10.0f;
  motor.LPF_current_q.Tf = CURRENT_FILTER_TF;
  motor.LPF_current_d.Tf = CURRENT_FILTER_TF;

  motor.init();
  int cs_ok = current_sense.init();
  Serial.println(cs_ok ? "CS:INIT_OK" : "CS:INIT_FAIL");
  if (cs_ok) {
    motor.linkCurrentSense(&current_sense);
  } else {
    motor.torque_controller = TorqueControlType::voltage;
  }
  motor.sensor_direction = Direction::UNKNOWN;
  if (!motor.initFOC()) faults |= FAULT_START_UP;
  motor.target = motor.shaft_angle;
  motor.disable();
  Serial.printf("BOOT:status=%d faults=%d\n", (int)motor.motor_status, (int)faults);

  command.add('M', on_motor, "motor");
  command.add('B', on_bench, "bench");
  read_slow_sensors();
  last_feed_ms = millis();
}

void loop() {
  motor.loopFOC();
  motor.move();
  safety();
  command.run();
}
