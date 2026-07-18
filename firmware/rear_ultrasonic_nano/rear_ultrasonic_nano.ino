/*
  SN15 rear ultrasonic bridge firmware.

  Serial output order, in meters:
    left,back_left,middle_back,back_right,right

  Pin map:
    left        trig D3   echo D2
    back_left   trig D4   echo D5
    middle_back trig D6   echo D7
    back_right  trig D8   echo D9
    right       trig D11  echo D12
*/

struct UltrasonicSensor {
  const char *name;
  uint8_t trigger_pin;
  uint8_t echo_pin;
};

const UltrasonicSensor SENSORS[] = {
  {"left", 3, 2},
  {"back_left", 4, 5},
  {"middle_back", 6, 7},
  {"back_right", 8, 9},
  {"right", 11, 12},
};

const unsigned long ECHO_TIMEOUT_US = 23500UL;
const float MAX_RANGE_M = 4.0F;
const unsigned int INTER_SENSOR_DELAY_MS = 35;
const unsigned int PUBLISH_DELAY_MS = 20;

float readRangeMeters(const UltrasonicSensor &sensor) {
  digitalWrite(sensor.trigger_pin, LOW);
  delayMicroseconds(2);
  digitalWrite(sensor.trigger_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(sensor.trigger_pin, LOW);

  const unsigned long duration_us = pulseIn(sensor.echo_pin, HIGH, ECHO_TIMEOUT_US);
  if (duration_us == 0UL) {
    return MAX_RANGE_M;
  }

  const float distance_m = (static_cast<float>(duration_us) * 0.000343F) / 2.0F;
  if (distance_m < 0.0F) {
    return 0.0F;
  }
  if (distance_m > MAX_RANGE_M) {
    return MAX_RANGE_M;
  }
  return distance_m;
}

void setup() {
  Serial.begin(115200);
  for (const UltrasonicSensor &sensor : SENSORS) {
    pinMode(sensor.trigger_pin, OUTPUT);
    pinMode(sensor.echo_pin, INPUT);
    digitalWrite(sensor.trigger_pin, LOW);
  }
}

void loop() {
  for (size_t index = 0; index < sizeof(SENSORS) / sizeof(SENSORS[0]); ++index) {
    const float distance_m = readRangeMeters(SENSORS[index]);
    Serial.print(distance_m, 2);
    if (index + 1 < sizeof(SENSORS) / sizeof(SENSORS[0])) {
      Serial.print(',');
    }
    delay(INTER_SENSOR_DELAY_MS);
  }
  Serial.println();
  delay(PUBLISH_DELAY_MS);
}
