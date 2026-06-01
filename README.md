#include <SimpleFOC.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

// ==========================================
// 1. 하드웨어 및 센서 정의
// ==========================================
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x29, &Wire);

BLDCDriver3PWM driverYaw (PA8,  PA9,  PA10, PC9);
BLDCDriver3PWM driverTilt(PA0,  PA1,  PB10, PC8);
BLDCDriver3PWM driverRoll(PB4,  PB5,  PB0,  PC6);

SPIClass spi(PC12, PC11, PC10);
MagneticSensorSPI encoderYaw (PC0, 14, 0x3FFF);
MagneticSensorSPI encoderTilt(PC1, 14, 0x3FFF);
MagneticSensorSPI encoderRoll(PA4, 14, 0x3FFF);

BLDCMotor motorYaw (7);
BLDCMotor motorTilt(7);
BLDCMotor motorRoll(7);

// ==========================================
// 2. 제어 파라미터 설정
// ==========================================
float filter_coefficient = 0.25;      
const float GIMBAL_DEADBAND = 0.00174f; 

float filtered_tilt = 0.0;
float filtered_roll = 0.0;

// 자동 수평 영점(기준점) 저장용 변수
float target_yaw_rad = 0.0;
float target_roll_rad = 0.0;
float target_pitch_rad = 0.0;
bool is_system_ready = false;

// ==========================================
// 3. 모터 초기화 함수
// ==========================================
void initGimbalMotor(BLDCMotor& motor, BLDCDriver3PWM& driver, MagneticSensorSPI& encoder, float p_gain, Direction dir, float volt_limit) {
  motor.linkSensor(&encoder);
  
  driver.voltage_power_supply = 11.1; 
  driver.init();
  motor.linkDriver(&driver);
  
  motor.useMonitoring(Serial); 
  motor.sensor_direction = dir; 
  
  motor.controller = MotionControlType::angle; 
  motor.voltage_limit = volt_limit;               
  motor.velocity_limit = 20.0; 
  
  motor.P_angle.P = p_gain;  
  
  motor.init();
  motor.initFOC(); 
}

// ==========================================
// 4. 시스템 셋업
// ==========================================
void setup() {
  delay(1000); 
  Serial.begin(115200);
  
  // 독립 구동 타임아웃
  uint32_t serial_timeout = millis();
  while(!Serial && (millis() - serial_timeout < 2000)); 
  
  Serial.println("==========================================");
  Serial.println("★ HIGH-PRECISION GIMBAL FIRMWARE START ★");
  Serial.println("==========================================");
  
  Wire.setSCL(PB8); 
  Wire.setSDA(PB9); 
  Wire.begin();
  
  if(!bno.begin()) {
    Serial.println("[CRITICAL ERROR] BNO055 IMU NOT FOUND!");
    while(1); 
  }
  bno.setExtCrystalUse(true);

  // ------------------------------------------
  // [정밀 교정 단계] 완벽한 정밀도를 위해 완벽 교정(3, 3)을 강제합니다.
  // ------------------------------------------
  uint8_t system_cal = 0, gyro_cal = 0, accel_cal = 0, mag_cal = 0;
  
  Serial.println("\n[IMU 캘리브레이션 시작] 센서 정밀 교정을 진행합니다.");
  Serial.println("1. 자이로 교정: 짐벌을 바닥에 '완전히 가만히' 두세요.");
  Serial.println("2. 가속도 교정: 프레임을 천천히 90도로 꺾은 후 '움직이지 말고 3초간 정지' 하세요. (여러 방향 반복)");
  Serial.println("------------------------------------------");

  while (gyro_cal < 3 || accel_cal < 3) { // 조건 완화 없이 빽빽하게 3, 3 체크
    bno.getCalibration(&system_cal, &gyro_cal, &accel_cal, &mag_cal);
    
    Serial.print("교정 상태 -> [자이로: "); Serial.print(gyro_cal); // 3이 되어야 함
    Serial.print("/3]  [가속도: "); Serial.print(accel_cal); // 3이 되어야 함
    Serial.print("/3]  [지자기: "); Serial.print(mag_cal);
    Serial.println("/3]");
    
    delay(500);
  }
  
  Serial.println("\n[SUCCESS] IMU 정밀 교정 완벽 완료 (Gyro:3, Accel:3)");
  Serial.println("★ 지금부터 3초간 카메라를 '완벽한 물리적 수평 상태'로 유지해 주세요! ★");
  delay(3000); 

  // 완벽 교정된 센서 정보로부터 '현재 수평 상태'를 정밀 영점(0도)으로 캡처
  imu::Vector<3> euler_init = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
  target_yaw_rad   = euler_init.x() * (PI / 180.0f);
  target_roll_rad  = euler_init.y() * (PI / 180.0f);
  target_pitch_rad = euler_init.z() * (PI / 180.0f);
  is_system_ready = true;
  
  Serial.println("[SUCCESS] 수평 영점 정밀 저장 완료. 모터 스캔을 시작합니다.");
  delay(500);

  // SPI 및 엔코더 초기화
  spi.begin();
  encoderYaw.init(&spi);
  encoderTilt.init(&spi);
  encoderRoll.init(&spi);
  
  // 부하가 없고 무게중심이 완벽한 하드웨어 맞춤형 P게인 & 안전 전압 설정
  initGimbalMotor(motorYaw,  driverYaw,  encoderYaw,  8.0,  Direction::UNKNOWN, 4.0); 
  initGimbalMotor(motorTilt, driverTilt, encoderTilt, 4.0,  Direction::UNKNOWN, 4.0); 
  initGimbalMotor(motorRoll, driverRoll, encoderRoll, 1.0,  Direction::UNKNOWN, 3.5); 
  
  Serial.println("=== SYSTEM ONLINE: GIMBAL READY ===");
}

// ==========================================
// 5. 메인 제어 루프
// ==========================================
void loop() {
  motorYaw.loopFOC();
  motorTilt.loopFOC();
  motorRoll.loopFOC();

  if (!is_system_ready) return;

  static uint32_t last_control_time = 0;
  if (micros() - last_control_time >= 5000) { 
    last_control_time = micros();

    imu::Vector<3> euler = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
    
    float current_yaw_rad   = euler.x() * (PI / 180.0f);
    float current_roll_rad  = euler.y() * (PI / 180.0f);
    float current_pitch_rad = euler.z() * (PI / 180.0f);

    // 하드코딩 없이 셋업에서 정밀 캡처한 기준점과의 오차만 계산
    float delta_yaw   = current_yaw_rad   - target_yaw_rad;
    float delta_pitch = current_pitch_rad - target_pitch_rad;
    float delta_roll  = current_roll_rad  - target_roll_rad;

    // 각도 주기 제어 (-PI ~ +PI Wrapping)
    if (delta_yaw > PI)   delta_yaw -= 2 * PI;
    if (delta_yaw < -PI)  delta_yaw += 2 * PI;
    if (delta_pitch > PI)  delta_pitch -= 2 * PI;
    if (delta_pitch < -PI) delta_pitch += 2 * PI;
    if (delta_roll > PI)   delta_roll -= 2 * PI;
    if (delta_roll < -PI)  delta_roll += 2 * PI;

    // 미세 떨림 방지 데드밴드
    if (abs(delta_yaw) < GIMBAL_DEADBAND)   delta_yaw = 0;
    if (abs(delta_pitch) < GIMBAL_DEADBAND) delta_pitch = 0;
    if (abs(delta_roll) < GIMBAL_DEADBAND)  delta_roll = 0;

    // 로우패스 필터 적용
    filtered_tilt = filtered_tilt + filter_coefficient * (delta_pitch - filtered_tilt);
    filtered_roll = filtered_roll + filter_coefficient * (delta_roll - filtered_roll);

    // 외란 상쇄를 위한 역방향 제어 명령 생성
    float target_yaw_cmd  = -delta_yaw;     
    float target_tilt_cmd = -filtered_tilt; 
    float target_roll_cmd = -filtered_roll; 

    // 모터 구동
    motorYaw.move(target_yaw_cmd);
    motorTilt.move(target_tilt_cmd);
    motorRoll.move(target_roll_cmd);
  }
}
