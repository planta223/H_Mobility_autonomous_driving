// =============================================================
// steering_center_check.ino
//   직진 중립 가변저항 값(C) 실측 전용 스케치.
//
//   driving.ino 의 조향 제어 루프를 그대로 복제하되,
//     - 구동 모터는 절대 돌리지 않는다 (밀기 테스트 중 차가 스스로 움직이면 위험)
//     - 시리얼로 조향 단수를 명령하고, 그 자리를 계속 '잡아준다'
//     - A2 raw 값 / 매핑된 단수 / 목표 단수를 계속 출력한다
//
//   check_variable_resistor.ino 는 조향을 구동하지 않아서, 손을 떼면 링키지가
//   풀리는 차량에서는 밀기 테스트를 할 수 없다. 이 스케치는 그 문제를 해결한다.
//
//   [사용법]
//     1) 업로드 후 시리얼 115200 으로 연결
//     2) "s0\n" 을 보내면 펌웨어가 생각하는 직진(mapped==0)으로 조향을 잡는다
//     3) 차를 2~3 m 밀어보고 쏠리면 "s1" / "s-1" 로 미세 조정하며 반복
//     4) 실제로 직진하는 자리에서 출력되는 adc 값이 곧 C 다
//
//   [출력 형식]  adc=547 mapped=0 target=0
// =============================================================

// ---- driving.ino 와 반드시 동일해야 하는 상수들 ----
const int STEERING_1 = 2;
const int STEERING_2 = 3;
const int POT = A2;

// 구동 모터 핀: 이 스케치에서는 LOW 로만 고정한다 (절대 구동 금지)
const int FORWARD_RIGHT_1 = 4;
const int FORWARD_RIGHT_2 = 5;
const int FORWARD_LEFT_1 = 7;
const int FORWARD_LEFT_2 = 6;

const int STEERING_SPEED = 128;

// 확정 실측값 (2026-08-13 재실측)
const int resistance_most_left = 628;
const int resistance_most_right = 466;

const int MAX_STEERING_STEP = 7;

const unsigned int MAX_INPUT = 15;
const unsigned int COMMAND_INTERVAL = 50;   // driving.ino 와 동일
const unsigned int PRINT_INTERVAL = 100;    // 출력 주기 10 Hz

int angle = 0, resistance = 0, mapped_resistance = 0;
unsigned long lastCommandTime = 0;
unsigned long lastPrintTime = 0;

void steerRight() {
    analogWrite(STEERING_1, STEERING_SPEED);
    analogWrite(STEERING_2, LOW);
}

void steerLeft() {
    analogWrite(STEERING_1, LOW);
    analogWrite(STEERING_2, STEERING_SPEED);
}

void maintainSteering() {
    analogWrite(STEERING_1, LOW);
    analogWrite(STEERING_2, LOW);
}

// 구동 모터를 확실히 정지 상태로 묶어둔다
void forceMotorsOff() {
    digitalWrite(FORWARD_RIGHT_1, LOW);
    digitalWrite(FORWARD_RIGHT_2, LOW);
    digitalWrite(FORWARD_LEFT_1, LOW);
    digitalWrite(FORWARD_LEFT_2, LOW);
}

void processData(const char *data) {
    // "s<정수>" 형식만 처리한다. 예: s0, s-3, s7
    int sIndex = -1;
    for (int i = 0; data[i] != '\0'; i++) {
        if (data[i] == 's') { sIndex = i; break; }
    }
    if (sIndex == -1) return;

    int newAngle = atoi(data + sIndex + 1);
    if (newAngle > MAX_STEERING_STEP) newAngle = MAX_STEERING_STEP;
    else if (newAngle < -MAX_STEERING_STEP) newAngle = -MAX_STEERING_STEP;
    angle = newAngle;
}

void processIncomingByte(const byte inByte) {
    static char input_line[MAX_INPUT];
    static unsigned int input_pos = 0;

    switch (inByte) {
        case '\n':
            input_line[input_pos] = 0;
            processData(input_line);
            input_pos = 0;
            break;
        case '\r':
            break;
        default:
            if (input_pos < (MAX_INPUT - 1)) {
                input_line[input_pos++] = inByte;
            }
            break;
    }
}

void setup() {
    Serial.begin(115200);

    pinMode(POT, INPUT);
    pinMode(STEERING_1, OUTPUT);
    pinMode(STEERING_2, OUTPUT);
    pinMode(FORWARD_RIGHT_1, OUTPUT);
    pinMode(FORWARD_RIGHT_2, OUTPUT);
    pinMode(FORWARD_LEFT_1, OUTPUT);
    pinMode(FORWARD_LEFT_2, OUTPUT);

    forceMotorsOff();
    maintainSteering();
}

void loop() {
    unsigned long currentTime = millis();

    while (Serial.available() > 0) {
        processIncomingByte(Serial.read());
    }

    // 구동 모터는 매 루프 강제로 꺼둔다
    forceMotorsOff();

    if (currentTime - lastCommandTime >= COMMAND_INTERVAL) {
        resistance = analogRead(POT);
        mapped_resistance = map(resistance, resistance_most_left, resistance_most_right,
                                -MAX_STEERING_STEP, MAX_STEERING_STEP + 1);

        // driving.ino 와 동일한 판정
        if (mapped_resistance == angle) {
            maintainSteering();
        } else if (mapped_resistance > angle) {
            steerLeft();
        } else {
            steerRight();
        }

        lastCommandTime = currentTime;
    }

    if (currentTime - lastPrintTime >= PRINT_INTERVAL) {
        Serial.print("adc=");
        Serial.print(resistance);
        Serial.print(" mapped=");
        Serial.print(mapped_resistance);
        Serial.print(" target=");
        Serial.println(angle);
        lastPrintTime = currentTime;
    }
}
