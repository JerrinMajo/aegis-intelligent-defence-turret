
#include <Servo.h>

Servo panServo;
Servo tiltServo;

const int PAN_PIN = 9;
const int TILT_PIN = 10;

int panAngle = 90;
int tiltAngle = 90;

const int MIN_ANGLE = 20;
const int MAX_ANGLE = 160;

String inputString = "";

void setup() {
    Serial.begin(9600);

    panServo.attach(PAN_PIN);
    tiltServo.attach(TILT_PIN);

    panServo.write(panAngle);
    tiltServo.write(tiltAngle);

    inputString.reserve(32);
}

void updateServos(String command) {
    int panValue = -1;
    int tiltValue = -1;

    int panIndex = command.indexOf('P');
    int tiltIndex = command.indexOf('T');

    if (panIndex != -1) {
        int endIndex = command.indexOf(',', panIndex);
        if (endIndex == -1) endIndex = command.length();

        panValue = command.substring(panIndex + 1, endIndex).toInt();
    }

    if (tiltIndex != -1) {
        tiltValue = command.substring(tiltIndex + 1).toInt();
    }

    if (panValue >= 0) {
        panAngle = constrain(panValue, MIN_ANGLE, MAX_ANGLE);
        panServo.write(panAngle);
    }

    if (tiltValue >= 0) {
        tiltAngle = constrain(tiltValue, MIN_ANGLE, MAX_ANGLE);
        tiltServo.write(tiltAngle);
    }

    Serial.print("P");
    Serial.print(panAngle);
    Serial.print(",T");
    Serial.println(tiltAngle);
}

void loop() {
    while (Serial.available()) {
        char incoming = Serial.read();

        if (incoming == '\n') {
            inputString.trim();

            if (inputString.length() > 0) {
                updateServos(inputString);
            }

            inputString = "";
        } else if (incoming != '\r') {
            inputString += incoming;
        }
    }
}
