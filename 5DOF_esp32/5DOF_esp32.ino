#include <Arduino.h>
#include <Wire.h>
#include <AccelStepper.h>
#include <ESP32Servo.h>

// ==================== Podstawowe ustawienia ====================
#define BAUD 115200
#define SIMULATION_MODE false
#define CALIBRATION_MODE false

// ======================= Piny silników ======================
#define SERVO_PIN 13
Servo gripperServo;

#define STEP_X 17
#define DIR_X 16
#define STEP_Y 23
#define DIR_Y 19
#define STEP_A 33
#define DIR_A 32
#define STEP_Z 26
#define DIR_Z 25
#define STEP_E 14
#define DIR_E 27

#define LIMIT_X_PIN 36
#define LIMIT_Y_PIN 39
#define LIMIT_Z_PIN 34
#define LIMIT_E_PIN 35

#define SDA_PIN 22
#define SCL_PIN 21

AccelStepper motorX(AccelStepper::DRIVER, STEP_X, DIR_X);
AccelStepper motorY(AccelStepper::DRIVER, STEP_Y, DIR_Y);
AccelStepper motorA(AccelStepper::DRIVER, STEP_A, DIR_A);
AccelStepper motorZ(AccelStepper::DRIVER, STEP_Z, DIR_Z);
AccelStepper motorE(AccelStepper::DRIVER, STEP_E, DIR_E);

// ===================== Konfiguracja enkoderów [E, Z, Y, A, X] ======================
const float START_ANGLES[5] = {90.0, 90.0, 135.0, 135.0, 0.0}; 
const bool ENCODER_INVERT[] = {true, false, false, true, false};
const uint8_t ENCODER_CHANNEL[] = {4, 5, 6, 7, 3};
const float ENCODER_LEVER[] = {2.0, 3.6, 4.5, 4.5, 4.0};
const uint16_t ENCODER_ZPOS[] = {3822, 3982, 2996, 2891, 1800}; //Y:2161 A:3215 -1054- 2528 2780+100;2780-96+93...2161+785, 3215-450...2753, 2840 Y:2926 A:2821
int16_t rotationCount[] = {0, 0, 0, 0, 0};
uint16_t lastRawAngle[] = {0, 0, 0, 0, 0};
const float angleConst = 360.0 / 4096.0;

// ===================== Parametry sterowania ======================
const bool AXIS_INVERT[] = {false, true, true, true, true};
const unsigned long ENCODER_READ_INTERVAL = 15; // Dopasowane do pętli korekty
const unsigned long PYTHON_SEND_INTERVAL = 50;

// ===================== Zmienne współdzielone (z mutex) ======================
SemaphoreHandle_t xMutex;
volatile float currentAngles[5] = {90.0, 90.0, 135.0, 135.0, 0.0};
volatile float targetAngles[5] = {90.0, 90.0, 135.0, 135.0, 0.0};
volatile float targetServoAngle = 0.0; // Stan serwonapędu
volatile float currentServoAngle = 0.0;
volatile bool newTargetAvailable = true;

// ===================== Bufor trajektorii (FIFO) i komunikacyjny ======================
struct TrajectoryPoint {
    float angles[5];
    float servoAngle;
};
QueueHandle_t trajectoryQueue;
const int QUEUE_SIZE = 124; // Bufor trajektorii
#define RX_BUF_SIZE 64 // Bufor komunikacji
char inputBuffer[RX_BUF_SIZE];
uint8_t inputIdx = 0;

// Deklaracje funkcji (prototypy)
void readSerialCommands();
void parsePythonCommand(char* cmd);
void sendPositionToPython();
void readEncoders();
uint16_t getEncoderRawAngle(uint8_t channel); 
void updateRotationCount(int axisIndex, uint16_t currentRaw);
bool isStartPosition();
void calibration(const char* axisNames[]);

// ----------------------------- RDZEŃ 0 -----------------------------------
// ---------------------- KOMUNIKACJA I ENKODERY ---------------------------

void communicationTask(void *parameter) {
    unsigned long lastEncoderRead = 0;
    unsigned long lastPythonSend = 0;
    
    Serial.println("Rdzeń 0: Task komunikacyjny uruchomiony");
    
    while (true) {
        unsigned long now = millis();

        // Odczyt komend z Pythona 
        readSerialCommands();
        
        // Odczyt enkoderów
        if (now - lastEncoderRead >= ENCODER_READ_INTERVAL) {
            lastEncoderRead = now;
            readEncoders();
        }
        
        // Wysyłanie pozycji oraz wolnego miejsca w kolejce FIFO do Pythona
        if (now - lastPythonSend >= PYTHON_SEND_INTERVAL) {
            lastPythonSend = now;
            sendPositionToPython();
            UBaseType_t freeSlots = uxQueueSpacesAvailable(trajectoryQueue);
            Serial.printf("Q:%u\n", (unsigned int)freeSlots);
        }
        
        vTaskDelay(1); // Oddanie czasu WDT
    }
}
  
void readSerialCommands() {
    while (Serial.available() > 0) {
        char c = Serial.read();
        
        // Wykrycie końca linii (koniec ramki)
        if (c == '\n' || c == '\r') {
            if (inputIdx > 0) {
                inputBuffer[inputIdx] = '\0'; // Terminacja ciągu
                parsePythonCommand(inputBuffer);
                inputIdx = 0; // Reset indeksu
            }
        } else {
            // Zabezpieczenie przed przepełnieniem bufora
            if (inputIdx < RX_BUF_SIZE - 1) {
                inputBuffer[inputIdx] = c;
                inputIdx++;
            }
        }
    }
}

byte calculateChecksum(const char* data) {
    byte checksum = 0;
    while (*data) {
        checksum ^= *data++;
    }
    return checksum;
}

void parsePythonCommand(char* cmd) {
    // 1. Weryfikacja sumy kontrolnej
    char* starPtr = strrchr(cmd, '*');
    if (starPtr == NULL) return; // Brak separatora sumy

    *starPtr = '\0'; // Rozdzielenie payloadu od sumy (wpisanie null terminator w miejsce *)
    char* checksumStr = starPtr + 1; // Wskaźnik na tekst sumy kontrolnej

    byte calculatedChecksum = calculateChecksum(cmd);
    byte receivedChecksum = (byte) strtol(checksumStr, NULL, 16);
    
    if (calculatedChecksum != receivedChecksum) {
        Serial.println("Error: Checksum mismatch!"); 
        return; 
    }
    
    // 2. Parsowanie danych (tokenizacja)
    bool validCommand = false;
    float newTargets[5];
    float newServo;
    
    // Pobranie aktualnych celów, aby nie nadpisać niezmienianych osi
    if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
        memcpy(newTargets, (void*)targetAngles, sizeof(newTargets));
        newServo = targetServoAngle;
        xSemaphoreGive(xMutex);
    }
    
    char* token = strtok(cmd, ","); // Pobierz pierwszy token
    
    while (token != NULL) {
        // Format tokena np: "X12.5"
        if (strlen(token) >= 2) {
            char axis = token[0];
            float val = atof(token + 1); // Konwersja od drugiego znaku
            
            switch (axis) {
                case 'X': case 'x':
                    newTargets[4] = val; validCommand = true; break;
                case 'Y': case 'y': // Sprzężenie kinematyczne Y/A
                    newTargets[3] = val; 
                    newTargets[2] = val; 
                    validCommand = true; break;
                case 'Z': case 'z':
                    newTargets[1] = val; validCommand = true; break;
                case 'E': case 'e':
                    newTargets[0] = val; validCommand = true; break;
                case 'S': case 's':
                    newServo = val; validCommand = true; break;
            }
        }
        token = strtok(NULL, ","); // Pobierz kolejny token
    }
    
    // 3. Aktualizacja zmiennych sterujących (Zapis do FIFO)
    if (validCommand) {
        TrajectoryPoint newPoint;
        
        memcpy(newPoint.angles, newTargets, sizeof(newTargets));
        newPoint.servoAngle = newServo;

        if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
            memcpy((void*)targetAngles, newTargets, sizeof(newTargets));
            targetServoAngle = newServo;
            xSemaphoreGive(xMutex);
        }

        // Operacja Push do kolejki FIFO z czasem oczekiwania równym zero (non-blocking)
        if (xQueueSend(trajectoryQueue, &newPoint, 0) != pdPASS) {
            UBaseType_t freeSlots = uxQueueSpacesAvailable(trajectoryQueue);
            Serial.printf("Q:%u\n", (unsigned int)freeSlots);
            Serial.println("OSTRZEŻENIE: Przepełnienie bufora trajektorii (Buffer Overflow)!");
        }
    }
}

void sendPositionToPython() {
    float angles[5];
    float srv;
    
    if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
        memcpy(angles, (void*)currentAngles, sizeof(angles));
        srv = currentServoAngle;
        xSemaphoreGive(xMutex);
    }
    
    char txBuffer[128]; // Statyczny bufor nadawczy
    
    // Formatowanie ramki zgodne z AXIS_MAP: <Xval,Yval,Zval,Eval,Sval,Aval>
    int len = snprintf(txBuffer, sizeof(txBuffer), 
             "<X%.2f,Y%.2f,Z%.2f,E%.2f,S%.2f,A%.2f>",
             angles[4], angles[2], angles[1], angles[0], srv, angles[3]);
             
    if (len > 0) {
        Serial.println(txBuffer);
    }
}

void readEncoders() {
    #if SIMULATION_MODE
        // SYMULACJA - wykorzystywana do programowania części python bez 
        // dostępu do manipulatora (konieczne jest podpięcie do esp) 
        static uint32_t lastUpdate = 0;
        uint32_t now = millis();
        float dt = (now - lastUpdate) / 1000.0;
        
        // Zabezpieczenie przed pierwszym uruchomieniem lub błędem zegara
        if (dt <= 0 || dt > 1.0) {
            lastUpdate = now;
            return;
        }
        lastUpdate = now;

        float tempCurrent[5], tempTarget[5];
        float tempServoCur, tempServoTar;

        // Pobranie danych
        if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
            memcpy(tempCurrent, (void*)currentAngles, sizeof(tempCurrent));
            memcpy(tempTarget, (void*)targetAngles, sizeof(tempTarget));
            
            tempServoCur = currentServoAngle;
            tempServoTar = targetServoAngle;
            
            xSemaphoreGive(xMutex);
        }

        // 2. Symulacja silników krokowych
        float stepperSpeed = 60.0;
        for (int i = 0; i < 5; i++) {
            float diff = tempTarget[i] - tempCurrent[i];
            if (abs(diff) < 0.1) {
                tempCurrent[i] = tempTarget[i];
            } else {
                float step = stepperSpeed * dt;
                if (diff > 0) tempCurrent[i] += min(diff, step);
                else tempCurrent[i] += max(diff, -step);
            }
        }

        // Symulacja Serwa
        float servoSpeed = 240.0;
        float sDiff = tempServoTar - tempServoCur;
        
        if (abs(sDiff) < 0.1) {
            tempServoCur = tempServoTar;
        } else {
            float step = servoSpeed * dt;
            if (sDiff > 0) tempServoCur += min(sDiff, step);
            else tempServoCur += max(sDiff, -step);
        }

        // Zapisanie wyników symulacji
        if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
            memcpy((void*)currentAngles, tempCurrent, sizeof(tempCurrent));
            currentServoAngle = tempServoCur;
            xSemaphoreGive(xMutex);
        }
    #else
        // PRAWDZIWE ENKODERY
        float tempAngles[5];
        
        for (int i = 0; i < 5; i++) {
            uint16_t rawAngle = getEncoderRawAngle(ENCODER_CHANNEL[i]);
            
            if (rawAngle == 0xFFFF) { 
                tempAngles[i] = currentAngles[i]; // Zachowaj ostatnią wartość
                continue; 
            }
            
            updateRotationCount(i, rawAngle);
            
            int32_t totalRawAngle = rawAngle + (rotationCount[i] * 4096);
            int32_t rawDifference = totalRawAngle - ENCODER_ZPOS[i];
            float encoderAngleDifference = (rawDifference / 4096.0) * 360.0;
            
            if (ENCODER_INVERT[i]) {
                encoderAngleDifference = -encoderAngleDifference;
            }
            
            float armAngleDifference = encoderAngleDifference / ENCODER_LEVER[i];
            tempAngles[i] = START_ANGLES[i] + armAngleDifference;
        }
        
        // Aktualizacja chronionej zmiennej
        if (xSemaphoreTake(xMutex, portMAX_DELAY)) {
            memcpy((void*)currentAngles, tempAngles, sizeof(tempAngles));
            xSemaphoreGive(xMutex);
        }
    #endif
}

// ------------------------------ RDZEŃ 1 ----------------------------------
// ------------------------ STEROWANIE SILNIKAMI ---------------------------

void motorControlTask(void *parameter) {
    long targetSteps[5] = {0, 0, 0, 0, 0};
    float localTargetAngles[5] = {START_ANGLES[0], START_ANGLES[1], START_ANGLES[2], START_ANGLES[3], START_ANGLES[4]};
    float localCurrentAngles[5] = {START_ANGLES[0], START_ANGLES[1], START_ANGLES[2], START_ANGLES[3], START_ANGLES[4]};
    float stepsPerDegree[5];
    float localTargetServo = 0.0;
    float localCurrentServo = 0.0;

    // Parametr aproksymacji punktu pośredniego (promień akceptacji węzła)
    const float WAYPOINT_EPSILON = 1.6; // empirycznie 1.6 dla delay_ms=10 oraz step_size_mm=2.0

    // Zmienne stanu dla kompensacji osi X
    const float BACKLASH_X_DEG = 0.0; //1.3
    static float lastTargetX = 0.0;
    static float activeBacklashX = 0.0;
    static bool isFirstRun = true;

    // Uniwersalne nastawy
    const float KP_MAIN = 1.0;
    const float ANGLE_TOLERANCE = 0.05; // dla kroku 0.028125

    // Nastawy slave oś A
    const float KP_SLAVE_TRACKING = 1.0;
    const float KP_SLAVE_SYNC = 0.12;
    const float SYNC_DEADBAND = 0.5;
    const float SYNC_MAX_CORR = 5.0;
    
    unsigned long lastAxisCorrTime[5] = {0, 0, 0, 0, 0};
    const unsigned long CORR_INTERVAL = 20;
    AccelStepper* motors[5] = {&motorE, &motorZ, &motorY, &motorA, &motorX};

    // Konfiguracja kinematyki i profilowanie
    const float STEPS_PER_REV = 200.0;  
    const float MICROSTEPS = 64.0;     
    const float STEPS_PER_MOTOR_REV = STEPS_PER_REV * MICROSTEPS; 
    const long MAX_CORR_STEPS = long(STEPS_PER_MOTOR_REV / 9); 
    float baseSpeed = 2.0 * STEPS_PER_MOTOR_REV;
    float baseAcceleration = baseSpeed / 8.0;
    
    for(int i=0; i<5; i++) {
        motors[i]->setMaxSpeed(baseSpeed * ENCODER_LEVER[i]);
        motors[i]->setAcceleration(baseAcceleration * ENCODER_LEVER[i]);
        stepsPerDegree[i] = (STEPS_PER_MOTOR_REV * ENCODER_LEVER[i]) / 360.0;
    }
    
    // Inicjalizacja zmiennej startowej dla X
    lastTargetX = START_ANGLES[4];

    Serial.println("Rdzeń 1: Task sterowania uruchomiony");
    
    while (true) {
        unsigned long currentMillis = millis();

        // ===== Ewaluacja osiągnięcia punktu pośredniego =====
        bool isWaypointReached = true;
        for (int i = 0; i < 5; i++) {
            if (i == 3) continue; // Pomiń Slave A
            
            float effectiveTarget = localTargetAngles[i];
            if (i == 4) effectiveTarget += activeBacklashX;
            
            if (abs(effectiveTarget - localCurrentAngles[i]) > WAYPOINT_EPSILON) {
                isWaypointReached = false;
                break;
            }
        }

        // ===== Konsumpcja bufora sprzętowego (Pop) =====
        if (isWaypointReached) {
            TrajectoryPoint currentPoint;
            
            // Operacja Pop (non-blocking)
            if (xQueueReceive(trajectoryQueue, &currentPoint, 0) == pdPASS) {
                memcpy(localTargetAngles, currentPoint.angles, sizeof(localTargetAngles));
                localTargetServo = currentPoint.servoAngle;
                
                // Obsługa backlash osi X
                float newX = localTargetAngles[4];
                if (isFirstRun) {
                    lastTargetX = newX;
                    isFirstRun = false;
                }
                if (abs(newX - lastTargetX) > 0.1) { 
                    if (newX > lastTargetX) activeBacklashX = BACKLASH_X_DEG;
                    else if (newX < lastTargetX) activeBacklashX = -BACKLASH_X_DEG;
                    lastTargetX = newX;
                }
            }
        }
        
        // Aktualizacja bieżącej pozycji sprzętowej z ochroną Mutex z zabezpieczeniem Mutex starvation
        static unsigned long lastMutexTime = 0;
        if (currentMillis - lastMutexTime >= 10) {
            if (xSemaphoreTake(xMutex, 0)) {
                memcpy(localCurrentAngles, (void*)currentAngles, sizeof(localCurrentAngles));
                xSemaphoreGive(xMutex);
            }
            lastMutexTime = currentMillis;
        }
        
        // ===== Sterowanie silnikami krokowymi oraz serwomechanizmem =====
        if (abs(localTargetServo - localCurrentServo) > 0.5) {
            gripperServo.write((int)localTargetServo); 
            localCurrentServo = localTargetServo;      
        }

        for (int i = 0; i < 5; i++) {
            if (i == 3) continue; // Pomiń Slave A
            
            if (currentMillis - lastAxisCorrTime[i] < CORR_INTERVAL) {
                continue;
            }

            // Obliczanie odchyłki od celu
            float effectiveTarget = localTargetAngles[i];
            if (i == 4) { // Oś X
                effectiveTarget += activeBacklashX;
            }
            float error = effectiveTarget - localCurrentAngles[i];

            // =============== Regulator P ===============
            if (abs(error) > ANGLE_TOLERANCE) {
                
                long stepsCorr = (long)(error * KP_MAIN * stepsPerDegree[i]);
                stepsCorr = constrain(stepsCorr, -MAX_CORR_STEPS, MAX_CORR_STEPS);
                if (AXIS_INVERT[i]) stepsCorr = -stepsCorr;

                motors[i]->moveTo(motors[i]->currentPosition() + stepsCorr);
                
                // --- LOGIKA MASTER-SLAVE DLA OSI A ---
                if (i == 2) {
                //if (false) {
                    float errorA = localTargetAngles[2] - localCurrentAngles[3];
                    float syncDeviation = localCurrentAngles[2] - localCurrentAngles[3];
                    
                    float syncCorr = 0.0;

                    // Strefa nieczułości
                    if (abs(syncDeviation) > SYNC_DEADBAND) {
                        float effectiveError = (syncDeviation > SYNC_DEADBAND) ? 
                                               (syncDeviation - SYNC_DEADBAND) : 
                                               (syncDeviation + SYNC_DEADBAND);
                        syncCorr = effectiveError * KP_SLAVE_SYNC;
                        syncCorr = constrain(syncCorr, -SYNC_MAX_CORR, SYNC_MAX_CORR);
                    }
                    
                    // Całkowity sygnał sterujący dla Slave
                    float totalCorrA = errorA * KP_SLAVE_TRACKING + syncCorr;
                    long stepsCorrA = (long)(totalCorrA * stepsPerDegree[3]);
                    stepsCorrA = constrain(stepsCorrA, -MAX_CORR_STEPS, MAX_CORR_STEPS);
                    if (AXIS_INVERT[3]) stepsCorrA = -stepsCorrA;

                    motors[3]->moveTo(motors[3]->currentPosition() + stepsCorrA);
                }
                
                lastAxisCorrTime[i] = currentMillis;
            }
        }
        
        // Wykonanie kroków - MUSI BYĆ JAK NAJCZĘŚCIEJ
        for(int i=0; i<5; i++) {
            motors[i]->run();
        }
        
        yield(); // oddanie WDT
    }
}

// ---------------------------- SETUP I LOOP -------------------------------

void setup() {
    Serial.begin(BAUD);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);
    Wire.setTimeOut(50);
    
    // Konfiguracja pinów
    pinMode(STEP_X, OUTPUT);
    pinMode(DIR_X, OUTPUT);
    pinMode(STEP_Y, OUTPUT);
    pinMode(DIR_Y, OUTPUT);
    pinMode(STEP_A, OUTPUT);
    pinMode(DIR_A, OUTPUT);
    pinMode(STEP_Z, OUTPUT);
    pinMode(DIR_Z, OUTPUT);
    pinMode(STEP_E, OUTPUT);
    pinMode(DIR_E, OUTPUT);
    
    pinMode(LIMIT_X_PIN, INPUT_PULLUP);
    pinMode(LIMIT_Y_PIN, INPUT_PULLUP);
    pinMode(LIMIT_Z_PIN, INPUT_PULLUP);
    pinMode(LIMIT_E_PIN, INPUT_PULLUP);
    
    delay(500);
    
    Serial.println("=== ESP32 Dual-Core Robot Control ===");
    
    // Utworzenie mutexu
    xMutex = xSemaphoreCreateMutex();
    if (xMutex == NULL) {
        Serial.println("BŁĄD: Nie można utworzyć mutexu!");
        while(1);
    }

    // Inicjalizacja buforu FIFO
    trajectoryQueue = xQueueCreate(QUEUE_SIZE, sizeof(TrajectoryPoint));
    if (trajectoryQueue == NULL) {
        Serial.println("BŁĄD KRYTYCZNY: Nie alokowano pamięci dla trajectoryQueue!");
        while(1);
    }

    // Kalibracja enkoderów
    const char* axisNames[] = {"E", "Z", "Y", "A", "X"};  
    if(CALIBRATION_MODE){
        Serial.println("Kalibracja enkoderów...");
        calibration(axisNames);
    }

    // === funkcja weryfikująca pozycję startową ===
    if (!isStartPosition()) {
        Serial.println("BŁĄD KRYTYCZNY: Robot nie jest w pozycji startowej (krańcówki nienaciśnięte)!");
        while(!isStartPosition()) vTaskDelay(1000);
    }


    for(int i = 0; i < 5; i++) {
        Serial.printf("Enkoder %s: Ustawiona stała RAW=%d (start=%.1f°)\n", 
                      axisNames[i], ENCODER_ZPOS[i], START_ANGLES[i]);
        
        lastRawAngle[i] = ENCODER_ZPOS[i];
        rotationCount[i] = 0;
        currentAngles[i] = START_ANGLES[i];
        targetAngles[i] = START_ANGLES[i];
        vTaskDelay(100);
    }
    
    // Inicjalizacja serwo
    gripperServo.attach(SERVO_PIN); 
    gripperServo.write(0);

    // Uruchomienie tasków na osobnych rdzeniach
    Serial.println("Uruchamianie tasków...");
    
    // wątek na rdzeniu 0
    xTaskCreatePinnedToCore(
        communicationTask,  // Funkcja
        "Communication",    // Nazwa
        10000,              // Stack size (bajty)
        NULL,               // Parametr
        1,                  // Priorytet
        NULL,               // Handle
        0                   // Rdzeń 0
    );
    
    
    // wątek na rdzeniu 1
    xTaskCreatePinnedToCore(
        motorControlTask,
        "MotorControl",
        10000,
        NULL,
        2, 
        NULL,
        1
    );
    
    Serial.println("System uruchomiony!");
}

bool isStartPosition() {
    bool allLimitsPressed = true;
    /*if (digitalRead(LIMIT_Y_PIN) != LOW) {  
        Serial.println("Limit Y nieaktywny!");
        allLimitsPressed = false;
    }*/
    if (digitalRead(LIMIT_Z_PIN) != LOW) {
        Serial.println("Limit Z nieaktywny!");
        allLimitsPressed = false;
    }
    if (digitalRead(LIMIT_E_PIN) != LOW) {
        Serial.println("Limit E nieaktywny!");
        allLimitsPressed = false;
    }
    
    if (allLimitsPressed) {
        Serial.println("Pomyślna weryfikacja pozycji bazowej");
    }
    
    return allLimitsPressed;
}

void calibrateX() {
    Serial.println(F("\nRozpoczynanie sekwencji bazowania osi X"));
    
    motorX.setMaxSpeed(400);
    motorX.setAcceleration(500);

    // 1. Lewy ogranicznik
    Serial.println(F("Szukanie lewej krancowki: "));
    motorX.setSpeed(-200); 
    
    while (digitalRead(LIMIT_X_PIN) == HIGH) { 
        motorX.runSpeed();
        vTaskDelay(1); 
    }
    motorX.stop();
    vTaskDelay(500); 
    
    uint16_t rawMin = getEncoderRawAngle(ENCODER_CHANNEL[4]); 
    Serial.printf("MIN RAW: %d\n", rawMin);

    // Bezpieczny odjazd
    motorX.move(300);
    while (motorX.distanceToGo() != 0) {
        motorX.run();
        vTaskDelay(1);
    }

    // 2. Prawy ogranicznik
    Serial.println(F("Szukanie prawej krancowki: "));
    motorX.setSpeed(200); 
    
    while (digitalRead(LIMIT_X_PIN) == HIGH) {
        motorX.runSpeed();
        vTaskDelay(1);
    }
    motorX.stop();
    vTaskDelay(500);
    
    uint16_t rawMax = getEncoderRawAngle(ENCODER_CHANNEL[4]);
    Serial.printf("MAX RAW: %d\n", rawMax);

    // 3. Obliczenie środka z uwzględnieniem przejścia przez zero
    long virtualMax = rawMax;

    if (virtualMax < rawMin) {
        virtualMax += 4096; // Korekta obrotu
    }

    long centerRaw = (long(rawMin) + virtualMax) / 2;

    // Normalizacja do zakresu 12-bit
    if (centerRaw >= 4096) {
        centerRaw -= 4096;
    }
    
    Serial.printf("[WYNIK] Obliczony XOffset: %ld\n", centerRaw);
}

void calibration(const char* axisNames[]) {
    unsigned long lastPrint = 0;

    Serial.println(F("Wyslij 'x' aby uruchomic bazowanie osi X."));
    Serial.println(F("Wyslij 'y'/'h' (os Y) lub 'a'/'z' (os A) aby wykonac ruch o 20 krokow."));

    // Konfiguracja profilu kinematycznego dla ruchu recznego
    motorY.setMaxSpeed(400);
    motorY.setAcceleration(500);
    motorA.setMaxSpeed(400);
    motorA.setAcceleration(500);

    // Statyczny bufor dla logów - wystarczający na 5 osi
    char logBuffer[128]; 

    while (true) { 
        if (Serial.available() > 0) {
            char cmd = Serial.read();
            if (cmd == 'x' || cmd == 'X') {
                calibrateX();
            } else if (cmd == 'y') {
                motorY.move(20);
            } else if (cmd == 'h') {
                motorY.move(-20);
            } else if (cmd == 'a') {
                motorA.move(20);
            } else if (cmd == 'z') {
                motorA.move(-20);
            }
        }

        // Realizacja obliczonych trajektorii (nieblokujace)
        motorY.run();
        motorA.run();

        if (millis() - lastPrint >= 500) {
            lastPrint = millis();

            // Wyczyszczenie bufora i przygotowanie wskaźnika przesunięcia
            int offset = 0;
            logBuffer[0] = '\0';

            for (int i = 0; i < 5; i++) {
                uint16_t rawAngle = getEncoderRawAngle(ENCODER_CHANNEL[i]); 

                // Bezpieczne dopisywanie do bufora (append)
                if (rawAngle != 0xFFFF) {
                    offset += snprintf(logBuffer + offset, sizeof(logBuffer) - offset, 
                                       "%s:%d ", axisNames[i], rawAngle);
                } else {
                    offset += snprintf(logBuffer + offset, sizeof(logBuffer) - offset, 
                                       "%s:ERROR ", axisNames[i]);
                }

                // Zabezpieczenie przed wyjściem poza bufor
                if (offset >= sizeof(logBuffer)) break; 
            }
            Serial.println(logBuffer);
        }
        
        yield(); // Oddanie sterowania do RTOS bez blokowania generatora krokow
    }
}

void loop() { // Wszystko dzieje się w taskach
 // Zostawiamy puste
} 

// ------------------------ FUNKCJE ENKODERÓW ------------------------------

bool selectI2CChannel(uint8_t channel) {
    Wire.beginTransmission(0x70);
    Wire.write(1 << channel);
    return (Wire.endTransmission() == 0);
}

bool isAS5600Available() {
    Wire.beginTransmission(0x36);
    return (Wire.endTransmission(true) == 0);
}

bool readAS5600Raw(uint16_t &angle) {
    Wire.beginTransmission(0x36);
    Wire.write(0x0C);
    if (Wire.endTransmission(false) != 0) return false;

    Wire.requestFrom(0x36, 2);
    if (Wire.available() != 2) return false;

    uint8_t high = Wire.read();
    uint8_t low = Wire.read();
    angle = ((high << 8) | low) & 0x0FFF;
    return true;
}

uint16_t getEncoderRawAngle(uint8_t channel) {
    if (!selectI2CChannel(channel)) {
        Serial.print(F("Error: Failed to select I2C Mux ch: "));
        Serial.println(channel);
        return 0xFFFF;
    }
    
    if (!isAS5600Available()) {
        Serial.print(F("Error: AS5600 sensor not found ch: "));
        Serial.println(channel);
        return 0xFFFF;
    }
    
    uint16_t angle;
    if (!readAS5600Raw(angle)) {
        Serial.print(F("Error: Failed to read data on ch: "));
        Serial.println(channel);
        return 0xFFFF;
    }
    
    return angle;
}

void updateRotationCount(int axisIndex, uint16_t currentRaw) {
    uint16_t lastRaw = lastRawAngle[axisIndex];
    
    if (lastRaw > 3000 && currentRaw < 1000) {
        rotationCount[axisIndex]++;
    }
    else if (lastRaw < 1000 && currentRaw > 3000) {
        rotationCount[axisIndex]--;
    }
    
    lastRawAngle[axisIndex] = currentRaw;
}