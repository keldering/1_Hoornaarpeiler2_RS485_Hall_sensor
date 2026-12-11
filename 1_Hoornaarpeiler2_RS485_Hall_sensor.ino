#include <NimBLEDevice.h>
#include <AccelStepper.h>

// --- Hardware Pinnen ---
#define STEP_PIN D0
#define DIR_PIN  D1
#define HOME_PIN D2
#define MODE_PIN D3  // LOW = Handmatig (Hardware), HIGH = Auto (Hardware)
#define ENCODER_CLK D4
#define ENCODER_DT  D5

// --- RS-485 HardwareSerial Pinnen ---
#define RS485_RX_PIN D6  // Pas deze pinnen aan naar vrije GPIO's op je XIAO
#define RS485_TX_PIN D7  

// --- Motor & Encoder Instellingen ---
const long STEPS_PER_REV = 1600; // DM542 (1/8 microstepping)
const int MULTIPLIER = 10;       // Stappen per klik van de encoder
const int SERIAL_STEPS = 20;     // Stappen per pijlklik op het toetsenbord

// --- Doelapparaat ---
const char* TARGET_MAC = "AA:BB:CC:DD:EE:FF"; 

// --- Globale Status Variabelen ---
AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
bool zwenkRechtsom = true;
int lastClkState;
bool isAutoMode = true; 

// Volatile variabelen om data veilig over te dragen vanuit de BLE background-thread
volatile bool targetFoundFlag = false;
volatile int latestRssi = 0;
volatile long latestStepPosition = 0;

// BLE Callback: Aangepast naar de nieuwe NimBLE 2.x standaard
class MyCallbacks: public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
        if (advertisedDevice->getAddress().toString() == TARGET_MAC) {
            latestRssi = advertisedDevice->getRSSI();
            latestStepPosition = stepper.currentPosition();
            targetFoundFlag = true; 
        }
    }
};

// Geoptimaliseerde Homing-routine met Hysteresis-compensatie
void doHoming() {
    Serial1.println("Homing starten: Zoeken naar het Noorden...");
    
    // STAP 1: Grof zoeken naar de magneet (tegen de klok in / richting sensor)
    stepper.setMaxSpeed(400);
    stepper.setSpeed(-250); 
    while (digitalRead(HOME_PIN) == HIGH) {
        stepper.runSpeed();
    }
    stepper.stop();
    delay(200); // Rustmoment voor de mast

    // STAP 2: Vrijmaken (Stukje met de klok mee terugdraaien om uit de sensor te lopen)
    // 40 stappen is bij 1/8 microstepping ongeveer 9 graden.
    stepper.setCurrentPosition(0);
    stepper.moveTo(40); 
    while (stepper.distanceToGo() != 0) {
        stepper.run();
    }
    delay(200);

    // STAP 3: Fijnregeling (Heel langzaam terugdraaien naar de sensor toe)
    // Dit elimineert de mechanische traagheid en de magnetische hysteresis.
    stepper.setSpeed(-25); // Zeer lage constante snelheid
    while (digitalRead(HOME_PIN) == HIGH) {
        stepper.runSpeed();
    }
    stepper.stop();
    
    // STAP 4: Absolute nulpunt vastleggen
    stepper.setCurrentPosition(0);
    
    // Zet de motorspecificaties weer terug naar de normale werkwaarden
    stepper.setMaxSpeed(800); 
    stepper.setAcceleration(500);
    Serial1.println("Homing gereed. Mast exact op 0 graden (Noord).");
}

void handleSerialInput() {
    // Luister naar Serial1 (RS-485) in plaats van de USB-poort
    if (Serial1.available() > 0) {
        char c = Serial1.read();
        
        if (c == 27) { // ANSI Escape sequence
            if (Serial1.read() == '[') {
                char arrow = Serial1.read();
                switch (arrow) {
                    case 'A': // Pijl-Omhoog
                        isAutoMode = false;
                        Serial1.println("Modus: HANDMATIG");
                        stepper.moveTo(stepper.currentPosition()); 
                        break;
                    case 'B': // Pijl-Omlaag
                        isAutoMode = true;
                        Serial1.println("Modus: AUTOMATISCH");
                        stepper.moveTo(zwenkRechtsom ? STEPS_PER_REV : 0);
                        break;
                    case 'C': // Pijl-Rechts
                        if (!isAutoMode) {
                            stepper.moveTo(stepper.targetPosition() + SERIAL_STEPS);
                        }
                        break;
                    case 'D': // Pijl-Links
                        if (!isAutoMode) {
                            stepper.moveTo(stepper.targetPosition() - SERIAL_STEPS);
                        }
                        break;
                }
            }
        }
    }
}

void setup() {
    // Native USB-poort initialiseren (voor eventuele lokale debug via laptop)
    Serial.begin(115200);
    
    // RS-485 poort initialiseren op Serial1
    Serial1.begin(115200, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
    
    pinMode(HOME_PIN, INPUT_PULLUP);
    pinMode(MODE_PIN, INPUT_PULLUP);
    pinMode(ENCODER_CLK, INPUT_PULLUP);
    pinMode(ENCODER_DT, INPUT_PULLUP);

    // 1. Richt antenne nauwkeurig naar het Noorden via RS-485 feedback
    doHoming();

    // 2. Start de NimBLE scanner (Nieuwe 2.x functies)
    NimBLEDevice::init("");
    NimBLEScan* pNimBLEScan = NimBLEDevice::getScan();
    pNimBLEScan->setScanCallbacks(new MyCallbacks(), true); 
    pNimBLEScan->setActiveScan(false); 
    pNimBLEScan->setInterval(99);
    pNimBLEScan->setWindow(99);
    pNimBLEScan->start(0, false); 

    lastClkState = digitalRead(ENCODER_CLK);

    // Eerste doel voor automatische modus
    stepper.moveTo(STEPS_PER_REV);
}

void loop() {
    handleSerialInput();

    bool hardwareManual = (digitalRead(MODE_PIN) == LOW);
    bool currentManualState = (!isAutoMode || hardwareManual);

    if (currentManualState) {
        int currentClkState = digitalRead(ENCODER_CLK);
        if (currentClkState != lastClkState && currentClkState == LOW) {
            if (digitalRead(ENCODER_DT) != currentClkState) {
                stepper.moveTo(stepper.targetPosition() + MULTIPLIER);
            } else {
                stepper.moveTo(stepper.targetPosition() - MULTIPLIER);
            }
        }
        lastClkState = currentClkState;
        
    } else {
        if (stepper.distanceToGo() == 0) {
            if (zwenkRechtsom) {
                stepper.moveTo(0);
                zwenkRechtsom = false;
            } else {
                stepper.moveTo(STEPS_PER_REV);
                zwenkRechtsom = true;
            }
        }
    }

    stepper.run();

    if (targetFoundFlag) {
        targetFoundFlag = false; 
        
        float angle = (float)(latestStepPosition % STEPS_PER_REV) / STEPS_PER_REV * 360.0;
        if (angle < 0) angle += 360.0; 

        // Stuur de telemetrie over de RS-485 bus naar de PC beneden
        Serial1.print("TARGET_FOUND,");
        Serial1.print(angle, 1);
        Serial1.print(",");
        Serial1.println(latestRssi);
    }
}
