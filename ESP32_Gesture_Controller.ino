#include <Arduino.h>
#include <Wire.h>
#include <BLE.h>
#include <math.h>

// Arduino ESP32 core 4.0.x BLE API, as in the supplied working sketch.
BTAddress peerAddress("00:00:00:00:00:00");
BLEUUID serviceUUID((uint16_t)0xFFE0);
BLEUUID characteristicUUID((uint16_t)0xFFE1);
BLEClient client;
BLERemoteService remoteService;
BLERemoteCharacteristic remoteCharacteristic;

const uint8_t MPU_ADDR = 0x68;
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const float GESTURE_THRESHOLD = 20.0f;
const float FILTER = 0.98f;
const uint32_t SENSOR_INTERVAL_MS = 10;
const uint32_t SEND_INTERVAL_MS = 100;
const uint32_t RECONNECT_INTERVAL_MS = 3000;
const float RAD_TO_DEG_F = 57.2957795f;

// Prefer unacknowledged writes only if FFE1 advertises support.
// Set true to force acknowledged writes when debugging with the original mode.
const bool FORCE_WRITE_RESPONSE = false;

float gyroXOffset = 0, gyroYOffset = 0;
float roll = 0, pitch = 0, neutralRoll = 0, neutralPitch = 0;
uint32_t lastUpdate = 0, lastSensor = 0, lastGoodSample = 0;
uint32_t lastSend = 0, lastReconnect = 0, lastPrint = 0;

bool ready = false;
bool connected = false;
bool armed = false;
bool withResponse = true;
bool haveSample = false;
char gesture = 'S';
static uint8_t txByte = 'S';

bool writeMPU(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

int16_t read16()
{
    // Read high and low bytes explicitly in the correct order.
    uint8_t hi = (uint8_t)Wire.read();
    uint8_t lo = (uint8_t)Wire.read();
    return (int16_t)(((uint16_t)hi << 8) | lo);
}

bool readMPU(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;

    ax = read16();
    ay = read16();
    az = read16();
    (void)read16(); // Temperature
    gx = read16();
    gy = read16();
    gz = read16();
    return true;
}

void accelAngles(int16_t ax, int16_t ay, int16_t az,
                 float &accelRoll, float &accelPitch)
{
    accelRoll = atan2f((float)ay, (float)az) * RAD_TO_DEG_F;
    accelPitch = atan2f(-(float)ax,
                         sqrtf((float)ay * ay + (float)az * az))
                         * RAD_TO_DEG_F;
}

float wrapAngle(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

bool initializeMPU()
{
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);
    delay(100);

    if (!writeMPU(0x6B, 0x00) ||
        !writeMPU(0x1B, 0x00) ||
        !writeMPU(0x1C, 0x00))
        return false;

    delay(100);
    int16_t ax, ay, az, gx, gy, gz;
    return readMPU(ax, ay, az, gx, gy, gz);
}

bool calibrateGyro()
{
    int32_t totalGX = 0, totalGY = 0;
    int valid = 0;
    int16_t ax, ay, az, gx, gy, gz;

    Serial.println("Keep the controller still: calibrating gyroscope...");
    for (int i = 0; i < 300; i++)
    {
        if (readMPU(ax, ay, az, gx, gy, gz))
        {
            totalGX += gx;
            totalGY += gy;
            valid++;
        }
        delay(3);
    }
    if (valid < 250) return false;

    gyroXOffset = (float)totalGX / valid;
    gyroYOffset = (float)totalGY / valid;
    Serial.println("Gyroscope calibrated.");
    return true;
}

bool calibrateNeutral()
{
    float sinRoll = 0, cosRoll = 0, totalPitch = 0;
    int valid = 0;
    int16_t ax, ay, az, gx, gy, gz;

    Serial.println("Hold your hand in neutral position...");
    delay(1000);
    for (int i = 0; i < 100; i++)
    {
        if (readMPU(ax, ay, az, gx, gy, gz))
        {
            float ar, ap;
            accelAngles(ax, ay, az, ar, ap);
            sinRoll += sinf(ar / RAD_TO_DEG_F);
            cosRoll += cosf(ar / RAD_TO_DEG_F);
            totalPitch += ap;
            valid++;
        }
        delay(10);
    }
    if (valid < 80) return false;

    neutralRoll = atan2f(sinRoll, cosRoll) * RAD_TO_DEG_F;
    neutralPitch = totalPitch / valid;
    roll = neutralRoll;
    pitch = neutralPitch;
    lastUpdate = micros();
    Serial.println("Neutral position calibrated.");
    return true;
}

bool updateMPU()
{
    int16_t ax, ay, az, gx, gy, gz;
    if (!readMPU(ax, ay, az, gx, gy, gz)) return false;

    uint32_t now = micros();
    float dt = (now - lastUpdate) / 1000000.0f;
    lastUpdate = now;

    float ar, ap;
    accelAngles(ax, ay, az, ar, ap);

    // Reset angle estimate after a long BLE connection or I2C interruption.
    if (dt <= 0.0f || dt > 0.1f)
    {
        roll = ar;
        pitch = ap;
        return false; // Do not move on the first sample after a gap.
    }

    float predictedRoll = wrapAngle(roll + (gx - gyroXOffset) / 131.0f * dt);
    roll = wrapAngle(predictedRoll + (1.0f - FILTER) *
                    wrapAngle(ar - predictedRoll));
    pitch = FILTER * (pitch + (gy - gyroYOffset) / 131.0f * dt) +
            (1.0f - FILTER) * ap;

    return isfinite(roll) && isfinite(pitch);
}

char detectGesture()
{
    float r = wrapAngle(roll - neutralRoll);
    float p = pitch - neutralPitch;

    if (fabsf(p) > fabsf(r))
    {
        if (p > GESTURE_THRESHOLD) return 'F';
        if (p < -GESTURE_THRESHOLD) return 'B';
    }
    else
    {
        if (r > GESTURE_THRESHOLD) return 'R';
        if (r < -GESTURE_THRESHOLD) return 'L';
    }
    return 'S';
}

void clearConnection()
{
    connected = false;
    armed = false;
    haveSample = false;
    gesture = 'S';

    // Discard remote handles before a new connection/service discovery.
    remoteCharacteristic = BLERemoteCharacteristic();
    remoteService = BLERemoteService();

    if (client && client.isConnected())
    {
        client.disconnect();
    }

    lastReconnect = millis();
}

bool connectToPeer()
{
    clearConnection();

    // Do not start a new connection while a previous one remains alive.
    if (!client || client.isConnected()) return false;

    Serial.println("Connecting to BLE serial module...");
    BTStatus status = client.connect(peerAddress, 10000);
    if (!status)
    {
        Serial.print("Connection failed: ");
        Serial.println(status.toString());
        clearConnection();
        return false;
    }

    status = client.discoverServices();
    if (!status)
    {
        Serial.print("Service discovery failed: ");
        Serial.println(status.toString());
        clearConnection();
        return false;
    }

    remoteService = client.getService(serviceUUID);
    if (!remoteService)
    {
        Serial.println("FFE0 service not found.");
        clearConnection();
        return false;
    }

    remoteCharacteristic = remoteService.getCharacteristic(characteristicUUID);
    if (!remoteCharacteristic)
    {
        Serial.println("FFE1 characteristic not found.");
        clearConnection();
        return false;
    }

    if (FORCE_WRITE_RESPONSE)
    {
        if (!remoteCharacteristic.canWrite())
        {
            Serial.println("FFE1 does not support acknowledged writes.");
            clearConnection();
            return false;
        }
        withResponse = true;
    }
    else if (remoteCharacteristic.canWriteNoResponse())
        withResponse = false;
    else if (remoteCharacteristic.canWrite())
        withResponse = true;
    else
    {
        Serial.println("FFE1 has no supported write property.");
        clearConnection();
        return false;
    }

    connected = true;
    armed = false;
    haveSample = false;

    Serial.print("FFE1 ready. Write mode: ");
    Serial.println(withResponse ? "with response" : "without response");
    Serial.println("Return hand to neutral before moving.");

    lastSend = millis() - SEND_INTERVAL_MS;
    lastUpdate = micros();
    return true;
}

bool sendCommand(char command)
{
    if (!connected || !client || !client.isConnected() || !remoteCharacteristic)
        return false;

    txByte = (uint8_t)command;
    BTStatus status = remoteCharacteristic.writeValue(&txByte, 1, withResponse);
    if (!status)
    {
        Serial.print("BLE write failed: ");
        Serial.println(status.toString());
        return false;
    }
    return true;
}

void setup()
{
    Serial.begin(115200);
    delay(1000);
    Serial.println("GESTURE CONTROLLED ROBOT - ESP32 BLE");

    if (!initializeMPU() || !calibrateGyro() || !calibrateNeutral())
    {
        Serial.println("MPU6050 initialization/calibration failed. Check wiring; reset.");
        return;
    }

    BTStatus status = BLE.begin("ESP32_Controller");
    if (!status)
    {
        Serial.print("BLE initialization failed: ");
        Serial.println(status.toString());
        return;
    }

    client = BLE.createClient();
    if (!client)
    {
        Serial.println("BLE client creation failed.");
        return;
    }

    ready = true;
    // First attempt immediately; later attempts use the retry interval.
    connectToPeer();
}

void loop()
{
    if (!ready)
    {
        delay(100);
        return;
    }

    uint32_t now = millis();

    // Poll I2C at 100 Hz rather than continuously.
    if (now - lastSensor >= SENSOR_INTERVAL_MS)
    {
        lastSensor = now;
        haveSample = updateMPU();
        if (haveSample)
        {
            lastGoodSample = millis();
            gesture = detectGesture();
        }
        else
        {
            gesture = 'S';
            armed = false;
        }
    }

    now = millis();
    if (connected && (!client.isConnected() || !remoteCharacteristic))
    {
        Serial.println("BLE disconnected or remote handle invalid.");
        clearConnection();
    }

    if (!connected)
    {
        if (millis() - lastReconnect >= RECONNECT_INTERVAL_MS)
            connectToPeer();
        delay(1);
        return;
    }

    // Re-arm only when a valid neutral gesture is seen.
    if (haveSample && millis() - lastGoodSample <= 100 && gesture == 'S')
        armed = true;

    if (now - lastSend >= SEND_INTERVAL_MS)
    {
        lastSend = now;
        char command = (armed && haveSample &&
                        millis() - lastGoodSample <= 100) ? gesture : 'S';

        if (!sendCommand(command))
        {
            clearConnection();
            delay(1);
            return;
        }

        // Console messages at 2 Hz, but actual commands repeat at 10 Hz.
        if (millis() - lastPrint >= 500)
        {
            lastPrint = millis();
            Serial.print("Command: ");
            Serial.print(command);
            Serial.print(" | Roll: ");
            Serial.print(wrapAngle(roll - neutralRoll));
            Serial.print(" | Pitch: ");
            Serial.println(pitch - neutralPitch);
        }
    }

    delay(1); // Yield CPU time to background work.
}
