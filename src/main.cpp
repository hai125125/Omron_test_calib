#include <Arduino.h>
#include <SoftWire.h>

static const uint8_t D6T_ADDRESS = 0x0A;
static const uint8_t D6T_CMD = 0x4C;
static const uint8_t D6T_FRAME_LEN = 36;
static const uint8_t D6T_PIXEL_COUNT = 16;
static const uint8_t D6T_GRID_WIDTH = 4;
static const uint8_t D6T_PIXEL_DATA_OFFSET = 2;
static const uint32_t I2C_CLOCK_HZ = 100000;
static const uint32_t SERIAL_BAUD = 115200;
static const unsigned long SAMPLE_INTERVAL_MS = 500;
static const unsigned long D6T_COMMAND_DELAY_MS = 100;
static const float DISTANCE_CM_DEFAULT = 15.0f;

static SoftWire d6t1Wire(34, 36);
static SoftWire d6t2Wire(38, 40);
static SoftWire d6t3Wire(42, 44);
static SoftWire d6t4Wire(46, 48);
static SoftWire d6t5Wire(45, 43);

struct D6TSensor
{
    uint8_t id;
    uint8_t sdaPin;
    uint8_t sclPin;
    SoftWire *wire;
    uint8_t wireBuffer[D6T_FRAME_LEN];
    float previousRaw;
    bool hasPreviousRaw;
};

static D6TSensor sensors[] = {
    {1, 34, 36, &d6t1Wire, {0}, 0.0f, false},
    {2, 38, 40, &d6t2Wire, {0}, 0.0f, false},
    {3, 42, 44, &d6t3Wire, {0}, 0.0f, false},
    {4, 46, 48, &d6t4Wire, {0}, 0.0f, false},
    {5, 45, 43, &d6t5Wire, {0}, 0.0f, false},
};

static const uint8_t SENSOR_COUNT = sizeof(sensors) / sizeof(sensors[0]);
static float distanceCm = DISTANCE_CM_DEFAULT;
static char serialCommand[24];
static uint8_t serialCommandLength = 0;
static unsigned long lastSampleMs = 0;

static bool distanceIs(float actual, float expected)
{
    return fabs(actual - expected) < 0.05f;
}

static bool isSupportedDistance(float value)
{
    return distanceIs(value, 15.0f)
           || distanceIs(value, 20.0f)
           || distanceIs(value, 25.0f)
           || distanceIs(value, 30.0f);
}

static float calibrateD6T(float raw, float delta)
{
    if (distanceIs(distanceCm, 15.0f))
    {
        return raw;
    }

    if (distanceIs(distanceCm, 20.0f))
    {
        return 8.513755271111835f
               + 0.9793185313333361f * raw;
    }

    const float rawSquared = raw * raw;
    if (distanceIs(distanceCm, 25.0f))
    {
        return -6.075684994417177f
               + 1.3528974430685206f * raw
               - 0.001183212380533094f * rawSquared
               - 0.12406085863851335f * delta;
    }

    if (distanceIs(distanceCm, 30.0f))
    {
        return -14.079410268464011f
               + 1.5972079489764348f * raw
               - 0.0018557260408267329f * rawSquared
               - 3.6247867410312784f * delta;
    }

    return raw;
}

enum D6TReadResult
{
    D6T_READ_OK,
    D6T_READ_ERROR,
    D6T_ZERO_FRAME,
    D6T_INVALID_FRAME,
};

static D6TReadResult readPixels(D6TSensor &sensor,
                                float pixels[D6T_PIXEL_COUNT],
                                uint8_t &maxIndex)
{
    SoftWire &wire = *sensor.wire;

    wire.beginTransmission(D6T_ADDRESS);
    wire.write(D6T_CMD);
    if (wire.endTransmission() != 0)
    {
        return D6T_READ_ERROR;
    }

    delay(D6T_COMMAND_DELAY_MS);

    if (wire.requestFrom(D6T_ADDRESS, D6T_FRAME_LEN) != D6T_FRAME_LEN)
    {
        while (wire.available() > 0)
        {
            wire.read();
        }
        return D6T_READ_ERROR;
    }

    uint8_t frame[D6T_FRAME_LEN];
    bool allFrameBytesZero = true;
    for (uint8_t i = 0; i < D6T_FRAME_LEN; ++i)
    {
        if (wire.available() <= 0)
        {
            return D6T_READ_ERROR;
        }
        frame[i] = wire.read();
        if (frame[i] != 0)
        {
            allFrameBytesZero = false;
        }
    }

    if (allFrameBytesZero)
    {
        return D6T_ZERO_FRAME;
    }

    maxIndex = 0;
    bool allPixelsZero = true;
    for (uint8_t i = 0; i < D6T_PIXEL_COUNT; ++i)
    {
        const uint8_t lowByte = frame[D6T_PIXEL_DATA_OFFSET + i * 2];
        const uint8_t highByte = frame[D6T_PIXEL_DATA_OFFSET + i * 2 + 1];
        const uint16_t rawTimesTen =
            static_cast<uint16_t>(lowByte)
            | (static_cast<uint16_t>(highByte) << 8);
        pixels[i] = rawTimesTen / 10.0f;
        if (rawTimesTen != 0)
        {
            allPixelsZero = false;
        }
        if (pixels[i] > pixels[maxIndex])
        {
            maxIndex = i;
        }
    }

    if (allPixelsZero)
    {
        return D6T_ZERO_FRAME;
    }

    if (pixels[maxIndex] <= 0.0f)
    {
        return D6T_INVALID_FRAME;
    }

    return D6T_READ_OK;
}

static void printReadFailure(const D6TSensor &sensor,
                             const __FlashStringHelper *reason)
{
    Serial.print(F("[D6T] id="));
    Serial.print(sensor.id);
    Serial.print(F(" status=FAIL reason="));
    Serial.print(reason);
    Serial.print(F(" addr=0x"));
    if (D6T_ADDRESS < 0x10)
    {
        Serial.print('0');
    }
    Serial.print(D6T_ADDRESS, HEX);
    Serial.print(F(" sda="));
    Serial.print(sensor.sdaPin);
    Serial.print(F(" scl="));
    Serial.println(sensor.sclPin);
}

static void sampleAndPrint(D6TSensor &sensor)
{
    float pixels[D6T_PIXEL_COUNT];
    uint8_t maxIndex = 0;
    const D6TReadResult readResult = readPixels(sensor, pixels, maxIndex);
    if (readResult != D6T_READ_OK)
    {
        if (readResult == D6T_ZERO_FRAME)
        {
            printReadFailure(sensor, F("zero_frame"));
        }
        else if (readResult == D6T_INVALID_FRAME)
        {
            printReadFailure(sensor, F("invalid_frame"));
        }
        else
        {
            printReadFailure(sensor, F("read_error"));
        }
        return;
    }

    const float raw = pixels[maxIndex];
    const float delta = sensor.hasPreviousRaw ? raw - sensor.previousRaw : 0.0f;
    const float calibrated = calibrateD6T(raw, delta);
    const uint8_t maxX = maxIndex % D6T_GRID_WIDTH;
    const uint8_t maxY = maxIndex / D6T_GRID_WIDTH;

    sensor.previousRaw = raw;
    sensor.hasPreviousRaw = true;

    Serial.print(F("[D6T] id="));
    Serial.print(sensor.id);
    Serial.print(F(" raw="));
    Serial.print(raw, 2);
    Serial.print(F(" calib="));
    Serial.print(calibrated, 2);
    Serial.print(F(" delta="));
    Serial.print(delta, 2);
    Serial.print(F(" max_x="));
    Serial.print(maxX);
    Serial.print(F(" max_y="));
    Serial.print(maxY);
    Serial.println(F(" status=OK"));
}

static void resetDeltaHistory()
{
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i)
    {
        sensors[i].previousRaw = 0.0f;
        sensors[i].hasPreviousRaw = false;
    }
}

static void applySerialCommand(char *command)
{
    while (*command == ' ' || *command == '\t')
    {
        ++command;
    }

    if (strncasecmp(command, "DIST", 4) != 0)
    {
        return;
    }

    char *valueText = command + 4;
    while (*valueText == ' ' || *valueText == '\t' || *valueText == '=')
    {
        ++valueText;
    }

    const float requestedDistance = atof(valueText);
    if (!isSupportedDistance(requestedDistance))
    {
        Serial.println(F("[INFO] invalid_distance supported=15,20,25,30"));
        return;
    }

    distanceCm = requestedDistance;
    resetDeltaHistory();
    Serial.print(F("[INFO] distance_cm="));
    Serial.println(distanceCm, 0);
}

static void handleSerialInput()
{
    while (Serial.available() > 0)
    {
        const char value = static_cast<char>(Serial.read());
        if (value == '\n' || value == '\r')
        {
            if (serialCommandLength > 0)
            {
                serialCommand[serialCommandLength] = '\0';
                applySerialCommand(serialCommand);
                serialCommandLength = 0;
            }
            continue;
        }

        if (serialCommandLength < sizeof(serialCommand) - 1)
        {
            serialCommand[serialCommandLength++] = value;
        }
    }
}

static void initializeSensors()
{
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i)
    {
        D6TSensor &sensor = sensors[i];
        sensor.wire->setTxBuffer(sensor.wireBuffer, sizeof(sensor.wireBuffer));
        sensor.wire->setRxBuffer(sensor.wireBuffer, sizeof(sensor.wireBuffer));
        sensor.wire->begin();
        sensor.wire->setClock(I2C_CLOCK_HZ);
    }
}

static void scanSensorBus(D6TSensor &sensor)
{
    bool foundD6T = false;
    for (uint8_t address = 1; address < 127; ++address)
    {
        sensor.wire->beginTransmission(address);
        if (sensor.wire->endTransmission() == 0 && address == D6T_ADDRESS)
        {
            foundD6T = true;
        }
    }

    Serial.print(F("[SCAN] D6T"));
    Serial.print(sensor.id);
    Serial.print(F(" SDA="));
    Serial.print(sensor.sdaPin);
    Serial.print(F(" SCL="));
    Serial.print(sensor.sclPin);
    Serial.print(F(" found="));
    if (foundD6T)
    {
        Serial.println(F("0x0A"));
    }
    else
    {
        Serial.println(F("none"));
    }
}

void setup()
{
    Serial.begin(SERIAL_BAUD);
    initializeSensors();
    delay(300);

    Serial.println(F("[INFO] Omron D6T 5-sensor test"));
    Serial.print(F("[INFO] distance_cm="));
    Serial.println(distanceCm, 0);
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i)
    {
        scanSensorBus(sensors[i]);
    }
}

void loop()
{
    handleSerialInput();

    const unsigned long now = millis();
    if (now - lastSampleMs < SAMPLE_INTERVAL_MS)
    {
        return;
    }

    lastSampleMs = now;
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i)
    {
        sampleAndPrint(sensors[i]);
    }
}
