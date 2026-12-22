#include "Astra.h"
#include "BlinkBuzz/BlinkBuzz.h"
#include "State/State.h"
#include "State/DefaultState.h"
#include "Sensors/Sensor.h"
#include "Sensors/SensorManager/SensorManager.h"
#include "Sensors/GPS/GPS.h"
#include "Sensors/Baro/Barometer.h"
#include "Math/Vector.h"
#include "Wire.h"
#include "Sensors/SensorManager/SensorManager.h"
#ifndef NATIVE
#include "RetrieveData/RetrieveSDCardData.h"
#endif
#include "RecordData/Logging/DataLogger.h"
#include "RecordData/Logging/EventLogger.h"
#include "RecordData/Logging/LoggingBackend/ILogSink.h"
#include "RecordData/DataReporter/SimpleDataReporter.h"
#include "Testing/HITLParser.h"
#include "Testing/RadioMessageEnvelope.h"
#include "Testing/RadioMessageHITL.h"
#include <cmath>
#include <cstring>
using namespace astra;
BlinkBuzz bb;

#ifndef ASTRA_VERSION
#define ASTRA_VERSION "UNKNOWN"
#endif

#if defined(NATIVE)
#ifndef PIO_UNIT_TESTING
#ifndef UNIT_TEST
#ifndef ASTRA_NATIVE_SITL_HOST
#define ASTRA_NATIVE_SITL_HOST "localhost"
#endif

#ifndef ASTRA_NATIVE_SITL_PORT
#define ASTRA_NATIVE_SITL_PORT 5555
#endif
#endif
#endif
#endif

Astra::Astra(AstraConfig *config) : config(config), messageRouter(nullptr)
{
}

Astra::~Astra()
{
    if (messageRouter)
    {
        delete messageRouter;
        messageRouter = nullptr;
    }

    if (defaultTimeReporter)
    {
        delete defaultTimeReporter;
        defaultTimeReporter = nullptr;
    }

    if (ownsState && config && config->state)
    {
        delete config->state;
        config->state = nullptr;
    }
}

void Astra::handleCommandMessage(const char *message, const char *prefix, Stream *source, void *context)
{
    (void)prefix;

    Astra *instance = static_cast<Astra *>(context);
    if (!message || !source)
        return;

    const char *payload = message;
    while (*payload == ' ')
    {
        ++payload;
    }

    // Check if command is "HEADER"
    if (strcmp(payload, "HEADER") == 0)
    {
        // Create a temporary PrintLog wrapper to send header to the requesting stream
        PrintLog tempLog(*source, true); // true = wants prefix
        if (tempLog.begin())
        {
            if (DataLogger::available())
            {
                DataLogger::instance().printHeaderTo(&tempLog);
            }
            tempLog.end();
        }
        return;
    }

    if (strncmp(payload, "PING", 4) == 0 && (payload[4] == '\0' || payload[4] == ' '))
    {
        const char *name = payload + 4;
        while (*name == ' ')
        {
            ++name;
        }

        const char *systemName = (instance && instance->config && instance->config->getName() &&
                                  instance->config->getName()[0] != '\0')
                                     ? instance->config->getName()
                                     : "Astra";
        source->print("CMD/PONG ");
        source->println(systemName);
        if (*name != '\0')
        {
            LOGI("Pinged by '%s'", name);
        }
        else
        {
            LOGI("Pinged by unknown sender");
        }
        return;
    }

    if (strncmp(payload, "PONG", 4) == 0 && (payload[4] == '\0' || payload[4] == ' '))
    {
        const char *name = payload + 4;
        while (*name == ' ')
        {
            ++name;
        }

        if (*name != '\0')
        {
            LOGI("Received ACK from '%s'", name);
        }
        else
        {
            LOGI("Received ACK");
        }
    }
}

void Astra::handleHITLMessage(const char *message, const char *prefix, Stream *source, void *context)
{
    (void)prefix;

    Astra *instance = static_cast<Astra *>(context);
    if (!instance || !message || !source)
        return;

    const char *payload = message;
    while (*payload == ' ')
    {
        ++payload;
    }

    if (strcmp(payload, "READY?") == 0)
    {
        if (instance->config &&
            instance->config->runtimeMode == AstraConfig::RuntimeMode::HITL &&
            instance->hitlUpdateStarted)
        {
            source->println("HITL READY");
        }
        return;
    }

    double simTime = 0.0;
    if (!HITLParser::parse(payload, simTime))
        return;

    instance->runHITLStep(simTime);
}

void Astra::handleRadioMessage(const char *message, const char *prefix, Stream *source, void *context)
{
    (void)prefix;
    (void)source;

    Astra *instance = static_cast<Astra *>(context);
    if (!instance || !message || !instance->config)
        return;

    RadioMessageEnvelope::Header header;
    const char *payload = nullptr;
    size_t payloadLen = 0;
    RadioMessageEnvelope::Status status = RadioMessageEnvelope::parse(message, header, payload, payloadLen);
    if (status != RadioMessageEnvelope::Status::Ok)
    {
        LOGE("RM: dropped packet (%s)", RadioMessageEnvelope::statusText(status));
        return;
    }

    const uint8_t self = instance->config->radioMessageSystemId;
    if (!RadioMessageEnvelope::isForSystem(header.target, self))
    {
        // Another system's packet on a shared link: ignore it, warn once.
        if (!instance->warnedForeignRadioMessage)
        {
            LOGW("RM: ignoring packets for system %u (this system is %u)", header.target, self);
            instance->warnedForeignRadioMessage = true;
        }
        return;
    }

    if (header.type != HITLData::type)
    {
        LOGE("RM: unsupported RadioMessage type %u", header.type);
        return;
    }

    double simTime = 0.0;
    if (!RadioMessageHITL::inject(payload, payloadLen, simTime))
        return;

    instance->runHITLStep(simTime);
}

void Astra::runHITLStep(double simTime)
{
    // Avoid recursive router polling when this step invokes update().
    inHITLDispatch = true;
    update(simTime);
    inHITLDispatch = false;
}

bool Astra::beginDefaultTimeReporter(void *context)
{
    return context != nullptr;
}

double Astra::updateDefaultTimeReporter(void *context)
{
    Astra *instance = static_cast<Astra *>(context);
    return instance ? instance->currentUpdateTime : 0.0;
}

void Astra::ensureDefaultTimeReporter()
{
    if (defaultTimeReporter)
        return;

    defaultTimeReporter = new SimpleDataReporter<double>(
        "Time",
        "%0.3f",
        "Seconds",
        beginDefaultTimeReporter,
        updateDefaultTimeReporter,
        this,
        0.0);
    defaultTimeReporter->begin();
}

int Astra::init()
{
    if (!config)
    {
        LOGE("Cannot initialize Astra without a config.");
        return -1;
    }

#if defined(NATIVE)
    config->prepareForRuntimeMode();
#ifndef PIO_UNIT_TESTING
#ifndef UNIT_TEST
    if (config->runtimeMode == AstraConfig::RuntimeMode::SITL && !Serial.isSITLConnected())
    {
        const char *sitlHost = config->sitlHostConfigured ? config->sitlHost : ASTRA_NATIVE_SITL_HOST;
        const int sitlPort = config->sitlPort != 0 ? config->sitlPort : ASTRA_NATIVE_SITL_PORT;
        if (!Serial.connectSITL(sitlHost, sitlPort))
        {
            LOGE("Failed to connect to SITL at %s:%d", sitlHost, sitlPort);
            return -1;
        }
    }
#endif
#endif
#else
    config->prepareForRuntimeMode();
#endif

    warnedDataLoggerUnavailable = false;

    // Configure event logger before any LOGI/LOGW output
    if (config->numEventLogs > 0)
    {
        EventLogger::configure(config->eventLogs, config->numEventLogs);
    }

    LOGI("Initializing Astra version %s", ASTRA_VERSION);
#ifdef ENV_STM
    Wire.setSDA(PB9);
    Wire.setSCL(PB8);
    Wire.begin();
    Wire.setClock(400000);
    LOGI("I2C configured: SDA=PB9 SCL=PB8 @ 400kHz");
#else
    Wire.begin();
#endif
    // BlinkBuzz first
    int pins = 0;
    for (int i = 0; i < 50; i++)
    {
        if (config->pins[i] == -1)
            break;
        pins++;
    }
    bb.init(config->pins, pins, config->bbAsync, config->maxQueueSize);

    // Initialize State early so it participates in reporter registration and
    // telemetry header generation on the first logger configure.
    if (!config->state)
    {
        LOGW("No State provided; using DefaultState.");
        config->state = new DefaultState();
        ownsState = true;
    }

    ensureDefaultTimeReporter();
    config->registerResolvedReporters(defaultTimeReporter);
    DataLogger::configure(config->logs, config->numLogs);

    if (config->runtimeMode == AstraConfig::RuntimeMode::HITL)
    {
        LOGI("HITL mode enabled - sensors and state updates run event-driven. User must pass simulation time to update().");
    }
    else if (config->runtimeMode == AstraConfig::RuntimeMode::SITL)
    {
        LOGI("SITL mode enabled - Astra is waiting on native simulator packets.");
    }

    // Populate and initialize SensorManager from config
    config->populateSensorManager();
    int sensorErrors = config->sensorManager.begin();

    // Determine error code for status indicators
    // Error codes: 0=success, 1=accel, 2=gyro, 3=mag, 4=baro, 5=gps, 6=misc, 7+=multiple
    if (sensorErrors == 0)
    {
        initErrorCode = 0;  // Success
    }
    else if (sensorErrors == 1)
    {
        // Single sensor failure - determine which one
        if (config->sensorManager.didAccelInitFail())
            initErrorCode = 1;
        else if (config->sensorManager.didGyroInitFail())
            initErrorCode = 2;
        else if (config->sensorManager.didMagInitFail())
            initErrorCode = 3;
        else if (config->sensorManager.didBaroInitFail())
            initErrorCode = 4;
        else if (config->sensorManager.didGPSInitFail())
            initErrorCode = 5;
        else if (config->sensorManager.didMiscInitFail())
            initErrorCode = 6;
    }
    else
    {
        // Multiple failures
        initErrorCode = 7;
    }

    // Setup SerialMessageRouter for command handling
    if (!messageRouter)
        messageRouter = new SerialMessageRouter(4, 8, 512); // 512: RadioMessage HITL lines are ~355 bytes
    else
        messageRouter->reset();

    messageRouter->withInterface(&Serial)
        .withListener("CMD/", handleCommandMessage, this);
    if (config->runtimeMode == AstraConfig::RuntimeMode::HITL || config->runtimeMode == AstraConfig::RuntimeMode::SITL)
    {
        Stream *hitlStream = (config->runtimeMode == AstraConfig::RuntimeMode::SITL) ? &Serial : config->hitlInterface;
        if (hitlStream)
            messageRouter->withInterface(hitlStream);
        messageRouter->withListener("HITL/", handleHITLMessage, this);
        messageRouter->withListener(RadioMessageEnvelope::PREFIX, handleRadioMessage, this);
    }

    delay(10);

    if (config->state)
    {
        config->state->begin();
    }

    // Set baro origin immediately in hardware mode.
    // In HITL mode, defer until the first valid simulation packet.
    if (config->runtimeMode == AstraConfig::RuntimeMode::Hardware &&
        config->sensorManager.getBaroSource() &&
        config->sensorManager.getBaroSource()->isInitialized())
    {
        double baroAlt = config->sensorManager.getBarometricAltitude();
        if (config->state)
            config->state->setBaroOrigin(baroAlt);
    }
    else if (config->runtimeMode == AstraConfig::RuntimeMode::HITL ||
             config->runtimeMode == AstraConfig::RuntimeMode::SITL)
    {
        hitlBaselineEstablished = false;
    }

    ready = true;

    // Play init feedback on status indicators
    playInitFeedback(initErrorCode);

    if (sensorErrors == 0)
        LOGI("Astra initialized successfully.");
    else
        LOGW("Astra initialized with %d sensor error(s).", sensorErrors);

    return sensorErrors;
}
bool Astra::update(double timeSeconds)
{

    _didLog = false;
    _didUpdateState = false;
    _didPredictState = false;

    if (!ready)
    {
        LOGW("Attempted to update Astra before it was initialized. Initializing it now...");
        init();
    }

    // Update SerialMessageRouter to handle incoming commands/HITL packets.
    // Skip router polling while dispatching a HITL callback to avoid recursion.
    if (messageRouter && !inHITLDispatch)
    {
        messageRouter->update();
    }

    bb.update();

    // HITL is event-driven: if no simulation time is provided, only pump router.
    if ((config->runtimeMode == AstraConfig::RuntimeMode::HITL ||
         config->runtimeMode == AstraConfig::RuntimeMode::SITL) &&
        timeSeconds == -1)
    {
        updateStatusLEDs();
        return true;
    }

    // If no time provided, use system time in seconds.
    if (timeSeconds == -1)
        timeSeconds = millis() / 1000.0;

    currentUpdateTime = timeSeconds;
    if (config->runtimeMode == AstraConfig::RuntimeMode::HITL)
    {
        hitlUpdateStarted = true;
    }

    if (!config->state)
    {
        LOGW("No State provided; using DefaultState.");
        config->state = new DefaultState();
        ownsState = true;
        config->state->begin();
    }

    if (config->state)
    {
        config->state->setCurrentTime(timeSeconds);
        config->state->update();
    }

    // =================== Sensor Update ===================
    // Update sensors every loop - each sensor's shouldUpdate() decides when to read
    config->sensorManager.update(timeSeconds);

    // In HITL mode, establish baro origin from the first valid packet.
    if ((config->runtimeMode == AstraConfig::RuntimeMode::HITL ||
         config->runtimeMode == AstraConfig::RuntimeMode::SITL) &&
        !hitlBaselineEstablished && config->state)
    {
        Barometer *baroSource = config->sensorManager.getBaroSource();
        if (baroSource && baroSource->isInitialized())
        {
            double baroAlt = config->sensorManager.getBarometricAltitude();
            config->state->setBaroOrigin(baroAlt);
            hitlBaselineEstablished = true;
            LOGI("HITL baseline established from first packet: baro origin %.2f m ASL", baroAlt);
        }
    }

    // =================== Orientation & Prediction ===================
    // Only update orientation and predict when new IMU data is available AND sensors are healthy
    bool hasAccel = config->sensorManager.hasAccelUpdate();
    bool hasGyro = config->sensorManager.hasGyroUpdate();
    bool hasMag = config->sensorManager.hasMagUpdate();

    // Mag health remains optional; accel/gyro health must not lock out state propagation.
    bool magHealthy = !config->sensorManager.getMagSource() || config->sensorManager.getMagSource()->isHealthy();

    if (hasAccel || hasGyro)
    {
        // Update orientation with new IMU data
        Vector<3> gyro = config->sensorManager.getAngularVelocity();
        Vector<3> accel = config->sensorManager.getAcceleration();
        double dt = timeSeconds - lastTime;

        if (dt > 0 && config->state)
        {
            if (hasMag && magHealthy)
            {
                Vector<3> mag = config->sensorManager.getMagneticField();
                config->state->updateOrientation(gyro, accel, mag, dt);
            }
            else
            {
                config->state->updateOrientation(gyro, accel, dt);
            }

            // Run KF prediction immediately after orientation update
            // Prediction uses the updated earth-frame acceleration
            double predictDt = timeSeconds - lastPredictUpdate;
            if (predictDt > 0)
            {
                config->state->predict(predictDt);
                _didPredictState = true;
                lastPredictUpdate = timeSeconds;
            }
        }
        lastTime = timeSeconds;

        // Clear IMU flags after consuming
        if (hasAccel)
            config->sensorManager.clearAccelUpdate();
        if (hasGyro)
            config->sensorManager.clearGyroUpdate();
        if (hasMag)
            config->sensorManager.clearMagUpdate();
    }
    else if (hasMag)
    {
        // Clear mag update if no accel/gyro update this cycle
        config->sensorManager.clearMagUpdate();
    }

    // =================== Measurement Update ===================
    // Event-driven: Update KF only when new GPS or baro data is available AND healthy
    GPS* gps = config->sensorManager.getGPSSource();
    Barometer* baro = config->sensorManager.getBaroSource();

    bool hasGPS = config->sensorManager.hasGPSUpdate() &&
                  gps &&
                  gps->getHasFix() &&
                  gps->isHealthy();

    bool hasBaro = config->sensorManager.hasBaroUpdate() &&
                   baro &&
                   baro->isHealthy();

    if (hasBaro && config->baroMachLockoutEnabled && config->state)
    {
        const Vector<3> vel = config->state->getVelocity();
        const double speed = vel.magnitude();
        double speedOfSound = 340.3; // m/s fallback near sea-level standard atmosphere
        const double tempC = baro->getTemp();
        if (std::isfinite(tempC))
        {
            const double tempK = tempC + 273.15;
            if (tempK > 0.0)
                speedOfSound = std::sqrt(1.4 * 287.05 * tempK);
        }

        const double mach = (speedOfSound > 1e-6) ? (speed / speedOfSound) : 0.0;
        if (mach >= config->baroMachLockoutThreshold)
        {
            hasBaro = false;
        }
    }

    // Update only the sensor that has new data
    if (config->state && hasGPS)
    {
        Vector<3> gpsPos = config->sensorManager.getGPSPosition();
        Vector<3> gpsVel = config->sensorManager.getGPSVelocity();
        config->state->updateGPSMeasurement(gpsPos, gpsVel);
        _didUpdateState = true;
    }
    if (config->state && hasBaro)
    {
        double baroAlt = config->sensorManager.getBarometricAltitude();
        config->state->updateBaroMeasurement(baroAlt);
        _didUpdateState = true;
    }

    // Clear update flags after consuming (even if unhealthy)
    if (config->sensorManager.hasGPSUpdate())
        config->sensorManager.clearGPSUpdate();
    if (config->sensorManager.hasBaroUpdate())
        config->sensorManager.clearBaroUpdate();

    // Logging update

    // HITL should emit a telemetry line every update for strict lock-step.
    bool simulationMode = (config->runtimeMode == AstraConfig::RuntimeMode::HITL ||
                           config->runtimeMode == AstraConfig::RuntimeMode::SITL);
    bool shouldLogNow = simulationMode || ((timeSeconds - lastLoggingUpdate) >= config->loggingInterval);
    if (shouldLogNow)
    {

        lastLoggingUpdate = timeSeconds;
        if (DataLogger::available())
        {
            for (uint8_t i = 0; i < DataLogger::instance().getNumReporters(); i++)
            {
                auto d = DataLogger::instance().getReporters()[i];
                if (d && d->getAutoUpdate())
                {
                    d->update();
                }
            }
            DataLogger::instance().appendLine();
        }
        else
        {
            if (!warnedDataLoggerUnavailable)
            {
                LOGW("DataLogger not available; telemetry output is disabled.");
                warnedDataLoggerUnavailable = true;
            }
        }
        _didLog = true;
        
    }
    // Update GPS fix LED
    updateStatusLEDs();

    return true;
}

void Astra::playInitFeedback(int errorCode)
{
    // Pattern definitions
    const int BEEP_DURATION = 100;   // Short beep duration
    const int BEEP_PAUSE = 150;      // Pause between beeps
    const int PATTERN_PAUSE = 800;   // Pause before repeating pattern
    const int EMERGENCY_BLINK = 100; // Fast blink for multiple failures

    // Success pattern: 2 quick beeps, solid LED
    if (errorCode == 0)
    {
        if (config->statusBuzzer != -1)
        {
            // 2 quick cheerful beeps (synchronous)
            bb.onoff(config->statusBuzzer, BEEP_DURATION, 2, BEEP_PAUSE);
        }
        if (config->statusLED != -1)
        {
            // Solid ON
            bb.on(config->statusLED);
        }
        return;
    }

    // Multiple failures: fast continuous pattern (emergency indicator)
    if (errorCode >= 7)
    {
        if (config->statusBuzzer != -1)
        {
            // Rapid alternating beep pattern (async, continuous)
            bb.aonoff(config->statusBuzzer, EMERGENCY_BLINK, 0, EMERGENCY_BLINK);
        }
        if (config->statusLED != -1)
        {
            // Fast continuous blink (async)
            bb.aonoff(config->statusLED, EMERGENCY_BLINK, 0, EMERGENCY_BLINK);
        }
        return;
    }

    // Single sensor failure: N blinks/beeps pattern
    // errorCode 1-6 indicates which sensor failed
    if (errorCode >= 1 && errorCode <= 6)
    {
        if (config->statusBuzzer != -1)
        {
            // Play N beeps (synchronous, once)
            bb.onoff(config->statusBuzzer, BEEP_DURATION, errorCode, BEEP_PAUSE);
        }
        if (config->statusLED != -1)
        {
            // N blinks, repeating pattern (async, continuous)
            BBPattern pattern(BEEP_DURATION, errorCode, BEEP_PAUSE);
            pattern.r(PATTERN_PAUSE);  // Add pause before repeating
            bb.aonoff(config->statusLED, pattern, true);  // Indefinite repeat
        }
    }
}

void Astra::updateStatusLEDs()
{
    // GPS fix indicator LED
    if (config->gpsFixLED != -1)
    {
        GPS *gps = config->sensorManager.getGPSSource();

        if (!gps)
        {
            // No GPS configured - LED off
            bb.off(config->gpsFixLED);
        }
        else if (gps->getHasFix())
        {
            // Has fix - solid ON
            bb.on(config->gpsFixLED);
        }
        else
        {
            // No fix - slow blink (async, continuous)
            // Only start the pattern if not already blinking
            if (!bb.isOn(config->gpsFixLED))
            {
                bb.aonoff(config->gpsFixLED, 500, 0, 500);  // 500ms on/off, indefinite
            }
        }
    }
}
