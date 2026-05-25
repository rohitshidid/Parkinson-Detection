/**
 * RTES Challenge F25 - Merged Solution
 * Integrates:
 * 1. Robust Tremor/Dyskinesia detection (Gyro+Accel Mag analysis)
 * 2. Freeze of Gait (FOG) detection (Accel Z-axis analysis)
 * 3. BLE Connectivity
**/

#include "mbed.h"
#include "arm_math.h"
#include "ble/BLE.h"
#include "ble/gap/AdvertisingDataBuilder.h"
#include <cstdio>
#include <cstring>

// --- 1. CONFIGURATION & THRESHOLDS ---

// -- FOG/Walking Thresholds (Code 2) --
#define THRES_WALKING       0.30f   
#define THRES_MOVEMENT      0.15f

// -- Tremor/Dyskinesia Thresholds (Code 1) --
#define TREMOR_MIN_MAG_G    100.0f   // Gyro magnitude threshold
#define TREMOR_MIN_MAG_A    2.00f   // Accel magnitude threshold
#define MAX_TREMOR_MAG      10000.0 // For severity scaling
#define MAX_DYSKINESIA_MAG  10000.0 // For severity scaling
#define MOVING_AVG_SIZE     3       // Low pass filter size

// -- Hardware Setup --
#define LSM6DSL_ADDR        (0x6A << 1) 
#define WHO_AM_I            0x0F
#define CTRL1_XL            0x10
#define CTRL2_G             0x11
#define CTRL3_C             0x12
#define OUTX_L_G            0x22
#define OUTX_L_XL           0x28
#define OUTZ_L_XL           0x2C

// -- DSP Parameters --
#define SAMPLE_RATE         52.0f   
#define FFT_SIZE            256     
// Capture ~3 seconds (52 * 3 = 156)
#define CAPTURE_SAMPLES     156     

const float FREQ_BIN_SIZE = SAMPLE_RATE / FFT_SIZE;

// --- 2. GLOBAL OBJECTS ---
I2C i2c(PB_11, PB_10);
DigitalOut led_tremor(LED1);     
DigitalOut led_dyskinesia(LED2); 
DigitalOut led_fog(LED3);        

BufferedSerial serial_port(USBTX, USBRX, 115200);
FileHandle *mbed::mbed_override_console(int) { return &serial_port; }

// --- 3. FFT BUFFERS ---
arm_rfft_fast_instance_f32 S;

// Buffers for FOG detection (Accel Z)
float fft_input_fog[FFT_SIZE];
float fft_output_fog[FFT_SIZE];
float fft_mag_fog[FFT_SIZE / 2];

// Buffers for Tremor detection (Gyro Mag & Accel Mag)
float fft_input_gyro[FFT_SIZE];
float fft_output_gyro[FFT_SIZE];
float fft_mag_gyro[FFT_SIZE / 2];

float fft_input_accel[FFT_SIZE];
float fft_output_accel[FFT_SIZE];
float fft_mag_accel[FFT_SIZE / 2];

int fft_idx = 0;

// Calibration & Moving Average globals
static int16_t gxOff = 0;
static int16_t gyOff = 0;
static int16_t gzOff = 0;

static uint8_t avgBufferIndex = 0;
static float gxBuffer[MOVING_AVG_SIZE] = {0};
static float gyBuffer[MOVING_AVG_SIZE] = {0};
static float gzBuffer[MOVING_AVG_SIZE] = {0};

// --- 4. BLE SERVICE CLASS ---
const UUID PARKINSON_SERVICE_UUID(0xA000);
const UUID SYMPTOM_CHAR_UUID(0xA002);
const UUID FREQ_CHAR_UUID(0xA004);

class ParkinsonService {
public:
    ParkinsonService(BLE &_ble, float freq_init) :
        ble(_ble),
        symptomDesc(0x2901, (uint8_t *)"Current Status", 14, 14, false),
        freqDesc(0x2901, (uint8_t *)"Frequency Hz", 12, 12, false),
        symptomDescs{ &symptomDesc },
        freqDescs{ &freqDesc },
        symptomChar(SYMPTOM_CHAR_UUID, symptomPayload, 0, sizeof(symptomPayload), 
                    GattCharacteristic::BLE_GATT_CHAR_PROPERTIES_READ | GattCharacteristic::BLE_GATT_CHAR_PROPERTIES_NOTIFY,
                    symptomDescs, 1),
        freqChar(FREQ_CHAR_UUID, freqPayload, 0, sizeof(freqPayload), 
                GattCharacteristic::BLE_GATT_CHAR_PROPERTIES_READ | GattCharacteristic::BLE_GATT_CHAR_PROPERTIES_NOTIFY,
                freqDescs, 1)        
    {
        updateFrequency(freq_init);
        updateSymptom("Normal");
        GattCharacteristic *charTable[] = {&symptomChar, &freqChar};
        GattService parkinsonService(PARKINSON_SERVICE_UUID, charTable, 2);
        ble.gattServer().addService(parkinsonService);
    }

    void updateSymptom(const char* status_text) {
        int len = sprintf((char*)symptomPayload, "%s", status_text);
        ble.gattServer().write(symptomChar.getValueHandle(), symptomPayload, len);
    }

    void updateFrequency(float new_freq) {
        int len = sprintf((char*)freqPayload, "%.2f Hz", new_freq);
        ble.gattServer().write(freqChar.getValueHandle(), freqPayload, len);
    }

private:
    BLE &ble;
    uint8_t freqPayload[16];
    uint8_t symptomPayload[32]; // Increased size for severity info

    GattAttribute symptomDesc;
    GattAttribute freqDesc;
    GattAttribute *symptomDescs[1];
    GattAttribute *freqDescs[1];
    GattCharacteristic symptomChar;
    GattCharacteristic freqChar;
};

static ParkinsonService *pService = NULL;
static EventQueue event_queue(16 * 1024);

// --- 5. HELPER FUNCTIONS ---

void write_reg(uint8_t reg, uint8_t val) {
    char data[2] = {(char)reg, (char)val};
    i2c.write(LSM6DSL_ADDR, data, 2);
}

bool read_reg(uint8_t reg, uint8_t &val) {
    char r = (char)reg;
    if (i2c.write(LSM6DSL_ADDR, &r, 1, true) != 0) return false;
    if (i2c.read(LSM6DSL_ADDR, &r, 1) != 0) return false;
    val = (uint8_t)r;
    return true;
}

int16_t read_int16(uint8_t reg_low) {
    uint8_t lo, hi;
    read_reg(reg_low, lo);
    read_reg(reg_low + 1, hi);
    return (int16_t)((hi << 8) | lo);
}

void getRawGyroData(int16_t &gx, int16_t &gy, int16_t &gz) {
    gx = read_int16(OUTX_L_G) + gxOff;
    gy = read_int16(OUTX_L_G + 2) + gyOff;
    gz = read_int16(OUTX_L_G + 4) + gzOff;
}

void getRawAccelData(int16_t &ax, int16_t &ay, int16_t &az) {
    ax = read_int16(OUTX_L_XL);
    ay = read_int16(OUTX_L_XL + 2);
    az = read_int16(OUTX_L_XL + 4);
}

// Logic from Code 1: Calibration
void calibrate() {
    printf("Calibrating Gyroscope... Keep still.\n");
    const int calibrationSamp = 50;
    int32_t sumX = 0, sumY = 0, sumZ = 0;
    int16_t x, y, z;
    for(int i = 0; i < calibrationSamp; i++) {
        x = read_int16(OUTX_L_G);
        y = read_int16(OUTX_L_G + 2);
        z = read_int16(OUTX_L_G + 4);
        sumX += x;
        sumY += y;
        sumZ += z;
        ThisThread::sleep_for(10ms);
    }
    gxOff = -(sumX / calibrationSamp);
    gyOff = -(sumY / calibrationSamp);
    gzOff = -(sumZ / calibrationSamp);
    printf("Calibration Done. Offsets: %d, %d, %d\n", gxOff, gyOff, gzOff);
}

// Logic from Code 1: Moving Average for Gyro
void processMovingAverage(int16_t gx, int16_t gy, int16_t gz, float &gmagnitude) {
    // Sensitivity at 2000dps is 70mdps/LSB
    float real_gyro_x = gx * (70.0f / 1000.0f);
    float real_gyro_y = gy * (70.0f / 1000.0f);
    float real_gyro_z = gz * (70.0f / 1000.0f);

    gxBuffer[avgBufferIndex] = real_gyro_x;
    gyBuffer[avgBufferIndex] = real_gyro_y;
    gzBuffer[avgBufferIndex] = real_gyro_z;
    
    avgBufferIndex = (avgBufferIndex + 1) % MOVING_AVG_SIZE;

    float sumgX = 0, sumgY = 0, sumgZ = 0;
    for(int i=0; i<MOVING_AVG_SIZE; i++) {
        sumgX += gxBuffer[i];
        sumgY += gyBuffer[i];
        sumgZ += gzBuffer[i];
    }

    float avgGX = sumgX / MOVING_AVG_SIZE;
    float avgGY = sumgY / MOVING_AVG_SIZE;
    float avgGZ = sumgZ / MOVING_AVG_SIZE;

    gmagnitude = sqrt(avgGX*avgGX + avgGY*avgGY + avgGZ*avgGZ);
}

// --- 6. BLE CALLBACKS ---
void schedule_ble_events(BLE::OnEventsToProcessCallbackContext *context) {
    event_queue.call(Callback<void()>(&context->ble, &BLE::processEvents));
}

void on_ble_init_complete(BLE::InitializationCompleteCallbackContext *params) {
    BLE& ble = params->ble;
    if (params->error != BLE_ERROR_NONE) return;

    if (pService == NULL) {
        pService = new ParkinsonService(ble, 0.0f);
    }

    static uint8_t adv_buffer[ble::LEGACY_ADVERTISING_MAX_SIZE];
    ble::AdvertisingDataBuilder adv_data_builder(adv_buffer);
    adv_data_builder.setFlags(); 
    adv_data_builder.setLocalServiceList(mbed::make_Span(&PARKINSON_SERVICE_UUID, 1));
    adv_data_builder.setName("RTES_FINAL"); 

    ble::AdvertisingParameters adv_parameters(
        ble::advertising_type_t::CONNECTABLE_UNDIRECTED,
        ble::adv_interval_t(ble::millisecond_t(1000))
    );

    ble.gap().setAdvertisingParameters(ble::LEGACY_ADVERTISING_HANDLE, adv_parameters);
    ble.gap().setAdvertisingPayload(ble::LEGACY_ADVERTISING_HANDLE, adv_data_builder.getAdvertisingData());
    ble.gap().startAdvertising(ble::LEGACY_ADVERTISING_HANDLE);
    
    printf("BLE Started...\n");
}

// --- 7. SENSOR INIT ---
bool init_sensor() {
    uint8_t who;
    if (!read_reg(WHO_AM_I, who) || who != 0x6A) return false;
    
    write_reg(CTRL3_C, 0x44); // Block data update
    
    // Accel Config: 52Hz, 2g (From Code 2 & Code 1)
    write_reg(CTRL1_XL, 0x30); 
    
    // Gyro Config: 52Hz, 2000dps (From Code 1, Essential for Tremor)
    write_reg(CTRL2_G, 0x3C);  
    
    ThisThread::sleep_for(100ms);
    return true;
}

// --- 8. MAIN LOOP ---
int main() {
    i2c.frequency(400000);
    printf("\r\n=== Merged RTES System: FOG + Tremor/Dyskinesia ===\r\n");

    Thread ble_thread;
    ble_thread.start(callback(&event_queue, &EventQueue::dispatch_forever));
    BLE &ble = BLE::Instance();
    ble.onEventsToProcess(schedule_ble_events);
    ble.init(on_ble_init_complete);

    arm_rfft_fast_init_f32(&S, FFT_SIZE);
    
    if (!init_sensor()) {
        while(1) { printf("Sensor Fail\n"); ThisThread::sleep_for(1s); }
    }
    
    // Run calibration for Gyro
    calibrate();

    // State Variables
    bool is_walking = false;
    int walk_counter = 0;
    bool state_tremor = false;
    bool state_dyskinesia = false;
    bool state_fog = false;

    while (true) {
        // --- A. Data Acquisition ---
        int16_t gx, gy, gz, ax, ay, az;
        getRawGyroData(gx, gy, gz);
        getRawAccelData(ax, ay, az);

        // 1. Prepare FOG Input (Accel Z centered) - From Code 2
        float real_accel_z = az * 0.061f / 1000.0f;
        fft_input_fog[fft_idx] = real_accel_z - 1.0f; 

        // 2. Prepare Tremor Inputs (MagG & MagA) - From Code 1
        float magG;
        processMovingAverage(gx, gy, gz, magG);
        
        float real_accel_x = ax * (0.061f / 1000.0f);
        float real_accel_y = ay * (0.061f / 1000.0f);
        // Note: Code 1 calculated MagA on raw accel values converted to g
        float magA = sqrt(real_accel_x*real_accel_x + real_accel_y*real_accel_y + real_accel_z*real_accel_z);

        // Apply Hamming window as per Code 1 logic
        float hamming = 0.54f - 0.46f * arm_cos_f32(2.0f * PI * fft_idx / (CAPTURE_SAMPLES - 1));
        
        fft_input_gyro[fft_idx] = magG * hamming;
        fft_input_accel[fft_idx] = magA; // Code 1 didn't window Accel, but we can

        fft_idx++;

        // --- B. Signal Analysis ---
        if (fft_idx >= CAPTURE_SAMPLES) {
            
            // 1. Zero Padding for all buffers
            for (int i = CAPTURE_SAMPLES; i < FFT_SIZE; i++) {
                fft_input_fog[i] = 0.0f;
                fft_input_gyro[i] = 0.0f;
                fft_input_accel[i] = 0.0f;
            }

            // 2. Run FFTs
            // FFT for FOG (Accel Z)
            arm_rfft_fast_f32(&S, fft_input_fog, fft_output_fog, 0);
            arm_cmplx_mag_f32(fft_output_fog, fft_mag_fog, FFT_SIZE / 2);

            // FFT for Tremor (Gyro Mag)
            arm_rfft_fast_f32(&S, fft_input_gyro, fft_output_gyro, 0);
            arm_cmplx_mag_f32(fft_output_gyro, fft_mag_gyro, FFT_SIZE / 2);

            // FFT for Tremor (Accel Mag)
            arm_rfft_fast_f32(&S, fft_input_accel, fft_output_accel, 0);
            arm_cmplx_mag_f32(fft_output_accel, fft_mag_accel, FFT_SIZE / 2);


            // 3. Find Dominant Frequencies
            // -- FOG Analysis --
            float max_val_fog = 0.0f;
            int max_bin_fog = 0;
            for (int i = 1; i < FFT_SIZE / 2; i++) {
                if (fft_mag_fog[i] > max_val_fog) { max_val_fog = fft_mag_fog[i]; max_bin_fog = i; }
            }
            float dom_freq_fog = max_bin_fog * FREQ_BIN_SIZE;
            if (max_val_fog < THRES_MOVEMENT || dom_freq_fog < 0.5f) dom_freq_fog = 0.0f;

            // -- Tremor Analysis --
            float domGVal = 0.0f; int maxGBin = 0;
            float domAVal = 0.0f; int maxABin = 0;
            // Start from 3Hz (approx bin 15) to avoid DC/walking noise in tremor detection
            for(int i = 3; i < FFT_SIZE/2; i++){
                if(fft_mag_gyro[i] > domGVal){ domGVal = fft_mag_gyro[i]; maxGBin = i; }
                if(fft_mag_accel[i] > domAVal){ domAVal = fft_mag_accel[i]; maxABin = i; }
            }
            double domGFreq = maxGBin * FREQ_BIN_SIZE;
            double domAFreq = maxABin * FREQ_BIN_SIZE;


            // --- C. State Machine Logic ---
            state_tremor = false;
            state_dyskinesia = false;
            state_fog = false;
            int severity = 0;
            char ble_status_text[32];
            sprintf(ble_status_text, "Normal");

            // --- LOGIC 1: Walking & FOG (From Code 2) ---
            bool fog_detected_now = false;
            if (dom_freq_fog >= 1.0f && dom_freq_fog <= 2.0f && max_val_fog > THRES_WALKING) {
                walk_counter++;
                if (walk_counter >= 2) is_walking = true;
            } else {
                if (dom_freq_fog == 0.0f) { /* Let FOG logic handle */ } 
                else if (dom_freq_fog > 3.0f) { walk_counter = 0; }
            }

            if (is_walking) {
                if (dom_freq_fog == 0.0f) { 
                    state_fog = true;
                    is_walking = false;
                    walk_counter = 0;
                    fog_detected_now = true;
                    printf(">>> ALERT: FOG DETECTED <<<\n");
                }
            }

            // --- LOGIC 2: Tremor & Dyskinesia (From Code 1) ---
            // Only check if we aren't currently frozen (FOG takes priority)
            if (!fog_detected_now) {
                
                // Tremor Detection (3Hz - 5Hz)
                if ((domAVal >= TREMOR_MIN_MAG_A || domGVal >= TREMOR_MIN_MAG_G) && 
                    ((domGFreq >= 3.0 && domGFreq < 5.0) || (domAFreq >= 3.0 && domAFreq < 5.0)) &&
                    !((domGFreq >= 5.0 && domGFreq <= 7.0) || (domAFreq >= 5.0 && domAFreq <= 7.0))) 
                {
                    float combined_mag = sqrt(domGVal*domGVal + domAVal*domAVal);
                    severity = (int)((combined_mag / MAX_TREMOR_MAG) * 100);
                    if(severity > 100) severity = 100;
                    
                    state_tremor = true;
                    printf(">>> TREMOR DETECTED (Sev: %d%%) <<<\n", severity);
                    sprintf(ble_status_text, "Tremor %d%%", severity);
                }
                // Dyskinesia Detection (5Hz - 7Hz)
                else if ((domAVal >= TREMOR_MIN_MAG_A || domGVal >= TREMOR_MIN_MAG_G) && 
                         ((domGFreq >= 5.0 && domGFreq <= 7.0) || (domAFreq >= 5.0 && domAFreq <= 7.0)))
                {
                    float combined_mag = sqrt(domGVal*domGVal + domAVal*domAVal);
                    severity = (int)((combined_mag / MAX_DYSKINESIA_MAG) * 100);
                    if(severity > 100) severity = 100;

                    state_dyskinesia = true;
                    printf(">>> DYSKINESIA DETECTED (Sev: %d%%) <<<\n", severity);
                    sprintf(ble_status_text, "Dyskinesia %d%%", severity);
                }
            }

            // Set final text for BLE if FOG or Walking
            if (state_fog) sprintf(ble_status_text, "FOG Detect");
            else if (is_walking && !state_tremor && !state_dyskinesia) sprintf(ble_status_text, "Walking");

            // --- D. Update Outputs ---
            led_tremor = state_tremor;
            led_dyskinesia = state_dyskinesia;
            led_fog = state_fog;

            printf("FOG_Hz: %.2f Hz | G_Hz: %.2f Hz| G_Mag: %.2f dps | A_Hz: %.2f Hz | A_Mag: %.2f g | State: %s\n", dom_freq_fog, domGFreq, domGVal, domAFreq, domAVal, ble_status_text);

            if (pService) {
                pService->updateSymptom(ble_status_text);
                // We send the FOG freq if walking, otherwise the Gyro freq if Tremor
                float report_freq = (state_tremor || state_dyskinesia) ? (float)domGFreq : dom_freq_fog;
                pService->updateFrequency(report_freq);
            }

            fft_idx = 0;
        }

        ThisThread::sleep_for(19ms);
    }
}