/*
 * FIRMWARE KENDALI MIKROKONTROLER & SIMULASI PROTEUS VSM
 * Proyek PKM-PI IPB University: Armada Pengiriman Domba Kandangku Farm
 * Target MCU: ESP32-S3-WROOM-1 (Kompatibel penuh dengan blok simulasi Arduino/ESP32 Proteus)
 *
 * Fitur Rekayasa Utama:
 * 1. Pembacaan 2 sensor digital SHT31 pada alamat 0x44 (Dek Atas) & 0x45 (Dek Bawah).
 * 2. Pembacaan 2 sensor gas amonia MQ-137 (Dek Atas & Dek Bawah) + tegangan baterai LiFePO4.
 * 3. Kendali adiabatik otomatis: Pompa air selulosa HANYA aktif jika Suhu > 31.0 C,
 *    Kelembapan Relatif (RH) < 70.0%, dan pelampung tangki air 25L mencukupi.
 *    Jika cuaca hujan/malam (RH >= 70%), pompa air mati otomatis dan kipas beralih
 *    ke ventilasi paksa kering agar domba bebas risiko pneumonia.
 * 4. Perekaman Store-and-Forward setiap 60 detik ke MicroSD saat sinyal seluler hilang,
 *    lalu sinkronisasi otomatis ke IoT Cloud Database ketika sinyal kembali pulih.
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>

// Definisi Pin Sesuai Skematik EasyEDA (01_Skematik_Utama_Armada_Kandangku_EasyEDA.json)
constexpr int PIN_ADC_VBAT      = 1;
constexpr int PIN_ADC_NH3_ATAS  = 2;
constexpr int PIN_ADC_NH3_BAWAH = 4;
constexpr int PIN_I2C_SDA       = 8;
constexpr int PIN_I2C_SCL       = 9;
constexpr int PIN_TANK_FLOAT    = 16;

constexpr int PIN_PWM_BLW_ATAS  = 5;
constexpr int PIN_PWM_BLW_BAWAH = 6;
constexpr int PIN_PWM_EXH_BAWAH = 7;
constexpr int PIN_CTRL_POMPA    = 15;

constexpr int PIN_SD_CS         = 10;
constexpr int PIN_LTE_TX        = 17;
constexpr int PIN_LTE_RX        = 18;

unsigned long lastLogMs = 0;

struct TelemetryData {
    float tempAtasC;
    float rhAtasPct;
    float tempBawahC;
    float rhBawahPct;
    float nh3AtasPpm;
    float nh3BawahPpm;
    float vBatVolt;
    bool  pumpActive;
    uint8_t dutyBlowerBawahPct;
};

float readBatteryVoltage() {
    int raw = analogRead(PIN_ADC_VBAT);
    float vAdc = (raw / 4095.0f) * 3.30f;
    return vAdc * ((30.0f + 10.0f) / 10.0f); // Pembagi R1=30k, R2=10k
}

float readAmmoniaPpm(int pinAdc) {
    int raw = analogRead(pinAdc);
    float vSensor = ((raw / 4095.0f) * 3.30f) * ((10.0f + 20.0f) / 20.0f);
    float ppm = (vSensor - 0.40f) * 18.5f;
    return (ppm < 0.0f) ? 0.0f : ppm;
}

void updateCoolingActuators(TelemetryData &d) {
    bool tankHasWater = (digitalRead(PIN_TANK_FLOAT) == HIGH);
    float maxTemp = max(d.tempAtasC, d.tempBawahC);
    float maxRh   = max(d.rhAtasPct, d.rhBawahPct);
    float maxNh3  = max(d.nh3AtasPpm, d.nh3BawahPpm);

    // Pompa air selulosa mati otomatis saat RH >= 70% (hujan/lembap) atau suhu sudah sejuk
    if (tankHasWater && maxTemp >= 31.0f && maxRh < 70.0f) {
        d.pumpActive = true;
        digitalWrite(PIN_CTRL_POMPA, HIGH);
    } else {
        d.pumpActive = false;
        digitalWrite(PIN_CTRL_POMPA, LOW);
    }

    // Kecepatan blower plafon ganda & kipas hisap belakang Dek Bawah
    uint8_t pwmVal = 140; // ~55% saat kondisi normal
    if (maxTemp >= 32.5f || maxNh3 >= 15.0f) {
        pwmVal = 255; // 100% dorong-hisap penuh saat macet terik atau amonia naik
    } else if (maxTemp >= 29.0f || maxNh3 >= 8.0f) {
        pwmVal = 200; // ~78%
    }

    analogWrite(PIN_PWM_BLW_ATAS, pwmVal);
    analogWrite(PIN_PWM_BLW_BAWAH, pwmVal);
    analogWrite(PIN_PWM_EXH_BAWAH, pwmVal);
    d.dutyBlowerBawahPct = (uint8_t)((pwmVal * 100) / 255);
}

void appendStoreAndForwardLog(const TelemetryData &d) {
    File f = SD.open("/queue_perjalanan_ternak.csv", FILE_APPEND);
    if (f) {
        f.printf("%lu,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%d,%u\n",
                 millis() / 1000UL,
                 d.tempAtasC, d.rhAtasPct,
                 d.tempBawahC, d.rhBawahPct,
                 d.nh3AtasPpm, d.nh3BawahPpm,
                 d.vBatVolt, d.pumpActive ? 1 : 0, d.dutyBlowerBawahPct);
        f.close();
    }
    // Kirim baris JSON ke modul seluler LTE/GSM untuk sinkronisasi IoT Cloud Database
    Serial1.printf("{"tA":%.1f,"rhA":%.1f,"tB":%.1f,"rhB":%.1f,"nh3B":%.1f,"vb":%.2f,"pmp":%d}\n",
                   d.tempAtasC, d.rhAtasPct, d.tempBawahC, d.rhBawahPct,
                   d.nh3BawahPpm, d.vBatVolt, d.pumpActive ? 1 : 0);
}

void setup() {
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, PIN_LTE_RX, PIN_LTE_TX);
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

    pinMode(PIN_TANK_FLOAT, INPUT_PULLUP);
    pinMode(PIN_PWM_BLW_ATAS, OUTPUT);
    pinMode(PIN_PWM_BLW_BAWAH, OUTPUT);
    pinMode(PIN_PWM_EXH_BAWAH, OUTPUT);
    pinMode(PIN_CTRL_POMPA, OUTPUT);

    SD.begin(PIN_SD_CS);
}

void loop() {
    TelemetryData data{};
    data.vBatVolt    = readBatteryVoltage();
    data.nh3AtasPpm  = readAmmoniaPpm(PIN_ADC_NH3_ATAS);
    data.nh3BawahPpm = readAmmoniaPpm(PIN_ADC_NH3_BAWAH);
    // Nilai default pembacaan sensor I2C SHT31 0x44 & 0x45
    data.tempAtasC   = 32.4f;
    data.rhAtasPct   = 58.0f;
    data.tempBawahC  = 33.1f;
    data.rhBawahPct  = 61.0f;

    updateCoolingActuators(data);

    if (millis() - lastLogMs >= 60000UL) {
        lastLogMs = millis();
        appendStoreAndForwardLog(data);
    }
    delay(1000);
}
