#include <Arduino.h>
#include <TinyGPSPlus.h>

// KONFIGURASI PIN 
#define TRIG_ATAS   5
#define ECHO_ATAS   18

#define TRIG_DEPAN  22
#define ECHO_DEPAN  23

#define TRIG_BAWAH  19
#define ECHO_BAWAH  21

#define PIN_GETAR   14
#define PIN_BUZZER  13
#define TOMBOL      4

#define GPS_RX      16
#define SIM_RX      26
#define SIM_TX      27

// KONFIGURASI TELEGRAM
const String APN = "internet"; // sesuaikan APN
const String BOT_TOKEN = "isi_token_bot";
const String CHAT_ID = "isi_chat_id";

// SERIAL & GPS
HardwareSerial gpsSerial(2);
HardwareSerial simSerial(1);
TinyGPSPlus gps;

bool pernahFix = false;
double latTerakhir = 0;
double lonTerakhir = 0;
String utcTerakhir = "Tidak tersedia";
unsigned long msFixTerakhir = 0;
const unsigned long BATAS_GPS_BARU = 2000;

// TOMBOL
bool rawLama = HIGH;
bool tombolStabil = HIGH;
unsigned long waktuPerubahan = 0;
unsigned long awalTekan = 0;

const unsigned long DEBOUNCE = 40;
const unsigned long TEKAN_LAMA = 3000;

// SENSOR ULTRASONIK & POLA GETAR
const unsigned long INTERVAL_SENSOR_MS = 70; // Dipicu bergantian tiap 70 ms
unsigned long terakhirBacaSensor = 0;
uint8_t giliranSensor = 0; // 0: Atas, 1: Depan, 2: Bawah

float jarakAtas = 999.0;
float jarakDepan = 999.0;
float jarakBawah = 10.0;
uint8_t hitunganPermukaanTurun = 0;

enum PolaGetar {
  GETAR_MATI,
  GETAR_LAMBAT,
  GETAR_SEDANG,
  GETAR_CEPAT,
  GETAR_PERMUKAAN_TURUN
};

PolaGetar polaAktif = GETAR_MATI;
unsigned long terakhirToggleGetar = 0;
bool statusGetar = false;
uint8_t langkahPolaTurun = 0;

// SNAPSHOT LOKASI
struct LokasiSOS {
  bool ada = false;
  bool terbaru = false;
  double lat = 0;
  double lon = 0;
  String waktu = "Tidak tersedia";
  unsigned long usia = 0;
};

LokasiSOS lokasiSaatTekan;

// FUNGSI AKTUATOR BANTU (BLOCKING SINGKAT)
void bunyiBuzzer(uint8_t jumlah) {
  for (uint8_t i = 0; i < jumlah; i++) {
    digitalWrite(PIN_BUZZER, HIGH);
    delay(180);
    digitalWrite(PIN_BUZZER, LOW);
    if (i < jumlah - 1) delay(180);
  }
}

void getarDuaKaliPanjang() {
  digitalWrite(PIN_GETAR, LOW);
  delay(100);
  for (int i = 0; i < 2; i++) {
    digitalWrite(PIN_GETAR, HIGH);
    delay(600);
    digitalWrite(PIN_GETAR, LOW);
    if (i == 0) delay(250);
  }
  statusGetar = false;
}

// MEMBACA SATU SENSOR ULTRASONIK (CM)
float ukurJarak(uint8_t pinTrig, uint8_t pinEcho) {
  digitalWrite(pinTrig, LOW);
  delayMicroseconds(2);
  digitalWrite(pinTrig, HIGH);
  delayMicroseconds(10);
  digitalWrite(pinTrig, LOW);

  // Timeout 25000 us (~430 cm, sesuai batas maks 400 cm)
  unsigned long durasi = pulseIn(pinEcho, HIGH, 25000UL);
  if (durasi == 0) {
    return -1.0; // Tidak terbaca / di luar jangkauan
  }

  float jarak = (durasi * 0.0343f) / 2.0f;
  if (jarak < 2.0f || jarak > 400.0f) {
    return -1.0;
  }
  return jarak;
}

// LOGIKA DETEKSI RINTANGAN (BERGANTIAN 70 MS)
void updateSensorUltrasonik() {
  unsigned long sekarang = millis();
  if (sekarang - terakhirBacaSensor < INTERVAL_SENSOR_MS) return;
  terakhirBacaSensor = sekarang;

  if (giliranSensor == 0) {
    float d = ukurJarak(TRIG_ATAS, ECHO_ATAS);
    jarakAtas = (d > 0) ? d : 999.0;
  } else if (giliranSensor == 1) {
    float d = ukurJarak(TRIG_DEPAN, ECHO_DEPAN);
    jarakDepan = (d > 0) ? d : 999.0;
  } else {
    float d = ukurJarak(TRIG_BAWAH, ECHO_BAWAH);
    if (d > 0) {
      jarakBawah = d;
      if (jarakBawah > 10.0f) {
        if (hitunganPermukaanTurun < 3) hitunganPermukaanTurun++;
      } else {
        hitunganPermukaanTurun = 0;
      }
    } else {
      // Tidak ada pantulan ke bawah dianggap potensi lubang/turun
      if (hitunganPermukaanTurun < 3) hitunganPermukaanTurun++;
    }
  }

  giliranSensor = (giliranSensor + 1) % 3;

  // Tentukan pola getar (Prioritas 1: Permukaan turun >= 3x berturut-turut)
  PolaGetar polaBaru = GETAR_MATI;

  if (hitunganPermukaanTurun >= 3) {
    polaBaru = GETAR_PERMUKAAN_TURUN;
  } else {
    float terdekat = min(jarakAtas, jarakDepan);
    if (terdekat <= 50.0f) {
      polaBaru = GETAR_CEPAT;
    } else if (terdekat <= 100.0f) {
      polaBaru = GETAR_SEDANG;
    } else if (terdekat <= 150.0f) {
      polaBaru = GETAR_LAMBAT;
    } else {
      polaBaru = GETAR_MATI;
    }
  }

  if (polaBaru != polaAktif) {
    polaAktif = polaBaru;
    langkahPolaTurun = 0;
    terakhirToggleGetar = 0;
  }
}

// KONTROL POLA MOTOR GETAR (NON-BLOCKING)
void jalankanPolaGetar() {
  unsigned long sekarang = millis();

  if (polaAktif == GETAR_MATI) {
    if (statusGetar) {
      digitalWrite(PIN_GETAR, LOW);
      statusGetar = false;
    }
    return;
  }

  if (polaAktif == GETAR_PERMUKAAN_TURUN) {
    // 3 kali getaran pendek lalu jeda
    unsigned long durasiLangkah[] = {120, 120, 120, 120, 120, 500};
    bool stateLangkah[] = {true, false, true, false, true, false};

    if (terakhirToggleGetar == 0 ||
        sekarang - terakhirToggleGetar >= durasiLangkah[langkahPolaTurun]) {
      terakhirToggleGetar = sekarang;
      statusGetar = stateLangkah[langkahPolaTurun];
      digitalWrite(PIN_GETAR, statusGetar ? HIGH : LOW);
      langkahPolaTurun = (langkahPolaTurun + 1) % 6;
    }
    return;
  }

  unsigned long intervalOn = 150;
  unsigned long intervalOff = 600;

  if (polaAktif == GETAR_CEPAT) {
    intervalOn = 100;
    intervalOff = 100;
  } else if (polaAktif == GETAR_SEDANG) {
    intervalOn = 150;
    intervalOff = 300;
  } else if (polaAktif == GETAR_LAMBAT) {
    intervalOn = 150;
    intervalOff = 650;
  }

  unsigned long batas = statusGetar ? intervalOn : intervalOff;
  if (terakhirToggleGetar == 0 || sekarang - terakhirToggleGetar >= batas) {
    terakhirToggleGetar = sekarang;
    statusGetar = !statusGetar;
    digitalWrite(PIN_GETAR, statusGetar ? HIGH : LOW);
  }
}

// WAKTU UTC
String ambilWaktuUTC() {
  if (!gps.date.isValid() || !gps.time.isValid()) {
    return "Tidak tersedia";
  }
  char buf[32];
  snprintf(
    buf, sizeof(buf),
    "%04d-%02d-%02dT%02d:%02d:%02dZ",
    gps.date.year(), gps.date.month(), gps.date.day(),
    gps.time.hour(), gps.time.minute(), gps.time.second()
  );
  return String(buf);
}

void bacaGPS() {
  while (gpsSerial.available()) {
    char c = gpsSerial.read();
    if (gps.encode(c)) {
      if (gps.location.isValid() && gps.location.isUpdated()) {
        latTerakhir = gps.location.lat();
        lonTerakhir = gps.location.lng();
        utcTerakhir = ambilWaktuUTC();
        msFixTerakhir = millis();
        pernahFix = true;
      }
    }
  }
}

LokasiSOS ambilSnapshot() {
  bacaGPS();
  LokasiSOS data;
  if (!pernahFix) return data;

  data.ada = true;
  data.lat = latTerakhir;
  data.lon = lonTerakhir;
  data.waktu = utcTerakhir;

  unsigned long umur = millis() - msFixTerakhir;
  data.terbaru = umur < BATAS_GPS_BARU;
  data.usia = (umur + 500UL) / 1000UL;
  return data;
}

// PESAN TELEGRAM & URL ENCODE
String buatPesan(LokasiSOS data) {
  String pesan =
    "🚨 PERMINTAAN BANTUAN DARURAT\n"
    "Tombol tongkat pintar ditekan.\n\n";

  if (!data.ada) {
    pesan +=
      "⚠️ GPS belum memperoleh koordinat valid.\n"
      "Lokasi pengguna belum tersedia.";
    return pesan;
  }

  if (data.terbaru) {
    pesan += "✅ GPS: lokasi terbaru yang tersedia saat tombol ditekan.\n\n";
  } else {
    pesan +=
      "⚠️ GPS: tidak ada posisi terbaru.\n"
      "Koordinat berikut merupakan LOKASI TERAKHIR YANG TERCATAT "
      "(BUKAN posisi real-time).\n\n";
  }

  pesan += "Waktu pengambilan GPS (UTC): " + data.waktu + "\n";

  if (!data.terbaru) {
    pesan += "Usia lokasi saat tombol ditekan: sekitar " + String(data.usia) + " detik.\n";
    pesan += "Pengguna mungkin sudah berpindah dari titik tersebut.\n";
  }

  pesan += "\nGoogle Maps:\nhttps://www.google.com/maps?q=";
  pesan += String(data.lat, 6) + "," + String(data.lon, 6);
  return pesan;
}

String urlEncode(const String &teks) {
  const char *hex = "0123456789ABCDEF";
  String hasil;
  hasil.reserve(teks.length() * 3);

  for (size_t i = 0; i < teks.length(); i++) {
    uint8_t c = (uint8_t)teks[i];
    if ((c >= 'A' && c <= 'Z') ||
        (c >= 'a' && c <= 'z') ||
        (c >= '0' && c <= '9') ||
        c == '-' || c == '_' || c == '.' || c == '~') {
      hasil += (char)c;
    } else {
      hasil += '%';
      hasil += hex[c >> 4];
      hasil += hex[c & 15];
    }
  }
  return hasil;
}

// KOMUNIKASI SIMCOM A7670C
String tungguModem(const String &target, unsigned long timeout, bool sembunyikan = false) {
  String respons;
  unsigned long mulai = millis();

  while (millis() - mulai < timeout) {
    bacaGPS();
    while (simSerial.available()) {
      char c = simSerial.read();
      respons += c;
      if (!sembunyikan) Serial.write(c);
      if (respons.length() > 6000) respons.remove(0, 1000);

      int pos = respons.indexOf(target);
      if (pos >= 0) {
        if (target == "\r\nOK\r\n") return respons;
        if (respons.indexOf('\n', pos) >= 0) return respons;
      }
      if (respons.indexOf("\r\nERROR\r\n") >= 0 || respons.indexOf("+CME ERROR:") >= 0) {
        return respons;
      }
    }
    delay(2);
  }
  Serial.println("\n[TIMEOUT MODEM]");
  return respons;
}

String kirimAT(const String &cmd, const String &target = "\r\nOK\r\n", unsigned long timeout = 10000, bool rahasia = false) {
  while (simSerial.available()) simSerial.read();
  if (rahasia) {
    Serial.println("\n>>> URL TELEGRAM DISEMBUNYIKAN");
  } else {
    Serial.println("\n>>> " + cmd);
  }
  simSerial.println(cmd);
  return tungguModem(target, timeout, rahasia);
}

bool atOK(const String &cmd, unsigned long timeout = 10000, bool rahasia = false) {
  String r = kirimAT(cmd, "\r\nOK\r\n", timeout, rahasia);
  return r.indexOf("\r\nOK\r\n") >= 0;
}

bool kirimTelegram(const String &pesan) {
  Serial.println("\n======================\nMENGIRIM SOS VIA 4G\n======================");

  if (!atOK("AT", 5000)) return false;

  String sim = kirimAT("AT+CPIN?");
  if (sim.indexOf("+CPIN: READY") < 0) return false;

  kirimAT("AT+CSQ");
  kirimAT("AT+CEREG?");

  if (!atOK("AT+CGDCONT=1,\"IP\",\"" + APN + "\"")) return false;
  if (!atOK("AT+CGATT=1", 30000)) return false;
  if (!atOK("AT+CGACT=1,1", 30000)) return false;

  if (!atOK("AT+CSSLCFG=\"sslversion\",0,3")) return false;
  if (!atOK("AT+CSSLCFG=\"authmode\",0,0")) return false;
  if (!atOK("AT+CSSLCFG=\"enableSNI\",0,1")) return false;

  kirimAT("AT+HTTPTERM", "\r\nOK\r\n", 3000);
  if (!atOK("AT+HTTPINIT", 60000)) return false;

  bool berhasil = false;
  do {
    if (!atOK("AT+HTTPPARA=\"SSLCFG\",0")) break;

    String url =
      "https://api.telegram.org/bot" + BOT_TOKEN +
      "/sendMessage?chat_id=" + urlEncode(CHAT_ID) +
      "&text=" + urlEncode(pesan);

    if (!atOK("AT+HTTPPARA=\"URL\",\"" + url + "\"", 15000, true)) break;

    String hasil = kirimAT("AT+HTTPACTION=0", "+HTTPACTION:", 90000);
    if (hasil.indexOf("+HTTPACTION: 0,200,") < 0) break;

    Serial.println("\n[OK] HTTP 200");
    String balasan = kirimAT("AT+HTTPREAD=0,2000", "+HTTPREAD: 0", 20000, true);
    if (balasan.indexOf("\"ok\":true") >= 0) {
      berhasil = true;
      Serial.println("[OK] TELEGRAM MENERIMA PESAN");
    }
  } while (false);

  kirimAT("AT+HTTPTERM", "\r\nOK\r\n", 10000);
  return berhasil;
}

// PROSES SOS (DENGAN 1X PERCOBAAN ULANG & UMPAN BALIK)
void prosesSOS(LokasiSOS data) {
  // Hentikan getaran rintangan sementara saat kirim SOS
  digitalWrite(PIN_GETAR, LOW);
  statusGetar = false;

  String pesan = buatPesan(data);
  Serial.println("\n======= PESAN SOS =======\n" + pesan + "\n=========================");

  bool sukses = kirimTelegram(pesan);
  if (!sukses) {
    Serial.println("Mencoba ulang pengiriman SOS...");
    sukses = kirimTelegram(pesan);
  }

  if (sukses) {
    Serial.println("SOS BERHASIL DIKIRIM!");
    getarDuaKaliPanjang(); // 2 getaran panjang jika HTTP 200
  } else {
    Serial.println("SOS GAGAL TERKIRIM!");
    bunyiBuzzer(3); // 3 kali bunyi buzzer jika tetap gagal
  }
}

// PEMERIKSAAN MANDIRI (SELF-CHECK)
bool cekSatuUltrasonik(uint8_t trig, uint8_t echo) {
  uint8_t valid = 0;
  for (int i = 0; i < 5; i++) {
    float d = ukurJarak(trig, echo);
    if (d > 0) valid++;
    delay(60);
  }
  return valid >= 3; // Minimal 3 dari 5 pembacaan valid
}

void jalankanSelfCheck() {
  Serial.println("MEMULAI SELF-CHECK...");
  Serial.println("======================");

  // 1. Hentikan getaran sementara
  digitalWrite(PIN_GETAR, LOW);
  statusGetar = false;

  // 2. Periksa 3 sensor ultrasonik 
  bool okAtas  = cekSatuUltrasonik(TRIG_ATAS, ECHO_ATAS);
  bool okDepan = cekSatuUltrasonik(TRIG_DEPAN, ECHO_DEPAN);
  bool okBawah = cekSatuUltrasonik(TRIG_BAWAH, ECHO_BAWAH);
  bool ultrasonikOK = okAtas && okDepan && okBawah;

  Serial.printf("Ultrasonik -> Atas:%d Depan:%d Bawah:%d\n", okAtas, okDepan, okBawah);

  // 3. Periksa GPS (tunggu koordinat maks 15 detik)
  bool gpsOK = pernahFix;
  unsigned long mulaiGPS = millis();
  while (!gpsOK && (millis() - mulaiGPS < 15000UL)) {
    bacaGPS();
    if (pernahFix && gps.location.isValid()) {
      gpsOK = true;
      break;
    }
    delay(10);
  }
  Serial.printf("GPS -> %s\n", gpsOK ? "OK" : "GAGAL");

  // 4. Periksa modul 4G SIMCom A7670C
  bool modemOK = false;
  if (atOK("AT", 3000)) {
    String cpin = kirimAT("AT+CPIN?", "\r\nOK\r\n", 5000);
    String cereg = kirimAT("AT+CEREG?", "\r\nOK\r\n", 5000);
    String cgact = kirimAT("AT+CGACT?", "\r\nOK\r\n", 5000);

    bool simReady = cpin.indexOf("+CPIN: READY") >= 0;
    bool regOK = (cereg.indexOf(",1") >= 0 || cereg.indexOf(",5") >= 0);
    bool pdpOK = cgact.indexOf("+CGACT: 1,1") >= 0;

    if (!pdpOK && simReady && regOK) {
      atOK("AT+CGDCONT=1,\"IP\",\"" + APN + "\"", 5000);
      atOK("AT+CGATT=1", 15000);
      pdpOK = atOK("AT+CGACT=1,1", 15000);
    }
    modemOK = simReady && regOK && pdpOK;
  }
  Serial.printf("Modul 4G -> %s\n", modemOK ? "OK" : "GAGAL");

  // 5. Pola bunyi buzzer: 1x Ultrasonik gagal, 2x GPS gagal, 3x 4G gagal, 4x Semua normal
  if (ultrasonikOK && gpsOK && modemOK) {
    bunyiBuzzer(4);
  } else {
    if (!ultrasonikOK) {
      bunyiBuzzer(1);
      delay(600);
    }
    if (!gpsOK) {
      bunyiBuzzer(2);
      delay(600);
    }
    if (!modemOK) {
      bunyiBuzzer(3);
    }
  }

  // Reset hitungan turun agar kembali normal setelah self-check
  hitunganPermukaanTurun = 0;
  Serial.println("SELF-CHECK SELESAI.\n");
}

// MONITOR SERIAL (DEBUG)
void tampilStatus() {
  Serial.printf("Jarak (cm) -> Atas: %.1f | Depan: %.1f | Bawah: %.1f | Pola: %d | GPS: %s\n",
                jarakAtas, jarakDepan, jarakBawah, polaAktif, pernahFix ? "FIX" : "NO-FIX");
}

// SETUP
void setup() {
  Serial.begin(9600);
  Serial.setTimeout(100);

  pinMode(TRIG_ATAS, OUTPUT);
  pinMode(ECHO_ATAS, INPUT);
  pinMode(TRIG_DEPAN, OUTPUT);
  pinMode(ECHO_DEPAN, INPUT);
  pinMode(TRIG_BAWAH, OUTPUT);
  pinMode(ECHO_BAWAH, INPUT);

  pinMode(PIN_GETAR, OUTPUT);
  digitalWrite(PIN_GETAR, LOW);

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  pinMode(TOMBOL, INPUT_PULLUP);

  gpsSerial.setRxBufferSize(2048);
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, -1);
  simSerial.begin(115200, SERIAL_8N1, SIM_RX, SIM_TX);

  delay(3000);

  Serial.println("TONGKAT PINTAR ESP32 FULL");
  atOK("ATE0", 3000);
}

// LOOP UTAMA
void loop() {
  bacaGPS();
  updateSensorUltrasonik();
  jalankanPolaGetar();

  unsigned long sekarang = millis();

  //  PEMBACAAN PUSH BUTTON
  bool raw = digitalRead(TOMBOL);
  if (raw != rawLama) {
    waktuPerubahan = sekarang;
  }
  rawLama = raw;

  if (sekarang - waktuPerubahan >= DEBOUNCE && raw != tombolStabil) {
    tombolStabil = raw;

    if (raw == LOW) {
      awalTekan = sekarang;
      lokasiSaatTekan = ambilSnapshot();
    } else {
      unsigned long durasi = sekarang - awalTekan;
      if (durasi < TEKAN_LAMA) {
        prosesSOS(lokasiSaatTekan);
      } else {
        jalankanSelfCheck();
      }
    }
  }

  // PERINTAH TES VIA SERIAL MONITOR
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "SOS") {
      prosesSOS(ambilSnapshot());
    } else if (cmd == "CHECK") {
      jalankanSelfCheck();
    }
  }

  // LOG SERIAL TIAP 2 DETIK
  static unsigned long terakhirMonitor = 0;
  if (sekarang - terakhirMonitor >= 2000) {
    terakhirMonitor = sekarang;
    tampilStatus();
  }

  delay(2);
}