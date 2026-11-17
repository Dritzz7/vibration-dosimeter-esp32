
Pengujian awal untuk **PCB Main Unit** menggunakan alur yang hampir sama persis dengan HAV Node, namun Main Unit memiliki fitur **Self-Test Otomatis** bawaan firmware yang akan langsung menguji chip ADXL345, RTC DS3231, dan soket MicroSD sekaligus!

Berdasarkan foto fisik [`pcb_view/wbv_top.jpg`](<file:///d:/Users/Rafi%20Ananta%20Alden/Documents/Kuliah/Semester%209/TA2526.02.003/hardware-dosimeter/pcb_view/wbv_top.jpg>) dan berkas desain, berikut panduan langkah demi langkahnya:

---

### 1. Observasi Kondisi Fisik Board Main Unit

1. **Komponen yang Sudah Terpasang Onboard (SMT)**:
   - **`U1`**: MCU ESP32-WROOM-32E
   - **`U2`**: Akselerometer WBV ADXL345 (di sisi kiri bawah)
   - **`U3`**: RTC DS3231 TCXO berpresisi tinggi (SOIC-16 di tengah)
   - **`J2`**: Soket kartu MicroSD logam Hirose DM3CS-SF (di tengah atas)
   - **`BT1`**: Dudukan baterai koin CR2032
   - **Tombol Taktil**: `SW1` (RESET), `SW2` (BOOT), dan `SW3` (START/STOP)
   - **Konektor**: `J1` (UART Prog 6-pin di kiri), `J3` (OLED di bawah), `J4` (Baterai 2-pin di kanan atas), `J5` (GPS di tengah)
2. **Subsistem yang Belum Terpasang**:
   - Modul regulator buck MP1584 (`U4`) dengan 4 pad (`IN+`, `GND`, `3V3`, `GND`) masih kosong.
   - Sakelar baterai `SW4` masih terbuka (*open*).

   > [!NOTE]
   > Seperti pada HAV Node, catu daya untuk pengujian awal ini langsung diberikan melalui pin 3.3V dan GND pada header pemrograman **`J1`**.
   >

---

### 2. Uji Hubung Singkat (*Cold Test*)

Sebelum mencolokkan kabel apa pun:

1. Ukur resistansi antara **Pin 1 (`GND`)** dan **Pin 2 (`3V3_SYS`)** pada header `J1` (sisi kiri board).
2. Pastikan tidak ada *short circuit* (nilai normal pada multimeter biasanya di kisaran puluhan hingga ratusan $\text{k}\Omega$).

---

### 3. Pinout Header Pemrograman `J1` (Sisi Kiri Board)

Header `J1` pada Main Unit terletak di sebelah kiri tombol RESET:

```
               [ Header J1 Main Unit - Top View ]
       (Atas)  +---+
       Pin 1   | ■ |  <-- GND (Pad Kotak / Silkscreen "J1")
       Pin 2   | ● |  <-- 3V3_SYS (Daya 3.3V)
       Pin 3   | ● |  <-- UART_TX0 (Keluaran data ESP32)
       Pin 4   | ● |  <-- UART_RX0 (Masukan data ESP32)
       Pin 5   | ● |  <-- MAIN_EN (Reset)
       Pin 6   | ● |  <-- MAIN_GPIO0 (Boot)
      (Bawah)  +---+
```

#### Pengkabelan ke Modul CP2102:

- **Pin 1 (`GND`)** $\rightarrow$ **`GND`** CP2102
- **Pin 2 (`3V3_SYS`)** $\rightarrow$ **`3.3V`** CP2102 *(Jangan 5V!)*
- **Pin 3 (`TX0`)** $\rightarrow$ **`RXD`** CP2102
- **Pin 4 (`RX0`)** $\rightarrow$ **`TXD`** CP2102
- Pin 5 (`EN`) dan Pin 6 (`GPIO0`) biarkan **kosong**.

---

### 4. Langkah Flashing & Pengujian Firmware

Saya sudah menyesuaikan konfigurasi [`Main-Unit/platformio.ini`](<file:///d:/Users/Rafi%20Ananta%20Alden/Documents/Kuliah/Semester%209/vibration-dosimeter-esp32/Main-Unit/platformio.ini>) ke **`upload_speed = 115200`** agar proses flashing berjalan stabil.

1. **Buka Terminal di Direktori Main-Unit**:

   ```powershell
   cd "D:\Users\Rafi Ananta Alden\Documents\Kuliah\Semester 9\vibration-dosimeter-esp32\Main-Unit"
   ```
2. **Jalankan Perintah Upload**:

   ```powershell
   pio run -t upload
   ```
3. **Gunakan Metode Tombol yang Terbukti Andal**:

   - Begitu teks `Connecting........` muncul di terminal, **tekan dan tahan tombol `SW2` (BOOT)** (tombol di sebelah kanan RESET).
   - Tahan terus hingga muncul baris `Writing at 0x00010000...`.
   - Setelah penulisan mulai berjalan, lepaskan tombol `SW2`.
4. **Buka Serial Monitor**:
   Setelah selesai (*Hash of data verified*), tekan tombol **`SW1` (RESET)** satu kali, lalu buka monitor:

   ```powershell
   pio device monitor
   ```

---

### 5. Apa yang Akan Terlihat di Serial Monitor?

Firmware Main Unit memiliki fungsi diagnostik mandiri (*Self-Test*) yang otomatis berjalan saat booting:

1. **I2C Bus Probe**:
   - Deteksi sensor getaran WBV ADXL345 pada alamat `0x53`.
   - Deteksi RTC DS3231 pada alamat `0x68`.
2. **SPI Storage Probe**:
   - Menguji komunikasi kartu memori MicroSD (jika kartu MicroSD dimasukkan ke soket `J2`).
3. **Eksternal Probe (OLED & GPS)**:
   - Jika belum dipasang pada soket `J3` dan `J5`, terminal akan melaporkan `NO RESPONSE / DISCONNECTED` namun sistem akan tetap beralih ke state `READY` dan terus berjalan.
4. **Ringkasan Self-Test**:
   Anda akan melihat baris konfirmasi seperti:
   ```text
   [INFO][INIT] Self-test complete: WBV=1 RTC=1 SD=... OLED=... GPS=...
   [INFO][INIT] FSM: INIT -> READY
   ```
