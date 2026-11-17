# Catatan Implementasi & Verifikasi Integrasi PCB (HAV + Main Unit)

- **Status Pengujian**: **VERIFIED & PASSED (Integrasi End-to-End Berhasil)**
- **Tanggal Pengujian**: 17 November 2026
- **Lingkup Pengujian**: Akuisisi simultan HAV Node (BLE GATT Server) $\rightarrow$ Main Unit (BLE GATT Client + WBV ADXL345 + DS3231 RTC + MicroSD Logger) $\rightarrow$ Analisis Pasca-Pengujian (`util/calc_dosimeter.py`).

---

## 1. Ringkasan Eksekutif

Pengujian integrasi awal kedua PCB fabrikasi (**HAV Node** dan **Main Unit**) berjalan sukses secara *end-to-end*:

1. **Komunikasi Nirkabel BLE**: Main Unit (`COM13`) berhasil memindai, terhubung, dan menerima notifikasi paket CSV 1 Hz dari HAV Node (`COM3`, 3200 sampel/epoch via SPI 5 MHz) secara kontinu (`seq=58` s.d. `140`) tanpa kegagalan koneksi.
2. **Akuisisi Simultan & Penyimpanan MicroSD**: Main Unit mengakuisisi sensor getaran WBV lokal (200 sampel/epoch @ 200 Hz) sekaligus mencatat data gabungan HAV, WBV, timestamp RTC, dan kolom GPS ke berkas `/dosimeter.csv` pada kartu MicroSD selama **99 detik** (`11:47:30`–`11:49:08`).
3. **Kontrol HMI**: Tombol `SW3` (`START/STOP`) merespons normal untuk mengakhiri sesi logging (`FSM: LOGGING -> READY (user stopped)`).
4. **Pipeline Analisis ISO**: Skrip `util/calc_dosimeter.py` berhasil memproses `f:\dosimeter.csv` dan menghasilkan laporan serta dasbor grafik sesuai standar **ISO 5349-1** dan **ISO 2631-1**.

![Setup Pengujian Awal PCB Terintegrasi](../media/pcb_integrated_test_setup.jpg)

---

## 2. Hasil Pengujian & Analisis Data (`f:\dosimeter.csv`)

### A. Ringkasan Metrik Pasca-Pengujian (`calc_dosimeter.py`)
- **Durasi Log**: `00h 01m 39s` (99 sampel @ 1 Hz)
- **Hand-Arm Vibration (ISO 5349-1)**:
  - RMS Ekuivalen: $a_{hwx,eq} = 1.2743\,\text{m/s}^2$, $a_{hwy,eq} = 0.7665\,\text{m/s}^2$, $a_{hwz,eq} = 0.9156\,\text{m/s}^2$
  - Vector Total ($a_{hv,eq}$): **$1.7463\,\text{m/s}^2$** (puncak sesaat tercatat $4.8520\,\text{m/s}^2$)
  - Paparan Harian 8-Jam $A_{HAV}(8)$: **$0.1024\,\text{m/s}^2$** (Batas EAV $2.50\,\text{m/s}^2$, ELV $5.00\,\text{m/s}^2$ $\rightarrow$ **OK / SAFE**)
- **Whole-Body Vibration (ISO 2631-1)**:
  - RMS Ekuivalen: $a_{wx,eq} = 0.1903\,\text{m/s}^2$, $a_{wy,eq} = 0.1865\,\text{m/s}^2$, $a_{wz,eq} = 0.7942\,\text{m/s}^2$
  - Terbobot Arah ($k_x=1.4, k_y=1.4, k_z=1.0$): $1.4\,a_{wx} = 0.2664\,\text{m/s}^2$, $1.4\,a_{wy} = 0.2612\,\text{m/s}^2$, $1.0\,a_{wz} = 0.7942\,\text{m/s}^2$
  - Sumbu Dominan $A_{WBV}(8)$: **$0.0466\,\text{m/s}^2$** (Sumbu Z); Vector Total $A_v(8) = 0.0514\,\text{m/s}^2$
  - VDV Total Kombinasi: **$3.4634\,\text{m/s}^{1.75}$** ($\text{eVDV} = 3.8747\,\text{m/s}^{1.75}$) $\rightarrow$ **OK / SAFE**

![Dasbor Analisis Vibration Dosimeter](../media/vibration_dosimeter_analysis_dashboard_11-17-26.png)

---

## 3. Catatan Anomali & Rekomendasi Perbaikan Firmware

Selama 99 detik pengujian integrasi ditemukan 3 catatan teknis untuk penyempurnaan firmware berikutnya:

1. **Glitch Pembacaan Timestamp RTC (`2165-85-165 165:165:85`)**:
   - Muncul 2 kali pada CSV (`11:48:04` dan `11:48:49`). Nilai `2165-85-165 165:165:85` merupakan hasil dekode byte `0xFF` ketika transaksi I2C ke DS3231 gagal/NACK.
   - **Akar Masalah**: Bus I2C (`Wire`) diakses bersamaan oleh task `vTaskWBVAcquisition` (Core 0, 200 Hz) dan `vTaskDataLogger` / `vTaskHMIAndController` (Core 1, 1 Hz) tanpa *mutex* bersama untuk `Wire`.
   - **Solusi**: Tambahkan *mutex* global `xMutexI2C` yang melindungi seluruh transaksi I2C (ADXL345, DS3231, OLED).
2. **Satu Epoch HAV Bernilai `0.0000` (`11:48:50`)**:
   - Pada `11:48:49` masuk paket `seq=117`, sedangkan `seq=118` baru diterima di `11:48:51`, sehingga di `11:48:50` tercatat `0.0000`.
   - **Akar Masalah**: *Clock drift* alami antara interval 3200 sampel ADXL345 ($\approx 1004\text{ ms}$) dan periode loop `vTaskDataLogger` ($1000\text{ ms}$), sehingga sekali setiap $\sim 250$ detik satu jendela logger terlewat sepersekian milidetik.
   - **Solusi**: Gunakan *hold-last-valid* singkat atau sinkronisasi penanda *missing epoch* (`NaN`) agar tidak terbaca sebagai nol murni saat perhitungan RMS/VDV.
3. **Status GPS (`fix=0, sat=0`)**:
   - Pengujian dilakukan di dalam ruangan (*indoor*), sehingga modul GPS belum mengunci satelit (`fix_valid=0`), namun format kolom CSV telah terisi dengan benar. Pengujian *outdoor* diperlukan pada tahap uji lapangan berikutnya.
