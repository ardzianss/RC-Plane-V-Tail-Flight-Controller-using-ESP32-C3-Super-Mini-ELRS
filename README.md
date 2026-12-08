# RFDNet Drone Detector — SDR nyata (USRP / HackRF), Linux

Implementasi PyTorch dari **RFDNet** (Akter et al., IEEE TVT 2024, "Sparsely Connected Low Complexity
CNN for Unmanned Vehicles Detection – Sensing RF Signal") yang dihubungkan ke SDR sungguhan.
Seluruh band 2.4 GHz (2400–2483.5 MHz) dipindai dengan frequency hopping; band 5.8 GHz sudah
disiapkan (`--band 5.8` atau `--band 2.4,5.8`).

## Yang perlu dipahami dulu

1. **Tidak ada bobot siap pakai.** Paper memakai dataset osiloskop 20 GS/s (jarak 1–5 m, SNR ~30 dB).
   Rekaman SDR Anda (sample rate, front-end, antena, gain) berbeda, jadi model **harus dilatih dari rekaman
   SDR Anda sendiri**. Itulah fungsi fitur `baseline` + `enroll` di bawah. Angka 99 % di paper
   **tidak otomatis berlaku** di lapangan; ukur sendiri dengan data validasi dari sesi terpisah.
2. **SDR tidak melihat seluruh band sekaligus.** Lebar sesaat ≈ sample rate (default 20 MHz → 6 hop untuk
   2.4 GHz). Pancaran drone yang singkat bisa terlewat bila sedang tidak di hop itu. Mitigasi: dwell lebih
   lama (`--dwell-segments`), konfirmasi multi-sweep, atau USRP dengan bandwidth lebih lebar (B2xx
   sampai ~56 MS/s, `--rate 50e6`; ingat model harus dilatih pada rate yang sama).
3. Kode ini **belum diuji dengan perangkat keras** (tidak ada SDR di lingkungan pembuatan). Yang sudah
   diuji hanya logika perangkat lunak dengan sinyal sintetis (`selftest`). Mulai dari `check`.

## Instalasi (Ubuntu/Debian)

```bash
# USRP
sudo apt install uhd-host python3-uhd
sudo uhd_images_downloader
# HackRF
sudo apt install hackrf soapysdr-tools python3-soapysdr soapysdr-module-hackrf

# venv HARUS --system-site-packages agar python3-uhd / python3-soapysdr terlihat
python3 -m venv --system-site-packages .venv && source .venv/bin/activate
pip install numpy torch

python -m rfdrone selftest          # uji kode tanpa SDR
uhd_find_devices                    # USRP terdeteksi?  |  hackrf_info untuk HackRF
```

GNU Radio tidak wajib: kode memakai python API UHD/SoapySDR (library yang sama dipakai blok UHD/Soapy di
GNU Radio) karena kontrol hopping lebih mudah dari Python.

## Alur kerja

Contoh USRP B2xx; untuk HackRF ganti `--device hackrf` (atur `--lna/--vga/--amp`).
**Gain, rate, dan band harus sama di semua langkah.**

```bash
# 0. Cek perangkat & rencana hop
python -m rfdrone bands --band 2.4
python -m rfdrone check --device uhd --gain 40          # |IQ|max mendekati 1.0 => turunkan gain

# 1. BASELINE — drone & remote MATI (WiFi/BT sekitar dibiarkan normal), min. 60–90 dtk
python -m rfdrone baseline --device uhd --gain 40 --duration 90

# 2. ENROLL — NYALAKAN drone + remote; variasikan jarak/orientasi/mode (idle, terbang, video)
python -m rfdrone enroll --device uhd --gain 40 --label DJI_Mavic3 --duration 120
#    -> hanya segmen yang menonjol di atas baseline yang disimpan (data/DJI_Mavic3)
#    -> tabel "aktivitas per hop" menunjukkan di hop/frekuensi mana drone terlihat
#    Ulangi untuk drone lain (--label lain) dan ulangi beberapa sesi berbeda.

# 3. TRAIN (default = paper: SGD lr 0.01, 50 epoch, batch 32, split 70/30)
python -m rfdrone train --data data --out models/rfdnet.pt
#    Menambah drone baru kemudian: enroll lagi, lalu lanjutkan dari model lama
python -m rfdrone train --resume models/rfdnet.pt

# 4. DETEKSI real-time di seluruh band
python -m rfdrone detect --device uhd --gain 40 --band 2.4 --log detections.jsonl
```

### Ekspansi ke 5.8 GHz
Tidak ada perubahan kode: jalankan `baseline`/`enroll` dengan `--band 5.8` (atau `--band 2.4,5.8`) lalu
`train`, dan `detect` dengan band yang sama. Kelas drone yang berbeda band cukup diberi label berbeda.
Band lain: `--band 5150-5350` (MHz), atau tambahkan entri di `rfdrone/bands.py`. Antena harus mendukung
band tersebut.

## Bagaimana deteksi bekerja

* **Akuisisi** (`sdr.py`): thread terpisah melakukan sweep semua hop (tune → buang sampel settling → baca
  `N × 32896` sampel IQ). STFT + CNN dijalankan di thread utama agar SDR tidak menganggur.
* **Preprocessing** (`dsp.py`): per segmen 32896 sampel (1.64 ms @ 20 MS/s), STFT jendela 256, overlap 50 %,
  DFT 512 → spektrogram **512×256×1** (sesuai paper). Normalisasi: dB di atas median (noise floor)/10 dB,
  sehingga tak bergantung pada gain.
* **Gate baseline** (`baseline.py`): per hop disimpan mean/std PSD per bin saat drone mati. Segmen dianggap
  aktif bila ≥ `--min-bins` bin melebihi mean + `--k-sigma`·std dan ≥ `--min-excess` dB.
  Dipakai di `enroll` (memilih segmen berlabel drone) dan `detect` (hemat komputasi, kurangi false alarm).
* **Model** (`model.py`): RFDNet — stem conv 3×3/1×1, 3 blok depthwise (32 grup), 3 blok grouped (4 grup),
  GroupNorm, shortcut maxpool, concat cabang 1×3 & 3×1, dropout 50 %, FC. ≈ 28 K parameter (paper: 25 K).
* **Keputusan**: probabilitas ≥ `--thr` (0.9) per segmen, lalu alarm bila kelas sama muncul ≥ `--min-hits`
  (3) dari `--window` (10) sweep terakhir. Alarm menampilkan frekuensi puncak sinyal.

## Tips akurasi & penyetelan

* Kelas **background** menentukan false alarm: rekam baseline di berbagai waktu/lokasi (WiFi ramai, Bluetooth,
  microwave) dan ulangi bila lingkungan berubah. Jalankan `baseline` beberapa kali (data background bertambah).
* Gunakan **sesi enroll terpisah** (hari/jarak berbeda). Split validasi per-shard bila ≥ 4 shard per kelas;
  validasi dari sesi yang sama cenderung terlalu optimis.
* Jika `enroll` menyimpan sedikit segmen: dekatkan drone ke antena, perpanjang durasi, atau longgarkan gate
  (`--min-bins 5 --min-excess 4 --k-sigma 3`). Jika terlalu banyak noise ikut tersimpan: ketatkan.
* Jangan campur sample rate antar sesi. Model menolak jalan bila rate SDR ≠ rate saat training.
* Tanpa GPU, inferensi CPU lebih lambat (~230 MFLOPs/segmen); gate dan `--dwell-segments` kecil membantu.
  Bila `drop` di baris status naik, SDR lebih cepat dari pemrosesan.
* HackRF: retune per hop lebih lambat (stop/start stream) dan hanya 8-bit ADC, sehingga satu sweep lebih
  lama dibanding USRP.
* Pemakaian pasif (hanya menerima) — tetap patuhi aturan setempat tentang pemantauan spektrum.

## Struktur

```
rfdrone/bands.py     band & rencana hopping (2.4 / 5.8 GHz)
rfdrone/sdr.py       backend UHD (USRP), SoapySDR (HackRF), thread sweeper
rfdrone/dsp.py       STFT 512x256, normalisasi
rfdrone/baseline.py  baseline lingkungan + gate aktivitas
rfdrone/model.py     RFDNet
rfdrone/dataset.py   shard data, split, Dataset
rfdrone/train.py     training / resume
rfdrone/cli.py       perintah: bands check baseline enroll train detect selftest
```
