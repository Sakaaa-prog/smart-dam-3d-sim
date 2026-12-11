# Smart Dam System — Simulasi 3D

Simulasi 3D interaktif model **bendungan pintar berbahan akrilik** yang berjalan di browser, dibangun dengan [Three.js](https://threejs.org/) (r170).

Model ini meniru prototipe fisik berskala meja (alas ±50 × 20 cm) yang terdiri dari:

- **Hulu**: wadah air utama dengan sensor ultrasonik **HC-SR04** yang membaca tinggi muka air.
- **Menara kontrol**: tempat mikrokontroler **ESP32** dan servo **SG90**.
- **Pintu air geser**: digerakkan servo lewat batang penghubung.
- **Hilir**: saluran terbuka dangkal (dinding 5 cm) yang menerima aliran dari pintu.

🔗 **Demo online:** <https://sakaaa-prog.github.io/smart-dam-3d-sim/>

Aliran air dihitung dengan pendekatan fisika sederhana (luas muka air, debit lewat bukaan pintu, pelimpah, dan aliran keluar di ujung hilir), lalu divisualisasikan secara real-time.

![Referensi prototipe](docs/referensi-dam.jpeg)

## Struktur proyek

```
.
├── LICENSE               # Lisensi MIT
├── index.html            # Halaman utama + panel kontrol (HUD)
├── style.css             # Tampilan HUD dan panel
├── script.js             # Scene 3D, fisika air, dan logika kontroler
└── docs/
    └── referensi-dam.jpeg  # Foto/diagram referensi prototipe fisik
```

## Menjalankan secara lokal

Proyek ini memakai ES modules dan import map, jadi **tidak bisa dibuka langsung lewat `file://`**. Jalankan lewat HTTP server lokal, misalnya:

```bash
# Python 3
python3 -m http.server 8080

# atau Node.js
npx serve -l 8080 .
```

Lalu buka <http://localhost:8080> di browser modern (Chrome, Edge, Firefox, Safari).

> **Catatan:** Three.js dimuat dari CDN jsDelivr, jadi koneksi internet diperlukan saat halaman pertama kali dibuka.

## Kontrol simulasi

| Kontrol | Fungsi |
|---|---|
| **Volume Air Hulu** | Atur tinggi air hulu 0–100% dengan menyeret slider, tombol **−5% / +5%**, tombol pintas **0 / 50 / 75 / 100**, atau scroll mouse di atas slider. |
| Keyboard (slider volume fokus) | `↑`/`→` +1%, `↓`/`←` −1%, `PageUp`/`PageDown` ±5%, `Home` = 0%, `End` = 100%. |
| **Mode Pintu** | **Otomatis**: pintu mengikuti pembacaan sensor. **Manual**: bukaan diatur sendiri lewat slider *Bukaan Pintu*. |
| **Bukaan Pintu** | Aktif hanya di mode Manual (0–100%, ditampilkan juga sudut servo). |
| **Reset Kamera** | Kembalikan sudut pandang awal. |
| Mouse / sentuh pada scene | Kiri-seret: putar · Kanan-seret: geser · Scroll/pinch: zoom. |

### Logika mode otomatis

Kontroler membaca sensor setiap 0,1 detik dan membuka pintu secara bertahap berdasarkan tinggi air hulu:

| Tinggi air hulu | ≥ 50% | ≥ 65% | ≥ 75% | ≥ 85% |
|---|---|---|---|---|
| Bukaan pintu | 25% | 50% | 75% | 100% |

- Tahap **turun** hanya jika tinggi air < ambang − 4% (deadband) dan bertahan beberapa saat, supaya pintu tidak bergetar naik-turun.
- Indikator status: **Normal** (< 50%), **Siaga** (≥ 50%), **Bahaya** (≥ 75%), dengan histeresis 3%.

## Teknologi

- [Three.js](https://threejs.org/) r170 (`OrbitControls`, `RoomEnvironment`, `RoundedBoxGeometry`)
- HTML, CSS, dan JavaScript murni, tanpa build step

## Lisensi

Dirilis di bawah [Lisensi MIT](LICENSE). Bebas dipakai, diubah, dan dibagikan selama pemberitahuan hak cipta tetap disertakan.
