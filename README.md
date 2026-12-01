<p align="center">
  <img src="assets/logos/logo_ub.png" alt="Universitas Brawijaya" height="80" />
  &nbsp;&nbsp;&nbsp;&nbsp;
  <img src="assets/logos/logo_matlab.png" alt="MATLAB" height="75" />
  &nbsp;&nbsp;&nbsp;&nbsp;
  <img src="assets/logos/logo_res.png" alt="Laboratorium Robotika dan Embedded System (RES)" height="85" />
</p>

# Kendali Terdistribusi Drone Swarm dengan MATLAB (Consensus & Formation Control)

![Animasi Formasi V 5-Drone Swarm](assets/drone_v_formation.gif)

Repositori ini menyajikan studi kasus **MATLAB Research Showcase** mengenai koordinasi **Drone Swarm** (kawanan quadcopter otonom) tanpa pengendali pusat (*decentralized control*). Menggunakan pendekatan *Graph Theory* dan **Laplacian Matrix**, setiap drone hanya bertukar informasi lokal dengan tetangganya untuk mencapai kesepakatan ketinggian (*Consensus*) dan membentuk pola terbang 2D (*Formation Control*).

Seluruh simulasi dibangun menggunakan **pure MATLAB** (`ode45`, `interp1`, dan fungsi plotting standar) **tanpa toolbox tambahan**, sehingga dapat langsung dijalankan di instalasi MATLAB dasar mana pun.

---

## Mengapa Kendali Terdistribusi pada Drone Swarm?

Pada sistem terpusat, kegagalan satu stasiun pengendali (*single point of failure*) dapat melumpuhkan seluruh armada drone. Sebaliknya, pada arsitektur terdistribusi:
- Setiap drone menghitung aksi kendalinya sendiri berdasarkan selisih posisi terhadap tetangga yang terhubung dalam jaringan komunikasi (*Directed* atau *Undirected Graph*).
- Perilaku kolektif seluruh kawanan ditentukan secara matematis oleh **Laplacian Matrix** $L = D - A$, dengan $D$ sebagai matriks derajat (*Degree Matrix*) dan $A$ sebagai matriks ketetanggaan (*Adjacency Matrix*).

---

## Struktur Repositori

```text
drone-swarm-matlab/
├── README.md
├── .gitignore
├── assets/                          # Hasil ekspor grafik resolusi tinggi & animasi GIF
│   ├── consensus_1d_comparison.png
│   ├── weak_vs_strong_formation.png
│   ├── drone_v_formation.gif
│   └── drone_v_formation_final.png
├── functions/                       # Model dinamika kendali reusable
│   ├── consensus_dynamics.m         # xdot = -L * x
│   └── formation_dynamics.m         # xdot = -L * (x - ref)
├── 01_consensus_1d/
│   └── compare_consensus_cases.m    # Perbandingan 1x3: Disconnected, Connected, & Leader-Follower
└── 02_formation_2d/
    ├── compare_weak_vs_strong.m     # Perbandingan 1x2: Weak vs. Strong Formation Control (2D)
    └── demo_drone_v_formation.m     # Flagship Demo: Animasi Formasi V 5-Drone + Live Error Plot
```

---

## Modul Simulasi & Hasil Utama

### 1. Sinkronisasi Ketinggian 1D (*Consensus Control*)
**Skrip:** [`01_consensus_1d/compare_consensus_cases.m`](01_consensus_1d/compare_consensus_cases.m)  
**Model Matematis:** $\dot{x} = -Lx$

Enam drone mulai pada ketinggian berbeda ($z_0 = [1, 2, 3, 4, 5, 6]^T\text{ m}$) dan saling menyelaraskan ketinggian pada tiga topologi komunikasi:

| Kasus Topologi | Karakteristik Graf | Hasil Konvergensi |
| :--- | :--- | :--- |
| **(a) Disconnected Graph** | Terpecah menjadi 2 sub-jaringan (Drone 1–4 dan Drone 5–6) | Gagal mencapai konsensus global; terpecah ke **2.5 m** dan **5.5 m**. |
| **(b) Connected Undirected Graph** | Seluruh drone terhubung dua arah | Konvergen mulus ke rata-rata ketinggian awal (**3.5 m**). |
| **(c) Directed Leader-Follower** | Memiliki *Spanning Tree* berakar di Drone 5 (*Leader*) | Seluruh drone mengikuti ketinggian *Leader* (**5.0 m**). |

![Perbandingan Consensus 1D](assets/consensus_1d_comparison.png)

---

### 2. Perbandingan *Weak* vs. *Strong Formation Control* (2D)
**Skrip:** [`02_formation_2d/compare_weak_vs_strong.m`](02_formation_2d/compare_weak_vs_strong.m)  
**Model Matematis:** $e = p - p_{\text{ref}}, \quad \dot{p} = -Le$

Empat drone ditugaskan membentuk formasi persegi $2\text{ m} \times 2\text{ m}$ pada koordinat target $[8,10] \times [5,7]\text{ m}$:
- **Weak Formation Control (*Undirected Ring*):** Tanpa *Leader* yang mengunci referensi global. Geometri persegi terbentuk dengan tepat, namun posisi keseluruhan bergeser mengikuti rata-rata posisi awal.
- **Strong Formation Control (*Leader-Follower*):** Drone 1 ditetapkan sebagai *Leader* (`L(1,:) = [1 0 0 0]`) dengan *Spanning Tree* terarah ke Drone 2–4. Bentuk persegi sekaligus koordinat global terkunci presisi pada target.

![Perbandingan Weak vs Strong Formation Control](assets/weak_vs_strong_formation.png)

---

### 3. Flagship Demo: Formasi V 5-Drone (*Leader-Follower*)
**Skrip:** [`02_formation_2d/demo_drone_v_formation.m`](02_formation_2d/demo_drone_v_formation.m)

Lima drone lepas landas dari posisi acak dan membentuk formasi V aerodinamis dengan **Drone 1 (*Leader*)** di ujung formasi, **Drone 2 & 3** pada sayap dalam, serta **Drone 4 & 5** pada sayap luar yang saling terkoordinasi secara lateral.
- Menggunakan `ode45` untuk integrasi dinamika kontinu dan `interp1` untuk interpolasi *frame* animasi yang halus.
- Menampilkan visualisasi ganda: ruang gerak 2D beserta tautan komunikasi aktif (kiri) dan kurva penurunan *Formation Error* $\|e(t)\|_2$ secara *real-time* (kanan).

![Snapshot Akhir Formasi V 5-Drone](assets/drone_v_formation_final.png)

---

## Cara Menjalankan

1. **Kloning repositori**
   ```bash
   git clone https://github.com/OmarAeternal/drone-swarm-matlab.git
   cd drone-swarm-matlab
   ```
2. **Buka di MATLAB** (R2020a atau lebih baru, tanpa toolbox tambahan).
3. **Jalankan skrip mana pun secara langsung** (path `functions/` ditambahkan otomatis):
   ```matlab
   run('01_consensus_1d/compare_consensus_cases.m')
   run('02_formation_2d/compare_weak_vs_strong.m')
   run('02_formation_2d/demo_drone_v_formation.m')
   ```
   Setiap skrip akan menampilkan jendela grafik/animasi dan otomatis mengekspor gambar terbaru ke folder `assets/`.

---

## Tim Pembuat & Pembagian Tugas

**Laboratorium Robotika dan Embedded System (RES) — Universitas Brawijaya**

| Nama | Bidang / Tugas Utama | Skrip & Fungsi Terkait |
| :--- | :--- | :--- |
| **Syarief Choirul Anwar** | **Consensus Control (1D):** Perancangan topologi komunikasi (*Disconnected*, *Connected Undirected*, dan *Directed Leader-Follower*), pemodelan dinamika konsensus, serta analisis konvergensi ketinggian 6 drone. | `01_consensus_1d/compare_consensus_cases.m`, `functions/consensus_dynamics.m` |
| **Keirio Omar Attallah** | **Formation Control (2D):** Perbandingan *Weak* vs. *Strong Formation Control* (formasi persegi 4 drone), demonstrasi formasi V 5 drone (*Leader-Follower*), animasi lintasan, serta evaluasi kurva *Formation Error*. | `02_formation_2d/compare_weak_vs_strong.m`, `02_formation_2d/demo_drone_v_formation.m`, `functions/formation_dynamics.m` |

---

## Lisensi

Proyek ini dirilis untuk keperluan edukasi, riset, dan *showcase* rekayasa sistem kendali menggunakan MATLAB.
